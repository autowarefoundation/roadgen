//! Building an exported network with SUMO, and reading back what SUMO made of it.
//!
//! The point of these helpers is that nothing here trusts the exporter's own view of
//! what it wrote. The plain XML goes to `netconvert`, which is the program that owns
//! the format, and what comes back is the `.net.xml` a simulation would run on —
//! parsed independently. If SUMO disagrees with the exporter, the disagreement shows
//! up here rather than in a user's simulation.
//!
//! `netconvert` and `sumo` are external programs. When they are not installed the
//! helpers say so and the test skips, unless `ROADGEN_REQUIRE_SUMO` is set — which CI
//! does set, so the checks that matter never silently stop running.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::process::Command;

use quick_xml::events::Event;
use quick_xml::Reader;

use roadgen_core::geometry::Point3;
use roadgen_core::validation::ValidatedMap;

/// Where SUMO's binaries are, if they are anywhere.
///
/// A package manager puts them on `PATH`; a source or pip install puts them in
/// `$SUMO_HOME/bin` and may not.
pub fn tool(name: &str) -> Option<PathBuf> {
    if let Ok(home) = std::env::var("SUMO_HOME") {
        let candidate = Path::new(&home).join("bin").join(name);
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path)
        .map(|directory| directory.join(name))
        .find(|candidate| candidate.is_file())
}

/// Whether the SUMO tools are here, and what to do when they are not.
///
/// Returns `false` for "skip this test". With `ROADGEN_REQUIRE_SUMO` set it panics
/// instead, so a CI machine that lost its SUMO install fails loudly rather than
/// quietly stopping checking anything.
pub fn sumo_available() -> bool {
    let missing: Vec<&str> = ["netconvert", "sumo"]
        .into_iter()
        .filter(|name| tool(name).is_none())
        .collect();
    if missing.is_empty() {
        return true;
    }
    assert!(
        std::env::var_os("ROADGEN_REQUIRE_SUMO").is_none(),
        "ROADGEN_REQUIRE_SUMO is set but {} could not be found; install SUMO or unset it",
        missing.join(" and ")
    );
    eprintln!(
        "skipped: {} not installed (set ROADGEN_REQUIRE_SUMO to make this a failure)",
        missing.join(" and ")
    );
    false
}

/// The major and minor version of the simulator, which must be there.
pub fn sumo_version() -> (u32, u32) {
    let output = Command::new(tool("sumo").expect("sumo"))
        .arg("--version")
        .output()
        .expect("sumo should run");
    let text = String::from_utf8_lossy(&output.stdout);
    // "Eclipse SUMO sumo Version 1.18.0", "Eclipse SUMO sumo 1.26.0", or "v1_26_0+..."
    // for a build from source.
    let version = text
        .split_whitespace()
        .map(|word| word.trim_start_matches('v'))
        .find(|word| word.starts_with(|first: char| first.is_ascii_digit()))
        .unwrap_or_else(|| panic!("no version in {text}"));
    let mut numbers = version
        .split(['.', '_', '+'])
        .map_while(|number| number.parse().ok());
    match (numbers.next(), numbers.next()) {
        (Some(major), Some(minor)) => (major, minor),
        _ => panic!("no version in {text}"),
    }
}

/// Whether a line SUMO printed is about something other than the file it was given.
///
/// Two kinds are not the export's business. One is about the machine: SUMO says so
/// when `SUMO_HOME` is unset and it cannot find its schemas, and the PROJ it links
/// says so when it cannot find its database — which a pip-installed SUMO's bundled
/// PROJ never can, and which none of the definitions the export writes needs, since
/// they name the ellipsoid and the projection outright. The other is about the
/// *map*: where two roads meet at an angle, SUMO works out the turning radius of the
/// link between them and lowers the speed a vehicle may take it at. That is SUMO
/// reading the geometry correctly and saying what it found — a scenario like
/// `two_roads_joined`, which bends by 26 degrees at the joint, should produce it.
///
/// Everything else counts as a complaint and fails the test.
pub fn is_about_the_machine_or_the_map(line: &str) -> bool {
    line.contains("SUMO_HOME")
        || line.contains("Cannot find proj.db")
        || (line.contains("Speed of") && line.contains("due to turning radius"))
}

/// Exports `map` as a plain-XML network, hands it to `netconvert`, and reads back the
/// `.net.xml` that comes out.
///
/// The directory is returned alongside so that it outlives the test, and so that a
/// test can look at the plain files that went in as well as the network that came
/// out.
pub fn build(map: &ValidatedMap) -> (tempfile::TempDir, SumoNetwork) {
    let built = build_with(map, &roadgen_sumo::Options::default());
    (built.directory, built.network)
}

/// A network built by [`build_with`], with what went into it.
pub struct Built {
    pub directory: tempfile::TempDir,
    pub prefix: String,
    pub trace: roadgen_core::trace::Trace,
    pub network: SumoNetwork,
}

/// [`build`], with the export's `options`, keeping the prefix and the trace.
pub fn build_with(map: &ValidatedMap, options: &roadgen_sumo::Options) -> Built {
    let directory = tempfile::tempdir().expect("a temporary directory");
    let (prefix, trace) = roadgen_sumo::write_traced_with(map, directory.path(), options)
        .expect("the map should export as SUMO");

    let path = netconvert(directory.path(), &prefix);
    Built {
        network: SumoNetwork::read(&path),
        directory,
        prefix,
        trace,
    }
}

/// [`build`], for a map netconvert is *right* to warn about: what it said comes back
/// alongside the network instead of failing the test, so the test can check that it
/// warned about exactly what the map holds and nothing else.
pub fn build_with_warnings(map: &ValidatedMap) -> (tempfile::TempDir, SumoNetwork, Vec<String>) {
    let directory = tempfile::tempdir().expect("a temporary directory");
    let prefix = roadgen_sumo::write(map, directory.path()).expect("the map should export as SUMO");

    let (path, warnings) = run_netconvert(directory.path(), &prefix);
    (directory, SumoNetwork::read(&path), warnings)
}

/// Runs `netconvert` on the SUMO export in `directory` whose files are named after
/// `prefix`, checks that it built the network without complaint, and returns the
/// path of the `.net.xml` it wrote.
pub fn netconvert(directory: &Path, prefix: &str) -> PathBuf {
    let (path, complaints) = run_netconvert(directory, prefix);
    assert!(
        complaints.is_empty(),
        "netconvert accepted the export but complained about it:\n{}",
        complaints.join("\n")
    );
    path
}

/// [`netconvert`], for an export netconvert is right to warn about: what it said
/// comes back alongside the network instead of failing the test.
pub fn netconvert_with_warnings(directory: &Path, prefix: &str) -> (PathBuf, Vec<String>) {
    run_netconvert(directory, prefix)
}

/// Runs `netconvert` as [`netconvert`] does and checks that it built the network,
/// returning the `.net.xml` it wrote and every line it complained with.
fn run_netconvert(directory: &Path, prefix: &str) -> (PathBuf, Vec<String>) {
    // Through the generated configuration, which is how a user runs it: if the
    // `.netccfg` names the wrong files or asks for the wrong processing, that is a
    // fault in the export and the test should see it.
    let output = Command::new(tool("netconvert").expect("netconvert"))
        .arg("-c")
        .arg(format!("{prefix}.netccfg"))
        .current_dir(directory)
        .output()
        .expect("netconvert should run");

    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    let complaints: Vec<String> = stderr
        .lines()
        .filter(|line| !line.trim().is_empty())
        .filter(|line| !is_about_the_machine_or_the_map(line))
        .map(str::to_owned)
        .collect();
    assert!(
        output.status.success(),
        "netconvert rejected the export:\n{stderr}"
    );

    (directory.join(format!("{prefix}.net.xml")), complaints)
}

/// Every junction of the built network at `path`, as a longitude and latitude — worked
/// out by SUMO.
///
/// netconvert is asked to read the network back and write it out as plain XML with
/// geographic coordinates, which it does by undoing the network's `<location>` with
/// its own PROJ: the offset taken off, the projection inverted. That is the same
/// computation `sumolib`'s `convertXY2LonLat` makes, done by the program that owns the
/// format, and to nine decimals of a degree — a tenth of a millimetre — rather than
/// the six it writes by default.
pub fn junctions_on_the_globe(path: &Path) -> HashMap<String, (f64, f64)> {
    let directory = path.parent().expect("a network inside a directory");
    let prefix = "on_the_globe";
    let output = Command::new(tool("netconvert").expect("netconvert"))
        .arg("-s")
        .arg(path)
        .args(["--plain-output-prefix", prefix])
        .args(["--proj.plain-geo", "true"])
        .args(["--precision.geo", "9"])
        .current_dir(directory)
        .output()
        .expect("netconvert should run");
    assert!(
        output.status.success(),
        "netconvert could not read the network back:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );

    let xml = std::fs::read_to_string(directory.join(format!("{prefix}.nod.xml")))
        .expect("netconvert should have written the nodes");
    let mut reader = Reader::from_str(&xml);
    let mut nodes = HashMap::new();
    loop {
        match reader.read_event().expect("valid node XML") {
            Event::Eof => break,
            Event::Start(element) | Event::Empty(element) if element.name().as_ref() == b"node" => {
                let attributes = attributes(&element);
                nodes.insert(
                    attributes["id"].clone(),
                    (number(&attributes, "x"), number(&attributes, "y")),
                );
            }
            _ => {}
        }
    }
    nodes
}

/// Loads a built network into the simulator itself.
///
/// netconvert accepting the plain XML says the *input* was well formed. This says the
/// network is one SUMO will actually run: it is the same load a simulation does,
/// stopped after a single step because there is no demand to simulate.
pub fn simulate(directory: &Path, prefix: &str) {
    let output = Command::new(tool("sumo").expect("sumo"))
        .args(["-n", &format!("{prefix}.net.xml")])
        .args(["--no-step-log", "true"])
        .args(["--end", "1"])
        .current_dir(directory)
        .output()
        .expect("sumo should run");

    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    let complaints: Vec<&str> = stderr
        .lines()
        .filter(|line| !line.trim().is_empty())
        .filter(|line| !is_about_the_machine_or_the_map(line))
        .collect();
    assert!(
        output.status.success(),
        "sumo could not load the network:\n{stderr}"
    );
    assert!(
        complaints.is_empty(),
        "sumo loaded the network but complained about it:\n{}",
        complaints.join("\n")
    );
}

/// Runs the simulator on the built network with the persons of `walks.rou.xml`, and
/// returns how far each one that arrived walked, by id.
pub fn walk(directory: &Path, prefix: &str) -> BTreeMap<String, f64> {
    let output = Command::new(tool("sumo").expect("sumo"))
        .args(["-n", &format!("{prefix}.net.xml")])
        .args(["-r", "walks.rou.xml"])
        .args(["--tripinfo-output", "walks.tripinfo.xml"])
        .args(["--no-step-log", "true"])
        .args(["--end", "600"])
        .current_dir(directory)
        .output()
        .expect("sumo should run");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "sumo failed:\n{stderr}");
    let complaints: Vec<&str> = stderr
        .lines()
        .filter(|line| !line.trim().is_empty())
        .filter(|line| !is_about_the_machine_or_the_map(line))
        .collect();
    assert!(
        complaints.is_empty(),
        "sumo complained about the walks:\n{}",
        complaints.join("\n")
    );

    let tripinfo = std::fs::read_to_string(directory.join("walks.tripinfo.xml")).unwrap();
    let mut walked = BTreeMap::new();
    let mut reader = Reader::from_str(&tripinfo);
    let mut person = None;
    loop {
        match reader.read_event().expect("valid tripinfo XML") {
            Event::Eof => break,
            Event::Start(element) | Event::Empty(element) => {
                let attribute = |key: &str| {
                    element
                        .try_get_attribute(key)
                        .ok()
                        .flatten()
                        .map(|value| String::from_utf8_lossy(&value.value).into_owned())
                };
                match element.name().as_ref() {
                    b"personinfo" => person = attribute("id"),
                    b"walk" => {
                        let arrived = attribute("arrival")
                            .and_then(|value| value.parse::<f64>().ok())
                            .is_some_and(|time| time >= 0.0);
                        if let (true, Some(id), Some(length)) = (
                            arrived,
                            person.clone(),
                            attribute("routeLength").and_then(|value| value.parse().ok()),
                        ) {
                            walked.insert(id, length);
                        }
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }
    walked
}

/// Runs the simulator on the built network with the vehicles of `rides.rou.xml`, and
/// returns how far each one that arrived rode, by id — the counterpart of [`walk`]
/// for bicycles, which the simulator routes over connections rather than walking
/// areas. It runs until the last of them has arrived; one that cannot is teleported
/// after SUMO's five minutes of waiting, which it complains of, failing the test.
pub fn ride(directory: &Path, prefix: &str) -> BTreeMap<String, f64> {
    let output = Command::new(tool("sumo").expect("sumo"))
        .args(["-n", &format!("{prefix}.net.xml")])
        .args(["-r", "rides.rou.xml"])
        .args(["--tripinfo-output", "rides.tripinfo.xml"])
        .args(["--no-step-log", "true"])
        .current_dir(directory)
        .output()
        .expect("sumo should run");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "sumo failed:\n{stderr}");
    let complaints: Vec<&str> = stderr
        .lines()
        .filter(|line| !line.trim().is_empty())
        .filter(|line| !is_about_the_machine_or_the_map(line))
        .collect();
    assert!(
        complaints.is_empty(),
        "sumo complained about the rides:\n{}",
        complaints.join("\n")
    );

    let tripinfo = std::fs::read_to_string(directory.join("rides.tripinfo.xml")).unwrap();
    let mut ridden = BTreeMap::new();
    let mut reader = Reader::from_str(&tripinfo);
    loop {
        match reader.read_event().expect("valid tripinfo XML") {
            Event::Eof => break,
            Event::Start(element) | Event::Empty(element)
                if element.name().as_ref() == b"tripinfo" =>
            {
                let attributes = attributes(&element);
                let arrived = attributes
                    .get("arrival")
                    .and_then(|value| value.parse::<f64>().ok())
                    .is_some_and(|time| time >= 0.0);
                if let (true, Some(id), Some(length)) = (
                    arrived,
                    attributes.get("id"),
                    attributes
                        .get("routeLength")
                        .and_then(|value| value.parse().ok()),
                ) {
                    ridden.insert(id.clone(), length);
                }
            }
            _ => {}
        }
    }
    ridden
}

/// Drives one passenger car down `edge` of a built network, from `depart_lane` to
/// `arrival_lane`, and returns every lane it was on — so whether the lane change was
/// allowed is what the simulator did, not what the attributes are taken to mean.
pub fn lanes_driven(
    directory: &Path,
    prefix: &str,
    edge: &str,
    depart_lane: usize,
    arrival_lane: usize,
) -> BTreeSet<String> {
    let routes = format!(
        r#"<routes><vehicle id="car" depart="0" departLane="{depart_lane}" arrivalLane="{arrival_lane}" departSpeed="10"><route edges="{edge}"/></vehicle></routes>"#
    );
    fcd(directory, prefix, &routes)
        .into_iter()
        .filter_map(|mut vehicle| vehicle.remove("lane"))
        .collect()
}

/// Drives one passenger car along `edges` of a built network, departing at
/// `depart_speed`, and returns the lane it was on and its speed at every step.
pub fn drive(
    directory: &Path,
    prefix: &str,
    edges: &[&str],
    depart_speed: f64,
) -> Vec<(String, f64)> {
    let routes = format!(
        r#"<routes><vType id="exact" speedFactor="1" speedDev="0"/><vehicle id="car" type="exact" depart="0" departSpeed="{depart_speed}"><route edges="{}"/></vehicle></routes>"#,
        edges.join(" ")
    );
    fcd(directory, prefix, &routes)
        .into_iter()
        .filter_map(|mut vehicle| {
            let speed = vehicle.remove("speed")?.parse().expect("a speed");
            Some((vehicle.remove("lane")?, speed))
        })
        .collect()
}

/// Runs the simulator on a built network with `routes` as its demand, and returns
/// the attributes of every `<vehicle>` of its floating car data, step by step.
fn fcd(directory: &Path, prefix: &str, routes: &str) -> Vec<HashMap<String, String>> {
    std::fs::write(directory.join("drive.rou.xml"), routes).expect("the route file");
    let output = Command::new(tool("sumo").expect("sumo"))
        .args(["-n", &format!("{prefix}.net.xml")])
        .args(["-r", "drive.rou.xml"])
        .args(["--fcd-output", "drive.fcd.xml"])
        .args(["--no-step-log", "true"])
        .args(["--no-warnings", "true"])
        .current_dir(directory)
        .output()
        .expect("sumo should run");
    assert!(
        output.status.success(),
        "sumo could not drive the network:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let fcd = std::fs::read_to_string(directory.join("drive.fcd.xml")).expect("the fcd output");
    let mut vehicles = Vec::new();
    let mut reader = Reader::from_str(&fcd);
    loop {
        match reader.read_event().expect("well-formed fcd output") {
            Event::Eof => break,
            Event::Start(element) | Event::Empty(element)
                if element.name().as_ref() == b"vehicle" =>
            {
                vehicles.push(attributes(&element));
            }
            _ => {}
        }
    }
    vehicles
}

// --------------------------------------------------------------------------- //
// The network netconvert produced
// --------------------------------------------------------------------------- //

#[derive(Debug, Clone)]
pub struct SumoNetwork {
    /// The `<location>`: how the network is tied to the globe.
    pub location: SumoLocation,
    /// Whether netconvert built the network for left-hand traffic, as it records on
    /// the `<net>` element. SUMO reads handedness from here and not from the
    /// geometry, so this is what the simulator will drive by.
    pub lefthand: bool,
    pub edges: Vec<SumoEdge>,
    pub junctions: Vec<SumoJunction>,
    pub connections: Vec<SumoConnection>,
}

/// A network's `<location>`, read as SUMO states it: a network position is the
/// position `proj_parameter` projects a longitude and latitude to, plus `net_offset`.
#[derive(Debug, Clone, Default)]
pub struct SumoLocation {
    pub net_offset: (f64, f64),
    /// `xmin, ymin, xmax, ymax` in the network's metres.
    pub conv_boundary: [f64; 4],
    /// `lonmin, latmin, lonmax, latmax`.
    pub orig_boundary: [f64; 4],
    /// The PROJ definition, or `!` for a network with none.
    pub proj_parameter: String,
}

#[derive(Debug, Clone)]
pub struct SumoEdge {
    pub id: String,
    /// `internal` for the lanes netconvert generated inside a junction; absent for a
    /// road the export asked for.
    pub function: Option<String>,
    pub from: Option<String>,
    pub to: Option<String>,
    pub name: Option<String>,
    pub priority: Option<i32>,
    /// For a pedestrian crossing, the edges it crosses, in netconvert's order.
    pub crossing_edges: Vec<String>,
    pub lanes: Vec<SumoLane>,
}

#[derive(Debug, Clone)]
pub struct SumoLane {
    pub id: String,
    pub index: usize,
    pub speed: f64,
    pub width: f64,
    pub length: f64,
    pub allow: Option<String>,
    pub disallow: Option<String>,
    /// The vehicle classes that may change to the lane on the left and on the
    /// right; absent where SUMO leaves the change open to everyone.
    pub change_left: Option<String>,
    pub change_right: Option<String>,
    pub shape: Vec<Point3>,
    /// How far short of the lane's end a vehicle waiting at the junction ahead stops,
    /// from the lane's `<stopOffset>`; `None` when it stops at the very end.
    pub stop_offset: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct SumoJunction {
    pub id: String,
    pub kind: String,
    pub position: Point3,
    pub incoming: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct SumoConnection {
    pub from: String,
    pub to: String,
    pub from_lane: usize,
    pub to_lane: usize,
    /// The internal lane the movement runs over, when there is a junction to cross.
    pub via: Option<String>,
    /// The traffic light controlling the movement, if any.
    pub tl: Option<String>,
    /// What netconvert decided about right of way: `M` for a movement that keeps it,
    /// `m` for one that must give way, `O`/`o` for one a signal controls. This is the
    /// outcome, not the priority the export asked for.
    pub state: Option<String>,
    /// `s`, `l`, `r`, `t` — straight, left, right, turnaround.
    pub direction: Option<String>,
}

impl SumoNetwork {
    /// Reads the `.net.xml` at `path`.
    pub fn read(path: &Path) -> SumoNetwork {
        let xml = std::fs::read_to_string(path).expect("netconvert should have written a network");
        SumoNetwork::parse(&xml)
    }

    fn parse(xml: &str) -> SumoNetwork {
        let mut reader = Reader::from_str(xml);
        let mut network = SumoNetwork {
            location: SumoLocation::default(),
            lefthand: false,
            edges: Vec::new(),
            junctions: Vec::new(),
            connections: Vec::new(),
        };
        let mut buffer = Vec::new();
        loop {
            let event = reader.read_event_into(&mut buffer).expect("valid net XML");
            match &event {
                Event::Eof => break,
                Event::Start(element) | Event::Empty(element) => {
                    let name = String::from_utf8_lossy(element.name().as_ref()).into_owned();
                    let attributes = attributes(element);
                    match name.as_str() {
                        "location" => {
                            let list = |key: &str| -> Vec<f64> {
                                attributes
                                    .get(key)
                                    .map(|value| {
                                        value
                                            .split(',')
                                            .map(|part| part.parse().expect("a number"))
                                            .collect()
                                    })
                                    .unwrap_or_default()
                            };
                            let offset = list("netOffset");
                            network.location = SumoLocation {
                                net_offset: (offset[0], offset[1]),
                                conv_boundary: list("convBoundary")
                                    .try_into()
                                    .expect("four numbers"),
                                orig_boundary: list("origBoundary")
                                    .try_into()
                                    .expect("four numbers"),
                                proj_parameter: attributes["projParameter"].clone(),
                            };
                        }
                        "net" => {
                            network.lefthand =
                                attributes.get("lefthand").map(String::as_str) == Some("true");
                        }
                        "edge" => network.edges.push(SumoEdge {
                            id: attributes["id"].clone(),
                            function: attributes.get("function").cloned(),
                            from: attributes.get("from").cloned(),
                            to: attributes.get("to").cloned(),
                            name: attributes.get("name").cloned(),
                            priority: attributes
                                .get("priority")
                                .and_then(|value| value.parse().ok()),
                            crossing_edges: attributes
                                .get("crossingEdges")
                                .map(|value| value.split_whitespace().map(str::to_owned).collect())
                                .unwrap_or_default(),
                            lanes: Vec::new(),
                        }),
                        "lane" => {
                            let lane = SumoLane {
                                id: attributes["id"].clone(),
                                index: number(&attributes, "index") as usize,
                                speed: number(&attributes, "speed"),
                                // SUMO leaves the width out when it is the default.
                                width: attributes
                                    .get("width")
                                    .and_then(|value| value.parse().ok())
                                    .unwrap_or(3.2),
                                length: number(&attributes, "length"),
                                allow: attributes.get("allow").cloned(),
                                disallow: attributes.get("disallow").cloned(),
                                change_left: attributes.get("changeLeft").cloned(),
                                change_right: attributes.get("changeRight").cloned(),
                                shape: points(attributes.get("shape").map(String::as_str)),
                                stop_offset: None,
                            };
                            network
                                .edges
                                .last_mut()
                                .expect("a lane inside an edge")
                                .lanes
                                .push(lane);
                        }
                        // A lane's own stop offset is its child, so it belongs to the
                        // lane just read. One for a whole edge would come before any
                        // of its lanes, and the export writes none.
                        "stopOffset" => {
                            if let Some(lane) = network
                                .edges
                                .last_mut()
                                .and_then(|edge| edge.lanes.last_mut())
                            {
                                lane.stop_offset = Some(number(&attributes, "value"));
                            }
                        }
                        "junction" => network.junctions.push(SumoJunction {
                            id: attributes["id"].clone(),
                            kind: attributes.get("type").cloned().unwrap_or_default(),
                            position: Point3::new(
                                number(&attributes, "x"),
                                number(&attributes, "y"),
                                attributes
                                    .get("z")
                                    .and_then(|value| value.parse().ok())
                                    .unwrap_or(0.0),
                            ),
                            incoming: attributes
                                .get("incLanes")
                                .map(|value| value.split_whitespace().map(str::to_owned).collect())
                                .unwrap_or_default(),
                        }),
                        "connection" => network.connections.push(SumoConnection {
                            from: attributes["from"].clone(),
                            to: attributes["to"].clone(),
                            from_lane: number(&attributes, "fromLane") as usize,
                            to_lane: number(&attributes, "toLane") as usize,
                            via: attributes.get("via").cloned(),
                            tl: attributes.get("tl").cloned(),
                            state: attributes.get("state").cloned(),
                            direction: attributes.get("dir").cloned(),
                        }),
                        _ => {}
                    }
                }
                _ => {}
            }
            buffer.clear();
        }
        network
    }

    /// The edges the export asked for, without the ones netconvert generated inside
    /// junctions.
    pub fn roads(&self) -> Vec<&SumoEdge> {
        self.edges
            .iter()
            .filter(|edge| edge.function.is_none())
            .collect()
    }

    pub fn edge(&self, id: &str) -> &SumoEdge {
        self.edges
            .iter()
            .find(|edge| edge.id == id)
            .unwrap_or_else(|| {
                panic!(
                    "no edge {id:?}; the network has {:?}",
                    self.roads().iter().map(|edge| &edge.id).collect::<Vec<_>>()
                )
            })
    }

    pub fn junction(&self, id: &str) -> &SumoJunction {
        self.junctions
            .iter()
            .find(|junction| junction.id == id)
            .unwrap_or_else(|| panic!("no junction {id:?}"))
    }

    /// The movements between the export's own edges, ignoring the ones that merely
    /// continue onto an internal lane.
    pub fn movements(&self) -> Vec<(&str, usize, &str, usize)> {
        let internal = |id: &str| id.starts_with(':');
        self.connections
            .iter()
            .filter(|connection| !internal(&connection.from) && !internal(&connection.to))
            .map(|connection| {
                (
                    connection.from.as_str(),
                    connection.from_lane,
                    connection.to.as_str(),
                    connection.to_lane,
                )
            })
            .collect()
    }
}

impl SumoNetwork {
    /// The movement from one edge to another, as netconvert wrote it.
    pub fn movement(&self, from: &str, to: &str) -> &SumoConnection {
        self.connections
            .iter()
            .find(|connection| connection.from == from && connection.to == to)
            .unwrap_or_else(|| panic!("no movement from {from:?} to {to:?}"))
    }
}

impl SumoEdge {
    pub fn lane(&self, index: usize) -> &SumoLane {
        self.lanes
            .iter()
            .find(|lane| lane.index == index)
            .unwrap_or_else(|| panic!("edge {} has no lane {index}", self.id))
    }
}

fn attributes(element: &quick_xml::events::BytesStart) -> HashMap<String, String> {
    element
        .attributes()
        .filter_map(Result::ok)
        .map(|attribute| {
            (
                String::from_utf8_lossy(attribute.key.as_ref()).into_owned(),
                quick_xml::escape::unescape(&String::from_utf8_lossy(&attribute.value))
                    .expect("an escaped attribute")
                    .into_owned(),
            )
        })
        .collect()
}

fn number(attributes: &HashMap<String, String>, key: &str) -> f64 {
    attributes
        .get(key)
        .and_then(|value| value.parse().ok())
        .unwrap_or_default()
}

/// A SUMO shape: `x,y` or `x,y,z` triples separated by spaces.
fn points(shape: Option<&str>) -> Vec<Point3> {
    shape
        .unwrap_or_default()
        .split_whitespace()
        .map(|point| {
            let parts: Vec<f64> = point
                .split(',')
                .map(|value| value.parse().expect("a number in a shape"))
                .collect();
            Point3::new(parts[0], parts[1], parts.get(2).copied().unwrap_or(0.0))
        })
        .collect()
}
