"""Type stubs for the Rust extension module."""

from typing import Any, Iterable, Optional, Sequence, Union

__version__: str

Point = tuple[float, float, float]

class Lane:
    """One lane of a road's cross-section."""

    def __init__(
        self,
        width: float,
        direction: str = "forward",
        type_: str = "driving",
        speed_limit_kph: Optional[float] = None,
        side: Optional[str] = None,
        left_marking: str = "solid",
        right_marking: str = "solid",
        marking_color: str = "white",
        width_profile: Optional[Sequence[tuple[float, float]]] = None,
        taper: str = "linear",
        height: Optional[tuple[float, float]] = None,
        height_profile: Optional[Sequence[tuple[float, float, float]]] = None,
    ) -> None:
        """`height` is `(inner, outer)` metres off the road surface — a pavement a
        kerb above the carriageway, say — with inner the edge nearer the reference
        line; `height_profile` is `(station, inner, outer)` knots for a lift that
        changes along the road."""
    @property
    def width(self) -> float: ...
    @property
    def width_profile(self) -> list[tuple[float, float]]: ...
    @property
    def height_profile(self) -> list[tuple[float, float, float]]: ...
    @property
    def direction(self) -> str: ...
    @property
    def type_(self) -> str: ...

class LaneRef:
    """A reference to one lane of one road."""

    @property
    def road(self) -> str: ...
    @property
    def index(self) -> int: ...
    @property
    def id(self) -> str: ...

class Road:
    """A handle on a road that has been added to a map."""

    @property
    def id(self) -> str: ...
    @property
    def lane_count(self) -> int: ...
    def lane(self, index: int) -> LaneRef: ...
    def lanes(self) -> list[LaneRef]: ...

class Junction:
    """A handle on a junction."""

    @property
    def id(self) -> str: ...

class Alignment:
    """A road alignment built one piece at a time."""

    def __init__(self, start: Point, heading: float = 0.0) -> None: ...
    def line(self, length: float, rise: float = 0.0) -> None: ...
    def arc(self, length: float, curvature: float, rise: float = 0.0) -> None: ...
    def spiral(
        self, length: float, curvature_end: float, rise: float = 0.0
    ) -> None: ...
    @property
    def point(self) -> Point: ...
    @property
    def heading(self) -> float: ...
    @property
    def curvature(self) -> float: ...

class Pit:
    """An open pit on the map, for drawing the roads into it."""

    @property
    def name(self) -> str: ...
    @property
    def land_cover(self) -> str: ...
    @property
    def rim_height(self) -> float: ...
    @property
    def floor_height(self) -> float: ...
    def ramp(
        self,
        start: float = -90.0,
        grade: float = 0.1,
        clockwise: bool = True,
        width: float = 21.0,
        approach: float = 80.0,
    ) -> list[Point]:
        """The points of the usual ramp: an approach from clear of the rim, then a
        spiral down the wall at `grade` to the floor. Pass them to
        `add_road(points=...)`."""
    def rim(self, spacing: float = 5.0) -> list[Point]: ...

Span = tuple[str, float, float]

class Corridor:
    """A motorway corridor. It puts nothing on the map; `plan()` draws its roads
    and `Map.add_plan()` puts them there."""
    @property
    def name(self) -> str: ...
    @property
    def standard(self) -> dict[str, float]: ...
    def add_interchange(
        self,
        name: str,
        at: float,
        crossroad: Sequence[Point],
        crossroad_lanes: Sequence[Lane],
        kind: str = "diamond",
        side: Optional[str] = None,
        over: bool = True,
        control: str = "signal",
        terminal: float = 80.0,
        reach: float = 320.0,
    ) -> None:
        """`kind` is `diamond`, `half_diamond` (with `side`), `parclo` — a diamond
        whose turns on across the crossroad are loops — `trumpet`, whose
        crossroad stops beyond the motorway on `side` and splits there round a
        loop with nothing at grade, `cloverleaf` — a loop in each quadrant, off
        and on to a collector–distributor road beside each carriageway, which
        needs a `reach` of about 300 m — `directional` (with `side`), where
        another motorway drawn by `crossroad` comes from `side` and ends at this
        one on flyovers stacked three levels high — or `stack`, where another
        motorway drawn by `crossroad` crosses right through, a level over this
        one on a viaduct, and every one of the eight turns has a slip road of
        its own: four quarter turns outside and four flyovers round the middle
        on the third and fourth levels. It needs a `reach` of about 450 m at
        100 km/h, and the crossroad about 860 m each side. Either other
        motorway is built as two carriageways of this corridor's standard,
        `crossroad_lanes` unused. A
        loop is 30 m round whatever the terminal; it needs the terminal about
        76 m out or more (79 m beside three lanes each way), and the default 80 m
        will do. A trumpet's junction on the side its crossroad comes from, and
        the end of a directional's other motorway, are `terminal` out or farther;
        a cloverleaf's junctions and a trumpet's stem end are as near as the
        overpass lets them be."""
    def add_ramp(
        self, name: str, at: float, end: Point, side: str = "right", on: bool = False
    ) -> None: ...
    def plan(self) -> CorridorPlan: ...

class CorridorPlan:
    """A first draft of a corridor's roads, to look at, edit and add."""
    @property
    def roads(self) -> list[dict[str, Any]]: ...
    @property
    def notes(self) -> list[str]: ...
    @property
    def junctions(self) -> list[str]: ...
    @property
    def structures(self) -> list[tuple[str, list[Span]]]: ...
    def set_points(self, name: str, points: Sequence[Point]) -> None: ...

class MapState:
    """A map as it was when `Map.snapshot` was called."""

class Map:
    """A road network under construction."""

    def __init__(
        self,
        name: Optional[str] = None,
        origin: Optional[Point] = None,
        projection: str = "local_cartesian",
        handedness: str = "rht",
        sampling: float = 2.0,
    ) -> None: ...
    def add_road(
        self,
        lanes: Sequence[Lane],
        start: Optional[Point] = None,
        end: Optional[Point] = None,
        points: Optional[Iterable[Point]] = None,
        alignment: Optional[Alignment] = None,
        name: Optional[str] = None,
        type_: str = "town",
        speed_limit_kph: Optional[float] = None,
        superelevation: Optional[Sequence[tuple[float, float]]] = None,
        cross_sections: Optional[Sequence[tuple[float, Sequence[Lane]]]] = None,
        pavement: Optional[Sequence[tuple[float, str]]] = None,
        site: Optional[str] = None,
        form: Optional[str] = None,
        corridor: Optional[str] = None,
        structures: Optional[str] = None,
        private: bool = False,
    ) -> Road:
        """`form` is the road's form of way: `motorway`, `slip_road`,
        `multiple_carriageway`, `single_carriageway`, `parallel_road`,
        `service_road`, `roundabout`. A motorway or slip road crosses nothing on
        the level and has no frontage for a building. `corridor` names the
        corridor the road belongs to: the land is cut and filled to meet it, and
        its structures are chosen from the land. `structures="auto"` has an
        ordinary road's structures chosen from the land the same way: a stretch
        far above it or over water goes on a bridge, one far below it through a
        bored tunnel, and the rest is cut and filled to meet it. `private` is a road
        on private land, whose lanelets are written `location=private`; the lanes a
        junction connects are private when the road they leave is."""
        ...
    def add_junction(self, name: Optional[str] = None) -> Junction: ...
    def connect(
        self,
        a: Road,
        b: Road,
        junction: Optional[Junction] = None,
        ends: tuple[str, str] = ("end", "start"),
    ) -> list[tuple[str, str]]: ...
    def connect_lanes(
        self, from_lane: LaneRef, to_lane: LaneRef, junction: Optional[Junction] = None
    ) -> str: ...
    def add_stop_line(self, lane: LaneRef, end: str = "end", setback: float = 0.0) -> str: ...
    def add_traffic_light(
        self, lane: LaneRef, end: str = "end", height: float = 5.0, setback: float = 0.0
    ) -> str: ...
    def add_traffic_light_seen(
        self, name: str, left: Point, right: Point, height: float, lanes: Sequence[LaneRef]
    ) -> str:
        """A light where one was seen, for the traffic of `lanes`: the ends of its
        housing's lower edge as those who look at it have them, and the housing's own
        height. It stays there whatever becomes of the road."""
    def add_crosswalk_seen(
        self, name: str, left: Sequence[Point], right: Sequence[Point]
    ) -> str:
        """A crossing where one was seen, in a junction as well as on a road: its two edges,
        both from the same kerb to the other. It is over whatever lanes and turns go across
        it, and stays there whatever becomes of the roads."""
    def add_traffic_sign(
        self, lane: LaneRef, code: str, end: str = "end", height: float = 2.5, setback: float = 0.0
    ) -> str: ...
    def add_crosswalk(
        self, road: Road, fraction: float = 0.5, width: float = 4.0
    ) -> str: ...
    def add_traffic_light_rule(
        self,
        lights: Sequence[str],
        lanes: Sequence[LaneRef],
        stop_line: Optional[str] = None,
    ) -> None: ...
    def set_traffic_lights(
        self, lane: LaneRef, lights: Sequence[str], stop_line: Optional[str] = None
    ) -> None:
        """Says which lights and which stop line a lane is under, instead of whatever it was
        under before; with no lights it is under none."""
    def lanes_across(self, from_: Point, to: Point) -> list[tuple[LaneRef, str, float]]:
        """The driving lanes a line painted from one point to the other is across, each with
        the `end` it leaves its road by and the `setback` of the line from there: what
        `add_stop_line` takes. A line in a junction is of the lane that ends before it."""
    def lanes_facing(self, position: Point, looks: tuple[float, float]) -> list[LaneRef]:
        """The driving lanes a traffic light is for, by the middle of its housing's lower
        edge and the way it looks in plan: those of the road it looks at that stop nearest
        before it. None for a light as low as those for people on foot are."""
    def add_right_of_way(
        self,
        right_of_way: Sequence[LaneRef],
        yielding: Sequence[LaneRef],
        stop_line: Optional[str] = None,
    ) -> None: ...
    def add_speed_limit(self, lanes: Sequence[LaneRef], kph: float) -> None: ...
    def validate(self) -> None: ...
    def issues(self) -> list[str]: ...
    def mgrs_grid(self) -> Optional[str]: ...
    def read_warnings(self) -> list[str]: ...
    def write_read_trace(self, path: Optional[str] = None) -> str: ...
    def format_warnings(self) -> list[str]: ...
    def clipgt_warnings(self, scenario: Optional[str] = None) -> list[str]: ...
    def rdshq_warnings(self, scenario: Optional[str] = None) -> list[str]: ...
    def gpudrive_warnings(self, scenario: Optional[str] = None) -> list[str]: ...
    def womd_warnings(self) -> list[str]: ...
    def commonroad_map_warnings(
        self, benchmark_id: Optional[str] = None, elevation: bool = False
    ) -> list[str]: ...
    def commonroad_warnings(
        self,
        benchmark_id: Optional[str] = None,
        author: Optional[str] = None,
        affiliation: Optional[str] = None,
        source: Optional[str] = None,
        date: Optional[str] = None,
        time_step: Optional[float] = None,
        planning_problem: bool = True,
        goal_steps: Optional[int] = None,
        elevation: bool = False,
        light_cycle: Union[str, bool, Sequence[tuple[str, float]], None] = None,
    ) -> list[str]: ...
    def carla_warnings(
        self,
        name: Optional[str] = None,
        package: Optional[str] = None,
        buildings: Optional[str] = None,
        use_carla_materials: Optional[bool] = None,
        kerb_height: Optional[float] = None,
        verge_width: Optional[float] = None,
        ground_extent: Optional[float] = None,
        furniture: Optional[bool] = None,
        sky: Optional[bool] = None,
    ) -> list[str]: ...
    def carla_notices(
        self,
        name: Optional[str] = None,
        package: Optional[str] = None,
        buildings: Optional[str] = None,
        use_carla_materials: Optional[bool] = None,
        kerb_height: Optional[float] = None,
        verge_width: Optional[float] = None,
        ground_extent: Optional[float] = None,
        furniture: Optional[bool] = None,
        sky: Optional[bool] = None,
    ) -> list[dict[str, Any]]:
        """`carla_warnings`, each as its `code`, `severity`, `about` and `message`."""
    def osm_warnings(self) -> list[str]: ...
    def sumo_warnings(self) -> list[str]: ...
    def sumo_lane_ids(self) -> list[tuple[str, str]]: ...
    def export_ir(self, path: str) -> None: ...
    def export_proto(self, path: str, curve_samples: bool = True) -> None:
        """The map as the IR itself, in Protocol Buffers: nothing lost, and readable
        by `read_proto` or by any program compiled against `proto_schema()`."""
    def export_opendrive(
        self,
        path: str,
        trace: bool = True,
        crg: bool = False,
        crg_increment: float = 0.05,
        crg_lateral_increment: float | None = None,
        crg_friction: bool = True,
    ) -> None:
        """Writes OpenDRIVE; with `crg=True`, OpenCRG files beside it for every
        road with surface features."""
    def export_lanelet2(self, path: str, trace: bool = True) -> None: ...
    def export_osm(self, path: str, trace: bool = True) -> None: ...
    def export_sumo(
        self,
        directory: str,
        trace: bool = True,
        curve_lateral_acceleration: float | None = None,
        cycle_on_sidewalks: bool = False,
    ) -> str: ...
    def export_clipgt(
        self,
        directory: str,
        scenario: Optional[str] = None,
        clip_id: Optional[str] = None,
        frame_rate: Optional[float] = None,
        speed: Optional[float] = None,
        route: Optional[Sequence[str]] = None,
        trace: bool = True,
    ) -> str: ...
    def export_rdshq(
        self,
        directory: str,
        scenario: Optional[str] = None,
        clip_id: Optional[str] = None,
        frame_rate: Optional[float] = None,
        speed: Optional[float] = None,
        route: Optional[Sequence[str]] = None,
        trace: bool = True,
    ) -> str:
        """The map as an RDS-HQ clip under `directory`, the dataset root: one
        `<clip id>.tar` in each of `3d_lanes/`, `pose/`, `ftheta_intrinsic/` and the
        rest. Takes the same scenario as `export_clipgt`; returns the clip id."""
    def export_gpudrive(
        self,
        path: str,
        scenario: Optional[str] = None,
        name: Optional[str] = None,
        scenario_id: Optional[str] = None,
        steps: Optional[int] = None,
        time_step: Optional[float] = None,
        speed: Optional[float] = None,
        route: Optional[Sequence[str]] = None,
        trace: bool = True,
    ) -> None: ...
    def export_womd(
        self,
        path: str,
        scenario_id: Optional[str] = None,
        steps: Optional[int] = None,
        time_step: Optional[float] = None,
        current_time_index: Optional[int] = None,
        trace: bool = True,
    ) -> None:
        """Writes a TFRecord file holding one Waymo Open Motion `Scenario`."""
    def export_commonroad_map(
        self,
        path: str,
        benchmark_id: Optional[str] = None,
        author: Optional[str] = None,
        affiliation: Optional[str] = None,
        source: Optional[str] = None,
        date: Optional[str] = None,
        elevation: bool = False,
        trace: bool = True,
    ) -> None:
        """Writes the map alone as a CommonRoad 2024 `CommonRoadMap` protocol buffer."""
    def export_commonroad(
        self,
        path: str,
        benchmark_id: Optional[str] = None,
        author: Optional[str] = None,
        affiliation: Optional[str] = None,
        source: Optional[str] = None,
        date: Optional[str] = None,
        time_step: Optional[float] = None,
        planning_problem: bool = True,
        goal_steps: Optional[int] = None,
        elevation: bool = False,
        light_cycle: Union[str, bool, Sequence[tuple[str, float]], None] = None,
        trace: bool = True,
    ) -> None:
        """Writes a CommonRoad 2020a XML scenario: lanelets, signs, lights, intersections and a planning problem."""
    def export_carla(
        self,
        directory: str,
        name: Optional[str] = None,
        package: Optional[str] = None,
        buildings: Optional[str] = None,
        use_carla_materials: Optional[bool] = None,
        kerb_height: Optional[float] = None,
        verge_width: Optional[float] = None,
        ground_extent: Optional[float] = None,
        carla_root: Optional[str] = None,
        engine: Optional[str] = None,
        sun_altitude: Optional[float] = None,
        sun_azimuth: Optional[float] = None,
        trace: bool = True,
        levels: bool = False,
        textures: Optional[str] = None,
        sky: Optional[bool] = None,
    ) -> dict[str, Any]: ...
    def meshes(
        self,
        name: Optional[str] = None,
        buildings: Optional[str] = None,
        furniture: Optional[bool] = None,
        elements: Optional[Sequence[str]] = None,
        classes: Optional[Sequence[str]] = None,
        region: Optional[tuple[float, float, float, float]] = None,
        tile_size: Optional[float] = None,
        assets: bool = False,
    ) -> list[Mesh]:
        """The meshes of the map's 3D scene: the triangles `export_carla` writes, each
        with what it is and which IR elements it draws. All, or those of `elements`, of
        `classes` and touching `region`, `(west, south, east, north)`; cut into tiles;
        with the assets' own. Kept until the map is edited. With tiles and a region, on
        fixed ground, no land is generated that is not there."""
    def meshes_since(
        self,
        seen: Optional[Seen],
        region: Optional[tuple[float, float, float, float]] = None,
        tile_size: Optional[float] = None,
    ) -> tuple[Seen, list[str], list[Mesh]]:
        """The IDs of the meshes there are, and those meshes that are not among the `seen`
        of another time as they are now; and what to give the next time."""
    surface_revision: int
    revision: int
    editable: bool
    def roads(self) -> list[Road]:
        """Every road that was put on the map, as `add_road` returned it: what to
        `connect` and to add to, for a map that was taken up again."""
    def road(self, road: str) -> Road: ...
    def junctions(self) -> list[Junction]: ...
    def junction(self, junction: str) -> Junction: ...
    def snapshot(self) -> MapState:
        """The map as it is, to `restore` it to: next to nothing however large it is."""
    def restore(self, state: MapState) -> None:
        """Makes the map what it was, with what had been generated from it."""
    def construction(self) -> str:
        """What the map was asked to be, as JSON for `read_construction`. Refused for a
        map that is not `editable`."""
    def update_road(
        self,
        road: Road | str,
        lanes: Optional[Sequence[Lane]] = None,
        start: Optional[Point] = None,
        end: Optional[Point] = None,
        points: Optional[Sequence[Point]] = None,
        alignment: Optional[Alignment] = None,
        elevation: Optional[Sequence[tuple[float, float]]] = None,
        elevation_radius: float = 0.0,
        speed_limit_kph: Optional[float] = None,
        superelevation: Optional[Sequence[tuple[float, float]]] = None,
        cross_sections: Optional[Sequence[tuple[float, Sequence[Lane]]]] = None,
        pavement: Optional[Sequence[tuple[float, str]]] = None,
        private: Optional[bool] = None,
    ) -> None:
        """Changes a road where it is; what is not given stays, and so do the IDs."""
    def update_lane(
        self,
        lane: str,
        width: float | Sequence[tuple[float, float]] | None = None,
        height: Optional[tuple[float, float]] = None,
    ) -> None:
        """Changes one lane's width, one or `(station, metres)` pairs, or its height."""
    def remove_road(self, road: Road | str) -> list[str]:
        """Takes a road off the map with what is nothing without it; returns the IDs of
        the objects that went."""
    def disconnect(self, a: Road | str, b: Road | str) -> int:
        """Takes what joins two roads away; returns how many movements there were."""
    def update_object(
        self,
        object_id: str,
        height: Optional[float] = None,
        setback: Optional[float] = None,
        station: Optional[float] = None,
        width: Optional[float] = None,
        position: Optional[Point] = None,
    ) -> None:
        """Changes a stop line, light, sign, crossing or barrier where it is. `position`
        is of a light or a crossing that was put where it was seen."""
    def remove_object(self, object_id: str) -> None: ...
    def remove_building(self, building: str) -> None: ...
    def remove_surface_feature(self, feature: str) -> None: ...
    def set_ground_points(
        self,
        points: Sequence[Point],
        breaklines: Optional[Sequence[Sequence[Point]]] = None,
    ) -> None:
        """States the ground as it was measured: the land goes through these."""
    def fix_ground(self, fixed: bool = True) -> None:
        """Keeps the land's points where they are when the map grows or shrinks."""
    def timings(self) -> dict[str, Any]:
        """How long each stage of generating the map took the last time: `seconds` by the
        stage's name. `kept` is how many `parts` each thing that is kept in parts has, and
        how many were `made` anew then."""
    def element_digests(self) -> dict[str, str]:
        """A digest of every element by its ID, to compare two states of a map by."""
    def set_surface(self, **settings: float) -> None:
        """Sets how the roads' surface is built, in metres, in every scene of the map and
        everything it is exported to: `kerb_height`, `gutter_width`, `marking_width`, `marking_rise`, `dash_on`,
        `dash_off`, `crosswalk_bar`, `crosswalk_gap`, `stop_line_depth`, `verge_width`,
        `ground_extent`, `ground_cell`, `relief_cell`; and `ground_fixed`, which is
        `fix_ground`'s, true or false."""
    def surface(self) -> dict[str, float]:
        """Every setting `set_surface` takes, as it is."""
    def set_scene(
        self,
        buildings: Optional[bool] = None,
        furniture: Optional[bool] = None,
        like: Optional[Map] = None,
    ) -> None:
        """Whether the generated buildings are drawn, and the lights and signs: in every
        scene of the map and everything it is exported to. Or all of `scene()` as it is of
        another map, the one it is to be drawn `like`."""
    def scene(self) -> dict[str, Any]:
        """How the map is drawn: its `surface`, `buildings`, `furniture`, `looks`, `overlays`
        and `environment`."""
    def set_look(
        self,
        target: str,
        color: Optional[tuple[float, float, float]] = None,
        roughness: Optional[float] = None,
        metallic: Optional[float] = None,
        image: Optional[str] = None,
        normal_image: Optional[str] = None,
        roughness_image: Optional[str] = None,
        uv_scale: Optional[float] = None,
        metallic_image: Optional[str] = None,
        emission_image: Optional[str] = None,
        opacity_image: Optional[str] = None,
    ) -> None:
        """What a surface looks like, in every scene of the map and in CARLA's package, and
        without changing its shape. `target` is one of `mesh_materials`, one of
        `semantic_classes`, or the ID of an element or an asset; the last of those that says
        something wins. Nothing given takes the look away."""
    def looks(self) -> dict[str, dict[str, Any]]: ...
    def set_overlay(
        self,
        overlay_id: str,
        image: Optional[str] = None,
        position: Optional[Sequence[float]] = None,
        size: Optional[tuple[float, float]] = None,
        heading: float = 0.0,
        opacity: float = 1.0,
        roughness: Optional[float] = None,
        classes: Optional[Sequence[str]] = None,
        elements: Optional[Sequence[str]] = None,
        reach: float = 2.0,
        normal: Optional[tuple[float, float, float]] = None,
        normal_image: Optional[str] = None,
        roughness_image: Optional[str] = None,
        metallic_image: Optional[str] = None,
        emission_image: Optional[str] = None,
        opacity_image: Optional[str] = None,
    ) -> None:
        """Lays a picture on the ground, or with a `normal` on a wall: dirt, a patch, a tyre
        mark. The same `overlay_id` again is the same overlay, changed."""
    def remove_overlay(self, overlay_id: str) -> None: ...
    def overlays(self) -> dict[str, dict[str, Any]]: ...
    def set_environment(self, environment: Union[Environment, str]) -> None:
        """The sky, the sun and the air the map is seen in: an `Environment` or the name of
        a preset."""
    def environment(self) -> Environment: ...
    def export_pointcloud_map(
        self,
        directory: str,
        name: Optional[str] = None,
        buildings: Optional[str] = None,
        kerb_height: Optional[float] = None,
        verge_width: Optional[float] = None,
        ground_extent: Optional[float] = None,
        spacing: Optional[float] = None,
        cell_size: Optional[float] = None,
        scope: str = "scene",
    ) -> dict[str, Any]:
        """Autoware's divided point-cloud map, of the whole `scene`, or of the `road` with
        its kerbs and pavements alone."""
    def to_gpudrive_json(
        self,
        scenario: Optional[str] = None,
        name: Optional[str] = None,
        scenario_id: Optional[str] = None,
        steps: Optional[int] = None,
        time_step: Optional[float] = None,
        speed: Optional[float] = None,
        route: Optional[Sequence[str]] = None,
    ) -> str: ...
    def to_womd_bytes(
        self,
        scenario_id: Optional[str] = None,
        steps: Optional[int] = None,
        time_step: Optional[float] = None,
        current_time_index: Optional[int] = None,
    ) -> bytes:
        """One serialized `waymo.open_dataset.Scenario`, not framed as a TFRecord."""
    def to_commonroad_map_bytes(
        self,
        benchmark_id: Optional[str] = None,
        author: Optional[str] = None,
        affiliation: Optional[str] = None,
        source: Optional[str] = None,
        date: Optional[str] = None,
        elevation: bool = False,
    ) -> bytes:
        """One serialized CommonRoad 2024 `CommonRoadMap` message."""
    def to_commonroad_xml(
        self,
        benchmark_id: Optional[str] = None,
        author: Optional[str] = None,
        affiliation: Optional[str] = None,
        source: Optional[str] = None,
        date: Optional[str] = None,
        time_step: Optional[float] = None,
        planning_problem: bool = True,
        goal_steps: Optional[int] = None,
        elevation: bool = False,
        light_cycle: Union[str, bool, Sequence[tuple[str, float]], None] = None,
    ) -> str: ...
    def to_opendrive_xml(self) -> str: ...
    def to_lanelet2_osm(self) -> str: ...
    def to_osm_xml(self) -> str: ...
    def generate_buildings(
        self,
        enabled: bool = True,
        rules: Optional[str] = None,
        seed: int = 0,
    ) -> None: ...
    def add_pit(
        self,
        name: str = "pit",
        centre: Point = (0.0, 0.0, 0.0),
        heading: float = 0.0,
        floor: tuple[float, float] = (220.0, 140.0),
        benches: int = 6,
        bench_height: float = 12.0,
        bench_width: float = 10.0,
        face_angle: float = 70.0,
        site: Optional[str] = None,
    ) -> Pit:
        """Puts an open pit on the map: a floor and benches stepped up from it to
        the rim at `centre`'s height. Lays out no road: draw the roads into it with
        `add_road`; `Pit.ramp()` gives the points of the usual spiral ramp."""
    def add_heap(
        self,
        kind: str,
        centre: Point,
        radius: float,
        height: float,
        repose: float = 37.0,
        name: Optional[str] = None,
        site: Optional[str] = None,
    ) -> str:
        """Puts a heap of `kind` (`waste_dump`, `stockpile`) on the map; returns
        its land cover's id. `name` defaults to `kind`, so two heaps of one kind
        need names of their own."""
    def add_pad(
        self,
        outline: Sequence[Point],
        buildings: Optional[str] = None,
        seed: int = 0,
        name: str = "pad",
        site: Optional[str] = None,
    ) -> str:
        """Puts a levelled yard on the map, with `buildings` (a preset or a grammar)
        on lots along the roads beside it; returns its land cover's id."""
    @property
    def name(self) -> Optional[str]: ...
    @property
    def origin(self) -> tuple[float, float, float]: ...
    @property
    def projection(self) -> str: ...
    def to_wgs84(self, points: Sequence[Point]) -> list[Point]: ...
    def from_wgs84(self, points: Sequence[Point]) -> list[Point]: ...
    def to_autoware(self, points: Sequence[Point]) -> list[Point]:
        """Into the frame of the Lanelet2 nodes' `local_x`, `local_y`, `ele`."""
    def from_autoware(self, points: Sequence[Point]) -> list[Point]: ...
    #: The folder that the names of the models' files and of the looks' pictures are found
    #: from. Set it before them: what is named already is looked for in the new one.
    asset_root: str
    def add_asset(
        self,
        asset_id: str,
        file: str,
        elements: Optional[Sequence[str]] = None,
        position: Optional[Point] = None,
        heading: Optional[float] = None,
        orientation: Optional[tuple[float, float, float, float]] = None,
        scale: float | tuple[float, float, float] | None = None,
        semantic_class: Optional[str] = None,
        mode: Optional[str] = None,
        component: Optional[str] = None,
        collision: Optional[str] = None,
        attachment: Optional[Union[Attachment, Sequence[Attachment]]] = None,
        version: Optional[str] = None,
        method: Optional[str] = None,
        source: Optional[str] = None,
        observations: Optional[Sequence[str]] = None,
        levels: Optional[dict[str, str]] = None,
        parts: Optional[dict[str, str]] = None,
    ) -> str:
        """Puts a 3D model on the map: a .glb, .gltf or .obj in metres, its foot at
        the origin, z up, +x the way it faces. `mode` is `replace` — nothing is
        generated for `elements` — or `add`. The pose of the model of one element
        is `brief`'s where it is left out. `component` is the part of it the model is
        of: `pole`, `arm`, `head` or `lamps` of a light, `pole` or `plate` of a sign.
        `attachment` is how it meets the ground. The last four say where it came from. `levels` has
        the files of plainer models of it, by `middle`, `low` and `proxy`. `parts` says which
        of `elements` a part of it is, by `material:` or `node:` and its name in the file."""
    def update_asset(
        self,
        asset_id: str,
        file: Optional[str] = None,
        elements: Optional[Sequence[str]] = None,
        position: Optional[Point] = None,
        heading: Optional[float] = None,
        orientation: Optional[tuple[float, float, float, float]] = None,
        scale: float | tuple[float, float, float] | None = None,
        semantic_class: Optional[str] = None,
        mode: Optional[str] = None,
        component: Optional[str] = None,
        collision: Optional[str] = None,
        attachment: Optional[Union[Attachment, Sequence[Attachment]]] = None,
        version: Optional[str] = None,
        method: Optional[str] = None,
        source: Optional[str] = None,
        observations: Optional[Sequence[str]] = None,
        levels: Optional[dict[str, str]] = None,
        parts: Optional[dict[str, str]] = None,
    ) -> None: ...
    def remove_asset(self, asset_id: str) -> None: ...
    def assets(self) -> list[dict[str, Any]]: ...
    def asset(self, asset_id: str) -> dict[str, Any]: ...
    def asset_model(self, asset_id: str) -> dict[str, Any]:
        """What the asset's file has: `files`, `materials`, `triangles` and `bounds`."""
    def asset_meshes(
        self,
        assets: Optional[Sequence[str]] = None,
        region: Optional[tuple[float, float, float, float]] = None,
    ) -> list[Mesh]:
        """The assets' meshes, where they stand, each followed by the one that joins
        it to the ground if one does: what completes `meshes`. All, or those of
        `assets` that touch `region`."""
    def asset_states(
        self, region: Optional[tuple[float, float, float, float]] = None
    ) -> list[dict[str, Any]]:
        """`assets`' values once joined to the ground, with `file`, `bounds`, `grounds`
        and the digests `join` and `draped`: what tells whether one has changed.
        Of all, or of those that touch `region`."""
    def contacts(self) -> dict[str, dict[str, Any]]:
        """How each asset meets the ground: `gap`, `position`, `grounds`, `joined`,
        `mode`, and in `anchors` how each of its attachments came out: `name`, `mode`,
        `target`, `position`, `gap`, `left`, `outcome`."""
    def inspect_joins(
        self,
        assets: Optional[list[str]] = None,
        floating: float = 0.05,
        sunk: float = 0.3,
        crack: float = 0.005,
        fold: float = 45.0,
        flicker: float = 0.002,
        clearance: float = 4.5,
        overlap: float = 0.05,
    ) -> list[dict[str, Any]]:
        """What is wrong with how the assets stand: `asset`, `kind`, `value`, `limit`,
        `position`, `attachment`, `with`."""
    def generation(self, element: str) -> str:
        """`procedural`, `explicit` or `hybrid`."""
    def brief(
        self, element: str, component: Optional[str] = None
    ) -> Optional[dict[str, Any]]:
        """What modelling `element` takes: `kind`, `semantic_class`, `position`,
        `heading`, `low`, `high`, `outline`."""
    def set_evidence(
        self,
        element: str,
        kind: str,
        confidence: Optional[float] = None,
        source: Optional[str] = None,
    ) -> None:
        """Says an element was `observed` or `inferred`."""
    def evidence(self) -> dict[str, dict[str, Any]]: ...
    def set_marking_style(
        self,
        lane: str,
        side: str,
        width: Optional[float] = None,
        dash: Optional[tuple[float, float]] = None,
        offset: float = 0.0,
        phase: Optional[float] = None,
    ) -> None:
        """How one boundary's line is painted; the boundary itself stays."""
    def add_building(
        self,
        name: str,
        outline: Sequence[Point],
        height: float,
        kind: str = "building",
        roof: str = "flat",
        roof_height: float = 0.0,
        roof_direction: float = 0.0,
        levels: Optional[int] = None,
        road: Optional[str] = None,
        station: float = 0.0,
        side: str = "right",
    ) -> str:
        """Stands a building on `outline`; returns its id."""
    def add_barrier(self, lane: LaneRef, kind: str = "berm", height: float = 1.5) -> str:
        """Stands a barrier along the whole of `lane`; returns the object's id."""
    def add_surface_feature(
        self,
        road: Road | str,
        kind: str,
        station: float,
        length: float,
        offset: float = 0.0,
        width: float | None = None,
        depth: float | None = None,
        height: float | None = None,
        track: float = 1.8,
        trough: float = 0.6,
        bump: str = "hump",
        profile: str | None = None,
        ramp: float = 1.0,
        roughness_class: str = "C",
        seed: int = 0,
    ) -> str:
        """Puts a rut, pothole, puddle, bump or roughness on a road; returns its id."""
    def add_rut_along(
        self,
        lane: LaneRef,
        path: list[tuple[float, float]],
        depth: float = 0.025,
        track: float = 1.8,
        trough: float = 0.6,
    ) -> str:
        """Ruts along `[(station, offset from the lane's middle), ...]`; returns the id."""
    def surface_features(
        self,
    ) -> list[tuple[str, str, str, float, float, float, float]]: ...
    def surface_displacement(
        self, road: str, station: float, offset: float
    ) -> tuple[float, float]: ...
    def generate_land(
        self,
        enabled: bool = True,
        relief: float = 6.0,
        cell: float = 10.0,
        margin: float = 150.0,
        wavelength: float = 180.0,
        seed: int = 0,
    ) -> None:
        """States the land round the map's roads as a TIN, shaped by every pit,
        heap and pad on the map. A pit, heap or pad turns it on with these defaults,
        and `enabled=False` does not turn it off then: such a map always has land."""
    def add_bridge(
        self,
        spans: Sequence[Span],
        form: str = "bridge",
        material: str = "concrete",
        deck_depth: Optional[float] = None,
        pier_spacing: float = 40.0,
        name: Optional[str] = None,
    ) -> None:
        """A bridge under `[(road, from, to), ...]`; `form` is `bridge`, `viaduct`
        or `overpass`."""
        ...
    def add_tunnel(
        self,
        spans: Sequence[Span],
        form: str = "bored",
        clear_height: float = 5.0,
        lining: float = 0.6,
        lighting: bool = True,
        name: Optional[str] = None,
    ) -> None:
        """A tunnel round `[(road, from, to), ...]`; `form` is `bored`,
        `cut_and_cover` or `underpass`."""
        ...
    def add_interchange(
        self, name: str, kind: str, junctions: Sequence[str], roads: Sequence[str] = ...
    ) -> str: ...
    def add_hill(
        self, crest: Sequence[Point], width: float, height: float, name: str = "hill"
    ) -> None: ...
    def add_river(
        self,
        centre: Sequence[Point],
        width: float,
        depth: float,
        bank_slope: float = 2.0,
        name: str = "river",
        site: Optional[str] = None,
    ) -> str: ...
    def add_corridor(
        self,
        name: str,
        centre: Sequence[Point],
        design_speed: float = 100.0,
        profile: Optional[Sequence[tuple[float, float]]] = None,
        lanes: int = 2,
        structures: str = "auto",
        elevated: Optional[Sequence[tuple[float, float]]] = None,
        elevated_height: float = 9.0,
        sunken: Optional[Sequence[tuple[float, float]]] = None,
        sunken_depth: float = 10.0,
        end_transition: Optional[float] = None,
        shared_deck: bool = False,
        urban: Optional[str] = None,
    ) -> Corridor: ...
    def add_plan(self, plan: CorridorPlan) -> list[str]: ...
    def generation_notes(self) -> list[str]: ...
    def structure_ids(self) -> list[str]: ...
    def structure(self, structure: str) -> dict[str, Any]: ...
    def grade_separations(self) -> list[dict[str, Any]]: ...
    def interchange_ids(self) -> list[str]: ...
    def interchange(self, interchange: str) -> dict[str, Any]: ...
    def road_form(self, road: str) -> str: ...
    def road_structures(self, road: str) -> list[tuple[float, float, str]]: ...
    def site_ids(self) -> list[str]: ...
    def site(self, site: str) -> dict[str, Any]: ...
    def tin_surface_ids(self) -> list[str]: ...
    def tin_mesh(self, surface: str) -> tuple[list[Point], list[tuple[int, int, int]]]: ...
    def tin_breaklines(self, surface: str) -> list[tuple[str, str, list[Point]]]: ...
    def terrain_height(self, x: float, y: float) -> Optional[float]: ...
    def land_cover_ids(self) -> list[str]: ...
    def land_cover(self, cover: str) -> dict[str, Any]: ...
    def road_pavement(self, road: str) -> list[tuple[float, str]]: ...
    def building_ids(self) -> list[str]: ...
    def building_kind(self, building: str) -> str: ...
    def building_frontage(self, building: str) -> Optional[tuple[str, str, float]]: ...
    def building_parts(self, building: str) -> list[str]: ...
    def building_footprint(self, part: str) -> list[Point]: ...
    def building_part_shape(
        self, part: str
    ) -> tuple[float, float, str, float, float, int]: ...
    def building_part_kind(self, part: str) -> Optional[str]: ...
    def building_shell(self, part: str) -> list[list[Point]]: ...
    def road_ids(self) -> list[str]: ...
    def objects(self) -> list[dict[str, Any]]:
        """The stop lines, crosswalks, signs, lights and barriers: `id`, `kind`, `code`,
        `lanes`, and `lines`, of points: one point, one line, or a crosswalk's two edges. A light has the
        `height` of its housing, whose lower edge the line is."""
    def lane_ids(self) -> list[str]: ...
    def connections(self) -> list[tuple[str, str]]: ...
    def successors(self, lane: str) -> list[str]: ...
    def lane_centerline(self, lane: str) -> list[Point]: ...
    def lane_road(self, lane: str) -> str: ...
    def lane_type(self, lane: str) -> str:
        """What a lane is for: `driving`, `shoulder`, `sidewalk`, ..."""
    def road_junction(self, road: str) -> Optional[str]:
        """The junction a road is a way through, or `None` for any other road."""
    def lane_boundaries(self, lane: str) -> tuple[list[Point], list[Point]]:
        """A lane's two edges, `(left, right)`, in travel order."""
    def reference_line(self, road: str) -> list[tuple[float, Point]]:
        """A road's reference line, as `(station, point)`."""

class Attachment:
    """How an asset is joined, at one place, to the ground or to something else:
    `snap_to_surface`, `extend_to_surface`, `foundation`, `blend_surface`,
    `project_to_surface`, `trim_to_surface`, `fill_gap`, `stitch_boundary`, `transition`
    or `mark`. `target` is a kind of surface or an ID, `asset/x#name` a place of one."""

    def __init__(
        self,
        mode: str,
        target: str = "ground",
        anchor: Optional[Point] = None,
        outline: Optional[Sequence[tuple[float, float]]] = None,
        width: Optional[float] = None,
        depth: Optional[float] = None,
        tolerance: float = 0.0,
        cut: Optional[bool] = None,
        color: Optional[tuple[float, float, float]] = None,
        name: Optional[str] = None,
        toward: Optional[Point] = None,
    ) -> None: ...
    def to_dict(self) -> dict[str, Any]: ...

class Seen:
    """What `Map.meshes_since` told of."""

class Mesh:
    """One mesh of the map's scene, in the map's frame: metres, right-handed, x east,
    y north, z up."""

    id: str
    digest: str
    bounds: tuple[Point, Point]
    tile: Optional[tuple[int, int]]
    grounds: list[str]
    name: str
    semantic_class: str
    semantic_id: int
    elements: list[str]
    generation: str
    asset: Optional[str]
    vertex_count: int
    triangle_count: int
    vertices: list[Point]
    triangles: list[tuple[int, int, int]]
    uvs: list[tuple[float, float]]
    materials: list[str]
    material_colors: list[tuple[float, float, float, float]]
    material_indices: list[int]
    element_indices: list[int]
    def material_images(self) -> list[Optional[bytes]]:
        """The picture of each of `materials` that an asset brings."""
    def arrays(self) -> dict[str, Any]:
        """The mesh as numpy arrays: `vertices`, `normals`, `uvs`, `triangles`,
        `materials`, `elements`."""
    def vertex_bytes(self) -> bytes:
        """`vertices` as little-endian float64."""
    def normal_bytes(self) -> bytes:
        """A unit normal per vertex, as little-endian float64."""
    def uv_bytes(self) -> bytes:
        """`uvs` as little-endian float64."""
    def triangle_bytes(self) -> bytes:
        """`triangles` as little-endian uint32."""
    def material_bytes(self) -> bytes:
        """`material_indices` as little-endian int32."""
    def element_bytes(self) -> bytes:
        """`element_indices` as little-endian int32: -1 where no element is stated."""
    def simplified(self, share: float, error: float, edges: bool = True) -> Mesh:
        """With no more than `share` of its triangles, or as few as leave its surface
        within about `error` metres; with `edges`, its open edges as they are."""

class Trace:
    """The IR dump and trace files of one map, joined.

    Every file has to come from the same map, and every file a trace describes has
    to be unchanged since the trace was written.
    """

    def __init__(self, check_files: bool = True) -> None: ...
    @staticmethod
    def load(*paths: str, check_files: bool = True) -> "Trace":
        """IR dumps, trace files and a SUMO `.net.xml` (after the SUMO trace)."""
    def add(self, path: str) -> None: ...
    def add_sumo_net(self, path: str) -> tuple[int, int]:
        """Traces netconvert's internal lanes; returns (traced, untraced)."""
    def formats(self) -> list[str]: ...
    def to_ir(self, format: str, element: int | str) -> list[dict[str, Any]]:
        """`{"ir", "ref", "rel", "role"}` for each IR element `element` came from."""
    def from_ir(self, ir: str, format: str) -> list[dict[str, Any]]: ...
    def translate(
        self, format: str, element: int | str, to: str
    ) -> list[dict[str, Any]]:
        """`{"ref", "ir", "rel", "role", "via"}` for each element of `to`."""
    def neighbours(self, ir: str) -> list[str]: ...

def measure(
    vertices: bytes, triangles: bytes, points: bytes
) -> tuple[bytes, bytes, bytes, bytes]:
    """How far points are from a surface, `(distances, triangles, heights, under)`:
    what `roadgen.evaluate.Surface` is made with."""

def seen(
    vertices: bytes,
    triangles: bytes,
    width: int,
    height: int,
    lens: Optional[tuple[float, float, float, float, float]] = None,
) -> tuple[bytes, bytes]:
    """Which triangle is seen at each pixel of a picture, and how far away it is:
    what `roadgen.appearance` is made with."""

def model_digest(file: str) -> str:
    """The digest of a model, of all the files it is in: what `Map.add_asset` keeps."""

def model_files(file: str) -> list[dict[str, Any]]:
    """The files a model is in, `file` first and then those it names, each with its
    `name`, `path` and whether it is `there`."""

def building_presets() -> list[str]:
    """The names of the built-in building rule sets."""

def building_rules(name: Optional[str] = None) -> str:
    """A built-in rule set, as the CGA grammar it is; the default one with no name."""

def read_opendrive(
    path: str,
    sampling: float = 2.0,
    origin: Optional[Point] = None,
    projection: str = "local_cartesian",
) -> Map:
    """The OpenDRIVE file at `path`, read as a map that exports like any other and
    cannot be added to. `Map.read_warnings()` says what the file stated that the map
    could not keep, including each link it dropped because the lanes it joins do not
    meet or do not exist. The map is validated to the file's precision (a
    centimetre), not the millimetre a generated map is held to."""

def read_lanelet2(
    path: str, sampling: float = 2.0, handedness: Optional[str] = None
) -> Map:
    """The Autoware Lanelet2 file at `path`, read as a map that exports like any other
    and cannot be added to. The file has no roads, so they and the junctions are worked
    out from which lanelets share a bound and which follow one another. `handedness`
    is `"right"` or `"left"`, for a map with no two-way road to read it off. Traffic
    lights, stop signs, stop lines and right of way come with the lanes, crosswalks do
    not yet; `Map.read_warnings()` says what was left out or moved."""

def read_plateau(
    paths: Union[str, Sequence[str]],
    area: Optional[tuple[float, float, float]] = None,
    sampling: float = 2.0,
    resolution: float = 0.5,
    origin: Optional[Point] = None,
    projection: str = "utm",
    roads: bool = True,
    buildings: bool = True,
    terrain: bool = True,
    models: Optional[str] = None,
    furniture: bool = True,
    vegetation: bool = True,
) -> Map:
    """Project PLATEAU CityGML, read as a map that exports like any other and can be
    edited as one that was built here. `paths` is a file or a folder, or several; of a folder only the files
    `area`, `(latitude, longitude, radius in metres)`, is in are opened.

    Buildings and land are copied. The model says which ground is road and nothing of
    lanes, so the roads, their lanes and the turns are worked out from its shape, laid
    on cells of `resolution` metres; `Map.read_warnings()` says what was decided.

    With `models`, a folder, each building's LOD2 faces and the pictures on them are
    written there as a glTF file that is drawn in place of the map's own block, and the
    folder becomes the map's `asset_root`. So is each piece of street furniture, tree and
    bed of plants, where a city has them in the model.

    Of the furniture, stop lines and crossings are put on the lanes they are drawn across,
    and each traffic light for vehicles is hung where it is for the lanes it looks at,
    with or without `models`. Signs are models only: the model does not say what is on them.

    After an edit the land is brought to the roads again and they are given their bridges
    again. The land itself is the survey's: `set_ground_points`, `generate_land` and what
    else shapes it are refused, unless `terrain` was false."""

def read_proto(path: str) -> Map:
    """The IR document at `path`, as written by `Map.export_proto` or by any other
    program to the same schema, read as a map that exports like any other and
    cannot be added to. A map first read from OpenDRIVE is validated as it was then,
    to the file's precision."""

def read_construction(text: str) -> Map:
    """The map `Map.construction` wrote down, to go on editing. Set its `asset_root`."""

def mesh_materials() -> dict[str, dict[str, Any]]:
    """Every material a mesh may name: colour, roughness and texture."""

def semantic_classes() -> dict[str, int]:
    """Every semantic class and its number in CARLA's segmentation."""

def proto_schema() -> dict[str, str]:
    """The IR's Protocol Buffers schema, `{import path: source}`, for `protoc`."""

def render_opendrive(path: str) -> str:
    """The OpenDRIVE file at `path`, drawn as an SVG document."""

def render_sumo(directory: str) -> str:
    """The SUMO plain-XML network in `directory`, drawn as an SVG document."""

def render_clipgt(directory: str) -> str:
    """The ClipGT clip in `directory`, drawn as an SVG document."""

def render_gpudrive(path: str) -> str:
    """The GPUDrive scene at `path`, drawn as an SVG document."""

def render_carla(path: str) -> str:
    """The FBX at `path`, drawn as an SVG document.

    Coloured by the semantic class CARLA will give each mesh, worked out from the
    mesh's name the way CARLA works it out.
    """
