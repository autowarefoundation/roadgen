//! A lane read from Lanelet2 never runs backwards in the OpenDRIVE it is written
//! to. OpenDRIVE places a lane edge `t` off its road's reference line, and where
//! the line bends towards the edge at a curvature `κ` with `κt ≥ 1` the edge folds
//! back on itself: a loop in the lane, and a lane whose `s` runs backwards along
//! the ground. A Lanelet2 map has no reference line, so the reader draws one, and
//! it has to be one no lane folds off.
//!
//! The map here is drawn the ways a real one is and the reader has to cope with:
//! a wide one-way road round a sharp corner, with vertices a few tenths of a metre
//! apart and a centimetre out, whose lanelets end askew to the road they go on
//! into.

use ll2_projection::utmups;
use roadgen_core::validation::lane_folds;
use roadgen_lanelet2::read::{from_osm_xml, ReadOptions};

/// A Lanelet2 document of one-way lanelets side by side, each list of bounds
/// left to right in metres east and north, the lanelets of one list going on into
/// the next list's.
fn document(strips: &[Vec<Vec<(f64, f64)>>]) -> String {
    let (zone, northern, x0, y0) = utmups::forward(35.6, 139.7).unwrap();
    let mut nodes = String::new();
    let mut ways = String::new();
    let mut relations = String::new();
    let mut next = 1;
    let mut id = || {
        next += 1;
        next
    };
    let mut node_at = std::collections::HashMap::<(i64, i64), i64>::new();
    let mut node = |nodes: &mut String, (x, y): (f64, f64), id: &mut dyn FnMut() -> i64| {
        let key = ((x * 1e6).round() as i64, (y * 1e6).round() as i64);
        *node_at.entry(key).or_insert_with(|| {
            let (lat, lon) = utmups::reverse(zone, northern, x0 + x, y0 + y).unwrap();
            let n = id();
            nodes.push_str(&format!(
                "<node id=\"{n}\" lat=\"{lat:.12}\" lon=\"{lon:.12}\"><tag k=\"ele\" v=\"0\"/></node>\n"
            ));
            n
        })
    };
    for bounds in strips {
        let ways_of: Vec<i64> = bounds
            .iter()
            .map(|bound| {
                let refs: Vec<i64> = bound
                    .iter()
                    .map(|&point| node(&mut nodes, point, &mut id))
                    .collect();
                let way = id();
                ways.push_str(&format!("<way id=\"{way}\">"));
                for r in refs {
                    ways.push_str(&format!("<nd ref=\"{r}\"/>"));
                }
                ways.push_str(
                    "<tag k=\"type\" v=\"line_thin\"/><tag k=\"subtype\" v=\"dashed\"/></way>\n",
                );
                way
            })
            .collect();
        for pair in ways_of.windows(2) {
            let lanelet = id();
            relations.push_str(&format!(
                "<relation id=\"{lanelet}\"><member type=\"way\" ref=\"{}\" role=\"left\"/>\
                 <member type=\"way\" ref=\"{}\" role=\"right\"/>\
                 <tag k=\"type\" v=\"lanelet\"/><tag k=\"subtype\" v=\"road\"/>\
                 <tag k=\"one_way\" v=\"yes\"/></relation>\n",
                pair[0], pair[1]
            ));
        }
    }
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<osm version=\"0.6\">\n{nodes}{ways}{relations}</osm>\n"
    )
}

/// `count + 1` bounds 3.5 m apart along the polyline `path`, the first the
/// leftmost, each vertex of each bound the same vertex of the path moved across
/// square to the two runs it joins, as far as a mitred corner puts it.
fn lanes_along(path: &[(f64, f64)], count: usize) -> Vec<Vec<(f64, f64)>> {
    let heading = |a: (f64, f64), b: (f64, f64)| (b.1 - a.1).atan2(b.0 - a.0);
    (0..=count)
        .map(|k| {
            let left = 3.5 * (count - k) as f64;
            (0..path.len())
                .map(|i| {
                    let before = heading(path[i.saturating_sub(1)], path[i.max(1)]);
                    let after = heading(
                        path[i.min(path.len() - 2)],
                        path[(i + 1).min(path.len() - 1)],
                    );
                    let turn = (after - before + std::f64::consts::PI)
                        .rem_euclid(2.0 * std::f64::consts::PI)
                        - std::f64::consts::PI;
                    let normal = before + turn / 2.0 + std::f64::consts::FRAC_PI_2;
                    let reach = left / (turn / 2.0).cos();
                    (
                        path[i].0 + reach * normal.cos(),
                        path[i].1 + reach * normal.sin(),
                    )
                })
                .collect()
        })
        .collect()
}

/// A path along `heading` degrees from `start`, `length` metres with a vertex every
/// `step`, each a centimetre or less to one side or the other.
fn noisy(start: (f64, f64), heading: f64, length: f64, step: f64, seed: u64) -> Vec<(f64, f64)> {
    let (sin, cos) = heading.to_radians().sin_cos();
    let mut state = seed;
    let count = (length / step).round() as usize;
    (0..=count)
        .map(|i| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let off = if i == 0 || i == count {
                0.0
            } else {
                0.009 * ((state % 2001) as f64 / 1000.0 - 1.0)
            };
            let along = i as f64 * step;
            (
                start.0 + along * cos - off * sin,
                start.1 + along * sin + off * cos,
            )
        })
        .collect()
}

#[test]
fn no_lane_read_from_lanelet2_runs_backwards_in_the_opendrive_written() {
    // Four lanes one way, 20 degrees north of east for 40 m, drawn every 0.3 m with
    // a centimetre of noise; then on into four lanes 10 degrees south of east that
    // turn sharply left after 30 m and go 30 m north.
    let first = noisy((0.0, 0.0), 20.0, 40.0, 0.3, 0x2545_f491);
    let joint = first[first.len() - 1];
    let mut second = noisy(joint, -10.0, 30.0, 0.3, 0x9e37_79b9);
    let corner = second[second.len() - 1];
    second.extend(
        noisy(corner, 90.0, 30.0, 0.3, 0x7f4a_7c15)
            .into_iter()
            .skip(1),
    );
    let xml = document(&[lanes_along(&first, 4), lanes_along(&second, 4)]);

    let read = from_osm_xml(&xml, &ReadOptions::default()).expect("the map reads");
    assert!(
        read.approximations
            .iter()
            .all(|note| !note.contains("backwards")),
        "{:?}",
        read.approximations
    );
    assert!(lane_folds(read.map.as_map()).is_empty());
    let map = read.map.validate().expect("the map validates");
    assert!(map.roads.iter().count() >= 2);

    let written = roadgen_opendrive::to_xml(&map).expect("the map is written");
    let back = roadgen_opendrive::read::from_xml(&written).expect("the OpenDRIVE reads back");
    let folds = lane_folds(back.map.as_map());
    assert!(folds.is_empty(), "{folds:?}");
}
