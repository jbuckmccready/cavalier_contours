mod test_utils;

use cavalier_contours::{
    polyline::Polyline,
    shape_algorithms::{Shape, ShapeOffsetOptions},
};
use test_utils::{PlineProperties, create_property_set};

use crate::test_utils::property_sets_match;

fn run_shape_offset_tests<I>(input: I, offset: f64, expected_properties_set: &[PlineProperties])
where
    I: IntoIterator<Item = Polyline>,
{
    let s = Shape::from_plines(input);
    let result = s.parallel_offset(offset, &ShapeOffsetOptions::default());
    let plines = result
        .ccw_plines
        .iter()
        .chain(result.cw_plines.iter())
        .map(|p| &p.polyline);
    let result_properties = create_property_set(plines, false);

    assert!(
        property_sets_match(&result_properties, expected_properties_set),
        "result property sets do not match"
    );
}

macro_rules! declare_offset_tests {
    ($($name:ident { $($value:expr => $expected:expr),+ $(,)? })*) => {
        $(
            #[test]
            fn $name() {
                $(
                    run_shape_offset_tests($value.0, $value.1, &$expected);
                )+
            }
        )+
    };
}
mod test_simple {
    use super::*;
    use cavalier_contours::pline_closed_userdata;

    declare_offset_tests!(
        empty_returns_empty {
          (Vec::<Polyline>::new(), 5.0) => []
        }
        set_of_empty_returns_empty {
          ([Polyline::<f64>::new_closed(), Polyline::new_closed()], 5.0) => []
        }
        rectangle_inside_shape {
            ([pline_closed_userdata![[4], (100.0, 100.0, -0.5), (80.0, 90.0, 0.374794619217547), (210.0, 0.0, 0.0), (230.0, 0.0, 1.0), (320.0, 0.0, -0.5), (280.0, 0.0, 0.5), (390.0, 210.0, 0.0), (280.0, 120.0, 0.5)],
              pline_closed_userdata![[117], (150.0, 50.0, 0.0), (150.0, 100.0, 0.0), (200.0, 100.0, 0.0), (200.0, 50.0, 0.0)]], 3.0) =>
             [PlineProperties::new(12, 40977.79061358948, 998.5536075336107, 84.32384698504309, -41.99999999999997, 401.41586988912127, 205.22199935960901, vec![4]),
              PlineProperties::new(8, -3128.274333882308, 218.84955592153878, 147.0, 47.0, 203.0, 103.0, vec![117])]
        }
    );
}

mod test_specific {
    use super::*;
    use cavalier_contours::pline_closed_userdata;

    declare_offset_tests!(
        case1 {
            ([pline_closed_userdata![[4], (100.0, 100.0, -0.5), (80.0, 90.0, 0.374794619217547), (210.0, 0.0, 0.0), (230.0, 0.0, 1.0), (320.0, 0.0, -0.5), (280.0, 0.0, 0.5), (390.0, 210.0, 0.0), (280.0, 120.0, 0.5)],
              pline_closed_userdata![[117], (150.0, 50.0, 0.0), (146.32758944101474, 104.13867601941358, 0.0), (200.0, 100.0, 0.0), (200.0, 50.0, 0.0)]], 17.0) =>
             [PlineProperties::new(22, 20848.93377998434, 1149.2701898185926, 102.79564651409214, -28.000000000000004, 387.41586988912127, 181.8843855860552, vec![4, 117])]
        }
        case2 {
            ([pline_closed_userdata![[4], (160.655879768138, 148.75471430537402, -0.5), (80.0, 90.0, 0.374794619217547), (210.0, 0.0, 0.0), (230.0, 0.0, 1.0), (320.0, 0.0, -0.5), (280.0, 0.0, 0.5), (390.0, 210.0, 0.0), (280.0, 120.0, 0.5)],
              pline_closed_userdata![[117], (150.0, 50.0, 0.0), (192.62381977774953, 130.82800839110848, 0.0), (200.0, 100.0, 0.0), (200.0, 50.0, 0.0)]], 17.0) =>
             [PlineProperties::new(20, 20135.256681247833, 1053.2414865948808, 105.64684517241575, -28.000000000000004, 387.41586988912127, 181.8843855860552, vec![4, 117]),
              PlineProperties::new(4, 2.091291658768, 9.557331573939933, 176.64810774674345, 136.97815392110508, 178.9335673169721, 140.906549335123, vec![4, 117])]
        }
        // Test case for issue fixed: https://github.com/jbuckmccready/cavalier_contours/issues/66
        case3 {
            ([
                pline_closed_userdata![[], (511.25220437557994, 328.84948025435654, 0.0), (561.2119896118824, 328.84948025435654, 0.0), (561.2119896118824, 363.8703101013724, 0.0), (511.25220437557994, 363.8703101013724, 0.0)],
                pline_closed_userdata![[], (540.0335350561843, 343.6169427142472, -0.2382488851276809), (537.4421349268171, 345.12517844750175, -0.009889532389405053), (537.3232102367999, 345.3220639672001, 0.0), (535.3578079577983, 348.7262405716385, 0.0), (535.32462892643, 348.7834560296831, -0.011646639385887355), (535.2271073347746, 348.9562631479, -0.25910007835503845), (535.2805330874, 352.1843242602999, 0.0), (537.0000084336, 355.1625429223, 0.0), (543.6691202685, 343.6113023833, 0.0), (540.2257285374734, 343.6113053474554, 0.0), (540.16153451323, 343.6120105305873, 0.0)],
                pline_closed_userdata![[], (535.4816659760771, 346.2417647657877, -0.23822264248219718), (535.4722003945319, 343.2448614622984, -0.009951542143624231), (535.3601905012999, 343.0416179385001, 0.0), (533.3951100416035, 339.6379987413748, 0.0), (533.3623248097243, 339.5809609408148, -0.011710653864622287), (533.2619655102294, 339.4110081813505, -0.11747560444569163), (532.1675755117166, 338.3268271911126, -0.13757287100703242), (530.4835288827071, 337.8423335382348, 0.0), (530.438959126, 337.8420348466, 0.0), (527.0000084336, 337.8420348466, 0.0), (533.6691202683, 349.3932753857, 0.0), (535.3908302312102, 346.4111802353502, 0.0), (535.4223097645596, 346.3552449203639, 0.0)]
            ], 0.8) =>
            [PlineProperties::new(4, 1616.2241538207163, 163.56123016663673, 512.0522043755799, 329.64948025435655, 560.4119896118824, 363.0703101013724, vec![]),
             PlineProperties::new(28, -148.47469897242397, 61.018056828113345, 526.2000084335999, 337.04203484659996, 544.4691202685001, 355.96254292230003, vec![])]
        }
    );
}

mod test_whole_loop_lost {
    use super::*;
    use cavalier_contours::{
        pline_closed,
        polyline::{PlineOffsetOptions, PlineSource, PlineSourceMut, PlineVertex},
    };
    use std::f64::consts::PI;

    /// Checks area of the offset for all starts, for both directions and rotated shapes.
    fn check(input: &Polyline, offset: f64, expected: f64) {
        for angle in [0.0, 0.7, 2.0, 4.5] {
            for start in 0..input.vertex_count() {
                let (sin, cos) = f64::sin_cos(angle);
                let mut ccw = Polyline::new_closed();
                for v in (input.iter_vertexes().cycle())
                    .skip(start)
                    .take(input.vertex_count())
                {
                    let (x, y) = (v.x * cos - v.y * sin, v.x * sin + v.y * cos);
                    ccw.add_vertex(PlineVertex::new(x, y, v.bulge));
                }
                let mut cw = ccw.clone();
                cw.invert_direction_mut();
                for eps in [1e-3, 1e-4, 1e-5] {
                    let state = format!("angle: {angle}, start: {start}, eps: {eps}");
                    let shape = Shape::from_plines([ccw.clone()]).parallel_offset(
                        offset,
                        &ShapeOffsetOptions {
                            pos_equal_eps: eps,
                            offset_dist_eps: eps,
                            slice_join_eps: eps,
                        },
                    );
                    assert_eq!(shape.ccw_plines.len(), 1, "{state}");
                    let area = shape.ccw_plines[0].polyline.area();
                    assert!((area - expected).abs() < 1e-3, "{area}, {state}");

                    for (pline, offset) in [(&ccw, offset), (&cw, -offset)] {
                        let options = PlineOffsetOptions {
                            pos_equal_eps: eps,
                            offset_dist_eps: eps,
                            ..Default::default()
                        };
                        let result = pline.parallel_offset_opt(offset, &options);
                        assert_eq!(result.len(), 1, "{state}");
                        let area = result[0].area().abs();
                        assert!((area - expected).abs() < 1e-3, "{area}, {state}");
                    }
                }
            }
        }
    }

    #[test]
    fn arc_offset_to_point_between_sharp_corners() {
        // rounded as if read from a file, so the offset radius is only nearly zero
        let round = |value: f64| (value * 1e6).round() / 1e6;
        for depth in [0.1, 0.25, 0.36, 0.5, 0.6, 0.77, 0.9_f64] {
            // circle of radius 1 with its center this deep inside of the edge at x = 10
            let half_chord = (1.0 - depth * depth).sqrt();
            let bulge = round((depth.acos() / 4.0).tan());
            let (y1, y2) = (round(5.0 - half_chord), round(5.0 + half_chord));
            let square = |middle: f64, bulge: f64| {
                pline_closed![
                    (0.0, 0.0, 0.0),
                    (10.0, 0.0, 0.0),
                    (10.0, y1, bulge),
                    (middle, 5.0, bulge),
                    (10.0, y2, 0.0),
                    (10.0, 10.0, 0.0),
                    (0.0, 10.0, 0.0)
                ]
            };
            // area between the rounds of both corners, up to the center of the circle
            let room =
                2.0 * half_chord * (1.0 - depth) - (PI / 2.0 - depth * half_chord - depth.asin());
            // The circle sticks out of the edge, or it is cut out of the edge from outside.
            check(&square(11.0 - depth, bulge), 1.0, 64.0 + room);
            check(&square(9.0 + depth, -bulge), -1.0, 140.0 + PI - room);
        }
    }

    #[test]
    fn tips_of_zero_angle() {
        // tab whose sides end by arcs tangent to its top edge
        let tab = pline_closed![
            (0.0, 0.0, -0.414214),
            (1.0, -1.0, 0.0),
            (1.0, -5.0, 0.0),
            (3.0, -5.0, 0.0),
            (3.0, -1.0, -0.414214),
            (4.0, 0.0, 0.0)
        ];
        for offset in [0.5, 1.0] {
            let expected = 12.0 - PI / 2.0 + (14.0 + PI) * offset + PI * offset * offset;
            check(&tab, -offset, expected);
        }
    }

    #[test]
    fn offset_comparable_to_epsilon() {
        let l_shape = pline_closed![
            (0.0, 0.0, 0.0),
            (10.0, 0.0, 0.0),
            (10.0, 4.0, 0.0),
            (6.0, 4.0, 0.0),
            (6.0, 9.0, 0.0),
            (0.0, 9.0, 0.0)
        ];
        for offset in [1e-3, 2e-3, 5e-3] {
            let square = offset * offset;
            check(&l_shape, offset, 70.0 - 38.0 * offset + 3.0 * square);
            let corners = (5.0 * PI / 4.0 - 1.0) * square;
            check(&l_shape, -offset, 70.0 + 38.0 * offset + corners);
        }
    }

    #[test]
    fn arc_offset_slightly_over_its_radius() {
        // half circle cut out of the end of a rectangle
        let notched = pline_closed![
            (0.0, 0.0, 0.0),
            (8.0, 0.0, 0.0),
            (8.0, 2.0, 0.0),
            (0.0, 2.0, -1.0)
        ];
        for excess in [1e-4_f64, 1e-3, 1e-2] {
            let offset = 1.0 + excess;
            // the rounds of the tips meet this far before the edge
            let height = (offset * offset - 1.0).sqrt();
            let rounds = (PI + f64::atan2(1.0, height)) * offset * offset + height;
            let expected = 16.0 + 18.0 * offset + rounds;
            check(&notched, -offset, expected);
        }
    }

    #[test]
    fn tips_turned_over_half_circle() {
        // By rounding of the vertexes the round of the tip sweeps a bit more than a half circle.
        let notched = pline_closed![
            (0.0, 0.0, -1.0),
            (1.00063, -1.73169, 0.0),
            (7.49582, 2.01831, 0.0),
            (6.49582, 3.75036, 0.0)
        ];
        check(&notched, -1.001, 36.7399);
        // The arcs cross next to the vertex (6, -2) and bend apart.
        let crossed = pline_closed![(5.0, -2.0, -0.2), (6.0, -2.0, -0.2), (4.0, 0.0, 0.414_214)];
        check(&crossed, -2.0, 26.4951);
    }

    #[test]
    fn short_segments_with_small_turns() {
        // rounded corner made of short lines
        for count in [16_u32, 40, 100, 200] {
            let radius = 1.0;
            let mut input = pline_closed![(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)];
            for i in 0..=count {
                let (sin, cos) = (PI / 2.0 * f64::from(i) / f64::from(count)).sin_cos();
                input.add(9.0 + radius * cos, 9.0 + radius * sin, 0.0);
            }
            input.add(0.0, 10.0, 0.0);
            let turn = PI / 2.0 / f64::from(count);
            for offset in [0.5, 0.9] {
                let inner = radius - offset;
                let rounded = f64::from(count) * inner * inner * turn.sin() / 2.0;
                let side = 10.0 - 2.0 * offset;
                check(&input, offset, side * side - inner * inner + rounded);
            }
        }
    }

    #[test]
    fn single_contact_with_dual_offset() {
        let input = pline_closed![
            (-3.0, -4.0, -0.414_213_562_373_095),
            (5.0, 2.0, 0.414_213_562_373_095),
            (-4.0, -4.0, 0.0)
        ];
        for eps in [1e-3, 1e-4, 1e-5] {
            let options = |handle_self_intersects| PlineOffsetOptions {
                handle_self_intersects,
                pos_equal_eps: eps,
                offset_dist_eps: eps,
                ..Default::default()
            };
            let expected: Vec<Polyline> = input.parallel_offset_opt(-0.5, &options(false));
            let result: Vec<Polyline> = input.parallel_offset_opt(-0.5, &options(true));
            assert_eq!(expected.len(), 1);
            assert_eq!(result.len(), 1);
            assert!((result[0].area() - expected[0].area()).abs() < 1e-6);
        }
    }
}

/// Offsets which handle self intersects must not depend on the start of the source.
#[test]
fn self_intersects_from_any_start() {
    use cavalier_contours::polyline::{
        PlineOffsetOptions, PlineSource, PlineSourceMut, seg_midpoint,
    };
    const Q: f64 = 0.414_213_562_373_095;
    for (vertexes, offset) in [
        // a single contact with the dual offset, but the loop is near the source elsewhere
        (&[(2.0, 6.0, -Q), (8.0, 9.0, Q), (4.0, 7.0, Q)][..], -2.0),
        // open polylines next to a closed one
        (
            &[
                (2.0, 7.0, 0.0),
                (8.0, 1.0, 0.0),
                (0.0, 9.0, 1.0),
                (8.0, 1.0, 0.2),
                (2.0, 3.0, 0.2),
            ],
            -0.5,
        ),
    ] {
        let lengths: Vec<f64> = (0..vertexes.len())
            .map(|start| {
                let mut input = Polyline::new_closed();
                for &(x, y, bulge) in vertexes.iter().cycle().skip(start).take(vertexes.len()) {
                    input.add(x, y, bulge);
                }
                let options = PlineOffsetOptions {
                    handle_self_intersects: true,
                    ..Default::default()
                };
                let result: Vec<Polyline> = input.parallel_offset_opt(offset, &options);
                for (v1, v2) in result.iter().flat_map(|pline| pline.iter_segments()) {
                    let closest = input.closest_point(seg_midpoint(v1, v2), 1e-5).unwrap();
                    assert!(closest.distance > offset.abs() - 1e-3);
                }
                result.iter().map(PlineSource::path_length).sum()
            })
            .collect();
        assert!(
            lengths.iter().all(|l| (l - lengths[0]).abs() < 1e-3),
            "{lengths:?}"
        );
    }
}

#[test]
fn self_intersects_near_narrow_neck() {
    use cavalier_contours::polyline::{PlineOffsetOptions, PlineSource, PlineSourceMut};
    // two closed loops connected by a neck in which both sides of the offset almost touch
    for (slope, zero, offset_dist_eps) in [(0.009, 0.011, 1e-4), (0.0008, 0.015, 1e-5)] {
        let mut input = Polyline::new_closed();
        for (x, y) in [
            (-1.0, -1.0),
            (0.0, -1.0),
            (0.0, -0.1),
            (0.01, -0.1),
            (0.01, -1.0),
            (1.0, -1.0),
            (1.0, 1.0),
            (0.5, 1.0),
            (0.5, 0.1 + slope * (0.5 - zero)),
            (-0.01, 0.1 + slope * (-0.01 - zero)),
            (-0.01, 1.0),
            (-1.0, 1.0),
        ] {
            input.add(x, y, 0.0);
        }
        for offset in [0.1, -0.1] {
            let options = PlineOffsetOptions {
                handle_self_intersects: true,
                pos_equal_eps: 1e-4,
                offset_dist_eps,
                ..Default::default()
            };
            let result: Vec<Polyline> = input.parallel_offset_opt(offset, &options);
            let closed = result.iter().filter(|pline| pline.is_closed()).count();
            assert_eq!(closed, 2, "offset {offset}: {result:?}");
            input.invert_direction_mut();
        }
    }
}

mod test_loops_together {
    use super::*;
    use cavalier_contours::{
        pline_closed,
        polyline::{PlineSource, PlineSourceMut},
    };
    use std::f64::consts::PI;

    fn rectangle(x1: f64, y1: f64, x2: f64, y2: f64) -> Polyline {
        pline_closed![(x1, y1, 0.0), (x2, y1, 0.0), (x2, y2, 0.0), (x1, y2, 0.0)]
    }

    fn circle(x: f64, y: f64, radius: f64) -> Polyline {
        pline_closed![(x - radius, y, 1.0), (x + radius, y, 1.0)]
    }

    fn hole(mut pline: Polyline) -> Polyline {
        pline.invert_direction_mut();
        pline
    }

    /// Checks area of the offset shape.
    fn check(input: &[Polyline], offset: f64, expected: f64) {
        for eps in [1e-3, 1e-4, 1e-5] {
            let result = Shape::from_plines(input.iter().cloned()).parallel_offset(
                offset,
                &ShapeOffsetOptions {
                    pos_equal_eps: eps,
                    offset_dist_eps: eps,
                    slice_join_eps: eps,
                },
            );
            let area: f64 = (result.ccw_plines.iter())
                .chain(&result.cw_plines)
                .map(|p| p.polyline.area())
                .sum();
            assert!(
                (area - expected).abs() < 1e-3,
                "{area}, {expected}, eps: {eps}"
            );
        }
    }

    #[test]
    fn slice_deep_inside_of_other_loop() {
        // The grown loops overlap by more than the offset, so a part of one of them is far enough
        // from the other source, but inside of it.
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let square_area = |d: f64| 100.0 + 40.0 * d + PI * d * d;
        for d in [0.1, 0.5, 1.0_f64] {
            // tangent circle
            let r = 1.0 + d;
            let overlap =
                r * r * ((1.0 - d) / r).acos() - (1.0 - d) * (r * r - (1.0 - d).powi(2)).sqrt();
            check(
                &[square.clone(), circle(11.0, 5.0, 1.0)],
                -d,
                square_area(d) + PI * r * r - overlap,
            );
            // common edge
            let small = 4.0 + 8.0 * d + PI * d * d;
            let overlap = 2.0 * d * (2.0 + 2.0 * d) - 2.0 * (d * d - PI * d * d / 4.0);
            check(
                &[square.clone(), rectangle(10.0, 4.0, 12.0, 6.0)],
                -d,
                square_area(d) + small - overlap,
            );
        }
    }

    #[test]
    fn gap_of_few_epsilons() {
        for gap in [2.9e-5, 2e-4, 1.5e-3] {
            // common part of the grown squares, one round corner of each cuts into it
            let overlap = (2.0 - gap) * 7.0 - 2.0 * (1.0 - PI / 4.0);
            check(
                &[
                    rectangle(0.0, 0.0, 10.0, 10.0),
                    rectangle(10.0 + gap, 5.0, 20.0 + gap, 15.0),
                ],
                -1.0,
                2.0 * (140.0 + PI) - overlap,
            );
        }
    }

    #[test]
    fn gap_wider_than_epsilon_with_larger_offset_tolerance() {
        let gap = 2.9e-5;
        let input = [
            rectangle(0.0, 0.0, 10.0, 10.0),
            rectangle(10.0 + gap, 5.0, 20.0 + gap, 15.0),
        ];
        let result = Shape::from_plines(input).parallel_offset(-1.0, &ShapeOffsetOptions::new());
        assert_eq!((result.ccw_plines.len(), result.cw_plines.len()), (1, 0));
        let overlap = (2.0 - gap) * 7.0 - 2.0 * (1.0 - PI / 4.0);
        let expected = 2.0 * (140.0 + PI) - overlap;
        assert!((result.ccw_plines[0].polyline.area() - expected).abs() < 1e-3);
    }

    #[test]
    fn ring_shrinks_to_nothing() {
        check(
            &[circle(0.0, 0.0, 5.0), hole(circle(0.0, 0.0, 3.0))],
            1.0,
            0.0,
        );
        check(
            &[circle(0.0, 0.0, 5.0), hole(circle(0.0, 1.0, 2.0))],
            2.0,
            0.0,
        );
        check(
            &[
                rectangle(0.0, 0.0, 10.0, 10.0),
                hole(rectangle(1.0, 1.0, 9.0, 9.0)),
            ],
            0.5,
            1.0 - PI / 4.0, // the hole gets rounded corners
        );
    }

    #[test]
    fn hole_reaches_edge() {
        // the grown hole runs along the edge of the shrunk square
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        let rest = 19.0 * 19.0 - (16.0 + 8.0 + PI / 4.0);
        let with_hole = [square, hole(rectangle(1.0, 5.0, 5.0, 9.0))];
        check(&with_hole, 0.5, rest);
    }
}
