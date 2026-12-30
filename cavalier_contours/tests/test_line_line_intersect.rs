use cavalier_contours::core::{
    math::{LineLineIntr::*, Vector2, line_line_intr},
    traits::FuzzyEq,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, FRAC_PI_8};

macro_rules! assert_case_eq {
    ($left:expr, $right:expr) => {
        match ($left, $right) {
            (NoIntersect, NoIntersect) => {}
            (
                TrueIntersect {
                    seg1_t: a1,
                    seg2_t: b1,
                },
                TrueIntersect {
                    seg1_t: a2,
                    seg2_t: b2,
                },
            )
            | (
                FalseIntersect {
                    seg1_t: a1,
                    seg2_t: b1,
                },
                FalseIntersect {
                    seg1_t: a2,
                    seg2_t: b2,
                },
            )
            | (
                Overlapping {
                    seg2_t0: a1,
                    seg2_t1: b1,
                },
                Overlapping {
                    seg2_t0: a2,
                    seg2_t1: b2,
                },
            ) if a1.fuzzy_eq(a2) && b1.fuzzy_eq(b2) => {}
            _ => panic!(
                "intersect cases do not match: left: {:?}, right: {:?}",
                $left, $right
            ),
        };
    };
}

const TEST_ROTATION_ANGLES: &[f64] = &[FRAC_PI_8, FRAC_PI_6, FRAC_PI_4, FRAC_PI_3, FRAC_PI_2];

#[test]
fn true_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(-1.0, 1.0);
    let v2 = Vector2::new(1.0, -1.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.5
        }
    );
}

#[test]
fn end_point_start_point_touch_same_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(1.0, 1.0);
    let v2 = Vector2::new(2.0, 2.0);

    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 1.0,
            seg2_t: 0.0
        }
    );

    // flip argument order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 1.0
        }
    );

    // rotate v1->v2 should get same result
    for &angle in TEST_ROTATION_ANGLES {
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            TrueIntersect {
                seg1_t: 1.0,
                seg2_t: 0.0
            }
        );
    }
}

#[test]
fn start_points_touch_opposing_direction() {
    let u1 = Vector2::new(0.0, 0.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(-1.0, -1.0);

    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // flip argument order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // rotate v1->v2 should get same result
    for &angle in TEST_ROTATION_ANGLES {
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            TrueIntersect {
                seg1_t: 0.0,
                seg2_t: 0.0
            }
        );
    }
}

#[test]
fn false_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(-0.5, -0.5);
    let v1 = Vector2::new(-1.0, 1.0);
    let v2 = Vector2::new(1.0, -1.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        FalseIntersect {
            seg1_t: 2.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn no_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 1.0);
    let v2 = Vector2::new(1.0, 2.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_vertical() {
    let u1 = Vector2::new(2.0, 0.0);
    let u2 = Vector2::new(2.0, 1.0);
    let v1 = Vector2::new(-1.0, -1.0);
    let v2 = Vector2::new(-1.0, -2.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn no_intersect_horizontal() {
    let u1 = Vector2::new(-2.0, -1.0);
    let u2 = Vector2::new(2.0, -1.0);
    let v1 = Vector2::new(-1.0, 5.0);
    let v2 = Vector2::new(1.0, 5.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(result, NoIntersect::<f64>);
}

#[test]
fn overlapping_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.5, 0.5);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );
}

#[test]
fn point_intersect() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_vertical() {
    let u1 = Vector2::new(0.0, -1.0);
    let u2 = Vector2::new(0.0, 1.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_horizontal() {
    let u1 = Vector2::new(-1.0, 0.0);
    let u2 = Vector2::new(1.0, 0.0);
    let v1 = Vector2::new(0.0, 0.0);
    let v2 = Vector2::new(0.0, 0.0);
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.5,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.5
        }
    );
}

#[test]
fn point_intersect_at_end() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u1;
    let v2 = u1;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 0.0
        }
    );

    // other end
    let v1 = u2;
    let v2 = u2;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 1.0,
            seg2_t: 0.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        TrueIntersect {
            seg1_t: 0.0,
            seg2_t: 1.0
        }
    );
}

#[test]
fn entirely_overlapping_same_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u1;
    let v2 = u2;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // rotate both lines together
    for &angle in TEST_ROTATION_ANGLES {
        let u2 = u2.rotate_about(u1, angle);
        let v2 = v2.rotate_about(v1, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            Overlapping {
                seg2_t0: 0.0,
                seg2_t1: 1.0
            }
        );
    }
}
#[test]
fn entirely_overlapping_opposing_direction() {
    let u1 = Vector2::new(-1.0, -1.0);
    let u2 = Vector2::new(1.0, 1.0);
    let v1 = u2;
    let v2 = u1;
    let result = line_line_intr(u1, u2, v1, v2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // flip arg order
    let result = line_line_intr(v1, v2, u1, u2, 1e-5);
    assert_case_eq!(
        result,
        Overlapping {
            seg2_t0: 0.0,
            seg2_t1: 1.0
        }
    );

    // rotate both lines together
    for &angle in TEST_ROTATION_ANGLES {
        let u2 = u2.rotate_about(u1, angle);
        let v1 = v1.rotate_about(v2, angle);
        let result = line_line_intr(u1, u2, v1, v2, 1e-5);
        assert_case_eq!(
            result,
            Overlapping {
                seg2_t0: 0.0,
                seg2_t1: 1.0
            }
        );
    }
}

#[test]
fn near_parallel_lines_in_any_order() {
    // the first line lies beside the second one and leaves it slowly
    let eps = 1e-3;
    let (u1, u2) = (Vector2::new(0.0, 0.0), Vector2::new(1.0, 0.0));
    let mut overlap_count = 0;
    for y1 in (-6..=6).map(|i| f64::from(i) * 0.3 * eps) {
        for y2 in (-6..=6).map(|i| f64::from(i) * 0.3 * eps) {
            let (v1, v2) = (Vector2::new(0.25, y1), Vector2::new(0.75, y2));
            let is_overlap = [(u1, u2), (u2, u1)].map(|(u1, u2)| {
                [(v1, v2), (v2, v1)].map(|(v1, v2)| {
                    [
                        line_line_intr(u1, u2, v1, v2, eps),
                        line_line_intr(v1, v2, u1, u2, eps),
                    ]
                    .map(|result| matches!(result, Overlapping { .. }))
                })
            });
            let is_expected = y1.abs() < eps && y2.abs() < eps && (y1 - y2).abs() < eps;
            assert_eq!(is_overlap, [[[is_expected; 2]; 2]; 2], "{y1} {y2}");
            overlap_count += usize::from(is_expected);
        }
    }
    assert!(overlap_count > 0);
}

#[test]
fn single_contact_of_near_parallel_lines_is_near_both() {
    // The lines overlap by about epsilon, whether it is a point or an overlap must not matter.
    let eps = 1e-3;
    for shift in (-15..=15).map(|i| f64::from(i) * 0.1 * eps) {
        for (y1, y2) in [(0.0, 0.0), (0.8, 1.4), (-0.3, 0.9), (0.9, -0.9)] {
            let (u1, u2) = (Vector2::new(0.5, 0.0), Vector2::new(0.0, 0.0));
            let v1 = Vector2::new(0.5 + shift, y1 * eps);
            let v2 = Vector2::new(0.5 + shift + 10.0 * eps, y2 * eps);
            for (u1, u2) in [(u1, u2), (u2, u1)] {
                for (v1, v2) in [(v1, v2), (v2, v1)] {
                    for (a1, a2, b1, b2) in [(u1, u2, v1, v2), (v1, v2, u1, u2)] {
                        let result = line_line_intr(a1, a2, b1, b2, eps);
                        let seg2_params = match result {
                            TrueIntersect { seg1_t, seg2_t } => {
                                let point = a1 + (a2 - a1).scale(seg1_t);
                                assert!((point.x - 0.5).abs() < 3.0 * eps, "{result:?}");
                                [seg2_t; 2]
                            }
                            Overlapping { seg2_t0, seg2_t1 } => [seg2_t0, seg2_t1],
                            _ => continue,
                        };
                        for t in seg2_params {
                            let point = b1 + (b2 - b1).scale(t);
                            assert!((point.x - 0.5).abs() < 3.0 * eps, "{result:?}");
                        }
                    }
                }
            }
        }
    }
}
