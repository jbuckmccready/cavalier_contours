use super::{Vector2, base_math::parametric_from_point, dist_squared};
use crate::core::traits::Real;

/// Holds the result of finding the intersect between two line segments.
#[derive(Debug, Copy, Clone)]
pub enum LineLineIntr<T>
where
    T: Real,
{
    /// No intersect, segments are parallel and not collinear.
    NoIntersect,
    /// There is a true intersect between the line segments.
    TrueIntersect {
        /// Parametric value for intersect on first segment.
        seg1_t: T,
        /// Parametric value for intersect on second segment.
        seg2_t: T,
    },
    /// Segments overlap each other (are collinear) by some amount.
    Overlapping {
        /// Parametric value for start of coincidence along second segment.
        seg2_t0: T,
        /// Parametric value for end of coincidence along second segment.
        seg2_t1: T,
    },
    /// There is an intersect between the lines but one or both of the segments must be extended.
    FalseIntersect {
        /// Parametric value for intersect on first segment.
        seg1_t: T,
        /// Parametric value for intersect on second segment.
        seg2_t: T,
    },
}

/// Finds the intersects between two lines segments.
///
/// This function returns the parametric solution(s) using the general line segment equation
/// `P(t) = p0 + t * (p1 - p0)`. Where `t` then goes from 0 to 1. For `t < 0` or `t > 1` the result
/// is on the same line but not within the line segment.
///
/// `epsilon` is used for fuzzy float comparisons.
///
/// # Explanation on result cases `LineLineIntr`
/// ## `NoIntersect`
/// Either of the following cases:
/// * Lines are (or almost, using `epsilon` to determine) parallel
/// * Both line segments are points and distinct from each other
/// * One line segment is a point and distinct from the other line segment
///
/// ## `TrueIntersect`
/// Either of the following cases:
/// * Line segments are not parallel and intersect at one point
/// * Both line segments are points and lie over each other (using `epsilon` for position compare)
/// * One line segment is a point and lies in other line segment (again using `epsilon`)
///
/// ## `FalseIntersect`
/// Either of the following cases:
/// * Line segments are not parallel and at least one must be extended to intersect (that is for
///   `0 <= t <= 1` for both segments there is no intersect)
///
/// ## `Overlapping`
/// Either of the following cases:
/// * The lines are collinear and overlap, the segments may fully, partially or not overlap at all
///   (determined by parametric t values returned)
///
/// # Examples
///
/// ```
/// # use cavalier_contours::core::traits::*;
/// # use cavalier_contours::core::math::*;
/// # use cavalier_contours::core::math::LineLineIntr::TrueIntersect;
/// // A line segment tangent-intersecting a circle with one of the line segments end points.
/// let v1 = Vector2::new(0.0, 0.0);
/// let v2 = Vector2::new(1.0, 0.0);
/// let u1 = Vector2::new(0.5, -1.0);
/// let u2 = Vector2::new(0.5, 1.0);
/// if let LineLineIntr::TrueIntersect {
///     seg1_t: t1,
///     seg2_t: t2,
/// } = line_line_intr(v1, v2, u1, u2, 1e-5)
/// {
///     assert_eq!(t1, 0.5);
///     assert_eq!(t2, 0.5);
/// } else {
///     unreachable!("expected true intersection between line segments");
/// }
///```
/// Line segments are defined by `v1->v2` and `u1->u2`.
/// Handles the cases where the lines may be parallel, collinear, or single points.
#[must_use]
pub fn line_line_intr<T>(
    v1: Vector2<T>,
    v2: Vector2<T>,
    u1: Vector2<T>,
    u2: Vector2<T>,
    epsilon: T,
) -> LineLineIntr<T>
where
    T: Real,
{
    // This implementation works by processing the segments in parametric equation form and using
    // perpendicular products
    // http://geomalgorithms.com/a05-_intersect-1.html
    // http://mathworld.wolfram.com/PerpDotProduct.html

    use LineLineIntr::{FalseIntersect, NoIntersect, Overlapping, TrueIntersect};

    let v = v2 - v1;
    let u = u2 - u1;
    let v_pdot_u = v.perp_dot(u);
    let w = v1 - u1;

    let eps = epsilon;

    // A perpendicular product is a distance scaled by the segment length. Scale the threshold too for
    // segments shorter than one, or short segments would pass for parallel or collinear at any angle
    // or distance. The direction of a segment of a few eps says nothing, hence the lower limit.
    let scaled_eps = |length: T| {
        let min_length = eps * T::from(10.0).unwrap();
        eps * num_traits::real::Real::min(num_traits::real::Real::max(length, min_length), T::one())
    };
    let seg1_length = v.length();
    let seg2_length = u.length();
    let longer_length = num_traits::real::Real::max(seg1_length, seg2_length);

    // threshold check here to avoid almost parallel lines resulting in very distant intersection
    if !v_pdot_u.fuzzy_eq_zero_eps(scaled_eps(longer_length)) {
        // segments not parallel or collinear
        let seg1_t = u.perp_dot(w) / v_pdot_u;
        let seg2_t = v.perp_dot(w) / v_pdot_u;
        // Segment lengths scale the parametric values so epsilon is applied at a position scale.
        if !(seg1_t * seg1_length).fuzzy_in_range_eps(T::zero(), seg1_length, eps)
            || !(seg2_t * seg2_length).fuzzy_in_range_eps(T::zero(), seg2_length, eps)
        {
            return FalseIntersect { seg1_t, seg2_t };
        }
        return TrueIntersect { seg1_t, seg2_t };
    }

    // segments are parallel and possibly collinear
    let v_is_point = v1.fuzzy_eq_eps(v2, eps);
    let u_is_point = u1.fuzzy_eq_eps(u2, eps);

    // Project both segments onto the longer one. It is the same one if the segments are swapped or
    // reversed.
    let is_seg1_longer = seg1_length > seg2_length;
    let (long_start, long, long_length, short_ends) = if is_seg1_longer {
        (v1, v, seg1_length, [u1, u2])
    } else {
        (u1, u, seg2_length, [v1, v2])
    };
    // Position of each end of the shorter segment along the longer one and its distance from the
    // line of the longer one, multiplied by the length of the longer one.
    let [end1, end2] = short_ends.map(|end| {
        let to_end = end - long_start;
        (to_end.dot(long) / long_length, long.perp_dot(to_end))
    });
    if !v_is_point || !u_is_point {
        // Only the part where the segments lie side by side matters.
        let distance_at = |position: T| {
            let position = num_traits::real::Real::min(
                num_traits::real::Real::max(position, T::zero()),
                long_length,
            );
            let run = end2.0 - end1.0;
            if run.fuzzy_eq_zero_eps(eps) {
                end1.1
            } else {
                end1.1 + (end2.1 - end1.1) * (position - end1.0) / run
            }
        };
        // threshold check here, we consider almost parallel lines to be parallel
        if ![end1.0, end2.0]
            .into_iter()
            .all(|position| distance_at(position).fuzzy_eq_zero_eps(scaled_eps(long_length)))
        {
            // parallel and not collinear so no intersect
            return NoIntersect;
        }
    }

    // either collinear or degenerate (segments are single points)
    if v_is_point && u_is_point {
        // both segments are points
        if v1.fuzzy_eq_eps(u1, eps) {
            // same point
            return TrueIntersect {
                seg1_t: T::zero(),
                seg2_t: T::zero(),
            };
        }
        // distinct points
        return NoIntersect;
    }

    if v_is_point {
        // v is point and u is not a point
        let seg2_t = parametric_from_point(u1, u2, v1, eps);
        if (seg2_t * seg2_length).fuzzy_in_range_eps(T::zero(), seg2_length, eps) {
            return TrueIntersect {
                seg1_t: T::zero(),
                seg2_t,
            };
        }

        return NoIntersect;
    }

    if u_is_point {
        // u is point and v is not a point
        let seg1_t = parametric_from_point(v1, v2, u1, eps);
        if (seg1_t * seg1_length).fuzzy_in_range_eps(T::zero(), seg1_length, eps) {
            return TrueIntersect {
                seg1_t,
                seg2_t: T::zero(),
            };
        }

        return NoIntersect;
    }

    // neither segment is a point, check if they overlap
    let (short_min, short_max) = (
        num_traits::real::Real::min(end1.0, end2.0),
        num_traits::real::Real::max(end1.0, end2.0),
    );

    // using threshold check here to make intersect "sticky" to prefer considering it an intersect
    if !short_min.fuzzy_lt_eps(long_length, eps) || !short_max.fuzzy_gt_eps(T::zero(), eps) {
        return NoIntersect;
    }

    // Part of the longer segment where the segments overlap, as positions along it.
    let overlap_start = num_traits::real::Real::min(
        num_traits::real::Real::max(short_min, T::zero()),
        long_length,
    );
    let overlap_end = num_traits::real::Real::max(
        num_traits::real::Real::min(short_max, long_length),
        T::zero(),
    );

    // Parametric value of a position on the second segment.
    let seg2_param = |position: T| {
        let t = if is_seg1_longer {
            if end1.0 == end2.0 {
                // perpendicular, possible only if both segments are a few eps long
                T::zero()
            } else {
                (position - end1.0) / (end2.0 - end1.0)
            }
        } else {
            position / long_length
        };
        num_traits::real::Real::min(num_traits::real::Real::max(t, T::zero()), T::one())
    };

    if (overlap_end - overlap_start).fuzzy_eq_zero_eps(eps) {
        // intersect is a single point (segments line up end to end)
        let seg2_t = seg2_param(overlap_start);
        // neither segment is a point so it is at the nearer end of seg1
        let point = u1 + u.scale(seg2_t);
        let seg1_t = if dist_squared(v1, point) < dist_squared(v2, point) {
            T::zero()
        } else {
            T::one()
        };

        return TrueIntersect { seg1_t, seg2_t };
    }

    let (param1, param2) = (seg2_param(overlap_start), seg2_param(overlap_end));
    let (seg2_t0, seg2_t1) = (
        num_traits::real::Real::min(param1, param2),
        num_traits::real::Real::max(param1, param2),
    );

    Overlapping { seg2_t0, seg2_t1 }
}
