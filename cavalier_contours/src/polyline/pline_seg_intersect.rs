use super::PlineVertex;
use super::pline_seg::{seg_arc_radius_and_center, seg_midpoint, seg_point_order};
use crate::core::{
    math::Vector2,
    math::{
        CircleCircleIntr, LineCircleIntr, LineLineIntr, circle_circle_intr, dist_squared,
        line_circle_intr, line_line_intr, midpoint, point_from_parametric,
    },
    traits::Real,
};

#[derive(Copy, Clone)]
struct ArcSweep<T>
where
    T: Real,
{
    center: Vector2<T>,
    start_vector: Vector2<T>,
    end_vector: Vector2<T>,
    is_clockwise: bool,
    epsilon_squared: T,
    start_fuzzy_limit: T,
    end_fuzzy_limit: T,
}

impl<T> ArcSweep<T>
where
    T: Real,
{
    #[inline]
    fn new(
        center: Vector2<T>,
        start: Vector2<T>,
        end: Vector2<T>,
        is_clockwise: bool,
        epsilon: T,
    ) -> Self {
        let start_vector = start - center;
        let end_vector = end - center;
        let epsilon_squared = epsilon * epsilon;
        Self {
            center,
            start_vector,
            end_vector,
            is_clockwise,
            epsilon_squared,
            start_fuzzy_limit: epsilon_squared * start_vector.length_squared(),
            end_fuzzy_limit: epsilon_squared * end_vector.length_squared(),
        }
    }

    #[inline]
    fn contains(&self, point: Vector2<T>) -> bool {
        let point_vector = point - self.center;
        if point_vector.length_squared() < self.epsilon_squared {
            return true;
        }

        let start_cross = self.start_vector.perp_dot(point_vector);
        let end_cross = self.end_vector.perp_dot(point_vector);
        let exactly_within_sweep = if self.is_clockwise {
            start_cross <= T::zero() && end_cross >= T::zero()
        } else {
            start_cross >= T::zero() && end_cross <= T::zero()
        };
        if exactly_within_sweep {
            return true;
        }

        (self.start_vector.dot(point_vector) >= T::zero()
            && start_cross * start_cross < self.start_fuzzy_limit)
            || (self.end_vector.dot(point_vector) >= T::zero()
                && end_cross * end_cross < self.end_fuzzy_limit)
    }
}

#[derive(Copy, Clone)]
struct ArcGeometry<T>
where
    T: Real,
{
    sweep: ArcSweep<T>,
    radius_lower_bound: T,
    radius_lower_bound_squared: T,
    radius_upper_bound_squared: T,
}

impl<T> ArcGeometry<T>
where
    T: Real,
{
    #[inline]
    fn new(
        center: Vector2<T>,
        start: Vector2<T>,
        end: Vector2<T>,
        is_clockwise: bool,
        radius: T,
        epsilon: T,
    ) -> Self {
        let radius_lower_bound = radius - epsilon;
        let radius_upper_bound = radius + epsilon;
        Self {
            sweep: ArcSweep::new(center, start, end, is_clockwise, epsilon),
            radius_lower_bound,
            radius_lower_bound_squared: radius_lower_bound * radius_lower_bound,
            radius_upper_bound_squared: radius_upper_bound * radius_upper_bound,
        }
    }

    #[inline]
    fn sweeps(&self, point: Vector2<T>) -> bool {
        self.sweep.contains(point)
    }

    #[inline]
    fn point_lies_on_arc(&self, point: Vector2<T>) -> bool {
        let distance_squared = dist_squared(point, self.sweep.center);
        distance_squared < self.radius_upper_bound_squared
            && (self.radius_lower_bound < T::zero()
                || distance_squared > self.radius_lower_bound_squared)
            && self.sweeps(point)
    }
}

/// Holds the result of finding the intersect between two polyline segments.
#[derive(Debug, Copy, Clone)]
pub enum PlineSegIntr<T>
where
    T: Real,
{
    /// No intersects found.
    NoIntersect,
    /// One tangent intersect point found.
    TangentIntersect {
        /// Holds the tangent intersect point.
        point: Vector2<T>,
    },
    /// One non-tangent intersect point found.
    OneIntersect {
        /// Holds the intersect point.
        point: Vector2<T>,
    },
    /// Simple case of two intersect points found.
    TwoIntersects {
        /// Holds the first intersect point (according to the second segment direction).
        point1: Vector2<T>,
        /// Holds the second intersect point (according to the second segment direction).
        point2: Vector2<T>,
    },
    /// Polyline segments are both lines and they overlap.
    OverlappingLines {
        /// Holds the start (according to the second segment direction) point of the line overlap.
        point1: Vector2<T>,
        /// Holds the end (according to the second segment direction) point of the line overlap.
        point2: Vector2<T>,
    },
    /// Polyline segments are both arcs and they overlap.
    OverlappingArcs {
        /// Holds the start (according to the second segment direction) point of the arc overlap.
        point1: Vector2<T>,
        /// Holds the end (according to the second segment direction) point of the arc overlap.
        point2: Vector2<T>,
    },
}

/// Finds the intersects between two polyline segments.
///
/// Segments are defined by `v1->v2` and `u1->u2`. `pos_equal_eps` is used for fuzzy float
/// comparisons.
#[must_use]
pub fn pline_seg_intr<T>(
    v1: PlineVertex<T>,
    v2: PlineVertex<T>,
    u1: PlineVertex<T>,
    u2: PlineVertex<T>,
    pos_equal_eps: T,
) -> PlineSegIntr<T>
where
    T: Real,
{
    use PlineSegIntr::{
        NoIntersect, OneIntersect, OverlappingArcs, TangentIntersect, TwoIntersects,
    };
    let v_is_line = v1.bulge_is_zero();
    let u_is_line = u1.bulge_is_zero();

    if v_is_line && u_is_line {
        let intr_result = line_line_intr(v1.pos(), v2.pos(), u1.pos(), u2.pos(), pos_equal_eps);
        match intr_result {
            LineLineIntr::NoIntersect | LineLineIntr::FalseIntersect { .. } => {
                return NoIntersect;
            }
            LineLineIntr::TrueIntersect { seg1_t, .. } => {
                return OneIntersect {
                    point: point_from_parametric(v1.pos(), v2.pos(), seg1_t),
                };
            }
            LineLineIntr::Overlapping { seg2_t0, seg2_t1 } => {
                return PlineSegIntr::OverlappingLines {
                    point1: point_from_parametric(u1.pos(), u2.pos(), seg2_t0),
                    point2: point_from_parametric(u1.pos(), u2.pos(), seg2_t1),
                };
            }
        }
    }

    let process_line_arc_intr = |p0: Vector2<T>,
                                 p1: Vector2<T>,
                                 a1: PlineVertex<T>,
                                 a2: PlineVertex<T>|
     -> PlineSegIntr<T> {
        let (arc_radius, arc_center) = seg_arc_radius_and_center(a1, a2);

        // Note if intersect is detected we check if the line segment starts or ends on the arc
        // segment and if so then use that end point as the intersect point.
        // Why: this avoids inconsistencies between segment intersects where a line may "overlap" an
        // arc according to the fuzzy epsilon values (e.g., imagine the arc has a large radius and
        // the line has two intersects but is almost tangent to the arc), in such a case the
        // line-circle intersect function will return two solutions, one on either side of the end
        // point, but the end point is an equally valid solution according to the fuzzy epsilon and
        // ensures consistency with other intersects. E.g., if the end of the line segment is the
        // start of an arc that overlaps with another arc then we want the overlap intersect end
        // points to agree with the intersect returned from this function, to ensure this
        // consistency we use the end point when valid to do so (end points are "sticky").
        let intr_result = line_circle_intr(p0, p1, arc_radius, arc_center, pos_equal_eps);
        if matches!(intr_result, LineCircleIntr::NoIntersect) {
            return NoIntersect;
        }

        let arc_geometry = ArcGeometry::new(
            arc_center,
            a1.pos(),
            a2.pos(),
            a1.bulge_is_neg(),
            arc_radius,
            pos_equal_eps,
        );

        // line segment length used for scaling parametric t value for fuzzy comparing
        let line_length = (p1 - p0).length();

        let point_in_sweep = |t: T| -> Option<Vector2<T>> {
            if !(t * line_length).fuzzy_in_range_eps(T::zero(), line_length, pos_equal_eps) {
                return None;
            }

            let p = point_from_parametric(p0, p1, t);
            let within_sweep = arc_geometry.sweeps(p);
            if within_sweep { Some(p) } else { None }
        };

        match intr_result {
            LineCircleIntr::NoIntersect => unreachable!(),
            LineCircleIntr::TangentIntersect { t0 } => {
                // check if either end point lies on the arc and substitute intersect point with end
                // point if so
                if arc_geometry.point_lies_on_arc(p0) {
                    TangentIntersect { point: p0 }
                } else if arc_geometry.point_lies_on_arc(p1) {
                    TangentIntersect { point: p1 }
                } else if let Some(point) = point_in_sweep(t0) {
                    TangentIntersect { point }
                } else {
                    NoIntersect
                }
            }
            LineCircleIntr::TwoIntersects { t0, t1 } => {
                let t0_point = point_in_sweep(t0);
                let t1_point = point_in_sweep(t1);
                match (t0_point, t1_point) {
                    (None, None) => NoIntersect,
                    (None, Some(point)) | (Some(point), None) => {
                        // check if either end point lies on arc and substitute intersect point with
                        // end point if so
                        if arc_geometry.point_lies_on_arc(p0) {
                            OneIntersect { point: p0 }
                        } else if arc_geometry.point_lies_on_arc(p1) {
                            OneIntersect { point: p1 }
                        } else {
                            OneIntersect { point }
                        }
                    }
                    (Some(point1), Some(point2)) => {
                        // check if either end point lies on arc and substitute intersect point with
                        // end point if so (using distance check to determine which to substitute)
                        let (point1, point2) = match (
                            arc_geometry.point_lies_on_arc(p0),
                            arc_geometry.point_lies_on_arc(p1),
                        ) {
                            (true, true) => {
                                if dist_squared(p0, point1) < dist_squared(p0, point2) {
                                    // substitute point1 with p0, point2 with p1
                                    (p0, p1)
                                } else {
                                    // substitute point1 with p1, point2 with p0
                                    (p1, p0)
                                }
                            }
                            (true, false) => {
                                if dist_squared(p0, point1) < dist_squared(p0, point2) {
                                    // substitute point1 with p0
                                    (p0, point2)
                                } else {
                                    // substitute point2 with p0
                                    (point1, p0)
                                }
                            }
                            (false, true) => {
                                if dist_squared(p1, point1) < dist_squared(p1, point2) {
                                    // substitute point1 with p1
                                    (p1, point2)
                                } else {
                                    // substitute point2 with p1
                                    (point1, p1)
                                }
                            }
                            (false, false) => {
                                // no substitutions
                                (point1, point2)
                            }
                        };

                        // return points ordered according to second segment direction
                        if u_is_line
                            || (dist_squared(point1, a1.pos()) < dist_squared(point2, a1.pos()))
                        {
                            TwoIntersects { point1, point2 }
                        } else {
                            TwoIntersects {
                                point1: point2,
                                point2: point1,
                            }
                        }
                    }
                }
            }
        }
    };

    if v_is_line {
        // v is line, u is arc
        return process_line_arc_intr(v1.pos(), v2.pos(), u1, u2);
    }

    if u_is_line {
        // u is line, v is arc
        return process_line_arc_intr(u1.pos(), u2.pos(), v1, v2);
    }

    // both v and u are arcs
    let (arc1_radius, arc1_center) = seg_arc_radius_and_center(v1, v2);
    let (arc2_radius, arc2_center) = seg_arc_radius_and_center(u1, u2);

    let intr_result = circle_circle_intr(
        arc1_radius,
        arc1_center,
        arc2_radius,
        arc2_center,
        pos_equal_eps,
    );

    match intr_result {
        CircleCircleIntr::NoIntersect => NoIntersect,
        CircleCircleIntr::TangentIntersect { point } => {
            let arc1 = ArcGeometry::new(
                arc1_center,
                v1.pos(),
                v2.pos(),
                v1.bulge_is_neg(),
                arc1_radius,
                pos_equal_eps,
            );
            let arc2 = ArcGeometry::new(
                arc2_center,
                u1.pos(),
                u2.pos(),
                u1.bulge_is_neg(),
                arc2_radius,
                pos_equal_eps,
            );
            // first check if end points lie on arcs and substitute with end point if so to be
            // consistent with stickiness to end points done in other cases (e.g., line-arc
            // intersect)
            if arc1.point_lies_on_arc(u1.pos()) {
                TangentIntersect { point: u1.pos() }
            } else if arc1.point_lies_on_arc(u2.pos()) {
                TangentIntersect { point: u2.pos() }
            } else if arc2.point_lies_on_arc(v1.pos()) {
                TangentIntersect { point: v1.pos() }
            } else if arc2.point_lies_on_arc(v2.pos()) {
                TangentIntersect { point: v2.pos() }
            } else if arc1.sweeps(point) && arc2.sweeps(point) {
                TangentIntersect { point }
            } else {
                NoIntersect
            }
        }
        CircleCircleIntr::TwoIntersects { point1, point2 } => {
            let arc1 = ArcGeometry::new(
                arc1_center,
                v1.pos(),
                v2.pos(),
                v1.bulge_is_neg(),
                arc1_radius,
                pos_equal_eps,
            );
            let arc2 = ArcGeometry::new(
                arc2_center,
                u1.pos(),
                u2.pos(),
                u1.bulge_is_neg(),
                arc2_radius,
                pos_equal_eps,
            );
            // determine if end points lie on arcs and substitute with end points if so to be
            // consistent with stickiness to end points done in other cases (e.g., line-arc
            // intersect)
            let mut end_point_intrs: [Option<Vector2<T>>; 2] = [None; 2];
            // helper function to collect end point intersects
            let mut try_add_end_point_intr = |intr: Vector2<T>| {
                for slot in &mut end_point_intrs {
                    if let Some(pt) = slot {
                        if pt.fuzzy_eq_eps(intr, pos_equal_eps) {
                            // duplicate point, skip it (end point from both arcs touch)
                            break;
                        }
                    } else {
                        // insert the end point as intersect
                        *slot = Some(intr);
                        break;
                    }
                }
            };

            if arc1.point_lies_on_arc(u1.pos()) {
                try_add_end_point_intr(u1.pos());
            }

            if arc1.point_lies_on_arc(u2.pos()) {
                try_add_end_point_intr(u2.pos());
            }

            if arc2.point_lies_on_arc(v1.pos()) {
                try_add_end_point_intr(v1.pos());
            }

            if arc2.point_lies_on_arc(v2.pos()) {
                try_add_end_point_intr(v2.pos());
            }

            let pt1_in_sweep = arc1.sweeps(point1) && arc2.sweeps(point1);
            let pt2_in_sweep = arc1.sweeps(point2) && arc2.sweeps(point2);
            if pt1_in_sweep && pt2_in_sweep {
                match (end_point_intrs[0], end_point_intrs[1]) {
                    (None, None) => TwoIntersects { point1, point2 },
                    (None, Some(end_pt)) | (Some(end_pt), None) => {
                        if dist_squared(end_pt, point1) < dist_squared(end_pt, point2) {
                            TwoIntersects {
                                point1: end_pt,
                                point2,
                            }
                        } else {
                            TwoIntersects {
                                point1,
                                point2: end_pt,
                            }
                        }
                    }
                    (Some(end_pt1), Some(end_pt2)) => {
                        if dist_squared(end_pt1, point1) < dist_squared(end_pt2, point1) {
                            TwoIntersects {
                                point1: end_pt1,
                                point2: end_pt2,
                            }
                        } else {
                            TwoIntersects {
                                point1: end_pt2,
                                point2: end_pt1,
                            }
                        }
                    }
                }
            } else if pt1_in_sweep {
                match (end_point_intrs[0], end_point_intrs[1]) {
                    (None, None) => OneIntersect { point: point1 },
                    (None, Some(end_pt)) | (Some(end_pt), None) => OneIntersect { point: end_pt },
                    (Some(end_pt1), Some(end_pt2)) => TwoIntersects {
                        point1: end_pt1,
                        point2: end_pt2,
                    },
                }
            } else if pt2_in_sweep {
                match (end_point_intrs[0], end_point_intrs[1]) {
                    (None, None) => OneIntersect { point: point2 },
                    (None, Some(end_pt)) | (Some(end_pt), None) => OneIntersect { point: end_pt },
                    (Some(end_pt1), Some(end_pt2)) => TwoIntersects {
                        point1: end_pt1,
                        point2: end_pt2,
                    },
                }
            } else {
                match (end_point_intrs[0], end_point_intrs[1]) {
                    (None, None) => NoIntersect,
                    (None, Some(end_pt)) | (Some(end_pt), None) => OneIntersect { point: end_pt },
                    (Some(end_pt1), Some(end_pt2)) => TwoIntersects {
                        point1: end_pt1,
                        point2: end_pt2,
                    },
                }
            }
        }
        CircleCircleIntr::Overlapping => {
            if (v1.pos() == u1.pos() && v2.pos() == u2.pos() && v1.bulge == u1.bulge)
                || (v1.pos() == u2.pos() && v2.pos() == u1.pos() && v1.bulge == -u1.bulge)
            {
                return OverlappingArcs {
                    point1: u1.pos(),
                    point2: u2.pos(),
                };
            }

            let same_direction_arcs = v1.bulge_is_neg() == u1.bulge_is_neg();
            // Make both arc sweeps go the same direction to simplify the overlap checks.
            let (arc2_start, arc2_end) = if same_direction_arcs {
                (u1.pos(), u2.pos())
            } else {
                (u2.pos(), u1.pos())
            };
            let avg_radius = (arc1_radius + arc2_radius) / T::two();

            // Check if only endpoints touch. Chord distance is a close lower bound for arc distance
            // at the position tolerance scale and avoids computing angles.
            let position_epsilon_squared = pos_equal_eps * pos_equal_eps;
            match (
                dist_squared(v1.pos(), arc2_end) < position_epsilon_squared,
                dist_squared(arc2_start, v2.pos()) < position_epsilon_squared,
            ) {
                (true, true) => {
                    // two half circle arcs with end points touching
                    // note: point1 and point2 are returned in order according to second segment
                    // (u1->u2) direction
                    TwoIntersects {
                        point1: u1.pos(),
                        point2: u2.pos(),
                    }
                }
                (true, false) => {
                    // only touch at start of arc1
                    OneIntersect { point: v1.pos() }
                }
                (false, true) => {
                    // only touch at start of arc2
                    // NOTE: have to check and adjust for the direction flip done above to have
                    // matching direction
                    let point = if same_direction_arcs {
                        u1.pos()
                    } else {
                        u2.pos()
                    };
                    OneIntersect { point }
                }
                (false, false) => {
                    // Preserve the fixed angular tolerance used for overlap containment by scaling
                    // it to a position tolerance at the average fuzzy-equal radius.
                    let sweep_epsilon = avg_radius * T::fuzzy_epsilon();
                    let arc1_sweep = ArcSweep::new(
                        arc1_center,
                        v1.pos(),
                        v2.pos(),
                        v1.bulge_is_neg(),
                        sweep_epsilon,
                    );
                    let arc2_sweep = ArcSweep::new(
                        arc2_center,
                        arc2_start,
                        arc2_end,
                        v1.bulge_is_neg(),
                        sweep_epsilon,
                    );
                    let arc2_starts_in_arc1 = arc1_sweep.contains(arc2_start);
                    let arc2_ends_in_arc1 = arc1_sweep.contains(arc2_end);
                    if arc2_starts_in_arc1 && arc2_ends_in_arc1 {
                        // arc2 is fully overlapped by arc1
                        OverlappingArcs {
                            point1: u1.pos(),
                            point2: u2.pos(),
                        }
                    } else if arc2_starts_in_arc1 {
                        // check if direction reversed to ensure the correct points are used
                        // note: point1 and point2 are returned in order according to second segment
                        // (u1->u2) direction
                        if same_direction_arcs {
                            OverlappingArcs {
                                point1: u1.pos(),
                                point2: v2.pos(),
                            }
                        } else {
                            OverlappingArcs {
                                point1: v2.pos(),
                                point2: u2.pos(),
                            }
                        }
                    } else if arc2_ends_in_arc1 {
                        // check if direction reversed to ensure the correct points are used
                        // note: point1 and point2 are returned in order according to second segment
                        // (u1->u2) direction
                        if same_direction_arcs {
                            OverlappingArcs {
                                point1: v1.pos(),
                                point2: u2.pos(),
                            }
                        } else {
                            OverlappingArcs {
                                point1: u1.pos(),
                                point2: v1.pos(),
                            }
                        }
                    } else {
                        if arc2_sweep.contains(v1.pos()) {
                            // arc1 is fully overlapped by arc2
                            // note: point1 and point2 are returned in order according to second
                            // segment (u1->u2) direction
                            if same_direction_arcs {
                                OverlappingArcs {
                                    point1: v1.pos(),
                                    point2: v2.pos(),
                                }
                            } else {
                                OverlappingArcs {
                                    point1: v2.pos(),
                                    point2: v1.pos(),
                                }
                            }
                        } else {
                            NoIntersect
                        }
                    }
                }
            }
        }
    }
}

/// A polyline segment prepared for finding its contacts with another segment.
struct ContactSeg<T>
where
    T: Real,
{
    v1: PlineVertex<T>,
    v2: PlineVertex<T>,
    /// Radius and geometry of the arc, `None` for a line.
    arc: Option<(T, ArcGeometry<T>)>,
    tolerance: T,
}

impl<T> ContactSeg<T>
where
    T: Real,
{
    fn new(v1: PlineVertex<T>, v2: PlineVertex<T>, pos_equal_eps: T) -> Self {
        // Positions are equal if they differ by less than `pos_equal_eps` in both x and y, that is
        // up to this distance.
        let tolerance = pos_equal_eps * T::from(std::f64::consts::SQRT_2).unwrap();
        let arc = if v1.bulge_is_zero() || v1.pos().fuzzy_eq(v2.pos()) {
            None
        } else {
            let (radius, center) = seg_arc_radius_and_center(v1, v2);
            Some((
                radius,
                ArcGeometry::new(
                    center,
                    v1.pos(),
                    v2.pos(),
                    v1.bulge_is_neg(),
                    radius,
                    tolerance,
                ),
            ))
        };
        Self {
            v1,
            v2,
            arc,
            tolerance,
        }
    }

    /// Whether `point` is within the tolerance of the chord.
    ///
    /// The closest point is not computed, on a long segment it is less precise than the tolerance.
    fn chord_contains(&self, point: Vector2<T>) -> bool {
        let (start, end) = (self.v1.pos(), self.v2.pos());
        let chord = end - start;
        let position = (point - start).dot(chord);
        let tolerance_squared = self.tolerance * self.tolerance;
        if position <= T::zero() {
            dist_squared(point, start) < tolerance_squared
        } else if position >= chord.length_squared() {
            dist_squared(point, end) < tolerance_squared
        } else {
            let distance = (point - start).perp_dot(chord) / chord.length();
            distance * distance < tolerance_squared
        }
    }

    /// Whether `point` is within the tolerance of the segment.
    fn contains(&self, point: Vector2<T>) -> bool {
        let is_near =
            |other: Vector2<T>| dist_squared(point, other) < self.tolerance * self.tolerance;
        match &self.arc {
            None => self.chord_contains(point),
            Some((_, geometry)) => {
                is_near(self.v1.pos())
                    || is_near(self.v2.pos())
                    || geometry.point_lies_on_arc(point)
            }
        }
    }

    /// Point of the segment halfway between two of its points.
    fn midpoint_between(&self, p1: Vector2<T>, p2: Vector2<T>) -> Vector2<T> {
        let Some((radius, geometry)) = &self.arc else {
            return midpoint(p1, p2);
        };
        let center = geometry.sweep.center;
        let bisector = (p1 - center) + (p2 - center);
        let length = bisector.length();
        if length < *radius * T::from(1e-3).unwrap() {
            // The points are the ends of a half circle.
            return seg_midpoint(self.v1, self.v2);
        }
        center + bisector.scale(*radius / length)
    }

    /// Coefficients `(a, b, c)` of the curve `a * |q|^2 + b . q + c = 0` the segment lies on, where
    /// `q` is relative to `origin`.
    ///
    /// They are taken from the chord and the bulge. The center of a shallow arc is so far away that
    /// intersects computed from it are less precise than `pos_equal_eps`.
    fn curve(&self, origin: Vector2<T>) -> (T, Vector2<T>, T) {
        let bulge = if self.arc.is_some() {
            self.v1.bulge
        } else {
            T::zero()
        };
        let start = self.v1.pos() - origin;
        let chord = self.v2.pos() - self.v1.pos();
        let a = T::two() * bulge;
        // relative to the segment start, where c is zero
        let b = chord.scale(-a) - chord.perp().scale(T::one() - bulge * bulge);
        (
            a,
            b - start.scale(T::two() * a),
            a * start.length_squared() - b.dot(start),
        )
    }

    /// Points where the lines or circles the segments lie on intersect. If they miss each other then
    /// the point where they are nearest is returned.
    fn curve_intersects(&self, other: &Self) -> [Option<Vector2<T>>; 2] {
        // Near the arc if there is one, the ends of a line may be far from the intersects.
        let origin = if self.arc.is_some() {
            self.v1.pos()
        } else {
            other.v1.pos()
        };
        let (a1, b1, c1) = self.curve(origin);
        let (a2, b2, c2) = other.curve(origin);

        // Line through the intersects, it is one of the segments if that is a line.
        let normal = b1.scale(a2) - b2.scale(a1);
        let ((normal, offset), (a, b, c)) = if a1 == T::zero() {
            ((b1, c1), (a2, b2, c2))
        } else if a2 == T::zero() {
            ((b2, c2), (a1, b1, c1))
        } else if a1.abs() > a2.abs() {
            ((normal, c1 * a2 - c2 * a1), (a1, b1, c1))
        } else {
            ((normal, c1 * a2 - c2 * a1), (a2, b2, c2))
        };
        let length = normal.length();
        if length == T::zero() {
            return [None; 2];
        }
        let foot = normal.scale(-offset / (length * length));
        let direction = normal.perp().scale(T::one() / length);

        // Solve for the distance from foot along the line.
        let half_b = a * foot.dot(direction) + b.dot(direction) / T::two();
        let c = a * foot.length_squared() + b.dot(foot) + c;
        let point = |t: T| Some(origin + foot + direction.scale(t));
        let discriminant = half_b * half_b - a * c;
        if discriminant <= T::zero() {
            return [(a != T::zero()).then(|| -half_b / a).and_then(point), None];
        }
        let root = discriminant.sqrt();
        let sum = if half_b < T::zero() {
            root - half_b
        } else {
            -half_b - root
        };
        [
            point(c / sum),
            (a != T::zero()).then(|| sum / a).and_then(point),
        ]
    }
}

/// Largest difference in x or y between two segment ends which [`pline_seg_contact`] takes for one
/// point.
///
/// This is more than `pos_equal_eps`. Otherwise two corners just over it apart would each lie on the
/// segments of the other one, and overlaps of almost no length would be found between them.
pub(crate) fn contact_reach<T>(pos_equal_eps: T) -> T
where
    T: Real,
{
    pos_equal_eps * T::from(3.0).unwrap()
}

/// Whether [`pline_seg_contact`] takes two segment ends for one point, that of the second segment.
pub(crate) fn ends_meet<T>(end1: Vector2<T>, end2: Vector2<T>, pos_equal_eps: T) -> bool
where
    T: Real,
{
    end1.fuzzy_eq_eps(end2, contact_reach(pos_equal_eps))
}

/// Finds where two polyline segments touch, cross or overlap within `pos_equal_eps`.
///
/// Unlike [`pline_seg_intr`] this guarantees that a segment end lying within `pos_equal_eps` of the
/// other segment is always reported, that an intersect which cannot be told apart from such an end
/// is reported at that end, and that segments of any kind (including a line with an arc) which run
/// within `pos_equal_eps` of each other between two such ends are reported as overlapping. Adjacent
/// segments therefore always agree about what happens at the vertex they share.
///
/// Points are ordered according to the second segment direction.
#[must_use]
pub(crate) fn pline_seg_contact<T>(
    v1: PlineVertex<T>,
    v2: PlineVertex<T>,
    u1: PlineVertex<T>,
    u2: PlineVertex<T>,
    pos_equal_eps: T,
) -> PlineSegIntr<T>
where
    T: Real,
{
    let v = ContactSeg::new(v1, v2, pos_equal_eps);
    let u = ContactSeg::new(u1, u2, pos_equal_eps);

    // A segment so short that both its ends are at one end of the other segment touches it there as
    // a single point, unless it really runs along it. The segment which follows reports the point.
    let is_at = |p: Vector2<T>| {
        ends_meet(p, u1.pos(), pos_equal_eps) && ends_meet(p, u2.pos(), pos_equal_eps)
    };
    if is_at(v1.pos()) || is_at(v2.pos()) {
        // The order grows by twice the length in the direction of the segment, and it does not grow
        // behind its ends.
        let progress = seg_point_order(v1, v2, u2.pos()) - seg_point_order(v1, v2, u1.pos());
        let runs_along = progress.abs() > (u2.pos() - u1.pos()).length();
        if !(runs_along && v.contains(u1.pos()) && v.contains(u2.pos())) {
            return PlineSegIntr::NoIntersect;
        }
    }

    // At most four segment ends and two intersects.
    let mut points = [Vector2::zero(); 6];
    let mut count = 0;
    let mut add = |points: &mut [Vector2<T>; 6], point: Vector2<T>| {
        if !points[..count]
            .iter()
            .any(|p| p.fuzzy_eq_eps(point, pos_equal_eps))
        {
            points[count] = point;
            count += 1;
        }
        count
    };

    let mut end_count = 0;
    let (v_ends, u_ends) = ([v1.pos(), v2.pos()], [u1.pos(), u2.pos()]);
    for end in u_ends {
        if v_ends.iter().any(|&p| ends_meet(p, end, pos_equal_eps)) || v.contains(end) {
            end_count = add(&mut points, end);
        }
    }
    for end in v_ends {
        if !u_ends.iter().any(|&p| ends_meet(p, end, pos_equal_eps)) && u.contains(end) {
            end_count = add(&mut points, end);
        }
    }

    // The segments run together from one point to the other.
    let run_together = |p1: Vector2<T>, p2: Vector2<T>| v.contains(u.midpoint_between(p1, p2));

    let mut count = end_count;
    for point in v.curve_intersects(&u).into_iter().flatten() {
        let is_at_end = |&end: &Vector2<T>| {
            end.fuzzy_eq_eps(point, T::two() * contact_reach(pos_equal_eps))
                || (v.contains(end) && u.contains(end) && run_together(end, point))
        };
        if v.contains(point) && u.contains(point) && !points[..end_count].iter().any(is_at_end) {
            count = add(&mut points, point);
        }
    }

    let points = &mut points[..count];
    let order = |p: &Vector2<T>| seg_point_order(u1, u2, *p);
    points.sort_unstable_by(|p1, p2| order(p1).total_cmp(&order(p2)));
    match *points {
        [] => PlineSegIntr::NoIntersect,
        [point] => PlineSegIntr::OneIntersect { point },
        [point1, .., point2] => {
            if !run_together(point1, point2) {
                PlineSegIntr::TwoIntersects { point1, point2 }
            } else if u.arc.is_none() {
                PlineSegIntr::OverlappingLines { point1, point2 }
            } else {
                PlineSegIntr::OverlappingArcs { point1, point2 }
            }
        }
    }
}
