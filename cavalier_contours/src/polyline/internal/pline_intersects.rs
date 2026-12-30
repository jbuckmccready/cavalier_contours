//! Internal polyline intersection implementation and intermediate types.
//!
//! The public items in this module are exposed only so workspace visualization and tests can
//! inspect intermediate algorithm results.

use crate::{
    core::{
        Control,
        math::Vector2,
        traits::{ControlFlow, Real},
    },
    polyline::{
        FindIntersectsOptions, PlineBasicIntersect, PlineIntersect, PlineIntersectFilterItem,
        PlineIntersectVisitContext, PlineIntersectVisitor, PlineIntersectsCollection,
        PlineOverlappingIntersect, PlineSegIntr, PlineSource, PlineVertex, PlineView,
        PlineViewData, TwoPlinesIntersectFilterItem, TwoPlinesIntersectVisitor, contact_reach,
        ends_meet, pline_seg_contact, pline_seg_intr, seg_fast_approx_bounding_box,
        seg_point_order, seg_split_at_point, seg_tangent_vector,
    },
};
use static_aabb2d_index as aabb_index;
use static_aabb2d_index::StaticAABB2DIndex;

/// Finds the intersects of two polyline segments, see [`pline_seg_intr`].
type SegIntrFn<T> =
    fn(PlineVertex<T>, PlineVertex<T>, PlineVertex<T>, PlineVertex<T>, T) -> PlineSegIntr<T>;

/// Visits all local self intersects of the polyline. Local self intersects are defined as between
/// two polyline segments that share a vertex.
///
/// The visitor filters each segment before the detailed intersection test.
pub fn visit_local_self_intersects<P, T, C, V>(polyline: &P, visitor: &mut V, pos_equal_eps: T) -> C
where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
    C: ControlFlow,
    V: PlineIntersectVisitor<T, C>,
{
    let vc = polyline.vertex_count();
    if vc < 2 {
        return C::continuing();
    }

    if vc == 2 {
        if !polyline.is_closed() {
            return C::continuing();
        }
        if visitor
            .filter_map(PlineIntersectFilterItem::LocalSegment(0))
            .is_none()
        {
            return C::continuing();
        }
        if visitor
            .filter_map(PlineIntersectFilterItem::LocalSegment(1))
            .is_none()
        {
            return C::continuing();
        }
        // check if entirely overlaps self
        if polyline.at(0).bulge.fuzzy_eq(-polyline.at(1).bulge) {
            // overlapping
            return visitor.visit(PlineIntersect::Overlapping(PlineOverlappingIntersect::new(
                0,
                1,
                polyline.at(0).pos(),
                polyline.at(1).pos(),
            )));
        }
        return C::continuing();
    }

    let mut visit_indexes =
        |i: usize, j: usize, k: usize| {
            if visitor
                .filter_map(PlineIntersectFilterItem::LocalSegment(i))
                .is_none()
                || visitor
                    .filter_map(PlineIntersectFilterItem::LocalSegment(j))
                    .is_none()
            {
                return C::continuing();
            }

            let v1 = polyline.at(i);
            let v2 = polyline.at(j);
            let v3 = polyline.at(k);

            // testing for intersection between v1->v2 and v2->v3 segments
            if v1.pos().fuzzy_eq_eps(v2.pos(), pos_equal_eps) {
                // singularity
                try_cf!(visitor.visit(PlineIntersect::Overlapping(
                    PlineOverlappingIntersect::new(i, j, v1.pos(), v2.pos())
                )));
            } else {
                match pline_seg_intr(v1, v2, v2, v3, pos_equal_eps) {
                    PlineSegIntr::NoIntersect => {}
                    PlineSegIntr::TangentIntersect { point }
                    | PlineSegIntr::OneIntersect { point } => {
                        if !point.fuzzy_eq_eps(v2.pos(), pos_equal_eps) {
                            try_cf!(visitor.visit(PlineIntersect::Basic(
                                PlineBasicIntersect::new(i, j, point)
                            )));
                        }
                    }
                    PlineSegIntr::TwoIntersects { point1, point2 } => {
                        if !point1.fuzzy_eq_eps(v2.pos(), pos_equal_eps) {
                            try_cf!(visitor.visit(PlineIntersect::Basic(
                                PlineBasicIntersect::new(i, j, point1)
                            )));
                        }

                        if !point2.fuzzy_eq_eps(v2.pos(), pos_equal_eps) {
                            try_cf!(visitor.visit(PlineIntersect::Basic(
                                PlineBasicIntersect::new(i, j, point2)
                            )));
                        }
                    }
                    PlineSegIntr::OverlappingLines { point1, point2 }
                    | PlineSegIntr::OverlappingArcs { point1, point2 } => {
                        try_cf!(visitor.visit(PlineIntersect::Overlapping(
                            PlineOverlappingIntersect::new(i, j, point1, point2)
                        )));
                    }
                }
            }

            C::continuing()
        };

    for i in 2..vc {
        try_cf!(visit_indexes(i - 2, i - 1, i));
    }

    if polyline.is_closed() {
        // we tested for intersect between segments at indexes 0->1, 1->2 and everything up to and
        // including (count-3)->(count-2), (count-2)->(count-1), polyline is closed so now test
        // [(count-2)->(count-1), (count-1)->0] and [(count-1)->0, 0->1]
        try_cf!(visit_indexes(vc - 2, vc - 1, 0));
        try_cf!(visit_indexes(vc - 1, 0, 1));
    }
    C::continuing()
}

/// Visits all global self intersects of the polyline. Global self intersects are defined as between
/// two polyline segments that do not share a vertex.
///
/// In the case of two intersects on one segment the intersects will be added as two
/// [`PlineBasicIntersect`] in the order of distance from the start of the second segment.
///
/// In the case of an intersect at the very start of a polyline segment the vertex index of the
/// start of that segment is recorded (unless the polyline is open and the intersect is at the very
/// end of the polyline, then the second to last vertex index is used to maintain that it represents
/// the start of a polyline segment).
///
/// The visitor resolves and filters the outer spatial-index item before its query, then resolves
/// and filters each query hit before the detailed intersection test.
pub fn visit_global_self_intersects<P, T, C, V>(
    polyline: &P,
    aabb_index: &StaticAABB2DIndex<T>,
    visitor: &mut V,
    pos_equal_eps: T,
) -> C
where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
    C: ControlFlow,
    V: PlineIntersectVisitor<T, C>,
{
    let vc = polyline.vertex_count();

    if vc < 3 {
        return C::continuing();
    }

    let mut query_stack = Vec::with_capacity(8);

    // iterate all segment bounding boxes in the spatial index querying itself to test for self
    // intersects
    let mut cf = C::continuing();
    for (&item, aabb) in aabb_index
        .item_indices()
        .iter()
        .zip(aabb_index.item_boxes().iter())
    {
        let Some(i) = visitor.filter_map(PlineIntersectFilterItem::GlobalAabbItem(item)) else {
            continue;
        };
        let j = polyline.next_wrapping_index(i);
        let v1 = polyline.at(i);
        let v2 = polyline.at(j);
        let mut query_visitor = |hit_item: usize| {
            let Some(hit_i) =
                visitor.filter_map(PlineIntersectFilterItem::GlobalAabbItem(hit_item))
            else {
                return aabb_index::Control::Continue;
            };
            // Each pair is returned once from each segment's query. Process it only when the
            // queried segment has the lower start index.
            if hit_i <= i {
                return aabb_index::Control::Continue;
            }

            let hit_j = polyline.next_wrapping_index(hit_i);
            // skip local segments
            if i == hit_j || j == hit_i {
                return aabb_index::Control::Continue;
            }
            let u1 = polyline.at(hit_i);
            let u2 = polyline.at(hit_j);
            let skip_intr_at_end = |intr: Vector2<T>| -> bool {
                // skip intersect if it is at end point of either pline segment since it will be
                // found again by another segment with the intersect at its start point (this is
                // true even for an open polyline since we're finding self intersects)
                v2.pos().fuzzy_eq_eps(intr, pos_equal_eps)
                    && u2.pos().fuzzy_eq_eps(intr, pos_equal_eps)
            };

            match pline_seg_intr(v1, v2, u1, u2, pos_equal_eps) {
                PlineSegIntr::NoIntersect => {}
                PlineSegIntr::TangentIntersect { point } | PlineSegIntr::OneIntersect { point } => {
                    if !skip_intr_at_end(point) {
                        cf = visitor.visit(PlineIntersect::Basic(PlineBasicIntersect::new(
                            i, hit_i, point,
                        )));
                        if cf.should_break() {
                            return aabb_index::Control::Break(());
                        }
                    }
                }
                PlineSegIntr::TwoIntersects { point1, point2 } => {
                    if !skip_intr_at_end(point1) {
                        cf = visitor.visit(PlineIntersect::Basic(PlineBasicIntersect::new(
                            i, hit_i, point1,
                        )));
                        if cf.should_break() {
                            return aabb_index::Control::Break(());
                        }
                    }

                    if !skip_intr_at_end(point2) {
                        cf = visitor.visit(PlineIntersect::Basic(PlineBasicIntersect::new(
                            i, hit_i, point2,
                        )));
                        if cf.should_break() {
                            return aabb_index::Control::Break(());
                        }
                    }
                }
                PlineSegIntr::OverlappingLines { point1, point2 }
                | PlineSegIntr::OverlappingArcs { point1, point2 } => {
                    if !skip_intr_at_end(point1) {
                        cf = visitor.visit(PlineIntersect::Overlapping(
                            PlineOverlappingIntersect::new(i, hit_i, point1, point2),
                        ));
                        if cf.should_break() {
                            return aabb_index::Control::Break(());
                        }
                    }
                }
            }

            aabb_index::Control::Continue
        };

        aabb_index.visit_query_with_stack(
            aabb.min_x - pos_equal_eps,
            aabb.min_y - pos_equal_eps,
            aabb.max_x + pos_equal_eps,
            aabb.max_y + pos_equal_eps,
            &mut query_visitor,
            &mut query_stack,
        );

        if cf.should_break() {
            break;
        }
    }

    cf
}

struct BasicIntersectVisitor<T, F> {
    intrs: Vec<PlineBasicIntersect<T>>,
    include_overlapping: bool,
    filter: F,
}

impl<T, F> PlineIntersectVisitor<T, Control> for BasicIntersectVisitor<T, F>
where
    T: Real,
    F: Fn(PlineIntersectFilterItem) -> Option<usize>,
{
    #[inline]
    fn filter_map(&self, item: PlineIntersectFilterItem) -> Option<usize> {
        (self.filter)(item)
    }

    fn visit(&mut self, intersect: PlineIntersect<T>) -> Control {
        match intersect {
            PlineIntersect::Basic(intr) => self.intrs.push(intr),
            PlineIntersect::Overlapping(intr) if self.include_overlapping => {
                self.intrs.push(PlineBasicIntersect::new(
                    intr.start_index1,
                    intr.start_index2,
                    intr.point1,
                ));

                self.intrs.push(PlineBasicIntersect::new(
                    intr.start_index1,
                    intr.start_index2,
                    intr.point2,
                ));
            }
            PlineIntersect::Overlapping(_) => {}
        }

        ControlFlow::continuing()
    }
}

/// Find all self intersects of a polyline. If `include_overlapping` is `true` then overlapping
/// intersects are returned as two basic intersects, one at each end of the overlap. If
/// `include_overlapping` is `false` then overlapping intersects are not returned.
pub fn all_self_intersects_as_basic<P, T>(
    polyline: &P,
    aabb_index: &StaticAABB2DIndex<T>,
    include_overlapping: bool,
    pos_equal_eps: T,
) -> Vec<PlineBasicIntersect<T>>
where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut visitor = BasicIntersectVisitor {
        intrs: Vec::new(),
        include_overlapping,
        filter: |item: PlineIntersectFilterItem| Some(item.index()),
    };

    visit_local_self_intersects(polyline, &mut visitor, pos_equal_eps);
    visit_global_self_intersects(polyline, aabb_index, &mut visitor, pos_equal_eps);

    visitor.intrs
}

/// Finds all self-intersections accepted by `filter`.
///
/// The filter accepts or rejects local segment indexes and resolves global spatial-index item IDs
/// to polyline segment indexes. Returning `None` excludes an item before its detailed intersection
/// tests.
pub fn all_self_intersects_as_basic_filtered<P, T, F>(
    polyline: &P,
    aabb_index: &StaticAABB2DIndex<T>,
    filter: F,
    include_overlapping: bool,
    pos_equal_eps: T,
) -> Vec<PlineBasicIntersect<T>>
where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
    F: Fn(PlineIntersectFilterItem) -> Option<usize>,
{
    let mut visitor = BasicIntersectVisitor {
        intrs: Vec::new(),
        include_overlapping,
        filter,
    };

    visit_local_self_intersects(polyline, &mut visitor, pos_equal_eps);
    visit_global_self_intersects(polyline, aabb_index, &mut visitor, pos_equal_eps);

    visitor.intrs
}

/// Visits intersections between two polylines.
///
/// The visitor filters each second-polyline segment before its spatial query and resolves each
/// first-polyline spatial-index hit before its detailed intersection test.
pub fn visit_intersects<P, O, T, C, V>(
    pline1: &P,
    pline2: &O,
    visitor: &mut V,
    options: &FindIntersectsOptions<T>,
) where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
    V: TwoPlinesIntersectVisitor<T, C>,
    C: ControlFlow,
{
    visit_intersects_with(
        pline1,
        pline2,
        visitor,
        options,
        options.pos_equal_eps,
        pline_seg_intr,
    );
}

/// Same as [`visit_intersects`] with the function given to find the intersects of two segments.
///
/// The function is called for segments whose bounding boxes are at most `reach` apart.
fn visit_intersects_with<P, O, T, C, V>(
    pline1: &P,
    pline2: &O,
    visitor: &mut V,
    options: &FindIntersectsOptions<T>,
    reach: T,
    seg_intr: SegIntrFn<T>,
) where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
    V: TwoPlinesIntersectVisitor<T, C>,
    C: ControlFlow,
{
    if pline1.vertex_count() < 2 || pline2.vertex_count() < 2 {
        return;
    }

    let constructed_index1;
    let pline1_aabb_index = if let Some(x) = options.pline1_aabb_index {
        x
    } else {
        constructed_index1 = pline1.create_approx_aabb_index();
        &constructed_index1
    };

    let mut query_stack = Vec::with_capacity(8);

    for (i2, j2) in pline2.iter_segment_indexes() {
        if visitor
            .filter(TwoPlinesIntersectFilterItem::Pline2Segment(i2))
            .is_none()
        {
            continue;
        }
        let pline2_context = PlineIntersectVisitContext::<T> {
            vertex_index: i2,
            v1: pline2.at(i2),
            v2: pline2.at(j2),
        };

        let mut query_visitor = |item1: usize| {
            let Some(i1) = visitor.filter(TwoPlinesIntersectFilterItem::Pline1AabbItem(item1))
            else {
                return aabb_index::Control::Continue;
            };
            let j1 = pline1.next_wrapping_index(i1);

            let pline1_context = PlineIntersectVisitContext::<T> {
                vertex_index: i1,
                v1: pline1.at(i1),
                v2: pline1.at(j1),
            };

            if visitor
                .visit(
                    seg_intr(
                        pline1_context.v1,
                        pline1_context.v2,
                        pline2_context.v1,
                        pline2_context.v2,
                        options.pos_equal_eps,
                    ),
                    &pline1_context,
                    &pline2_context,
                )
                .should_break()
            {
                aabb_index::Control::Break(())
            } else {
                aabb_index::Control::Continue
            }
        };

        let bb = seg_fast_approx_bounding_box(pline2_context.v1, pline2_context.v2);

        pline1_aabb_index.visit_query_with_stack(
            bb.min_x - reach,
            bb.min_y - reach,
            bb.max_x + reach,
            bb.max_y + reach,
            &mut query_visitor,
            &mut query_stack,
        );
    }
}

/// Find all intersects between two polylines.
///
/// In the case of overlapping intersects `point1` is always closest to the start of the second
/// segment (`start_index2`) and `point2` furthest from the start of the second segment.
///
/// In the case of two intersects on one segment the intersects will be added as two
/// [`PlineBasicIntersect`] in the order of distance from the start of the second segment.
///
/// In the case of an intersect at the very start of a polyline segment the vertex index of the
/// start of that segment is recorded (unless the polyline is open and the intersect is at the very
/// end of the polyline, then the second to last vertex index is used to maintain that it represents
/// the start of a polyline segment).
struct FindIntersectsVisitor<'a, P, O, T, F>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    pline1: &'a P,
    pline2: &'a O,
    result: PlineIntersectsCollection<T>,
    // Segment indexes that may have duplicate intersects due to overlapping segments.
    possible_duplicates1: Vec<usize>,
    possible_duplicates2: Vec<usize>,
    // Last segment start indexes for open polylines, used when deciding whether to skip an
    // intersect at a segment endpoint.
    open1_last_idx: usize,
    open2_last_idx: usize,
    pos_equal_eps: T,
    filter: F,
}

impl<'a, P, O, T, F> FindIntersectsVisitor<'a, P, O, T, F>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    fn new(pline1: &'a P, pline2: &'a O, pos_equal_eps: T, filter: F) -> Self {
        Self {
            pline1,
            pline2,
            result: PlineIntersectsCollection::new_empty(),
            possible_duplicates1: Vec::new(),
            possible_duplicates2: Vec::new(),
            open1_last_idx: pline1.vertex_count() - 2,
            open2_last_idx: pline2.vertex_count() - 2,
            pos_equal_eps,
            filter,
        }
    }

    fn finish(mut self) -> PlineIntersectsCollection<T> {
        if self.possible_duplicates1.is_empty() && self.possible_duplicates2.is_empty() {
            return self.result;
        }
        self.possible_duplicates1.sort_unstable();
        self.possible_duplicates1.dedup();
        self.possible_duplicates2.sort_unstable();
        self.possible_duplicates2.dedup();

        // Remove duplicate points caused by endpoint intersects that are also part of an overlap.
        self.result.basic_intersects.retain(|intr| {
            if self
                .possible_duplicates1
                .binary_search(&intr.start_index1)
                .is_ok()
                && intr
                    .point
                    .fuzzy_eq_eps(self.pline1.at(intr.start_index1).pos(), self.pos_equal_eps)
            {
                return false;
            }
            !(self
                .possible_duplicates2
                .binary_search(&intr.start_index2)
                .is_ok()
                && intr
                    .point
                    .fuzzy_eq_eps(self.pline2.at(intr.start_index2).pos(), self.pos_equal_eps))
        });
        self.result
    }
}

impl<P, O, T, F> TwoPlinesIntersectVisitor<T, Control> for FindIntersectsVisitor<'_, P, O, T, F>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
    F: Fn(TwoPlinesIntersectFilterItem) -> Option<usize>,
{
    #[inline]
    fn filter(&self, item: TwoPlinesIntersectFilterItem) -> Option<usize> {
        (self.filter)(item)
    }

    fn visit(
        &mut self,
        intersect: PlineSegIntr<T>,
        pline1_context: &PlineIntersectVisitContext<T>,
        pline2_context: &PlineIntersectVisitContext<T>,
    ) -> Control {
        let i1 = pline1_context.vertex_index;
        let i2 = pline2_context.vertex_index;
        let skip_intr_at_end = |intr: Vector2<T>| {
            // Skip an intersect at a segment endpoint because the next segment will find it at its
            // start point. Keep it at the end of an open polyline, where there is no next segment.
            (pline1_context
                .v2
                .pos()
                .fuzzy_eq_eps(intr, self.pos_equal_eps)
                && (self.pline1.is_closed() || i1 != self.open1_last_idx))
                || (pline2_context
                    .v2
                    .pos()
                    .fuzzy_eq_eps(intr, self.pos_equal_eps)
                    && (self.pline2.is_closed() || i2 != self.open2_last_idx))
        };
        let mut add = |point| {
            if !skip_intr_at_end(point) {
                self.result
                    .basic_intersects
                    .push(PlineBasicIntersect::new(i1, i2, point));
            }
        };

        match intersect {
            PlineSegIntr::NoIntersect => {}
            PlineSegIntr::TangentIntersect { point } | PlineSegIntr::OneIntersect { point } => {
                add(point);
            }
            PlineSegIntr::TwoIntersects { point1, point2 } => {
                add(point1);
                add(point2);
            }
            PlineSegIntr::OverlappingLines { point1, point2 }
            | PlineSegIntr::OverlappingArcs { point1, point2 } => {
                self.result
                    .overlapping_intersects
                    .push(PlineOverlappingIntersect::new(i1, i2, point1, point2));
                if pline1_context
                    .v2
                    .pos()
                    .fuzzy_eq_eps(point1, self.pos_equal_eps)
                    || pline1_context
                        .v2
                        .pos()
                        .fuzzy_eq_eps(point2, self.pos_equal_eps)
                {
                    self.possible_duplicates1
                        .push(self.pline1.next_wrapping_index(i1));
                }
                if pline2_context
                    .v2
                    .pos()
                    .fuzzy_eq_eps(point1, self.pos_equal_eps)
                    || pline2_context
                        .v2
                        .pos()
                        .fuzzy_eq_eps(point2, self.pos_equal_eps)
                {
                    self.possible_duplicates2
                        .push(self.pline2.next_wrapping_index(i2));
                }
            }
        }
        Control::Continue
    }
}

pub fn find_intersects<P, O, T>(
    pline1: &P,
    pline2: &O,
    options: &FindIntersectsOptions<T>,
) -> PlineIntersectsCollection<T>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    if pline1.vertex_count() < 2 || pline2.vertex_count() < 2 {
        return PlineIntersectsCollection::new_empty();
    }

    let mut visitor = FindIntersectsVisitor::new(
        pline1,
        pline2,
        options.pos_equal_eps,
        |item: TwoPlinesIntersectFilterItem| Some(item.index()),
    );
    visit_intersects(pline1, pline2, &mut visitor, options);
    visitor.finish()
}

/// Drops overlaps which lie inside a longer overlap of the same segment of `pline`, whose index is
/// given by `segment`, and sorts the rest along `pline`. Of overlaps with the same ends all are kept
/// if `keep_equal`, otherwise one.
fn drop_nested_overlaps<P, T>(
    pline: &P,
    overlaps: &mut Vec<PlineOverlappingIntersect<T>>,
    segment: impl Fn(&PlineOverlappingIntersect<T>) -> usize,
    keep_equal: bool,
) where
    P: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    if overlaps.len() < 2 {
        return;
    }

    // Segment index, start and end of each overlap.
    let mut spans: Vec<_> = overlaps
        .iter()
        .map(|o| {
            let index = segment(o);
            let (start, end) = (pline.at(index), pline.at(pline.next_wrapping_index(index)));
            let order1 = seg_point_order(start, end, o.point1);
            let order2 = seg_point_order(start, end, o.point2);
            if order1 < order2 {
                (index, order1, order2, *o)
            } else {
                (index, order2, order1, *o)
            }
        })
        .collect();
    spans.sort_unstable_by(|a, b| {
        (a.0.cmp(&b.0))
            .then_with(|| a.1.total_cmp(&b.1))
            .then_with(|| b.2.total_cmp(&a.2))
            .then_with(|| a.3.start_index1.cmp(&b.3.start_index1))
            .then_with(|| a.3.start_index2.cmp(&b.3.start_index2))
    });

    let mut kept: Vec<(usize, T, T, PlineOverlappingIntersect<T>)> =
        Vec::with_capacity(spans.len());
    // Whether the middle of the first span lies in the other one.
    let is_inside = |a: &(usize, T, T, _), b: &(usize, T, T, _)| {
        let middle = (a.1 + a.2) / T::two();
        a.0 == b.0 && b.1 < middle && middle < b.2 && !(keep_equal && a.1 == b.1 && a.2 == b.2)
    };
    for span in spans {
        let mut is_nested = false;
        while let Some(last) = kept.last() {
            if last.2 - last.1 >= span.2 - span.1 {
                is_nested = is_inside(&span, last);
                break;
            }
            if !is_inside(last, &span) {
                break;
            }
            kept.pop();
        }
        if !is_nested {
            kept.push(span);
        }
    }
    overlaps.clear();
    overlaps.extend(kept.into_iter().map(|(.., overlap)| overlap));
}

/// Whether `point` lies strictly between the ends of an overlap along the segment `index`.
fn is_between<S, T>(pline: &S, index: usize, overlap: [Vector2<T>; 2], point: Vector2<T>) -> bool
where
    S: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let (start, end) = (pline.at(index), pline.at(pline.next_wrapping_index(index)));
    let [order1, order2] = overlap.map(|p| seg_point_order(start, end, p));
    let order = seg_point_order(start, end, point);
    (order1 < order && order < order2) || (order2 < order && order < order1)
}

/// Returns a test whether a contact lies inside an overlap of either polyline, not at its end.
///
/// There the polylines leave each other so slowly that they still cross behind the corner at which
/// the overlap ends. The overlap and its end already tell all about such a place.
fn overlap_interior_test<'a, P, O, T>(
    pline1: &'a P,
    pline2: &'a O,
    overlaps: &'a [PlineOverlappingIntersect<T>],
) -> impl Fn(&PlineBasicIntersect<T>) -> bool + 'a
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    debug_assert!(overlaps.is_sorted_by_key(|o| o.start_index2));
    let mut by_index1: Vec<&PlineOverlappingIntersect<T>> = overlaps.iter().collect();
    by_index1.sort_unstable_by_key(|o| o.start_index1);

    move |intr| {
        let (i1, i2) = (intr.start_index1, intr.start_index2);
        let first = overlaps.partition_point(|o| o.start_index2 < i2);
        let on_pline2 = overlaps[first..]
            .iter()
            .take_while(|o| o.start_index2 == i2)
            .any(|o| is_between(pline2, i2, [o.point1, o.point2], intr.point));
        let first = by_index1.partition_point(|o| o.start_index1 < i1);
        on_pline2
            || by_index1[first..]
                .iter()
                .take_while(|o| o.start_index1 == i1)
                .any(|o| is_between(pline1, i1, [o.point1, o.point2], intr.point))
    }
}

/// Find all contacts between two closed polylines for a boolean operation.
///
/// Same as [`find_intersects`] but the segments are compared by `pline_seg_contact`, so segments
/// which touch or run together within `pos_equal_eps` are always recognized as such.
pub fn find_contacts<P, O, T>(
    pline1: &P,
    pline2: &O,
    options: &FindIntersectsOptions<T>,
) -> PlineIntersectsCollection<T>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    if pline1.vertex_count() < 2 || pline2.vertex_count() < 2 {
        return PlineIntersectsCollection::new_empty();
    }

    let eps = options.pos_equal_eps;
    let mut basic_intersects = Vec::new();
    let mut overlapping_intersects = Vec::new();
    let mut visitor = |contact: PlineSegIntr<T>,
                       pline1_context: &PlineIntersectVisitContext<T>,
                       pline2_context: &PlineIntersectVisitContext<T>| {
        let i1 = pline1_context.vertex_index;
        let i2 = pline2_context.vertex_index;
        let mut add = |point: Vector2<T>| {
            // A contact at the end of a segment is found again at the start of the next one.
            let is_end2 = point == pline2_context.v2.pos();
            let is_end1 = point == pline1_context.v2.pos()
                || (point == pline2_context.v1.pos()
                    && ends_meet(pline1_context.v2.pos(), point, eps));
            if !is_end1 && !is_end2 {
                basic_intersects.push(PlineBasicIntersect::new(i1, i2, point));
            }
        };
        match contact {
            PlineSegIntr::NoIntersect => {}
            PlineSegIntr::TangentIntersect { point } | PlineSegIntr::OneIntersect { point } => {
                add(point);
            }
            PlineSegIntr::TwoIntersects { point1, point2 } => {
                add(point1);
                add(point2);
            }
            PlineSegIntr::OverlappingLines { point1, point2 }
            | PlineSegIntr::OverlappingArcs { point1, point2 } => {
                overlapping_intersects.push(PlineOverlappingIntersect::new(i1, i2, point1, point2));
            }
        }
        aabb_index::Control::<()>::Continue
    };
    visit_intersects_with(
        pline1,
        pline2,
        &mut visitor,
        options,
        contact_reach(eps),
        pline_seg_contact,
    );

    // Near a sharp corner one segment may overlap both segments of the other polyline which meet
    // there. Only the longer overlap counts, otherwise that part would be passed twice. If pline2
    // goes along the same part of pline1 there and back then it is a spike and both count, because
    // overlapping slices follow pline2.
    drop_nested_overlaps(
        pline1,
        &mut overlapping_intersects,
        |o| o.start_index1,
        true,
    );
    drop_nested_overlaps(
        pline2,
        &mut overlapping_intersects,
        |o| o.start_index2,
        false,
    );

    // The ends of overlaps are found also by the segments which follow.
    if !overlapping_intersects.is_empty() {
        let compare_points = |a: &Vector2<T>, b: &Vector2<T>| {
            // adding zero makes negative zero equal to zero
            let key = |p: &Vector2<T>| (p.x + T::zero(), p.y + T::zero());
            let ((ax, ay), (bx, by)) = (key(a), key(b));
            ax.total_cmp(&bx).then_with(|| ay.total_cmp(&by))
        };
        let mut overlap_ends = Vec::with_capacity(2 * overlapping_intersects.len());
        for overlap in &overlapping_intersects {
            overlap_ends.extend([overlap.point1, overlap.point2]);
        }
        overlap_ends.sort_unstable_by(compare_points);
        let is_overlap_end = |point: &Vector2<T>| {
            overlap_ends
                .binary_search_by(|end| compare_points(end, point))
                .is_ok()
        };
        let is_in_overlap = overlap_interior_test(pline1, pline2, &overlapping_intersects);
        basic_intersects.retain(|intr| {
            if is_overlap_end(&intr.point) || is_in_overlap(intr) {
                return false;
            }
            // If short segments of pline2 lead from the end of an overlap to this vertex and all of
            // them are at one vertex of pline1 then it is still the same contact.
            let corner = pline1.at(intr.start_index1).pos();
            let mut i = intr.start_index2;
            if intr.point != pline2.at(i).pos() || !ends_meet(corner, intr.point, eps) {
                return true;
            }
            loop {
                i = pline2.prev_wrapping_index(i);
                let previous = pline2.at(i).pos();
                if i == intr.start_index2 || !ends_meet(corner, previous, eps) {
                    return true;
                }
                if is_overlap_end(&previous) {
                    return false;
                }
            }
        });
    }
    PlineIntersectsCollection::new(basic_intersects, overlapping_intersects)
}

/// Finds intersections accepted by `filter`.
///
/// The filter resolves first-polyline spatial-index item IDs and accepts or rejects second-polyline
/// segment indexes. Returning `None` for a second-polyline segment skips its spatial query;
/// returning `None` for a first-polyline item skips its detailed intersection test.
pub fn find_intersects_filtered<P, O, T, F>(
    pline1: &P,
    pline2: &O,
    pline1_aabb_index: &StaticAABB2DIndex<T>,
    filter: F,
    pos_equal_eps: T,
) -> PlineIntersectsCollection<T>
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
    F: Fn(TwoPlinesIntersectFilterItem) -> Option<usize>,
{
    if pline1.vertex_count() < 2 || pline2.vertex_count() < 2 {
        return PlineIntersectsCollection::new_empty();
    }

    let mut visitor = FindIntersectsVisitor::new(pline1, pline2, pos_equal_eps, filter);
    visit_intersects(
        pline1,
        pline2,
        &mut visitor,
        &FindIntersectsOptions {
            pline1_aabb_index: Some(pline1_aabb_index),
            pos_equal_eps,
        },
    );
    visitor.finish()
}

/// Find if two polylines have any intersections.
///
/// Any overlapping segments will be treated as an intersection and cause
/// `scan_for_intersect()` to return true.
pub fn scan_for_intersect<P, O, T>(
    pline1: &P,
    pline2: &O,
    options: &FindIntersectsOptions<T>,
) -> bool
where
    P: PlineSource<Num = T> + ?Sized,
    O: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut found_intersect = false;

    let mut visitor = |intersect: PlineSegIntr<T>,
                       _: &PlineIntersectVisitContext<T>,
                       _: &PlineIntersectVisitContext<T>| {
        match intersect {
            PlineSegIntr::NoIntersect => aabb_index::Control::Continue,
            PlineSegIntr::TangentIntersect { .. }
            | PlineSegIntr::OneIntersect { .. }
            | PlineSegIntr::TwoIntersects { .. }
            | PlineSegIntr::OverlappingLines { .. }
            | PlineSegIntr::OverlappingArcs { .. } => {
                found_intersect = true;
                aabb_index::Control::Break(())
            }
        }
    };

    visit_intersects(pline1, pline2, &mut visitor, options);

    found_intersect
}

/// Represents an open polyline slice where there was overlap between polylines across one or more
/// segments.
///
/// `source` polyline for `view_data` is always the second polyline.
#[derive(Debug, Copy, Clone)]
pub struct OverlappingSlice<T> {
    /// Start vertex indexes of the slice according to the original polylines that overlapped.
    pub start_indexes: (usize, usize),
    /// End vertex indexes of the slice according to the original polylines that overlapped.
    pub end_indexes: (usize, usize),
    /// View data for the slice, source is always the second polyline.
    pub view_data: PlineViewData<T>,
    /// If true then overlapping slice forms a closed loop on itself, otherwise it does not.
    pub is_loop: bool,
    /// If true then the overlapping slice was formed by segments that have opposing directions.
    pub opposing_directions: bool,
}

impl<T> OverlappingSlice<T>
where
    T: Real,
{
    pub fn new<P, R>(
        pline1: &P,
        pline2: &R,
        start_intr: &PlineOverlappingIntersect<T>,
        end_intr: Option<&PlineOverlappingIntersect<T>>,
        pos_equal_eps: T,
    ) -> Self
    where
        P: PlineSource<Num = T> + ?Sized,
        R: PlineSource<Num = T> + ?Sized,
    {
        let start_v1 = pline1.at(start_intr.start_index1);
        let start_v2 = pline1.at(pline1.next_wrapping_index(start_intr.start_index1));
        let start_u1 = pline2.at(start_intr.start_index2);
        let start_u2 = pline2.at(pline2.next_wrapping_index(start_intr.start_index2));
        let opposing_directions = {
            // tangent vectors are either going same direction or opposite direction, just test dot
            // product sign to determine if going same direction
            let t1 = seg_tangent_vector(start_v1, start_v2, start_intr.point1);
            let t2 = seg_tangent_vector(start_u1, start_u2, start_intr.point1);
            t1.dot(t2) < T::zero()
        };

        let start_indexes = (start_intr.start_index1, start_intr.start_index2);

        let create_updated_start = || {
            // create updated start by using point1 for position and determining bulge required
            // to form subsegment to point2
            let split1 = seg_split_at_point(start_u1, start_u2, start_intr.point1, pos_equal_eps);
            let split2 = seg_split_at_point(
                split1.split_vertex,
                start_u2,
                start_intr.point2,
                pos_equal_eps,
            );
            split2.updated_start
        };

        match end_intr {
            None => {
                // slice created from single overlapping intersect
                let updated_start = create_updated_start();
                let updated_end_bulge = updated_start.bulge;
                let end_point = start_intr.point2;
                let end_index_offset = 0;

                Self {
                    start_indexes,
                    end_indexes: start_indexes,
                    view_data: PlineViewData {
                        start_index: start_indexes.1,
                        end_index_offset,
                        updated_start,
                        updated_end_bulge,
                        end_point,
                        inverted_direction: false,
                    },
                    is_loop: false,
                    opposing_directions,
                }
            }
            Some(end_intr) => {
                // slice created from multiple intersects joined together end to start

                // check if end_intr forms closed loop back to start_intr
                if end_intr
                    .point2
                    .fuzzy_eq_eps(start_intr.point1, pos_equal_eps)
                {
                    // slice forms closed loop
                    Self {
                        start_indexes,
                        end_indexes: start_indexes,
                        view_data: PlineViewData {
                            start_index: start_indexes.1,
                            end_index_offset: pline2.vertex_count() - 1,
                            updated_start: start_u1,
                            updated_end_bulge: pline2.at(pline2.vertex_count() - 1).bulge,
                            end_point: end_intr.point2,
                            inverted_direction: false,
                        },
                        is_loop: true,
                        opposing_directions,
                    }
                } else {
                    // slice does not form closed loop
                    let end_point = end_intr.point2;
                    let end_indexes = (end_intr.start_index1, end_intr.start_index2);
                    let end_index_offset =
                        pline2.fwd_wrapping_dist(start_indexes.1, end_intr.start_index2);

                    // check if all on one pline2 segment or not
                    if start_intr.start_index2 == end_intr.start_index2 {
                        // slice is all on one pline2 segment
                        // updated_start positioned at start_intr.point1 and connects with end_point
                        // updated_end == updated_start
                        // end_point positioned at end_intr.point2
                        let updated_start = {
                            let split1 = seg_split_at_point(
                                start_u1,
                                start_u2,
                                start_intr.point1,
                                pos_equal_eps,
                            );
                            let split2 = seg_split_at_point(
                                split1.split_vertex,
                                start_u2,
                                end_intr.point2,
                                pos_equal_eps,
                            );
                            split2.updated_start
                        };

                        let updated_end_bulge = updated_start.bulge;

                        Self {
                            start_indexes,
                            end_indexes,
                            view_data: PlineViewData {
                                start_index: start_indexes.1,
                                end_index_offset,
                                updated_start,
                                updated_end_bulge,
                                end_point,
                                inverted_direction: false,
                            },
                            is_loop: false,
                            opposing_directions,
                        }
                    } else {
                        // slice is not on one pline2 segment
                        // updated_start positioned at start_intr.point1 and connects with start_u2
                        // updated_end positioned at end_intr.point1 and connects with end_intr.point2
                        // end_point positioned at end_intr.point2
                        let updated_start = {
                            let split1 = seg_split_at_point(
                                start_u1,
                                start_u2,
                                start_intr.point1,
                                pos_equal_eps,
                            );
                            split1.split_vertex
                        };

                        let updated_end = {
                            let end_u1 = pline2.at(end_intr.start_index2);
                            let end_u2 =
                                pline2.at(pline2.next_wrapping_index(end_intr.start_index2));

                            let split1 =
                                seg_split_at_point(end_u1, end_u2, end_intr.point1, pos_equal_eps);
                            let split2 = seg_split_at_point(
                                split1.split_vertex,
                                end_u2,
                                end_intr.point2,
                                pos_equal_eps,
                            );
                            split2.updated_start
                        };

                        Self {
                            start_indexes,
                            end_indexes,
                            view_data: PlineViewData {
                                start_index: start_indexes.1,
                                end_index_offset,
                                updated_start,
                                updated_end_bulge: updated_end.bulge,
                                end_point,
                                inverted_direction: false,
                            },
                            is_loop: false,
                            opposing_directions,
                        }
                    }
                }
            }
        }
    }

    #[inline]
    pub fn view<'a, P>(&self, source: &'a P) -> PlineView<'a, P>
    where
        P: PlineSource<Num = T> + ?Sized,
    {
        PlineView {
            source,
            data: self.view_data,
        }
    }
}

/// Sorts the overlapping `intersects` given according to `pline2` direction and vertex indexes
/// and returns all the overlapping `intersects` joined together into slices.
///
/// This function assumes the intersects given follow the convention that `point1` is closest to the
/// pline2's segment start and `point2` is furthest from the start of pline2's segment start.
pub fn sort_and_join_overlapping_intersects<P, R, T>(
    intersects: &mut [PlineOverlappingIntersect<T>],
    pline1: &P,
    pline2: &R,
    pos_equal_eps: T,
) -> Vec<OverlappingSlice<T>>
where
    P: PlineSource<Num = T> + ?Sized,
    R: PlineSource<Num = T> + ?Sized,
    T: Real,
{
    let mut result = Vec::new();

    if intersects.is_empty() {
        return result;
    }

    let order = |index: usize, point: Vector2<T>| {
        let next_index = pline2.next_wrapping_index(index);
        seg_point_order(pline2.at(index), pline2.at(next_index), point)
    };

    debug_assert!(
        intersects
            .iter()
            .all(|intr: &PlineOverlappingIntersect<T>| {
                order(intr.start_index2, intr.point1) <= order(intr.start_index2, intr.point2)
            }),
        "intersect point1 and point2 expected to be sorted according to pline2 direction!"
    );

    // sort the intersects according to pline2 direction (points within the intersects
    // are already sorted with point1 closer to start of the pline2 segment than point2)
    intersects.sort_unstable_by(|intr_a, intr_b| {
        intr_a.start_index2.cmp(&intr_b.start_index2).then_with(|| {
            // equal start_index2 so sort along the segment
            order(intr_a.start_index2, intr_a.point1)
                .total_cmp(&order(intr_b.start_index2, intr_b.point1))
        })
    });

    // An overlap which returns to its start is a loop only if it goes all the way round both
    // polylines, except for the tips of sharp corners. Otherwise it goes along a corner, or a whole
    // sliver, there and back, or one of the polylines goes on from there round another area.
    let is_whole_loop = || {
        let dist = |p1: Vector2<T>, p2: Vector2<T>| (p2 - p1).length();
        let overlap = (intersects.iter()).fold(T::zero(), |sum, i| sum + dist(i.point1, i.point2));
        let covers = |segments: &mut dyn Iterator<Item = (PlineVertex<T>, PlineVertex<T>)>| {
            T::two() * overlap
                > segments.fold(T::zero(), |sum, (a, b)| sum + dist(a.pos(), b.pos()))
        };
        let area_difference = pline1.area().abs() - pline2.area().abs();
        covers(&mut pline1.iter_segments())
            && covers(&mut pline2.iter_segments())
            && area_difference.abs() <= contact_reach(pos_equal_eps) * pline2.path_length()
    };

    // Two overlaps which meet at a point follow each other only if pline2 does not leave that point
    // between them, as it does at a sharp corner which reaches farther than the one of pline1.
    let follows = |previous: &PlineOverlappingIntersect<T>, next: &PlineOverlappingIntersect<T>| {
        if !next.point1.fuzzy_eq_eps(previous.point2, pos_equal_eps) {
            return false;
        }
        let mut index = previous.start_index2;
        while index != next.start_index2 {
            index = pline2.next_wrapping_index(index);
            if !ends_meet(pline2.at(index).pos(), next.point1, pos_equal_eps) {
                return false;
            }
        }
        true
    };

    let mut start_intr = &intersects[0];
    let mut end_intr = None;
    let mut previous_intr = start_intr;

    // skip first intr (already processed by setting start_intr)
    for intr in intersects.iter().skip(1) {
        // check if intr start point connects with end_intr end point
        if follows(previous_intr, intr)
            && (!intr.point2.fuzzy_eq_eps(start_intr.point1, pos_equal_eps) || is_whole_loop())
        {
            end_intr = Some(intr);
        } else {
            // intr does not join with previous intr, cap off slice and add to result
            let slice = OverlappingSlice::new(pline1, pline2, start_intr, end_intr, pos_equal_eps);
            result.push(slice);

            start_intr = intr;
            end_intr = None;
        }

        previous_intr = intr;
    }

    // cap off final slice and add to result
    let slice = OverlappingSlice::new(pline1, pline2, start_intr, end_intr, pos_equal_eps);
    result.push(slice);

    if result.len() > 1 {
        // check if last overlapping slice connects with first
        let last_slice_begin = result.last().unwrap().view_data.updated_start.pos();
        let first_slice_end = result[0].view_data.end_point;
        let is_closed = first_slice_end.fuzzy_eq_eps(last_slice_begin, pos_equal_eps);
        if follows(&intersects[intersects.len() - 1], &intersects[0])
            && (!is_closed || is_whole_loop())
        {
            // they do connect, join them together by updating the first slice and removing the last
            let last_slice = result.pop().unwrap();
            let first_slice = &mut result[0];
            let (last_start, first_start) =
                (last_slice.start_indexes.1, first_slice.start_indexes.1);
            first_slice.view_data.end_index_offset += if last_start == first_start {
                // starts farther on the same segment, so it goes all the way round
                pline2.vertex_count()
            } else {
                pline2.fwd_wrapping_dist(last_start, first_start)
            };
            first_slice.start_indexes = last_slice.start_indexes;
            first_slice.view_data.start_index = last_start;
            first_slice.view_data.updated_start = last_slice.view_data.updated_start;
            first_slice.is_loop = is_closed;
        }
    }

    result
}

#[cfg(test)]
mod local_self_intersect_tests {
    use super::*;
    use crate::{
        core::math::bulge_from_angle,
        polyline::{PlineIntersect, PlineSourceMut, Polyline},
    };

    fn local_self_intersects<T>(
        polyline: &Polyline<T>,
        pos_equal_eps: T,
    ) -> PlineIntersectsCollection<T>
    where
        T: Real,
    {
        let mut intrs = Vec::new();
        let mut overlapping_intrs = Vec::new();
        let mut visitor = |intr: PlineIntersect<T>| match intr {
            PlineIntersect::Basic(b) => {
                intrs.push(b);
            }
            PlineIntersect::Overlapping(o) => {
                overlapping_intrs.push(o);
            }
        };

        visit_local_self_intersects(polyline, &mut visitor, pos_equal_eps);

        PlineIntersectsCollection::new(intrs, overlapping_intrs)
    }

    #[test]
    fn empty_polyline() {
        let pline = Polyline::<f64>::new();
        let intrs = local_self_intersects(&pline, 1e-5);

        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }

    #[test]
    fn single_vertex() {
        let mut pline = Polyline::new();
        pline.add(0.0, 0.0, 1.0);
        let intrs = local_self_intersects(&pline, 1e-5);
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }

    #[test]
    fn circle_no_intersects() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, 1.0);
        let intrs = local_self_intersects(&pline, 1e-5);
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }

    #[test]
    fn half_circle_overlapping_self() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, -1.0);
        let intrs = local_self_intersects(&pline, 1e-5);
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects[0].start_index1, 0);
        assert_eq!(intrs.overlapping_intersects[0].start_index2, 1);
        assert_fuzzy_eq!(intrs.overlapping_intersects[0].point1, pline[0].pos());
        assert_fuzzy_eq!(intrs.overlapping_intersects[0].point2, pline[1].pos());
    }

    #[test]
    fn filters_local_segment_pairs() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, -1.0);
        let mut visitor = BasicIntersectVisitor {
            intrs: Vec::new(),
            include_overlapping: true,
            filter: |item| match item {
                PlineIntersectFilterItem::LocalSegment(1) => None,
                _ => Some(item.index()),
            },
        };

        visit_local_self_intersects(&pline, &mut visitor, 1e-5);

        assert!(visitor.intrs.is_empty());
    }

    #[test]
    fn short_open_polyline_circle() {
        let mut pline = Polyline::new();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, 1.0);
        pline.add(0.0, 0.0, 0.0);
        let intrs = local_self_intersects(&pline, 1e-5);
        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(intrs.basic_intersects[0].start_index2, 1);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, pline[2].pos());
    }

    #[test]
    fn long_open_polyline_circle() {
        let mut pline = Polyline::new();
        pline.add(0.0, 0.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(1.0, -1.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(2.0, 0.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(1.0, 1.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(0.0, 0.0, 0.0);
        let intrs = local_self_intersects(&pline, 1e-5);
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }
}

#[cfg(test)]
mod global_self_intersect_tests {
    use super::*;
    use crate::{
        core::math::bulge_from_angle,
        polyline::{PlineIntersect, PlineSourceMut, Polyline},
    };

    fn global_self_intersects<T>(
        polyline: &Polyline<T>,
        aabb_index: &StaticAABB2DIndex<T>,
    ) -> PlineIntersectsCollection<T>
    where
        T: Real,
    {
        let mut intrs = Vec::new();
        let mut overlapping_intrs = Vec::new();
        let mut visitor = |intr: PlineIntersect<T>| match intr {
            PlineIntersect::Basic(b) => {
                intrs.push(b);
            }
            PlineIntersect::Overlapping(o) => {
                overlapping_intrs.push(o);
            }
        };

        visit_global_self_intersects(polyline, aabb_index, &mut visitor, T::from(1e-5).unwrap());

        PlineIntersectsCollection::new(intrs, overlapping_intrs)
    }

    #[test]
    fn circle_no_intersects() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, 1.0);
        let intrs = global_self_intersects(&pline, &pline.create_approx_aabb_index());
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);

        let pline_as_lines = pline.arcs_to_approx_lines(1e-2).unwrap();
        let intrs =
            global_self_intersects(&pline_as_lines, &pline_as_lines.create_approx_aabb_index());

        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }

    #[test]
    fn half_circle_overlapping_self() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, -1.0);
        let intrs = global_self_intersects(&pline, &pline.create_approx_aabb_index());
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
    }

    #[test]
    fn short_open_polyline_circle() {
        // does self intersect at end but is local self intersect
        let mut pline = Polyline::new();
        pline.add(0.0, 0.0, 1.0);
        pline.add(2.0, 0.0, 1.0);
        pline.add(0.0, 0.0, 0.0);
        let intrs = global_self_intersects(&pline, &pline.create_approx_aabb_index());
        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 0);

        // self intersect at end point is returned since not local self intersect
        let pline_as_lines = pline.arcs_to_approx_lines(1e-2).unwrap();
        let intrs =
            global_self_intersects(&pline_as_lines, &pline_as_lines.create_approx_aabb_index());

        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);

        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(
            intrs.basic_intersects[0].start_index2,
            pline_as_lines.vertex_count() - 2
        );

        assert_fuzzy_eq!(intrs.basic_intersects[0].point, Vector2::new(0.0, 0.0));
    }

    #[test]
    fn long_open_polyline_circle() {
        let mut pline = Polyline::new();
        pline.add(0.0, 0.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(1.0, -1.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(2.0, 0.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(1.0, 1.0, bulge_from_angle(std::f64::consts::FRAC_PI_2));
        pline.add(0.0, 0.0, 0.0);
        let intrs = global_self_intersects(&pline, &pline.create_approx_aabb_index());
        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(intrs.basic_intersects[0].start_index2, 3);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, pline[4].pos(), 1e-5);
    }

    #[test]
    fn filters_global_segment_pairs() {
        let mut pline = Polyline::new_closed();
        pline.add(0.0, 0.0, 0.0);
        pline.add(2.0, 2.0, 0.0);
        pline.add(2.0, 0.0, 0.0);
        pline.add(0.0, 2.0, 0.0);
        let index = pline.create_approx_aabb_index();
        let mut visitor = BasicIntersectVisitor {
            intrs: Vec::new(),
            include_overlapping: true,
            filter: |item| match item {
                PlineIntersectFilterItem::GlobalAabbItem(2) => None,
                _ => Some(item.index()),
            },
        };

        visit_global_self_intersects(&pline, &index, &mut visitor, 1e-5);

        assert!(visitor.intrs.is_empty());
    }
}

#[cfg(test)]
mod find_intersects_tests {
    use crate::polyline::{PlineSourceMut, Polyline};

    use super::*;

    #[test]
    fn open_polylines_end_touch_start() {
        // two open polylines end point touching start point
        let mut pline1 = Polyline::new();
        pline1.add(0.0, 0.0, 0.0);
        pline1.add(1.0, 1.0, 0.0);

        let mut pline2 = Polyline::new();
        pline2.add(-1.0, -1.0, 0.0);
        pline2.add(0.0, 0.0, 0.0);

        let intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(intrs.basic_intersects[0].start_index2, 0);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, Vector2::new(0.0, 0.0));
    }

    #[test]
    fn open_polylines_end_touch_start_flipped() {
        let mut pline1 = Polyline::new();
        pline1.add(-1.0, -1.0, 0.0);
        pline1.add(0.0, 0.0, 0.0);

        let mut pline2 = Polyline::new();
        pline2.add(0.0, 0.0, 0.0);
        pline2.add(1.0, 1.0, 0.0);

        let intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(intrs.basic_intersects[0].start_index2, 0);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, Vector2::new(0.0, 0.0));
    }

    #[test]
    fn open_polylines_start_points_touch() {
        // two open polylines start point touching start point
        let mut pline1 = Polyline::new();
        pline1.add(0.0, 0.0, 0.0);
        pline1.add(1.0, 1.0, 0.0);

        let mut pline2 = Polyline::new();
        pline2.add(0.0, 0.0, 0.0);
        pline2.add(-1.0, -1.0, 0.0);

        let intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);
        assert_eq!(intrs.basic_intersects[0].start_index1, 0);
        assert_eq!(intrs.basic_intersects[0].start_index2, 0);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, Vector2::new(0.0, 0.0));
    }

    #[test]
    fn circles_touching() {
        // two closed circles touching
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(1.0, 0.0, 1.0);
        pline2.add(2.0, 0.0, 1.0);

        let intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 1);
        assert_eq!(intrs.overlapping_intersects.len(), 0);

        let intr = intrs.basic_intersects[0];
        assert_eq!(intr.start_index1, 1);
        assert_eq!(intr.start_index2, 0);
        assert_fuzzy_eq!(intrs.basic_intersects[0].point, Vector2::new(1.0, 0.0));
    }

    #[test]
    fn circles_overlapping_same_direction() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let pline2 = pline1.clone();

        let mut intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 2);

        // sort for retrieval for asserts
        intrs
            .overlapping_intersects
            .sort_unstable_by_key(|oi| oi.start_index1);

        let intr1 = intrs.overlapping_intersects[0];
        assert_eq!(intr1.start_index1, 0);
        assert_eq!(intr1.start_index2, 0);
        assert_fuzzy_eq!(intr1.point1, pline1[0].pos());
        assert_fuzzy_eq!(intr1.point2, pline1[1].pos());

        let intr2 = intrs.overlapping_intersects[1];
        assert_eq!(intr2.start_index1, 1);
        assert_eq!(intr2.start_index2, 1);
        assert_fuzzy_eq!(intr2.point1, pline1[1].pos());
        assert_fuzzy_eq!(intr2.point2, pline1[0].pos());
    }

    #[test]
    fn circles_overlapping_opposing_direction() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(0.0, 0.0, -1.0);
        pline2.add(1.0, 0.0, -1.0);

        let mut intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 2);

        // sort for retrieval for asserts
        intrs
            .overlapping_intersects
            .sort_unstable_by_key(|oi| oi.start_index2);

        let intr1 = intrs.overlapping_intersects[0];
        assert_eq!(intr1.start_index1, 1);
        assert_eq!(intr1.start_index2, 0);
        assert_fuzzy_eq!(intr1.point1, pline2[0].pos());
        assert_fuzzy_eq!(intr1.point2, pline2[1].pos());

        let intr2 = intrs.overlapping_intersects[1];
        assert_eq!(intr2.start_index1, 0);
        assert_eq!(intr2.start_index2, 1);
        assert_fuzzy_eq!(intr2.point1, pline2[1].pos());
        assert_fuzzy_eq!(intr2.point2, pline2[0].pos());
    }

    #[test]
    fn circles_overlapping_opposing_direction_flipped() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, -1.0);
        pline1.add(1.0, 0.0, -1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(0.0, 0.0, 1.0);
        pline2.add(1.0, 0.0, 1.0);

        let mut intrs = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        assert_eq!(intrs.basic_intersects.len(), 0);
        assert_eq!(intrs.overlapping_intersects.len(), 2);

        // sort for retrieval for asserts
        intrs
            .overlapping_intersects
            .sort_unstable_by_key(|oi| oi.start_index2);

        let intr1 = intrs.overlapping_intersects[0];
        assert_eq!(intr1.start_index1, 1);
        assert_eq!(intr1.start_index2, 0);
        assert_fuzzy_eq!(intr1.point1, pline2[0].pos());
        assert_fuzzy_eq!(intr1.point2, pline2[1].pos());

        let intr2 = intrs.overlapping_intersects[1];
        assert_eq!(intr2.start_index1, 0);
        assert_eq!(intr2.start_index2, 1);
        assert_fuzzy_eq!(intr2.point1, pline2[1].pos());
        assert_fuzzy_eq!(intr2.point2, pline2[0].pos());
    }

    #[test]
    fn uses_pos_equal_eps() {
        // test that pos_equal_eps passed in options is used
        let eps = 1e-5;
        let mut pline1 = Polyline::new();
        pline1.add(0.5, 0.0, 0.0);
        pline1.add(0.5, 1.0 - 0.99 * eps, 0.0);

        let mut pline2 = Polyline::new();
        pline2.add(0.0, 1.0, 0.0);
        pline2.add(1.0, 1.0, 0.0);

        let opts = FindIntersectsOptions {
            pos_equal_eps: eps,
            ..Default::default()
        };

        let intrs = find_intersects(&pline1, &pline2, &opts);
        assert_eq!(intrs.basic_intersects.len(), 1);
        assert!(intrs.overlapping_intersects.is_empty());
        let intr = intrs.basic_intersects[0];
        assert_fuzzy_eq!(intr.point, Vector2::new(0.5, 1.0));
    }

    #[test]
    fn filters_two_polyline_segment_pairs() {
        let mut pline1 = Polyline::new();
        pline1.add(0.0, 0.0, 0.0);
        pline1.add(2.0, 2.0, 0.0);
        let mut pline2 = Polyline::new();
        pline2.add(0.0, 2.0, 0.0);
        pline2.add(2.0, 0.0, 0.0);
        let index = pline1.create_approx_aabb_index();

        let intrs = find_intersects_filtered(
            &pline1,
            &pline2,
            &index,
            |item| match item {
                TwoPlinesIntersectFilterItem::Pline2Segment(_) => None,
                TwoPlinesIntersectFilterItem::Pline1AabbItem(_) => {
                    panic!("pline1 should not be queried when pline2 is filtered out")
                }
            },
            1e-5,
        );

        assert!(intrs.basic_intersects.is_empty());
        assert!(intrs.overlapping_intersects.is_empty());
    }
}

#[cfg(test)]
mod sort_and_join_overlapping_intersects_tests {
    use super::*;
    use crate::core::math::bulge_from_angle;
    use crate::polyline::{PlineCreation, PlineSourceMut, PlineVertex, Polyline};

    #[test]
    fn overlapping_circles_same_dir() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(0.0, 0.0, 1.0);
        pline2.add(1.0, 0.0, 1.0);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 3);
        assert_fuzzy_eq!(slice_pline[0], pline2[0]);
        assert_fuzzy_eq!(slice_pline[1], pline2[1]);
        assert_fuzzy_eq!(slice_pline[2], pline2[0].with_bulge(0.0));

        assert_eq!(slices[0].start_indexes, (0, 0));
        assert_eq!(slices[0].end_indexes, (0, 0));
        assert!(!slices[0].opposing_directions);
    }

    #[test]
    fn overlapping_circles_same_dir_flipped_index() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(1.0, 0.0, 1.0);
        pline2.add(0.0, 0.0, 1.0);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 3);
        assert_fuzzy_eq!(slice_pline[0], pline2[0]);
        assert_fuzzy_eq!(slice_pline[1], pline2[1]);
        assert_fuzzy_eq!(slice_pline[2], pline2[0].with_bulge(0.0));

        assert_eq!(slices[0].start_indexes, (1, 0));
        assert_eq!(slices[0].end_indexes, (1, 0));
        assert!(!slices[0].opposing_directions);
    }

    #[test]
    fn overlapping_circles_opposing_dir() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(0.0, 0.0, -1.0);
        pline2.add(1.0, 0.0, -1.0);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 3);
        assert_fuzzy_eq!(slice_pline[0], pline2[0]);
        assert_fuzzy_eq!(slice_pline[1], pline2[1]);
        assert_fuzzy_eq!(slice_pline[2], pline2[0].with_bulge(0.0));

        assert_eq!(slices[0].start_indexes, (1, 0));
        assert_eq!(slices[0].end_indexes, (1, 0));
        assert!(slices[0].opposing_directions);
    }

    #[test]
    fn overlapping_circles_perpendicular_vertexes() {
        let mut pline1 = Polyline::new_closed();
        pline1.add(0.0, 0.0, 1.0);
        pline1.add(1.0, 0.0, 1.0);

        let mut pline2 = Polyline::new_closed();
        pline2.add(0.5, -0.5, 1.0);
        pline2.add(0.5, 0.5, 1.0);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 3);
        assert_fuzzy_eq!(slice_pline[0], pline2[0]);
        assert_fuzzy_eq!(slice_pline[1], pline2[1]);
        assert_fuzzy_eq!(slice_pline[2], pline2[0].with_bulge(0.0));

        assert_eq!(slices[0].start_indexes, (0, 0));
        assert_eq!(slices[0].end_indexes, (0, 0));
        assert!(!slices[0].opposing_directions);
    }

    #[test]
    fn overlapping_arcs() {
        // full circle composed of 10 vertexes
        let max_angle = std::f64::consts::TAU;
        let count = 10;
        let sub_angle = (1.0 / f64::from(count)) * max_angle;
        let bulge = bulge_from_angle(sub_angle);
        let radius = 1.0;

        let vertexes = (0..count)
            .map(|i| f64::from(i) * sub_angle)
            .map(|angle| PlineVertex::new(radius * angle.cos(), radius * angle.sin(), bulge));

        let pline1 = Polyline::from_iter(vertexes, true);

        // half circle composed of two vertexes
        let mut pline2 = Polyline::new();
        pline2.add(-radius, 0.0, 1.0);
        pline2.add(radius, 0.0, 0.0);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 2);
        assert_fuzzy_eq!(slice_pline[0], pline2[0]);
        assert_fuzzy_eq!(slice_pline[1], pline2[1]);

        let data = &slices[0].view_data;
        assert_fuzzy_eq!(data.updated_start, PlineVertex::new(-radius, 0.0, 1.0));
        assert_fuzzy_eq!(data.updated_end_bulge, 1.0);
        assert_fuzzy_eq!(data.end_point, Vector2::new(radius, 0.0));
        assert_eq!(slices[0].start_indexes, (5, 0));
        assert_eq!(slices[0].end_indexes, (9, 0));
        assert!(!slices[0].opposing_directions);
    }
    #[test]
    fn overlapping_arcs_flipped() {
        let radius = 1.0;

        // half circle composed of two vertexes
        let mut pline1 = Polyline::new();
        pline1.add(-radius, 0.0, 1.0);
        pline1.add(radius, 0.0, 0.0);

        // full circle composed of 10 vertexes
        let max_angle = std::f64::consts::TAU;
        let count = 10;
        let sub_angle = (1.0 / f64::from(count)) * max_angle;
        let bulge = bulge_from_angle(sub_angle);

        let vertexes = (0..count)
            .map(|i| f64::from(i) * sub_angle)
            .map(|angle| PlineVertex::new(radius * angle.cos(), radius * angle.sin(), bulge));

        let pline2 = Polyline::from_iter(vertexes, true);

        let mut intersects = find_intersects(&pline1, &pline2, &FindIntersectsOptions::default());

        let slices = sort_and_join_overlapping_intersects(
            &mut intersects.overlapping_intersects,
            &pline1,
            &pline2,
            1e-5,
        );

        assert_eq!(slices.len(), 1);
        let slice_pline = Polyline::create_from(&slices[0].view(&pline2));
        assert_eq!(slice_pline.vertex_count(), 6);
        assert_fuzzy_eq!(slice_pline[0], pline2[5]);
        assert_fuzzy_eq!(slice_pline[1], pline2[6]);
        assert_fuzzy_eq!(slice_pline[2], pline2[7]);
        assert_fuzzy_eq!(slice_pline[3], pline2[8]);
        assert_fuzzy_eq!(slice_pline[4], pline2[9]);
        assert_fuzzy_eq!(slice_pline[5], pline2[0].with_bulge(0.0));

        let data = &slices[0].view_data;
        assert_fuzzy_eq!(data.updated_start, pline2[5]);
        assert_fuzzy_eq!(data.updated_end_bulge, pline2[9].bulge);
        assert_fuzzy_eq!(data.end_point, Vector2::new(radius, 0.0));
        assert_eq!(slices[0].start_indexes, (0, 5));
        assert_eq!(slices[0].end_indexes, (0, 9));
        assert!(!slices[0].opposing_directions);
    }
}
