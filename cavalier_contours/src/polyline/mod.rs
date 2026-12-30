//! This module has all the types and functions associated with polylines, polyline vertexes, and
//! polyline segments.
#[doc(hidden)]
pub mod internal;
mod pline;
mod pline_seg;
mod pline_seg_intersect;
mod pline_types;
mod pline_vertex;
mod pline_view;
mod traits;

pub use pline::*;
pub(crate) use pline_seg::seg_point_order;
pub use pline_seg::*;
pub use pline_seg_intersect::*;
pub(crate) use pline_seg_intersect::{contact_reach, ends_meet, pline_seg_contact};
pub use pline_types::*;
pub use pline_vertex::*;
pub use pline_view::*;
pub use traits::*;
