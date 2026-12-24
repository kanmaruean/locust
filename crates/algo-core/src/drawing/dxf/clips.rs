//! Inserts of which only a part shows, as AutoCAD's XCLIP makes them: a `SPATIAL_FILTER` in
//! dictionaries of the insert's own.

use std::cell::RefCell;
use std::io::Write;

use glam::{DAffine2, DVec2};

use super::{Dxf, Tables};
use crate::drawing::Insert;
use crate::error::Result;

/// What is still to be written about one insert once all entities are.
struct Clip {
    insert: u32,
    /// The insert's dictionary, the one of filters in it, and the filter.
    handles: [u32; 3],
    /// Where the outline lies on the drawing.
    outline: Vec<DVec2>,
    /// From the block to the drawing.
    place: DAffine2,
}

#[derive(Default)]
pub(super) struct Clips(RefCell<Vec<Clip>>);

impl Tables {
    pub fn has_clips(&self) -> bool {
        !self.clips.0.borrow().is_empty()
    }
}

impl<W: Write> Dxf<'_, W> {
    /// Handles for the clip of the insert that is written next, if it has one.
    pub(super) fn clip(&mut self, insert: &Insert, scale: f64) -> Option<u32> {
        let outline = insert.clip.as_ref().filter(|c| c.len() > 2)?;
        let handles = [self.free(), self.free(), self.free()];
        let place = insert.transform(scale);
        let outline = outline.iter().map(|p| place.transform_point2(*p)).collect();
        self.tables.clips.0.borrow_mut().push(Clip { insert: self.next, handles, outline, place });
        Some(handles[0])
    }

    pub(super) fn clip_class(&mut self) -> Result<()> {
        self.put(0, "CLASS")?;
        self.put(1, "SPATIAL_FILTER")?;
        self.put(2, "AcDbSpatialFilter")?;
        self.put(3, "ObjectDBX Classes")?;
        self.put(90, 0)?;
        self.put(280, 0)?;
        self.put(281, 0)
    }

    pub(super) fn clip_objects(&mut self) -> Result<()> {
        let tables = self.tables;
        for Clip { insert, handles: [own, filters, filter], outline, place } in tables.clips.0.borrow().iter() {
            for (handle, owner, name, inner) in [(own, insert, "ACAD_FILTER", filters), (filters, own, "SPATIAL", filter)] {
                self.put(0, "DICTIONARY")?;
                self.handle(5, *handle)?;
                self.handle(330, *owner)?;
                self.put(100, "AcDbDictionary")?;
                self.put(280, 1)?;
                self.put(281, 1)?;
                self.put(3, name)?;
                self.handle(360, *inner)?;
            }
            self.put(0, "SPATIAL_FILTER")?;
            self.handle(5, *filter)?;
            self.put(102, "{ACAD_REACTORS")?;
            self.handle(330, *filters)?;
            self.put(102, "}")?;
            self.handle(330, *filters)?;
            self.put(100, "AcDbFilter")?;
            self.put(100, "AcDbSpatialFilter")?;
            // Two points are the corners of an upright rectangle. For a turned insert programs
            // disagree on which way it stands upright, so all four corners are written.
            let turned = place.matrix2.x_axis.y != 0.0 || place.matrix2.y_axis.x != 0.0;
            let corners = upright(outline).filter(|_| !turned);
            let points = corners.as_ref().map_or(&outline[..], |c| &c[..]);
            self.put(70, points.len())?;
            points.iter().try_for_each(|p| self.at(10, *p))?;
            for (code, v) in [(210, 0.0), (220, 0.0), (230, 1.0), (11, 0.0), (21, 0.0), (31, 0.0)] {
                self.num(code, v)?;
            }
            // Clipped, with nothing cut off in front or behind.
            for (code, v) in [(71, 1), (72, 0), (73, 0)] {
                self.put(code, v)?;
            }
            // From the drawing to the block as it was when it was clipped, and from the drawing to
            // the plane of the outline: rows of 4 by 3 matrices.
            for m in [place.inverse(), DAffine2::IDENTITY] {
                let (x, y, at) = (m.matrix2.x_axis, m.matrix2.y_axis, m.translation);
                for v in [x.x, y.x, 0.0, at.x, x.y, y.y, 0.0, at.y, 0.0, 0.0, 1.0, 0.0] {
                    // To the last digit: far from the origin a rounded turn moves the outline.
                    self.put(40, format_args!("{:?}", if v == 0.0 { 0.0 } else { v }))?;
                }
            }
        }
        Ok(())
    }
}

/// The lower and upper corner of an outline that is an upright rectangle.
fn upright(outline: &[DVec2]) -> Option<[DVec2; 2]> {
    let [a, b, c, d] = *outline else { return None };
    let (lo, hi) = (a.min(c), a.max(c));
    let others = [DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)];
    let are = |p: DVec2, q: DVec2| p.abs_diff_eq(others[0], 1e-6) && q.abs_diff_eq(others[1], 1e-6);
    (are(b, d) || are(d, b)).then_some([lo, hi])
}
