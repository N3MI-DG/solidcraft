//! What reading a DXF's ARC entities has to say of them, for the import report. The rules are
//! scx's (`solidcraft_kernel::dxf::wire`).

use solidcraft_kernel::dxf::wire::{Arc, NoArc};

/// The ARCs a reader left out or changed.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArcNotes {
    /// Left out for having no length: the two angles are the same.
    pub without_length: usize,
    /// Left out for being too small where they lie: their points are one point there.
    pub too_small: usize,
    /// Left out for a value that draws no arc: a radius not above 0, a number out of range.
    pub bad_values: usize,
    /// Read as whole circles, their ends all but meeting.
    pub closed: usize,
    /// The widest gap (mm, at the scale asked for) among those.
    pub widest_gap: f64,
    /// Those whose ends a sketch cannot tell apart, so far from the origin.
    pub ends_lost: usize,
}

impl ArcNotes {
    /// Counts one ARC as it was read.
    pub(crate) fn count(&mut self, read: &Result<Arc, NoArc>) {
        match read {
            Ok(arc) => {
                if let Some(gap) = arc.closed_gap {
                    self.closed += 1;
                    self.widest_gap = self.widest_gap.max(gap);
                }
                self.ends_lost += usize::from(arc.ends_lost);
            }
            Err(NoArc::SameAngle) => self.without_length += 1,
            Err(NoArc::TooSmall) => self.too_small += 1,
            Err(NoArc::BadValue) => self.bad_values += 1,
        }
    }

    /// Adds what a block has to say, drawn `times` over.
    pub(crate) fn add(&mut self, block: &Self, times: usize) {
        self.without_length = self.without_length.saturating_add(block.without_length.saturating_mul(times));
        self.too_small = self.too_small.saturating_add(block.too_small.saturating_mul(times));
        self.bad_values = self.bad_values.saturating_add(block.bad_values.saturating_mul(times));
        self.closed = self.closed.saturating_add(block.closed.saturating_mul(times));
        self.widest_gap = self.widest_gap.max(block.widest_gap);
        self.ends_lost = self.ends_lost.saturating_add(block.ends_lost.saturating_mul(times));
    }

    /// The notes as the import's reply gives them.
    #[must_use]
    pub fn warnings(&self) -> Vec<String> {
        let mut notes = Vec::new();
        match self.without_length {
            0 => {}
            1 => notes.push("1 ARC entity has no length (it starts and ends at the same angle) and was left out".to_string()),
            n => notes.push(format!("{n} ARC entities have no length (they start and end at the same angle) and were left out")),
        }
        match self.too_small {
            0 => {}
            1 => notes.push("1 ARC entity is too small to tell its points apart where it lies and was left out".to_string()),
            n => notes.push(format!("{n} ARC entities are too small to tell their points apart where they lie and were left out")),
        }
        match self.bad_values {
            0 => {}
            1 => notes.push("1 ARC entity has a radius that is not above 0, or a number out of range, and was left out".to_string()),
            n => notes.push(format!("{n} ARC entities have a radius that is not above 0, or a number out of range, and were left out")),
        }
        let gap = self.widest_gap;
        match self.closed {
            0 => {}
            1 => notes.push(format!("1 ARC entity whose ends all but meet came in as a whole circle; the gap closed is {gap:.1e} mm")),
            n => notes.push(format!("{n} ARC entities whose ends all but meet came in as whole circles; the widest gap closed is {gap:.1e} mm")),
        }
        match self.ends_lost {
            0 => {}
            1 => notes.push("1 ARC entity lies so far from the origin that a sketch cannot tell its two ends apart".to_string()),
            n => notes.push(format!("{n} ARC entities lie so far from the origin that a sketch cannot tell their two ends apart")),
        }
        notes
    }
}

#[cfg(test)]
mod tests {
    use super::ArcNotes;

    #[test]
    fn one_arc_and_several_are_named_as_such() {
        let of = |n: usize| ArcNotes { without_length: n, too_small: n, bad_values: n, closed: n, widest_gap: 2e-4, ends_lost: n }.warnings();
        assert!(of(0).is_empty());
        for (n, words) in [
            (1, ["1 ARC entity has no length", "1 ARC entity is too small", "1 ARC entity has a radius", "1 ARC entity whose", "1 ARC entity lies"]),
            (
                2,
                [
                    "2 ARC entities have no length",
                    "2 ARC entities are too small",
                    "2 ARC entities have a radius",
                    "2 ARC entities whose",
                    "2 ARC entities lie",
                ],
            ),
        ] {
            let notes = of(n);
            assert_eq!(notes.len(), 5);
            assert!(notes.iter().zip(words).all(|(note, start)| note.starts_with(start)), "{notes:?}");
        }
    }
}
