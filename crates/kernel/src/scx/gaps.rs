//! Every place the adapter stops because something is not ported to scx yet.
//!
//! Each stop is one [`unported`] call naming a [`Gap`]. The numbered gaps are the rows of
//! `docs/scx-gaps.md`; the rest are the adapter's own work. To port a gap once scx ships it,
//! `grep -rn 'Gap::Name' crates/kernel` lists every place; delete the variant when the last
//! one is gone, and the compiler confirms none is left.
//!
//! There is no fallback: the step fails with `unported (<tag>): <why>`, and the kernel rig
//! tallies cases by tag.

use solidcraft_kernel_api::BackendError;

/// Who has to act for a gap to close.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Owner {
    /// scx lacks it.
    Scx,
    /// scx has it; the adapter has yet to call it.
    Wire,
    /// SolidCraft's own work: the adapter, its exporter, or the record.
    Adapter,
}

/// A missing piece, by its row in `docs/scx-gaps.md` where it has one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Gap {
    /// 7: revolve options: one wall per arc, no split at an axis touch.
    RevolveOptions,
    /// 9: taper with the section inside its span, or a straight foot.
    TaperFromFoot,
    /// 10: the carried-face blend (`scx_blend::carried_faces`).
    CarriedFace,
    /// 14: open set-back corners (`scx_blend::blend_open`).
    OpenCorners,
    /// 16: the tie rule of a two-distance chamfer's side (`scx_blend::sides_kept_along_chains`).
    ChamferSides,
    /// 18: sweep walls for every frame (orientation, rails with laws, corners by an arc).
    SweepFrames,
    /// 20: free-form path pieces.
    FreeFormPath,
    /// 21: a profile oblique to the path.
    ObliqueProfile,
    /// 25: loft sections with holes (`scx_make::loft::loft_capped_loops`).
    LoftHoles,
    /// 38: sheet tools built from curves.
    CurveSheetTools,
    /// 42: a trim that keeps a side.
    TrimKeep,
    /// scx's own refusal of this input, by its message: not yet sorted into a numbered gap.
    ScxRefuses,
    /// Sheets, wires and lone vertices in the exact body and the record.
    SheetsAndWires,
    /// Profiles: a case the adapter has not compared against solidcore yet.
    Profiles,
    /// Sweeps and lofts: adapter work (polyline rails, a profile away from the path's start).
    Sweeps,
    /// Offsets and moved faces: a case the adapter does not map yet.
    Offsets,
    /// Queries the adapter does not answer for this body.
    Queries,
    /// Input solidcore refuses with its own words; the adapter does not give them yet.
    RefusalWords,
    /// A plain-number or plain-geometry helper the router had from solidcore, which scx does not
    /// expose (curves, planar helpers, projections, threads tables and so on).
    Helper,
    /// A surface replaced by a skin face on a base wall: scx gives no contacts of the form's walls.
    FormWallContacts,
    /// AP242 semantic PMI in STEP: scx-step neither writes PMI entities (nor gives a way to add
    /// them on the entities it wrote) nor reads them back.
    StepPmi,
    /// Like features: whole round holes and bosses of a body, with their faces, grouped by way,
    /// radius and length (`scx_bodyq::bores` gives holes and slots without their faces, and no
    /// bosses).
    LikeFeatures,
    /// Surface Offset's joined offset across a sharp edge (main #32959, corners extended):
    /// scx_offset::offset_sheets moves each face on its own.
    JoinedSheetOffset,
    /// Edit Face's offset field (main #33993, #35146): a B-spline displacement over a face's
    /// parameter box, made from moved control points with its sides locked G0-G2, and added to the
    /// face again after an upstream change, the faces across a moved side following. scx edits a
    /// face's net in place (`scx_local::move_face_net`) but keeps no such field (scx PF6090).
    FaceField,
}

impl Gap {
    /// The row in `docs/scx-gaps.md`, where the gap has one.
    pub(crate) const fn number(self) -> Option<u8> {
        Some(match self {
            Self::RevolveOptions => 7,
            Self::TaperFromFoot => 9,
            Self::CarriedFace => 10,
            Self::OpenCorners => 14,
            Self::ChamferSides => 16,
            Self::SweepFrames => 18,
            Self::FreeFormPath => 20,
            Self::ObliqueProfile => 21,
            Self::LoftHoles => 25,
            Self::CurveSheetTools => 38,
            Self::TrimKeep => 42,
            Self::ScxRefuses
            | Self::SheetsAndWires
            | Self::Profiles
            | Self::Sweeps
            | Self::Offsets
            | Self::Queries
            | Self::RefusalWords
            | Self::Helper
            | Self::FormWallContacts
            | Self::StepPmi
            | Self::LikeFeatures
            | Self::JoinedSheetOffset
            | Self::FaceField => return None,
        })
    }

    /// Who has to act (as classified with scx, 2026-12-05).
    pub(crate) const fn owner(self) -> Owner {
        match self {
            Self::RevolveOptions
            | Self::SweepFrames
            | Self::FreeFormPath
            | Self::ObliqueProfile
            | Self::ScxRefuses
            | Self::Helper
            | Self::FormWallContacts
            | Self::StepPmi
            | Self::LikeFeatures
            | Self::JoinedSheetOffset
            | Self::FaceField => Owner::Scx,
            Self::CarriedFace | Self::OpenCorners | Self::ChamferSides | Self::LoftHoles => Owner::Wire,
            Self::TaperFromFoot
            | Self::CurveSheetTools
            | Self::TrimKeep
            | Self::SheetsAndWires
            | Self::Profiles
            | Self::Sweeps
            | Self::Offsets
            | Self::Queries
            | Self::RefusalWords => Owner::Adapter,
        }
    }

    /// The tag an unported error carries, e.g. `scx gap 18 SweepFrames` or `adapter Sweeps`.
    pub(crate) fn tag(self) -> String {
        let owner = match self.owner() {
            Owner::Scx => "scx",
            Owner::Wire => "wire",
            Owner::Adapter => "adapter",
        };
        match self.number() {
            Some(n) => format!("{owner} gap {n} {self:?}"),
            None => format!("{owner} {self:?}"),
        }
    }
}

/// The error for an operation the adapter stops at `gap`: `why` says what it needed.
pub(crate) fn unported(gap: Gap, why: impl std::fmt::Display) -> BackendError {
    BackendError::Unported { gap: gap.tag(), why: why.to_string() }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tags_name_the_row_and_the_owner() {
        assert_eq!(Gap::SweepFrames.tag(), "scx gap 18 SweepFrames");
        assert_eq!(Gap::LoftHoles.tag(), "wire gap 25 LoftHoles");
        assert_eq!(Gap::Sweeps.tag(), "adapter Sweeps");
        let e = unported(Gap::RevolveOptions, "one wall per arc");
        assert_eq!(e.to_string(), "unported (scx gap 7 RevolveOptions): one wall per arc");
    }
}
