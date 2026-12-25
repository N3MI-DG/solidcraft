//! How an import reads what an earlier version read otherwise: a design saved then keeps the bodies
//! it had, in their places.

use serde::{Deserialize, Serialize};

use super::p21::{Exchange, Param};

/// How a STEP file's bodies are read. A new import reads as [`StepReadAs::NEW`]; one of a saved
/// design as the version read that made it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct StepReadAs {
    /// A `SHELL_BASED_SURFACE_MODEL` of closed shells SolidCraft wrote is a closed surface body
    /// (`false`: the solid it encloses, for designs saved before #35269).
    pub closed_surface_models: bool,
    /// The layers of composite parts (plies, cores, stock materials) and the alternative shapes of
    /// parts are no bodies (`false`: they are, each in its place among the others, for designs
    /// saved before behaviour decision 177).
    pub main_shapes_only: bool,
}

impl StepReadAs {
    /// As a new import reads.
    pub const NEW: StepReadAs = StepReadAs { closed_surface_models: true, main_shapes_only: true };
}

impl Default for StepReadAs {
    fn default() -> Self {
        Self::NEW
    }
}

/// The laminate tables scx reads, and the names they had in AP209's first edition, which it only
/// lists: the plies of those are parts still.
const TABLES: [(&str, &str); 4] = [
    ("PLY_LAMINATE_TABLE", "PLY_LAMINATE_DEFINITION"),
    ("COMPOSITE_ASSEMBLY_TABLE", "COMPOSITE_ASSEMBLY_DEFINITION"),
    ("THICKNESS_LAMINATE_TABLE", "THICKNESS_LAMINATE_DEFINITION"),
    ("PERCENTAGE_LAMINATE_TABLE", "PERCENTAGE_LAMINATE_DEFINITION"),
];

/// What marks a part's shape an alternative (CAx-IF's practice for alternative shapes, section 5).
const ALTERNATIVE: &str = "alternative shape representation";

/// Take from `ex` what says that a body is a layer's or an alternative shape's, so that scx reads
/// each as the part's body it was before it knew those (a141f51a92 and older): the products and
/// placements, the bodies and their order are then the ones a design was saved with. Nothing
/// else reads these records.
pub(super) fn forget_layers_and_alternatives(ex: &mut Exchange) {
    let old_name = |name: &str| TABLES.iter().find(|(table, _)| *table == name).map(|(_, old)| *old);
    let marks = |r: &super::p21::Record| {
        r.name == "NAME_ATTRIBUTE" && r.params.first().and_then(Param::as_str).is_some_and(|s| s.trim().eq_ignore_ascii_case(ALTERNATIVE))
    };
    for section in ex.sections.iter_mut() {
        if !section.instances().iter().flat_map(|(_, e)| e.records()).any(|r| marks(r) || old_name(&r.name).is_some()) {
            continue;
        }
        let instances = section.instances().iter().map(|(id, e)| {
            let mut e = e.clone();
            let records = match &mut e {
                super::p21::Instance::Simple(r) => std::slice::from_mut(r),
                super::p21::Instance::Complex(all) => all.as_mut_slice(),
            };
            for r in records {
                if marks(r) {
                    r.params.clear();
                } else if let Some(old) = old_name(&r.name) {
                    r.name = old.to_string();
                }
            }
            (*id, e)
        });
        *section = scx_p21::DataSection::new(section.params.clone(), instances.collect()).0;
    }
}
