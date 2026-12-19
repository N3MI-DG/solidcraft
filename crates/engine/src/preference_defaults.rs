//! The defaults of the user preferences the engine reads too: one source for the app's
//! preferences (ui-egui's `Prefs::default`) and for headless callers (scripts, agents, the CLI),
//! so a call that names no value acts as the app does with the preference left as it came. These
//! are user settings, not the kernel's tolerances or samplers: `cargo xtask drawn-samplers` leaves
//! this table out as a whole.

/// The default of the Forms CAD tolerance preference (`forms_cad_tolerance`), in mm: the fit
/// tolerance a Form is finished and checked at when neither the call, the staged Finish options
/// nor the saved feature names one, so a script, an agent and the Finish button fit alike.
pub const FORMS_CAD_TOLERANCE_MM: f64 = 0.05;

/// [`FORMS_CAD_TOLERANCE_MM`] as the expression a saved Form keeps.
pub const FORMS_CAD_TOLERANCE_EXPRESSION: &str = "0.05 mm";

#[cfg(test)]
mod tests {
    use super::*;

    /// The saved expression says the same tolerance as the value.
    #[test]
    fn the_forms_cad_tolerance_expression_is_its_value_in_mm() {
        let value = FORMS_CAD_TOLERANCE_EXPRESSION.strip_suffix(" mm").and_then(|v| v.parse::<f64>().ok());
        assert_eq!(value, Some(FORMS_CAD_TOLERANCE_MM));
    }
}
