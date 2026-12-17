//! The router's exchange helpers: a STEP string literal (scx-p21's writer) and a body written as
//! STEP (scx-step's writer). CADIR (cadmpeg's neutral CAD model) is not the kernel's.

use solidcraft_kernel_api::StepRefused;

use crate::scx::gaps::{Gap, unported};

/// `text` as a STEP string literal, quoted and escaped as scx-p21 writes one; `None` where
/// scx-p21 did not write it, so a caller keeps what it had rather than write a blank name (main's
/// `Option`, #33790).
#[must_use]
pub fn step_string(text: &str) -> Option<String> {
    use scx_p21::{Exchange, Header, Param, Record};
    let ex = Exchange { header: Header { records: vec![Record::new("S", vec![Param::Str(text.to_owned())])] }, ..Exchange::default() };
    // The header record is written as `S(<literal>);`.
    let literal = scx_p21::write(&ex).ok().and_then(|file| {
        let start = file.find("\nS(")? + 3;
        let end = start + file.get(start..)?.find(");\n")?;
        file.get(start..end).map(str::to_owned)
    });
    if literal.is_none() {
        log::warn!("step_string: scx-p21 did not write the text as a string");
    }
    literal
}

/// `body` as native STEP geometry, the solid or sheet named `name`. `use_form` names surfaces to
/// write by their parameter forms rather than analytically: scx-step writes every surface by its
/// own kind, so a body with such a surface is refused.
///
/// # Errors
/// scx-step's refusal, or a surface `use_form` picks.
pub fn step_brep_with_forms(body: &scx_brep::Brep, name: &str, use_form: fn(&scx_surface::Surface) -> bool) -> Result<String, StepRefused> {
    if body.faces().any(|f| use_form(f.surface())) {
        return Err(StepRefused(unported(Gap::Helper, "scx-step writes analytic surfaces by their kind, not by a parameter form").to_string()));
    }
    let bodies = [scx_step::write::Body::new(name, body)];
    let opts = scx_step::write::WriteOptions::default();
    let written = crate::scx::with_cx(|cx| scx_step::write::write_bodies("body.step", &bodies, &opts, cx)).map_err(|e| StepRefused(e.to_string()))?;
    Ok(written.into_parts().0.text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_strings_are_quoted() {
        assert_eq!(step_string("plain").as_deref(), Some("'plain'"));
        assert_eq!(step_string("it's").as_deref(), Some("'it''s'"));
    }
}
