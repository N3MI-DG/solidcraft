//! An `Import` feature made by this build saves `construction_left_out: true` (behaviour decision
//! 186): the solids and surfaces of construction geometry (datum surfaces, sketches) in its STEP text
//! are no bodies. Older designs have no such field, those with `construction_left_out` too, so nothing in
//! them is rewritten: their imports go on reading each of those as the body it was, in its place, and
//! a `body_index` or a feature after them finds the body it found. The last release warns about the
//! newer format, reads them as bodies, keeps the field it cannot read and saves it back
//! (`crates/doc/src/newer_file.rs`).

#[cfg(test)]
mod tests {
    use serde_json::json;

    /// An Import that has the mark saves it and opens with it again; one without it, as a design
    /// saved before has it, opens without it and is saved without it, whatever it says of plies.
    #[test]
    fn construction_left_out_is_saved_only_on_imports_that_have_it() {
        let d = crate::Document::new("A");
        let mut file: serde_json::Value = serde_json::from_str(&d.to_json()).unwrap();
        let feature = |id: u64, name: &str| {
            json!({
                "id": id,
                "name": name,
                "suppressed": false,
                "type": "import",
                "file": "datums.step",
                "step": "ISO-10303-21;\nEND-ISO-10303-21;",
                "param_names": []
            })
        };
        let mut newer = feature(2, "Import2");
        newer["construction_left_out"] = json!(true);
        let mut older = feature(1, "Import1");
        older["main_shapes_only"] = json!(true);
        file["features"] = json!([older, newer]);
        let opened = crate::format::read(&file.to_string()).unwrap();
        assert_eq!(opened.features.iter().map(|f| f.step_read_as().construction_left_out).collect::<Vec<_>>(), [false, true]);
        assert_eq!(opened.features.iter().map(|f| f.step_read_as().main_shapes_only).collect::<Vec<_>>(), [true, false]);
        let saved: serde_json::Value = serde_json::from_str(&opened.to_json()).unwrap();
        assert!(saved["features"][0].get("construction_left_out").is_none(), "{saved}");
        assert_eq!(saved["features"][1]["construction_left_out"], true);
        assert_eq!(crate::format::read(&opened.to_json()).unwrap().features, opened.features);
    }
}
