//! The same phase-specific authoring guidance appears in MCP and the CLI.
pub const NAME: &str = "forge3d_sculpt_and_build_guide";
pub const ARTISTIC_NAME: &str = "forge3d_artistic_paint_and_animation";

macro_rules! artistic_steps {
    () => {
        r#"Artistic Painting & Animation Workflow Skill
1. Import before editing: import_asset an authorized local GLB; read ImportedAssetReport.facts separately from confidence-scored semantic_tags. Exact bounds, decoded hierarchy, and clip inventory are facts; thickness is ray-sampled and joint labels are guesses. Inspect their geometry. Use auto_retopology on a copy; retopology changes vertex IDs, so old UVs and skin weights do not transfer automatically.
2. Paint in 3D: load_toolset paint. Retain a 2K, padded, tested UV atlas; for untextured parts unwrap and bake first, then import the textured GLB. Probe actual surface points/normals; paint_stroke_3d positions are in the imported rest surface's meter frame. Layer broad base coat, curvature/cavity accents, then thin bristle highlights. Vary roughness and mark scale rather than applying noise everywhere. Inspect seam-spanning strokes and compare layer visibility before export_painted_glb.
3. Animate in passes: load_toolset rig_anim. Start with Stepped held key poses for anticipation, contact, overshoot, and settlement; inspect silhouettes and planted feet before splining. Use Bezier handles to control acceleration, keep planted intervals on the authored Z-up floor (engine/glTF Y-up), and offset secondary arcs for hierarchical overlap. Prefer Cycles or seeded Noise only where appropriate. Check a six-frame render_animation_strip and the native timing/adapter evidence, not just key data."#
    };
}
pub const ARTISTIC_GUIDE: &str = artistic_steps!();
pub const GUIDE: &str = include_str!("stage7-guide.txt");

pub(crate) fn prompt(name: Option<&str>) -> Option<&'static str> {
    match name {
        Some(NAME) => Some(GUIDE),
        Some(ARTISTIC_NAME) => Some(ARTISTIC_GUIDE),
        _ => None,
    }
}
