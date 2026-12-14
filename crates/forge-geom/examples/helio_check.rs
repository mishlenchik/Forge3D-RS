use forge_core::*;
use forge_geom::*;
fn main() -> Result<()> {
    let doc = helio_v2()?;
    let path = std::env::args().nth(1).unwrap_or_else(|| "target".into());
    eprintln!(
        "{} parts, {} triangles",
        doc.scene.parts.len(),
        doc.scene.triangle_count()
    );
    for (name, pose) in [
        ("bind", BonePose::new()),
        ("open", helio_pose(25., 24., 35.)),
        ("max", helio_pose(25., 24., 45.)),
    ] {
        let scene = skin_pose(&doc, &pose, SkinningMode::LinearBlend)?;
        std::fs::write(
            format!("{path}/{name}.json"),
            serde_json::to_vec(&scene).unwrap(),
        )?;
        let diag = diagnostics(&scene, 0.00005)?;
        eprintln!("{name} diag {diag:?}");
        if name == "bind" {
            eprintln!("fast {:?}", global_thickness(&scene, 2500, 0.002)?);
            eprintln!("full {:?}", full_surface_thickness(&scene, 0.002)?);
        }
    }
    Ok(())
}
