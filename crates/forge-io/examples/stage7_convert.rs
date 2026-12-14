//! Geometry-only conversion for inspecting external files. Keeps node-local TRS and normals.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args_os()
        .skip(1)
        .map(std::path::PathBuf::from)
        .collect();
    let [src, dst] = args.as_slice() else {
        return Err("usage: stage7_convert <in> <out>".into());
    };
    let scene: forge_core::Scene = if src.extension().is_some_and(|e| e == "json") {
        serde_json::from_reader(std::fs::File::open(src)?)?
    } else {
        forge_io::import_scene(src)?
    };
    if dst.extension().is_some_and(|e| e == "json") {
        serde_json::to_writer(std::io::BufWriter::new(std::fs::File::create(dst)?), &scene)?;
    } else {
        forge_io::export_scene(&scene, dst)?;
    }
    Ok(())
}
