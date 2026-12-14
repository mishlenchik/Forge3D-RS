fn main() -> forge_core::Result<()> {
    let path = std::env::args_os().nth(1).ok_or_else(|| {
        forge_core::ForgeError(
            "usage: cargo run -p forge-viewer --example preview -- <scene-or-model>".into(),
        )
    })?;
    forge_viewer::preview(std::path::Path::new(&path))
}
