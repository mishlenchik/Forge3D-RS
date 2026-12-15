//! Share a mural across repeated decals in one render or glTF export only.
//! Never carry bytes across edits or jobs: a changed path must be read again.
use forge_core::{DecalImage, ForgeError, Result};
use std::{
    collections::BTreeMap,
    fs,
    io::{Cursor, Read},
    sync::Arc,
};

const FILE_LIMIT: u64 = 64 << 20;
const TOTAL_LIMIT: u64 = 128 << 20;
const IMAGE_LIMIT: usize = 128;

/// Decoded still PNGs for one scene operation. Paths should already have
/// been resolved relative to the approved input root by the caller.
/// Both encoded input and retained RGBA are limited to 128 MiB per job.
#[derive(Default)]
pub struct ScenePngCache {
    images: BTreeMap<String, Arc<DecalImage>>,
    encoded: u64,
    rgba: u64,
}

impl ScenePngCache {
    /// Read a regular PNG (at most 64 MiB, 4096²), or share the first
    /// successful decode of this exact path. Failed reads never enter the cache.
    pub fn load(&mut self, path: &str) -> Result<Arc<DecalImage>> {
        if let Some(image) = self.images.get(path) {
            return Ok(Arc::clone(image));
        }
        if self.images.len() >= IMAGE_LIMIT {
            return Err(ForgeError(
                "scene references more than 128 distinct PNGs".into(),
            ));
        }
        let available = FILE_LIMIT.min(TOTAL_LIMIT.saturating_sub(self.encoded));
        let size_error =
            || ForgeError("PNG input exceeds 64 MiB per file or 128 MiB per scene".into());
        if !fs::metadata(path)?.is_file() {
            return Err(ForgeError("expected a regular PNG file".into()));
        }
        let file = fs::File::open(path)?;
        let meta = file.metadata()?;
        if !meta.is_file() || meta.len() > available {
            return Err(size_error());
        }
        let mut source = Vec::new();
        file.take(available + 1).read_to_end(&mut source)?;
        if source.len() as u64 > available {
            return Err(size_error());
        }

        // Read dimensions from exactly the same bounded bytes we decode.
        // Account for expanding paletted, RGB and grayscale images to RGBA.
        let mut decoder = png::Decoder::new(Cursor::new(source.as_slice()));
        let info = decoder
            .read_header_info()
            .map_err(|e| ForgeError(format!("decal PNG: {e}")))?;
        let rgba = u64::from(info.width)
            .saturating_mul(u64::from(info.height))
            .saturating_mul(4);
        if rgba > TOTAL_LIMIT.saturating_sub(self.rgba) {
            return Err(ForgeError("decoded scene PNGs exceed 128 MiB of RGBA; reuse a mural or reduce image resolution".into()));
        }
        let image = Arc::new(DecalImage::from_png(&source)?);
        debug_assert_eq!(rgba, image.rgba.len() as u64);
        self.encoded += source.len() as u64;
        self.rgba += rgba;
        self.images.insert(path.to_owned(), Arc::clone(&image));
        Ok(image)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pattern(red: u8) -> Vec<u8> {
        let mut bytes = vec![];
        {
            let mut encoder = png::Encoder::new(&mut bytes, 2, 1);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().unwrap();
            writer.write_image_data(&[red, 10, 15, 0, 0, 0]).unwrap();
        }
        bytes
    }

    #[test]
    fn repeated_murals_share_one_rgba_copy_only_during_the_current_job() {
        let base = std::env::temp_dir().join(format!(
            "forge3d-murals-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&base).unwrap();
        let file = base.join("mural.png");
        let path = file.to_str().unwrap();
        let bytes = pattern(20);
        let mut job = ScenePngCache::default();
        fs::write(path, &bytes).unwrap();
        let original = job.load(path).unwrap();
        fs::write(path, pattern(220)).unwrap();
        for _ in 0..512 {
            assert!(Arc::ptr_eq(&original, &job.load(path).unwrap()));
        }
        assert_eq!(job.images.len(), 1);
        assert_eq!(job.encoded, bytes.len() as u64);
        assert_eq!(job.rgba, 8);
        assert_eq!(original.rgba[0], 20);
        let mut next = ScenePngCache {
            rgba: TOTAL_LIMIT - 7,
            ..Default::default()
        };
        assert!(next.load(path).is_err());
        assert!(next.images.is_empty());
        assert_eq!(next.encoded, 0);
        next.rgba -= 1;
        next.encoded = TOTAL_LIMIT - 1;
        assert!(next.load(path).is_err());
        assert_eq!(next.rgba, TOTAL_LIMIT - 8);
        next.encoded = 0;
        fs::write(path, b"incomplete").unwrap();
        assert!(next.load(path).is_err());
        fs::write(path, pattern(220)).unwrap();
        assert_eq!(next.load(path).unwrap().rgba[0], 220);
        assert_eq!(next.rgba, TOTAL_LIMIT);
        fs::remove_file(file).unwrap();
        fs::remove_dir(base).unwrap();
    }
}
