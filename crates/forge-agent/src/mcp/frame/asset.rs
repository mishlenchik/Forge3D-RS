//! Bind a reviewable transaction to the bytes of its external images. Every
//! file must still belong to this session. Never return local paths or raw
//! content digests in an MCP response.
use super::{field, DiagnosticResult, Recorder, Scene, Value};
use serde::Serialize;
use std::{collections::BTreeMap, fs::File, io::Read, path::Path};

const MAX_FILE: u64 = 64 * 1024 * 1024;
const MAX_TOTAL: u64 = 128 * 1024 * 1024;
const MAX_FILES: usize = 128;

#[derive(Serialize, Eq, PartialEq)]
pub(crate) struct AssetSeal {
    files: usize,
    bytes: u64,
    digest: String,
}

impl AssetSeal {
    pub(crate) fn summary(&self) -> Value {
        serde_json::json!({"files":self.files,"bytes":self.bytes})
    }
}

fn unavailable() -> crate::EditDiagnostic {
    field(
        "transaction.asset_unavailable",
        "/commands",
        "a scene image is unavailable, no longer regular, or changed during preview",
        "Restore the local PNG or HDR file under the session root and preview the commands again.",
    )
}

fn limit() -> crate::EditDiagnostic {
    field(
        "transaction.asset_limit",
        "/commands",
        "image budget exceeded while preparing the plan",
        "Use at most 128 distinct images, each at most 64 MiB, totalling at most 128 MiB.",
    )
}

fn fingerprint(path: &str, remaining: u64) -> DiagnosticResult<(u64, String)> {
    let file = File::open(path).map_err(|_| unavailable())?;
    let metadata = file.metadata().map_err(|_| unavailable())?;
    let current = Path::new(path)
        .symlink_metadata()
        .map_err(|_| unavailable())?;
    if !metadata.is_file() || !current.is_file() {
        return Err(unavailable());
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if metadata.nlink() != 1
            || current.dev() != metadata.dev()
            || current.ino() != metadata.ino()
        {
            return Err(unavailable());
        }
    }
    let size = metadata.len();
    if size > MAX_FILE || size > remaining {
        return Err(limit());
    }
    // A file that grows must not turn a stat-based budget into an unbounded read.
    let mut bounded = file.take(size + 1);
    let digest = crate::sha256(&mut bounded).map_err(|_| unavailable())?;
    if bounded.limit() != 1 {
        return Err(unavailable());
    }
    Ok((size, digest))
}

impl Recorder<'_> {
    pub(crate) fn asset_seal(&self, scene: &Scene) -> DiagnosticResult<Option<AssetSeal>> {
        let mut files = BTreeMap::new();
        let mut bytes = 0;
        self.visit_assets(scene, |path| {
            if files.contains_key(path) {
                return Ok(());
            }
            if files.len() >= MAX_FILES {
                return Err(limit());
            }
            let data = fingerprint(path, MAX_TOTAL - bytes)?;
            bytes += data.0;
            files.insert(path, data);
            Ok(())
        })
        .map_err(|e| {
            if e.detail.code == "frame.asset" {
                unavailable()
            } else {
                e
            }
        })?;
        if files.is_empty() {
            return Ok(None);
        }
        // Sort by path before hashing. The complete path-to-content mapping
        // detects swapping files even when all sizes and timestamps match.
        let manifest = serde_json::to_vec(&files).map_err(|_| unavailable())?;
        let digest = crate::sha256(manifest.as_slice()).map_err(|_| unavailable())?;
        Ok(Some(AssetSeal {
            files: files.len(),
            bytes,
            digest,
        }))
    }

    pub(crate) fn verify_assets(
        &self,
        scene: &Scene,
        expected: Option<&AssetSeal>,
        commit: bool,
    ) -> DiagnosticResult<()> {
        match self.asset_seal(scene) {
            Ok(actual) if actual.as_ref()==expected => Ok(()),
            _ => Err(field(
                "transaction.asset_changed",
                if commit { "/planHash" } else { "/commands" },
                "a reviewed image changed or became unavailable; scene unchanged",
                "Check decals and environment images, then preview the commands again. Review the new frame before committing its new token.",
            ))
        }
    }
}
