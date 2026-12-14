//! QA-only reproducible mutation of the exact Microsoft CC0 BarramundiFish binary.
//! Check the input SHA-256 in the runner before invoking this fixture-specific tool.
use serde_json::{json, Value};
use std::{env, fs};
fn main() {
    let src = fs::read(env::args().nth(1).unwrap()).unwrap();
    assert_eq!(src.len(), 12_488_144);
    assert_eq!(&src[..4], b"glTF");
    let l = u32::from_le_bytes(src[12..16].try_into().unwrap()) as usize;
    let mut j: Value = serde_json::from_slice(&src[20..20 + l]).unwrap();
    let mut b = src[28 + l..].to_vec();
    let offset = |a: usize| {
        j["bufferViews"][j["accessors"][a]["bufferView"].as_u64().unwrap() as usize]["byteOffset"]
            .as_u64()
            .unwrap() as usize
    };
    let (norm, xyz, indices) = (offset(1), offset(3), offset(4));
    let delta = [0.38f32, -0.18, 0.23];
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    // Translate the vertex data relative to its node, not just the node itself.
    for i in 0..2188 {
        for a in 0..3 {
            let k = xyz + 12 * i + 4 * a;
            let x = f32::from_le_bytes(b[k..k + 4].try_into().unwrap()) + delta[a];
            b[k..k + 4].copy_from_slice(&x.to_le_bytes());
            lo[a] = lo[a].min(x);
            hi[a] = hi[a].max(x);
            b[norm + 12 * i + 4 * a + 3] ^= 0x80;
        }
    }
    // Introduce local winding defects as well as reversed normal attributes.
    let mut reversed = 0;
    for i in (0..3864).step_by(11) {
        let k = indices + i * 6;
        b.swap(k + 2, k + 4);
        b.swap(k + 3, k + 5);
        reversed += 1;
    }
    j["accessors"][3]["min"] = json!(lo);
    j["accessors"][3]["max"] = json!(hi);
    j["nodes"][0]["scale"] = json!([1.16, 0.94, 1.08]);
    j["nodes"][0]["translation"] = json!([0.814, -0.64, 0.54]);
    j["asset"]["extras"] = json!({
       "license":"CC0-1.0 / Microsoft",
       "source":"https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/BarramundiFish/glTF-Binary/BarramundiFish.glb",
       "source_sha256":"ecc3bafb6b00f2c8b810863c388e3768a7b7ea0d0335e8cb8c574c266e571f4a",
       "fixture":"Forge3D Stage 7; controlled faults, not defects attributed to original.",
       "native_shells":3, "local_position_delta_m":delta,
       "normal_sign_flips":2188, "reversed_triangles_every_11_start_0":reversed
    });
    println!("{}\nnode={}", j["asset"]["extras"], j["nodes"][0]);
    let mut header = serde_json::to_vec(&j).unwrap();
    while !header.len().is_multiple_of(4) {
        header.push(b' ');
    }
    let mut out = src[..20].to_vec();
    out[8..12].copy_from_slice(&((28 + header.len() + b.len()) as u32).to_le_bytes());
    out[12..16].copy_from_slice(&(header.len() as u32).to_le_bytes());
    out.extend(header);
    out.extend(&src[20 + l..28 + l]);
    out.extend(b);
    fs::write(env::args().nth(2).unwrap(), out).unwrap();
}
