#!/usr/bin/env bash
# Run from workspace root with the pinned toolchain in PATH. Only own QA
# products are written. The decoder trace and Scene must come from forge-io.
set -euo pipefail
G=crates/forge-geom
O=QA/stage7/geom
export CARGO_TARGET_DIR=$G/target/stage7 CARGO_INCREMENTAL=0 CARGO_BUILD_JOBS=1 CARGO_NET_OFFLINE=true CARGO_TERM_COLOR=never CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0
export CARGO_PROFILE_RELEASE_LTO=off
mkdir -p "$CARGO_TARGET_DIR"
T=$(mktemp -d "$CARGO_TARGET_DIR/replay.XXXXXXXX")
stamp(){ date -u +%Y-%m-%dT%H:%M:%S.%NZ; }
run(){
 printf '[%s] $' "$(stamp)"; printf ' %q' "$@"; printf '\n'
 set +e
 "$@" 2>&1 | sed -e "s|$PWD|<workspace>|g" -e "s|$HOME|<home>|g"
 rc=${PIPESTATUS[0]}
 set -e
 echo "[$(stamp)] exit=$rc"
 if ((rc)); then exit "$rc"; fi
}
echo "worker=rust-bmesh-architect / s7_geom; run=stage7-geom-$(date -u +%Y%m%dT%H%M%SZ); raw stdout+stderr, private root prefixes masked"
echo "export CARGO_TARGET_DIR=$CARGO_TARGET_DIR CARGO_INCREMENTAL=0 CARGO_BUILD_JOBS=1 CARGO_NET_OFFLINE=true CARGO_TERM_COLOR=never CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_PROFILE_RELEASE_LTO=off"
run rustc -Vv
run cargo -V
run sha256sum $G/Cargo.toml $G/src/{lib,import_analysis,retopo,shapes,motion,secondary,repair,sketch}.rs $G/tests/stage7.rs $G/examples/stage7_{fixture.rs,chain.rs,verify.sh}
run cargo fmt --check -p forge-geom
run cargo clippy --offline --locked -p forge-geom --all-targets -- -D warnings
echo 'Source: Microsoft CC0-1.0, Khronos glTF-Sample-Assets / Barramundi Fish.'
echo 'https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/BarramundiFish/glTF-Binary/BarramundiFish.glb'
echo 'Only disconnected shells were original. Scale, pivot, inverted normals and sparse reversed winding are controlled fixture mutations.'
raw=$G/target/stage6/BarramundiFish.glb
echo "ecc3bafb6b00f2c8b810863c388e3768a7b7ea0d0335e8cb8c574c266e571f4a  $raw" > "$T/inputs.sha256"
echo "78e00f3acd866d4d0b096b378114e7d09aa0d0332ee162c33e0c6b22bd15b4a9  $O/dirty.glb" >> "$T/inputs.sha256"
echo "67e91e39ebff4fe13334f059eae7e639ecd1aee166e09ee42f0be0463f0975e7  $O/dirty.json" >> "$T/inputs.sha256"
run sha256sum -c "$T/inputs.sha256"
run cargo run --locked --offline -p forge-geom --example stage7_fixture -- "$raw" "$T/dirty.glb"
run cmp "$T/dirty.glb" "$O/dirty.glb"
echo 'Decode handoff: forge-io owns the original GLB -> unedited Scene conversion. Raw execution log follows verbatim.'
run cat QA/logs/stage7_dirty_decode.raw.txt
run sha256sum "$raw" "$O/dirty.glb" "$O/dirty.json" QA/logs/stage7_dirty_decode.raw.txt
run cp "$O/dirty.json" "$T/dirty.json"
run cargo run --locked --offline -p forge-geom --example stage7_chain -- "$T" "$(sha256sum "$T/dirty.glb"|cut -d' ' -f1)"
echo 'Replayed outputs vs original materials supplied to Renderer and IO'
for file in "$T"/*.json "$T"/frames/*.json;do run cmp "$file" "$O/${file#"$T/"}";done
run cmp "$O/contact.json" "$O/frames/030.json"
run sha256sum "$O"/*.json "$O"/frames/*.json
run cargo test -p forge-geom --locked --offline -- --nocapture --test-threads=1
run cargo test -p forge-geom --release --locked --offline --test atlas --test sculpt --test voxel -- --ignored --nocapture --test-threads=1
echo "[$(stamp)] PASS: Stage 7 geometry, all crate tests and independent replay."
