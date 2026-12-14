"""Seal only the reviewed Stage 5 sources, exact binaries and approved QA."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[3]
PREFIX = Path("forge3d-rs")
NATIVE_SUBDIRS = {"src", "tests", "benches", "examples", "qa", "assets"}
OPAQUE = {"target", "output", "__pycache__", ".git", "node_modules"}
EXTENSIONS = {
    ".rs", ".toml", ".md", ".lock", ".wgsl", ".py", ".ps1", ".cjs", ".html", ".json",
    ".yaml", ".yml", ".ttf", ".otf", ".txt", ".png",
}


def source_files():
    candidates = [ROOT / "Cargo.toml", ROOT / "Cargo.lock", ROOT / ".gitignore", *ROOT.glob("*.md")]
    for crate in sorted(ROOT.joinpath("crates").iterdir()):
        if not crate.is_dir() or not (crate / "Cargo.toml").is_file():
            continue
        candidates.extend([crate / "Cargo.toml", crate / ".gitignore"])
        candidates.extend(p for p in crate.iterdir() if p.suffix in {".ps1", ".md", ".rs"})
        for sub in NATIVE_SUBDIRS:
            candidates.extend(p for p in (crate / sub).rglob("*") if p.suffix in EXTENSIONS)
    files = {}
    for item in candidates:
        rel = item.relative_to(ROOT)
        if not item.is_file() or OPAQUE.intersection(rel.parts):
            continue
        if item.resolve(strict=True) != item or not item.resolve().is_relative_to(ROOT):
            raise ValueError(f"release source must be a real file inside the checkout: {rel}")
        files[rel] = item
    return files


def sha(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def source_sha(files):
    digest = hashlib.sha256()
    for name, item in sorted(files.items()):
        digest.update(name.as_posix().encode("utf-8") + b"\0" + bytes.fromhex(sha(item)))
    return digest.hexdigest()


def png(path):
    with path.open("rb") as handle:
        head = handle.read(24)
    if len(head) != 24 or head[:16] != b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR":
        raise ValueError(f"not a PNG: {path}")
    w, h = struct.unpack(">II", head[16:24])
    if not w or not h or path.stat().st_size <= 33:
        raise ValueError(f"empty PNG: {path}")
    return w, h


def verify_arch(linux, windows):
    with linux.open("rb") as handle:
        head = handle.read(64)
    if len(head) < 20 or head[:6] != b"\x7fELF\x02\x01" or head[18:20] != b"\x3e\x00":
        raise ValueError("Linux executable is not a 64-bit x86 ELF")
    with windows.open("rb") as handle:
        head = handle.read(64)
        if len(head) != 64 or head[:2] != b"MZ":
            raise ValueError("Windows executable has no PE header")
        offset, = struct.unpack_from("<I", head, 60)
        if not 64 <= offset <= 16 * 1024 * 1024:
            raise ValueError("invalid PE header offset")
        handle.seek(offset)
        if handle.read(6) != b"PE\x00\x00\x64\x86":
            raise ValueError("Windows executable is not x86_64 PE")


def verified_khronos(report_path, asset):
    report = json.loads(report_path.read_text(encoding="utf-8-sig"))
    issues = report.get("issues", {})
    if not all(type(issues.get(key)) is int and issues[key] == 0
               for key in ("numErrors", "numWarnings")):
        raise ValueError("Khronos report must explicitly have 0 errors and 0 warnings")
    if report.get("artifact_sha256") != sha(asset):
        raise ValueError("Khronos report does not bind to the exact packaged HELIO GLB")


def verified_textured_frame(report, frame_path, glb):
    artifact = sha(glb)
    asset = report.get("asset", {})
    pose = asset.get("pose") or {}
    detail = report.get("frame", {})
    width, height = png(frame_path)
    if (
        report.get("status") != "passed"
        or report.get("mode") != "wgpu-textured-pbr"
        or report.get("headless") is not True
        or report.get("cpu_fallback") is not False
        or report.get("input_sha256") != artifact
        or asset.get("sha256") != artifact
        or asset.get("mode") != "embedded_glb"
        or (asset.get("texture_width"), asset.get("texture_height")) != (2048, 2048)
        or pose.get("clip") != "idle_and_scan"
        or not isinstance(pose.get("time_seconds"), (int, float))
        or not abs(pose["time_seconds"] - 1.65) < 0.00001
        or (width, height) != (detail.get("width"), detail.get("height"))
        or frame_path.stat().st_size != detail.get("bytes")
        or sha(frame_path) != detail.get("sha256")
    ):
        raise ValueError("render evidence is not the exact final 2K textured HELIO GLB, pose and frame")


def verified_gpu(report_path, frame_path, exe, glb):
    report = json.loads(report_path.read_text(encoding="utf-8-sig"))
    verified_textured_frame(report, frame_path, glb)
    adapter = report.get("adapter", {})
    model = " ".join(str(adapter.get("name", "")).lower().split())
    names = {
        "nvidia geforce rtx 4060",
        "nvidia geforce rtx 4060 laptop gpu",
        "nvidia rtx 4060",
        "nvidia rtx 4060 laptop gpu",
        "geforce rtx 4060",
        "geforce rtx 4060 laptop gpu",
        "rtx 4060",
        "rtx 4060 laptop gpu",
    }
    if (
        report.get("status") != "passed"
        or str(report.get("backend", "")).lower() not in {"dx12", "vulkan"}
        or report.get("software_fallback") is not False
        or report.get("software_adapter") is not False
        or report.get("headless") is not True
        or adapter.get("vendor") != 0x10DE
        or str(adapter.get("device_type", "")).lower() != "discretegpu"
        or model not in names
    ):
        raise ValueError("GPU proof is not a headless, native NVIDIA RTX 4060 DX12/Vulkan run")
    width, height = png(frame_path)
    proof = report.get("evidence", {})
    detail = report.get("frame", {})
    if (
        (width, height) != (detail.get("width"), detail.get("height"))
        or (width, height) != (proof.get("width"), proof.get("height"))
        or frame_path.stat().st_size != detail.get("bytes")
        or sha(frame_path) != proof.get("sha256")
        or sha(exe) != proof.get("binary_sha256", report.get("binary_sha256"))
        or sha(exe) != report.get("executable_sha256")
    ):
        raise ValueError("Windows proof PNG or exact executable does not match the GPU report")


def self_test_source():
    current = source_files()
    if not {Path("Cargo.toml"), Path("crates/forge-cli/src/surface.rs")}.issubset(current):
        raise ValueError("incomplete canonical source inventory")
    return current, source_sha(current)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("linux", type=Path, nargs="?")
    parser.add_argument("windows", type=Path, nargs="?")
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--source-hash-only", action="store_true")
    parser.add_argument("--source-sha256", help="frozen source identifier captured before building")
    parser.add_argument("--approved-preview", type=Path, help="the delivered, approved PBR bake 02 PNG")
    parser.add_argument("--gpu-report", type=Path)
    parser.add_argument("--gpu-frame", type=Path)
    parser.add_argument("--helio-glb", type=Path)
    parser.add_argument("--khronos-report", type=Path)
    parser.add_argument("--hero-render", type=Path)
    parser.add_argument("--hero-report", type=Path)
    parser.add_argument("--evidence", action="append", type=Path, default=[])
    args = parser.parse_args()
    sources, current = self_test_source()
    if args.source_hash_only:
        if any([args.linux, args.windows, args.output, args.source_sha256, args.approved_preview,
                args.gpu_report, args.gpu_frame, args.helio_glb, args.khronos_report,
                args.hero_render, args.hero_report, args.evidence]):
            parser.error("--source-hash-only cannot package any files")
        print(current)
        return

    if not all([args.linux, args.windows, args.output, args.source_sha256,
                args.approved_preview, args.gpu_report, args.gpu_frame,
                args.helio_glb, args.khronos_report, args.hero_render, args.hero_report]):
        parser.error("packaging requires both binaries, frozen source hash, approved preview, final GLB, Khronos report and both matching rendered frames/reports")
    if current != args.source_sha256.lower():
        parser.error("frozen source hash does not match the checkout; rebuild both binaries from the reviewed sources")
    verify_arch(args.linux, args.windows)
    width, height = png(args.approved_preview)
    if width < 640 or height < 360:
        raise ValueError("approved PBR bake 02 preview is not reviewable (minimum 640x360)")
    verified_khronos(args.khronos_report, args.helio_glb)
    hero = json.loads(args.hero_report.read_text(encoding="utf-8-sig"))
    verified_textured_frame(hero, args.hero_render, args.helio_glb)
    if hero.get("executable_sha256") != sha(args.linux):
        raise ValueError("presentation frame report does not match the packaged Linux binary")
    verified_gpu(args.gpu_report, args.gpu_frame, args.windows, args.helio_glb)

    binaries = {
        Path("bin/linux-x86_64/forge3d"): args.linux,
        Path("bin/windows-x86_64-msvc/forge3d.exe"): args.windows,
    }
    evidence = {
        Path("QA/pbr_bake_02_approved.png"): args.approved_preview,
        Path("QA/windows_rtx4060.json"): args.gpu_report,
        Path("QA/windows_rtx4060.png"): args.gpu_frame,
        Path("QA/helio_v2_khronos.json"): args.khronos_report,
        Path("QA/helio_v2_presentation.json"): args.hero_report,
        Path("renders/helio_v2_textured_pose.png"): args.hero_render,
        Path("assets/helio_v2_textured.glb"): args.helio_glb,
    }
    for path in args.evidence:
        name = Path("QA") / path.name
        if name in evidence:
            raise ValueError(f"duplicate evidence name {name}")
        evidence[name] = path
    payload = sources | binaries | evidence
    manifest = {
        "source_sha256": current,
        "files": {
            name.as_posix(): {"bytes": path.stat().st_size, "sha256": sha(path)}
            for name, path in sorted(payload.items())
        },
    }
    output = args.output.absolute()
    if output.exists() or output.is_symlink():
        raise FileExistsError(f"choose a new archive path; will not overwrite {output}")
    # Stage locally, check CRC+SHA for every file, then exclusively publish.
    with tempfile.TemporaryDirectory(prefix=".stage5-release-", dir=output.parent) as work:
        staged = Path(work) / "reviewed.zip"
        with ZipFile(staged, "w", ZIP_DEFLATED, compresslevel=8) as archive:
            for name, path in sorted(payload.items()):
                archive.write(path, (PREFIX / name).as_posix())
            archive.writestr((PREFIX / "RELEASE_MANIFEST.json").as_posix(),
                             json.dumps(manifest, indent=2) + "\n")
        with ZipFile(staged) as archive:
            if bad := archive.testzip():
                raise ValueError(f"archive CRC failed for {bad}")
            for name, meta in manifest["files"].items():
                with archive.open((PREFIX / name).as_posix()) as entry:
                    if hashlib.file_digest(entry, "sha256").hexdigest() != meta["sha256"]:
                        raise ValueError(f"source changed while packaging: {name}")
        os.link(staged, output)
    print(json.dumps({"archive": output.name, "size": output.stat().st_size, "manifest": manifest}, indent=2))


if __name__ == "__main__":
    main()
