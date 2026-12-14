"""Invocation: python3 doctor_benchmark.py path/to/forge3d [report.json]

Uses a fresh standard OS process for each of 21 consecutive measurements.
There is no warm-up run, resident CLI, or page-cache eviction. Recorded wall
time (not the child's internal probe elapsed time) controls the release gate.
"""
import csv
import hashlib
import json
from pathlib import Path
import platform
import statistics
import subprocess
import sys
import time

binary = Path(sys.argv[1]).resolve(strict=True)
samples = []
for index in range(1, 22):
    start = time.perf_counter_ns()
    process = subprocess.run([str(binary), "doctor"], capture_output=True, check=True)
    wall_ns = time.perf_counter_ns() - start
    probe = json.loads(process.stdout)
    assert probe["status"] == "passed"
    assert probe["render"]["probe"]["status"] == "passed"
    assert probe["mcp"]["status"] == "passed"
    assert probe["interchange"]["probe"]["glb"]["status"] == "passed"
    assert probe["interchange"]["probe"]["gltf"]["status"] == "passed"
    samples.append({
        "process": index,
        "wall_ns": wall_ns,
        "wall_ms": wall_ns / 1_000_000,
        "doctor_elapsed_ms": probe["elapsed_ms"],
        "mcp_ms": probe["mcp"]["elapsed_ms"],
        "render_ms": probe["render"]["elapsed_ms"],
        "interchange_ms": probe["interchange"]["elapsed_ms"],
        "stderr": process.stderr.decode(errors="replace") or None,
    })
median = statistics.median(sample["wall_ms"] for sample in samples)
report = {
    "binary": binary.name,
    "binary_bytes": binary.stat().st_size,
    "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
    "os": platform.system(),
    "machine": platform.machine(),
    "method": "21 separate OS process starts, no intentional warmup or cache eviction, wall includes process exit and stdout capture",
    "runs": samples,
    "p50_wall_ms": median,
    "target_wall_ms": 5.0,
    "passed": median < 5.0,
}
serialized = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
if len(sys.argv) > 2:
    path = Path(sys.argv[2])
    path.write_text(serialized, encoding="utf-8")
    fields = ["process", "wall_ns", "wall_ms", "doctor_elapsed_ms", "mcp_ms", "render_ms", "interchange_ms"]
    with path.with_suffix(".tsv").open("w", encoding="utf-8", newline="") as tab:
        writer = csv.DictWriter(tab, fieldnames=fields, extrasaction="ignore", delimiter="\t")
        writer.writeheader()
        writer.writerows(samples)
print(serialized, end="")
sys.exit(0 if report["passed"] else 1)
