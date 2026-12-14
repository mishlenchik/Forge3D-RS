"""Cloud/Linux-only offline visual QA of an exported GLB; not native GPU proof."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import shutil
import struct
import sys
from threading import Thread
from urllib.parse import unquote, urlsplit

from playwright.sync_api import sync_playwright

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("glb", type=Path)
parser.add_argument("png", type=Path)
parser.add_argument("--three", required=True, type=Path, help="local Three.js package root")
parser.add_argument("--chromium", default=shutil.which("chromium") or shutil.which("chromium-browser"))
parser.add_argument("--isolated-container-no-sandbox", action="store_true",
                    help="allow unsandboxed Chromium only in an already isolated disposable Linux worker")
args = parser.parse_args()
if sys.platform != "linux":
    parser.error("browser visual QA is cloud/Linux only; use gpu-smoke for the native Windows hardware test")
deps = args.three.resolve(strict=True)
asset = args.glb.resolve(strict=True)
with asset.open("rb") as handle:
    header = handle.read(12)
if asset.suffix.lower() != ".glb" or len(header) != 12:
    parser.error("expected a local binary GLB")
magic, version, length = struct.unpack("<4sII", header)
if magic != b"glTF" or version != 2 or length != asset.stat().st_size or length > 512 * 1024 * 1024:
    parser.error("invalid or oversized glTF 2.0 GLB")
if not (deps / "build" / "three.module.js").is_file() or not (deps / "examples" / "jsm").is_dir():
    parser.error("--three must point to a local Three.js package with its build and examples/jsm")
if args.png.suffix.lower() != ".png" or args.png.exists() or args.png.is_symlink():
    parser.error("screenshot must use a new .png path")
page_file = Path(__file__).with_name("surface_preview.html")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        request = unquote(urlsplit(self.path).path)
        if request == "/":
            path, content = page_file, "text/html; charset=UTF-8"
        elif request == "/asset.glb":
            path, content = asset, "model/gltf-binary"
        elif request.startswith(("/deps/build/", "/deps/examples/jsm/")):
            path = (deps / request.removeprefix("/deps/")).resolve()
            build = deps / "build"
            examples = deps / "examples" / "jsm"
            if not (path.is_relative_to(build) or path.is_relative_to(examples)) or path.suffix not in {".js", ".mjs"}:
                self.send_error(404)
                return
            content = "application/javascript"
        else:
            self.send_error(404)
            return
        if not path.is_file():
            self.send_error(404)
            return
        with path.open("rb") as body:
            self.send_response(200)
            self.send_header("Content-Type", content)
            self.send_header("Content-Length", str(path.stat().st_size))
            self.send_header("Content-Security-Policy",
                             "default-src 'none'; script-src 'self' 'unsafe-inline'; "
                             "style-src 'unsafe-inline'; connect-src 'self'; img-src 'self' blob: data:")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            shutil.copyfileobj(body, self.wfile)


with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        origin = f"http://127.0.0.1:{server.server_port}"
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(
                executable_path=args.chromium, headless=True,
                chromium_sandbox=not args.isolated_container_no_sandbox,
                args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"],
            )
            try:
                context = browser.new_context(
                    viewport={"width": 1440, "height": 900}, device_scale_factor=1,
                    accept_downloads=False, service_workers="block",
                )

                def route_local_only(route):
                    address = route.request.url
                    if address.startswith(origin + "/") or address.startswith(("blob:", "data:")):
                        route.continue_()
                    else:
                        route.abort()

                context.route("**/*", route_local_only)
                page = context.new_page()
                page.goto(origin + "/", wait_until="domcontentloaded")
                page.wait_for_function("window.previewReport || window.previewError", timeout=45_000)
                if err := page.evaluate("window.previewError"):
                    raise RuntimeError(err)
                captured = page.screenshot(type="png")
                with args.png.open("xb") as proof:
                    proof.write(captured)
                report = page.evaluate("window.previewReport")
                print(json.dumps(report | {"purpose": "software_webgl_visual_qa", "native_gpu_evidence": False}))
            finally:
                browser.close()
    finally:
        server.shutdown()
        worker.join()
