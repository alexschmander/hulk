# /// script
# requires-python = "==3.12.*"
# dependencies = [
#   "msgspec>=0.19,<1", "numpy>=1.26.4,<2.4",
#   "opencv-python-headless==5.0.0.93",
#   "pillow>11,<12", "pydantic==2.13.5", "pyyaml>=6", "rtree>=1.4,<2",
#   "scipy==1.18.1", "trimesh==5.1.0",
# ]
# ///
"""Loopback HTTP viewer for one synthetic dataset."""

import argparse
import io
import mimetypes
import os
import re
import sys
from base64 import b64encode
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import cv2
import msgspec
import numpy as np
from PIL import Image

# The generator is a source tree, not an installed distribution.
if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from inspector.dataset import SIZES, Capture, Dataset, inside, require

WEB = Path(__file__).resolve().parent / "web/dist"


# About 14 KB each, so 20,000 pairs stay below 300 MB.
@lru_cache(maxsize=20_000)
def thumbnail(file: Path) -> bytes:
    raw = np.frombuffer(file.read_bytes(), np.uint8)
    image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
    if image is None:
        message = f"Invalid {file.name}"
        raise ValueError(message)
    size = 256, round(256 * image.shape[0] / image.shape[1])
    image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
    quality = [cv2.IMWRITE_JPEG_QUALITY, 82]
    return cv2.imencode(".jpg", image, quality)[1].tobytes()


def preview(dataset: Dataset, index: int) -> str | None:
    """Return a data URL, or None so that a bad image keeps its neighbours."""
    try:
        data = thumbnail(dataset.view(index, 0).image)
    except (OSError, ValueError, cv2.error):
        return None
    return "data:image/jpeg;base64," + b64encode(data).decode()


def resource(view: Capture, kind: str) -> tuple[str, bytes]:
    if kind == "image":
        data = view.image.read_bytes()
        with Image.open(io.BytesIO(data)) as image:
            size = f"{image.width}x{image.height}"
            require(
                size == SIZES[view.size] and image.mode == "RGB", "Invalid RGB"
            )
            image.verify()
        return "image/png", data
    if kind in {"depth", "segments", "semantic", "instance"}:
        raw = view.raster(kind).astype("<u2", copy=False).tobytes()
        return "application/octet-stream", raw
    readers = {
        "labels": view.labels,
        "record": view.record,
        "lines": view.strokes,
    }
    if kind not in readers:
        raise FileNotFoundError(kind)
    return "application/json", msgspec.json.encode(readers[kind]())


def response(dataset: Dataset, path: str) -> tuple[str, bytes]:
    if match := re.fullmatch(r"/api/catalog/(\d+)", path):
        page = dataset.page(int(match[1]))
        return "application/json", msgspec.json.encode(page)
    if match := re.fullmatch(r"/api/thumbs/(\d+(?:,\d+){0,31})", path):
        images = [preview(dataset, int(i)) for i in match[1].split(",")]
        return "application/json", msgspec.json.encode(images)
    if match := re.fullmatch(r"/api/(\d+)/([01])/([a-z]+)", path):
        return resource(dataset.view(int(match[1]), int(match[2])), match[3])
    if path == "/" or re.fullmatch(r"/assets/[\w.-]+", path):
        file = inside(WEB, "index.html" if path == "/" else path[1:])
        mime = mimetypes.guess_type(file)[0] or "application/octet-stream"
        return mime, file.read_bytes()
    raise FileNotFoundError(path)


def server(dataset: Dataset, port: int) -> ThreadingHTTPServer:
    # Prepare thumbnails as the browser indexes the pairs. OpenCV releases
    # the interpreter lock, so requests for visible ones are not held up.
    pool = ThreadPoolExecutor(min(6, os.cpu_count() or 1))
    queued = 0

    def prepare() -> None:
        nonlocal queued
        while queued < len(dataset.entries):
            pool.submit(preview, dataset, queued)
            queued += 1

    class Server(ThreadingHTTPServer):
        def server_close(self) -> None:
            pool.shutdown(wait=False, cancel_futures=True)
            super().server_close()

    class Handler(BaseHTTPRequestHandler):
        # Reuse connections, and send each short reply without delay.
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True

        def handle(self) -> None:
            # The browser may drop a request or an idle connection.
            with suppress(ConnectionError):
                super().handle()

        def do_GET(self) -> None:
            path = urlsplit(self.path).path
            try:
                mime, data = response(dataset, path)
                status = 200
                prepare()
            except (
                OSError,
                ValueError,
                TypeError,
                KeyError,
                IndexError,
                cv2.error,
            ) as exc:
                mime, data = "text/plain", f"{path}: {exc}".encode()
                status = 404 if isinstance(exc, FileNotFoundError) else 422
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def log_request(
            self, code: int | str = "-", size: int | str = "-"
        ) -> None:
            if code != 200:
                super().log_request(code, size)

    return Server(("127.0.0.1", port), Handler)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    if not (WEB / "index.html").is_file():
        parser.error("Build inspector/web with npm run build first")
    with server(Dataset(args.dataset), args.port) as http:
        print(f"http://127.0.0.1:{http.server_port}", flush=True)
        with suppress(KeyboardInterrupt):
            http.serve_forever()


if __name__ == "__main__":
    main()
