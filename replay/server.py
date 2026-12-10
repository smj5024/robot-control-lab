"""Local HTTP server for the static cart-pole trajectory replay viewer."""

from __future__ import annotations

import json
import mimetypes
import threading
from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import quote, urlparse

from .loader import load_episodes_text, pair_episodes, parse_episodes_jsonl

STATIC_DIR = Path(__file__).resolve().parent / "static"

_STATIC_FILES: dict[str, tuple[str, str]] = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/styles.css": ("styles.css", "text/css; charset=utf-8"),
    "/parser.js": ("parser.js", "text/javascript; charset=utf-8"),
    "/renderer.js": ("renderer.js", "text/javascript; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
}


@dataclass(frozen=True)
class ReplayServerHandle:
    """Running background replay server handle."""

    server: ThreadingHTTPServer
    thread: threading.Thread
    url: str
    episodes_path: Path | None

    def close(self) -> None:
        """Stop the HTTP server and release its listening socket."""
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5.0)


def _make_handler(episodes_path: Path | None) -> type[BaseHTTPRequestHandler]:
    class ReplayRequestHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_bytes(
            self,
            payload: bytes,
            *,
            content_type: str,
            status: HTTPStatus = HTTPStatus.OK,
            extra_headers: dict[str, str] | None = None,
        ) -> None:
            self.send_response(int(status))
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            if extra_headers:
                for name, value in extra_headers.items():
                    self.send_header(name, value)
            self.end_headers()
            self.wfile.write(payload)

        def _send_json(
            self,
            payload: dict[str, Any],
            *,
            status: HTTPStatus = HTTPStatus.OK,
        ) -> None:
            encoded = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self._send_bytes(
                encoded,
                content_type="application/json; charset=utf-8",
                status=status,
            )

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            route = parsed.path

            if route in _STATIC_FILES:
                filename, default_mime = _STATIC_FILES[route]
                file_path = (STATIC_DIR / filename).resolve()
                if not file_path.is_file() or file_path.parent != STATIC_DIR.resolve():
                    self._send_json(
                        {"error": f"Static asset not found: {filename}"},
                        status=HTTPStatus.NOT_FOUND,
                    )
                    return
                guessed_type, _ = mimetypes.guess_type(str(file_path))
                content_type = default_mime or guessed_type or "application/octet-stream"
                self._send_bytes(file_path.read_bytes(), content_type=content_type)
                return

            if route == "/api/meta":
                if episodes_path is None or not episodes_path.is_file():
                    self._send_json(
                        {
                            "has_default_episodes": False,
                            "default_source": None,
                            "episode_count": 0,
                            "pairs": [],
                        }
                    )
                    return
                try:
                    raw = load_episodes_text(episodes_path)
                    episodes = parse_episodes_jsonl(raw)
                    pairs = pair_episodes(episodes)
                except (OSError, ValueError) as exc:
                    self._send_json(
                        {
                            "has_default_episodes": False,
                            "default_source": str(episodes_path),
                            "error": str(exc),
                        },
                        status=HTTPStatus.INTERNAL_SERVER_ERROR,
                    )
                    return
                self._send_json(
                    {
                        "has_default_episodes": True,
                        "default_source": str(episodes_path),
                        "episode_count": len(episodes),
                        "pairs": pairs,
                    }
                )
                return

            if route == "/api/default-episodes":
                if episodes_path is None or not episodes_path.is_file():
                    self._send_json(
                        {"error": "No default episodes.jsonl file is configured."},
                        status=HTTPStatus.NOT_FOUND,
                    )
                    return
                try:
                    raw = load_episodes_text(episodes_path)
                except (OSError, ValueError) as exc:
                    self._send_json(
                        {"error": str(exc)},
                        status=HTTPStatus.INTERNAL_SERVER_ERROR,
                    )
                    return
                self._send_bytes(
                    raw.encode("utf-8"),
                    content_type="application/x-ndjson; charset=utf-8",
                    extra_headers={
                        "X-Episodes-Source": quote(str(episodes_path), safe=""),
                        "X-Episodes-Source-Encoding": "utf-8-percent",
                    },
                )
                return

            self._send_json(
                {"error": f"Unknown route: {route}"},
                status=HTTPStatus.NOT_FOUND,
            )

    return ReplayRequestHandler


def create_replay_server(
    *,
    host: str = "127.0.0.1",
    port: int = 8765,
    episodes_path: Path | None = None,
) -> ThreadingHTTPServer:
    """Create a configured ThreadingHTTPServer without starting its serve loop."""
    resolved = episodes_path.resolve() if episodes_path is not None else None
    if resolved is not None:
        load_episodes_text(resolved)
    handler_cls = _make_handler(resolved)
    return ThreadingHTTPServer((host, port), handler_cls)


def start_replay_server(
    *,
    host: str = "127.0.0.1",
    port: int = 0,
    episodes_path: Path | None = None,
) -> ReplayServerHandle:
    """Start the replay server on a background daemon thread and return its handle."""
    server = create_replay_server(host=host, port=port, episodes_path=episodes_path)
    bound_host, bound_port = server.server_address[:2]
    thread = threading.Thread(
        target=server.serve_forever,
        kwargs={"poll_interval": 0.1},
        name="cartpole-replay-server",
        daemon=True,
    )
    thread.start()
    resolved = episodes_path.resolve() if episodes_path is not None else None
    return ReplayServerHandle(
        server=server,
        thread=thread,
        url=f"http://{bound_host}:{bound_port}/",
        episodes_path=resolved,
    )
