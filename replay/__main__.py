"""Command-line entry point to launch the cart-pole PID vs LQR replay UI."""

from __future__ import annotations

import argparse
import sys
import webbrowser
from pathlib import Path

from .loader import resolve_default_episodes_path
from .server import create_replay_server


def build_parser() -> argparse.ArgumentParser:
    """构建回放命令行的参数解析器。"""
    parser = argparse.ArgumentParser(
        prog="python -m replay",
        description="Launch the local PID vs LQR cart-pole trajectory replay viewer.",
    )
    parser.add_argument(
        "--episodes",
        type=Path,
        default=None,
        help=(
            "Optional path to an episodes.jsonl file to preload. "
            "Defaults to runs/cartpole-pid-lqr-20261129/episodes.jsonl if found."
        ),
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Bind host address (default: 127.0.0.1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8765,
        help="TCP port to listen on (default: 8765; use 0 for an ephemeral port).",
    )
    parser.add_argument(
        "--no-browser",
        action="store_true",
        help="Do not automatically open the system web browser.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """解析可选字符串列表 argv 并启动服务，返回整数退出码。"""
    parser = build_parser()
    args = parser.parse_args(argv)

    episodes_path: Path | None
    if args.episodes is not None:
        episodes_path = args.episodes.expanduser().resolve()
        if not episodes_path.is_file():
            print(
                f"Replay error: episodes file not found: {episodes_path}",
                file=sys.stderr,
            )
            return 1
    else:
        episodes_path = resolve_default_episodes_path()

    try:
        server = create_replay_server(
            host=args.host,
            port=args.port,
            episodes_path=episodes_path,
        )
    except (OSError, ValueError) as exc:
        print(f"Replay error: {exc}", file=sys.stderr)
        return 1

    bound_host, bound_port = server.server_address[:2]
    url = f"http://{bound_host}:{bound_port}/"
    print(f"Cart-Pole Replay UI: {url}")
    if episodes_path is not None:
        print(f"Preloaded episodes:  {episodes_path}")
    else:
        print(
            "Preloaded episodes:  none (select a local episodes.jsonl in the browser)"
        )
    print("Press Ctrl+C to stop.")
    sys.stdout.flush()

    if not args.no_browser:
        webbrowser.open(url)

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("\nReplay server stopped.")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
