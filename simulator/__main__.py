"""Command line for the web simulator: ``python -m simulator``.

Runs the banquet demo loop (``tools/demo``) and serves the console in
``simulator/web`` at http://localhost:1842.
"""
from __future__ import annotations

import argparse
import sys
import webbrowser
from pathlib import Path

from simulator.server import SCENARIOS, SPEEDS, WEB_DIST, DemoService, make_server


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m simulator", description="SHAMROCK CubeSat simulator console.")
    parser.add_argument("--host", default="127.0.0.1", help="address to bind (default: this machine only)")
    parser.add_argument("--port", type=int, default=1842, help="port for the console and API (default: 1842)")
    parser.add_argument("--api-only", action="store_true", help="serve only /api (use with the Vite dev server)")
    parser.add_argument("--open", action="store_true", help="open the console in a browser")
    parser.add_argument("--scenario", choices=[s["name"] for s in SCENARIOS], default="normal",
                        help="where to join the mode sequence (default: normal, from boot)")
    parser.add_argument("--speed", type=float, choices=SPEEDS, default=50.0, help="sim seconds per wall second")
    parser.add_argument("--paused", action="store_true", help="start paused")
    parser.add_argument("--write-log", action="store_true", help="write the log to disk from the start")
    parser.add_argument("--log-dir", type=Path, default=Path("logs") / "demo", help="folder for on-disk logs")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    service = DemoService(preset=args.scenario, speed=args.speed, running=not args.paused, log_dir=args.log_dir)
    if args.write_log:
        service.command("disk", True)
    try:
        server = make_server(service, args.host, args.port, serve_static=not args.api_only)
    except OSError as error:
        print(f"Could not listen on {args.host}:{args.port}: {error}", file=sys.stderr)
        return 1
    service.start()
    url = f"http://{'localhost' if args.host in ('127.0.0.1', '0.0.0.0') else args.host}:{args.port}"
    if args.api_only:
        print(f"Simulator API at {url}/api (run the Vite dev server in simulator/web for the console)")
    else:
        print(f"SHAMROCK simulator console: {url}")
        if not WEB_DIST.is_dir():
            print("The console is not built yet: cd simulator/web && npm install && npm run build")
    print("Press Ctrl+C to stop.")
    if args.open and not args.api_only:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        server.server_close()
        service.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
