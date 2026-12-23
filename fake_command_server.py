#!/usr/bin/env python3
"""Serve the same HTTP status with an empty body for every request."""

import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, HTTPServer


class StatusHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, status, **kwargs):
        self.status = status
        super().__init__(*args, **kwargs)

    def __getattr__(self, name):
        # BaseHTTPRequestHandler dispatches HTTP methods to do_<METHOD>.
        if name.startswith("do_"):
            return self.respond
        raise AttributeError(name)

    def respond(self):
        self.send_response(self.status)
        self.send_header("Content-Length", "0")
        self.send_header("Connection", "close")
        self.end_headers()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--status", type=int, default=501, help="HTTP status (default: 501)")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8001)
    args = parser.parse_args()
    if not 200 <= args.status <= 599:
        parser.error("--status must be a final HTTP status from 200 to 599")

    handler = partial(StatusHandler, status=args.status)
    with HTTPServer((args.host, args.port), handler) as server:
        print(f"http://{args.host}:{server.server_port} returns {args.status}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
