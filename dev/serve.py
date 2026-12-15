#!/usr/bin/env python3
"""Local web server for Flight Deck: like `python3 -m http.server`, but every file
goes out with Cache-Control: no-cache, so the browser checks with the server before
reusing a copy and always runs the current code. (The plain server sends no cache
header, and Firefox then reuses cached scripts for hours after they change.)

/fresh/... serves the same files under URLs no browser has cached yet: a way out
for a browser still holding copies from the plain server.

usage: python3 dev/serve.py [--port 8765]
Serves the folder above dev/ on 127.0.0.1 only.
"""
import argparse
import functools
import http.server
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


FRESH = '/fresh'


class RevalidateHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def translate_path(self, path):
        if path == FRESH or path.startswith(FRESH + '/'):
            path = path[len(FRESH):] or '/'
        return super().translate_path(path)


def main():
    parser = argparse.ArgumentParser(description='Flight Deck local web server (no caching)')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    handler = functools.partial(RevalidateHandler, directory=str(ROOT))
    with http.server.ThreadingHTTPServer(('127.0.0.1', args.port), handler) as httpd:
        print(f'Flight Deck on http://127.0.0.1:{args.port}/ (no-cache; /fresh/ for a browser with old copies)', flush=True)
        httpd.serve_forever()


if __name__ == '__main__':
    main()
