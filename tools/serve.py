#!/usr/bin/env python3
"""Serve the films in a folder to examples/film_over_wifi.   tools/serve.py [folder] [port]

Like python -m http.server, plus range requests, which seeking needs. For your own network only."""
import functools, http.server, os, re, sys


class Handler(http.server.SimpleHTTPRequestHandler):
    def send_head(self):
        path = self.translate_path(self.path)
        match = re.fullmatch(r"bytes=(\d+)-(\d*)", self.headers.get("Range", ""))
        if not match or not os.path.isfile(path):
            return super().send_head()
        size = os.path.getsize(path)
        start, end = int(match[1]), min(int(match[2] or size - 1), size - 1)
        if start > end:
            self.send_error(416)
            return None
        file = open(path, "rb")
        file.seek(start)
        self.left = end - start + 1
        self.send_response(206)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.send_header("Content-Length", str(self.left))
        self.end_headers()
        return file

    def copyfile(self, source, outputfile):
        left = getattr(self, "left", None)
        try:
            while data := source.read(65536 if left is None else min(65536, left)):
                outputfile.write(data)
                left = None if left is None else left - len(data)
        except (BrokenPipeError, ConnectionResetError):
            pass  # the player went to another place in the film


folder = sys.argv[1] if len(sys.argv) > 1 else "."
port = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
http.server.ThreadingHTTPServer(("", port), functools.partial(Handler, directory=folder)).serve_forever()
