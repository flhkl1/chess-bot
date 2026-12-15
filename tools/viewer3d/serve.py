#!/usr/bin/env python3
"""Local static server for web/ with a deep listen backlog (python -m http.server drops bursts of parallel requests).  python3 serve.py [port] [dir]  (default dir: web/)"""
import functools, http.server, os, sys
class S(http.server.ThreadingHTTPServer):
    request_queue_size = 256
    daemon_threads = True
port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
h = functools.partial(http.server.SimpleHTTPRequestHandler, directory=sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "web"))
print(f"http://127.0.0.1:{port}/"); S(("127.0.0.1", port), h).serve_forever()
