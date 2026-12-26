#!/usr/bin/env python3
"""Serve the tic-tac-toe robot's page on a desktop with a host build of the web API (no board needed).

Usage: python3 firmware/host-tests/serve_page.py [port] [build dir]
Builds host-tests/api_server.cpp with g++ into the build dir (default ./build), then serves http://127.0.0.1:<port>/
(default 8080). The page is taken from ttt/web_page.h; every /api/... request goes to the same robot logic that runs
on the board. Nothing moves: the robot only exists in memory. Copyright (c) 2026 Hawkridge, MIT licence.
"""
import os
import re
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "ttt")
POSTS = ("/api/hello", "/api/stop", "/api/move", "/api/new", "/api/first", "/api/park", "/api/grid", "/api/square",
         "/api/centre", "/api/set", "/api/us", "/api/pen", "/api/jog", "/api/cal/start", "/api/cal/goto",
         "/api/cal/capture", "/api/cal/fit", "/api/cal/save", "/api/cal/end", "/api/cal/reset",
         "/host/rail", "/host/speed")


def build(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    exe = os.path.join(out_dir, "api_server")
    subprocess.run(["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-O1", "-I" + SRC, "-o", exe,
                    os.path.join(HERE, "api_server.cpp")], check=True)
    return exe


def page():
    text = open(os.path.join(SRC, "web_page.h"), encoding="utf-8").read()
    return re.search(r'R"HTML\((.*)\)HTML"', text, re.S).group(1).encode("utf-8")


class Api:
    def __init__(self, exe):
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.lock = threading.Lock()

    def call(self, path, query):
        with self.lock:
            self.p.stdin.write("%s\t%s\n" % (path, query.replace("\n", " ").replace("\t", " ")))
            self.p.stdin.flush()
            return self.p.stdout.readline().strip()


def make_handler(api, html):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, ctype, data):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def route(self, method):
            u = urlsplit(self.path)
            n = int(self.headers.get("Content-Length") or 0)
            if n:
                self.rfile.read(n)
            if method == "GET" and u.path == "/":
                return self.reply(200, "text/html", html)
            if (method == "GET" and u.path == "/api/state") or (method == "POST" and u.path in POSTS):
                return self.reply(200, "application/json", api.call(u.path, u.query).encode())
            return self.reply(404, "text/plain", b"not found")

        def do_GET(self):
            self.route("GET")

        def do_POST(self):
            self.route("POST")

    return H


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "build")
    api = Api(build(out))
    srv = ThreadingHTTPServer(("127.0.0.1", port), make_handler(api, page()))
    print("page at http://127.0.0.1:%d/ (Ctrl+C to stop)" % port, flush=True)
    try:
        srv.serve_forever()
    finally:
        api.p.kill()


if __name__ == "__main__":
    main()
