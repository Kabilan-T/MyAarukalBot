#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Training progress page on http://localhost:8080. Only reads files from the runs folder, so it can never disturb training.'''

import argparse
import csv
import json
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.path.join(HERE, "..", "..", "runs")
PORT = 8080
MAX_POINTS = 400  # per graph; longer runs are thinned out


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def read_progress(path):
    '''Columns of progress.csv. A half-written last line is skipped, so reading while training writes is fine.'''
    try:
        with open(path, newline="") as f:
            rows = list(csv.reader(f))
    except OSError:
        return {}
    if len(rows) < 2:
        return {}
    header, body = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    stride = max(1, -(-len(body) // MAX_POINTS))
    kept = body[::stride]
    if body and kept[-1] is not body[-1]:
        kept.append(body[-1])
    columns = {}
    for i, name in enumerate(header):
        values = []
        for row in kept:
            try:
                values.append(float(row[i]))
            except ValueError:
                values.append(None)
        columns[name] = values
    return columns


def is_training(pid):
    try:
        with open(f"/proc/{int(pid)}/cmdline", "rb") as f:
            return b"train" in f.read()
    except (OSError, TypeError, ValueError):
        return False


def list_runs(runs_dir):
    '''Run names, newest first.'''
    found = []
    for name in os.listdir(runs_dir) if os.path.isdir(runs_dir) else []:
        folder = os.path.join(runs_dir, name)
        if os.path.exists(os.path.join(folder, "config.json")) or os.path.exists(os.path.join(folder, "progress.csv")):
            found.append((os.path.getmtime(folder), name))
    return [name for _, name in sorted(found, reverse=True)]


def describe_run(runs_dir, name):
    folder = os.path.join(runs_dir, name)
    config = read_json(os.path.join(folder, "config.json"))
    progress_path = os.path.join(folder, "progress.csv")
    if is_training(config.get("pid")):
        state = "running"
    elif os.path.exists(os.path.join(folder, "model.zip")):
        state = "finished"
    else:
        state = "stopped"
    updated = time.time() - os.path.getmtime(progress_path) if os.path.exists(progress_path) else None
    return {
        "name": name,
        "state": state,
        "total_steps": config.get("total_steps"),
        "seconds_since_update": updated,
        "baseline": read_json(os.path.join(folder, "baseline.json")),
        "columns": read_progress(progress_path),
    }


def lan_address():
    '''This computer's address on the local network. Nothing is sent.'''
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(("192.0.2.1", 9))
        return s.getsockname()[0]


def make_handler(runs_dir):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/":
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    self._reply(200, "text/html; charset=utf-8", f.read())
            elif url.path == "/api/runs":
                self._json(list_runs(runs_dir))
            elif url.path == "/api/run":
                name = parse_qs(url.query).get("name", [""])[0]
                if name in list_runs(runs_dir):
                    self._json(describe_run(runs_dir, name))
                else:
                    self._reply(404, "text/plain", b"no such run")
            else:
                self._reply(404, "text/plain", b"not found")

        def _json(self, value):
            self._reply(200, "application/json", json.dumps(value).encode())

        def _reply(self, status, kind, body):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-dir", default=RUNS_DIR)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--lan", action="store_true", help="also reachable from other devices on the same network")
    args = parser.parse_args()

    os.nice(10)  # training always goes first
    handler = make_handler(os.path.abspath(args.runs_dir))
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler)
    if args.lan:
        address = lan_address()
        lan_server = ThreadingHTTPServer((address, args.port), handler)
        threading.Thread(target=lan_server.serve_forever, daemon=True).start()
        print(f"on your phone, same Wi-Fi: http://{address}:{args.port}")
    print(f"training progress: http://localhost:{args.port}  (Ctrl+C stops this page only, never the training)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
