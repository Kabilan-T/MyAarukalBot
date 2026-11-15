#!/usr/bin/env python3
# -*- coding: utf-8 -*-

'''Training progress and evaluation page on http://localhost:8080. Never disturbs training: it reads the runs folder, and only writes the graphs saved with the button.
They go to runs/<name>/dashboard_snaps/<time>/. The evaluation buttons start record_runs.py, results go to evaluation/eval_data/.'''

import argparse
import base64
import binascii
import csv
import functools
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.path.join(HERE, "..", "runs")
EVAL_DATA_DIR = os.path.join(HERE, "..", "evaluation", "eval_data")
FAULT = re.compile(r"(coxa|femur|tibia)_[rl][fmr](\+(coxa|femur|tibia)_[rl][fmr])?")
CHECKPOINT = re.compile(r"ppo_(\d+)_steps\.zip")
CHECKPOINT_AGE = 10  # s, a newer one may still be being written
PORT = 8080
GRAPHS = ("reward", "balance_percent", "tilt_95", "drift", "touch_percent", "fastest_joint")  # as in index.html
WALK_GRAPHS = ("trajectory", "tilt", "position")  # from analysis.py
PNG_START = b"\x89PNG\r\n\x1a\n"
MAX_UPLOAD = 20_000_000  # bytes
NETWORKS = {"192.0.2.1": "other devices, same network:", "100.100.100.100": "other devices, Tailscale:   "}  # an address in each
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
        "reward_rules": config.get("reward_rules"),
        "baseline": read_json(os.path.join(folder, "baseline.json")),
        "columns": read_progress(progress_path),
    }


def save_snaps(runs_dir, name, images):
    '''images is {graph: base64 png}. Returns the new folder, or None if anything is not one of our graphs.'''
    if name not in list_runs(runs_dir) or not isinstance(images, dict) or not images or not set(images) <= set(GRAPHS):
        return None
    try:
        pictures = {graph: base64.b64decode(image, validate=True) for graph, image in images.items()}
    except (TypeError, ValueError, binascii.Error):
        return None
    if not all(picture.startswith(PNG_START) for picture in pictures.values()):
        return None
    folder = os.path.join(runs_dir, name, "dashboard_snaps", time.strftime("%Y-%m-%d_%H-%M-%S"))
    os.makedirs(folder, exist_ok=True)
    for graph, picture in pictures.items():
        with open(os.path.join(folder, f"{graph}.png"), "wb") as f:
            f.write(picture)
    return folder


def model_file(runs_dir, name):
    '''The run's model: the finished one, else the one saved when it was stopped, else the newest checkpoint. None if there is none yet.'''
    folder = os.path.join(runs_dir, name)
    for file in ("model.zip", "model_stopped.zip"):
        if os.path.exists(os.path.join(folder, file)):
            return os.path.join(folder, file)
    folder = os.path.join(folder, "checkpoints")
    found = [(int(match[1]), match[0]) for match in map(CHECKPOINT.fullmatch, os.listdir(folder) if os.path.isdir(folder) else []) if match]
    ready = [(steps, file) for steps, file in found if time.time() - os.path.getmtime(os.path.join(folder, file)) > CHECKPOINT_AGE]
    return os.path.join(folder, max(ready)[1]) if ready else None


def result_folders(name):
    '''{model: folder} of everything evaluated for this run, named as eval.py does: a checkpoint has its own folder.'''
    folders = {}
    for folder in os.listdir(EVAL_DATA_DIR) if os.path.isdir(EVAL_DATA_DIR) else []:
        match = re.fullmatch(re.escape(name) + r"(?:_(model_stopped|ppo_\d+_steps))?", folder)
        if match:
            folders[match[1] or "model"] = os.path.join(EVAL_DATA_DIR, folder)
    return folders


def result_files(folder):
    '''{"video" or graph: path} of what there is for one fault.'''
    files = {"video": os.path.join(folder, "walks.mp4"), **{graph: os.path.join(folder, "analysis", f"{graph}.pdf") for graph in WALK_GRAPHS}}
    return {name: path for name, path in files.items() if os.path.exists(path)}


@functools.lru_cache(maxsize=200)
def as_svg(path, changed):
    '''The graph as a picture for the page. changed makes a new one when the file is new.'''
    return subprocess.run(["pdftocairo", "-svg", path, "-"], check=True, capture_output=True).stdout


def describe_evaluation(runs_dir, name):
    '''The newest results of this run for each fault.'''
    results = {}
    for model, folder in result_folders(name).items():
        table = read_json(os.path.join(folder, "table.json"))  # from before record_runs.py
        for fault in {*filter(FAULT.fullmatch, os.listdir(folder)), *table.get("faults", {})}:
            made = {file: os.path.getmtime(path) for file, path in result_files(os.path.join(folder, fault)).items()}
            walks = read_json(os.path.join(folder, fault, "walks.json"))
            if not walks and fault in table.get("faults", {}):
                walks = {"healthy": table["healthy"], **table["faults"][fault]}
            newest = max(made.values(), default=0)
            if (made or walks) and newest >= results.get(fault, {}).get("newest", 0):
                results[fault] = {"model": model, "newest": newest, "made": made, "walks": walks}
    path = model_file(runs_dir, name)
    return {"model": os.path.splitext(os.path.basename(path))[0] if path else None, "results": results, "job": JOB.describe()}


class Job:
    '''The one evaluation that may run at a time.'''

    def __init__(self):
        self.lock = threading.Lock()
        self.process, self.about, self.stopped = None, None, False
        self.log = os.path.join(EVAL_DATA_DIR, "dashboard_job.log")

    def running(self):
        return self.process is not None and self.process.poll() is None

    def start(self, runs_dir, name, fault):
        '''fault None is all of them. Returns what went wrong, or None.'''
        with self.lock:
            if self.running():
                return "another evaluation is still running"
            path = model_file(runs_dir, name)
            if path is None:
                return "this run has no model yet"
            stem = os.path.splitext(os.path.basename(path))[0]
            out = os.path.join(EVAL_DATA_DIR, name if stem == "model" else f"{name}_{stem}")
            command = [sys.executable, "-u", os.path.join(HERE, "record_runs.py"), "--model", path, "--out", out]
            command += ["--fault", fault] if fault else ["--all"]
            os.makedirs(EVAL_DATA_DIR, exist_ok=True)
            with open(self.log, "w") as log:
                self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env={**os.environ, "OMP_NUM_THREADS": "1"})
            self.about, self.stopped = {"name": name, "model": stem, "fault": fault, "started": time.time()}, False
        return None

    def stop(self):
        with self.lock:
            if self.running():
                self.stopped = True
                self.process.terminate()

    def describe(self):
        if self.process is None:
            return None
        code = self.process.poll()
        state = "running" if code is None else "stopped" if self.stopped else "failed" if code else "done"
        with open(self.log, errors="replace") as f:
            lines = [line.strip() for line in f if line.strip()]
        return {**self.about, "state": state, "seconds": time.time() - self.about["started"], "text": lines[-1] if lines else "starting"}


JOB = Job()


def own_address(towards):
    '''This computer's address on the network that leads there. Nothing is sent.'''
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect((towards, 9))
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
            elif url.path in ("/api/evaluation", "/api/result"):
                query = {key: values[0] for key, values in parse_qs(url.query).items()}
                name = query.get("name", "")
                if name not in list_runs(runs_dir):
                    self._reply(404, "text/plain", b"no such run")
                elif url.path == "/api/evaluation":
                    self._json(describe_evaluation(runs_dir, name))
                else:
                    self._result(result_folders(name).get(query.get("model")), query.get("fault", ""), query.get("file"))
            else:
                self._reply(404, "text/plain", b"not found")

        def do_POST(self):
            size = int(self.headers.get("Content-Length") or 0)
            is_json = self.headers.get("Content-Type") == "application/json"  # other websites cannot send this
            if self.path not in ("/api/snaps", "/api/evaluate", "/api/stop") or not is_json or not 0 < size <= MAX_UPLOAD:
                self._reply(400, "text/plain", b"not accepted")
                return
            if self.path != "/api/snaps":
                self._evaluate(self.rfile.read(size))
                return
            try:
                sent = json.loads(self.rfile.read(size))
                folder = save_snaps(runs_dir, sent["name"], sent["images"])
            except (KeyError, TypeError, ValueError):
                folder = None
            if folder is None:
                self._reply(400, "text/plain", b"not accepted")
            else:
                self._json({"folder": os.path.relpath(folder, os.path.dirname(runs_dir))})

        def _evaluate(self, body):
            if self.path == "/api/stop":
                JOB.stop()
                self._json({"problem": None})
                return
            try:
                sent = json.loads(body)
                name, fault = sent["name"], sent["fault"]
                known = name in list_runs(runs_dir) and (fault is None or FAULT.fullmatch(fault))
            except (KeyError, TypeError, ValueError):
                known = False
            if known:
                self._json({"problem": JOB.start(runs_dir, name, fault)})
            else:
                self._reply(400, "text/plain", b"not accepted")

        def _result(self, folder, fault, file):
            files = result_files(os.path.join(folder, fault)) if folder and FAULT.fullmatch(fault) else {}
            if file not in files:
                self._reply(404, "text/plain", b"no such result")
            elif file == "video":
                self._video(files[file])
            else:
                self._reply(200, "image/svg+xml", as_svg(files[file], os.path.getmtime(files[file])))

        def _video(self, path):
            '''Phones ask for the video in pieces.'''
            with open(path, "rb") as f:
                video = f.read()
            piece = re.fullmatch(r"bytes=(\d+)-(\d*)", self.headers.get("Range") or "")
            first = int(piece[1]) if piece else 0
            last = min(int(piece[2]) if piece and piece[2] else len(video), len(video) - 1)
            try:
                if first > last:
                    self._reply(416, "text/plain", b"", {"Content-Range": f"bytes */{len(video)}"})
                elif piece:
                    self._reply(206, "video/mp4", video[first:last + 1], {"Accept-Ranges": "bytes", "Content-Range": f"bytes {first}-{last}/{len(video)}"})
                else:
                    self._reply(200, "video/mp4", video, {"Accept-Ranges": "bytes"})
            except (BrokenPipeError, ConnectionResetError):
                pass  # the browser has enough

        def _json(self, value):
            self._reply(200, "application/json", json.dumps(value).encode())

        def _reply(self, status, kind, body, more={}):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for name, value in more.items():
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-dir", default=RUNS_DIR)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--local", action="store_true", help="only this computer, not other devices on the same network")
    args = parser.parse_args()

    os.nice(10)  # training always goes first
    handler = make_handler(os.path.abspath(args.runs_dir))
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler)
    print(f"on this computer:            http://localhost:{args.port}")
    if not args.local:
        used = set()
        for towards, label in NETWORKS.items():
            try:
                address = own_address(towards)
                if address in used:  # Tailscale is off
                    continue
                other_server = ThreadingHTTPServer((address, args.port), handler)
            except OSError:
                print(f"{label} not found")
                continue
            used.add(address)
            threading.Thread(target=other_server.serve_forever, daemon=True).start()
            print(f"{label} http://{address}:{args.port}")
    print("Ctrl+C stops this page only, never the training")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
