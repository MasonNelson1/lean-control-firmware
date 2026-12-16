"""Offline guided reach tuning and Web Serial capture for paired HC-06 without a macOS cu port."""
import datetime as dt
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingTCPServer
from threading import Lock
from pathlib import Path
import json
import secrets
import subprocess

from chair_tap import HEADER, LOG_DIR

PAGE = Path(__file__).with_name("session.html").read_text(encoding="utf-8")


VIEWER = Path(__file__).resolve().parents[1] / "debugViewer"
# Share the tested wire decoder and mixed text/binary receiver with the full viewer.
bluetooth = (VIEWER / "bluetooth.js").read_text(encoding="utf8")
receiver = bluetooth[bluetooth.index("class BluetoothReceiver"):bluetooth.index("let bluetoothPort")]
PAGE = PAGE.replace("/*WIRE*/", (VIEWER / "config-protocol.js").read_text(encoding="utf8") + receiver)
PAGE = PAGE.replace("/*BASELINE*/", Path(__file__).with_name("baseline.js").read_text(encoding="utf8"))
PAGE = PAGE.replace("/*REVIEW*/", Path(__file__).with_name("ride-review.js").read_text(encoding="utf8"))
PAGE = PAGE.replace("/*TUNE*/", Path(__file__).with_name("session-tune.js").read_text(encoding="utf8"))


class LocalServer(ThreadingTCPServer):
    daemon_threads = True

    def __init__(self):
        super().__init__(("127.0.0.1", 0), Capture)
        self.host = f"127.0.0.1:{self.server_address[1]}"
        self.token = secrets.token_hex(24)
        self.lock = Lock()


class Capture(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != "/" or self.headers.get("Host") != self.server.host:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(PAGE.replace("TOKEN", self.server.token).replace("SESSIONFILE", self.server.notes.name.split("/")[-1]).encode())

    def do_POST(self):
        if (self.path not in ("/capture", "/marker") or self.headers.get("Origin") != "http://" + self.server.host
                or self.headers.get("X-Lean") != self.server.token):
            return self.send_error(403)
        size = self.headers.get("Content-Length", "")
        if not size.isdecimal() or not 0 < int(size) <= 262144:
            return self.send_error(400)
        if self.path == "/marker":
            try:
                marker = json.loads(self.rfile.read(int(size)))
                if not isinstance(marker, dict):
                    raise ValueError
            except ValueError:
                return self.send_error(400)
            with self.server.lock:
                marker["time"] = dt.datetime.now().isoformat(timespec="milliseconds")
                self.server.notes.write(json.dumps(marker, ensure_ascii=False) + "\n")
                self.server.notes.flush()
                if "report" in marker or "baseline" in marker:
                    with Path(self.server.notes.name).with_suffix(".txt").open("a", encoding="utf8") as report:
                        entry = marker.get("report")
                        if entry is None:
                            entry = "Seat check · " + json.dumps(marker["baseline"], ensure_ascii=False)
                        report.write(str(entry) + "\n")
            self.send_response(200)
            self.end_headers()
            self.wfile.write(marker["time"].split("T")[1].encode())
            return
        rows = []
        for raw in self.rfile.read(int(size)).splitlines():
            line = raw.split(b"\0")[-1].decode("ascii", "replace").strip()
            # Calibration failures and profile errors are plain text without DBG.
            if line and line.isprintable() and not line.startswith("BTL "):
                rows.append(dt.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "," + line + "\n")
        with self.server.lock:
            if rows and hasattr(self.server, "current") and self.server.current is None:
                self.server.current = (Path(LOG_DIR) / "current.csv").open("w")
                self.server.current.write(HEADER + "\n")
                self.server.logs += (self.server.current,)
            for log in self.server.logs:
                log.writelines(rows)
                log.flush()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(str(len(rows)).encode())


def main():
    folder = Path(LOG_DIR)
    folder.mkdir(exist_ok=True, parents=True)
    path = folder / dt.datetime.now().strftime("%Y-%m-%d-%H%M%S-chrome.csv")
    with LocalServer() as server, path.open("x") as log, path.with_suffix(".jsonl").open("x", encoding="utf8") as notes:
        path.with_suffix(".txt").write_text(
            f"LEAN session · {path.stem}\nTelemetry · {path.name}\n"
            "Reach order in inches · forward / reverse / left / right\n"
            "Only confirmed changes are marked verified. Rider scores are subjective.\n\n",
            encoding="utf8")
        server.notes = notes
        server.current = None
        server.logs = (log,)
        for stream in server.logs:
            stream.write(HEADER + "\n")
            stream.flush()
        print("Recording to", path, flush=True)
        subprocess.run(["open", "-a", "Google Chrome", "http://" + server.host], check=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("Saved", path, notes.name)
        finally:
            if server.current:
                server.current.close()


if __name__ == "__main__":
    main()
