"""Capturador do VLS-H5 com interface no navegador.

    uv run capture.py                        # porta COM3, sessão nova
    uv run capture.py -p COM5
    uv run capture.py -o capturas/sessao_X.csv   # continua uma sessão

Abre http://localhost:8765 no navegador. Feche com o botão "Encerrar"
na página ou com Ctrl+C no terminal.
"""

import argparse
import csv
import json
import os
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import serial

import reconstruct
from lidar import VLSH5

HERE = Path(__file__).parent
RANGE_M = 5.0
BIN = 0.5
NBINS = int(360 / BIN)
FIELDS = ["captura", "trilho_m", "angulo_graus", "distancia_m", "intensidade"]


def median_by_bin(a, d, it):
    """Mediana por fatia de 0,5°; descarta fatias com menos de 2 leituras."""
    ok = (d > 0) & (d <= RANGE_M * 1000)
    a, d, it = a[ok], d[ok], it[ok]
    if len(a) == 0:
        return np.zeros((0, 3))
    bins = (a / BIN).astype(int)
    order = np.argsort(bins, kind="stable")
    rows = [(np.median(a[g]), np.median(d[g]) / 1000, np.median(it[g]))
            for g in np.split(order, np.flatnonzero(np.diff(bins[order])) + 1) if len(g) >= 2]
    return np.array(rows).reshape(-1, 3)


class Capturer:
    def __init__(self, port, out):
        self.port, self.out = port, out
        self.lock = threading.Lock()
        self.live = np.zeros((NBINS, 4))          # ângulo, distância mm, intensidade, instante
        self.live[:, 3] = -1e9
        self.rate = 0.0
        self.errors = 0
        self.connected = False
        self.error = None
        self.capture = None
        self.captures = {}                        # id -> {cm, time, pts (ângulo, dist m, intens)}
        self.message = None
        self.msg_seq = 0
        self.last_id = None
        self.running = True
        self._load()

    # ---------- arquivo da sessão ----------
    def _load(self):
        os.makedirs(os.path.dirname(self.out) or ".", exist_ok=True)
        if not os.path.exists(self.out):
            self._rewrite()
            return
        rows = {}
        with open(self.out, newline="") as f:
            for r in csv.DictReader(f):
                c = int(r["captura"])
                rows.setdefault(c, {"cm": float(r["trilho_m"]) * 100, "pts": []})["pts"].append(
                    (float(r["angulo_graus"]), float(r["distancia_m"]), float(r["intensidade"])))
        for c, v in rows.items():
            self.captures[c] = {"cm": v["cm"], "time": "anterior", "pts": np.array(v["pts"])}

    def _rows(self, cid):
        c = self.captures[cid]
        return [[cid, f"{c['cm'] / 100:.4f}", f"{a:.3f}", f"{d:.4f}", f"{i:.0f}"] for a, d, i in c["pts"]]

    def _rewrite(self):
        with open(self.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(FIELDS)
            for cid in sorted(self.captures):
                w.writerows(self._rows(cid))

    def _say(self, kind, text):
        self.message = {"kind": kind, "text": text}
        self.msg_seq += 1

    # ---------- leitura do LiDAR (thread) ----------
    def run(self):
        try:
            lidar = VLSH5(self.port)
            lidar.start()
        except serial.SerialException as e:
            self.error = f"Não consegui abrir {self.port}: {e}"
            return
        self.connected = True
        last, last_points = time.monotonic(), 0
        try:
            while self.running:
                a, d, it = lidar.read()
                now = time.monotonic()
                with self.lock:
                    ok = d > 0
                    idx = (a[ok] / BIN).astype(int) % NBINS
                    self.live[idx] = np.column_stack((a[ok], d[ok], it[ok], np.full(idx.size, now)))
                    if self.capture is not None:
                        self.capture["buf"].append(np.column_stack((a, d, it)))
                        if now >= self.capture["until"]:
                            self._finish()
                    if now - last >= 1:
                        self.rate = (lidar.points - last_points) / (now - last)
                        self.errors = lidar.errors
                        last, last_points = now, lidar.points
                time.sleep(0.01)
        except serial.SerialException as e:
            self.error = f"Conexão perdida: {e}"
        finally:
            self.connected = False
            try:
                lidar.stop()
            except Exception:
                pass

    def _finish(self):
        c, self.capture = self.capture, None
        data = np.vstack(c["buf"]) if c["buf"] else np.zeros((0, 3))
        pts = median_by_bin(data[:, 0], data[:, 1], data[:, 2])
        cid = max(self.captures) + 1 if self.captures else 0
        self.captures[cid] = {"cm": c["cm"], "time": datetime.now().strftime("%H:%M:%S"), "pts": pts}
        with open(self.out, "a", newline="") as f:
            csv.writer(f).writerows(self._rows(cid))
        self.last_id = cid
        if len(pts) < 100:
            self._say("warn", f"Captura {cid} em {c['cm']:g} cm com poucos pontos ({len(pts)})")
        else:
            self._say("ok", f"Captura {cid} salva em {c['cm']:g} cm ({len(pts)} pontos)")

    # ---------- ações da página ----------
    def start_capture(self, cm, seconds):
        with self.lock:
            if self.capture is not None or not self.connected:
                return False
            now = time.monotonic()
            self.capture = {"cm": cm, "start": now, "until": now + seconds, "buf": []}
            return True

    def delete(self, cid):
        with self.lock:
            if self.captures.pop(cid, None) is not None:
                self._rewrite()
                self._say("info", f"Captura {cid} apagada")

    def state(self):
        with self.lock:
            now = time.monotonic()
            m = (now - self.live[:, 3] < 0.5) & (self.live[:, 1] <= RANGE_M * 1000)
            live = self.live[m]
            prog = None
            if self.capture is not None:
                c = self.capture
                prog = min(1.0, (now - c["start"]) / (c["until"] - c["start"]))
            return {
                "connected": self.connected, "error": self.error, "port": self.port,
                "session": self.out, "rate": round(self.rate), "errors": self.errors,
                "live": {"a": np.round(live[:, 0], 2).tolist(),
                         "d": np.round(live[:, 1]).astype(int).tolist(),
                         "i": live[:, 2].astype(int).tolist()},
                "capturing": prog, "last_id": self.last_id,
                "message": self.message, "msg_seq": self.msg_seq,
                "captures": [{"id": k, "cm": v["cm"], "n": len(v["pts"]), "time": v["time"]}
                             for k, v in sorted(self.captures.items(), key=lambda kv: (kv[1]["cm"], kv[0]))],
            }

    def points(self, cid):
        with self.lock:
            c = self.captures.get(cid)
            return {"a": c["pts"][:, 0].round(2).tolist(), "d": c["pts"][:, 1].round(4).tolist()} if c else None


def make_handler(cap, server_ref):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body, ctype="application/json", code=200):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self._send((HERE / "capturador.html").read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/favicon.ico":
                self._send(b"", "image/x-icon", 204)
            elif self.path == "/api/state":
                self._send(cap.state())
            elif self.path.startswith("/api/points?id="):
                self._send(cap.points(int(self.path.split("=", 1)[1])))
            else:
                self._send({"error": "não encontrado"}, code=404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            if self.path == "/api/capture":
                self._send({"ok": cap.start_capture(float(body["cm"]), float(body.get("seconds", 1.5)))})
            elif self.path == "/api/delete":
                cap.delete(int(body["id"]))
                self._send({"ok": True})
            elif self.path == "/api/reconstruct":
                try:
                    html = reconstruct.build(cap.out)
                    webbrowser.open(Path(html).resolve().as_uri())
                    self._send({"ok": True})
                except (SystemExit, Exception) as e:
                    self._send({"ok": False, "error": str(e)})
            elif self.path == "/api/quit":
                self._send({"ok": True})
                cap.running = False
                threading.Thread(target=server_ref[0].shutdown, daemon=True).start()
            else:
                self._send({"error": "não encontrado"}, code=404)

    return Handler


def main():
    p = argparse.ArgumentParser(description="Capturador do VLS-H5 (interface no navegador)")
    p.add_argument("-p", "--port", default="COM3", help="porta do adaptador (padrão: COM3)")
    p.add_argument("-o", "--out", help="CSV para continuar uma sessão anterior")
    p.add_argument("--web-port", type=int, default=8765, help="porta da página (padrão: 8765)")
    args = p.parse_args()

    out = args.out or os.path.join("capturas", datetime.now().strftime("sessao_%Y%m%d_%H%M%S.csv"))
    cap = Capturer(args.port, out)
    reader = threading.Thread(target=cap.run, daemon=True)
    reader.start()

    server_ref = [None]
    server = ThreadingHTTPServer(("127.0.0.1", args.web_port), make_handler(cap, server_ref))
    server_ref[0] = server
    url = f"http://localhost:{args.web_port}"
    print(f"Sessão: {out}")
    print(f"Interface: {url}  (Ctrl+C para sair)")
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        cap.running = False
        reader.join(timeout=2)
        server.server_close()
        print(f"{len(cap.captures)} capturas em {out}")


if __name__ == "__main__":
    main()
