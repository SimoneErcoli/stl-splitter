#!/usr/bin/env python3
"""
Interfaccia grafica di STL Splitter: un piccolo server locale (solo 127.0.0.1)
che serve una pagina web con anteprima 3D e usa il motore di stl_splitter.py.

Avvio:  .venv/bin/python gui.py     (si apre il browser da solo)
"""
from __future__ import annotations

import io
import json
import mimetypes
import socket
import subprocess
import sys
import threading
import time
import webbrowser
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs, unquote

import numpy as np

import stl_splitter as core

ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "web"
OUTPUT = ROOT / "output"
LOCK = threading.Lock()
STATE: dict = {}          # modello caricato: name, mesh, man, stl_bytes, last_out


def model_info() -> dict:
    mesh = STATE["mesh"]
    bmin, bmax = mesh.bounds
    return {
        "name": STATE["name"],
        "bounds": [bmin.tolist(), bmax.tolist()],
        "extent": (bmax - bmin).tolist(),
        "volume_cm3": round(STATE["man"].volume() / 1000, 2),
        "triangles": int(len(mesh.faces)),
    }


def settings_from(d: dict) -> core.Settings:
    ppf = d.get("pins_per_face")
    return core.Settings(
        mode=d.get("mode", "separate"),
        pin_d=float(d.get("pin_d", 5)),
        pin_len=float(d.get("pin_len", 12)),
        clearance=float(d.get("clearance", 0.15)),
        wall=float(d.get("wall", 1.6)),
        max_pins=int(d.get("max_pins", 4)),
        pins_per_face=int(ppf) if ppf not in (None, "", 0, "0") else None,
        area_per_pin=float(d.get("area_per_pin", 1500)),
    )


def safe_join(base: Path, rel: str) -> Path | None:
    p = (base / unquote(rel)).resolve()
    return p if p.is_file() and base.resolve() in p.parents else None


class Handler(BaseHTTPRequestHandler):
    server_version = "STLSplitter/1.0"

    def log_message(self, fmt, *args):  # log sintetico
        if "/api/" in self.path:
            sys.stderr.write(f"[{time.strftime('%H:%M:%S')}] {self.command} {self.path.split('?')[0]}\n")

    # -- helpers ----------------------------------------------------------
    def send_json(self, obj, status=200):
        body = json.dumps(obj, ensure_ascii=False, default=str).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_bytes(self, data: bytes, ctype: str, filename: str | None = None):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        if filename:
            from urllib.parse import quote
            ascii_name = filename.encode("ascii", "replace").decode().replace("?", "_").replace('"', "")
            self.send_header("Content-Disposition",
                             f"attachment; filename=\"{ascii_name}\"; filename*=UTF-8''{quote(filename)}")
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, path: Path, download=False):
        ctype = mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        if path.suffix == ".js":
            ctype = "text/javascript"
        self.send_bytes(path.read_bytes(), ctype, path.name if download else None)

    def read_body(self) -> bytes:
        n = int(self.headers.get("Content-Length", 0))
        return self.rfile.read(n) if n else b""

    def error(self, msg, status=400):
        self.send_json({"error": msg}, status)

    # -- GET ----------------------------------------------------------------
    def do_GET(self):
        url = urlparse(self.path)
        path, q = url.path, parse_qs(url.query)
        if path in ("/", "/index.html"):
            return self.send_file(STATIC / "index.html")
        if path.startswith("/static/"):
            f = safe_join(STATIC, path[len("/static/"):])
            return self.send_file(f) if f else self.error("non trovato", 404)
        if path == "/api/model.stl":
            if "stl_bytes" not in STATE:
                return self.error("nessun modello caricato", 404)
            return self.send_bytes(STATE["stl_bytes"], "model/stl")
        if path == "/api/model":
            return self.send_json(model_info() if "mesh" in STATE else {})
        if path.startswith("/out/"):
            f = safe_join(OUTPUT, path[len("/out/"):])
            if not f:
                return self.error("non trovato", 404)
            return self.send_file(f, download="dl" in q)
        if path == "/api/zip":
            out = STATE.get("last_out")
            if not out:
                return self.error("nessun risultato", 404)
            buf = io.BytesIO()
            with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
                for f in sorted(Path(out).iterdir()):
                    if f.is_file() and not f.name.startswith("."):
                        z.write(f, f.name)
            return self.send_bytes(buf.getvalue(), "application/zip", Path(out).name + ".zip")
        return self.error("non trovato", 404)

    # -- POST ---------------------------------------------------------------
    def do_POST(self):
        url = urlparse(self.path)
        try:
            if url.path == "/api/load":
                return self.api_load(parse_qs(url.query))
            data = json.loads(self.read_body() or b"{}")
            if url.path == "/api/autocuts":
                return self.api_autocuts(data)
            if url.path == "/api/split":
                return self.api_split(data)
            if url.path == "/api/reveal":
                out = STATE.get("last_out")
                if out:
                    opener = "open" if sys.platform == "darwin" else ("explorer" if sys.platform == "win32" else "xdg-open")
                    subprocess.Popen([opener, out])
                return self.send_json({"ok": bool(out)})
            return self.error("non trovato", 404)
        except core.MeshError as e:
            return self.error(str(e))
        except Exception as e:  # noqa: BLE001 - mostriamo l'errore nella GUI
            import traceback
            traceback.print_exc()
            return self.error(f"{type(e).__name__}: {e}", 500)

    def api_load(self, q):
        name = Path(q.get("name", ["modello.stl"])[0]).name
        ext = Path(name).suffix.lower().lstrip(".") or "stl"
        data = self.read_body()
        if not data:
            return self.error("file vuoto")
        with LOCK:
            mesh, man = core.load_mesh(data=data, file_type=ext)
            STATE.clear()
            STATE.update(name=name, mesh=mesh, man=man, stl_bytes=mesh.export(file_type="stl"))
        return self.send_json(model_info())

    def api_autocuts(self, d):
        if "mesh" not in STATE:
            return self.error("carica prima un modello")
        bmin, bmax = STATE["mesh"].bounds
        cuts = core.bed_cuts(bmin, bmax, d["bed"], float(d.get("margin", 5)), settings_from(d.get("settings", {})))
        return self.send_json({"cuts": [{"axis": "xyz"[ax], "pos": round(c, 2)} for ax, c in cuts]})

    def api_split(self, d):
        if "mesh" not in STATE:
            return self.error("carica prima un modello")
        planes = []
        for i, c in enumerate(d.get("cuts", [])):
            n = np.asarray(c["normal"], dtype=float)
            if np.linalg.norm(n) == 0:
                continue
            n = n / np.linalg.norm(n)
            p = np.asarray(c["point"], dtype=float)
            pl = core.CutPlane(n, float(n @ p), c.get("label") or f"taglio {i + 1}")
            box = c.get("bounded")
            if box:
                bmin, bmax = STATE["mesh"].bounds
                diag = float(np.linalg.norm(bmax - bmin))
                depth = float(box.get("depth") or 0) or diag * 2      # 0 = fino in fondo al modello
                pl.bounded, pl.center, pl.u = True, p, np.asarray(box["u"], dtype=float)
                pl.w, pl.h, pl.depth = float(box["w"]), float(box["h"]), depth
                side = float(box.get("side", 0) or 0)
                pl.side = 0 if side == 0 else (1 if side > 0 else -1)
                pl.mode = "box" if box.get("mode") == "box" else "piece"
                if pl.w <= 0 or pl.h <= 0:
                    return self.error(f"{pl.label}: larghezza e altezza del riquadro devono essere > 0")
            planes.append(pl)
        if not planes:
            return self.error("aggiungi almeno un taglio")
        s = settings_from(d.get("settings", {}))
        stem = Path(STATE["name"]).stem
        out = OUTPUT / f"{stem}_parti"
        t0 = time.time()
        with LOCK:
            report = core.process(STATE["man"], STATE["mesh"].bounds, planes, s, out,
                                  orient=bool(d.get("orient")), bed=d.get("bed"),
                                  input_name=STATE["name"], preview_glb=out / ".anteprima.glb")
            STATE["last_out"] = str(out)
        rel = out.relative_to(OUTPUT).as_posix()
        report["base_url"] = f"/out/{rel}/"
        report["preview_url"] = f"/out/{rel}/.anteprima.glb?t={int(time.time() * 1000)}"
        report["elapsed_s"] = round(time.time() - t0, 1)
        report["files"] = sorted(f.name for f in out.iterdir() if f.is_file() and not f.name.startswith("."))
        return self.send_json(report)


def free_port(preferred=8780) -> int:
    for port in [preferred] + list(range(preferred + 1, preferred + 50)):
        with socket.socket() as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    raise RuntimeError("nessuna porta libera")


def main():
    OUTPUT.mkdir(exist_ok=True)
    port = free_port()
    httpd = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://127.0.0.1:{port}/"
    print(f"STL Splitter in esecuzione su {url}   (Ctrl+C per chiudere)")
    if "--no-browser" not in sys.argv:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nChiuso.")


if __name__ == "__main__":
    main()
