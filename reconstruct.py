"""Monta a nuvem 3D a partir das capturas e abre o visualizador no navegador.

    uv run reconstruct.py                          # usa a sessão mais recente
    uv run reconstruct.py capturas/sessao_X.csv

O plano do LiDAR deve estar perpendicular ao trilho:
X, Y = plano do LiDAR (0° no eixo X) e Z = posição no trilho.
Gera também um .ply (abre no CloudCompare ou no MeshLab).
"""

import argparse
import base64
import glob
import json
import os
import webbrowser
from datetime import datetime
from pathlib import Path

import numpy as np
from matplotlib import colormaps

TEMPLATE = Path(__file__).with_name("visualizador.html")


def turbo(t):
    return (colormaps["turbo"](np.clip(t, 0, 1))[:, :3] * 255).astype(np.uint8)


def write_ply(path, xyz, dist, intensity):
    rgb = turbo(intensity / 255)
    rec = np.empty(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                    ("red", "u1"), ("green", "u1"), ("blue", "u1"),
                                    ("intensity", "<f4"), ("distance", "<f4")])
    rec["x"], rec["y"], rec["z"] = xyz.T
    rec["red"], rec["green"], rec["blue"] = rgb.T
    rec["intensity"], rec["distance"] = intensity, dist
    header = ("ply\nformat binary_little_endian 1.0\n"
              f"element vertex {len(rec)}\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\n"
              "property float intensity\nproperty float distance\nend_header\n")
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(rec.tobytes())


def build(path):
    """Gera o .html (visualizador) e o .ply da sessão. Devolve o caminho do .html."""
    data = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if data.size == 0:
        raise SystemExit(f"{path} ainda não tem capturas.")

    caps = data["captura"].astype(int)
    rail = data["trilho_m"]
    dist = data["distancia_m"]
    inten = data["intensidade"]
    th = np.radians(data["angulo_graus"])
    x, y = dist * np.cos(th), dist * np.sin(th)

    # fatias ordenadas pela posição no trilho
    ids = np.unique(caps)
    rail_of = {c: float(rail[caps == c][0]) for c in ids}
    order = sorted(ids, key=lambda c: (rail_of[c], c))
    index = {c: i for i, c in enumerate(order)}
    slice_idx = np.array([index[c] for c in caps], dtype=np.float32)
    counts = np.bincount(slice_idx.astype(int), minlength=len(order))

    xyz = np.column_stack((x, y, rail)).astype(np.float32)
    packed = np.column_stack((xyz, dist, inten, slice_idx)).astype("<f4")

    meta = {
        "slices": [{"cm": round(rail_of[c] * 100, 3), "n": int(counts[i])} for i, c in enumerate(order)],
        "bbox": [xyz.min(axis=0).tolist(), xyz.max(axis=0).tolist()],
        "rail": [float(rail.min()), float(rail.max())],
        "dmax": float(np.ceil(dist.max() * 10) / 10),
    }

    base = os.path.splitext(path)[0]
    write_ply(base + ".ply", xyz, dist.astype(np.float32), inten.astype(np.float32))

    html = (TEMPLATE.read_text(encoding="utf-8")
            .replace("__TITLE__", os.path.basename(base))
            .replace("__META__", json.dumps(meta))
            .replace("__DATA__", base64.b64encode(packed.tobytes()).decode("ascii")))
    Path(base + ".html").write_text(html, encoding="utf-8")

    print(f"{path}: {len(xyz)} pontos, {len(order)} fatias")
    print(f"Visualizador: {base}.html")
    print(f"Nuvem:        {base}.ply")
    return base + ".html"


def choose_session(arg):
    """Resolve o CSV: caminho, parte do nome ou escolha numa lista."""
    if arg and os.path.isfile(arg):
        return arg
    files = sorted(glob.glob(os.path.join("capturas", "*.csv")), key=os.path.getmtime, reverse=True)
    if arg:
        files = [f for f in files if arg.lower() in os.path.basename(f).lower()]
        if len(files) == 1:
            return files[0]
    if not files:
        raise SystemExit(f"Nenhuma sessão encontrada em capturas/{' com ' + repr(arg) if arg else ''}.")

    print("Sessões em capturas/ (mais recente primeiro):")
    for i, f in enumerate(files, 1):
        with open(f, newline="") as fh:
            caps = {line.split(",", 1)[0] for line in fh} - {"captura"}
        when = datetime.fromtimestamp(os.path.getmtime(f)).strftime("%d/%m %H:%M")
        print(f"  {i:2d}. {os.path.basename(f)}   {len(caps)} capturas   {when}")
    while True:
        s = input("Número da sessão [Enter = 1]: ").strip() or "1"
        if s.isdigit() and 1 <= int(s) <= len(files):
            return files[int(s) - 1]
        print("Número inválido.")


def main():
    p = argparse.ArgumentParser(description="Reconstrução 3D das capturas do trilho")
    p.add_argument("csv", nargs="?", help="CSV da sessão ou parte do nome (sem nada: escolhe numa lista)")
    p.add_argument("--no-open", action="store_true", help="só gera os arquivos, sem abrir o navegador")
    args = p.parse_args()

    html = build(choose_session(args.csv))
    if not args.no_open:
        webbrowser.open(Path(html).resolve().as_uri())


if __name__ == "__main__":
    main()