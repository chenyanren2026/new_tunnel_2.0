#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""analyze_map.py -- offline analysis of a 2D RMUC map for tunnel navigation.

Produces:
  * exact Euclidean distance transform (clearance in metres)
  * statistics of narrow passages ("gates") in the map
  * validation of a list of candidate tunnel segments (from the 2027 rule book)
  * a PNG with the map, clearance heat-map and candidate segments

No third-party deps besides numpy + Pillow.
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image, ImageDraw


# ----------------------------------------------------------------------------- io
def load_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    # minimal P5 parser
    tokens, i = [], 0
    while len(tokens) < 4:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b"\r"):
                i += 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    assert tokens[0] == b"P5", "only binary PGM (P5) supported"
    w, h, maxv = int(tokens[1]), int(tokens[2]), int(tokens[3])
    i += 1  # single whitespace after maxval
    raw = np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)
    return raw, w, h, maxv


def load_yaml_meta(path):
    meta = {}
    if not os.path.exists(path):
        return meta
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#")[0].strip()
            if not line or ":" not in line:
                continue
            k, v = line.split(":", 1)
            v = v.strip()
            if v.startswith("["):
                v = json.loads(v.replace("[", "[").replace("]", "]"))
            meta[k.strip()] = v
    return meta


# ------------------------------------------------------------------------- edt
def _edt_1d(f):
    n = f.shape[0]
    d = np.empty(n, dtype=np.float64)
    v = np.zeros(n, dtype=np.int64)
    z = np.empty(n + 1, dtype=np.float64)
    k = 0
    v[0] = 0
    z[0], z[1] = -np.inf, np.inf
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k])
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = np.inf
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) ** 2 + f[v[k]]
    return d


def edt(occ):
    """Exact squared EDT of the free space w.r.t. occupied cells (in cells)."""
    h, w = occ.shape
    big = 1e12
    f = np.where(occ, 0.0, big)
    tmp = np.empty_like(f)
    for y in range(h):
        tmp[y] = _edt_1d(f[y])
    out = np.empty_like(f)
    for x in range(w):
        out[:, x] = _edt_1d(tmp[:, x])
    return out


# ------------------------------------------------------------------------- misc
def world_to_px(p, meta, h):
    ox, oy = meta["origin_xy"]
    res = meta["resolution"]
    return (p[0] - ox) / res, h - (p[1] - oy) / res


def sample_clear(clear_m, meta, p):
    ox, oy = meta["origin_xy"]
    res = meta["resolution"]
    h = clear_m.shape[0]
    x = int(round((p[0] - ox) / res))
    y = h - 1 - int(round((p[1] - oy) / res))
    if 0 <= x < clear_m.shape[1] and 0 <= y < h:
        return float(clear_m[y, x])
    return 0.0


def segment_clearance(clear_m, meta, a, b, step=0.02):
    a, b = np.asarray(a, float), np.asarray(b, float)
    L = np.linalg.norm(b - a)
    n = max(2, int(L / step))
    vals = [sample_clear(clear_m, meta, a + (b - a) * (i / (n - 1))) for i in range(n)]
    return np.array(vals), L


def local_minima_gates(clear_m, res, lo=0.34, hi=0.47, min_sep=1.2):
    """Find narrow passages: cells whose clearance is a local minimum along one axis
    and which are flanked by two higher-clearance regions along the other axis."""
    h, w = clear_m.shape
    gates = []
    for y in range(2, h - 2):
        for x in range(2, w - 2):
            c = clear_m[y, x]
            if not (lo <= c <= hi):
                continue
            # free?
            if c <= 0:
                continue
            neigh = [clear_m[y - 1, x], clear_m[y + 1, x], clear_m[y, x - 1], clear_m[y, x + 1]]
            if min(neigh) < c - 1e-9:
                continue
            # needs free on both sides (a passage, not a dead end)
            horiz = clear_m[y, x - 3] > 0.5 and clear_m[y, x + 3] > 0.5
            vert = clear_m[y - 3, x] > 0.5 and clear_m[y + 3, x] > 0.5
            if not (horiz or vert):
                continue
            gates.append((x, y, c, "x" if horiz else "y"))
    # cluster
    gates.sort(key=lambda g: -g[2])
    out = []
    for x, y, c, ax in gates:
        px, py = x * res, (h - 1 - y) * res
        if all((px - q[0]) ** 2 + (py - q[1]) ** 2 > min_sep ** 2 for q in out):
            out.append((px, py, c, ax))
    return out


# ------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pgm")
    ap.add_argument("--yaml", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--gates", action="store_true")
    args = ap.parse_args()

    raw, w, h, maxv = load_pgm(args.pgm)
    meta = load_yaml_meta(args.yaml or (os.path.splitext(args.pgm)[0] + ".yaml"))
    res = float(meta.get("resolution", 0.05))
    ox, oy = meta.get("origin_xy", [0.0, 0.0])
    origin = meta.get("origin", None)
    if origin is not None:
        ox, oy = float(origin[0]), float(origin[1])
    meta["origin_xy"] = (ox, oy)
    meta["resolution"] = res

    trinary = np.array(raw, dtype=np.uint8)
    # trinary map: 0 occupied, 205 unknown, 254 free
    vals, counts = np.unique(trinary, return_counts=True)
    print(f"map {w}x{h} @ {res} origin=({ox:.3f},{oy:.3f})  values={dict(zip(vals.tolist(), counts.tolist()))}")
    occ = trinary < 100            # walls
    unknown = (trinary >= 100) & (trinary < 240)
    free = trinary >= 240
    print(f"free {free.mean()*100:.1f}%  unknown {unknown.mean()*100:.1f}%  occ {occ.mean()*100:.1f}%")

    d2 = edt(occ)
    clear = np.sqrt(d2) * res
    clear[occ] = 0.0
    print("clearance quantiles (free cells): " +
          " ".join(f"p{q}={np.percentile(clear[free], q):.3f}" for q in (1, 5, 10, 25, 50, 75, 90, 99)))
    md = clear[free].max()
    print(f"max clearance {md:.3f} m")

    # candidate tunnels (2027 rulebook ch.4 as modelled by the Arena-1 project)
    cand = {
        "red_far_tunnel":   ((11.12, 0.87), (14.02, 0.87)),
        "red_near_tunnel":  ((13.30, 12.92), (15.49, 12.92)),
        "red_road_tunnel":  ((9.145, 11.75), (9.145, 13.25)),
        "blue_far_tunnel":  ((11.12, 14.13), (14.02, 14.13)),
        "blue_near_tunnel": ((12.51, 2.08), (14.70, 2.08)),
        "blue_road_tunnel": ((18.505, 1.75), (18.505, 3.25)),
    }
    print("\ncandidate segments:")
    for name, (a, b) in cand.items():
        vals, L = segment_clearance(clear, meta, a, b)
        print(f"  {name:18s} L={L:.2f}  min={vals.min():.3f}  med={np.median(vals):.3f}  end0={vals[0]:.3f} end1={vals[-1]:.3f}")

    if args.gates:
        gates = local_minima_gates(clear, res)
        print(f"\n{len(gates)} candidate gates (clearance 0.34..0.47 m):")
        for x, y, c, ax in sorted(gates, key=lambda g: -g[2]):
            print(f"  ({x:6.2f},{y:6.2f})  clearance {c:.3f}  passage-axis {ax}")

    # render
    img = Image.new("RGB", (w, h))
    px = np.zeros((h, w, 3), np.uint8)
    px[free] = [30, 30, 30]
    px[unknown] = [70, 60, 30]
    px[occ] = [200, 200, 200]
    heat = np.clip(clear / 0.8, 0, 1)
    px[free] = (np.stack([heat[free] * 255, 60 + heat[free] * 120, 255 - heat[free] * 200], 1)).astype(np.uint8)
    img = Image.fromarray(px)
    dr = ImageDraw.Draw(img)
    for name, (a, b) in cand.items():
        pa = world_to_px(a, meta, h)
        pb = world_to_px(b, meta, h)
        dr.line([pa, pb], fill=(255, 0, 0), width=2)
    img = img.resize((w * 2, h * 2), Image.NEAREST)
    out = args.out or (os.path.splitext(args.pgm)[0] + "_tunnel_analysis.png")
    img.save(out)
    print("saved", out)

    return 0


if __name__ == "__main__":
    sys.exit(main())
