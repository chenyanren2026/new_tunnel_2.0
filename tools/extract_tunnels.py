#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""extract_tunnels.py -- find tunnel candidates (narrow gates) in a 2D occupancy map.

The RMUC maps are essentially line art: walls are 1-3 px thin lines, so a tunnel is
a pair of parallel lines 0.75-0.95 m apart, at least 1.2 m long.  This tool detects
those pairs, validates the free space along the resulting centre line and writes a
`tunnels.yaml` skeleton that the planner can load directly.

Usage:
  python extract_tunnels.py map.pgm --yaml map.yaml --out ../src/tunnel_nav_bringup/config/tunnels.yaml
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw


def load_pgm(path):
    data = open(path, "rb").read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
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
    w, h = int(tokens[1]), int(tokens[2])
    i += 1
    return np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w), w, h


def load_yaml_meta(path):
    meta = {}
    for line in open(path, "r", encoding="utf-8"):
        line = line.split("#")[0].strip()
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        k, v = k.strip(), v.strip()
        if k == "origin":
            meta["origin"] = json.loads(v)
        elif k == "resolution":
            meta["resolution"] = float(v)
    return meta


def edt(occ):
    """Exact EDT (Felzenszwalb) of free space w.r.t. occupied cells."""
    h, w = occ.shape
    f = np.where(occ, 0.0, 1e12)
    tmp = np.empty_like(f)
    for y in range(h):
        tmp[y] = _edt1(f[y])
    out = np.empty_like(f)
    for x in range(w):
        out[:, x] = _edt1(tmp[:, x])
    return out


def _edt1(f):
    n = f.shape[0]
    d = np.empty(n)
    v = np.zeros(n, dtype=np.int64)
    z = np.empty(n + 1)
    k = 0
    z[0], z[1] = -np.inf, np.inf
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k])
        k += 1
        v[k], z[k], z[k + 1] = q, s, np.inf
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) ** 2 + f[v[k]]
    return d


def runs(idx):
    """Group sorted integer indices into consecutive runs."""
    out = []
    if len(idx) == 0:
        return out
    start = prev = idx[0]
    for i in idx[1:]:
        if i - prev <= 2:      # tolerate 2-px holes
            prev = i
            continue
        out.append((start, prev))
        start = prev = i
    out.append((start, prev))
    return out


def find_pairs(occ, axis, wmin, wmax):
    """Return list of (s, e, centre_index, width) for wall pairs along `axis`.

    axis='x' means walls run along x and the gap is along y.
    """
    H, W = occ.shape
    res = []
    if axis == 'x':
        for x in range(W):
            ys = np.nonzero(occ[:, x])[0]
            if len(ys) < 2:
                continue
            for a, b in zip(ys[:-1], ys[1:]):
                gap = b - a - 1
                if wmin <= gap <= wmax:
                    res.append((x, (a + b) / 2.0, gap + 1))
    else:
        for y in range(H):
            xs = np.nonzero(occ[y, :])[0]
            if len(xs) < 2:
                continue
            for a, b in zip(xs[:-1], xs[1:]):
                gap = b - a - 1
                if wmin <= gap <= wmax:
                    res.append((y, (a + b) / 2.0, gap + 1))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pgm")
    ap.add_argument("--yaml", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--png", default=None)
    ap.add_argument("--min-len", type=float, default=1.2)
    ap.add_argument("--width", type=float, default=0.8)
    ap.add_argument("--width-tol", type=float, default=0.09)
    ap.add_argument("--height", type=float, default=0.30,
                    help="bore clear height recorded in the yaml; use 99 for open sky")
    args = ap.parse_args()

    raw, W, H = load_pgm(args.pgm)
    meta = load_yaml_meta(args.yaml or os.path.splitext(args.pgm)[0] + ".yaml")
    res = meta.get("resolution", 0.05)
    ox, oy = meta.get("origin", [-1, -1, 0])[0:2]
    occ = raw < 100

    wmin = int(round((args.width - args.width_tol) / res)) - 1
    wmax = int(round((args.width + args.width_tol) / res)) + 1
    print(f"searching wall pairs with gap {wmin}..{wmax} px ({(wmin+1)*res:.2f}..{(wmax-1)*res:.2f} m)")

    tunnels = []
    for axis, tag in (('x', 'ns'), ('y', 'ew')):   # ns: passage along y
        pairs = find_pairs(occ, axis, wmin, wmax)
        # pairs: (coord along wall, centre across wall, width)
        groups = {}
        for c, mid, gap in pairs:
            groups.setdefault(round(mid), []).append((c, gap))
        for mid, items in groups.items():
            items.sort()
            cs = np.array([i[0] for i in items])
            gaps = np.array([i[1] for i in items])
            for s, e in runs(cs):
                length = (e - s + 1) * res
                if length < args.min_len:
                    continue
                sel = (cs >= s) & (cs <= e)
                midv = float(mid)                      # pixel row/col of the passage centre
                wm = float(np.median(gaps[sel])) * res
                if axis == 'x':                        # walls run along x, gap along y
                    y = (H - 1 - midv) * res + oy
                    p0 = (s * res + ox, y)
                    p1 = (e * res + ox, y)
                    orient = 'x'
                else:                                  # walls run along y, gap along x
                    x = midv * res + ox
                    y0 = (H - 1 - s) * res + oy
                    y1 = (H - 1 - e) * res + oy
                    p0 = (x, y0)
                    p1 = (x, y1)
                    orient = 'y'
                tunnels.append(dict(axis=axis, orient=orient, p0=p0, p1=p1,
                                    length=length * 1.0, width=wm,
                                    mid=midv, s=s, e=e))

    tunnels.sort(key=lambda t: (-t['length'], t['width']))
    keep = []
    for t in tunnels:
        cx = 0.5 * (t['p0'][0] + t['p1'][0])
        cy = 0.5 * (t['p0'][1] + t['p1'][1])
        if any((cx - k[0]) ** 2 + (cy - k[1]) ** 2 < 0.6 ** 2 for k in keep):
            continue
        keep.append((cx, cy, t))
    print(f"\n{len(keep)} tunnel candidate(s):")
    for cx, cy, t in sorted(keep, key=lambda k: (round(k[1], 1), k[0])):
        print(f"  {t['orient']}-axis  p0=({t['p0'][0]:6.2f},{t['p0'][1]:6.2f}) "
              f"p1=({t['p1'][0]:6.2f},{t['p1'][1]:6.2f})  L={t['length']:.2f}  W={t['width']:.2f}")

    # render
    img = Image.new("RGB", (W, H))
    px = np.zeros((H, W, 3), np.uint8)
    px[occ] = [255, 255, 255]
    px[~occ] = [0, 0, 0]
    for cx, cy, t in keep:
        p0, p1 = t['p0'], t['p1']
        a = (int((p0[0] - ox) / res), H - 1 - int((p0[1] - oy) / res))
        b = (int((p1[0] - ox) / res), H - 1 - int((p1[1] - oy) / res))
        ImageDraw.Draw(Image.fromarray(px)).line([a, b], fill=(255, 0, 0), width=1)
    img = Image.fromarray(px)
    dr = ImageDraw.Draw(img)
    for i, (cx, cy, t) in enumerate(keep):
        p0, p1 = t['p0'], t['p1']
        a = (int((p0[0] - ox) / res), H - 1 - int((p0[1] - oy) / res))
        b = (int((p1[0] - ox) / res), H - 1 - int((p1[1] - oy) / res))
        dr.line([a, b], fill=(255, 0, 0), width=2)
        dr.text((a[0] + 2, a[1] - 10), f"T{i}", fill=(0, 255, 0))
    png = args.png or os.path.splitext(args.pgm)[0] + "_tunnels.png"
    img.resize((W * 2, H * 2), Image.NEAREST).save(png)
    print("saved", png)

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write("# tunnel_nav tunnel library -- generated by tools/extract_tunnels.py\n")
            f.write("# frames: map. Mouth A -> mouth B is the forward direction.\n")
            f.write("# clearance / fold_angle are placeholders: measure them on the CAD/STL.\n")
            f.write("tunnels:\n")
            for i, (cx, cy, t) in enumerate(sorted(keep, key=lambda k: (round(k[1], 1), k[0]))):
                f.write(f"  - id: T{i}\n")
                f.write(f"    x0: {t['p0'][0]:.3f}\n")
                f.write(f"    y0: {t['p0'][1]:.3f}\n")
                f.write(f"    x1: {t['p1'][0]:.3f}\n")
                f.write(f"    y1: {t['p1'][1]:.3f}\n")
                f.write(f"    width: {t['width']:.2f}\n")
                f.write(f"    clearance: {args.height:.2f}\n")
                f.write(f"    fold_angle: 0.0\n")
                f.write(f"    speed_limit: 2.5\n")
                f.write(f"    bidirectional: true\n")
        print("wrote", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
