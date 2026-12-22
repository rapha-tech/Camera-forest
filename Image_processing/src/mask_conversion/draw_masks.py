#!/usr/bin/env python3
"""
Draw the masks of masks.bin on top of the original 9248x6944 picture.

Usage:
  python draw_masks.py photo.png --bin masks.bin --out overlay.png
  python draw_masks.py photo.png --scale 0.25 --alpha 0.4 --grid
"""
import argparse
import colorsys
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

Image.MAX_IMAGE_PIXELS = None

W, H = 9248, 6944
TW, TH = 1156, 992
NX, NY = W // TW, H // TH


def load_blob(path):
    buf = open(path, "rb").read()
    if buf[:4] != b"TMSK":
        raise SystemExit("Bad magic, not a masks.bin file")
    n_tiles, n_masks, n_lines = struct.unpack_from("<III", buf, 4)
    if n_tiles != NX * NY:
        raise SystemExit(f"Expected {NX * NY} tiles, file has {n_tiles}")
    off = 16
    tiles = np.frombuffer(buf, np.dtype([("mo", "<u2"), ("nm", "<u2")]),
                          n_tiles, off)
    off += 4 * n_tiles
    masks = np.frombuffer(buf, np.dtype([("lo", "<u4"), ("nl", "<u2"),
                                         ("id", "<u2")]), n_masks, off)
    off += 8 * n_masks
    lines = np.frombuffer(buf, "<u4", n_lines, off)
    return tiles, masks, lines


def decode_mask(lines):
    """Packed lines (tile-local) -> bool (TH, TW) array."""
    x = (lines & 0x7FF).astype(np.intp)
    y = ((lines >> 11) & 0x3FF).astype(np.intp)
    n = (lines >> 21).astype(np.intp)
    diff = np.zeros((TH, TW + 1), dtype=np.int16)
    np.add.at(diff, (y, x), 1)
    np.add.at(diff, (y, x + n), -1)
    return np.cumsum(diff, axis=1)[:, :TW] > 0


def edge_of(m):
    """Boundary pixels of a bool mask (4-neighbourhood)."""
    p = np.pad(m, 1)
    inner = p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
    return m & ~inner


def tree_color(tree_id):
    h = (tree_id * 0.61803398875) % 1.0
    r, g, b = colorsys.hsv_to_rgb(h, 0.85, 1.0)
    return np.array([r * 255, g * 255, b * 255], dtype=np.float32)


def get_font(size):
    for name in ("DejaVuSans-Bold.ttf", "arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    try:
        return ImageFont.load_default(size=size)
    except TypeError:
        return ImageFont.load_default()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image", help="original 9248x6944 picture")
    ap.add_argument("--bin", default="masks.bin")
    ap.add_argument("--out", default="overlay.png")
    ap.add_argument("--alpha", type=float, default=0.45, help="fill opacity")
    ap.add_argument("--scale", type=float, default=1.0,
                    help="output scale, e.g. 0.25 for a lighter file")
    ap.add_argument("--grid", action="store_true", help="draw tile borders")
    ap.add_argument("--no-labels", action="store_true")
    ap.add_argument("--no-outline", action="store_true")
    args = ap.parse_args()

    img = Image.open(args.image).convert("RGB")
    if img.size != (W, H):
        raise SystemExit(f"Image is {img.size}, expected {(W, H)}")
    canvas = np.array(img)           # writable copy, ~192 MB
    del img

    tiles, masks, lines = load_blob(args.bin)
    sums = {}                        # tree_id -> [sum_x, sum_y, count]

    for t in range(NX * NY):
        ty, tx = divmod(t, NX)
        y0, x0 = ty * TH, tx * TW
        view = canvas[y0:y0 + TH, x0:x0 + TW]    # view, edits go to canvas
        mo, nm = int(tiles[t]["mo"]), int(tiles[t]["nm"])
        for k in range(mo, mo + nm):
            mk = masks[k]
            lo, nl, tid = int(mk["lo"]), int(mk["nl"]), int(mk["id"])
            m = decode_mask(lines[lo:lo + nl])
            col = tree_color(tid)
            view[m] = (view[m] * (1 - args.alpha)
                       + col * args.alpha).astype(np.uint8)
            if not args.no_outline:
                view[edge_of(m)] = col.astype(np.uint8)
            ys, xs = np.nonzero(m)
            s = sums.setdefault(tid, [0, 0, 0])
            s[0] += int(xs.sum()) + x0 * len(xs)
            s[1] += int(ys.sum()) + y0 * len(ys)
            s[2] += len(xs)
        print(f"tile {t:2d} ({tx},{ty}): {nm} masks")

    out = Image.fromarray(canvas)
    del canvas

    draw = ImageDraw.Draw(out)
    if args.grid:
        for i in range(1, NX):
            draw.line([(i * TW, 0), (i * TW, H)], fill=(255, 255, 255), width=3)
        for j in range(1, NY):
            draw.line([(0, j * TH), (W, j * TH)], fill=(255, 255, 255), width=3)
    if not args.no_labels:
        font = get_font(60)
        for tid, (sx, sy, c) in sums.items():
            if c:
                draw.text((sx / c, sy / c), str(tid), fill=(255, 255, 255),
                          font=font, anchor="mm", stroke_width=4,
                          stroke_fill=(0, 0, 0))

    if args.scale != 1.0:
        out = out.resize((int(W * args.scale), int(H * args.scale)),
                         Image.LANCZOS)
    out.save(args.out)
    print(f"{len(sums)} trees drawn -> {args.out} {out.size}")


if __name__ == "__main__":
    main()