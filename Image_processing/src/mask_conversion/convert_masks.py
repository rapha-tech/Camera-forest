#!/usr/bin/env python3
"""
Convert per-tree PNG masks (9248x6944) into a tiled run-length blob.

Layout of the output file (little-endian):
  header : magic 'TMSK', n_tiles, n_masks, n_lines     (4 x uint32 = 16 bytes)
  tiles  : n_tiles * { uint16 mask_offset; uint16 n_masks }          (4 B)
  masks  : n_masks * { uint32 line_offset; uint16 n_lines; uint16 tree_id } (8 B)
  lines  : n_lines * uint32  = x | (y << 11) | (len << 21)           (4 B)

Tiles are 1156x992, 8 columns x 7 rows, index = ty * 8 + tx.
mask_offset is a global index into the masks array,
line_offset is a global index into the lines array.
Runs are clipped at tile boundaries, sorted by (y, x).
"""
import argparse
import json
import struct
from pathlib import Path

import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None

W, H = 9248, 6944
TW, TH = 1156, 992
NX, NY = W // TW, H // TH          # 8, 7
N_TILES = NX * NY                  # 56
MAGIC = b"TMSK"


def tile_runs(tile: np.ndarray) -> np.ndarray:
    """Return packed uint32 runs of a (TH, TW) bool tile, sorted by (y, x)."""
    padded = np.zeros((TH, TW + 2), dtype=np.int8)
    padded[:, 1:-1] = tile
    d = np.diff(padded, axis=1)                 # (TH, TW+1)
    ys_s, xs_s = np.nonzero(d == 1)             # run starts
    ys_e, xs_e = np.nonzero(d == -1)            # run ends (exclusive)
    # both come out in row-major order, so they pair up one to one
    lengths = xs_e - xs_s
    assert np.array_equal(ys_s, ys_e)
    assert lengths.min(initial=1) >= 1 and lengths.max(initial=1) <= TW
    return (xs_s.astype(np.uint32)
            | (ys_s.astype(np.uint32) << 11)
            | (lengths.astype(np.uint32) << 21))


def unpack_to_tile(lines: np.ndarray) -> np.ndarray:
    """Used only for verification."""
    t = np.zeros((TH, TW), dtype=bool)
    for l in lines:
        x, y, n = int(l) & 0x7FF, (int(l) >> 11) & 0x3FF, int(l) >> 21
        t[y, x:x + n] = True
    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--masks-dir", default="masks")
    ap.add_argument("--out", default="masks.bin")
    ap.add_argument("--threshold", type=int, default=0,
                    help="pixel value > threshold counts as tree")
    ap.add_argument("--verify", action="store_true",
                    help="decode runs and compare with the source mask")
    args = ap.parse_args()

    files = sorted(Path(args.masks_dir).glob("*.png"))
    if not files:
        raise SystemExit(f"No PNG found in {args.masks_dir}/")
    if len(files) > 65536:
        raise SystemExit("tree_id does not fit in uint16")

    # per_tile[tile_index] = list of (tree_id, packed_lines)
    per_tile = [[] for _ in range(N_TILES)]

    for tree_id, f in enumerate(files):
        img = Image.open(f)
        if img.size != (W, H):
            raise SystemExit(f"{f.name}: size {img.size}, expected {(W, H)}")
        mask = np.asarray(img.convert("L")) > args.threshold
        n_runs = 0
        for ty in range(NY):
            for tx in range(NX):
                tile = mask[ty * TH:(ty + 1) * TH, tx * TW:(tx + 1) * TW]
                if not tile.any():
                    continue
                lines = tile_runs(tile)
                if len(lines) > 0xFFFF:
                    raise SystemExit(
                        f"{f.name}: tile ({tx},{ty}) has {len(lines)} lines "
                        "(> 65535, does not fit in n_lines)")
                if args.verify and not np.array_equal(unpack_to_tile(lines), tile):
                    raise SystemExit(f"Verification failed: {f.name} tile ({tx},{ty})")
                per_tile[ty * NX + tx].append((tree_id, lines))
                n_runs += len(lines)
        print(f"[{tree_id:4d}] {f.name}: {n_runs} lines")

    # Flatten into the three global arrays
    tiles, masks, all_lines = [], [], []
    line_cursor = 0
    for entries in per_tile:
        mask_offset = len(masks)
        if mask_offset > 0xFFFF or len(entries) > 0xFFFF:
            raise SystemExit("mask_offset / n_masks overflow uint16: "
                             "too many masks overall, make mask_offset uint32")
        tiles.append((mask_offset, len(entries)))
        for tree_id, lines in entries:
            masks.append((line_cursor, len(lines), tree_id))
            all_lines.append(lines)
            line_cursor += len(lines)

    lines_arr = (np.concatenate(all_lines) if all_lines
                 else np.zeros(0, dtype=np.uint32)).astype("<u4")

    with open(args.out, "wb") as fh:
        fh.write(MAGIC)
        fh.write(struct.pack("<III", N_TILES, len(masks), len(lines_arr)))
        for mo, nm in tiles:
            fh.write(struct.pack("<HH", mo, nm))
        for lo, nl, tid in masks:
            fh.write(struct.pack("<IHH", lo, nl, tid))
        fh.write(lines_arr.tobytes())

    size = 16 + 4 * len(tiles) + 8 * len(masks) + 4 * len(lines_arr)
    print(f"\n{len(files)} trees, {len(masks)} masks, {len(lines_arr)} lines")
    print(f"Wrote {args.out} ({size / 1024:.1f} KiB)")


if __name__ == "__main__":
    main()