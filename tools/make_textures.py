#!/usr/bin/env python3
"""Writes the shared tile textures of the worlds, worlds/textures/<family>_<variant>.png,
and their normal maps, <family>_<variant>_normal.png (tools/mvsim_lio/textures.py:
families, repeat sizes, relief, which class gets which).
Deterministic: fixed seeds, palette PNGs without metadata (same bytes with
the same NumPy, Pillow and zlib). The outputs are committed: run it only to
change them, then rebuild the worlds (tools/build_worlds.py).

Also the detail tiles of the ground families (<family>_detail.png and its
normal map), for the elevation maps.

Usage: tools/make_textures.py [family ...]
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))

from mvsim_lio import textures  # noqa: E402


def main():
    out = ROOT / textures.TILE_DIR
    out.mkdir(parents=True, exist_ok=True)
    for fam in sys.argv[1:] or list(textures.TILES) + list(textures.DETAILS):
        if fam not in textures.TILES:
            # Detail tile of a ground family:
            d = textures.DETAILS[fam]
            img, normal = textures.make_detail(fam)
            path = out / textures.detail_file(fam)
            npath = out / textures.detail_file(fam, normal=True)
            img.save(path, optimize=True)
            normal.save(npath, optimize=True)
            print(f'{path.relative_to(ROOT)}: detail, {d.size:g} m, {d.px} px, '
                  f'{path.stat().st_size / 1e6:.2f} MB (normal map {npath.stat().st_size / 1e6:.2f} MB)')
            continue
        t = textures.TILES[fam]
        for v in range(t.variants):
            albedo, normal = textures.make_tile(fam, v)
            path = out / textures.tile_file(fam, v)
            npath = out / textures.tile_file(fam, v, normal=True)
            albedo.save(path, optimize=True)
            normal.save(npath, optimize=True)
            print(f'{path.relative_to(ROOT)}: {t.size[0]:g} x {t.size[1]:g} m, '
                  f'{t.px[0]} x {t.px[1]} px, {path.stat().st_size / 1e6:.2f} MB '
                  f'(normal map {npath.stat().st_size / 1e6:.2f} MB)')


if __name__ == '__main__':
    main()
