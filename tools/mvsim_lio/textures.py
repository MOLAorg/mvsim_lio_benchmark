"""Procedural textures of the worlds, so that simulated cameras find features
on the textured surfaces at many distances, without visible repetition in one
view. NumPy and Pillow only, no third-party images; deterministic.

Two kinds:
- Tiles: images repeated every `size` m (8 to 32 m) over the planes
  (horizontal_plane, vertical_plane) and blocks, 4 to 8 mm per pixel, with details from
  about 1 cm (seen from 0.5 m) to a few m (seen from 40 m). All worlds share
  them, in worlds/textures/ (written by tools/make_textures.py, committed).
  Each family has seeded variants; a plane or block gets one from a hash of
  the world name and its XML, so the choice is deterministic and differs between worlds.
- Grounds: the texture of an elevation map (terrain.png next to world.xml,
  written by build_worlds.py), painted in world coordinates with a per-world
  seed: it never repeats, but its pixels are 5 to 12.5 cm (one image per
  terrain), so it lacks detail closer than a few m.

The semantic class of a primitive (labels.py) selects its family
(CLASS_TEXTURES, with per-world THEMES). Blocks get no normal maps (MVSim
does not support them on blocks).
Rendering only: the LiDAR ray tracer ignores textures.
"""
import math
import zlib
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

from . import labels

# The shared tiles, from the repository root and from a worlds/<name>/world.xml:
TILE_DIR = 'worlds/textures'
TILE_PREFIX = '../textures'

# Semantic class -> texture family (a tile, or a ground painter for terrains).
CLASS_TEXTURES = {
    'road': 'asphalt',
    'parking': 'parking',
    'sidewalk': 'paving',
    'other-ground': 'paving',
    'terrain': 'grass',
    'floor': 'floor_tiles',
    'ceiling': 'ceiling_tiles',
    'wall': 'wall_paint',
    'building': 'facade_brick',
}

# Top and bottom textures of blocks, by class: a class (with the world theme)
# or a family. Slabs have a ceiling below, buildings a roof.
BLOCK_CAPS = {'floor': {'bottom': 'ceiling'}, 'parking': {'bottom': 'ceiling'},
              'building': {'top': 'roof'}}

# Per-world overrides of CLASS_TEXTURES.
THEMES = {
    'forest': {'terrain': 'forest_floor'},
    'greenhouse': {'floor': 'greenhouse_floor', 'wall': 'greenhouse_wall'},
    'parking_garage': {'wall': 'concrete_wall', 'building': 'facade_concrete',
                       'ceiling': 'concrete_ceiling'},
    'rough_terrain': {'terrain': 'rocky'},
    'tunnel': {'wall': 'tunnel_wall', 'ceiling': 'tunnel_wall'},
    'warehouse': {'floor': 'concrete_floor', 'wall': 'concrete_wall', 'ceiling': 'metal_ceiling'},
}

CLASS_NAMES = {v: k for k, v in labels.CLASSES.items()}


def _hash(s):
    return zlib.crc32(s.encode())


# ---------------------------------------------------------------------------
# Tiles: drawing helpers

def periodic_noise(rng, shape, wavelength_px):
    """Smooth random field of `shape` (rows, cols) on a torus (seamless),
    unit std, with blobs of about `wavelength_px` pixels."""
    fr = np.fft.fftfreq(shape[0])[:, None]
    fc = np.fft.rfftfreq(shape[1])[None, :]
    amp = np.exp(-2.0 * (fr ** 2 + fc ** 2) * wavelength_px ** 2)
    spec = amp * (rng.normal(size=amp.shape) + 1j * rng.normal(size=amp.shape))
    f = np.fft.irfft2(spec, s=shape)
    return (f / f.std()).astype(np.float32)


def shade(c, k):
    return tuple(int(np.clip(v * k, 0, 255)) for v in c[:3]) + tuple(c[3:])


def rand_color(rng, lo=30, hi=230):
    return tuple(int(v) for v in rng.integers(lo, hi, 3))


# A 3x5 block font (rows top to bottom): signs, numbers and stencils.
FONT = {
    '0': '111101101101111', '1': '010110010010111', '2': '111001111100111',
    '3': '111001111001111', '4': '101101111001001', '5': '111100111001111',
    '6': '111100111101111', '7': '111001001001001', '8': '111101111101111',
    '9': '111101111001111', 'A': '010101111101101', 'B': '110101110101110',
    'C': '011100100100011', 'D': '110101101101110', 'E': '111100110100111',
    'F': '111100110100100', 'G': '011100101101011', 'H': '101101111101101',
    'I': '111010010010111', 'K': '101101110101101', 'L': '100100100100111',
    'M': '101111111101101', 'N': '110101101101101', 'O': '010101101101010',
    'P': '110101110100100', 'R': '110101110101101', 'S': '011100010001110',
    'T': '111010010010010', 'U': '101101101101111', 'V': '101101101101010',
    'W': '101101111111101', 'X': '101101010101101', 'Y': '101101010010010',
    '-': '000000111000000', '>': '100010001010100',
}
WORDS = ['EXIT', 'STOP', 'BUS', 'SLOW', 'NO', 'P', 'A1', 'B2', 'C3', 'D4', 'LEVEL', 'KEEP',
         'CLEAR', 'FIRE', 'EXIT >', 'GATE', 'ZONE', 'WC', 'OFFICE', 'DOCK', 'LOAD', 'BAY',
         'ROW', 'AISLE', 'PUSH', 'PULL', 'STAFF', 'ONLY', 'NO PARKING', 'DANGER', 'SOS']


class Canvas:
    """A seamless tile of size = (sx, sy) m and px = (nx, ny) pixels (same
    scale on both axes), drawn in meters (x right, y down): a shape that
    crosses an edge is drawn again on the opposite side. Fills may be RGBA
    (blended).

    Relief: the shapes given a height `z` (fill) or `zo` (outline), in mm
    above the base surface, are drawn too in a height map (`hmap`), from
    which the normal map is made. Relief randomness uses its own generator
    (`hrng`), so the albedo does not depend on it."""

    def __init__(self, size, px, color, rng, variant=0, hseed=0):
        (self.sx, self.sy), (self.nx, self.ny) = size, px
        self.k = self.nx / self.sx
        self.rng, self.color, self.variant = rng, color, variant
        self.hrng = np.random.default_rng(hseed)
        self.img = Image.new('RGB', px, color)
        self.d = ImageDraw.Draw(self.img, 'RGBA')
        self.hmap = Image.new('F', px, 0.0)
        self.hd = ImageDraw.Draw(self.hmap)

    def px(self, m):
        return max(1, int(round(m * self.k)))

    def _draw(self, kind, pts, pad=0, z=None, zo=None, **kw):
        nx, ny = self.nx, self.ny
        q = [(x * self.k, y * self.k) for x, y in pts]
        ox = math.floor((min(p[0] for p in q) - pad) / nx) * nx
        oy = math.floor((min(p[1] for p in q) - pad) / ny) * ny
        q = [(x - ox, y - oy) for x, y in q]
        mx = max(p[0] for p in q) + pad
        my = max(p[1] for p in q) + pad
        relief = z is not None or zo is not None
        if relief:
            kz = dict(kw, fill=z)
            if kw.get('outline') is not None:
                kz['outline'] = zo
        for i in range(int(mx // nx) + 1):
            for j in range(int(my // ny) + 1):
                r = [(x - i * nx, y - j * ny) for x, y in q]
                if kind in ('rectangle', 'ellipse'):
                    r = [min(r[0][0], r[1][0]), min(r[0][1], r[1][1]),
                         max(r[0][0], r[1][0]), max(r[0][1], r[1][1])]
                getattr(self.d, kind)(r, **kw)
                if relief:
                    getattr(self.hd, kind)(r, **kz)

    # Shapes (meters) ------------------------------------------------------
    def rect(self, x, y, w, h, fill=None, outline=None, width=0.0, z=None, zo=None):
        wpx = self.px(width) if outline else 0
        self._draw('rectangle', [(x, y), (x + w, y + h)], pad=wpx, z=z, zo=zo, fill=fill,
                   outline=outline, width=wpx)

    def ellipse(self, cx, cy, rx, ry, fill=None, outline=None, width=0.0, z=None, zo=None):
        wpx = self.px(width) if outline else 0
        self._draw('ellipse', [(cx - rx, cy - ry), (cx + rx, cy + ry)], pad=wpx, z=z, zo=zo,
                   fill=fill, outline=outline, width=wpx)

    def poly(self, pts, fill, z=None):
        self._draw('polygon', pts, z=z, fill=fill)

    def quad(self, cx, cy, w, h, ang, fill, z=None):
        """Rectangle w x h centered at (cx, cy), rotated `ang` rad."""
        c, s = math.cos(ang), math.sin(ang)
        self.poly([(cx + c * dx - s * dy, cy + s * dx + c * dy)
                   for dx, dy in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2),
                                  (-w / 2, h / 2))], fill, z)

    def line(self, pts, fill, width, z=None):
        wpx = self.px(width)
        self._draw('line', pts, pad=wpx, z=z, fill=fill, width=wpx, joint='curve')

    def band(self, pts, width, fill, z=None):
        """A polyline of `width` m as one polygon (uniform when translucent)."""
        p = np.asarray(pts, dtype=float)
        t = np.gradient(p, axis=0)
        t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-12
        nrm = np.stack([-t[:, 1], t[:, 0]], axis=1) * width / 2
        self.poly([tuple(v) for v in np.concatenate([p + nrm, (p - nrm)[::-1]])], fill, z)

    def text(self, x, y, h, s, color, z=None):
        """Block letters of height h with the top-left corner at (x, y)."""
        cell = h / 5
        for ch in s:
            bits = FONT.get(ch)
            if bits:
                for i, b in enumerate(bits):
                    if b == '1':
                        self.rect(x + (i % 3) * cell, y + (i // 3) * cell, cell * 1.02,
                                  cell * 1.02, fill=color, z=z)
            x += 4 * cell

    @staticmethod
    def text_width(h, s):
        return len(s) * 0.8 * h - 0.2 * h

    # Whole-tile operations ------------------------------------------------
    def modulate(self, wavelength, amp):
        """Brightness times (1 + amp * smooth noise of blobs of `wavelength` m)."""
        f = periodic_noise(self.rng, (self.ny, self.nx), wavelength * self.k)
        a = np.asarray(self.img, dtype=np.float32) * (1.0 + amp * f)[..., None]
        self.img = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
        self.d = ImageDraw.Draw(self.img, 'RGBA')

    # Details --------------------------------------------------------------
    def count(self, lo, hi=None):
        """A random count between lo and hi per 100 m2 of the tile."""
        a = self.sx * self.sy / 100
        hi = lo if hi is None else hi
        return int(self.rng.integers(round(lo * a), round(hi * a) + 1))

    def rand_xy(self):
        return self.rng.uniform(0, 1, 2) * (self.sx, self.sy)

    def _z(self, z):
        """A relief height: None, a value, or a (lo, hi) range drawn per shape."""
        return self.hrng.uniform(*z) if isinstance(z, tuple) else z

    def speckles(self, count, r, colors, alpha=255, z=None):
        """Dots of radius r = (min, max) m: grit, pores, dirt."""
        for _ in range(count):
            x, y = self.rand_xy()
            rr = self.rng.uniform(*r)
            c = colors[int(self.rng.integers(len(colors)))]
            self.ellipse(x, y, rr, rr, fill=tuple(c[:3]) + (alpha,), z=self._z(z))

    def grit(self, count, r, base, k=(0.6, 1.4), alpha=255, z=None):
        """Dots shaded from a base color."""
        for _ in range(count):
            x, y = self.rand_xy()
            rr = self.rng.uniform(*r)
            self.ellipse(x, y, rr, rr * self.rng.uniform(0.6, 1.0),
                         fill=shade(base, self.rng.uniform(*k)) + (alpha,), z=self._z(z))

    def blotches(self, count, r, color, alpha=(20, 60)):
        """Translucent irregular stains (clusters of ellipses)."""
        for _ in range(count):
            x, y = self.rand_xy()
            rr = self.rng.uniform(*r)
            a = int(self.rng.integers(*alpha))
            for _ in range(int(self.rng.integers(3, 7))):
                dx, dy = self.rng.normal(0, rr * 0.5, 2)
                self.ellipse(x + dx, y + dy, rr * self.rng.uniform(0.4, 1.0),
                             rr * self.rng.uniform(0.3, 0.9), fill=tuple(color[:3]) + (a,))

    def cracks(self, count, step, steps, width, color, z=-3.0):
        for _ in range(count):
            x, y = self.rand_xy()
            ang = self.rng.uniform(0, 2 * math.pi)
            pts = [(x, y)]
            for _ in range(int(self.rng.integers(*steps))):
                ang += self.rng.normal(0, 0.5)
                x, y = x + step * math.cos(ang), y + step * math.sin(ang)
                pts.append((x, y))
            self.line(pts, color, self.rng.uniform(*width), z=z)

    def scuffs(self, count, length, width, color):
        """Slightly curved strokes (shoe or tire marks)."""
        for _ in range(count):
            x, y = self.rand_xy()
            ang = self.rng.uniform(0, 2 * math.pi)
            L = self.rng.uniform(*length)
            bend = self.rng.normal(0, 0.4)
            pts = [(x + L * t * math.cos(ang + bend * t), y + L * t * math.sin(ang + bend * t))
                   for t in np.linspace(0, 1, 12)]
            self.band(pts, self.rng.uniform(*width), color)

    def poster(self, x, y, w, h, z=0.5):
        """A framed rectangle with a pattern: stripes, checker, blocks, disks or
        lines of text (relief: a flat sheet `z` mm thick)."""
        rng = self.rng
        bg = rand_color(rng)
        self.rect(x, y, w, h, fill=bg, outline=shade(bg, 0.3), width=max(w, h) / 40, z=z, zo=z)
        fg = rand_color(rng)
        kind = int(rng.integers(0, 5))
        m = min(w, h)
        if kind == 0:
            step = rng.uniform(0.08, 0.25) * m
            for k in np.arange(0, w - step, 2 * step):
                self.rect(x + k, y + h / 4, step, h / 2, fill=fg)
        elif kind == 1:
            step = rng.uniform(0.1, 0.3) * m
            for i, xx in enumerate(np.arange(0, w - step + 1e-9, step)):
                for j, yy in enumerate(np.arange(0, h - step + 1e-9, step)):
                    if (i + j) % 2:
                        self.rect(x + xx, y + yy, step, step, fill=fg)
        elif kind == 2:
            for _ in range(int(rng.integers(3, 8))):
                bw, bh = rng.uniform(0.08, 0.3) * w, rng.uniform(0.15, 0.6) * h
                self.rect(x + rng.uniform(0, w - bw), y + rng.uniform(0, h - bh), bw, bh,
                          fill=rand_color(rng))
        elif kind == 3:
            for _ in range(int(rng.integers(2, 6))):
                r = rng.uniform(0.08, 0.25) * m
                self.ellipse(x + rng.uniform(r, max(r, w - r)), y + rng.uniform(r, max(r, h - r)),
                             r, r, fill=rand_color(rng))
        else:
            th = rng.uniform(0.08, 0.15) * h
            yy = y + 0.1 * h
            while yy + th < y + 0.9 * h:
                word = WORDS[int(rng.integers(len(WORDS)))]
                if self.text_width(th, word) < 0.85 * w:
                    self.text(x + 0.07 * w, yy, th, word, fg)
                yy += 1.6 * th

    def posters(self, count, size, z=0.5):
        for _ in range(count):
            w = self.rng.uniform(0.5, 1.0) * size
            h = self.rng.uniform(0.5, 1.3) * size
            x, y = self.rand_xy()
            self.poster(x, y, w, h, z)

    def sign(self, x, y, h, bg, fg, word=None, z=3.0):
        """A plate with a border and block letters (relief: `z` mm thick, with
        embossed letters)."""
        word = word or WORDS[int(self.rng.integers(len(WORDS)))]
        th = 0.55 * h
        w = self.text_width(th, word) + 0.5 * h
        self.rect(x, y, w, h, fill=bg, outline=fg, width=0.06 * h, z=z, zo=z + 1.0)
        self.text(x + 0.25 * h, y + 0.225 * h, th, word, fg, z=z + 1.0)

    def signs(self, count, h, styles, z=3.0):
        for _ in range(count):
            x, y = self.rand_xy()
            bg, fg = styles[int(self.rng.integers(len(styles)))]
            self.sign(x, y, self.rng.uniform(*h), bg, fg, z=z)

    def arrow(self, x, y, length, width, ang, color, z=None):
        """A painted arrow (shaft and head) starting at (x, y)."""
        c, s = math.cos(ang), math.sin(ang)

        def p(u, v):
            return (x + c * u - s * v, y + s * u + c * v)

        L, W = length, width
        self.poly([p(0, -W / 2), p(0.65 * L, -W / 2), p(0.65 * L, -1.5 * W), p(L, 0),
                   p(0.65 * L, 1.5 * W), p(0.65 * L, W / 2), p(0, W / 2)], color, z)

    def manhole(self, x, y, r, color):
        """A cast iron cover: raised rim, recessed slots."""
        self.ellipse(x, y, r, r, fill=shade(color, 0.8), outline=shade(color, 0.5), width=0.04,
                     z=1.0, zo=-6.0)
        for k in range(-3, 4):
            self.line([(x + k * r / 4, y - r * 0.8 * math.cos(math.asin(abs(k) / 4))),
                       (x + k * r / 4, y + r * 0.8 * math.cos(math.asin(abs(k) / 4)))],
                      shade(color, 0.55), 0.015, z=-4.0)

    def grate(self, x, y, w, h, color):
        """A drain grate: deep slots between bars."""
        self.rect(x, y, w, h, fill=shade(color, 0.4), outline=shade(color, 0.8), width=0.03,
                  z=-25.0, zo=0.0)
        for k in np.arange(0.06, w - 0.03, 0.06):
            self.line([(x + k, y + 0.03), (x + k, y + h - 0.03)], shade(color, 0.85), 0.02, z=0.0)

    def window(self, x0, y0, w, h):
        """A window set back in the facade: frame and mullions, glass behind."""
        rng = self.rng
        frame = rand_color(rng, 180, 250) if rng.random() < 0.5 else rand_color(rng, 20, 70)
        self.rect(x0, y0, w, h, fill=frame, z=-60.0)
        t = max(0.04, w / 14)
        glass = (int(rng.uniform(30, 80)), int(rng.uniform(50, 90)), int(rng.uniform(70, 120)))
        self.rect(x0 + t, y0 + t, w - 2 * t, h - 2 * t, fill=glass, z=-90.0)
        self.rect(x0 + w / 2 - t / 2, y0, t, h, fill=frame, z=-60.0)
        self.rect(x0, y0 + h / 3 - t / 2, w, t, fill=frame, z=-60.0)
        if rng.random() < 0.6:
            self.rect(x0 + t, y0 + t, w - 2 * t, rng.uniform(0.1, 0.5) * h,
                      fill=rand_color(rng, 120, 240), z=-85.0)


# ---------------------------------------------------------------------------
# Tile families. Each draws one variant on a Canvas; sizes in meters.

WHITE = (228, 228, 218)
YELLOW = (228, 190, 40)
SIGN_STYLES = [((245, 245, 240), (30, 30, 30)), ((30, 120, 60), (240, 240, 240)),
               ((200, 40, 35), (245, 245, 245)), ((30, 70, 150), (240, 240, 240)),
               ((240, 200, 40), (25, 25, 25))]


def _asphalt_base(c, color):
    rng = c.rng
    c.modulate(4.0, 0.07)
    c.modulate(0.8, 0.05)
    for _ in range(c.count(1.2, 2.7)):  # repairs: patches with sealed edges
        x, y = c.rand_xy()
        w, h = rng.uniform(0.8, 4.0, 2)
        c.rect(x, y, w, h, fill=shade(color, rng.uniform(0.75, 1.3)), outline=shade(color, 0.6),
               width=0.04, z=1.0, zo=-1.5)
    c.cracks(c.count(5, 10), 0.25, (6, 30), (0.006, 0.02), (28, 28, 30), z=-5.0)
    c.cracks(c.count(1, 3), 0.4, (5, 15), (0.04, 0.07), (22, 22, 24), z=1.5)  # sealed
    c.blotches(c.count(3, 6), (0.2, 0.8), (15, 15, 18), (30, 90))  # oil
    c.grit(c.count(12000), (0.004, 0.012), color, (0.55, 1.7))  # aggregate (no relief: too fine)
    c.blotches(c.count(2.3), (1.0, 3.0), (200, 200, 190), (8, 20))  # dust


def tile_asphalt(c):
    """Road asphalt: repairs, cracks, oil, aggregate, manholes, grates and
    sparse markings (dashes, arrows, words)."""
    rng = c.rng
    color = c.color
    _asphalt_base(c, color)
    for _ in range(c.count(0.3, 0.6)):
        c.manhole(*c.rand_xy(), rng.uniform(0.3, 0.4), (90, 90, 88))
    for _ in range(c.count(0.3, 0.6)):
        c.grate(*c.rand_xy(), 0.5, 0.3, (80, 80, 80))
    for _ in range(c.count(0.8, 1.5)):  # lane dashes
        x, y = c.rand_xy()
        paint = WHITE if rng.random() < 0.7 else YELLOW
        if rng.random() < 0.5:
            c.rect(x, y, 3.0, 0.15, fill=paint)
        else:
            c.rect(x, y, 0.15, 3.0, fill=paint)
    for _ in range(c.count(0.3, 0.6)):
        c.arrow(*c.rand_xy(), rng.uniform(2.0, 4.0), 0.2, rng.integers(0, 4) * math.pi / 2, WHITE)
    for _ in range(c.count(0.2, 0.5)):
        word = WORDS[int(rng.integers(len(WORDS)))]
        c.text(*c.rand_xy(), rng.uniform(0.6, 1.2), word, WHITE if rng.random() < 0.7 else YELLOW)
    # Worn paint: asphalt-colored grit over everything (markings add no relief).
    c.grit(c.count(2300), (0.006, 0.02), color, (0.6, 1.1))


def tile_parking(c):
    """Parking asphalt: rows of bays (2.5 x 5 m) with lines, numbers, arrows
    and oil spots, over the road asphalt."""
    rng = c.rng
    color = c.color
    _asphalt_base(c, color)
    for _ in range(c.count(0.8, 1.5)):  # rows of bays
        paint = WHITE if rng.random() < 0.6 else YELLOW
        x0, y0 = c.rand_xy()
        nb = int(rng.integers(3, 7))
        horiz = rng.random() < 0.5
        for k in range(nb + 1):
            if rng.random() < 0.1:
                continue  # faded
            if horiz:
                c.rect(x0 + 2.5 * k, y0, 0.12, 5.0, fill=paint)
            else:
                c.rect(x0, y0 + 2.5 * k, 5.0, 0.12, fill=paint)
        for k in range(nb):
            num = f'{int(rng.integers(1, 99))}'
            bx, by = (x0 + 2.5 * k + 0.7, y0 + 4.0) if horiz else (x0 + 4.0, y0 + 2.5 * k + 0.7)
            if rng.random() < 0.7:
                c.text(bx, by, 0.4, num, paint)
            c.blotches(1, (0.2, 0.5), (12, 12, 14), (40, 100))
            if rng.random() < 0.1:  # an accessible bay
                c.rect(bx - 0.2, by - 2.0, 1.2, 1.2, fill=(40, 80, 160))
    for _ in range(c.count(0.3, 0.6)):
        c.arrow(*c.rand_xy(), rng.uniform(2.0, 3.5), 0.2, rng.integers(0, 4) * math.pi / 2, WHITE)
    c.grit(c.count(2300), (0.006, 0.02), color, (0.6, 1.1))


def _joints(c, step_x, step_y, width, color, z=None):
    """Grid of joint lines (tiles, slabs, panels) `z` mm deep: steps divide
    the tile size."""
    for x in np.arange(0, c.sx - 1e-9, step_x):
        c.rect(x, 0, width, c.sy, fill=color, z=z)
    for y in np.arange(0, c.sy - 1e-9, step_y):
        c.rect(0, y, c.sx, width, fill=color, z=z)


def _cells(c, sx, sy, base, k, bond=0.0, joint=0.01, jcolor=None, odd=None, z=None, zj=None):
    """Fills a grid of cells (tiles, slabs, pavers) of sx x sy m, each with
    its own shade; `bond` shifts every other row (running bond). Relief:
    cells at `z` (a value or a (lo, hi) range), joints at `zj` mm."""
    rng = c.rng
    jcolor = jcolor or shade(base, 0.6)
    for j, y in enumerate(np.arange(0, c.sy - 1e-9, sy)):
        off = (j % 2) * bond * sx
        for x in np.arange(0, c.sx - 1e-9, sx):
            col = shade(base, rng.uniform(*k))
            if odd and rng.random() < odd[0]:
                col = shade(odd[1], rng.uniform(*k))
            c.rect(x + off, y, sx - joint, sy - joint, fill=col, outline=jcolor, width=joint,
                   z=c._z(z), zo=zj)


def tile_paving(c):
    """Sidewalk or yard paving: square slabs or small pavers, cracked and
    replaced ones, manholes, grates, gum spots, leaves and stains."""
    rng = c.rng
    base = c.color
    if c.variant % 2 == 0:
        _cells(c, 0.5, 0.5, base, (0.82, 1.15), joint=0.012, odd=(0.04, (150, 120, 100)),
               z=(-0.8, 0.8), zj=-5.0)
        for _ in range(c.count(40)):  # cracked slabs
            x, y = (np.floor(c.rand_xy() / 0.5) + 0.5) * 0.5
            c.line([(x - 0.2, y + rng.uniform(-0.2, 0.2)), (x + rng.uniform(-0.1, 0.1), y),
                    (x + 0.2, y + rng.uniform(-0.2, 0.2))], shade(base, 0.45), 0.006, z=-3.0)
    else:
        _cells(c, 0.2, 0.1, base, (0.75, 1.2), bond=0.5, joint=0.008, odd=(0.03, (120, 70, 60)),
               z=(-1.0, 1.0), zj=-6.0)
        for _ in range(c.count(1, 2)):  # bands of darker pavers
            c.rect(0, rng.uniform(0, c.sy), c.sx, 0.4, fill=shade(base, 0.6) + (150,))
    c.modulate(2.0, 0.06)
    c.blotches(c.count(30), (0.2, 0.9), (40, 35, 30), (15, 45))
    c.speckles(c.count(400), (0.006, 0.012), [(205, 205, 200), (60, 60, 60)], z=(0.0, 1.0))
    leaves = [(150, 110, 40), (120, 90, 50), (170, 140, 60)]
    c.speckles(c.count(300), (0.02, 0.05), leaves, z=(0.5, 1.5))
    for _ in range(c.count(0.5, 1.5)):
        c.manhole(*c.rand_xy(), 0.3, (100, 100, 96))
    for _ in range(c.count(0.5, 1.5)):
        c.grate(*c.rand_xy(), 0.6, 0.25, (80, 80, 80))


FLOOR_STYLES = [  # (tile size, base color, odd color)
    (0.5, (196, 194, 186), (150, 150, 145)),
    (0.32, (214, 200, 176), (170, 120, 90)),
    (0.4, (178, 160, 140), (205, 200, 190)),
]


def tile_floor_tiles(c):
    """Indoor floor: ceramic tiles with grout, replaced and cracked tiles,
    scuffs, stains, mats, tape and chair-leg marks."""
    rng = c.rng
    size, base, odd = FLOOR_STYLES[c.variant % len(FLOOR_STYLES)]
    _cells(c, size, size, base, (0.9, 1.08), joint=0.006, jcolor=shade(base, 0.7),
           odd=(0.03, odd), z=(-0.3, 0.3), zj=-3.0)
    c.modulate(2.5, 0.05)
    c.modulate(0.4, 0.025)
    c.cracks(c.count(17), 0.05, (3, 8), (0.002, 0.004), shade(base, 0.5), z=-1.0)
    c.scuffs(c.count(200), (0.05, 0.3), (0.003, 0.008), (60, 60, 60, 120))
    c.blotches(c.count(17), (0.1, 0.5), (90, 80, 60), (15, 40))
    c.grit(c.count(1000), (0.002, 0.006), (90, 90, 90), (0.5, 1.5))
    for _ in range(c.count(1.5, 3)):  # mats and rugs
        x, y = c.rand_xy()
        w, h = rng.uniform(0.8, 2.0), rng.uniform(0.6, 1.4)
        col = rand_color(rng, 40, 200)
        c.rect(x, y, w, h, fill=col, outline=shade(col, 0.5), width=0.05, z=6.0, zo=8.0)
        for k in np.arange(0.15, w - 0.1, rng.uniform(0.1, 0.3)):
            c.rect(x + k, y + 0.1, 0.04, h - 0.2, fill=shade(col, 0.8), z=4.5)
    for _ in range(c.count(1.5, 3)):  # tape
        x, y = c.rand_xy()
        L = rng.uniform(1.0, 4.0)
        col = [YELLOW, (40, 90, 170), (210, 60, 50), (230, 230, 230)][int(rng.integers(4))]
        if rng.random() < 0.5:
            c.rect(x, y, L, 0.05, fill=col)
        else:
            c.rect(x, y, 0.05, L, fill=col)
    for _ in range(c.count(28)):  # chair and table legs
        x, y = c.rand_xy()
        a, b = rng.uniform(0.4, 0.7, 2)
        for dx, dy in ((0, 0), (a, 0), (0, b), (a, b)):
            c.ellipse(x + dx, y + dy, 0.015, 0.015, fill=(70, 70, 70, 150))


def tile_concrete_floor(c):
    """Industrial concrete floor: saw-cut joints every 4 m, aisle lines,
    hatched zones, tire marks, stains, stencils, drains."""
    rng = c.rng
    base = c.color
    c.modulate(3.0, 0.08)
    c.modulate(0.5, 0.04)
    _joints(c, 4.0, 4.0, 0.008, shade(base, 0.45), z=-5.0)  # saw cuts
    c.cracks(c.count(6), 0.2, (5, 20), (0.003, 0.008), shade(base, 0.45), z=-2.5)
    c.blotches(c.count(16), (0.2, 1.0), (40, 38, 34), (15, 50))
    c.scuffs(c.count(20), (2.0, 6.0), (0.12, 0.2), (25, 25, 25, 30))  # tires
    c.grit(c.count(6000), (0.003, 0.01), base, (0.6, 1.4), z=(-1.0, 0.5))  # pores, aggregate
    for _ in range(c.count(0.8, 1.2)):  # aisle lines
        y = rng.uniform(0, c.sy)
        if rng.random() < 0.5:
            c.rect(0, y, c.sx, 0.1, fill=YELLOW)
        else:
            c.rect(y, 0, 0.1, c.sy, fill=YELLOW)
    for _ in range(c.count(0.4, 1.0)):  # hatched zones
        x, y = c.rand_xy()
        w, h = rng.uniform(1.5, 3.5), rng.uniform(1.0, 2.5)
        c.rect(x, y, w, h, outline=YELLOW, width=0.08)
        for k in np.arange(0, w + h, 0.4):
            a = (x + min(k, w), y + max(0.0, k - w))
            b = (x + max(0.0, k - h), y + min(k, h))
            c.line([a, b], YELLOW, 0.08)
    for _ in range(c.count(1.2, 2.4)):  # stencils
        word = WORDS[int(rng.integers(len(WORDS)))]
        c.text(*c.rand_xy(), rng.uniform(0.3, 0.6), word, (235, 235, 230))
    for _ in range(c.count(0.4, 1.0)):
        c.arrow(*c.rand_xy(), rng.uniform(1.5, 2.5), 0.15, rng.integers(0, 4) * math.pi / 2,
                (235, 235, 230))
    for _ in range(c.count(1.5, 3)):  # pallet footprints
        x, y = c.rand_xy()
        c.rect(x, y, 1.2, 0.8, fill=(60, 50, 40, 25))
    for _ in range(c.count(0.3, 0.6)):
        c.grate(*c.rand_xy(), 0.4, 0.4, (90, 90, 90))


def tile_greenhouse_floor(c):
    """Greenhouse floor: woven ground cover with a few guide lines, concrete
    and gravel paths, spilled soil, puddles, leaves, fruit and hoses."""
    rng = c.rng
    base = c.color
    c.modulate(1.5, 0.12)
    for _ in range(c.count(2, 4)):  # guide lines of the fabric
        if rng.random() < 0.5:
            c.rect(rng.uniform(0, c.sx), 0, 0.012, c.sy, fill=(150, 160, 150))
        else:
            c.rect(0, rng.uniform(0, c.sy), c.sx, 0.012, fill=(150, 160, 150))
    c.rect(0, rng.uniform(0, c.sy), c.sx, 1.5, fill=(150, 148, 140), z=12.0)  # concrete path
    y = rng.uniform(0, c.sy)
    c.rect(0, y, c.sx, 1.0, fill=(135, 128, 115), z=-5.0)  # gravel path
    for _ in range(int(330 * c.sx)):
        c.ellipse(rng.uniform(0, c.sx), y + rng.uniform(0, 1.0), *(rng.uniform(0.005, 0.02),) * 2,
                  fill=shade((150, 140, 125), rng.uniform(0.6, 1.4)), z=c._z((0.0, 6.0)))
    c.grit(c.count(5500), (0.002, 0.006), base, (0.6, 2.2), z=(-0.5, 0.5))  # weave
    c.blotches(c.count(28), (0.2, 0.8), (80, 60, 40), (40, 110))  # soil
    c.blotches(c.count(7), (0.3, 1.0), (20, 30, 35), (30, 70))  # puddles
    leaves = [(70, 120, 50), (90, 140, 60), (120, 110, 50)]
    c.speckles(c.count(1000), (0.01, 0.04), leaves, z=(0.5, 1.5))
    c.speckles(c.count(100), (0.015, 0.03), [(200, 40, 30), (220, 90, 30)], z=(6.0, 12.0))  # fruit
    for _ in range(c.count(1.5, 3.5)):  # labels and clips
        x, y = c.rand_xy()
        c.rect(x, y, 0.12, 0.04, fill=(240, 240, 235), z=1.0)
    for _ in range(c.count(1.5, 3)):  # hoses
        x, y = c.rand_xy()
        ang = rng.uniform(0, 2 * math.pi)
        pts = [(x, y)]
        for _ in range(12):
            ang += rng.normal(0, 0.3)
            x, y = x + 0.5 * math.cos(ang), y + 0.5 * math.sin(ang)
            pts.append((x, y))
        c.line(pts, (40, 110, 50), 0.025, z=18.0)


WALL_COLORS = [(232, 228, 218), (222, 208, 184), (198, 210, 214)]


def tile_wall_paint(c):
    """Indoor painted wall: posters, framed pictures, notice boards, signs,
    switches and sockets, scuffs, stains and cracks."""
    rng = c.rng
    base = WALL_COLORS[c.variant % len(WALL_COLORS)]
    c.rect(0, 0, c.sx, c.sy, fill=base)
    c.modulate(1.2, 0.04)
    c.modulate(0.25, 0.015)
    c.grit(c.count(9000), (0.002, 0.005), base, (0.8, 1.12))  # paint grain
    c.blotches(c.count(55), (0.1, 0.4), (110, 100, 80), (10, 30))
    c.scuffs(c.count(300), (0.05, 0.25), (0.003, 0.01), (70, 70, 70, 110))
    c.cracks(c.count(28), 0.05, (4, 12), (0.002, 0.004), shade(base, 0.55), z=-1.0)
    c.speckles(c.count(830), (0.002, 0.005), [(90, 90, 90), (150, 140, 120)],
               z=(-1.5, 0.0))  # holes, dirt
    c.posters(c.count(8, 17), 0.8)
    c.posters(c.count(17, 33), 0.25)  # notes and stickers
    for _ in range(c.count(5.5, 11)):  # framed pictures
        x, y = c.rand_xy()
        w, h = rng.uniform(0.4, 1.0), rng.uniform(0.3, 0.8)
        frame = rand_color(rng, 20, 120)
        c.rect(x, y, w, h, fill=frame, z=18.0)
        c.rect(x + 0.04, y + 0.04, w - 0.08, h - 0.08, fill=(235, 232, 225), z=10.0)
        nb = int(rng.integers(2, 5))
        for k in range(nb):
            c.rect(x + 0.08, y + 0.08 + k * (h - 0.16) / nb, w - 0.16, (h - 0.16) / nb,
                   fill=rand_color(rng, 40, 220), z=10.0)
    for _ in range(c.count(1, 3)):  # notice boards
        x, y = c.rand_xy()
        w, h = rng.uniform(0.9, 1.5), rng.uniform(0.6, 1.0)
        c.rect(x, y, w, h, fill=(160, 120, 80), outline=(80, 60, 40), width=0.03, z=12.0,
               zo=16.0)
        for _ in range(int(rng.integers(8, 16))):
            nw, nh = rng.uniform(0.08, 0.25), rng.uniform(0.08, 0.3)
            c.rect(x + rng.uniform(0.03, w - nw - 0.03), y + rng.uniform(0.03, h - nh - 0.03),
                   nw, nh, fill=rand_color(rng, 150, 250), z=12.5)
    for _ in range(c.count(0.5, 2)):  # whiteboards
        x, y = c.rand_xy()
        w, h = rng.uniform(1.2, 2.0), rng.uniform(0.8, 1.2)
        c.rect(x, y, w, h, fill=(245, 245, 245), outline=(150, 150, 155), width=0.025, z=10.0,
               zo=14.0)
        c.scuffs(15, (0.1, 0.4), (0.004, 0.008), (40, 60, 140))
    c.signs(c.count(5.5, 14), (0.1, 0.25), SIGN_STYLES)
    for _ in range(c.count(11, 25)):  # switches and sockets
        x, y = c.rand_xy()
        col = (245, 245, 240) if rng.random() < 0.7 else (60, 60, 60)
        c.rect(x, y, 0.08, 0.08, fill=col, outline=shade(col, 0.6), width=0.004, z=8.0, zo=6.0)
        c.rect(x + 0.025, y + 0.02, 0.03, 0.04, fill=shade(col, 0.75), z=10.0)
    for _ in range(c.count(0.5, 2)):  # clocks
        x, y = c.rand_xy()
        c.ellipse(x, y, 0.15, 0.15, fill=(250, 250, 250), outline=(30, 30, 30), width=0.015,
                  z=30.0, zo=40.0)
        c.line([(x, y), (x + 0.08, y - 0.04)], (20, 20, 20), 0.008, z=32.0)
        c.line([(x, y), (x - 0.02, y + 0.11)], (20, 20, 20), 0.006, z=32.0)
    for _ in range(c.count(3, 8)):  # cable ducts
        x, y = c.rand_xy()
        if rng.random() < 0.5:
            c.rect(x, y, rng.uniform(1.0, 3.0), 0.04, fill=(240, 240, 238), outline=(170, 170, 170),
                   width=0.003, z=15.0, zo=12.0)
        else:
            c.rect(x, y, 0.04, rng.uniform(1.0, 3.0), fill=(240, 240, 238), outline=(170, 170, 170),
                   width=0.003, z=15.0, zo=12.0)


def tile_concrete_wall(c):
    """Concrete wall: precast panels, form-tie holes, run-off streaks, signs,
    pipes, cable trays, cabinets, stencils and graffiti."""
    rng = c.rng
    base = c.color
    c.modulate(2.0, 0.08)
    c.modulate(0.4, 0.04)
    for _ in range(c.count(40)):  # run-off streaks
        x = rng.uniform(0, c.sx)
        y = rng.uniform(0, c.sy)
        c.rect(x, y, rng.uniform(0.05, 0.3), rng.uniform(0.5, 3.0),
               fill=(50, 48, 44, int(rng.integers(10, 35))))
    _joints(c, 2.0, 4.0, 0.02, shade(base, 0.5), z=-8.0)  # panel seams
    for x in np.arange(0.25, c.sx, 0.5):  # form-tie holes
        for y in np.arange(0.5, c.sy, 1.0):
            if rng.random() < 0.85:
                c.ellipse(x, y, 0.012, 0.012, fill=shade(base, 0.45), z=-12.0)
    c.grit(c.count(8000), (0.003, 0.009), base, (0.55, 1.3), z=(-1.5, 0.3))  # pores
    c.cracks(c.count(10), 0.15, (4, 15), (0.003, 0.008), shade(base, 0.45))
    for _ in range(int(rng.integers(2, 4))):  # pipes with brackets
        y = rng.uniform(0, c.sy)
        col = [(160, 40, 35), (200, 200, 200), (90, 90, 95), (210, 170, 40)][int(rng.integers(4))]
        d = rng.uniform(0.05, 0.15)
        c.rect(0, y, c.sx, d, fill=col, z=0.6 * d * 1000)
        c.rect(0, y + d * 0.2, c.sx, d * 0.15, fill=shade(col, 1.3), z=d * 1000)
        for x in np.arange(rng.uniform(0, 1.25), c.sx, 1.25):
            c.rect(x, y - 0.02, 0.04, d + 0.04, fill=(70, 70, 70), z=d * 1000 + 10)
    if rng.random() < 0.7:  # cable tray
        y = rng.uniform(0, c.sy)
        c.rect(0, y, c.sx, 0.1, fill=(150, 152, 155), outline=(90, 90, 95), width=0.01, z=60.0,
               zo=70.0)
        for k in range(5):
            c.line([(0, y + 0.02 + 0.015 * k), (c.sx, y + 0.02 + 0.015 * k)],
                   [(20, 20, 20), (180, 30, 30), (30, 60, 150)][k % 3], 0.008, z=68.0)
    for _ in range(c.count(2, 4)):  # level and zone markers
        x, y = c.rand_xy()
        col = [(200, 40, 35), (30, 70, 150), (30, 120, 60), (230, 180, 30)][int(rng.integers(4))]
        c.ellipse(x, y, 0.45, 0.45, fill=col)
        label = str(int(rng.integers(0, 10))) + 'ABCDE'[int(rng.integers(5))]
        c.text(x - 0.2, y - 0.25, 0.5, label,
               (245, 245, 245))
    c.signs(c.count(3, 6), (0.15, 0.4), SIGN_STYLES)
    for _ in range(c.count(1, 3)):  # cabinets
        x, y = c.rand_xy()
        col = (190, 30, 30) if rng.random() < 0.5 else (170, 170, 165)
        c.rect(x, y, 0.6, 0.8, fill=col, outline=shade(col, 0.5), width=0.02, z=60.0, zo=55.0)
        c.rect(x + 0.1, y + 0.1, 0.4, 0.25, fill=(240, 240, 240), z=58.0)
    for _ in range(c.count(2, 5)):  # stencils
        c.text(*c.rand_xy(), rng.uniform(0.2, 0.5), WORDS[int(rng.integers(len(WORDS)))],
               (30, 30, 30), z=-1.5)
    if c.variant % 2 == 1:
        for _ in range(c.count(12)):  # graffiti
            x, y = c.rand_xy()
            pts = list(np.cumsum(rng.normal(0, 0.25, (8, 2)), axis=0) + (x, y))
            c.line([tuple(p) for p in pts], rand_color(rng), rng.uniform(0.03, 0.1))


def tile_greenhouse_wall(c):
    """Polycarbonate greenhouse wall: whitish panels with aluminum frames,
    dirt, algae, sticky traps, labels, pipes and shade net."""
    rng = c.rng
    c.modulate(1.5, 0.08)
    c.modulate(0.3, 0.03)
    c.blotches(c.count(19), (0.2, 0.8), (90, 110, 70), (20, 50))  # algae
    c.blotches(c.count(23), (0.1, 0.5), (110, 100, 80), (15, 40))  # dirt
    c.speckles(c.count(3900), (0.003, 0.01), [(230, 235, 235), (150, 155, 150)], alpha=140,
               z=(0.2, 0.8))  # drops
    for _ in range(c.count(6)):  # shade net
        x, y = c.rand_xy()
        c.rect(x, y, rng.uniform(1.0, 3.0), rng.uniform(1.0, 2.5), fill=(40, 50, 45, 70), z=1.0)
    for x in np.arange(0, c.sx, 1.0):  # frames
        w = 0.08 if x % 2 < 1e-9 else 0.04
        c.rect(x, 0, w, c.sy, fill=(170, 175, 178), outline=(110, 115, 118), width=0.008,
               z=30.0, zo=26.0)
    for y in np.arange(0, c.sy, 2.0):
        c.rect(0, y, c.sx, 0.06, fill=(170, 175, 178), outline=(110, 115, 118), width=0.008,
               z=25.0, zo=22.0)
        for x in np.arange(0.1, c.sx, 0.5):
            c.ellipse(x, y + 0.03, 0.008, 0.008, fill=(80, 80, 80), z=33.0)
    for _ in range(c.count(9, 19)):  # sticky insect traps
        x, y = c.rand_xy()
        c.rect(x, y, 0.1, 0.25, fill=(240, 220, 40), outline=(150, 130, 20), width=0.004, z=2.0,
               zo=2.0)
        for _ in range(12):
            c.ellipse(x + rng.uniform(0.01, 0.09), y + rng.uniform(0.01, 0.24), 0.003, 0.003,
                      fill=(30, 30, 30))
    for _ in range(c.count(8, 16)):  # labels and tags
        x, y = c.rand_xy()
        c.rect(x, y, 0.15, 0.08, fill=(245, 245, 245), z=0.5)
        c.text(x + 0.015, y + 0.015, 0.05, WORDS[int(rng.integers(len(WORDS)))][:3], (30, 30, 30))
    for _ in range(int(rng.integers(2, 4))):  # pipes and hoses
        y = rng.uniform(0, c.sy)
        c.rect(0, y, c.sx, 0.04, fill=(30, 30, 32), z=30.0)
    for _ in range(c.count(1.5, 3)):  # controller boxes
        x, y = c.rand_xy()
        c.rect(x, y, 0.3, 0.4, fill=(200, 200, 195), outline=(90, 90, 90), width=0.01, z=60.0,
               zo=56.0)
        c.rect(x + 0.05, y + 0.05, 0.2, 0.1, fill=(40, 70, 60), z=62.0)


def tile_ceiling_tiles(c):
    """Suspended ceiling: 0.6 m acoustic tiles in a grid, light panels,
    vents, sprinklers, detectors, stains and replaced tiles."""
    rng = c.rng
    base = c.color
    _cells(c, 0.6, 0.6, base, (0.95, 1.04), joint=0.024, jcolor=(205, 205, 200),
           odd=(0.04, (200, 196, 180)), z=(-0.3, 0.3), zj=6.0)  # the grid hangs below
    c.grit(25000, (0.002, 0.005), base, (0.7, 0.9))  # fissures
    c.modulate(2.0, 0.04)
    c.blotches(15, (0.1, 0.3), (150, 120, 60), (20, 50))  # water stains
    for _ in range(int(rng.integers(10, 16))):  # light panels
        i, j = rng.integers(0, int(c.sx / 0.6), 2)
        x, y = i * 0.6 + 0.012, j * 0.6 + 0.012
        w = 0.576 if rng.random() < 0.5 else 1.176
        c.rect(x, y, w, 0.576, fill=(250, 250, 245), outline=(160, 160, 160), width=0.02, z=2.0,
               zo=6.0)
        for k in np.arange(0.05, w, 0.05):
            c.line([(x + k, y + 0.03), (x + k, y + 0.546)], (225, 225, 222), 0.004, z=3.0)
    for _ in range(int(rng.integers(4, 8))):  # vents: stepped louvers
        i, j = rng.integers(0, int(c.sx / 0.6), 2)
        x, y = i * 0.6 + 0.3, j * 0.6 + 0.3
        for n, r in enumerate((0.27, 0.2, 0.13, 0.06)):
            c.rect(x - r, y - r, 2 * r, 2 * r, fill=(215, 215, 212), outline=(120, 120, 120),
                   width=0.006, z=-2.0 - 6.0 * n, zo=2.0 - 6.0 * n)
    for _ in range(int(rng.integers(15, 30))):  # sprinklers and detectors
        x, y = c.rand_xy()
        r = 0.025 if rng.random() < 0.7 else 0.06
        c.ellipse(x, y, r, r, fill=(235, 235, 235), outline=(100, 100, 100), width=0.005,
                  z=300 * r, zo=200 * r)
        c.ellipse(x, y, r * 0.3, r * 0.3, fill=(180, 40, 30) if r < 0.05 else (60, 60, 60),
                  z=400 * r)
    c.signs(int(rng.integers(1, 3)), (0.12, 0.2), SIGN_STYLES[1:2])


def tile_concrete_ceiling(c):
    """Bare concrete slab seen from below: formwork panel seams and tie holes,
    stains, cracks, sprinkler pipes, conduits and junction boxes."""
    rng = c.rng
    base = c.color
    c.modulate(2.0, 0.08)
    c.modulate(0.4, 0.04)
    _joints(c, 2.0, 1.0, 0.01, shade(base, 0.6), z=-4.0)  # formwork panel seams
    for x in np.arange(0.5, c.sx, 1.0):  # form-tie holes
        for y in np.arange(0.5, c.sy, 1.0):
            if rng.random() < 0.6:
                c.ellipse(x, y, 0.012, 0.012, fill=shade(base, 0.5), z=-10.0)
    c.grit(c.count(8000), (0.003, 0.009), base, (0.6, 1.3), z=(-1.5, 0.3))  # pores
    c.cracks(c.count(8), 0.15, (4, 15), (0.003, 0.008), shade(base, 0.45))
    c.blotches(c.count(10), (0.3, 1.2), (110, 100, 80), (15, 45))  # water stains
    c.blotches(c.count(6), (0.2, 0.6), (235, 235, 225), (20, 50))  # efflorescence
    for _ in range(int(rng.integers(1, 3))):  # sprinkler pipes with heads
        x = rng.uniform(0, c.sx)
        c.rect(x, 0, 0.06, c.sy, fill=(180, 35, 30), z=120.0)
        for y in np.arange(rng.uniform(0, 3), c.sy, 3.0):
            c.ellipse(x + 0.03, y, 0.04, 0.04, fill=(200, 160, 40), z=135.0)
    for _ in range(int(rng.integers(3, 6))):  # conduits
        y = rng.uniform(0, c.sy)
        d = rng.uniform(0.02, 0.04)
        c.rect(0, y, c.sx, d, fill=(150, 152, 150), z=1000 * d)
        for x in np.arange(rng.uniform(0, 1.5), c.sx, 1.5):  # clamps
            c.rect(x, y - 0.01, 0.02, d + 0.02, fill=(90, 90, 90), z=1000 * d + 5)
        if rng.random() < 0.6:  # junction box
            x = rng.uniform(0, c.sx - 0.15)
            c.rect(x, y - 0.05, 0.15, 0.15, fill=(120, 122, 120), outline=(70, 70, 70),
                   width=0.01, z=70.0, zo=65.0)


def tile_metal_ceiling(c):
    """Industrial roof seen from below: corrugated sheet in panels, purlins,
    skylights, high-bay lamps, sprinkler pipes, ducts and cable trays."""
    rng = c.rng
    base = c.color
    for x in np.arange(0, c.sx, 0.25):  # ribs (troughs of the sheet)
        c.rect(x, 0, 0.08, c.sy, fill=shade(base, 0.85), z=-20.0)
    for y in np.arange(0, c.sy, 2.0):  # sheet laps
        c.rect(0, y, c.sx, 0.015, fill=shade(base, 0.6), z=-3.0)
    c.modulate(3.0, 0.1)
    for _ in range(int(rng.integers(3, 6))):  # insulation panels
        x, y = c.rand_xy()
        c.rect(x, y, rng.uniform(2.0, 5.0), rng.uniform(1.0, 3.0), fill=(225, 222, 210),
               outline=(150, 150, 140), width=0.02, z=30.0, zo=26.0)
    for x in np.arange(rng.uniform(0, 1), c.sx, 4.0):  # purlins
        c.rect(x, 0, 0.15, c.sy, fill=(70, 75, 82), z=150.0)
    for _ in range(int(rng.integers(1, 3))):  # skylights
        x, y = c.rand_xy()
        c.rect(x, y, 1.0, 3.0, fill=(240, 245, 250), outline=(80, 80, 85), width=0.05, z=-15.0,
               zo=5.0)
    for _ in range(int(rng.integers(5, 9))):  # lamps
        x, y = c.rand_xy()
        c.ellipse(x, y, 0.25, 0.25, fill=(60, 60, 65), z=300.0)
        c.ellipse(x, y, 0.18, 0.18, fill=(255, 252, 235), z=290.0)
    for _ in range(int(rng.integers(1, 3))):  # sprinkler pipes
        y = rng.uniform(0, c.sy)
        c.rect(0, y, c.sx, 0.06, fill=(180, 35, 30), z=120.0)
        for x in np.arange(rng.uniform(0, 3), c.sx, 3.0):
            c.ellipse(x, y + 0.03, 0.04, 0.04, fill=(200, 160, 40), z=135.0)
    if rng.random() < 0.8:  # a duct
        y = rng.uniform(0, c.sy)
        c.rect(0, y, c.sx, 0.6, fill=(185, 188, 192), outline=(120, 122, 125), width=0.02,
               z=250.0, zo=240.0)
        for x in np.arange(0, c.sx, 1.5):
            c.rect(x, y, 0.04, 0.6, fill=(140, 142, 145), z=262.0)
    c.grit(6000, (0.004, 0.012), base, (0.6, 1.3))
    c.blotches(20, (0.3, 1.0), (60, 50, 40), (15, 40))


def tile_roof(c):
    """Flat roof seen from above: bitumen membrane strips with gravel and
    patches, drains, vent pipes, skylights and HVAC units."""
    rng = c.rng
    base = c.color
    c.modulate(2.0, 0.1)
    for y in np.arange(0, c.sy, 1.0):  # membrane seams
        c.rect(0, y, c.sx, 0.04, fill=shade(base, 1.25), z=3.0)
    c.grit(c.count(12000), (0.004, 0.01), (150, 145, 135), (0.6, 1.3), z=(0.0, 3.0))  # gravel
    c.blotches(c.count(10), (0.3, 1.5), (40, 40, 40), (20, 60))  # dried puddles
    for _ in range(c.count(2, 4)):  # patches
        x, y = c.rand_xy()
        c.rect(x, y, rng.uniform(0.5, 1.5), rng.uniform(0.5, 1.2), fill=shade(base, 0.8), z=4.0)
    for _ in range(c.count(1, 2)):  # HVAC units with a fan
        x, y = c.rand_xy()
        w, h = rng.uniform(1.0, 2.0), rng.uniform(0.8, 1.5)
        c.rect(x, y, w, h, fill=(175, 178, 180), outline=(110, 110, 112), width=0.03, z=400.0,
               zo=380.0)
        c.ellipse(x + w / 2, y + h / 2, 0.3, 0.3, fill=(60, 62, 64), z=380.0)
    for _ in range(c.count(2, 5)):  # vent pipes
        x, y = c.rand_xy()
        c.ellipse(x, y, 0.06, 0.06, fill=(130, 130, 130), outline=(60, 60, 60), width=0.01,
                  z=300.0)
    for _ in range(c.count(0.5, 1.5)):  # skylights
        x, y = c.rand_xy()
        c.rect(x, y, 1.2, 1.2, fill=(150, 175, 195), outline=(90, 90, 95), width=0.06, z=150.0,
               zo=160.0)
    for _ in range(c.count(1, 2)):  # drains
        c.grate(*c.rand_xy(), 0.3, 0.3, (40, 40, 40))


def tile_tunnel_wall(c):
    """Road tunnel lining: concrete segments, soot, cable trays, emergency
    signs and cabinets, distance plates and reflectors."""
    rng = c.rng
    base = c.color
    c.modulate(3.0, 0.12)
    c.modulate(0.5, 0.05)
    c.blotches(15, (0.3, 1.5), (30, 28, 26), (15, 40))  # soot
    _joints(c, 6.0, c.sy, 0.03, shade(base, 0.45), z=-10.0)  # segment joints
    c.grit(12000, (0.003, 0.01), base, (0.55, 1.3), z=(-1.5, 0.3))
    c.cracks(10, 0.2, (4, 15), (0.003, 0.01), shade(base, 0.4))
    for _ in range(3):  # cable trays and cables
        y = rng.uniform(0, c.sy)
        c.rect(0, y, c.sx, 0.12, fill=(120, 122, 125), outline=(70, 70, 72), width=0.01, z=80.0,
               zo=85.0)
        for x in np.arange(0, c.sx, 1.0):
            c.rect(x, y - 0.03, 0.05, 0.18, fill=(60, 60, 62), z=100.0)
    for y0 in rng.uniform(0, c.sy, 2):  # reflectors
        for x in np.arange(rng.uniform(0, 2.0), c.sx, 2.0):
            c.rect(x, y0, 0.1, 0.05, fill=(250, 250, 240) if rng.random() < 0.5 else (240, 160, 30),
                   z=10.0)
    for _ in range(int(rng.integers(1, 3))):  # emergency signs and cabinets
        x, y = c.rand_xy()
        c.rect(x, y, 0.8, 0.4, fill=(30, 130, 60), z=5.0)
        c.text(x + 0.1, y + 0.1, 0.2, 'EXIT', (245, 245, 245), z=6.0)
        x, y = c.rand_xy()
        c.rect(x, y, 0.7, 1.0, fill=(230, 120, 30), outline=(120, 60, 20), width=0.02, z=60.0,
               zo=56.0)
        c.text(x + 0.12, y + 0.35, 0.25, 'SOS', (245, 245, 245), z=61.0)
    for _ in range(2):  # distance plates
        x, y = c.rand_xy()
        c.rect(x, y, 0.5, 0.3, fill=(245, 245, 245), outline=(30, 30, 30), width=0.015, z=3.0,
               zo=4.0)
        c.text(x + 0.07, y + 0.07, 0.16, f'{int(rng.integers(0, 999)):03d}', (20, 20, 20), z=4.0)


def tile_facade_brick(c):
    """Brick facade: bricks with per-brick shades, windows, signs, posters,
    stains and grime."""
    rng = c.rng
    base = (150, 80, 60)
    bw, bh, m = 0.24, 0.0725, 0.01  # brick and joint, 8 m / 32 = 0.25, 8 m / 96 = 0.0833
    jc = (175, 170, 160)
    c.rect(0, 0, c.sx, c.sy, fill=jc, z=-8.0)  # mortar
    for j, y in enumerate(np.arange(0, c.sy - 1e-9, bh + m + 0.0008)):
        off = (j % 2) * (bw + m) / 2
        for x in np.arange(0, c.sx - 1e-9, bw + m):
            c.rect(x + off, y, bw, bh, fill=shade(base, rng.uniform(0.7, 1.25)),
                   z=c._z((-1.0, 1.0)))
    c.modulate(2.0, 0.1)
    for fy in range(2):  # windows: two floors of three
        for fx in range(3):
            c.window(0.6 + fx * 2.66 + rng.uniform(-0.1, 0.1), 0.9 + fy * 4.0, 1.2, 1.5)
    c.grit(3000, (0.006, 0.015), (90, 60, 50), (0.5, 1.2), z=(-1.5, 0.0))
    c.blotches(20, (0.3, 1.0), (40, 35, 30), (15, 40))
    c.posters(4, 0.9)
    c.posters(12, 0.3)
    c.signs(2, (0.2, 0.4), SIGN_STYLES)


def tile_facade_concrete(c):
    """Concrete facade: panels with bolts, windows, signs, stains, cracks."""
    rng = c.rng
    base = c.color
    c.modulate(2.0, 0.1)
    _joints(c, 2.0, 2.0, 0.02, shade(base, 0.48), z=-8.0)
    for x in np.arange(0, c.sx, 2.0):
        for y in np.arange(0, c.sy, 2.0):
            for bx, by in ((0.1, 0.1), (1.9, 0.1), (0.1, 1.9), (1.9, 1.9)):
                c.ellipse(x + bx, y + by, 0.025, 0.025, fill=shade(base, 0.35), z=5.0)
    for fy in range(2):
        for fx in range(2):
            c.window(1.2 + fx * 4.0 + rng.uniform(-0.1, 0.1), 1.2 + fy * 4.0, 1.6, 1.3)
    c.grit(8000, (0.005, 0.015), base, (0.5, 1.3), z=(-1.0, 0.3))
    c.cracks(30, 0.12, (4, 12), (0.004, 0.01), (70, 68, 64))
    c.blotches(30, (0.3, 1.2), (40, 38, 34), (15, 40))
    c.posters(3, 1.2)
    c.signs(3, (0.2, 0.5), SIGN_STYLES)


@dataclass(frozen=True)
class Tile:
    size: tuple  # repeat size in the world (along the image width, height) [m]
    px: tuple  # image size (width, height) [px], same scale on both axes
    variants: int
    color: tuple  # base color
    draw: object  # draw(canvas)
    on: str = 'floor'  # 'floor', 'wall' or 'ceiling' (see make_tile())
    normal_div: int = 1  # the normal map has 1/normal_div of the pixels per side


# Repeat sizes: large, so that a view rarely shows a detail twice; walls are
# 3 m (indoor) to 8 m tall, which bounds their vertical repeat.
TILES = {
    'asphalt': Tile((32, 32), (4096, 4096), 2, (62, 64, 68), tile_asphalt, normal_div=2),
    'parking': Tile((32, 32), (4096, 4096), 2, (70, 71, 74), tile_parking, normal_div=2),
    'paving': Tile((16, 16), (2048, 2048), 2, (170, 166, 158), tile_paving),
    'floor_tiles': Tile((16, 16), (2048, 2048), 3, (196, 194, 186), tile_floor_tiles),
    'concrete_floor': Tile((32, 32), (4096, 4096), 1, (150, 150, 144), tile_concrete_floor,
                           normal_div=2),
    'greenhouse_floor': Tile((12, 12), (2048, 2048), 1, (52, 56, 54), tile_greenhouse_floor),
    'wall_paint': Tile((12, 3), (2048, 512), 3, (232, 228, 218), tile_wall_paint, 'wall',
                       normal_div=2),
    'concrete_wall': Tile((16, 8), (2048, 1024), 2, (165, 163, 156), tile_concrete_wall, 'wall'),
    'greenhouse_wall': Tile((12, 6), (2048, 1024), 1, (212, 218, 216), tile_greenhouse_wall,
                            'wall'),
    'ceiling_tiles': Tile((12, 12), (2048, 2048), 1, (232, 230, 222), tile_ceiling_tiles,
                          'ceiling'),
    'metal_ceiling': Tile((16, 16), (2048, 2048), 1, (176, 180, 184), tile_metal_ceiling,
                          'ceiling'),
    'concrete_ceiling': Tile((16, 16), (2048, 2048), 1, (150, 150, 146), tile_concrete_ceiling,
                             'ceiling'),
    # Blocks only (tunnel walls, facades and roofs):
    'roof': Tile((16, 16), (2048, 2048), 1, (72, 72, 74), tile_roof),
    'tunnel_wall': Tile((12, 12), (2048, 2048), 1, (160, 156, 148), tile_tunnel_wall, 'wall'),
    'facade_brick': Tile((8, 8), (2048, 2048), 1, (150, 80, 60), tile_facade_brick, 'wall'),
    'facade_concrete': Tile((8, 8), (2048, 2048), 1, (170, 168, 160), tile_facade_concrete, 'wall'),
}

# Palette size of the tile PNGs (smaller files, no visible loss).
TILE_COLORS = 256


# Normal maps: the height map is softened by a Gaussian of NORMAL_BLUR pixels
# (rounded edges) and its slopes, at true scale, clipped to NORMAL_MAX_SLOPE.
# Large tiles, tiles used by many planes (GPU memory) and terrains have
# coarser normal maps than albedo (repository size): terrains at least
# GROUND_NORMAL_PX m per pixel and at most GROUND_NORMAL_MAX pixels.
NORMAL_BLUR = 0.7
NORMAL_MAX_SLOPE = 3.0
NORMAL_STRENGTH = 2.5  # slopes exaggerated: details narrower than a pixel lose depth
GROUND_NORMAL_PX = 0.25
GROUND_NORMAL_MAX = 2.5e6


def downsample(h, fr, fc):
    """Mean of fr x fc pixel blocks (edges replicated up to whole blocks)."""
    pr, pc = -h.shape[0] % fr, -h.shape[1] % fc
    h = np.pad(h, ((0, pr), (0, pc)), mode='edge')
    return h.reshape(h.shape[0] // fr, fr, h.shape[1] // fc, fc).mean(axis=(1, 3))


def tile_file(family, variant, normal=False):
    return f'{family}_{variant}_normal.png' if normal else f'{family}_{variant}.png'


def normal_map(h, px_mm, wrap=True):
    """OpenGL normal map (RGB, green towards the image top, as MVSim expects)
    of a height map h [mm] with pixels of px_mm = (along rows, along
    columns) mm. wrap: seamless (tiles)."""
    h = gaussian_filter(np.asarray(h, dtype=np.float64), NORMAL_BLUR,
                        mode='wrap' if wrap else 'nearest')
    if wrap:
        d_row = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) / (2 * px_mm[0])
        d_col = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) / (2 * px_mm[1])
    else:
        d_row, d_col = np.gradient(h, px_mm[0], px_mm[1])
    k = NORMAL_STRENGTH
    nx = np.clip(-k * d_col, -NORMAL_MAX_SLOPE, NORMAL_MAX_SLOPE)
    ny = np.clip(k * d_row, -NORMAL_MAX_SLOPE, NORMAL_MAX_SLOPE)  # image up = -rows
    nz = 1.0 / np.sqrt(nx * nx + ny * ny + 1.0)
    n = np.stack([nx * nz, ny * nz, nz], axis=-1)
    return Image.fromarray(np.round(n * 127.5 + 127.5).astype(np.uint8), 'RGB')


def make_tile(family, variant):
    """One tile: (albedo as a palette image, normal map), from seeds of its
    name, for MVSim's planes. Walls show it as drawn. Ceilings are drawn as
    seen from below, but horizontal planes face +z: seen from below, they
    show the image mirrored and the relief inverted, so both are undone."""
    t = TILES[family]
    rng = np.random.default_rng(_hash(f'{family}/{variant}'))
    c = Canvas(t.size, t.px, t.color, rng, variant, hseed=_hash(f'{family}/{variant}/relief'))
    t.draw(c)
    img, h = c.img, np.asarray(c.hmap)
    if t.on == 'ceiling':
        img, h = img.transpose(Image.Transpose.FLIP_TOP_BOTTOM), -h[::-1]
    albedo = img.quantize(colors=TILE_COLORS, method=Image.Quantize.MEDIANCUT,
                          dither=Image.Dither.NONE)
    f = t.normal_div
    px_mm = 1000.0 / c.k * f
    return albedo, normal_map(downsample(h, f, f), (px_mm, px_mm))


# ---------------------------------------------------------------------------
# Grounds: painted in world coordinates (vectorized, any resolution).

def _hash01(ix, iy, seed):
    """Uniform [0, 1) hash of integer lattice coordinates (murmur3 finalizer)."""
    m = np.uint64(0xffffffff)
    h = ((ix.astype(np.uint64) * np.uint64(0x9E3779B1))
         ^ (iy.astype(np.uint64) * np.uint64(0x85EBCA77)))
    h = (h ^ np.uint64(seed & 0xffffffff)) & m
    h ^= h >> np.uint64(16)
    h = (h * np.uint64(0x85EBCA6B)) & m
    h ^= h >> np.uint64(13)
    h = (h * np.uint64(0xC2B2AE35)) & m
    h ^= h >> np.uint64(16)
    return h.astype(np.float64) / 4294967296.0


def value_noise(X, Y, cell, seed):
    """Smooth noise in [0, 1] with blobs of about `cell` m."""
    gx, gy = X / cell, Y / cell
    ix, iy = np.floor(gx), np.floor(gy)
    fx, fy = gx - ix, gy - iy
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
    ix, iy = ix.astype(np.int64), iy.astype(np.int64)
    v00, v10 = _hash01(ix, iy, seed), _hash01(ix + 1, iy, seed)
    v01, v11 = _hash01(ix, iy + 1, seed), _hash01(ix + 1, iy + 1, seed)
    return (v00 * (1 - fx) + v10 * fx) * (1 - fy) + (v01 * (1 - fx) + v11 * fx) * fy


def fbm(X, Y, cell, seed, octaves=4):
    """Fractal noise in about [0, 1]: octaves of value noise, each on a
    rotated lattice (no axis-aligned artifacts)."""
    total, norm, amp = 0.0, 0.0, 1.0
    for o in range(octaves):
        a = 0.7 * o + 0.3
        c, s = math.cos(a), math.sin(a)
        total = total + amp * value_noise(c * X - s * Y, s * X + c * Y, cell / 2 ** o,
                                          seed + 101 * o)
        norm += amp
        amp *= 0.5
    return total / norm


def scatter(X, Y, cell, seed, density, size, aspect=(1.0, 1.0), kind='ellipse'):
    """Shapes scattered on a jittered lattice of `cell` m (at most one per
    cell, present with probability `density`), of half-size `size` = (min,
    max) m (<= cell / 4), random aspect ratio and orientation. Returns the
    mask, a per-shape random value in [0, 1) (to pick colors) and the
    normalized squared distance to the shape center (0 at the center, 1 at
    the border; for relief profiles)."""
    ix = np.floor(X / cell).astype(np.int64)
    iy = np.floor(Y / cell).astype(np.int64)
    h = [_hash01(ix, iy, seed + 7919 * k) for k in range(6)]
    r = size[0] + (size[1] - size[0]) * h[2]
    span = cell - 2 * size[1]
    cx = (ix + h[0] * span / cell) * cell + size[1]
    cy = (iy + h[1] * span / cell) * cell + size[1]
    ang = 2 * math.pi * h[3]
    dx, dy = X - cx, Y - cy
    u = dx * np.cos(ang) + dy * np.sin(ang)
    v = -dx * np.sin(ang) + dy * np.cos(ang)
    rv = r * (aspect[0] + (aspect[1] - aspect[0]) * h[4])
    if kind == 'rect':
        q = np.maximum(np.abs(u) / r, np.abs(v) / rv) ** 2
    else:
        q = (u / r) ** 2 + (v / rv) ** 2
    return (q < 1.0) & (h[5] < density), _hash01(ix, iy, seed + 31337), q


def _layer(rgb, hm, X, Y, res, colors, cell, seed, density, size, aspect=(1.0, 1.0),
           kind='ellipse', z=0.0):
    """Paints scattered shapes (see scatter()) with one of `colors` each, and
    raises them by up to `z` mm in the height map hm (domes; None: no
    relief); skipped if they would be smaller than about two pixels of `res`
    m."""
    if 2 * size[1] < 2 * res:
        return
    mask, pick, q = scatter(X, Y, cell, seed, density, size, aspect, kind)
    idx = np.minimum((pick * len(colors)).astype(int), len(colors) - 1)
    for k, col in enumerate(colors):
        rgb[mask & (idx == k)] = col
    if hm is not None:
        hm[mask] += z * (1.0 - q[mask])


def _relief(hm, X, Y, cell, seed, amp):
    """Gentle random relief of about +-amp mm with bumps of `cell` m."""
    if hm is not None:
        hm += 2.0 * amp * (fbm(X, Y, cell, seed, 2) - 0.5)


def ground_grass(X, Y, rgb, hm, res, seed):
    """Meadow: lush, mown and dry zones, worn paths, bare patches, tufts,
    clumps, flowers, stones and molehills. Relief: gentle bumps, sunken
    paths and bare patches, raised tufts, stones and molehills."""
    z = fbm(X, Y, 40.0, seed)
    rgb[:] = (112, 140, 76)
    rgb[z > 0.56] = (96, 128, 66)
    rgb[z < 0.42] = (138, 150, 88)
    rgb[z < 0.34] = (160, 156, 104)
    _relief(hm, X, Y, 1.0, seed + 7, 25.0)
    p = fbm(X, Y, 25.0, seed + 1, 3)
    path = np.abs(p - 0.5) < 0.012
    rgb[path] = (140, 122, 88)  # worn paths
    d = fbm(X, Y, 3.0, seed + 2, 3)
    bare = d > 0.72
    rgb[bare] = (128, 110, 78)  # bare patches
    if hm is not None:
        hm[path] -= 40.0
        hm[bare] -= 15.0
    _layer(rgb, hm, X, Y, res, [(76, 108, 52), (150, 160, 96), (86, 120, 58)],
           0.6, seed + 3, 0.8, (0.06, 0.14), (0.4, 1.0), z=40.0)  # tufts
    _layer(rgb, hm, X, Y, res, [(70, 100, 50), (176, 170, 120), (200, 196, 160)],
           1.3, seed + 4, 0.5, (0.1, 0.3), (0.5, 1.0), z=60.0)  # clumps, flowers
    _layer(rgb, hm, X, Y, res, [(150, 146, 136), (120, 116, 108)],
           2.5, seed + 5, 0.3, (0.08, 0.3), (0.5, 0.9), 'rect', z=70.0)  # stones
    _layer(rgb, hm, X, Y, res, [(104, 84, 60)], 9.0, seed + 6, 0.25, (0.25, 0.45),
           z=150.0)  # molehills


def ground_forest_floor(X, Y, rgb, hm, res, seed):
    """Forest floor: leaf litter, moss, needles and dark soil zones, leaves,
    twigs, stones and fern patches. Relief: litter bumps, moss cushions,
    raised leaves, twigs, stones and ferns."""
    z = fbm(X, Y, 18.0, seed)
    rgb[:] = (112, 92, 62)
    rgb[z > 0.58] = (82, 102, 56)  # moss
    rgb[z < 0.40] = (132, 104, 68)  # needles
    rgb[z < 0.32] = (74, 62, 46)  # soil
    _relief(hm, X, Y, 0.8, seed + 7, 30.0)
    if hm is not None:
        hm[z > 0.58] += 15.0
        hm[z < 0.32] -= 10.0
    d = fbm(X, Y, 2.5, seed + 1, 3)
    rgb[d > 0.70] = (96, 76, 52)
    rgb[d < 0.25] = (92, 112, 60)
    _layer(rgb, hm, X, Y, res, [(160, 110, 50), (140, 80, 40), (180, 150, 70), (90, 70, 45)],
           0.3, seed + 2, 0.8, (0.03, 0.07), (0.4, 0.8), z=10.0)  # leaves
    _layer(rgb, hm, X, Y, res, [(70, 52, 36), (120, 96, 70)],
           1.6, seed + 3, 0.5, (0.2, 0.4), (0.06, 0.12), 'rect', z=30.0)  # twigs
    _layer(rgb, hm, X, Y, res, [(140, 138, 130), (100, 100, 96)],
           2.0, seed + 4, 0.35, (0.1, 0.35), (0.6, 1.0), 'rect', z=80.0)  # stones
    _layer(rgb, hm, X, Y, res, [(70, 110, 50)], 3.0, seed + 5, 0.3, (0.3, 0.7), (0.5, 1.0),
           z=100.0)  # ferns


def ground_rocky(X, Y, rgb, hm, res, seed):
    """Rough ground: dry earth, dark soil, gravel and dry grass zones, crack
    lines, rocks, pebbles and shrubs. Relief: bumps, deep cracks, raised
    pebbles, rocks and shrubs."""
    z = fbm(X, Y, 30.0, seed)
    rgb[:] = (164, 146, 112)
    rgb[z > 0.58] = (130, 112, 84)
    rgb[z < 0.40] = (150, 148, 138)  # gravel
    _relief(hm, X, Y, 1.5, seed + 7, 40.0)
    g = fbm(X, Y, 8.0, seed + 1, 3)
    rgb[(g > 0.66) & (z > 0.45)] = (150, 150, 92)  # dry grass
    c = fbm(X, Y, 4.0, seed + 2, 3)
    crack = np.abs(c - 0.5) < 0.01
    rgb[crack] = (96, 82, 62)  # cracks
    if hm is not None:
        hm[crack] -= 50.0
    _layer(rgb, hm, X, Y, res, [(120, 116, 108), (180, 172, 156), (100, 90, 74)],
           0.5, seed + 3, 0.7, (0.03, 0.1), (0.5, 1.0), 'rect', z=30.0)  # pebbles
    _layer(rgb, hm, X, Y, res, [(110, 108, 104), (150, 146, 138), (84, 80, 76)],
           2.2, seed + 4, 0.45, (0.15, 0.5), (0.5, 1.0), 'rect', z=150.0)  # rocks
    _layer(rgb, hm, X, Y, res, [(120, 126, 70), (170, 160, 100)],
           1.2, seed + 5, 0.4, (0.08, 0.2), (0.3, 0.7), z=200.0)  # shrubs


GROUNDS = {'grass': ground_grass, 'forest_floor': ground_forest_floor, 'rocky': ground_rocky}


# ---------------------------------------------------------------------------
# Detail tiles of the grounds: small seamless tiles repeated over a terrain on
# top of its ground texture (MVSim <detail_texture>: the ground color times
# 2 * value / 255), for sharp images within a few meters of the cameras, where
# the ground texture pixels (5 to 12.5 cm) are too coarse. Gray around 128
# (mean luminance 128, so the brightness is kept) with faint tints, and a
# normal map at half the resolution. Detail tiles do not change the ground texture of the release.

@dataclass(frozen=True)
class DetailTile:
    size: float  # repeat size [m] along X and Y
    px: int  # image size [px] per side
    draw: object  # draw(canvas)


def detail_grass(c):
    """Grass seen up close: blades in several shades, dry blades, soil
    specks and small pebbles. Relief: raised blades and pebbles."""
    rng = c.rng
    c.modulate(0.3, 0.08)
    c.speckles(3000, (0.001, 0.003), [(80, 72, 60), (100, 90, 74)], alpha=200, z=-0.5)  # soil
    for _ in range(9000):  # blades
        x, y = c.rand_xy()
        a = rng.uniform(0, 2 * math.pi)
        n = rng.uniform(0.02, 0.06)
        k = rng.uniform(0.75, 1.3)
        col = (int(118 * k), int(140 * k), int(110 * k)) if rng.random() < 0.85 else \
            (int(150 * k), int(140 * k), int(110 * k))  # dry
        c.line([(x, y), (x + n * math.cos(a), y + n * math.sin(a))], col,
               rng.uniform(0.0012, 0.0025), z=rng.uniform(1.0, 3.0))
    c.grit(150, (0.002, 0.006), (130, 126, 118), (0.7, 1.2), z=(1.5, 4.0))  # pebbles


def detail_forest_floor(c):
    """Forest floor up close: leaf fragments, needles, twigs, moss tufts and
    soil specks. Relief: raised leaves, twigs and moss."""
    rng = c.rng
    c.modulate(0.25, 0.1)
    c.speckles(3000, (0.001, 0.003), [(90, 80, 70), (70, 64, 58)], alpha=210, z=-0.5)  # soil
    for _ in range(1500):  # leaf fragments
        x, y = c.rand_xy()
        r = rng.uniform(0.006, 0.02)
        k = rng.uniform(0.7, 1.35)
        c.ellipse(x, y, r, r * rng.uniform(0.4, 0.8),
                  fill=(int(140 * k), int(122 * k), int(100 * k)), z=rng.uniform(0.5, 2.0))
    for _ in range(4000):  # needles
        x, y = c.rand_xy()
        a = rng.uniform(0, 2 * math.pi)
        n = rng.uniform(0.02, 0.05)
        k = rng.uniform(0.7, 1.3)
        c.line([(x, y), (x + n * math.cos(a), y + n * math.sin(a))],
               (int(150 * k), int(124 * k), int(96 * k)), 0.0012, z=1.0)
    for _ in range(60):  # twigs
        x, y = c.rand_xy()
        a = rng.uniform(0, 2 * math.pi)
        n = rng.uniform(0.05, 0.2)
        c.line([(x, y), (x + n * math.cos(a), y + n * math.sin(a))], (96, 82, 70),
               rng.uniform(0.003, 0.008), z=rng.uniform(3.0, 6.0))
    c.grit(400, (0.004, 0.012), (112, 132, 104), (0.8, 1.2), z=(1.0, 3.0))  # moss tufts


def detail_rocky(c):
    """Dry rough ground up close: gravel and grit in several shades, dust and
    fine cracks. Relief: raised stones, sunken cracks."""
    c.modulate(0.3, 0.1)
    c.speckles(5000, (0.0008, 0.002), [(110, 104, 96), (150, 144, 134)], alpha=200)  # dust
    c.grit(2500, (0.002, 0.006), (128, 124, 118), (0.6, 1.45), z=(1.0, 3.0))  # grit
    c.grit(500, (0.006, 0.018), (132, 128, 122), (0.65, 1.4), z=(3.0, 8.0))  # stones
    c.cracks(25, 0.01, (5, 15), (0.0008, 0.002), (96, 90, 82), z=-2.0)


# Saturation of the detail tiles relative to their drawing (they modulate the
# ground color, so strong tints would shift it).
DETAIL_SATURATION = 0.5

DETAILS = {
    'grass': DetailTile(1.5, 1536, detail_grass),
    'forest_floor': DetailTile(1.5, 1536, detail_forest_floor),
    'rocky': DetailTile(1.5, 1536, detail_rocky),
}


def detail_file(family, normal=False):
    return f'{family}_detail_normal.png' if normal else f'{family}_detail.png'


def make_detail(family):
    """(detail image, normal map) of a ground family, seeded by its name."""
    d = DETAILS[family]
    rng = np.random.default_rng(_hash(f'{family}/detail'))
    c = Canvas((d.size, d.size), (d.px, d.px), (128, 128, 128), rng,
               hseed=_hash(f'{family}/detail/relief'))
    d.draw(c)
    a = np.asarray(c.img, dtype=np.float64)
    y = a @ (0.2126, 0.7152, 0.0722)
    a = y[..., None] + DETAIL_SATURATION * (a - y[..., None])  # faint tints only
    a *= 128.0 / y.mean()  # keep the ground brightness
    img = Image.fromarray(np.clip(np.round(a), 0, 255).astype(np.uint8))
    px_mm = 2000.0 * d.size / d.px  # normal map at half the resolution
    return img, normal_map(downsample(np.asarray(c.hmap), 2, 2), (px_mm, px_mm))

# Pixel size of a ground texture: the finest step of GROUND_RES that keeps it
# within GROUND_MAX_PX pixels per side.
GROUND_RES = (0.05, 0.075, 0.1, 0.125, 0.15, 0.2, 0.25, 0.5, 1.0)
GROUND_MAX_PX = 4096


# ---------------------------------------------------------------------------
class Textures:
    """Textures of one world: the tile of each plane, from its semantic class,
    as XML tags, and the ground painter of its terrain. `prefix`: path of the
    tile directory as seen from the world XML."""

    def __init__(self, world, prefix=TILE_PREFIX):
        self.world = world
        self.prefix = prefix
        self.families = dict(CLASS_TEXTURES, **THEMES.get(world, {}))
        self.used = set()  # tile files referenced

    def family(self, label):
        return self.families.get(CLASS_NAMES.get(label))

    def tags(self, label, key, normal_map=True):
        """Texture tags of a primitive of class `label`; `key` (its XML)
        picks the variant. Empty if its class has no tile."""
        return self.family_tags(self.family(label), key, normal_map)

    def family_tags(self, fam, key, normal_map=True, tag='texture'):
        """Texture tags of the tile family `fam` (see tags()). `tag`:
        'texture', or 'texture_top' or 'texture_bottom' for block caps."""
        if fam not in TILES:
            return ''
        t = TILES[fam]
        v = _hash(f'{self.world}/{key}') % t.variants
        f, fn = tile_file(fam, v), tile_file(fam, v, normal=True)
        self.used.add(f)
        s = (f'<{tag}>{self.prefix}/{f}</{tag}>'
             f'<{tag}_size_x>{t.size[0]:g}</{tag}_size_x>'
             f'<{tag}_size_y>{t.size[1]:g}</{tag}_size_y>')
        if normal_map:
            self.used.add(fn)
            s += f'<normal_map>{self.prefix}/{fn}</normal_map>'
        return s

    def element(self, xml, label):
        """A plane's XML with its texture tags (before <cull_face>)."""
        tags = self.tags(label, xml)
        return xml.replace('<cull_face>', tags + '<cull_face>', 1) if tags else xml

    def block(self, xml, label, caps=True):
        """A block's XML with its texture tags, and a white color (it
        multiplies the texture). `caps`: whether its geometry has top and
        bottom faces of their own (boxes, cylinders and prisms), textured as
        BLOCK_CAPS says."""
        tags = self.tags(label, xml, normal_map=False)
        if not tags:
            return xml
        for face, name in (BLOCK_CAPS.get(CLASS_NAMES.get(label), {}).items() if caps else ()):
            fam = self.families.get(name, name)
            tags += self.family_tags(fam, xml, normal_map=False, tag=f'texture_{face}')
        return xml.replace('</block>', tags + '<color>#ffffff</color></block>', 1)

    def detail(self, label):
        """Detail texture tags of a terrain of class `label`, or ''."""
        fam = self.family(label)
        if fam not in DETAILS:
            return ''
        d = DETAILS[fam]
        f, fn = detail_file(fam), detail_file(fam, normal=True)
        self.used.update((f, fn))
        return (f'<detail_texture>{self.prefix}/{f}</detail_texture>'
                f'<detail_texture_size_x>{d.size:g}</detail_texture_size_x>'
                f'<detail_texture_size_y>{d.size:g}</detail_texture_size_y>'
                f'<detail_normal_map>{self.prefix}/{fn}</detail_normal_map>')

    def ground(self, label):
        """paint(X, Y, rgb, hm, res) of the bare ground of an elevation map of
        class `label` (pixels of res m centered at X, Y; hm: height map in mm
        to add the relief to, or None), or None."""
        fn = GROUNDS.get(self.family(label))
        if fn is None:
            return None
        seed = _hash(f'{self.world}/ground')

        def paint(X, Y, rgb, hm, res):
            fn(X, Y, rgb, hm, res, seed)
        return paint


def ground_normal_map(hm, rx, ry):
    """Normal map of a terrain height map hm [mm] with pixels of rx x ry m
    (rows along x), coarser (GROUND_NORMAL_PX, GROUND_NORMAL_MAX)."""
    fr = math.ceil(GROUND_NORMAL_PX / rx - 1e-9)
    fc = math.ceil(GROUND_NORMAL_PX / ry - 1e-9)
    while (hm.shape[0] / fr) * (hm.shape[1] / fc) > GROUND_NORMAL_MAX:
        fr, fc = fr + 1, fc + 1
    return normal_map(downsample(hm, fr, fc), (1000 * rx * fr, 1000 * ry * fc), wrap=False)


def ground_res(lx, ly):
    """Pixel size [m] of the ground texture of an lx x ly m terrain."""
    for r in GROUND_RES:
        if max(lx, ly) / r <= GROUND_MAX_PX:
            return r
    return GROUND_RES[-1]
