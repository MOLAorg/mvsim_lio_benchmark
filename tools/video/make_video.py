#!/usr/bin/env python3
"""Makes the video of one sequence of MVSim-SLAM-Bench: 3840x2160, 20 fps
(the camera rate, real time), H.264 for YouTube.

Layout (dark theme): a header (dataset, world / trajectory, carrier, sensors,
time and speed); the stereo pair and the fisheye camera; two 3D panels drawn
by bench-video-panels (C++, OpenGL off-screen: the LiDAR from a chase camera,
and the simulated world from a camera following the vehicle, with a top-view
minimap); the IMU (last 10 s) and the GNSS receivers (solution type, reported
sigma and horizontal error over the whole sequence, with a time cursor). An
intro card (world, trajectory, carrier, sensors) and an outro card (links)
frame the sequence.

Inputs, from a rendered sequence <seq>/ (<v>: the variant):
  <v>.rawlog, <v>.gt.tum (and gt_200hz.tum if present), <v>.gt.yaml,
  <v>.gnss_<rx>.gnss.txt (per epoch quality and injected error), the camera
  images in <v>_Images/ or <v>_Images.tar;
the IMU and GNSS tables of `rawlog-to-text --no-points` (made on the fly in
the work directory unless given with --txt); and, from this repository,
worlds/<world>/README.md, world.py and trajectories/stats.json.

Static parts (plot axes, the whole-sequence GNSS plots, the minimap path) are
drawn once with matplotlib; per frame, only the moving parts are drawn
(numpy and Pillow), and frames are piped to ffmpeg as raw RGB.

Requirements: numpy, Pillow, matplotlib, PyYAML, ffmpeg (libx264), the C++
tools bench-video-panels (tools/video) and rawlog-to-text (tools/rawlog_tools).

Usage: tools/video/make_video.py <seq dir> --out video.mp4 [--t-start S --t-end S]
"""
import argparse
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tarfile
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent.parent
FPS = 20
VARIANT = 'os1_32_cam-real-rolling'

# Links of the outro card (placeholders until the release):
DATASET_NAME = 'MVSim-SLAM-Bench'
LINKS = [
    ('Dataset', 'huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench'),
    ('Tools and worlds', 'github.com/MOLAorg/mvsim_lio_benchmark'),
    ('Simulator', 'github.com/MRPT/mvsim'),
    ('Paper', 'arXiv link TBD'),
]

# Layout at 1920x1080 (scaled for other sizes): x, y, width, height.
BASE_W, BASE_H = 1920, 1080
R_CAM0 = (8, 62, 630, 402)
R_CAM1 = (644, 62, 630, 402)
R_FISHEYE = (1398, 62, 404, 404)
R_LIDAR = (8, 472, 630, 594)
R_WORLD = (644, 472, 630, 594)
R_IMU = (1284, 470, 630, 232)
R_GNSS = (1284, 706, 630, 358)
MINIMAP = (176, 136)  # size, at the bottom right corner of the world panel

BG = (16, 18, 22)
FG = '#e6e6e6'
DIM = '#8a8f98'
LABEL = (255, 255, 0)
CURSOR = (255, 77, 109)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
XYZ_COLORS = ('#ff6b6b', '#51cf66', '#4dabf7')
FIX_COLORS = {'rtk_fixed': '#2f9e44', 'rtk_float': '#fab005', 'dgps': '#4dabf7',
              'single': '#fd7e14', 'outage': '#495057'}
RX_COLORS = {'rtk': '#74c0fc', 'spp': '#f783ac'}
CARRIERS = {'car': 'Car', 'car_highway': 'Car', 'ugv': 'UGV', 'legged': 'Legged robot',
            'dog': 'Quadruped robot', 'handheld': 'Handheld'}
GRAVITY = 9.81


# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------
def load_tum(path):
    a = np.loadtxt(path, comments='#')
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def frame_range(t_gt, t_start, t_end):
    """Frame indices k (times t0 + k / FPS), as bench-video-panels computes them."""
    n_all = int(math.floor((t_gt[-1] - t_gt[0]) * FPS + 1e-6)) + 1
    k0 = int(math.ceil(t_start * FPS - 1e-6))
    k1 = n_all - 1 if t_end < 0 else min(n_all - 1, int(math.floor(t_end * FPS + 1e-6)))
    return k0, k1


def load_gnss_epochs(path):
    """Generator epochs file: t, quality, horizontal error."""
    t, q, e = [], [], []
    for line in open(path):
        if line.startswith('#'):
            continue
        f = line.split()
        t.append(float(f[0]))
        q.append(f[2])
        e.append(math.hypot(float(f[3]), float(f[4])))
    return np.array(t), q, np.array(e)


def load_gnss_export(path):
    """rawlog-to-text GNSS table: t, 2D reported sigma sqrt(se^2 + sn^2)."""
    rows = []
    for line in open(path):
        if line.startswith('#'):
            continue
        f = line.split()
        rows.append((float(f[0]), math.hypot(float(f[6]), float(f[7]))))
    a = np.array(rows, dtype=float).reshape(-1, 2)
    return a[:, 0], a[:, 1]


def with_gaps(t, v, period):
    """Inserts NaN where epochs are missing, so that lines break at outages."""
    if len(t) < 2:
        return t, v
    cut = np.nonzero(np.diff(t) > 1.5 * period)[0]
    return np.insert(t, cut + 1, t[cut] + period), np.insert(v, cut + 1, np.nan)


def world_description(world):
    """First paragraph of the world README (generated), else the world.py docstring."""
    readme = ROOT / 'worlds' / world / 'README.md'
    if readme.exists():
        paras = [p.strip() for p in readme.read_text().split('\n\n')]
        for p in paras:
            if p and not p.startswith('#'):
                return ' '.join(p.split())
    src = (ROOT / 'worlds' / world / 'world.py').read_text()
    m = re.match(r'\s*"""(.*?)"""', src, re.S)
    return ' '.join(m.group(1).split()) if m else ''


def world_is_indoor(world):
    """Worlds whose screenshots need a cutaway (roofs, ceilings, upper floors)."""
    src = (ROOT / 'worlds' / world / 'world.py').read_text()
    return 'cut_z' in src


def encoding(intrinsics):
    e = intrinsics.get('encoding', '')
    return 'mono' if e == 'mono8' else e


def sensor_lines(gty):
    """Sensor list of the intro card, from <v>.gt.yaml."""
    lines = []
    sens = gty.get('sensors', {})
    for label, s in sens.items():
        typ = s.get('type')
        rate = s.get('rate_hz')
        intr = s.get('intrinsics', {})
        if typ == 'lidar3d':
            lines.append(f'3D LiDAR, {intr.get("rings")} rings x {intr.get("horz_nrays")}, '
                         f'{rate:g} Hz, {gty.get("lidar_shutter", "")} shutter, '
                         f'{intr.get("min_range", 0):g}-{intr.get("max_range", 0):g} m')
        elif typ == 'imu':
            lines.append(f'IMU, {rate:g} Hz')
    cams = [(k, s) for k, s in sens.items() if s.get('type') == 'camera']
    pinhole = [(k, s) for k, s in cams if s['intrinsics'].get('distortion', {}).get('model') !=
               'kannala_brandt']
    fisheye = [(k, s) for k, s in cams if (k, s) not in pinhole]
    if len(pinhole) == 2:
        (_, a), (_, b) = pinhole
        base = abs(a['pose_in_vehicle']['xyz'][1] - b['pose_in_vehicle']['xyz'][1])
        i = a['intrinsics']
        lines.append(f'Stereo cameras, {i["width"]}x{i["height"]} {encoding(i)}, '
                     f'{a["rate_hz"]:g} Hz, {100 * base:.0f} cm baseline')
    else:
        for k, s in pinhole:
            i = s['intrinsics']
            lines.append(f'Camera {k}, {i["width"]}x{i["height"]}, {s["rate_hz"]:g} Hz')
    for k, s in fisheye:
        i = s['intrinsics']
        fov = i.get('image_circle_fov_deg')
        lines.append(f'Fisheye camera, {i["width"]}x{i["height"]} {encoding(i)}, '
                     f'{s["rate_hz"]:g} Hz' + (f', {fov:g}°' if fov else ''))
    for k, s in sens.items():
        if s.get('type') == 'gnss':
            q = s['intrinsics'].get('quality', '')
            kind = 'RTK' if q.startswith('rtk') else 'single-point'
            lines.append(f'GNSS {kind} receiver ({k}), {s["rate_hz"]:g} Hz, '
                         'quality from the visible sky')
    return lines


# ---------------------------------------------------------------------------
# Camera images (folder or tar)
# ---------------------------------------------------------------------------
class ImageSource:
    def __init__(self, seq, variant):
        self.dir = seq / f'{variant}_Images'
        self.tar = None
        if not self.dir.is_dir():
            tar_path = seq / f'{variant}_Images.tar'
            if not tar_path.exists():
                raise FileNotFoundError(f'No {self.dir} nor {tar_path}')
            self.tar = tarfile.open(tar_path)
            self.members = {Path(m.name).name: m for m in self.tar.getmembers() if m.isfile()}

    def load(self, cam, k):
        name = f'{cam}_{k:06d}.png'
        if self.tar is None:
            p = self.dir / name
            return Image.open(p) if p.exists() else None
        m = self.members.get(name)
        return Image.open(io.BytesIO(self.tar.extractfile(m).read())) if m else None


# ---------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------
class Text:
    """A label pre-rendered with a dark outline (readable on bright images),
    blended onto frames."""

    def __init__(self, s, font, color, outline=2):
        l, t, r, b = font.getbbox(s, stroke_width=outline)
        img = Image.new('RGBA', (r + 2 * outline, b + 2 * outline), (0, 0, 0, 0))
        ImageDraw.Draw(img).text((outline, outline), s, font=font, fill=tuple(color) + (255,),
                                 stroke_width=outline, stroke_fill=(0, 0, 0, 200))
        a = np.asarray(img, dtype=np.float32)
        self.alpha = a[..., 3:] / 255.0
        self.rgb = a[..., :3]

    def draw(self, frame, x, y):
        h, w = self.alpha.shape[:2]
        h = min(h, frame.shape[0] - y)
        w = min(w, frame.shape[1] - x)
        a = self.alpha[:h, :w]
        dst = frame[y:y + h, x:x + w]
        dst[:] = (dst * (1 - a) + self.rgb[:h, :w] * a).astype(np.uint8)


def fig_to_array(fig):
    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    return np.asarray(fig.canvas.buffer_rgba(), dtype=np.uint8).reshape(h, w, 4)[..., :3].copy()


def axes_box(fig, ax):
    """Pixel box (x0, y0, x1, y1) of an axes in the figure image (y down)."""
    bb = ax.get_window_extent()
    h = fig.canvas.get_width_height()[1]
    return (int(round(bb.x0)), int(round(h - bb.y1)), int(round(bb.x1)), int(round(h - bb.y0)))


def nice_limit(v):
    """Smallest 1, 2, 2.5 or 5 times a power of ten not below v."""
    if v <= 0:
        return 1.0
    e = 10 ** math.floor(math.log10(v))
    for m in (1, 2, 2.5, 5, 10):
        if m * e >= v:
            return m * e
    return 10 * e


def mpl_style(scale):
    plt.rcParams.update({
        'figure.facecolor': '#101216', 'axes.facecolor': '#101216', 'savefig.facecolor': '#101216',
        'axes.edgecolor': '#3a3f47', 'axes.labelcolor': FG, 'text.color': FG,
        'xtick.color': DIM, 'ytick.color': DIM, 'font.size': 9, 'axes.titlesize': 10,
        'axes.titleweight': 'bold', 'font.family': 'DejaVu Sans', 'axes.linewidth': 0.8,
        'xtick.major.width': 0.8, 'ytick.major.width': 0.8, 'figure.dpi': 100 * scale})


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
class ImuPlot:
    """Gyroscope and accelerometer (z minus g) over the last 10 s: static axes
    drawn once, the lines per frame (2x supersampled for antialiasing)."""

    WINDOW = 10.0

    def __init__(self, imu_txt, size, scale):
        a = np.loadtxt(imu_txt, comments='#')
        self.t = a[:, 0]
        self.gyro = a[:, 1:4]
        self.acc = a[:, 4:7] - [0, 0, GRAVITY]
        lim_g = nice_limit(1.1 * np.percentile(np.abs(self.gyro), 99.9))
        lim_a = nice_limit(1.1 * np.percentile(np.abs(self.acc), 99.9))
        self.lims = (lim_g, lim_a)
        w, h = size
        dpi = 100 * scale
        fig, axs = plt.subplots(2, 1, figsize=(w / dpi, h / dpi), dpi=dpi, sharex=True)
        for ax, lab, lim, names in ((axs[0], 'gyro [rad/s]', lim_g, 'xyz'),
                                    (axs[1], 'accel [m/s²]', lim_a, ('x', 'y', 'z − g'))):
            for c, n in zip(XYZ_COLORS, names):
                ax.plot([], [], color=c, lw=1.2, label=n)
            ax.set_ylim(-lim, lim)
            ax.set_xlim(-self.WINDOW, 0)
            ax.set_ylabel(lab)
            ax.grid(color='#2a2e35', lw=0.5)
            ax.legend(ncol=3, loc='upper left', fontsize=7, frameon=False, handlelength=1.2)
        axs[0].set_title('IMU (200 Hz)', loc='left')
        axs[1].set_xlabel('time [s] (last 10 s)')
        fig.tight_layout(pad=0.4)
        self.image = fig_to_array(fig)
        self.boxes = [axes_box(fig, ax) for ax in axs]
        plt.close(fig)
        self.lw = max(1, int(round(1.2 * scale)))

    def draw(self, frame, x0, y0, t):
        i0, i1 = np.searchsorted(self.t, [t - self.WINDOW, t], side='right')
        for (bx0, by0, bx1, by1), data, lim in zip(self.boxes, (self.gyro, self.acc), self.lims):
            # Inside the axes frame, 1 px margin:
            bx0 += 1
            by0 += 1
            crop = self.image[by0:by1 - 1, bx0:bx1 - 1]
            h, w = crop.shape[:2]
            img = Image.fromarray(crop).resize((2 * w, 2 * h), Image.NEAREST)
            d = ImageDraw.Draw(img)
            ts = self.t[i0:i1]
            px = (ts - (t - self.WINDOW)) / self.WINDOW * (2 * w)
            for c in range(3):
                py = (0.5 - 0.5 * data[i0:i1, c] / lim) * (2 * h)
                py = np.clip(py, 0, 2 * h - 1)
                if len(px) > 1:
                    d.line(list(zip(px.tolist(), py.tolist())), fill=XYZ_COLORS[c],
                           width=2 * self.lw)
            out = np.asarray(img.reduce(2))
            frame[y0 + by0:y0 + by0 + out.shape[0], x0 + bx0:x0 + bx0 + out.shape[1]] = out


class GnssPlot:
    """Solution type of each receiver, reported horizontal sigma and actual
    horizontal error over the whole sequence (static), with a time cursor."""

    def __init__(self, receivers, t0, t1, size, scale):
        w, h = size
        dpi = 100 * scale
        self.t0, self.t1 = t0, t1
        fig, (b1, b2) = plt.subplots(2, 1, figsize=(w / dpi, h / dpi), dpi=dpi, sharex=True,
                                     gridspec_kw={'height_ratios': [1, 2.6]})
        names = []
        for row, rx in enumerate(receivers):
            te, q, err = rx['epochs']
            tr = te - t0
            y = len(receivers) - 1 - row
            # One rectangle per run of equal quality:
            start = 0
            for i in range(1, len(q) + 1):
                if i == len(q) or q[i] != q[start]:
                    end = tr[i] if i < len(q) else tr[-1] + (tr[-1] - tr[-2] if len(tr) > 1 else 0)
                    b1.add_patch(Rectangle((tr[start], y - 0.4), end - tr[start], 0.8,
                                           color=FIX_COLORS.get(q[start], '#868e96'), lw=0))
                    start = i
            names.append((y, rx['name']))
            col = RX_COLORS.get(rx['key'], '#ced4da')
            ts, sig = with_gaps(rx['t_sigma'], rx['sigma'], rx['period'])
            b2.plot(ts - t0, sig, color=col, lw=1.4, label=f'{rx["name"]} σ_h (reported)')
            ok = np.array([s != 'outage' for s in q], dtype=bool)
            b2.plot(tr[ok], err[ok], '.', color=col, ms=1.6, alpha=0.7,
                    label=f'{rx["name"]} |error_h|')
        b1.set_yticks([y for y, _ in names], [n for _, n in names])
        b1.set_ylim(-0.6, len(receivers) - 0.4)
        b1.set_title('GNSS: solution type', loc='left')
        used = {s for rx in receivers for s in rx['epochs'][1]}
        for q, c in FIX_COLORS.items():
            if q in used:
                b1.plot([], [], 's', color=c, label=q.replace('_', ' '))
        b1.legend(ncol=5, loc='lower right', fontsize=6.5, frameon=False,
                  bbox_to_anchor=(1, 1.0), handlelength=1, borderaxespad=0.1)
        b2.set_yscale('log')
        b2.set_ylim(3e-3, 30)
        b2.set_ylabel('horizontal [m]')
        b2.set_xlabel('time [s]')
        b2.legend(ncol=2, fontsize=6.5, frameon=False, loc='upper left')
        b2.grid(color='#2a2e35', lw=0.5, which='both')
        for a in (b1, b2):
            a.set_xlim(0, t1 - t0)
        fig.tight_layout(pad=0.4)
        self.image = fig_to_array(fig)
        self.boxes = [axes_box(fig, a) for a in (b1, b2)]
        plt.close(fig)
        self.cw = max(2, int(round(1.2 * scale)))
        self.last = None

    def draw(self, frame, x0, y0, t):
        if self.last is not None:
            # Restore what the previous cursor covered:
            for (bx0, by0, bx1, by1) in self.boxes:
                xs = slice(self.last, self.last + self.cw)
                frame[y0 + by0:y0 + by1, x0 + self.last:x0 + self.last + self.cw] = \
                    self.image[by0:by1, xs]
        bx0, _, bx1, _ = self.boxes[1]
        u = (t - self.t0) / max(1e-9, self.t1 - self.t0)
        x = int(round(bx0 + u * (bx1 - bx0))) - self.cw // 2
        x = min(max(x, bx0), bx1 - self.cw)
        for (_, by0, _, by1) in self.boxes:
            frame[y0 + by0:y0 + by1, x0 + x:x0 + x + self.cw] = CURSOR
        self.last = x


class Minimap:
    """Top view of the whole path (static) with the traveled part and the
    current position (per frame)."""

    def __init__(self, xy, size, scale):
        self.w, self.h = size
        self.s = scale
        pad = int(10 * scale)
        title = int(16 * scale)
        lo = xy.min(axis=0)
        hi = xy.max(axis=0)
        span = np.maximum(hi - lo, 1e-3)
        k = min((self.w - 2 * pad) / span[0], (self.h - 2 * pad - title) / span[1])
        cx, cy = (lo + hi) / 2
        self.map = lambda p: np.column_stack(
            (self.w / 2 + (p[:, 0] - cx) * k, (self.h + title) / 2 - (p[:, 1] - cy) * k))
        # Path decimated to about a pixel per vertex:
        keep = [0]
        for i in range(1, len(xy)):
            if np.hypot(*(xy[i] - xy[keep[-1]])) * k >= 0.7:
                keep.append(i)
        self.idx = np.array(keep)
        self.px = self.map(xy[self.idx])
        img = Image.new('RGB', (self.w, self.h), (12, 14, 17))
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, self.w - 1, self.h - 1), outline=(70, 76, 86), width=max(1, int(scale)))
        f = ImageFont.truetype(FONT_BOLD, int(9 * scale))
        d.text((self.w / 2, 4 * scale), 'top view', font=f, fill=DIM, anchor='mt')
        d.line([tuple(p) for p in self.px], fill=(110, 116, 126), width=max(1, int(1.2 * scale)),
               joint='curve')
        self.base = img

    def draw(self, frame, x0, y0, i_now, pos_now):
        img = self.base.copy()
        d = ImageDraw.Draw(img)
        n = int(np.searchsorted(self.idx, i_now, side='right'))
        pts = [tuple(p) for p in self.px[:n]] + [tuple(self.map(pos_now[None, :2])[0])]
        if len(pts) > 1:
            d.line(pts, fill=(255, 255, 255), width=max(2, int(1.8 * self.s)), joint='curve')
        r = 3.5 * self.s
        x, y = pts[-1]
        d.ellipse((x - r, y - r, x + r, y + r), fill=CURSOR)
        frame[y0:y0 + self.h, x0:x0 + self.w] = np.asarray(img)


# ---------------------------------------------------------------------------
# Cards
# ---------------------------------------------------------------------------
def wrap(text, font, width):
    lines, cur = [], ''
    for word in text.split():
        trial = f'{cur} {word}'.strip()
        if font.getlength(trial) <= width or not cur:
            cur = trial
        else:
            lines.append(cur)
            cur = word
    if cur:
        lines.append(cur)
    return lines


def intro_card(W, H, s, info):
    img = Image.new('RGB', (W, H), BG)
    d = ImageDraw.Draw(img)
    x = int(150 * s)
    y = int(120 * s)
    d.text((x, y), DATASET_NAME, font=ImageFont.truetype(FONT_BOLD, int(64 * s)), fill='white')
    y += int(100 * s)
    d.text((x, y), f'{info["world"]}  /  {info["traj"]}',
           font=ImageFont.truetype(FONT_BOLD, int(42 * s)), fill=(255, 221, 87))
    y += int(78 * s)
    f = ImageFont.truetype(FONT, int(23 * s))
    for line in wrap(info['description'], f, W - 2 * x):
        d.text((x, y), line, font=f, fill=FG)
        y += int(34 * s)
    y += int(26 * s)
    fk = ImageFont.truetype(FONT_BOLD, int(23 * s))
    rows = [('Carrier', info['carrier']), ('Duration', info['duration']),
            ('Path length', info['length']), ('Max speed', info['vmax'])]
    col = x + int(230 * s)
    for k, v in rows:
        d.text((x, y), k, font=fk, fill=DIM)
        d.text((col, y), v, font=f, fill='white')
        y += int(38 * s)
    y += int(20 * s)
    d.text((x, y), 'Sensors', font=fk, fill=DIM)
    for line in info['sensors']:
        d.text((col, y), line, font=f, fill='white')
        y += int(36 * s)
    return np.asarray(img)


def outro_card(W, H, s):
    img = Image.new('RGB', (W, H), BG)
    d = ImageDraw.Draw(img)
    x = int(150 * s)
    y = int(220 * s)
    d.text((x, y), DATASET_NAME, font=ImageFont.truetype(FONT_BOLD, int(64 * s)), fill='white')
    y += int(90 * s)
    d.text((x, y), 'Simulated LiDAR, IMU, stereo and fisheye cameras and GNSS, with exact ground '
           'truth', font=ImageFont.truetype(FONT, int(26 * s)), fill=FG)
    y += int(110 * s)
    fk = ImageFont.truetype(FONT_BOLD, int(30 * s))
    fv = ImageFont.truetype(FONT, int(30 * s))
    for k, v in LINKS:
        d.text((x, y), k, font=fk, fill=DIM)
        d.text((x + int(330 * s), y), v, font=fv, fill=(255, 221, 87))
        y += int(62 * s)
    return np.asarray(img)


def fmt_duration(sec):
    return f'{int(sec // 60)}:{int(round(sec % 60)):02d} ({sec:.0f} s)'


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def find_tool(arg, name, build_subdir):
    if arg:
        return arg
    local = ROOT / 'build' / build_subdir / name
    if local.exists():
        return str(local)
    found = shutil.which(name)
    if not found:
        sys.exit(f'{name} not found: build it or pass its path')
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('seq', type=Path, help='rendered sequence directory (<world>/<traj>)')
    ap.add_argument('--out', type=Path, required=True, help='output .mp4')
    ap.add_argument('--world', help='world name (default: from the sequence path)')
    ap.add_argument('--traj', help='trajectory name (default: from the sequence path)')
    ap.add_argument('--variant', default=VARIANT)
    ap.add_argument('--t-start', type=float, default=0.0,
                    help='first frame [s from the start of the sequence]')
    ap.add_argument('--t-end', type=float, default=-1.0, help='last frame [s], -1: the end')
    ap.add_argument('--scale', type=float, default=2.0,
                    help='size relative to 1920x1080 (2: 4K, 1: 1080p preview)')
    ap.add_argument('--intro', type=float, default=4.0, help='intro card [s], 0: none')
    ap.add_argument('--outro', type=float, default=4.0, help='outro card [s], 0: none')
    ap.add_argument('--work', type=Path, help='work directory (default: next to --out)')
    ap.add_argument('--txt', type=Path, help='rawlog-to-text output (default: made in --work)')
    ap.add_argument('--crf', type=int, default=17)
    ap.add_argument('--preset', default='slow')
    ap.add_argument('--x264-threads', type=int, default=0, help='0: ffmpeg default')
    ap.add_argument('--cut-above', type=float,
                    help='cutaway height above the ground [m] (default: 2.5 in worlds with '
                         'roofs or ceilings, else none)')
    ap.add_argument('--world-every', type=int, default=1,
                    help='render the world panel every N frames (1: every frame)')
    ap.add_argument('--no-world-shadows', action='store_true')
    ap.add_argument('--gl-threads', type=int, help='LP_NUM_THREADS for Mesa llvmpipe')
    ap.add_argument('--panels-bin', help='bench-video-panels executable')
    ap.add_argument('--rawlog-to-text', help='rawlog-to-text executable')
    ap.add_argument('--stills', type=float, nargs='*', default=[],
                    help='also save the frames at these times [s] as PNG next to --out')
    args = ap.parse_args()

    seq = args.seq.resolve()
    world = args.world or seq.parent.name
    traj = args.traj or seq.name
    v = args.variant
    S = args.scale
    W, H = int(round(BASE_W * S)), int(round(BASE_H * S))
    W -= W % 2
    H -= H % 2

    def R(r):
        return tuple(int(round(c * S)) for c in r)

    work = (args.work or args.out.parent / f'{args.out.stem}_work').resolve()
    work.mkdir(parents=True, exist_ok=True)
    rawlog = seq / f'{v}.rawlog'
    # The render covers the times of <v>.gt.tum; gt_200hz.tum (the trajectory,
    # denser) is used where present and with the same start:
    t_render = load_tum(seq / f'{v}.gt.tum')[0]
    gt_file = seq / 'gt_200hz.tum'
    if not gt_file.exists() or abs(load_tum(gt_file)[0][0] - t_render[0]) > 1e-6:
        gt_file = seq / f'{v}.gt.tum'
    gty = yaml.safe_load(open(seq / f'{v}.gt.yaml'))

    # IMU and GNSS tables:
    txt = args.txt or work / 'txt'
    if not (txt / 'imu.txt').exists():
        txt.mkdir(parents=True, exist_ok=True)
        r2t = find_tool(args.rawlog_to_text, 'rawlog-to-text', 'rawlog_tools')
        print('Exporting IMU and GNSS tables...', flush=True)
        subprocess.run([r2t, '--no-points', str(rawlog), str(txt)], check=True,
                       stdout=subprocess.DEVNULL)

    # Ground truth and the sequence:
    t_gt, p_gt, _ = load_tum(gt_file)
    keep = t_gt <= t_render[-1] + 1e-6
    t_gt, p_gt = t_gt[keep], p_gt[keep]
    t0, t1 = t_render[0], t_render[-1]
    k0, k1 = frame_range(t_render, args.t_start, args.t_end)
    stats = json.load(open(ROOT / 'worlds' / world / 'trajectories' / 'stats.json'))[traj]
    platform = stats['platform']
    seg = np.linalg.norm(np.diff(p_gt, axis=0), axis=1)
    speed_t = 0.5 * (t_gt[1:] + t_gt[:-1])
    speed = seg / np.maximum(np.diff(t_gt), 1e-9)
    if t1 - t0 < stats['duration'] - 1.0:
        # A shortened render (sample): its own numbers
        duration, length, vmax = t1 - t0, seg.sum(), np.percentile(speed, 99.5)
    else:
        duration, length, vmax = stats['duration'], stats['length'], stats['vmax']
    info = dict(world=world, traj=traj, carrier=CARRIERS.get(platform, platform),
                description=world_description(world) + ' Trajectory: ' + stats['description'] +
                '.', duration=fmt_duration(duration), length=f'{length:.0f} m',
                vmax=f'{vmax:.1f} m/s', sensors=sensor_lines(gty))

    # Static background:
    mpl_style(S)
    print('Drawing the static parts...', flush=True)
    frame = np.empty((H, W, 3), dtype=np.uint8)
    frame[:] = BG
    imu = ImuPlot(txt / 'imu.txt', R(R_IMU)[2:], S)
    x, y = R(R_IMU)[:2]
    frame[y:y + imu.image.shape[0], x:x + imu.image.shape[1]] = imu.image
    receivers = []
    for key, name, label in (('rtk', 'RTK', 'gnss_rtk'), ('spp', 'SPP', 'gnss_spp')):
        ep = seq / f'{v}.{label}.gnss.txt'
        ex = txt / f'{label}.txt'
        if not ep.exists():
            continue
        # No table if the receiver never had a solution:
        ts, sig = load_gnss_export(ex) if ex.exists() else (np.zeros(0), np.zeros(0))
        receivers.append(dict(key=key, name=name, epochs=load_gnss_epochs(ep), t_sigma=ts,
                              sigma=sig, period=1.0 / gty['sensors'][label]['rate_hz']))
    gnss = GnssPlot(receivers, t0, t1, R(R_GNSS)[2:], S) if receivers else None
    if gnss:
        x, y = R(R_GNSS)[:2]
        frame[y:y + gnss.image.shape[0], x:x + gnss.image.shape[1]] = gnss.image
    minimap = Minimap(p_gt[:, :2], R(MINIMAP), S)

    fb = ImageFont.truetype(FONT_BOLD, int(26 * S))
    f20 = ImageFont.truetype(FONT, int(20 * S))
    f15 = ImageFont.truetype(FONT, int(15 * S))
    sensors_short = 'OS1-32 LiDAR, IMU, stereo + fisheye, RTK + SPP GNSS'
    img = Image.fromarray(frame)
    d = ImageDraw.Draw(img)
    d.text((24 * S, 16 * S), DATASET_NAME, font=fb, fill=(255, 255, 255))
    x_sub = 24 * S + fb.getlength(DATASET_NAME) + 14 * S
    d.text((x_sub, 20 * S), f'{world}  /  {traj}   ·   {info["carrier"]}   ·   '
           f'{sensors_short}', font=f20, fill=(170, 176, 186))
    frame[:] = np.asarray(img)
    header_box = (int(1490 * S), 0, W, int(60 * S))
    header_bg = frame[header_box[1]:header_box[3], header_box[0]:header_box[2]].copy()

    def label(s):
        return Text(s, f15, LABEL, outline=max(1, int(round(1.5 * S))))

    labels = [
        (label('cam0 (left)   752x480 mono, 20 Hz'), R(R_CAM0)),
        (label('cam1 (right)'), R(R_CAM1)),
        (label('cam2 fisheye 190°'), (int(1290 * S), int(62 * S), 0, 0)),
        (label('LiDAR OS1-32 (10 Hz): sweep by range, recent map'), R(R_LIDAR)),
        (label('World view following the robot: ground-truth path'), R(R_WORLD)),
    ]

    # 3D panels:
    panels_bin = find_tool(args.panels_bin, 'bench-video-panels', 'video')
    pw, ph = R(R_LIDAR)[2:]
    cut = args.cut_above if args.cut_above is not None else (2.5 if world_is_indoor(world) else 0)
    cmd = [panels_bin, '--rawlog', str(rawlog), '--gt', str(gt_file),
           '--world', str(ROOT / 'worlds' / world / 'world.xml'),
           '--rig', str(ROOT / 'rigs' / 'os1_32_cam.rig.xml'), '--platform', platform,
           '--width', str(pw), '--height', str(ph), '--scale', str(S / 2), '--fps', str(FPS),
           '--t-start', str(k0 / FPS), '--t-end', str(k1 / FPS), '--cut-above', str(cut),
           '--world-every', str(args.world_every),
           '--world-shadows', '0' if args.no_world_shadows else '1', '--out', '-']
    env = dict(os.environ)
    if args.gl_threads:
        env['LP_NUM_THREADS'] = str(args.gl_threads)
    panels_log = open(work / 'panels.log', 'w')
    panels = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=panels_log, env=env,
                              bufsize=0)
    panel_bytes = pw * ph * 3

    def read_panel():
        buf = bytearray(panel_bytes)
        view = memoryview(buf)
        n = 0
        while n < panel_bytes:
            r = panels.stdout.readinto(view[n:])
            if not r:
                raise RuntimeError(f'bench-video-panels ended early, see {work / "panels.log"}')
            n += r
        return np.frombuffer(buf, dtype=np.uint8).reshape(ph, pw, 3)

    # Encoder:
    args.out.parent.mkdir(parents=True, exist_ok=True)
    enc = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
           '-vf', 'scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,'
           'setparams=color_primaries=bt709:color_trc=bt709:colorspace=bt709:range=tv',
           '-c:v', 'libx264', '-preset', args.preset, '-crf', str(args.crf),
           '-movflags', '+faststart']
    if args.x264_threads:
        enc += ['-threads', str(args.x264_threads)]
    ffmpeg = subprocess.Popen(enc + [str(args.out)], stdin=subprocess.PIPE)

    def emit(img, n=1):
        for _ in range(n):
            ffmpeg.stdin.write(memoryview(np.ascontiguousarray(img)))

    if args.intro > 0:
        emit(intro_card(W, H, S, info), int(round(args.intro * FPS)))

    images = ImageSource(seq, v)
    # Camera frames are taken at t0 + i / rate, skipping those whose exposure
    # starts before t0: image j is frame i = j + i_first.
    cam0 = gty['sensors']['cam0']
    cam_rate = cam0['rate_hz']
    half_exposure = 0.5 * cam0['intrinsics'].get('exposure_time_s', 0)
    i_first = int(math.ceil(half_exposure * cam_rate - 1e-9))
    stills = {int(round(s * FPS)) for s in args.stills}
    last_img = {}
    t_compose = 0.0
    t_wait = 0.0
    wall = time.time()
    n = k1 - k0 + 1
    print(f'Frames {k0}..{k1} ({n}), {W}x{H}', flush=True)
    for k in range(k0, k1 + 1):
        t = t0 + k / FPS
        tw = time.time()
        lidar_px = read_panel()
        world_px = read_panel()
        tc = time.time()
        t_wait += tc - tw

        # Cameras:
        for cam, r in (('cam0', R(R_CAM0)), ('cam1', R(R_CAM1)), ('cam2', R(R_FISHEYE))):
            j = max(0, int(round((t - t0) * cam_rate)) - i_first)
            im = images.load(cam, j)
            if im is None:
                im = last_img.get(cam)
            if im is None:
                continue
            last_img[cam] = im
            x, y, w, h = r
            a = np.asarray(im.convert('L').resize((w, h), Image.BICUBIC))
            frame[y:y + h, x:x + w] = a[..., None]

        x, y, w, h = R(R_LIDAR)
        frame[y:y + h, x:x + w] = lidar_px
        x, y, w, h = R(R_WORLD)
        frame[y:y + h, x:x + w] = world_px
        mw, mh = R(MINIMAP)
        i_now = int(np.searchsorted(t_gt, t, side='right')) - 1
        pos = np.array([np.interp(t, t_gt, p_gt[:, c]) for c in range(3)])
        minimap.draw(frame, x + w - mw - int(6 * S), y + h - mh - int(6 * S), i_now, pos)
        for text, r in labels:
            text.draw(frame, r[0] + int(6 * S), r[1] + int(6 * S))

        # Header: time and speed (central difference over 0.5 s):
        i_a = np.searchsorted(speed_t, [t - 0.25, t + 0.25])
        vel = float(np.mean(speed[i_a[0]:max(i_a[1], i_a[0] + 1)])) if len(speed) else 0.0
        hx0, hy0, hx1, hy1 = header_box
        frame[hy0:hy1, hx0:hx1] = header_bg
        himg = Image.fromarray(frame[hy0:hy1, hx0:hx1])
        ImageDraw.Draw(himg).text(
            (40 * S, 20 * S), f't = {t - t0:6.1f} / {t1 - t0:.1f} s    v = {vel:4.1f} m/s',
            font=f20, fill=(255, 255, 255))
        frame[hy0:hy1, hx0:hx1] = np.asarray(himg)

        x, y = R(R_IMU)[:2]
        imu.draw(frame, x, y, t)
        if gnss:
            x, y = R(R_GNSS)[:2]
            gnss.draw(frame, x, y, t)
        t_compose += time.time() - tc

        emit(frame)
        if k in stills:
            Image.fromarray(frame).save(args.out.with_name(f'{args.out.stem}_t{k / FPS:06.2f}.png'))
        done = k - k0 + 1
        if done % 100 == 0 or k == k1:
            el = time.time() - wall
            print(f'  {done}/{n} frames, {done / el:.2f} fps; per frame: compose '
                  f'{1e3 * t_compose / done:.0f} ms, waiting for panels '
                  f'{1e3 * t_wait / done:.0f} ms', flush=True)

    if args.outro > 0:
        emit(outro_card(W, H, S), int(round(args.outro * FPS)))
    ffmpeg.stdin.close()
    rc = ffmpeg.wait()
    panels.wait()
    panels_log.close()
    if rc != 0:
        sys.exit(f'ffmpeg failed ({rc})')
    print(f'{args.out}: {(time.time() - wall) / 60:.1f} min')


if __name__ == '__main__':
    main()
