"""MVSim world XML builder restricted to the geometry that mvsim-dataset-gen
ray-traces exactly: boxes (vertical prisms, yaw only), cylinders, spheres,
ramps (wedges, full 6-DoF pose), horizontal planes, vertical walls with
openings, and one elevation map.

Every block class has <skip_elevation_adjust/> and <static>true</static>, so its
z is exactly the one given here (MVSim otherwise moves blocks onto the
terrain under them) and loading thousands of them stays cheap.

Semantic labels: primitives added inside `with w.semantic('car'):` get that
class of labels.CLASSES, and those added inside `with w.instance():` share a
new instance id (e.g. the trunk and foliage of one tree).

Textures (rendering only): `to_xml(textures=...)` gives each plane and block
the tile of its semantic class, and Terrain.texture() paints the ground (textures.py).

Georeference: every world has its origin at GEOREFERENCE, with x east and y
north, for the GNSS receivers of the camera rig.

Lighting (rendering only): the sun direction and the ambient light of each
world (World.sun, World.ambient) and its lamps (World.lamp()): point
lights under the ceiling, optionally with a glowing panel on the ceiling,
an intangible block that the ray tracer skips. Cylinders and spheres are drawn
as polygons with enough sides to stay within CHORD_TOL (spheres: SPHERE_TOL,
foliage spheres: FOLIAGE_TOL) of the exact shape that the ray tracer uses.
"""
import math
from contextlib import contextmanager
from dataclasses import dataclass, field

import numpy as np

from . import labels


def _n(v, nd=3):
    """Compact number formatting for the XML (no trailing zeros)."""
    s = f'{v:.{nd}f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def _d(v):
    """Geometry dimensions are rounded to 1 cm (fewer distinct block classes)."""
    return round(float(v), 2)


# Visual tessellation of cylinders and spheres: sides of the polygon drawn
# for a circle of radius r, so that its chords deviate at most `tol` m from
# the circle, r (1 - cos(pi / N)), within SIDES. Spheres get a coarser
# tolerance: worlds have tens of thousands of them (GPU cost), and the
# foliage spheres (class vegetation: canopies, hedges, plants) a coarser one
# still (camera render time and memory; foliage outlines are irregular).
CHORD_TOL = 0.002
SPHERE_TOL = 0.004
FOLIAGE_TOL = 0.015
SIDES = (16, 128)
FOLIAGE_MIN_SIDES = 8


def sides(radius, tol=CHORD_TOL, min_sides=SIDES[0]):
    n = math.ceil(math.pi / math.acos(1.0 - tol / radius) - 1e-9)
    return min(max(n, min_sides), SIDES[1])


# Lamps: the light is LAMP_DROP m below the ceiling given to World.lamp(),
# and its panel (LAMP_MODEL, a 1 x 1 m square facing down, in the textures
# directory) PANEL_DROP m below it.
LAMP_MODEL = 'lamp.obj'
LAMP_DROP = 0.1
PANEL_DROP = 0.01


@dataclass
class Lamp:
    """A point light whose intensity fades to zero at `range` m (no other
    attenuation: broad, even light), casting shadows if `shadows`."""
    x: float
    y: float
    z: float
    range: float
    diffuse: float
    color: str
    shadows: bool

    def to_xml(self):
        return (f'<point_light><position>{_n(self.x)} {_n(self.y)} {_n(self.z)}</position>'
                f'<color>{self.color}</color><diffuse>{_n(self.diffuse, 2)}</diffuse>'
                f'<specular>{_n(0.3 * self.diffuse, 2)}</specular>'
                f'<attenuation_constant>1</attenuation_constant>'
                f'<attenuation_linear>0</attenuation_linear>'
                f'<attenuation_quadratic>0</attenuation_quadratic>'
                f'<range>{_n(self.range, 2)}</range>'
                f'<cast_shadows>{"true" if self.shadows else "false"}</cast_shadows>'
                f'</point_light>')


@dataclass
class Footprint:
    """2D footprint of a primitive, for top-view plots and clearance checks."""
    kind: str  # 'poly' or 'circle'
    data: tuple
    z_min: float
    z_max: float
    color: str
    drivable: bool = False  # a surface to drive or walk on (ramps, steps)


@dataclass
class World:
    name: str
    description: str
    extent: tuple  # (xmin, xmax, ymin, ymax), for plots and screenshots
    classes: dict = field(default_factory=dict)
    blocks: list = field(default_factory=list)
    elements: list = field(default_factory=list)
    footprints: list = field(default_factory=list)
    hidden: list = field(default_factory=list)  # not drawn in top views (roofs, slabs)
    block_zmin: list = field(default_factory=list)  # lowest z of each block (cutaways)
    block_label: list = field(default_factory=list)  # semantic class of each block
    block_caps: list = field(default_factory=list)  # whether each block has top/bottom faces
    element_zmin: list = field(default_factory=list)
    element_label: list = field(default_factory=list)  # semantic class of each element
    terrain: object = None
    n_prims: int = 0
    label: int = 0  # semantic class of the primitives being added
    inst: int = 0  # instance id of the primitives being added
    n_instances: int = 0
    n_unlabeled: int = 0  # primitives added outside any semantic() context
    transmission: float = 0.0  # share of the GNSS signal through the primitives being added
    sun: tuple = (45.0, 70.0)  # azimuth and elevation of the sun [deg]
    ambient: float = 0.4  # ambient light intensity
    lamps: list = field(default_factory=list)
    panels: list = field(default_factory=list)  # (x, y, z, yaw, lx, ly, color) of lamp panels

    # ------------------------------------------------------------------
    @contextmanager
    def semantic(self, name):
        """Primitives added inside get the semantic class `name`."""
        prev = self.label
        self.label = labels.CLASSES[name]
        try:
            yield
        finally:
            self.label = prev

    @contextmanager
    def gnss_transmission(self, share):
        """Primitives added inside let this share of the GNSS signal through
        (0, the default: opaque), e.g. a plastic cover."""
        prev = self.transmission
        self.transmission = share
        try:
            yield
        finally:
            self.transmission = prev

    @contextmanager
    def instance(self):
        """Primitives added inside share a new instance id."""
        prev = self.inst
        self.n_instances += 1
        self.inst = self.n_instances
        try:
            yield
        finally:
            self.inst = prev

    def _tags(self):
        """Tags of the primitive being added: its semantic labels (none if
        unlabeled) and GNSS transmission (none if opaque)."""
        s = ''
        if self.transmission > 0:
            s = f'<gnss_transmission>{self.transmission:g}</gnss_transmission>'
        if self.label == 0:
            self.n_unlabeled += 1
            return s
        s += f'<semantic_class>{self.label}</semantic_class>'
        if self.inst:
            s += f'<instance_id>{self.inst}</instance_id>'
        return s

    # ------------------------------------------------------------------
    def _class(self, geom_xml, color):
        key = f'<color>{color}</color>{geom_xml}'
        if key not in self.classes:
            self.classes[key] = f'c{len(self.classes):04d}'
        return self.classes[key]

    def _block(self, geom_xml, pose, color, zmin, name=None, intangible=False):
        cls = self._class(geom_xml, color)
        x, y, z, yaw, pitch, roll = pose
        self.block_zmin.append(zmin)
        self.block_label.append(self.label)
        self.block_caps.append(not any(f'type="{g}"' in geom_xml
                                       for g in ('sphere', 'ramp', 'semi_cylinder_bump')))
        tag = f'<block name="{name}" class="{cls}">' if name else f'<block class="{cls}">'
        extra = '<intangible>true</intangible>' if intangible else ''
        self.blocks.append(
            f'{tag}<init_pose3d>{_n(x)} {_n(y)} {_n(z)} '
            f'{_n(math.degrees(yaw), 2)} {_n(math.degrees(pitch), 2)} {_n(math.degrees(roll), 2)}'
            f'</init_pose3d>{extra}{self._tags()}</block>\n')
        self.n_prims += 1

    def paint(self, x, y, length, width, yaw, z=0.0, color=None):
        """Road paint: a strip `length` m long along `yaw` and `width` m wide,
        centered at (x, y) on a surface at height z. Rendering only: an
        intangible thin box (PAINT_THICKNESS), which the ray tracer skips."""
        c, s = math.cos(yaw), math.sin(yaw)
        ox = x - (c * length / 2 - s * width / 2)
        oy = y - (s * length / 2 + c * width / 2)
        geom = (f'<geometry type="box" lx="{_n(length)}" ly="{_n(width)}" '
                f'lz="{PAINT_THICKNESS}" />')
        self._block(geom, (ox, oy, z, yaw, 0.0, 0.0), color or PAINT_COLOR, z, intangible=True)

    def paint_arrow(self, x, y, yaw, z=0.0, length=5.0, color=None):
        """A straight road arrow painted with its tail at (x, y), pointing
        along `yaw` (see paint())."""
        head = 0.36 * length
        shaft = length - head
        c, s = math.cos(yaw), math.sin(yaw)
        self.paint(x + c * shaft / 2, y + s * shaft / 2, shaft, 0.18, yaw, z, color)
        w = 0.6
        geom = (f'<shape><pt>0 {_n(-w / 2)}</pt><pt>{_n(head)} 0</pt><pt>0 {_n(w / 2)}</pt>'
                f'</shape><zmin>0</zmin><zmax>{PAINT_THICKNESS}</zmax>')
        self._block(geom, (x + c * shaft, y + s * shaft, z, yaw, 0.0, 0.0), color or PAINT_COLOR,
                    z, intangible=True)

    # ------------------------------------------------------------------
    def box(self, cx, cy, z0, lx, ly, lz, yaw=0.0, color='#a0a0a0', drivable=False, plot=True,
            name=None):
        """Box centered at (cx, cy) in XY, from z0 to z0+lz, rotated `yaw` rad.
        MVSim's box origin is its corner, so it is shifted here. name: block
        name, for blocks that a sequence moves (see traffic.py)."""
        lx, ly, lz = _d(lx), _d(ly), _d(lz)
        c, s = math.cos(yaw), math.sin(yaw)
        ox = cx - (c * lx / 2 - s * ly / 2)
        oy = cy - (s * lx / 2 + c * ly / 2)
        geom = f'<geometry type="box" lx="{lx}" ly="{ly}" lz="{lz}" />'
        self._block(geom, (ox, oy, z0, yaw, 0.0, 0.0), color, z0, name)
        corners = [(cx + c * dx - s * dy, cy + s * dx + c * dy)
                   for dx, dy in ((-lx / 2, -ly / 2), (lx / 2, -ly / 2), (lx / 2, ly / 2),
                                  (-lx / 2, ly / 2))]
        fp = Footprint('poly', tuple(corners), z0, z0 + lz, color, drivable)
        (self.footprints if plot else self.hidden).append(fp)

    def box_between(self, x0, y0, x1, y1, z0, width, lz, color='#a0a0a0'):
        """A wall-like box of thickness `width` along the segment (x0,y0)-(x1,y1)."""
        length = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        self.box((x0 + x1) / 2, (y0 + y1) / 2, z0, length, width, lz, yaw, color)

    def cylinder(self, x, y, z0, radius, length, yaw=0.0, pitch=0.0, roll=0.0,
                 color='#806040'):
        """Cylinder whose axis starts at (x,y,z0) along the local +Z axis
        (vertical unless pitch/roll are given; pitch=pi/2 lays it along yaw)."""
        radius, length = _d(radius), _d(length)
        geom = (f'<geometry type="cylinder" radius="{radius}" '
                f'length="{length}" vertex_count="{sides(radius)}" />')
        horiz = abs(pitch) > 1e-6 or abs(roll) > 1e-6
        self._block(geom, (x, y, z0, yaw, pitch, roll), color, z0 - radius if horiz else z0)
        if abs(pitch) < 1e-6 and abs(roll) < 1e-6:
            self.footprints.append(Footprint('circle', (x, y, radius), z0, z0 + length, color))
        else:
            # Horizontal-ish: approximate footprint by the axis' bounding rectangle.
            ax = (math.cos(yaw) * math.sin(pitch), math.sin(yaw) * math.sin(pitch))
            x1, y1 = x + ax[0] * length, y + ax[1] * length
            nx, ny = -ax[1], ax[0]
            nrm = math.hypot(nx, ny) or 1.0
            nx, ny = nx / nrm * radius, ny / nrm * radius
            self.footprints.append(Footprint(
                'poly', ((x + nx, y + ny), (x1 + nx, y1 + ny), (x1 - nx, y1 - ny),
                         (x - nx, y - ny)), z0 - radius, z0 + radius, color))

    def sphere(self, x, y, z, radius, color='#40a040'):
        radius = _d(radius)
        foliage = self.label == labels.CLASSES['vegetation']
        n = sides(radius, FOLIAGE_TOL, FOLIAGE_MIN_SIDES) if foliage else sides(radius, SPHERE_TOL)
        geom = f'<geometry type="sphere" radius="{radius}" vertex_count="{n}" />'
        self._block(geom, (x, y, z, 0.0, 0.0, 0.0), color, z - radius)
        self.footprints.append(Footprint('circle', (x, y, radius), z - radius, z + radius, color))

    def ramp(self, x, y, z, lx, ly, lz, yaw=0.0, pitch=0.0, roll=0.0, color='#909090',
             drivable=False, plot=True):
        """MVSim ramp (wedge): in its local frame it rises from z=0 at x=0 to
        z=lz at x=lx, across y in [-ly/2, ly/2]. Pose is its local origin."""
        lx, ly, lz = _d(lx), _d(ly), _d(lz)
        geom = f'<geometry type="ramp" lx="{lx}" ly="{ly}" lz="{lz}" />'
        inverted = abs(roll) > math.pi / 2
        z_lo, z_hi = (z - lz, z) if inverted else (z, z + lz)
        self._block(geom, (x, y, z, yaw, pitch, roll), color, z_lo)
        c, s = math.cos(yaw), math.sin(yaw)
        corners = [(x + c * dx - s * dy, y + s * dx + c * dy)
                   for dx, dy in ((0, -ly / 2), (lx, -ly / 2), (lx, ly / 2), (0, ly / 2))]
        fp = Footprint('poly', tuple(corners), z_lo, z_hi, color, drivable)
        (self.footprints if plot else self.hidden).append(fp)

    def hplane(self, xmin, xmax, ymin, ymax, z, color='#c0c0c0', plot=False):
        """Horizontal rectangle (zero thickness), e.g. floors or ceilings."""
        self.elements.append(
            f'\t<element class="horizontal_plane"><x_min>{xmin:.4f}</x_min><x_max>{xmax:.4f}'
            f'</x_max><y_min>{ymin:.4f}</y_min><y_max>{ymax:.4f}</y_max><z>{z:.4f}</z>'
            f'<color>{color}</color><cull_face>NONE</cull_face>{self._tags()}</element>\n')
        self.element_zmin.append(z)
        self.element_label.append(self.label)
        self.n_prims += 1
        if plot:
            self.footprints.append(Footprint(
                'poly', ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)), z, z, color))

    def wall(self, x0, y0, x1, y1, z0, height, thickness=0.2, openings=(), color='#d0d0c8'):
        """Vertical wall with optional openings: a list of dicts with keys
        kind ('door'|'window'), pos (0..1 along the wall), width, z_min, z_max
        (relative to the wall base). Openings are through-gaps for the LiDAR."""
        ops = ''.join(
            f'<{o["kind"]} position="{o["pos"]:.4f}" width="{o["width"]:.4f}" '
            f'z_min="{o["z_min"]:.4f}" z_max="{o["z_max"]:.4f}"/>' for o in openings)
        self.elements.append(
            f'\t<element class="vertical_plane"><x0>{x0:.4f}</x0><y0>{y0:.4f}</y0>'
            f'<x1>{x1:.4f}</x1><y1>{y1:.4f}</y1><z>{z0:.4f}</z><height>{height:.4f}</height>'
            f'<thickness>{thickness:.4f}</thickness><color>{color}</color>'
            f'<cull_face>BACK</cull_face>{ops}{self._tags()}</element>\n')
        self.element_zmin.append(z0)
        self.element_label.append(self.label)
        self.n_prims += 1 + 2 * len(openings)
        length = math.hypot(x1 - x0, y1 - y0)
        if length <= 0:
            return
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        nx, ny = -uy * thickness / 2, ux * thickness / 2
        # Footprints of the solid parts: [a, b] spans along the wall with
        # their z range (relative to z0), mirroring how MVSim splits it.
        cuts = sorted({0.0, length} | {min(max(o['pos'] * length + d * o['width'] / 2, 0.0), length)
                                       for o in openings for d in (-1, 1)})
        for a, b in zip(cuts[:-1], cuts[1:]):
            if b - a < 1e-6:
                continue
            mid = (a + b) / 2
            op = next((o for o in openings
                       if abs(mid - o['pos'] * length) <= o['width'] / 2), None)
            spans = [(0.0, height)] if op is None else [(0.0, op['z_min']), (op['z_max'], height)]
            for zl, zh in spans:
                if zh - zl < 1e-4:
                    continue
                pa = (x0 + ux * a, y0 + uy * a)
                pb = (x0 + ux * b, y0 + uy * b)
                self.footprints.append(Footprint(
                    'poly', ((pa[0] + nx, pa[1] + ny), (pb[0] + nx, pb[1] + ny),
                             (pb[0] - nx, pb[1] - ny), (pa[0] - nx, pa[1] - ny)),
                    z0 + zl, z0 + zh, color))

    def lamp(self, x, y, ceiling, range, diffuse, color='#fff4e6', shadows=False, panel=None,
             yaw=0.0):
        """A lamp under a ceiling at height `ceiling` (see Lamp). panel:
        (lx, ly) of its glowing panel, rotated `yaw` rad, or None."""
        self.lamps.append(Lamp(x, y, ceiling - LAMP_DROP, range, diffuse, color, shadows))
        if panel is not None:
            self.lamp_panel(x, y, ceiling, panel, color, yaw)

    def lamp_panel(self, x, y, ceiling, size, color='#fff4e6', yaw=0.0):
        """A glowing lamp panel of size (lx, ly) under a ceiling at `ceiling`."""
        self.panels.append((x, y, ceiling - PANEL_DROP, yaw, size[0], size[1], color))

    def _lights_xml(self):
        out = ['\t<lights>\n\t\t<enable_shadows>true</enable_shadows>\n',
               f'\t\t<light_azimuth_deg>{_n(self.sun[0], 1)}</light_azimuth_deg>\n',
               f'\t\t<light_elevation_deg>{_n(self.sun[1], 1)}</light_elevation_deg>\n',
               f'\t\t<light_ambient>{_n(self.ambient, 2)}</light_ambient>\n']
        out.extend(f'\t\t{lamp.to_xml()}\n' for lamp in self.lamps)
        out.append('\t</lights>\n')
        return out

    def _panels_xml(self, model, keep):
        """Glowing lamp panels: intangible blocks (not ray-traced) with an
        emissive model that casts no shadows."""
        out = []
        names = {}
        for x, y, z, yaw, lx, ly, color in self.panels:
            key = (lx, ly, color)
            if key not in names:
                names[key] = f'lamp{len(names):02d}'
                out.append(
                    f'<block:class name="{names[key]}"><static>true</static>'
                    f'<skip_elevation_adjust/><intangible>true</intangible><visual>'
                    f'<model_uri>{model}</model_uri><model_scale>{_n(lx)} {_n(ly)} 1</model_scale>'
                    f'<model_color>{color}</model_color><model_emissive>{color}</model_emissive>'
                    f'<cast_shadows>false</cast_shadows></visual></block:class>\n')
            if keep(z):
                out.append(f'<block class="{names[key]}"><init_pose3d>{_n(x)} {_n(y)} {_n(z)} '
                           f'{_n(math.degrees(yaw), 2)} 0 0</init_pose3d></block>\n')
        return out

    def set_terrain(self, terrain):
        """The world's elevation map: natural ground unless a semantic()
        context says otherwise."""
        self.terrain = terrain
        terrain.label = self.label or labels.CLASSES['terrain']
        terrain.tags = f'<semantic_class>{terrain.label}</semantic_class>'
        self.n_prims += 1

    # ------------------------------------------------------------------
    def to_xml(self, header_comment='', cut_z=None, textures=None):
        """World XML. cut_z: drop everything whose lowest point is above it
        (cutaway renders of indoor worlds; never used for datasets).
        textures: a textures.Textures to texture the planes, blocks and terrain
        (None: plain colors, and the terrain only if it has paint)."""
        keep = (lambda zmin: True) if cut_z is None else (lambda zmin: zmin < cut_z)
        out = ['<mvsim_world version="1.0">\n']
        out.append('\t<!--\n')
        for line in (header_comment or self.description).strip().splitlines():
            out.append(f'\t  {line}\n')
        out.append('\t  Generated by tools/build_worlds.py: edit the world.py next to this\n'
                   '\t  file and rebuild, do not edit this XML by hand.\n\t-->\n')
        out.append('\t<simul_timestep>0.01</simul_timestep>\n')
        # GUI settings (screenshots); ignored by mvsim-dataset-gen:
        out.append('\t<gui><ortho>false</ortho><show_forces>false</show_forces></gui>\n')
        # Lights: rendering only (GUI, screenshots, cameras), not LiDAR or IMU:
        out.extend(self._lights_xml())
        # Geodetic position of the world origin, for GNSS receivers (ENU along
        # the world axes):
        lat, lon, h = GEOREFERENCE
        out.append(f'\t<georeference><latitude>{lat}</latitude><longitude>{lon}</longitude>'
                   f'<height>{h}</height></georeference>\n')
        if self.terrain is not None:
            ground = textures is not None and textures.ground(self.terrain.label) is not None
            detail = textures.detail(self.terrain.label) if textures is not None else ''
            out.append(self.terrain.to_xml(textured=ground, detail=detail))
        for e, zm, lab in zip(self.elements, self.element_zmin, self.element_label):
            if keep(zm):
                out.append(textures.element(e, lab) if textures is not None else e)
        for geom, cls in self.classes.items():
            out.append(f'<block:class name="{cls}"><static>true</static><skip_elevation_adjust/>'
                       f'{geom}</block:class>\n')
        out.extend(textures.block(b, lab, caps) if textures is not None else b
                   for b, zm, lab, caps in zip(self.blocks, self.block_zmin, self.block_label,
                                               self.block_caps)
                   if keep(zm))
        # After the other blocks, so that their default names do not change:
        prefix = textures.prefix if textures is not None else TEXTURE_DIR
        out.extend(self._panels_xml(f'{prefix}/{LAMP_MODEL}', keep))
        # The sensor rig: chosen at generation time with the MVSIM_LIO_RIG
        # environment variable (path to a rigs/*.rig.xml file).
        out.append('\t<include file="$env{MVSIM_LIO_RIG}" />\n')
        out.append('</mvsim_world>\n')
        return ''.join(out)


# Road paint (World.paint(), World.paint_arrow()): color, and thickness [m] (a
# thin box above the road surface, thick enough for the depth buffer at range).
PAINT_COLOR = '#e4e4dc'
PAINT_THICKNESS = 0.01

# Latitude, longitude [deg] and ellipsoidal height [m] of the origin of every
# world. GNSS errors do not depend on it (no satellite geometry is modeled).
GEOREFERENCE = (37.0, -2.5, 50.0)

C_ASPHALT = (58, 61, 66)
C_MARKING = (225, 225, 215)


def paint_road(rgb, x, d, lo, hi, solid=(), dashed=(), line=0.3, dash=(4.0, 8.0)):
    """Paints a road in a ground texture (Terrain's paint): asphalt where the
    lateral offset d of a pixel from the road axis is within [lo, hi], solid
    lines at the offsets `solid` and dashed ones at `dashed` (dash[0] m of
    line, dash[1] m of gap along x)."""
    rgb[(d >= lo) & (d <= hi)] = C_ASPHALT
    for off in solid:
        rgb[np.abs(d - off) <= line / 2] = C_MARKING
    on = np.mod(x, dash[0] + dash[1]) < dash[0]
    for off in dashed:
        rgb[(np.abs(d - off) <= line / 2) & on] = C_MARKING


# The shared textures directory, as seen from a world.xml (textures.TILE_PREFIX).
TEXTURE_DIR = '../textures'

# The painted ground of a world (Terrain.texture()) and its normal map, next
# to its world.xml.
TEXTURE_FILE = 'terrain.png'
NORMAL_FILE = 'terrain_normal.png'


class Terrain:
    """Elevation map sampled from an analytic, smooth z = f(x, y) function, so
    that trajectories can follow it exactly (no grid kinks under the wheels).
    Matrix rows run along X and columns along Y, as MVSim expects."""

    def __init__(self, f, xmin, xmax, ymin, ymax, resolution, color='#90a878', paint=None,
                 paint_res=(1.0, 0.25)):
        """paint: optional paint(X, Y, rgb) that colors the ground (a road,
        its markings) in the texture `rgb` (uint8, pre-filled with `color`),
        whose pixels are centered at X, Y and measure paint_res = (along x,
        along y) m. Rendering only: the ray tracer sees the heights alone."""
        self.f = f
        self.paint = paint
        self.paint_res = paint_res
        self.res = resolution
        self.nx = int(round((xmax - xmin) / resolution)) + 1
        self.ny = int(round((ymax - ymin) / resolution)) + 1
        self.xmin, self.ymin = xmin, ymin
        self.xmax = xmin + (self.nx - 1) * resolution
        self.ymax = ymin + (self.ny - 1) * resolution
        self.color = color
        xs = xmin + resolution * np.arange(self.nx)
        ys = ymin + resolution * np.arange(self.ny)
        X, Y = np.meshgrid(xs, ys, indexing='ij')
        self.Z = np.asarray(f(X, Y), dtype=float)
        self.label = 0  # semantic class, set by World.set_terrain()
        self.tags = ''

    def height(self, x, y):
        return self.f(np.asarray(x, dtype=float), np.asarray(y, dtype=float))

    def texture_res(self, ground_res=None):
        """Pixel size (along x, along y) [m] of the ground texture."""
        return self.paint_res if self.paint is not None else (ground_res, ground_res)

    def texture(self, ground=None, ground_res=None, relief=False):
        """The ground texture as an RGB image (rows along X, columns along
        Y, the layout MVSim maps onto the mesh), or None if there is nothing
        to paint. ground: optional ground(X, Y, rgb, hm, res) that paints the
        bare ground (textures.py) under `paint`, with pixels of ground_res m
        (paint_res if the terrain has paint). relief: also return the height
        map of the bare ground [mm] (for its normal map; flat where `paint`
        painted), as (rgb, hm)."""
        if self.paint is None and ground is None:
            return None
        rx, ry = self.texture_res(ground_res)
        nx = int(round((self.xmax - self.xmin) / rx))
        ny = int(round((self.ymax - self.ymin) / ry))
        xs = self.xmin + rx * (np.arange(nx) + 0.5)
        ys = self.ymin + ry * (np.arange(ny) + 0.5)
        rgb = np.empty((nx, ny, 3), dtype=np.uint8)
        rgb[:] = [int(self.color[i:i + 2], 16) for i in (1, 3, 5)]
        hm = np.zeros((nx, ny), dtype=np.float32) if relief else None
        for i in range(0, nx, 256):  # in blocks of rows: bounded memory
            X, Y = np.meshgrid(xs[i:i + 256], ys, indexing='ij')
            block = rgb[i:i + 256]
            hblock = None if hm is None else hm[i:i + 256]
            if ground is not None:
                ground(X, Y, block, hblock, max(rx, ry))
            if self.paint is not None:
                before = block.copy()
                self.paint(X, Y, block)
                if hblock is not None:
                    hblock[(block != before).any(axis=-1)] = 0.0
        return (rgb, hm) if relief else rgb

    def to_xml(self, textured=False, detail=''):
        """textured: the ground texture has a bare-ground layer (see texture()),
        with a normal map. detail: detail texture tags (Textures.detail())."""
        rows = ';\n'.join(' '.join(f'{v:.3f}' for v in row) for row in self.Z)
        has_tex = self.paint is not None or textured
        tex = f'\n\t\t<texture_image>{TEXTURE_FILE}</texture_image>' if has_tex else ''
        if textured:
            tex += f'\n\t\t<normal_map_image>{NORMAL_FILE}</normal_map_image>'
        if detail:
            tex += f'\n\t\t{detail}'
        return (f'\t<element class="elevation_map">\n\t\t<resolution>{self.res}</resolution>\n'
                f'\t\t<corner_min_x>{self.xmin}</corner_min_x>\n'
                f'\t\t<corner_min_y>{self.ymin}</corner_min_y>\n'
                f'\t\t<mesh_color>{self.color}</mesh_color>{self.tags}{tex}\n'
                f'\t\t<elevation_data_matrix>[\n{rows}\n]</elevation_data_matrix>\n'
                f'\t</element>\n')
