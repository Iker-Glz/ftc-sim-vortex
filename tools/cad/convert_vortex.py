"""
Converts an Onshape glTF export of Vortex 23481's robot (document "so 3", tab "Assembly General") into the compact model
FTC-Sim draws for it (desktop-ui/src/main/resources/dev/ftcsim/ui/model/vortex.model).

    python convert_vortex.py <robot.glb or robot.gltf> <out vortex.model> [triangle budget] [--list]

--list prints every part kept, with its group, what stands in for it, its triangles, centre and size in the simulator's
frame (millimetres), which is how to find the axes again in a newer export.

Needs only numpy: the input must have plain accessors (not Draco), as Onshape's and OpenCASCADE's exports write them.

The model has to be small, so every part is replaced by something cheaper of the same size and place:

  * round parts (gears, pulleys, hubs, rollers, intake wheels, shafts, motors): a cylinder, or a ring when the part is
    hollow, fitted to the part's axis, radius and length;
  * the four mecanum wheels: built from scratch (two side discs, an axle and ten angled rollers) at the CAD's place and the
    profile's 104 mm;
  * small parts (under 50 mm) and parts that nearly fill their box (hubs, servos, blocks, boards): a box of their size;
  * anything else: the part's own mesh with its vertices merged on a grid a few millimetres wide, which keeps plates, their
    large holes and brackets and drops the detail; a box when even that is too heavy.

Fasteners, bearings and parts under 12 mm are left out. The robot is split into the rigid groups that move: the wheels,
the turret with the shooter on it, the flywheel, the intake roller, the three indexer rollers (all on the conveyor joint)
and the two flower arms with their ramp. Coordinates leave in the simulator's frame: X forward, Y left, Z up, the origin
between the four wheels at the height of the chassis box's centre (RobotProfiles.vortexChassis(): 10 mm clearance plus half
of 300 mm). The CAD faces -Y with +X to its left and Z up; glTF's Y-up axes are turned to it first.

The axes below were measured on the export the team committed for AdvantageScope on 6 December 2026
(advantagescope/Robot_Vortex23481/model.glb, commit b8734c1 of their repository, removed again in 3807257):

    git -C <checkout> show b8734c1:advantagescope/Robot_Vortex23481/model.glb > model.glb

(in cmd or bash: PowerShell 5.1's > re-encodes the bytes, so there run it through cmd /c "...").

The turret and the flower arms are moved so that they turn about the axes RobotProfiles.vortex() has, from the current
CAD: that export's turret stands 12.85 mm further forward and its arm hinge 7.4 mm lower. For a newer export, measure the
axes again (--list prints the names and centres of its parts) and change the constants.
"""
import base64, collections, gzip, json, math, re, struct, sys
import numpy as np

# ---- what the simulator's profile says (RobotProfiles) ----------------------------------------------------------------
WHEEL_RADIUS = 0.052             # vortexChassis(): 104 mm wheels
WHEEL_WIDTH = 0.044
BODY_CENTRE = 0.160              # the chassis box's centre above the tiles
TURRET_AXIS_X = -0.02365         # VORTEX_TURRET_AXIS_X
FLOWER_PIVOT_XZ = (0.17675, -0.0157)   # VORTEX_FLOWER_RAMP's pivot

# ---- the export: axes in the CAD frame, millimetres ---------------------------------------------------------------------
TURRET_AXIS_CAD = (-1.5, 48.2)   # x, y of the turret's ring gear ("engrane")
TURRET_DECK_TOP = 112.0          # z: parts of the turret assembly above this and near the axis turn with it
TURRET_RADIUS = 70.0
FLYWHEEL_AXIS_CAD = (-19.3, 162.8)     # y, z of the flywheel ("Core"), along x
INTAKE_AXIS_CAD = (-160.9, -22.2)      # y, z of the intake shaft, along x
CONVEYOR_AXES_CAD = ((-103.7, -4.0), (-60.8, 17.0), (-9.0, 46.8))   # y, z of the indexer's three roller shafts
FLOWER_PIVOT_CAD = (-137.2, 17.6)      # y, z of the flower arms' hinge (their second 48-tooth gears)
FLOWER_RAMP_CENTRE_CAD = (-314.7, 29.3)  # y, z of the ramp's centre as the CAD poses the arms
AXIS_REACH = 32.0                # parts whose centre is this close to a roller's axis turn with it

FASTENER = re.compile(r'(?i)screw|bolt|\bnut\b|nylock|washer|rivet|standoff|spacer|insert|bhcs|shcs|set screw|retaining|'
                      r'e-clip|\bpin\b|collar|M\d+ x|sticker')
BEARING = re.compile(r'(?i)bearing')
KEEP_SMALL = re.compile(r'(?i)servo|sensor|3124-0001|hub|switch|led|light')
ROUND_NAME = re.compile(r'(?i)gear|pulley|hub|wheel|roller|shaft|axle|motor|sleeve|gearbox|^core|helical|engrane|sprocket|'
                        r'so67|2106-|5203')
WHEEL = re.compile(r'(?i)mecanum wheel')
TURRET_ASSEMBLY = re.compile(r'(?i)^torreta')
SHOOTER_ASSEMBLY = re.compile(r'(?i)^shooter')
BELT = re.compile(r'(?i)\bbelt\b')     # a belt runs between pulleys, so it does not turn with either
FLOWER_ARM = re.compile(r'(?i)brazo flower')
FLOWER_RAMP = re.compile(r'(?i)rampa flower')
MIN_SIZE = 0.012
BOX_BELOW = 0.050                # parts smaller than this that are not round become boxes
BOX_FILL = 0.80                  # and so do parts whose volume fills this much of their box

TO_CAD = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], dtype=float)   # glTF Y up -> CAD Z up


# ---- reading the export --------------------------------------------------------------------------------------------------

def load(path):
    if path.lower().endswith('.glb'):
        data = open(path, 'rb').read()
        json_length, _ = struct.unpack_from('<II', data, 12)
        gltf = json.loads(data[20:20 + json_length])
        offset = 20 + json_length
        bin_length, _ = struct.unpack_from('<II', data, offset)
        return gltf, data[offset + 8: offset + 8 + bin_length]
    gltf = json.load(open(path, 'r', encoding='utf-8'))
    return gltf, base64.b64decode(gltf['buffers'][0]['uri'].split(',', 1)[1])


def local_matrix(node):
    if 'matrix' in node:
        return np.array(node['matrix'], dtype=float).reshape(4, 4).T
    m = np.eye(4)
    x, y, z, w = node.get('rotation', [0, 0, 0, 1])
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    m[:3, :3] = rotation * np.array(node.get('scale', [1, 1, 1]))
    m[:3, 3] = node.get('translation', [0, 0, 0])
    return m


def material_colour(material):
    factor = material.get('pbrMetallicRoughness', {}).get('baseColorFactor')
    return tuple(factor[:3]) if factor else (0.6, 0.6, 0.6)


class Export:
    def __init__(self, path):
        self.gltf, self.blob = load(path)
        g = self.gltf
        self.nodes, self.meshes, self.accessors, self.views = g['nodes'], g['meshes'], g['accessors'], g['bufferViews']
        self.materials = g.get('materials', [])
        self.instances = []   # (node index, ancestor names, world matrix in the CAD frame)

        def walk(i, parent, names):
            node = self.nodes[i]
            world = parent @ local_matrix(node)
            here = names + [node.get('name', '#%d' % i)]
            if 'mesh' in node:
                self.instances.append((i, here, TO_CAD @ world))
            for child in node.get('children', []):
                walk(child, world, here)
        for root in g['scenes'][g.get('scene', 0)]['nodes']:
            walk(root, np.eye(4), [])

    def attribute(self, index):
        a = self.accessors[index]
        v = self.views[a['bufferView']]
        dtype = np.dtype({5121: 'u1', 5123: '<u2', 5125: '<u4', 5126: '<f4'}[a['componentType']])
        width = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]
        out = np.ndarray((a['count'], width), dtype=dtype, buffer=self.blob,
                         offset=v.get('byteOffset', 0) + a.get('byteOffset', 0),
                         strides=(v.get('byteStride', width * dtype.itemsize), dtype.itemsize))
        return out.astype(np.float64 if dtype.kind == 'f' else np.int64)

    def primitives(self, node_index, world):
        """The node's triangles in the CAD frame, metres: list of (points, triangles, rgb)."""
        out = []
        for p in self.meshes[self.nodes[node_index]['mesh']]['primitives']:
            if p.get('mode', 4) != 4:
                continue
            points = self.attribute(p['attributes']['POSITION'])
            points = (world @ np.c_[points, np.ones(len(points))].T).T[:, :3]
            if 'indices' in p:
                tris = self.attribute(p['indices']).reshape(-1, 3)
            else:
                tris = np.arange(len(points)).reshape(-1, 3)
            rgb = material_colour(self.materials[p['material']]) if 'material' in p else (0.6, 0.6, 0.6)
            out.append((points, tris, rgb))
        return out


# ---- frames ----------------------------------------------------------------------------------------------------------------

class Frame:
    """CAD metres to the simulator's chassis frame, from where the export's wheels are."""

    def __init__(self, centre_x, centre_y, axle_z):
        self.cx, self.cy, self.cz = centre_x, centre_y, axle_z + (BODY_CENTRE - WHEEL_RADIUS)

    def points(self, p):
        return np.c_[-(p[:, 1] - self.cy), p[:, 0] - self.cx, p[:, 2] - self.cz]

    def point(self, x, y, z):
        return np.array([-(y - self.cy), x - self.cx, z - self.cz])


# ---- shapes ----------------------------------------------------------------------------------------------------------------

def segments_for(radius):
    return 8 if radius < 0.006 else 12 if radius < 0.016 else 16 if radius < 0.035 else 24


def perpendicular(axis):
    helper = np.array([1.0, 0.0, 0.0]) if abs(axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(axis, helper)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(axis, e1)


def cylinder(centre, axis, radius, half_length, inner=None, segs=None):
    """A cylinder about the axis, or a ring when `inner` is a radius; (points, triangles)."""
    e1, e2 = perpendicular(axis)
    n = segs or segments_for(radius)
    angles = np.arange(n) * (2.0 * math.pi / n)
    ring = np.cos(angles)[:, None] * e1 + np.sin(angles)[:, None] * e2
    lo, hi = centre - axis * half_length, centre + axis * half_length
    pts = [lo + ring * radius, hi + ring * radius]
    idx = np.arange(n)
    nxt = (idx + 1) % n
    tris = [np.c_[idx, nxt, n + idx], np.c_[nxt, n + nxt, n + idx]]
    if inner is None:
        pts += [lo[None, :], hi[None, :]]
        tris += [np.c_[np.full(n, 2 * n), nxt, idx], np.c_[np.full(n, 2 * n + 1), n + idx, n + nxt]]
    else:
        pts += [lo + ring * inner, hi + ring * inner]
        i_lo, i_hi = 2 * n, 3 * n
        tris += [np.c_[i_lo + idx, i_lo + nxt, idx], np.c_[nxt, idx, i_lo + nxt]]
        tris += [np.c_[i_hi + idx, n + idx, i_hi + nxt], np.c_[n + nxt, i_hi + nxt, n + idx]]
        tris += [np.c_[i_lo + idx, i_hi + idx, i_lo + nxt], np.c_[i_hi + idx, i_hi + nxt, i_lo + nxt]]
    return np.concatenate(pts), np.concatenate(tris).astype(np.int64)


def box(centre, axes, half):
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float)
    pts = centre + (corners * half) @ np.asarray(axes)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for a, b, c, d in quads:
        tris += [(a, b, c), (a, c, d)]
    return pts, np.array(tris, dtype=np.int64)


def mecanum_wheel(centre, flip):
    """A 104 mm mecanum wheel about the simulator's Y axis: list of (points, triangles, rgb)."""
    axis = np.array([0.0, 1.0, 0.0])
    scale = WHEEL_RADIUS / 0.0567
    out = []
    for side in (-1.0, 1.0):
        p, t = cylinder(centre + axis * side * (WHEEL_WIDTH / 2 - 0.0025), axis, 0.040 * scale, 0.0015, segs=20)
        out.append((p, t, (0.62, 0.62, 0.64)))
    p, t = cylinder(centre, axis, 0.011, WHEEL_WIDTH / 2, segs=10)
    out.append((p, t, (0.35, 0.35, 0.37)))
    count = 10
    for k in range(count):
        theta = 2.0 * math.pi * k / count
        radial = np.array([math.cos(theta), 0.0, math.sin(theta)])
        tangent = np.array([-math.sin(theta), 0.0, math.cos(theta)])
        roller = (axis + flip * tangent) / math.sqrt(2.0)
        p, t = cylinder(centre + radial * 0.0455 * scale, roller, 0.0112 * scale, WHEEL_WIDTH / 2 * 0.95, segs=8)
        out.append((p, t, (0.10, 0.10, 0.11) if k % 2 == 0 else (0.16, 0.16, 0.17)))
    return out


def fit_round(points, named_round):
    """
    A cylinder or ring that stands in for the points, or None when their cross-section is not round: within 5 percent, or
    15 percent for a part whose name says it is round (a hub with flats, a gear's teeth).
    """
    mean = points.mean(axis=0)
    _, axes = np.linalg.eigh(np.cov((points - mean).T))
    q = (points - mean) @ axes
    lo, hi = q.min(axis=0), q.max(axis=0)
    centre_q = (lo + hi) / 2.0
    half = (hi - lo) / 2.0
    tolerance = 0.15 if named_round else 0.05
    best = None
    for k in range(3):
        a, b = [j for j in range(3) if j != k]
        if min(half[a], half[b]) <= 0 or abs(half[a] - half[b]) > tolerance * max(half[a], half[b]):
            continue
        radial = np.hypot(q[:, a] - centre_q[a], q[:, b] - centre_q[b])
        radius = (half[a] + half[b]) / 2.0
        if radial.max() > radius * (1.0 + tolerance):
            continue   # corners stick out: a square or a polygon, not a circle
        score = abs(half[a] - half[b]) / radius
        if best is None or score < best[0]:
            best = (score, k, radius, half[k], radial.min())
    if best is None:
        return None
    _, k, radius, half_length, inner = best
    centre = mean + centre_q @ axes.T
    axis = axes[:, k]
    if half_length < 0.0005:
        half_length = 0.0005
    return cylinder(centre, axis, radius, half_length, inner if inner > 0.35 * radius else None)


def merge_on_grid(points, tris, cell):
    """The mesh with its vertices merged within a grid of the cell size, dropping what collapses."""
    keys = np.floor(points / cell).astype(np.int64)
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    inverse = inverse.ravel()
    sums = np.zeros((len(first), 3))
    np.add.at(sums, inverse, points)
    merged = sums / np.bincount(inverse, minlength=len(first))[:, None]
    t = inverse[tris]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    if len(t) == 0:
        return merged[:0], t
    rolled = np.where((t[:, [0]] <= t[:, [1]]) & (t[:, [0]] <= t[:, [2]]), t,
                      np.where(t[:, [1]] <= t[:, [2]], t[:, [1, 2, 0]], t[:, [2, 0, 1]]))
    _, keep = np.unique(rolled, axis=0, return_index=True)
    t = t[np.sort(keep)]
    used, compact = np.unique(t.ravel(), return_inverse=True)
    return merged[used], compact.reshape(-1, 3)


def tightest_box(points):
    """The smaller of the box along the points' principal axes and the box along the frame's: (centre, axes, half sizes)."""
    best = None
    mean = points.mean(axis=0)
    _, principal = np.linalg.eigh(np.cov((points - mean).T))
    for axes in (principal.T, np.eye(3)):
        q = (points - mean) @ axes.T
        lo, hi = q.min(axis=0), q.max(axis=0)
        volume = float(np.prod(np.maximum(hi - lo, 1e-6)))
        if best is None or volume < best[0]:
            best = (volume, mean + ((lo + hi) / 2.0) @ axes, axes, np.maximum((hi - lo) / 2.0, 0.0008))
    return best


def enclosed_volume(parts):
    """The volume the triangles enclose (from the divergence theorem; a closed mesh's, as CAD exports are)."""
    total = 0.0
    for points, tris, _ in parts:
        a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
        total += float(np.einsum('ij,ij->i', a, np.cross(b, c)).sum()) / 6.0
    return abs(total)


def dominant_colour(parts):
    """The colour with the largest share of the part's surface."""
    area = collections.Counter()
    for points, tris, rgb in parts:
        a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
        area[rgb] += float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum())
    return area.most_common(1)[0][0]


def stand_in(parts, named_round):
    """What the model draws for one part given as (points, triangles, rgb) in the simulator's frame; and what it is."""
    points = np.concatenate([p for p, _, _ in parts])
    extent = float((points.max(axis=0) - points.min(axis=0)).max())
    fitted = fit_round(points, named_round)
    if fitted is not None:
        return [(fitted[0], fitted[1], dominant_colour(parts))], 'cylinder'
    box_volume, centre, axes, half = tightest_box(points)
    if extent < BOX_BELOW or enclosed_volume(parts) > BOX_FILL * box_volume:
        p, t = box(centre, axes, half)
        return [(p, t, dominant_colour(parts))], 'box'
    cap = int(min(300, max(60, extent * 1000 * 1.6)))
    cell = min(max(extent / 30.0, 0.0025), 0.008)
    for _ in range(6):
        out = []
        for p, t, rgb in parts:
            mp, mt = merge_on_grid(p, t, cell)
            if len(mt):
                out.append((mp, mt, rgb))
        if out and sum(len(t) for _, t, _ in out) <= cap:
            return out, 'mesh'
        cell *= 1.4
    p, t = box(centre, axes, half)
    return [(p, t, dominant_colour(parts))], 'box'


# ---- the robot ---------------------------------------------------------------------------------------------------------------

def main():
    listing = '--list' in sys.argv
    args = [a for a in sys.argv[1:] if a != '--list']
    src, dst = args[0], args[1]
    budget = int(args[2]) if len(args) > 2 else 30000
    export = Export(src)

    # The wheels: each outermost "Mecanum Wheel" assembly's vertices, whose box is centred on the hub.
    wheels = collections.defaultdict(list)
    for i, names, world in export.instances:
        tops = [k for k, n in enumerate(names) if WHEEL.search(n)]
        if tops:
            key = '/'.join(names[:tops[0] + 1])
            for points, _, _ in export.primitives(i, world):
                wheels[key].append(points)
    if len(wheels) != 4:
        raise ValueError('expected four mecanum wheels, found %d' % len(wheels))
    hubs = {key: (np.concatenate(pts).min(axis=0) + np.concatenate(pts).max(axis=0)) / 2.0 for key, pts in wheels.items()}
    centres = np.array(list(hubs.values()))
    frame = Frame(centres[:, 0].mean(), centres[:, 1].mean(), centres[:, 2].mean())
    wheel_groups = {}
    for key, hub in hubs.items():
        front, left = hub[1] < frame.cy, hub[0] > frame.cx
        name = 'wheel.' + ('f' if front else 'r') + ('l' if left else 'r')
        wheel_groups[name] = (frame.point(*hub), 1.0 if name in ('wheel.fl', 'wheel.rr') else -1.0)
    print('wheels', {k: [round(v * 1000, 1) for v in c] for k, (c, _) in sorted(wheel_groups.items())})

    mm = 0.001
    turret_cad = frame.point(TURRET_AXIS_CAD[0] * mm, TURRET_AXIS_CAD[1] * mm, TURRET_DECK_TOP * mm)
    turret_shift = np.array([TURRET_AXIS_X - turret_cad[0], -turret_cad[1], 0.0])
    flower_cad = frame.point(0.0, FLOWER_PIVOT_CAD[0] * mm, FLOWER_PIVOT_CAD[1] * mm)
    flower_shift = np.array([FLOWER_PIVOT_XZ[0] - flower_cad[0], 0.0, FLOWER_PIVOT_XZ[1] - flower_cad[2]])
    flower_rest = math.atan2(FLOWER_RAMP_CENTRE_CAD[1] - FLOWER_PIVOT_CAD[1], FLOWER_PIVOT_CAD[0] - FLOWER_RAMP_CENTRE_CAD[0])
    print('turret moved by', np.round(turret_shift * 1000, 2), 'mm; flower arms by', np.round(flower_shift * 1000, 2),
          'mm; the CAD poses the arms', round(math.degrees(flower_rest), 2), 'degrees above level')

    def axis_line(y, z):
        return frame.point(0.0, y * mm, z * mm)

    def near_axis(centre, line, reach=AXIS_REACH * mm):
        return math.hypot(centre[0] - line[0], centre[2] - line[2]) < reach

    flywheel_line = axis_line(*FLYWHEEL_AXIS_CAD)
    intake_line = axis_line(*INTAKE_AXIS_CAD)
    conveyor_lines = [axis_line(*a) for a in CONVEYOR_AXES_CAD]

    # group: (parent, joint, pivot, axis, sign, rest)
    y_axis, z_axis = np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    groups = collections.OrderedDict()
    groups['base'] = (None, '', np.zeros(3), z_axis, 1.0, 0.0)
    for name in ('wheel.fl', 'wheel.fr', 'wheel.rl', 'wheel.rr'):
        groups[name] = ('base', name, wheel_groups[name][0], y_axis, 1.0, 0.0)
    groups['turret'] = ('base', 'turret', turret_cad + turret_shift, z_axis, 1.0, 0.0)
    groups['flywheel'] = ('turret', 'flywheel', flywheel_line + turret_shift, y_axis, 1.0, 0.0)
    groups['intake'] = ('base', 'intake', intake_line, y_axis, 1.0, 0.0)
    for k, line in enumerate(conveyor_lines):
        groups['conveyor.%d' % (k + 1)] = ('base', 'conveyor', line, y_axis, 1.0, 0.0)
    pivot = np.array([FLOWER_PIVOT_XZ[0], 0.0, FLOWER_PIVOT_XZ[1]])
    groups['colibri.left'] = ('base', 'colibri.left', pivot, y_axis, -1.0, flower_rest)
    groups['colibri.right'] = ('base', 'colibri.right', pivot, y_axis, -1.0, flower_rest)

    per_group = collections.defaultdict(list)
    counts = collections.Counter()
    for i, names, world in export.instances:
        name = names[-1]
        if any(WHEEL.search(n) for n in names) or BEARING.search(' '.join(names[1:])):
            continue
        prims = export.primitives(i, world)
        if not prims:
            continue
        cad_all = np.concatenate([p for p, _, _ in prims])
        size = cad_all.max(axis=0) - cad_all.min(axis=0)
        small = bool(KEEP_SMALL.search(name))
        if (FASTENER.search(name) and size.max() < 0.06) or size.max() < (0.006 if small else MIN_SIZE):
            continue
        sim_all = frame.points(cad_all)
        centre = (sim_all.min(axis=0) + sim_all.max(axis=0)) / 2.0
        assembly = names[1] if len(names) > 2 else ''
        shift = np.zeros(3)
        group = 'base'
        if TURRET_ASSEMBLY.search(assembly) or SHOOTER_ASSEMBLY.search(assembly):
            shift = turret_shift
            on_axis = math.hypot(centre[0] - turret_cad[0], centre[1] - turret_cad[1]) < TURRET_RADIUS * mm
            if SHOOTER_ASSEMBLY.search(assembly):
                group = 'flywheel' if near_axis(centre, flywheel_line, 0.025) else 'turret'
            elif on_axis and centre[2] > turret_cad[2]:
                group = 'turret'
        elif FLOWER_ARM.search(name) or FLOWER_RAMP.search(name) or (abs(centre[1]) > 0.08 and near_axis(
                centre, flower_cad, 0.012)):
            shift = flower_shift
            group = 'colibri.left' if centre[1] > 0 or FLOWER_RAMP.search(name) else 'colibri.right'
        elif BELT.search(name):
            pass
        elif abs(centre[1]) < 0.15 and near_axis(centre, intake_line):
            group = 'intake'
        else:
            for k, line in enumerate(conveyor_lines):
                if abs(centre[1]) < 0.09 and near_axis(centre, line):
                    group = 'conveyor.%d' % (k + 1)
                    break
            for wname, (wcentre, _) in wheel_groups.items():
                if group == 'base' and near_axis(centre, wcentre, 0.012) and abs(centre[1] - wcentre[1]) < 0.06:
                    group = wname
        made_parts, kind = stand_in([(frame.points(p), t, rgb) for p, t, rgb in prims], bool(ROUND_NAME.search(name)))
        per_group[group].extend((p + shift, t, rgb) for p, t, rgb in made_parts)
        counts[kind] += 1
        made = sum(len(t) for _, t, _ in made_parts)
        if listing:
            print('%-13s %-8s %5d  centre %7.1f %7.1f %7.1f  size %6.1f %6.1f %6.1f  %s' % (
                group, kind, made, *(centre * 1000), *(size * 1000), '/'.join(names[1:])))
    for name, (centre, flip) in wheel_groups.items():
        per_group[name].extend(mecanum_wheel(centre, flip))
    print('parts', dict(counts))

    def total(parts):
        return sum(len(t) for _, t, _ in parts)
    print('triangles', {k: total(v) for k, v in per_group.items()})
    triangles = sum(total(v) for v in per_group.values())
    print('total', triangles, 'budget', budget)
    if triangles > budget:
        raise ValueError('model has %d triangles, above the budget of %d' % (triangles, budget))
    write(dst, groups, per_group)


def write(dst, groups, per_group):
    blobs, entries = [], []
    for gname, (parent, joint, pivot, axis, sign, rest) in groups.items():
        entry = {'name': gname, 'parent': parent or '', 'joint': joint, 'sign': sign, 'rest': rest,
                 'pivot': [round(float(v), 6) for v in pivot], 'axis': [round(float(v), 6) for v in axis], 'chunks': []}
        parts = per_group.get(gname, [])
        if parts:
            pos = np.concatenate([p - pivot for p, _, _ in parts])
            rgb = np.concatenate([np.tile(np.clip(np.round(np.array(c) * 255), 0, 255).astype(np.uint8), (len(p), 1))
                                  for p, _, c in parts])
            offsets = np.cumsum([0] + [len(p) for p, _, _ in parts[:-1]])
            idx = np.concatenate([t + o for (_, t, _), o in zip(parts, offsets)])
            start = 0
            while start < len(idx):
                end = min(len(idx), start + 20000)
                tri = idx[start:end]
                used, inverse = np.unique(tri.ravel(), return_inverse=True)
                cp, cc = pos[used], rgb[used]
                mn, mx = cp.min(axis=0), cp.max(axis=0)
                span = np.maximum(mx - mn, 1e-9)
                q = np.round((cp - mn) / span * 65535 - 32768).astype(np.int16)
                entry['chunks'].append({'vertices': len(used), 'triangles': len(tri), 'alpha': 1.0,
                                        'min': [float(v) for v in mn], 'max': [float(v) for v in mx]})
                blobs += [q.tobytes(), cc.astype(np.uint8).tobytes(), inverse.reshape(-1, 3).astype(np.uint16).tobytes()]
                start = end
        entries.append(entry)

    def text(s):
        b = s.encode('utf-8')
        return struct.pack('<B', len(b)) + b
    head = bytearray(b'FTCM') + struct.pack('<II', 2, len(entries))
    for e in entries:
        head += text(e['name']) + text(e['parent']) + text(e['joint'])
        head += struct.pack('<ff', e['sign'], e['rest']) + struct.pack('<3f', *e['pivot']) + struct.pack('<3f', *e['axis'])
        head += struct.pack('<B', len(e['chunks']))
        for c in e['chunks']:
            head += struct.pack('<IIf', c['vertices'], c['triangles'], c['alpha']) + struct.pack('<3f', *c['min'])
            head += struct.pack('<3f', *c['max'])
    # No time or name in the gzip header, so the same export always makes the same file.
    with open(dst, 'wb') as raw, gzip.GzipFile(filename='', mode='wb', compresslevel=9, fileobj=raw, mtime=0) as out:
        out.write(bytes(head))
        for b in blobs:
            out.write(b)
    print('wrote', dst)


if __name__ == '__main__':
    main()
