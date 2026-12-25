"""Builds the outdoor track in Blender and draws the recorded show. Runs inside Blender; see realistic.py.

Only the looks are added here. Every movement and every camera position comes from the simulation,
and the hills, trees and tyre stacks are decoration that nothing touches.

    blender -b -P media/realistic_scene.py -- render         every picture that is not drawn yet
    blender -b -P media/realistic_scene.py -- test 300 900   only these pictures, into test/
"""
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "sim", "out", "realistic")
Z = dict(np.load(os.path.join(OUT, "show.npz")))
N = len(Z["pose"])
rng = np.random.default_rng(3)
bpy.ops.wm.read_factory_settings(use_empty=True)
S = bpy.context.scene
HAZE = (.55, .66, .80, 1)


# --- paint -----------------------------------------------------------------------
class Paint:
    """A material, with short names for the few nodes used here."""

    def __init__(self, name, colour=(1, 1, 1), rough=.5, metal=0.0, coat=0.0, glow=0.0):
        self.m = bpy.data.materials.new(name)
        self.m.use_nodes = True
        self.t = self.m.node_tree
        self.p = next(n for n in self.t.nodes if n.type == "BSDF_PRINCIPLED")
        for k, v in (("Base Color", (*colour, 1)), ("Roughness", rough), ("Metallic", metal), ("Coat Weight", coat),
                     ("Emission Color", (*colour, 1)), ("Emission Strength", glow)):
            self.p.inputs[k].default_value = v

    def node(self, kind, **k):
        n = self.t.nodes.new(kind)
        for a, b in k.items():
            setattr(n, a, b)
        return n

    def link(self, a, b):
        self.t.links.new(a, b)

    def noise(self, scale, detail=6.0, near=None):
        n = self.node("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value, n.inputs["Detail"].default_value = scale, detail
        self.link(self.node("ShaderNodeNewGeometry").outputs["Position"], n.inputs["Vector"])
        return n.outputs[0]

    def ramp(self, value, *stops):
        r = self.node("ShaderNodeValToRGB")
        r.color_ramp.elements[0].position, r.color_ramp.elements[0].color = stops[0][0], (*stops[0][1], 1)
        r.color_ramp.elements[1].position, r.color_ramp.elements[1].color = stops[-1][0], (*stops[-1][1], 1)
        for at, c in stops[1:-1]:
            r.color_ramp.elements.new(at).color = (*c, 1)
        self.link(value, r.inputs[0])
        return r.outputs[0]

    def mix(self, f, a, b):
        n = self.node("ShaderNodeMix", data_type="RGBA")
        for sock, v in ((n.inputs[0], f), (n.inputs[6], a), (n.inputs[7], b)):
            self.link(v, sock)
        return n.outputs[2]

    def maths(self, what, a, b, clamp=False):
        n = self.node("ShaderNodeMath", operation=what, use_clamp=clamp)
        for sock, v in zip(n.inputs, (a, b)):
            if isinstance(v, (int, float)):
                sock.default_value = v
            else:
                self.link(v, sock)
        return n.outputs[0]

    def bump(self, height, strength, depth=.02):
        n = self.node("ShaderNodeBump")
        n.inputs["Strength"].default_value, n.inputs["Distance"].default_value = strength, depth
        self.link(height, n.inputs["Height"])
        self.link(n.outputs[0], self.p.inputs["Normal"])

    def haze(self, far):
        """Fade into the sky with distance."""
        out = next(n for n in self.t.nodes if n.type == "OUTPUT_MATERIAL")
        e = self.node("ShaderNodeEmission")
        e.inputs[0].default_value, e.inputs[1].default_value = HAZE, .8
        f = self.maths("SUBTRACT", 1.0, self.maths("EXPONENT", self.maths("DIVIDE", self.node("ShaderNodeCameraData").outputs["View Distance"], -far), 0.0))
        mix = self.node("ShaderNodeMixShader")
        for sock, v in ((mix.inputs[0], f), (mix.inputs[1], self.p.outputs[0]), (mix.inputs[2], e.outputs[0])):
            self.link(v, sock)
        self.link(mix.outputs[0], out.inputs[0])


def earth(name, light, dark, scale=1.0):
    p = Paint(name, rough=.95)
    p.link(p.ramp(p.noise(2.2 * scale), (.3, dark), (.7, light)), p.p.inputs["Base Color"])
    p.bump(p.noise(38 * scale, 8), .5, .02)
    return p


PAINT = dict(
    white=Paint("white", (.80, .82, .85), .28, coat=.6), dark=Paint("dark", (.022, .024, .03), .35, .3), orange=Paint("orange", (.95, .17, .012), .3, .1, coat=.6),
    tyre=Paint("tyre", (.016, .016, .017), .85), hub=Paint("hub", (.35, .36, .39), .3, 1.0), glow=Paint("glow", (.01, .55, 1), .3, glow=2.5),
    kerb=Paint("kerb", (.62, .03, .02), .6), chalk=Paint("chalk", (.78, .77, .73), .7), post=Paint("post", (.25, .26, .28), .45, .9))
ramp = PAINT["ramp"] = Paint("ramp", rough=.42)
ramp.link(ramp.ramp(ramp.noise(9), (.35, (.72, .33, .01)), (.6, (.90, .46, .015))), ramp.p.inputs["Base Color"])
step = PAINT["step"] = Paint("step", rough=.4)
step.link(step.ramp(step.noise(3.5, 10), (.3, (.012, .055, .15)), (.62, (.02, .11, .30))), step.p.inputs["Base Color"])
step.bump(step.noise(60), .08, .01)
wall = earth("wall", (.40, .17, .065), (.22, .085, .032))
leaf = Paint("leaf", (.028, .06, .02), .9)
leaf.haze(420)
hill = Paint("hill", rough=1)
hill.link(hill.ramp(hill.noise(.07), (.35, (.05, .085, .025)), (.65, (.13, .14, .05))), hill.p.inputs["Base Color"])
hill.haze(420)


# --- shapes ------------------------------------------------------------------------
def mesh(name, verts, faces, paint, smooth=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(map(float, v)) for v in verts], [], [tuple(map(int, f)) for f in faces])
    me.materials.append(paint.m)
    if smooth:
        me.shade_smooth()
    ob = bpy.data.objects.new(name, me)
    S.collection.objects.link(ob)
    return ob


def grid(nu, nv):
    i = np.arange((nu - 1) * nv).reshape(nu - 1, nv)[:, :-1].ravel()
    return np.stack([i, i + nv, i + nv + 1, i + 1], 1)


def bevel(ob, width, n=3):
    b = ob.modifiers.new("bevel", "BEVEL")
    b.width, b.segments, b.limit_method, b.angle_limit = width, n, "ANGLE", math.radians(50)
    ob.data.shade_smooth()
    ob.modifiers.new("normals", "WEIGHTED_NORMAL")


def box(name, h, paint, soft):
    v = [(x * h[0], y * h[1], z * h[2]) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    ob = mesh(name, v, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)], paint)
    if soft:
        bevel(ob, min(soft, min(h) * .7))
    return ob


def turned(name, profile, paint, n=56):
    """A round part: (radius, height) pairs spun about z."""
    a = np.linspace(0, 2 * math.pi, n + 1)[:-1]
    P = np.array(profile, float)
    v = np.stack([np.outer(P[:, 0], np.cos(a)), np.outer(P[:, 0], np.sin(a)), np.repeat(P[:, 1:2], n, 1)], -1).reshape(-1, 3)
    f = [(r * n + k, r * n + (k + 1) % n, (r + 1) * n + (k + 1) % n, (r + 1) * n + k) for r in range(len(P) - 1) for k in range(n)]
    f += [tuple(range(n))[::-1], tuple((len(P) - 1) * n + k for k in range(n))]
    ob = mesh(name, v, f, paint)
    ob.data.shade_smooth()
    ob.data.set_sharp_from_angle(angle=math.radians(40))
    return ob


def can(name, r, h, paint, soft=.004):
    return turned(name, [(r - soft, -h), (r - soft * .3, -h + soft * .3), (r, -h + soft), (r, h - soft), (r - soft * .3, h - soft * .3), (r - soft, h)], paint)


def tyre(name, r, h, paint):
    """Knobbly dirt-bike tyre, inside the size the simulation uses."""
    body = r - .007
    t = np.linspace(-math.pi / 2, math.pi / 2, 11)
    prof = [(body - .019, -h)] + [(body - .013 + .013 * math.cos(q), h * .96 * math.sin(q)) for q in t] + [(body - .019, h)]
    ob = turned(name, prof, paint)
    v, f = [list(c.co) for c in ob.data.vertices], [list(p.vertices) for p in ob.data.polygons]
    for k in range(26):
        for row, (z, w) in enumerate(((-.62, .26), (0, .24), (.62, .26))):
            a = 2 * math.pi * (k + .5 * (row == 1)) / 26
            top = r - (.0035 if row != 1 else 0)
            b = len(v)
            for rad in (body - .008, top):
                for da in (-.062, .062):
                    for dz in (-w, w):
                        v.append([rad * math.cos(a + da), rad * math.sin(a + da), (z + dz) * h])
            f += [[b + q for q in s] for s in ((4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))]
    bpy.data.objects.remove(ob)
    ob = mesh(name, v, f, paint)
    ob.data.shade_smooth()
    ob.data.set_sharp_from_angle(angle=math.radians(35))
    return ob


def part(name, kind, size, paint):
    p = PAINT[paint]
    if kind == 6:
        big = min(size) > .02
        return box(name, size, p, .018 if big and paint != "step" else .006)
    if kind == 3:                                   # a rod with round ends
        r, h = size[0], size[1]
        t = np.linspace(0, math.pi / 2, 7)[:-1]
        return turned(name, [(r * math.cos(q) + 1e-4, -h - r * math.sin(q)) for q in t[::-1]] + [(r * math.cos(q) + 1e-4, h + r * math.sin(q)) for q in t], p, 32)
    return tyre(name, size[0], size[1], p) if paint == "tyre" else can(name, size[0], size[1], p)


def drive(thing, path, values, hold=()):
    """Give something one value per picture. hold: pictures after which the camera cuts."""
    values = np.asarray(values, float)
    if not thing.animation_data:
        thing.animation_data_create()
        thing.animation_data.action = bpy.data.actions.new(thing.name)
    for i in range(values.shape[1]):
        c = thing.animation_data.action.fcurve_ensure_for_datablock(thing, path, index=i)
        c.keyframe_points.add(N)
        c.keyframe_points.foreach_set("co", np.stack([np.arange(1, N + 1), values[:, i]], 1).ravel())
        c.keyframe_points.foreach_set("interpolation", [0 if k in hold else 1 for k in range(N)])
        c.update()


# --- the robot -----------------------------------------------------------------------
for g in range(len(Z["m_kind"])):
    ob = part(f"part{g}", int(Z["m_kind"][g]), Z["m_size"][g], str(Z["m_paint"][g]))
    ob.rotation_mode = "QUATERNION"
    drive(ob, "location", Z["pose"][:, g, :3])
    drive(ob, "rotation_quaternion", Z["pose"][:, g, 3:])

# --- the track -------------------------------------------------------------------------
for g in range(len(Z["s_kind"])):
    paint, size, q = str(Z["s_paint"][g]), Z["s_size"][g].copy(), Z["still"][g]
    if paint in ("white", "kerb"):
        size[2] = .009
    ob = part(f"track{g}", int(Z["s_kind"][g]), size, "chalk" if paint == "white" else paint)
    ob.rotation_mode, ob.location, ob.rotation_quaternion = "QUATERNION", q[:3], q[3:]
    if paint == "step":                             # white edges, so the drop is easy to see
        x, z = q[0], q[2] + size[2]
        for e in (-1, 1):
            box("edge", (.04, size[1] - .01, .002), PAINT["chalk"], 0).location = (x + e * (size[0] - .06), 0, z + .001)
RAMPS = [Z["still"][g] for g in range(len(Z["s_kind"])) if str(Z["s_paint"][g]) == "ramp"]
flat = next(q for q in RAMPS if abs(q[5]) < 1e-3)
for dx in (-.43, .43):                              # legs under the ramp
    for dy in (-.10, .10):
        can("post", .012, (flat[2] - .02) / 2, PAINT["post"], .002).location = (flat[0] + dx, flat[1] + dy, (flat[2] - .02) / 2)

X, Y, A, SLOPE, INNER, OUTER = Z["x"], Z["y"], Z["a"], Z["slope"], float(Z["inner"]), float(Z["outer"])
on = np.flatnonzero(SLOPE > 0)[::4]
off = np.concatenate([np.linspace(-INNER, OUTER, 16), OUTER + np.array([.05, .12, .3, .6, .9, 1.2])])
up = np.tan(SLOPE[on])[:, None] * np.concatenate([off[:16] + INNER, (OUTER + INNER) * np.array([1.0, .97, .78, .42, .12, -.03])])
bank = mesh("wall", np.stack([X[on][:, None] + off * np.sin(A[on])[:, None], Y[on][:, None] - off * np.cos(A[on])[:, None], up - .003], -1).reshape(-1, 3),
            grid(len(on), len(off)), wall, True)

# ground: earth near the track, grass further away
gx, gy = np.arange(-18, 56, .25), np.arange(-16, 42, .25)
G = np.stack(np.meshgrid(gx, gy, indexing="ij"), -1).reshape(-1, 2)
L = np.concatenate([np.stack([np.arange(-5, X[0], .1), 0 * np.arange(-5, X[0], .1)], 1), np.stack([X, Y], 1)[::5]])


def gap(points):
    """How far each point is from the line the robot rides."""
    return np.concatenate([np.sqrt(((c[:, None] - L[None]) ** 2).sum(-1).min(1)) for c in np.array_split(points, max(1, len(points) // 2000))])


soil = Paint("soil", rough=.95)
far = soil.node("ShaderNodeAttribute", attribute_name="gap").outputs["Fac"]
rough_edge = soil.maths("ADD", far, soil.maths("MULTIPLY", soil.maths("SUBTRACT", soil.noise(.9), .5), 3.2))
worn = soil.ramp(soil.noise(2.6), (.3, (.17, .098, .055)), (.7, (.30, .185, .105)))
loose = soil.ramp(soil.noise(1.7), (.3, (.095, .055, .03)), (.7, (.19, .115, .065)))
grass = soil.ramp(soil.noise(5.0, 9), (.32, (.030, .055, .014)), (.55, (.075, .115, .03)), (.75, (.16, .16, .055)))
near = soil.maths("MULTIPLY", soil.maths("SUBTRACT", far, .55), 3.0, True)
out = soil.maths("MULTIPLY", soil.maths("SUBTRACT", rough_edge, 3.4), 1.6, True)
soil.link(soil.mix(out, soil.mix(near, worn, loose), grass), soil.p.inputs["Base Color"])
soil.bump(soil.noise(24, 9), .7, .03)
soil.haze(420)
ground = mesh("ground", np.c_[G, 0 * G[:, 0]], grid(len(gx), len(gy)), soil)
ground.data.attributes.new("gap", "FLOAT", "POINT").data.foreach_set("value", np.minimum(gap(G), 30))
plain = mesh("plain", [(-600, -600, -.02), (600, -600, -.02), (600, 600, -.02), (-600, 600, -.02)], [(0, 1, 2, 3)], soil)
plain.data.attributes.new("gap", "FLOAT", "POINT").data.foreach_set("value", [30.0] * 4)

# hills all around
MID = np.array([19.0, 12.0])
th, rr = np.linspace(0, 2 * math.pi, 181), np.array([75, 95, 120, 150, 185, 220, 260])
wave = sum(a * np.sin(k * th + p) for k, a, p in ((2, 5, .4), (3, 4, 2), (5, 3, 1), (9, 1.6, 3), (17, .8, 5)))
high = np.maximum(0, 13 + wave)[:, None] * np.array([0, .12, .42, .75, 1, .9, .5])
mesh("hills", np.stack([MID[0] + np.outer(np.cos(th), rr), MID[1] + np.outer(np.sin(th), rr), high - .05], -1).reshape(-1, 3), grid(len(th), len(rr)), hill, True)

# trees: one model, placed many times
v, f = [], []
for z0, z1, r in ((.8, 3.2, 1.25), (2.1, 4.5, 1.0), (3.5, 5.8, .7)):
    b = len(v)
    for k in range(11):
        q = 2 * math.pi * k / 11
        v.append((r * (1 + .18 * (k % 2)) * math.cos(q), r * (1 + .18 * (k % 2)) * math.sin(q), z0 - .15 * (k % 2)))
    v.append((0, 0, z1))
    f += [(b + k, b + (k + 1) % 11, b + 11) for k in range(11)]
tree = mesh("tree", v, f, leaf)
tree.location = (0, 0, -50)
for _ in range(420):
    q, r = rng.uniform(0, 2 * math.pi), rng.uniform(42, 150)
    t = bpy.data.objects.new("tree", tree.data)
    S.collection.objects.link(t)
    t.location = (MID[0] + r * math.cos(q), MID[1] + r * math.sin(q), np.interp(r, rr, np.array([np.interp(q, th, h) for h in high.T])) - .3)
    t.rotation_euler[2], s = q * 7, rng.uniform(.8, 1.7)
    t.scale = (s, s, s * rng.uniform(.9, 1.3))

# tyre stacks beside the track, never in the robot's way or in front of the camera
cam, bot = Z["cam"][::4, :3], Z["pose"][::4, 0, :3]
sight = np.concatenate([cam[:, :2] + s * (bot - cam)[:, :2] for s in np.linspace(-.1, 1, 8)])
old = [turned("old tyre", [(.17, -.08), (.27, -.085), (.30, -.05), (.30, .05), (.27, .085), (.17, .08)], p, 28) for p in (PAINT["tyre"], PAINT["chalk"], PAINT["kerb"])]
for o in old:
    o.location = (0, 0, -50)
stacks = []
for i in range(900, len(X), 32):
    for side in (-1, 1):
        for dist in (2.0,):
            p = np.array([X[i] - side * dist * math.sin(A[i]), Y[i] + side * dist * math.cos(A[i])])
            if SLOPE[max(0, i - 60):i + 60].max() > 0 or gap(p[None])[0] < 1.7 or np.hypot(*(sight - p).T).min() < .75 or any(np.hypot(*(p - q)) < .62 for q in stacks):
                continue
            stacks.append(p)
            for level in range(3):
                t = bpy.data.objects.new("old tyre", old[[0, 0, 0, 1, 0, 2][(len(stacks) + level) % 6]].data)
                S.collection.objects.link(t)
                t.location, t.rotation_euler[2] = (*(p + rng.normal(0, .012, 2)), .085 + .17 * level), rng.uniform(0, 6)

# melt everything that never moves into one object per paint
groups = {}
for ob in list(S.collection.objects):
    if ob.type == "MESH" and not ob.animation_data and ob.name not in ("ground", "plain", "hills", "wall"):
        groups.setdefault(ob.data.materials[0].name, []).append(ob)
bpy.context.view_layer.update()
for same in groups.values():
    bpy.ops.object.select_all(action="DESELECT")
    for ob in same:
        ob.select_set(True)
    bpy.context.view_layer.objects.active = same[0]
    bpy.ops.object.make_single_user(object=True, obdata=True)
    bpy.ops.object.convert(target="MESH")
    if len(same) > 1:
        bpy.ops.object.join()

# --- light and camera --------------------------------------------------------------------
sun_dir, sun_up = math.radians(238), math.radians(31)
S.world = bpy.data.worlds.new("sky")
S.world.use_nodes = True
nt = S.world.node_tree
sky = nt.nodes.new("ShaderNodeTexSky")
kinds = [e.identifier for e in sky.bl_rna.properties["sky_type"].enum_items]
sky.sky_type = next(k for k in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING", kinds[0]) if k in kinds)
for k, v in (("sun_disc", False), ("sun_elevation", sun_up), ("sun_rotation", math.pi / 2 - sun_dir), ("dust_density", 1.5), ("aerosol_density", 1.5)):
    if hasattr(sky, k):
        setattr(sky, k, v)
back = next(n for n in nt.nodes if n.type == "BACKGROUND")
nt.links.new(sky.outputs[0], back.inputs[0])
back.inputs[1].default_value = .12
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
S.collection.objects.link(sun)
sun.data.energy, sun.data.angle, sun.data.color = 6.0, math.radians(.8), (1, .86, .68)
sun.rotation_euler = (math.pi / 2 - sun_up, 0, sun_dir + math.pi / 2)

eye = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
S.collection.objects.link(eye)
S.camera = eye
eye.data.sensor_fit, eye.data.angle_y = "VERTICAL", math.radians(float(Z["fovy"]))
eye.data.sensor_fit = "VERTICAL"
eye.data.lens_unit, eye.data.clip_start, eye.data.clip_end = "FOV", .05, 900
eye.data.angle = math.radians(float(Z["fovy"]))
cuts = set((np.flatnonzero(Z["cut"])[1:] - 1).tolist())
quats, last = [], None
for c in Z["cam"]:
    fwd, u = c[3:6] / np.linalg.norm(c[3:6]), c[6:9] / np.linalg.norm(c[6:9])
    q = Matrix(np.stack([np.cross(fwd, u), u, -fwd], 1).tolist()).to_quaternion()
    if last is not None and q.dot(last) < 0:
        q.negate()
    quats.append(list(q))
    last = q
eye.rotation_mode = "QUATERNION"
drive(eye, "location", Z["cam"][:, :3], cuts)
drive(eye, "rotation_quaternion", quats, cuts)
focus = np.linalg.norm(Z["pose"][:, 0, :3] - Z["cam"][:, :3], axis=1)[:, None]
eye.data.dof.use_dof, eye.data.dof.aperture_fstop = True, 2.8
drive(eye.data, "dof.focus_distance", focus, cuts)

# --- drawing ------------------------------------------------------------------------------
S.render.engine = next(k for k in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT") if k in [e.identifier for e in S.render.bl_rna.properties["engine"].enum_items] or k == "BLENDER_EEVEE")
S.render.resolution_x, S.render.resolution_y, S.render.resolution_percentage = 1280, 720, 100
S.render.fps, S.frame_start, S.frame_end = int(Z["fps"]), 1, N
S.render.image_settings.file_format, S.render.image_settings.quality = "JPEG", 95
S.eevee.taa_render_samples = 16
S.eevee.use_raytracing = False
S.render.use_motion_blur, S.render.motion_blur_shutter = True, .4
S.render.motion_blur_position = "START"
S.eevee.motion_blur_steps = 1
S.render.use_persistent_data = True
S.view_settings.view_transform = "AgX"
S.view_settings.look = next((k for k in ("AgX - High Contrast", "High Contrast", "None") if k in [i.identifier for i in S.view_settings.bl_rna.properties["look"].enum_items]), "None")
args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if args and args[0] == "test":
    import time
    for k in args[1:]:
        S.frame_set(int(k))
        S.render.filepath = os.path.join(OUT, "test", f"{int(k):04d}.jpg")
        t = time.time()
        bpy.ops.render.render(write_still=True)
        print(f"TEST {k}: {time.time() - t:.1f} s", flush=True)
elif args and args[0] == "render":
    # one picture at a time, so a stopped film can carry on and half-written pictures are redrawn
    for k in range(1, N + 1):
        name = os.path.join(OUT, f"{k:04d}.jpg")
        if os.path.exists(name) and open(name, "rb").read()[-2:] == b"\xff\xd9":
            continue
        S.frame_set(k)
        S.render.filepath = name
        bpy.ops.render.render(write_still=True)
