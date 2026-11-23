import struct
import numpy as np

def q2m(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
    ], dtype=np.float64)

def qmul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=np.float64)

p = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\anim_idle_02.anm"
with open(p, "rb") as f:
    f.read(20)
    bcnt = struct.unpack("<I", f.read(4))[0]
    names = [f.read(struct.unpack("<I", f.read(4))[0]).decode("latin-1") for _ in range(bcnt)]
    f.read(4); f.read(2)
    cnt = struct.unpack("<B", f.read(1))[0]
    raw = {}
    for _ in range(cnt):
        bid = struct.unpack("<B", f.read(1))[0]
        fl = struct.unpack("<H", f.read(2))[0]
        pos = struct.unpack("<3f", f.read(12)) if (fl & 1) else None
        rot = struct.unpack("<3f", f.read(12)) if (fl & 2) else None
        raw[names[bid]] = (pos, rot)

parents = {
    "body": None,
    "foot1l": "body", "foot2l": "foot1l", "foot3l": "foot2l",
    "foot1r": "body", "foot2r": "foot1r", "foot3r": "foot2r",
    "ik_leftright": "body", "ik_updown": "ik_leftright", "head": "ik_updown", "visor": "head",
    "clavicle_right": "ik_updown", "hand1r": "clavicle_right", "hand2r": "hand1r", "hand_rot1r": "hand2r",
    "palm1r": "hand_rot1r", "palm2r": "palm1r", "palm3r": "palm2r",
    "clavicle_left": "ik_updown", "hand1l": "clavicle_left", "hand2l": "hand1l", "hand_rot1l": "hand2l",
    "palm1l": "hand_rot1l", "palm2l": "palm1l", "palm3l": "palm2l",
}
# Mode B (Z-up right-handed, raw pos=(x,y,z), raw q=(w,x,y,z))
gpos, grot = {}, {}
for n, pn in parents.items():
    lp, lr = raw[n]
    v = np.array(lp, dtype=np.float64)
    w = np.sqrt(max(0.0, 1.0 - sum(c*c for c in lr)))
    q = np.array([w, lr[0], lr[1], lr[2]], dtype=np.float64)
    grot[n] = q if pn is None else qmul(grot[pn], q)
    gpos[n] = v if pn is None else gpos[pn] + q2m(grot[pn]) @ v

# Inspect local axes of key bones in Mode B (+X=Front, +Y=Left, +Z=Up)
# And check child offset directions in parent's local frame
checks = [
    ("body", "ik_leftright"),
    ("ik_updown", "head"),
    ("head", "visor"),
    ("foot3l", None),
    ("foot3r", None),
    ("hand2l", "hand_rot1l"),
    ("hand_rot1l", "palm2l"),
    ("hand_rot1l", "palm1l"),
    ("hand_rot1r", "palm2r"),
    ("hand_rot1r", "palm1r"),
]
for b, ch in checks:
    R = q2m(grot[b])
    print(f"Bone {b:12s} pos={np.round(gpos[b],3)} | X={np.round(R[:,0],2)} Y={np.round(R[:,1],2)} Z={np.round(R[:,2],2)}")
    if ch:
        d_world = gpos[ch] - gpos[b]
        d_local = R.T @ d_world
        print(f"   -> {ch:12s} d_world={np.round(d_world,3)}  d_local={np.round(d_local,3)}")
