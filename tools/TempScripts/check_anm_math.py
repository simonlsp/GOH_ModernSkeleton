import struct
import numpy as np

def qmul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=np.float64)

def qrot(q, v):
    w, x, y, z = q
    u = np.array([x, y, z], dtype=np.float64)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)

p = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\anim_idle_02.anm"
with open(p, "rb") as f:
    f.read(8)
    f.read(8)
    f.read(4)
    bcnt = struct.unpack("<I", f.read(4))[0]
    names = [f.read(struct.unpack("<I", f.read(4))[0]).decode("latin-1") for _ in range(bcnt)]
    f.read(4)
    fid = struct.unpack("<H", f.read(2))[0]
    cnt = struct.unpack("<B", f.read(1))[0]
    raw = {}
    for _ in range(cnt):
        bid = struct.unpack("<B", f.read(1))[0]
        fl = struct.unpack("<H", f.read(2))[0]
        pos = struct.unpack("<3f", f.read(12)) if (fl & 1) else None
        rot = struct.unpack("<3f", f.read(12)) if (fl & 2) else None
        raw[names[bid]] = (pos, rot)

def lh2rh_pos(x, y, z):
    return np.array([x, y, -z], dtype=np.float64)

def lh2rh_quat_wxyz(x, y, z):
    w = np.sqrt(np.clip(1.0 - (x*x + y*y + z*z), 0.0, 1.0))
    return np.array([w, -x, -y, z], dtype=np.float64)

parents = {
    "body": None,
    "foot1l": "body", "foot2l": "foot1l", "foot3l": "foot2l",
    "foot1r": "body", "foot2r": "foot1r", "foot3r": "foot2r",
    "ik_leftright": "body", "ik_updown": "ik_leftright", "head": "ik_updown",
    "clavicle_right": "ik_updown", "hand1r": "clavicle_right", "hand2r": "hand1r", "hand_rot1r": "hand2r",
    "clavicle_left": "ik_updown", "hand1l": "clavicle_left", "hand2l": "hand1l", "hand_rot1l": "hand2l",
}
gpos, grot = {}, {}
for n in parents:
    lp, lr = raw[n]
    lp_v = lh2rh_pos(*lp)
    lr_q = lh2rh_quat_wxyz(*lr)
    pn = parents[n]
    if pn is None:
        gpos[n] = lp_v
        grot[n] = lr_q
    else:
        grot[n] = qmul(grot[pn], lr_q)
        gpos[n] = gpos[pn] + qrot(grot[pn], lp_v)
    print(f"{n:15s} pos=({gpos[n][0]:7.3f}, {gpos[n][1]:7.3f}, {gpos[n][2]:7.3f})  q_wxyz=({grot[n][0]:6.3f},{grot[n][1]:6.3f},{grot[n][2]:6.3f},{grot[n][3]:6.3f})")
