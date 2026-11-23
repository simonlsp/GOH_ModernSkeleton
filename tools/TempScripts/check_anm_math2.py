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

p = r"D:\GAMES\Modding\Python_MaxScript_Workdir\GFA_Model_Weight_Transfer\AnimationEdit\animation\human\locomotion\anim_run_empty_all.anm"
with open(p, "rb") as f:
    f.read(8)
    f.read(4); frms = struct.unpack("<I", f.read(4))[0]
    f.read(4); bcnt = struct.unpack("<I", f.read(4))[0]
    names = [f.read(struct.unpack("<I", f.read(4))[0]).decode("latin-1") for _ in range(bcnt)]
    frames = {}
    while True:
        tag = f.read(4)
        if not tag or len(tag) < 4:
            break
        fid = struct.unpack("<H", f.read(2))[0]
        cnt = struct.unpack("<B", f.read(1))[0]
        fd = {}
        for _ in range(cnt):
            bid = struct.unpack("<B", f.read(1))[0]
            fl = struct.unpack("<H", f.read(2))[0]
            pos = struct.unpack("<3f", f.read(12)) if (fl & 1) else None
            rot = struct.unpack("<3f", f.read(12)) if (fl & 2) else None
            fd[names[bid]] = (fl, pos, rot)
        frames[fid] = fd

print("Run frames:", frms, "keyed frames:", sorted(frames.keys())[:10], "bones:", names)
parents = {
    "body": None,
    "foot1l": "body", "foot2l": "foot1l", "foot3l": "foot2l",
    "foot1r": "body", "foot2r": "foot1r", "foot3r": "foot2r",
    "ik_leftright": "body", "ik_updown": "ik_leftright", "head": "ik_updown",
    "clavicle_right": "ik_updown", "hand1r": "clavicle_right", "hand2r": "hand1r", "hand_rot1r": "hand2r",
    "clavicle_left": "ik_updown", "hand1l": "clavicle_left", "hand2l": "hand1l", "hand_rot1l": "hand2l",
}
for fid in [0, 4, 8, 12]:
    if fid not in frames:
        continue
    # Forward fill from frame 0 for quick check
    gpos, grot = {}, {}
    print(f"=== Frame {fid} (GOHAnimation.py Mode A vs Z-up Mode B) ===")
    for n, pn in parents.items():
        if n not in frames[fid]:
            continue
        fl, lp, lr = frames[fid][n]
        if lp is None or lr is None:
            lp = lp or frames[0][n][1]
            lr = lr or frames[0][n][2]
        v = np.array([lp[0], lp[1], -lp[2]])
        w = np.sqrt(max(0.0, 1.0 - sum(c*c for c in lr)))
        q = np.array([w, -lr[0], -lr[1], lr[2]])
        grot[n] = q if pn is None else qmul(grot[pn], q)
        gpos[n] = v if pn is None else gpos[pn] + q2m(grot[pn]) @ v
    for n in ("body", "foot1l", "foot2l", "foot3l", "foot1r", "foot2r", "foot3r", "hand1l", "hand2l", "hand_rot1l"):
        if n in gpos:
            p_b = gpos[n] * np.array([1.0, 1.0, -1.0])
            print(f"  {n:12s} ModeB_Zup={np.round(p_b, 2)}")
