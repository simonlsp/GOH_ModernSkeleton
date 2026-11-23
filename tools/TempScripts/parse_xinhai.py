import json

with open(r"d:\Develop\GOH_ModernSkeleton\tools\TempScripts\xinhai_inspect_report.json", encoding="utf-8") as f:
    d = json.load(f)

skip_sub = ("髪", "袖", "摆", "裙", "带", "结", "饰", "目", "眉", "睫", "口", "齒", "顔", "Skirt", "HB_", "QB_", "带_", "神之眼", "蝴蝶", "珍珠", "头饰", "胸前", "腰后")
for b in d["bones"]:
    if any(s in b["name"] or (b["name_e"] and s in b["name_e"]) for s in skip_sub):
        continue
    print(f"{b['name']} | e={b['name_e']} | p={b['parent']} | v={b['verts']} | c={b['constraints']} | add={b['has_add_rot']}:{b['add_bone']}({b['add_ratio']}) | h={b['head']} | t={b['tail']}")
