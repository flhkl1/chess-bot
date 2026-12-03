"""Compose the module-6 pages (spring check, outer side, pin stacks, spring fitted).  python m6_pages.py <renders dir> <out dir>"""
import json, sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
R = pathlib.Path(sys.argv[1]); O = pathlib.Path(sys.argv[2]); O.mkdir(parents=True, exist_ok=True)
L = json.load(open(R/"m6_labels.json")); L2 = json.load(open(R/"m6b_labels.json")); CAM = {**json.load(open(R/"m6_cams.json")), **json.load(open(R/"m6b_cams.json"))}
CAM = {k: (v["cam"] if "cam" in v else v) for k, v in CAM.items()}
T = lambda n: str(R/f"{n}.png"); pages = []
def add(pid, title, main, parts, caption, labels=(), extra=None, num=None, focus=None, margin=300):
    f = O/f"{pid}.png"; C.page(f, "Bag 6 · Steel pins and spring", num or pid.replace("m6_", "6."), title, str(R/f"{main}.png"), parts, caption, cam=CAM.get(main), labels=labels, extra=extra, focus=focus, margin=margin)
    pages.append(dict(id=pid, image=f.name, title=title, caption=caption, parts=[dict(name=p[1], qty=p[2]) for p in parts]))
def note(text, y=1170, col=C.RED):
    def ex(pg, d, to_page):
        f = C.font(34); w = d.textlength(text, font=f); d.rounded_rectangle((60, y-8, 60+w+40, y+56), 16, fill=(255, 245, 235), outline=col, width=4); d.text((80, y), text, font=f, fill=col)
    return ex
PART = lambda n, l, q: (T(n), l, q)
add("m6_1", "Hook check", "hookcheck", [PART("t_spring", "spring 1.2 × 12 × 70 mm", 1), PART("t_bit", "7 mm drill bit", 1)], "A 7 mm drill bit must pass through the hook loop.", extra=note("If it does not pass, do not use that spring.", y=1160), num="6.1")
h = L2["hang"]
add("m6_2", "Hang test, 5 minutes", "hang", [PART("t_spring", "spring", 1), PART("t_bag", "1 kg bag", 1), PART("t_ruler", "ruler", 1)], "Hang 1 kg: it should stretch about 26 to 32 mm.",
    labels=[dict(p=h["free"], t="free length: measure", dx=0, dy=170, center=True), dict(p=h["loaded"], t="+26 to 32 mm", dx=250, dy=-120)], extra=lambda pg, d, tp: (note("Then pull it to 180 mm and let go: it must return to within 1 mm.", y=1160)(pg, d, tp), d.text(tp(h["bag"]), "1 kg", font=C.font(60), fill=C.DARK, anchor="mm")), num="6.2")
o = L["outer"]
add("m6_3", "Which side is OUTER", "outer", [PART("t_m5x40", "M5 × 40 bolt", 1), PART("t_m5x25", "M5 × 25 bolt", 1)], "Bolt heads go on the OUTER side: the side the octagon collars point to.",
    labels=[dict(p=o[0], t="OUTER", dx=-230, dy=-30, size=54), dict(p=o[1], t="OUTER", dx=-230, dy=90, size=54)], focus=o, margin=520, num="6.3")
def stack(key, bolt, bt, pid, title, cap, num):
    lb = L[key]; names = [("head", f"bolt {bolt}", -330), ("washer1", "washer", 260), ("hook", "spring hook on the bare shank", -170), ("boss", "printed collar", 330), ("washer2", "washer", -300), ("nut", "thin nut + thread locker", 170)]
    labels = [dict(p=lb[k], t=t, dx=0, dy=dy, center=True, color=C.BLUE) for k, t, dy in names]
    foc = [lb[k] for k in ("head", "tip", "nut", "boss")]
    add(pid, title, key, [PART(bt, f"{bolt} bolt", 1), PART("t_washer", "DIN 9021 washer", 2), PART("t_nut", "thin M5 nut", 1), PART("t_spring", "spring hook", 1)], cap, labels=labels, focus=foc, margin=170, extra=note("Nut snug only: stop when the washers just bite. Cut the bolt flush if it sticks out.", y=1160, col=C.BLUE), num=num)
stack("stack_bracket_p", "M5 × 40", "t_m5x40", "m6_4", "Pin at the shoulder bracket", "Bolt head outside, then washer, spring hook, collar, washer, nut.", "6.4")
stack("stack_arm_back", "M5 × 25", "t_m5x25", "m6_5", "Pin at the upper arm", "Same order again, with the shorter M5 × 25 bolt.", "6.5")
b = L["spring_fitted"]
add("m6_6", "Both hooks on", "spring_fitted", [PART("t_spring", "spring", 1)], "Lean the arm back by hand: the spring is shortest there and goes slack.", labels=[dict(p=b["bracket_pin"], t="bracket pin (first)", dx=-200, dy=110), dict(p=b["arm_pin"], t="arm pin (second)", dx=-60, dy=-170)], num="6.6")
json.dump(pages, open(O/"m6_pages.json", "w"), indent=1); print([p["id"] for p in pages])
