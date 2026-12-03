"""Compose the module-6 pages (spring check, outer side, pin stacks, spring fitted).  python m6_pages.py <renders dir> <out dir>"""
import json, sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import compose as C
R = pathlib.Path(sys.argv[1]); O = pathlib.Path(sys.argv[2]); O.mkdir(parents=True, exist_ok=True)
L = json.load(open(R/"m6_labels.json")); L2 = json.load(open(R/"m6b_labels.json")); CAM = {**json.load(open(R/"m6_cams.json")), **json.load(open(R/"m6b_cams.json"))}
CAM = {k: (v["cam"] if "cam" in v else v) for k, v in CAM.items()}
T = lambda n: str(R/f"{n}.png"); pages = []
def add(pid, title, main, parts, caption, labels=(), extra=None, num=None, focus=None, margin=300, sizes=(1500, 1000)):
    f = O/f"{pid}.png"; C.page(f, "Bag 6 · Steel pins and spring", num or pid.replace("m6_", "6."), title, str(R/f"{main}.png"), parts, caption, cam=CAM.get(main), labels=labels, extra=extra, focus=focus, margin=margin, sizes=sizes)
    pages.append(dict(id=pid, image=f.name, title=title, caption=caption, parts=[dict(name=p[1], qty=p[2]) for p in parts]))
def note(text, y=1170, col=C.RED, size=34):
    texts = text if isinstance(text, (list, tuple)) else [text]
    def ex(pg, d, to_page):
        f = C.font(size)
        for i, t in enumerate(texts[::-1]):
            yy = y-i*(size+36); w = d.textlength(t, font=f); d.rounded_rectangle((60, yy-8, 60+w+40, yy+size+22), 16, fill=(255, 245, 235), outline=col, width=4); d.text((80, yy), t, font=f, fill=col)
    return ex
from PIL import Image
INFO = json.load(open(R/"inset_info.json"))
def inset(pose, text):
    def ex(pg, d, to_page):
        I = INFO[pose]; im = Image.open(R/f"inset_{pose}.png").convert("RGBA"); bg = Image.new("RGBA", im.size, "white"); bg.alpha_composite(im); S_ = 440/700
        x0, y0 = 1130, 20; pg.paste(bg.convert("RGB").resize((440, 440)), (x0, y0)); d.rectangle((x0, y0, x0+440, y0+440), outline=C.DARK, width=4)
        pa = C.project(I["a"], I["cam"], 700); pb = C.project(I["b"], I["cam"], 700); P = lambda p: (x0+p[0]*S_, y0+p[1]*S_)
        a = P(pa); b = P(pb); top = (a[0], max(y0+10, a[1]-170)); d.line((a[0], a[1], top[0], top[1]), fill=C.BLUE, width=4)
        d.line((a[0], a[1], b[0], b[1]), fill=C.RED, width=5); d.ellipse((a[0]-8, a[1]-8, a[0]+8, a[1]+8), fill=C.RED)
        d.text((x0+220, y0+420), text, font=C.font(30), fill=C.DARK, anchor="mm")
        d.text((x0+14, y0+10), "side view, front = right", font=C.font(22, False), fill=(110, 110, 120))
    return ex
def both(*fs):
    def ex(pg, d, to_page):
        for f in fs: f(pg, d, to_page)
    return ex
PART = lambda n, l, q: (T(n), l, q)
add("m6_1", "Hook check", "hookcheck", [PART("t_spring", "spring 1.2 × 12 × 70 mm", 1), PART("t_bit", "7 mm drill bit", 1)], "A 7 mm drill bit must pass through the hook loop.", extra=note(["Check BOTH hooks. If one does not pass, take another 70 mm spring from the box (it has 4).", "Never open or re-bend a hook."], y=1160, size=31), num="6.1")
h = L2["hang"]
add("m6_2", "Hang test, two weights", "hang", [PART("t_spring", "spring", 1), PART("t_bag", "weights: about 0.5 kg and 1 kg", 2), PART("t_ruler", "ruler", 1)], "Rate = 9.81 N/kg × 0.5 kg ÷ the extra stretch in mm.",
    labels=[dict(p=h["a"], t="0.5 kg: read the length", dx=-10, dy=270, center=True, size=34), dict(p=h["b"], t="1 kg: read the length", dx=60, dy=-210, center=True, size=34)],
    extra=lambda pg, d, tp: (note(["Extra stretch 12 to 18 mm (for 0.5 kg more) = 0.28 to 0.42 N/mm: PASS.", "Hang the weights from a string loop. Write down the free length first.", "Then pull to 180 mm TOTAL, hook to hook, let go: back within 1 mm.", "Measured 2026-12-02: 0.335 N/mm, initial tension about 3.1 N."], y=1160, size=29)(pg, d, tp), d.text(tp(h["bagA"]), "0.5", font=C.font(44), fill=C.DARK, anchor="mm"), d.text(tp(h["bagB"]), "1 kg", font=C.font(56), fill=C.DARK, anchor="mm")), sizes=(1500, 640), num="6.2")
C3 = json.load(open(R/"m6c_labels.json")); CAM.update(json.load(open(R/"m6c_cams.json")))
for pid, key, nm, bolt, th in (("m6_3a", "outer_bracket", "shoulder bracket", "M5 × 40", "t_m5x40"), ("m6_3b", "outer_upper_arm", "upper arm", "M5 × 25", "t_m5x25")):
    l = C3[key]
    add(pid, f"OUTER side: {nm}", key, [PART(th, f"{bolt} bolt", 1)], "Bolt head on the spring side: the side the octagon collar points to.",
        labels=[dict(p=l["head"], t="bolt head on THIS side", dx=0, dy=-140, center=True, size=44, color=C.BLUE), dict(p=l["collar"], t="octagon collar", dx=0, dy=160, center=True, size=40, color=C.RED, tcolor=C.RED)], extra=note(["Seen from the other side than 6.3a." if pid.endswith("b") else "The arrow is the bolt's way in; the dome is the head.", "OUTER = the spring side: where the printed octagon collar sticks out."], y=1160, col=C.BLUE, size=31) if pid.endswith("b") else note(["The arrow is the bolt's way in; the dome is the head.", "OUTER = the spring side: where the printed octagon collar sticks out."], y=1160, col=C.BLUE, size=31), num="6.3"+pid[-1])
def stack(key, bolt, bt, pid, title, cap, num, spring=True, extra_note=None):
    lb = L[key]; names = [("head", f"bolt {bolt}", -330), ("washer1", "washer", 80), ("hook", "spring hook on the bare shank", -170), ("boss", "printed collar", 135), ("washer2", "washer", -260), ("nut", "thin nut + thread locker", 80)]
    OFF = {"stack_bracket_p": {"nut": (150, 80)}, "stack_arm_back": {"head": (260, -290), "hook": (-40, -190), "washer1": (330, 170), "washer2": (-170, -150), "nut": (-230, 70), "boss": (90, 110)}}.get(key, {})
    labels = [dict(p=lb[k], t=t, dx=OFF.get(k, (0, dy))[0], dy=OFF.get(k, (0, dy))[1], center=True, color=C.BLUE) for k, t, dy in names]
    foc = [lb[k] for k in ("head", "tip", "nut", "boss")]
    add(pid, title, key, [PART(bt, f"{bolt} bolt", 1), PART("t_washer", "DIN 9021 washer", 2), PART("t_nut", "thin M5 nut", 1), (str(R.parent/"s2"/"th_locker.png"), "medium (blue) thread locker, 1 drop", 1)]+([PART("t_spring", "spring (first hook)", 1)] if spring else []), cap, labels=labels, focus=foc, margin=(300 if key == "stack_arm_back" else 170), sizes=(1500, 600), extra=note(["Bolt through the washer, then the hook loop, then into the hole. Do not open the hook.", "Hole tight? Open it by hand with a 5.5 mm drill bit.", "One drop of medium (blue) thread locker on the bolt threads where the nut sits.", "Keep it OFF the printed plastic: thread lockers can crack some plastics.", "Then the nut, snug only; full strength in about a day. Cut the bolt flush if it sticks out."]+([extra_note] if extra_note else []), y=1160, col=C.BLUE, size=27), num=num)
stack("stack_bracket_p", "M5 × 40", "t_m5x40", "m6_4", "Pin at the shoulder bracket", "Bolt head outside, then washer, spring hook, collar, washer, nut.", "6.4")
stack("stack_arm_back", "M5 × 25", "t_m5x25", "m6_5", "Pin at the upper arm", "Same order again, with the shorter M5 × 25 bolt.", "6.5", spring=False, extra_note="Mirrored: seen from the other side than 6.4. Same spring, its second hook.")
b = L["spring_fitted"]
add("m6_6", "Both hooks on", "spring_fitted", [PART("t_spring", "spring", 1)], "Lean the arm back about 39°: the spring goes slack.", extra=both(note(["The two hooks may be turned relative to each other: twist the spring body", "so both hooks sit flat on their bolts. Do not bend the hooks with pliers.", "Match the small side view; a phone angle app helps. Hooks went on in 6.4 and 6.5."], y=1160, size=29), inset("hookup", "39° back from straight up")), labels=[dict(p=b["bracket_pin"], t="bracket pin (hook 1)", dx=-200, dy=110), dict(p=b["arm_pin"], t="arm pin (hook 2)", dx=-60, dy=-170)], num="6.6")
c = json.load(open(R/"clearance.json")); cl = C3["clear55"]
add("m6_7", "Clearance hand check", "clear55", [], "Fold the elbow, lean back about 49°: the gap must be 2 mm or more.",
    labels=[dict(p=cl["gap"], t=f"THE CHECK: at least 2 mm (model: {c['bracket_outer_stack_to_upper_arm_mm']:.0f} mm)", dx=0, dy=-190, center=True, size=42, color=C.RED, tcolor=C.RED)],
    extra=both(inset("clear55", "49° back from straight up"), note(["Red line = the check: bracket pin stack to the arm plates. Less than 2 mm: STOP and tell Claude.", f"Also look at the arm-pin nut end against the bracket (model: {c['arm_inner_stack_to_bracket_mm']:.1f} mm).", "Match the small side view; a phone angle app helps. Fold the elbow first."], y=1160, size=29)), num="6.7")
json.dump(pages, open(O/"m6_pages.json", "w"), indent=1); print([p["id"] for p in pages])
