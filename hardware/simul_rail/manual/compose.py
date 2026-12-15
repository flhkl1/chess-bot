"""LEGO-style page composer: big step number, main render, 'parts for this step' box, one caption line, optional labels."""
from PIL import Image, ImageDraw, ImageFont
import numpy as np, math, json, pathlib
FB = "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf"; FR = "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf"
W, H = 1600, 1600
ORANGE = (255, 120, 20); DARK = (30, 30, 36); GREY = (235, 236, 240); BLUE = (20, 90, 230); RED = (215, 35, 35)
def font(s, b=True): return ImageFont.truetype(FB if b else FR, s)
def project(p, cam, W0):
    t = np.array(cam["target"]); az, el = math.radians(cam["az"]), math.radians(cam["el"])
    d = np.array([math.cos(el)*math.cos(az), math.cos(el)*math.sin(az), math.sin(el)]); fwd = -d
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd)
    v = np.array(p)-t; return (W0/2+np.dot(v, right)/cam["ortho"]*W0, W0/2-np.dot(v, up)/cam["ortho"]*W0)
def load_rgba(path, bgc=(255, 255, 255, 255)):
    im = Image.open(path).convert("RGBA"); bg = Image.new("RGBA", im.size, bgc); bg.alpha_composite(im); return im, bg.convert("RGB")
def crop_box(im, pad=30):
    a = np.array(im)[..., 3] > 0; ys, xs = np.where(a); return (max(xs.min()-pad, 0), max(ys.min()-pad, 0), min(xs.max()+pad, im.width), min(ys.max()+pad, im.height))
_REGS = []; _OVL = []
def _rect_hit(a, b, m=2): return not (a[2]+m <= b[0] or b[2]+m <= a[0] or a[3]+m <= b[1] or b[3]+m <= a[1])
def pill(d, xy, text, f, fill=(255, 255, 255), outline=DARK, color=DARK, pad=10):
    tw = d.textlength(text, font=f); x, y = xy; h = f.size+pad; d.rounded_rectangle((x, y, x+tw+2*pad, y+h+4), 12, fill=fill, outline=outline, width=3); d.text((x+pad, y+2), text, font=f, fill=color)
    _REGS.append(("label", (x, y, x+tw+2*pad, y+h+4), text)); return (x, y, x+tw+2*pad, y+h+4)
def page(out, module, num, title, main, parts, caption, cam=None, labels=(), sizes=(1500, 1000), extra=None, rotate_icon=False, focus=None, margin=300):
    pg = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(pg)
    d.rounded_rectangle((30, 30, 330, 200), 28, fill=ORANGE); d.text((180, 118), str(num), font=font(130), fill="white", anchor="mm")
    d.text((365, 55), module, font=font(34, False), fill=(110, 110, 120)); d.text((365, 100), title, font=font(60), fill=DARK)
    im, flat = load_rgba(main); off = 0
    if focus:
        pts = [project(p, cam, im.width) for p in focus]; xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
        cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2; hw_ = max((max(xs)-min(xs))/2+margin, ((max(ys)-min(ys))/2+margin)*1.5); hh = hw_/1.5
        big = Image.new("RGB", (im.width+1600, im.height+1600), "white"); big.paste(flat, (800, 800)); off = 800; flat = big
        cb = (int(cx-hw_+off), int(cy-hh+off), int(cx+hw_+off), int(cy+hh+off))
    else: cb = crop_box(im)
    sub = flat.crop(cb); s = min(sizes[0]/sub.width, (sizes[1]-30)/sub.height); sub = sub.resize((int(sub.width*s), int(sub.height*s)), Image.LANCZOS)
    x0 = (W-sub.width)//2; y0 = 215+(sizes[1]-sub.height)//2; pg.paste(sub, (x0, y0))
    def to_page(p):
        px, py = project(p, cam, im.width); return (x0+(px+off-cb[0])*s, y0+(py+off-cb[1])*s)
    _REGS.clear(); notes = []
    if extra:
        tmp = pg.copy(); extra(tmp, ImageDraw.Draw(tmp), to_page); notes = [r for k, r, t in _REGS if k == "note"]; _REGS.clear()
    obst = notes+[(30, 1235, W-30, 1485)]; placed = []
    def lrect(lab, dx, dy, pt):
        f = font(lab.get("size", 40)); tw = d.textlength(lab["t"], font=f); tx, ty = pt[0]+dx, pt[1]+dy; bx = tx-(tw+20)/2 if lab.get("center") else tx-(tw+20 if dx < 0 else 0)
        bx = min(max(bx, 20), W-20-(tw+20)); return (bx, ty-24, bx+tw+20, ty-24+f.size+14)
    for lab in labels:
        pt = to_page(lab["p"]); dx, dy = lab["dx"], lab["dy"]; r = lrect(lab, dx, dy, pt)
        if any(_rect_hit(r, o) for o in obst+placed):
            for ddy in (-110, -190, -270, -350, 90, 150, 210, 270):
                for ddx in (0, -150, 150, -300, 300):
                    r2 = lrect(lab, ddx, ddy, pt)
                    if r2[1] > 205 and not any(_rect_hit(r2, o) for o in obst+placed): dx, dy, r = ddx, ddy, r2; lab = dict(lab, center=True); break
                else: continue
                break
        placed.append(r); tx, ty = pt[0]+dx, pt[1]+dy
        d.line((pt[0], pt[1], tx, ty), fill=lab.get("color", BLUE), width=5); d.ellipse((pt[0]-9, pt[1]-9, pt[0]+9, pt[1]+9), fill=lab.get("color", BLUE))
        f = font(lab.get("size", 40)); tw = d.textlength(lab["t"], font=f); bx = tx-(tw+20)/2 if lab.get("center") else tx-(tw+20 if dx < 0 else 0)
        bx = min(max(bx, 20), W-20-(tw+20)); pill(d, (bx, ty-24), lab["t"], f, outline=lab.get("color", BLUE), color=lab.get("tcolor", DARK))
    if extra: extra(pg, d, to_page)
    # parts box
    by = 1235; d.rounded_rectangle((30, by, W-30, by+250), 28, fill=GREY, outline=(200, 200, 208), width=3); d.text((60, by+10), "Parts for this step", font=font(30), fill=(100, 100, 110))
    if not parts: d.text((W//2, by+130), "No parts in this step", font=font(40, False), fill=(120, 120, 130), anchor="mm")
    n = max(len(parts), 1); cw = (W-60-40)/n
    for i, (png, label, qty) in enumerate(parts):
        cx = 50+cw*i+cw/2; t, tf = load_rgba(png, GREY+(255,)); cbb = crop_box(t, 6); t = tf.crop(cbb); ts = min(150/t.height, (cw-110)/t.width, 2.2); t = t.resize((max(1, int(t.width*ts)), max(1, int(t.height*ts))), Image.LANCZOS)
        pg.paste(t, (int(cx-t.width/2-30), by+55+(150-t.height)//2)); d.text((cx+t.width/2-5, by+120), f"×{qty}", font=font(50), fill=ORANGE, anchor="lm")
        fl_ = font(27, False)
        if d.textlength(label, font=fl_) > cw-20:
            ws = label.split(); k = len(ws)//2; ln = [" ".join(ws[:k]), " ".join(ws[k:])]; fl_ = font(22, False)
            for jj, tx in enumerate(ln): d.text((cx, by+208+jj*28), tx, font=fl_, fill=DARK, anchor="mm")
        else: d.text((cx, by+222), label, font=fl_, fill=DARK, anchor="mm")
    d.text((W//2, 1545), caption, font=font(40), fill=DARK, anchor="mm")
    if rotate_icon: d.text((W-90, 120), "⟳", font=font(80), fill=BLUE, anchor="mm")
    items = [(k, r, t) for k, r, t in _REGS]+[("box", (30, 1235, W-30, 1485), "parts box")]
    for i, (k1, r1, t1) in enumerate(items):
        for k2, r2, t2 in items[i+1:]:
            if "label" in (k1, k2) and (k1 != "box" or k2 != "box") and not (k1 == "note" and k2 == "note") and _rect_hit(r1, r2): _OVL.append((str(out).split("/")[-1], k1+":"+str(t1)[:40], k2+":"+str(t2)[:40]))
    pg.save(out, optimize=True); return out

_orig_rr = ImageDraw.ImageDraw.rounded_rectangle
def _rr(self, xy, radius=0, fill=None, outline=None, width=1, **k):
    if fill == (255, 245, 235): _REGS.append(("note", tuple(xy), ""))
    return _orig_rr(self, xy, radius=radius, fill=fill, outline=outline, width=width, **k)
ImageDraw.ImageDraw.rounded_rectangle = _rr
# ---- overflow lint: every text drawn must lie inside its page (20 px margin); violations are printed
import atexit
_VIOL = []
_orig_text = ImageDraw.ImageDraw.text
def _lint_text(self, xy, text, fill=None, font=None, anchor=None, *a, **k):
    try:
        l, t, r, b = self.textbbox(xy, str(text), font=font, anchor=anchor)
        wd = self._image.size[0]
        if l < 15 or r > wd-15: _VIOL.append((str(text)[:70], int(l), int(r), wd))
    except Exception: pass
    return _orig_text(self, xy, text, fill=fill, font=font, anchor=anchor, *a, **k)
ImageDraw.ImageDraw.text = _lint_text
def _report():
    for v in _VIOL: print("OVERFLOW", v)
    for v in _OVL: print("OVERLAP", v)
    print("lint:", len(_VIOL), "text overflow(s),", len(_OVL), "overlap(s)")
    if _OVL:
        import os; os._exit(3)
atexit.register(_report)
