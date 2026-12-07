"""Flatten PrusaSlicer system presets (PrusaResearch.ini of a PrusaSlicer install) into one config ini for `prusa-slicer --load`.
  prusa_ini.py <PrusaResearch.ini> "<print preset>" "<filament preset>" "<printer preset>" out.ini [key=value ...]"""
import re, sys
def parse(path):
    secs, cur = {}, None
    for ln in open(path, encoding="utf-8", errors="ignore"):
        ln = ln.rstrip("\n")
        m = re.match(r"^\[(\w+):(.+)\]$", ln)
        if m: cur = secs.setdefault((m.group(1), m.group(2)), {}); continue
        if cur is None or not ln.strip() or ln.lstrip().startswith("#") or "=" not in ln: continue
        k, v = ln.split("=", 1); cur[k.strip()] = v.strip()
    return secs
def resolve(secs, kind, name, seen=()):
    d = secs[(kind, name)]; out = {}
    for p in [x.strip() for x in d.get("inherits", "").split(";") if x.strip()] or [x.strip() for x in d.get("inherits", "").split(",") if x.strip()]:
        out.update(resolve(secs, kind, p, seen + (name,)))
    out.update({k: v for k, v in d.items() if k != "inherits"}); return out
if __name__ == "__main__":
    ini, pr, fi, pt, out = sys.argv[1:6]; ov = dict(a.split("=", 1) for a in sys.argv[6:])
    S = parse(ini); cfg = {}
    for kind, nm in (("printer", pt), ("filament", fi), ("print", pr)): cfg.update(resolve(S, kind, nm))
    for k in ("compatible_printers_condition", "compatible_prints_condition", "compatible_printers", "compatible_prints", "renamed_from", "alias", "filament_settings_id", "print_settings_id", "printer_settings_id", "setting_id", "printer_vendor", "printer_model", "default_filament_profile", "default_print_profile", "printer_variant"): cfg.pop(k, None)
    cfg.update(ov)
    with open(out, "w") as f:
        for k, v in sorted(cfg.items()): f.write(f"{k} = {v}\n")
    print("wrote", out, len(cfg), "keys")
