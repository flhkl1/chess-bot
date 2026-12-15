from pathlib import Path
p = Path("ik_chess/real/match/wrist_aim.py"); s = p.read_text()
a = """        colour = [i for i in near if letter is not None and names[i].isupper() == letter.isupper()]
        pool = same or colour or near"""
b = """        colour = [i for i in near if letter is not None and names[i].isupper() == letter.isupper()]
        lone = [i for i in range(len(names)) if d[i] <= MAX_TYPED_MM]
        lone_ok = (not same and len(lone) == 1 and letter is not None and names[lone[0]].isupper() == letter.isupper() and cf[lone[0]] >= CONF)
        if lone_ok:                 # main 2026-12-06: the ONE piece of the expected colour this near, whatever type it is read as (the 42 mm
            same = lone             # board's wooden pawn reads 'r'/'q' 0.4-0.5, 17-32 mm off the plan: every look was dropped, every grasp missed)
        pool = same or colour or near"""
c = """        if letter is not None and not ((names[i] == letter and cf[i] >= TRUST_TYPE) or"""
e = """        if letter is not None and not (lone_ok or (names[i] == letter and cf[i] >= TRUST_TYPE) or"""
assert s.count(a) == 1 and s.count(c) == 1, "anchors"
s = s.replace(a, b).replace(c, e)
s = s.replace('''matched="type" if same else''', '''matched="lone" if lone_ok else "type" if same else''')
p.write_text(s); print("wrist_aim patched")
