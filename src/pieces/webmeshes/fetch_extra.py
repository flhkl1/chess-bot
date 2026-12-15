"""Chess piece models from sources other than Objaverse: direct links that need no account (Internet Archive's Thingiverse mirror, GitHub, OpenGameArt, Poly Pizza).

  python -I fetch_extra.py ROOT [2]        -> ROOT/raw/<source>/..., ROOT/glb/<uid>.<ext>, ROOT/manifest.json (read by extract.py); 2 = the GitHub batch, 3 = the Printables batch (zips already on disk)

Every source was opened and its licence read on 2026-12-03 (see the table). Left out on purpose: non-commercial and no-derivatives licences, sites behind a
login or a bot check (Thingiverse itself, Printables pages, MakerWorld, Cults3D, MyMiniFactory...), models tagged against AI use, parts split for printing.
Archives are untrusted: only mesh files are taken out, under flat sanitised names.
"""
import json
import os
import re
import subprocess
import sys
import zipfile

IA = "https://archive.org/download/thingiverse-%s/%s"
OGA = "https://opengameart.org/sites/default/files/"
GH = "https://raw.githubusercontent.com/"
PIECES = ["King", "Queen", "Rook", "Bishop", "Knight", "Pawn"]
T = {"P": r"pawn|pedone|piyon", "N": r"knight|horse|cavallo|\bat\d?\b", "B": r"bishop|alfiere|\bfil\b", "R": r"rook|rock|tower|castle|torre|kale", "Q": r"queen|regina|vezir", "K": r"king|\bre\b|sah"}
RX = {t: re.compile(p, re.I) for t, p in T.items()}
PARTS = re.compile(r"split|half|hollow|top|bottom|base|body|crown|cross|head|left|right|board|plate|support|merged|complete|full_set|all", re.I)


def ia(tid, zname, title, author, lic, pick=None, style="staunton"):
    return {"id": f"ia{tid}", "title": title, "author": author, "license": lic, "page": f"https://www.thingiverse.com/thing:{tid}", "files": [(IA % (tid, zname), "a.zip")], "pick": pick, "single": True,
            "up": "auto", "style": style}


SOURCES = [
    ia(585218, "OpenSCAD_Chess__585218.zip", "OpenSCAD Chess", "TimEdwards", "CC BY-SA 3.0", r"scad_chess_(king|queen|rook|bishop|knight|pawn)\.stl$"),
    ia(3381939, "OpenSCAD_Chess_Simple_Printing_3381939.zip", "OpenSCAD Chess Simple Printing", "Zarlor", "CC BY 4.0", r"scad_chess_knight\.stl$"),
    ia(40632, "4d-Staunton_Full_Size_Chess_Set_-_simplified_40632.zip", "4d-Staunton Full Size Chess Set - simplified", "julienM (after PerryT)", "CC BY-SA 3.0", r"_simplified\.stl$"),
    ia(3768301, "Staunton_Chess_Set_3768301.zip", "Staunton Chess Set", "BlackSheep313", "CC BY-SA 3.0", r"^(king|queen|bishop|knight|pawn|rock)\.stl$"),
    ia(5470356, "5470356.zip", "Staunton Chess Pieces", "DrSteele", "CC BY 4.0", r"_full\.stl$"),
    ia(416166, "Chess_Set_Staunton_Modern_1_416166.zip", "Chess Set Staunton Modern 1", "AXORiON", "CC BY-SA 3.0", r"^set1-"),
    ia(4312861, "Staunton-ish_Chess_Set_4312861.zip", "Staunton-ish Chess Set", "guidocauli", "CC BY 4.0"),
    ia(2630147, "My_own_take_on_a_classic_chess_set._2630147.zip", "My own take on a classic chess set", "TomGr", "CC BY 4.0"),
    ia(3118591, "_Traditional_Chess_Set_3118591.zip", "Traditional Chess Set", "BigP3D", "CC BY 4.0"),
    ia(3018153, "Simple_Classic_Chess_Set_3018153.zip", "Simple/Classic Chess Set", "Energybolter", "CC0 1.0"),
    ia(1051314, "Chess_Pieces_Classic_Hand_Carved_1051314.zip", "Chess Set, Classic, Hand Carved (3D scan of a 1930s wooden set)", "billyd", "CC BY 4.0"),
    ia(5162351, "5162351.zip", "FIDE Chess Set", "fatihmazi", "CC BY 4.0"),
    ia(4337831, "Tournament_Size_Chessmen_4337831.zip", "Tournament Size Chessmen", "DrewEinVT", "CC BY 4.0", r"_Solid\.stl$"),
    ia(3497151, "Dubrovnik_I_Chess_Set_1950_3497151.zip", "Dubrovnik I Chess Set (1950)", "Zarlor", "CC BY 4.0", r"^chess_(king|queen|rook|pawn)\.stl$"),
    ia(474401, "Modernist_Chess_Pieces_474401.zip", "Modernist Chess Pieces", "ChessKnight", "CC BY-SA 3.0", None, "modern"),
    ia(3971957, "Minimalist_Chess_Set_3971957.zip", "Minimalist Chess Set", "lightningundies", "CC0 1.0", None, "modern"),
    ia(3027677, "Minimalist_Chess_Set_3027677.zip", "Minimalist Chess Set", "devtholt", "CC BY 4.0", None, "modern"),
    ia(4725651, "Low_Poly_Staunton_Chess_Set_4725651.zip", "Low Poly Staunton Chess Set", "zehanort", "CC BY 4.0"),
    ia(1288929, "Micro_Staunton_Chess_Set_1288929.zip", "Micro Staunton Chess Set", "CMB27", "CC BY 4.0"),
    {"id": "gh_clarkerubber", "title": "Staunton-Pieces", "author": "clarkerubber", "license": "MIT", "page": "https://github.com/clarkerubber/Staunton-Pieces", "single": True, "up": "auto", "style": "staunton", "pick": r"\.stl$",
     "files": [(GH + f"clarkerubber/Staunton-Pieces/master/Source/Staunton/{p}/{p}.STL", p + ".stl") for p in PIECES]},
    {"id": "gh_dgt", "title": "Staunton DGT Chess set", "author": "Wolfreverse (via imtrmu/staunton-dgt-dowel-remix)", "license": "CC BY 4.0", "page": "https://github.com/imtrmu/staunton-dgt-dowel-remix", "single": True,
     "up": "auto", "style": "staunton", "pick": r"\.stl$", "files": [(GH + f"imtrmu/staunton-dgt-dowel-remix/main/stl/original/{p}.stl", p + ".stl") for p in ("Re", "Regina", "Torre", "Alfiere", "Cavallo", "Pedone")]},
    {"id": "khronos_abg", "title": "A Beautiful Game", "author": "Moeen Sayed and Mujtaba Sayed (ASWF); glTF by Ed Mackey", "license": "CC BY 4.0", "page": "https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/ABeautifulGame",
     "single": False, "up": "y", "style": "staunton", "files": [(GH + "KhronosGroup/glTF-Sample-Assets/main/Models/ABeautifulGame/glTF-Binary/ABeautifulGame.glb", "ABeautifulGame.glb")]},
    {"id": "pp_perez", "title": "Chess Set", "author": "Jarlan Perez", "license": "CC BY 3.0", "page": "https://poly.pizza/m/00f9MZIwA1V", "single": False, "up": "y", "style": "lowpoly",
     "files": [("https://static.poly.pizza/7f50b401-9f06-40de-985d-d3a5f441ec26.glb", "set.glb")]},
    {"id": "pp_leung", "title": "Chess Set", "author": "Pia Leung", "license": "CC BY 3.0", "page": "https://poly.pizza/m/bfb3C6hpdi0", "single": False, "up": "y", "style": "lowpoly",
     "files": [("https://static.poly.pizza/460221a6-d8a4-4c69-bf2c-b7d44d6e02e9.glb", "set.glb")]},
    {"id": "oga_lyricsz", "title": "Stylized Chess Pieces", "author": "Lyricsz", "license": "CC0 1.0", "page": "https://opengameart.org/content/stylized-chess-pieces", "single": True, "up": "y", "style": "lowpoly",
     "files": [(OGA + "chess_source.zip", "a.zip")], "pick": r"\.glb$"},
    {"id": "oga_tunakron", "title": "3d chess pieces", "author": "tunakron", "license": "CC0 1.0", "page": "https://opengameart.org/content/3d-chess-pieces", "single": True, "up": "y", "style": "staunton",
     "files": [(OGA + "chess_pieces.zip", "a.zip")], "pick": r"\.glb$"},
    {"id": "oga_lowpoly_v2", "title": "Low Poly Chess Set v2", "author": "gubbins (after JustinARay)", "license": "CC BY 4.0", "page": "https://opengameart.org/content/low-poly-chess-set-v2", "single": True, "up": "y",
     "style": "lowpoly", "files": [(OGA + "3d_low_poly_chess_set_v2.zip", "a.zip")], "pick": r"\.glb$"},
    {"id": "oga_pjhanzlik", "title": "Chess", "author": "pjhanzlik", "license": "CC0 1.0", "page": "https://opengameart.org/content/chess", "single": False, "up": "y", "style": "staunton",
     "files": [(OGA + "chess_3.zip", "a.zip")], "pick": r"\.glb$"},
]


def gh(repo, branch, pattern, names, title, author, lic, style="staunton"):
    return {"id": "gh_" + re.sub(r"[^a-z0-9]", "", repo.split("/")[0].lower()) + ("_" + re.sub(r"[^a-z0-9]", "", title.lower())[:12] if "chessset-library" in repo else ""), "title": title, "author": author,
            "license": lic, "page": "https://github.com/" + repo, "single": True, "up": "auto", "style": style, "pick": r".",
            "files": [(GH + f"{repo}/{branch}/" + pattern.format(p=n), n.lower() + os.path.splitext(pattern)[1]) for n in names]}


LOWER = ["king", "queen", "rook", "bishop", "knight", "pawn"]
REPO_SET = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "ik_chess", "ik_chess", "assets", "piece_set_meshes", "polyhaven_staunton_%s0.obj")
SOURCES2 = [  # GitHub repositories whose meshes are the author's own or carry their own licence file (opened 2026-12-03)
    gh("infield/chessset-library", "main", "sets/dubrovnik-zarlor/{p}.stl", LOWER, "Dubrovnik I Chess Set (1950)", "Zarlor (via infield/chessset-library)", "CC BY 4.0"),
    gh("infield/chessset-library", "main", "sets/gothic-nestra/{p}.stl", LOWER, "Gothic chess set (after Peter Ganine)", "nestra (via infield/chessset-library)", "CC BY 4.0", "modern"),
    gh("0x3b29/3D-Printable-Chess", "master", "Pieces/{p}.stl", PIECES, "3D Printable Chess", "0x3b29", "CC0 1.0"),
    gh("arossetter/ChessSet", "master", "STL%20Exports/{p}.stl", PIECES, "ChessSet", "arossetter", "Unlicense"),
    gh("Terminats/chess-3d", "main", "src/assets/{p}/{p}.glb", PIECES, "chess-3d", "Terminats", "MIT", "lowpoly"),
    gh("smycynek/chess-puzzles-3d-v2", "main", "public/assets/pieces/{p}.glb", LOWER, "chess-puzzles-3d-v2", "smycynek", "MIT"),
    gh("joshua-morris/chess3d", "master", "model/white{p}.obj", PIECES, "chess3d", "joshua-morris", "MIT"),
    gh("nemesisx00/godot-chess", "main", "game/assets/chess/{p}.glb", LOWER, "godot-chess", "nemesisx00", "MIT"),
    gh("Majsek/Chess", "master", "Figures/{p}.obj", PIECES, "Chess", "Majsek", "MIT"),
    gh("ShadowfetchStudio/shadow-chess-3d", "main", "assets/models/{p}.obj", LOWER, "shadow-chess-3d", "ShadowfetchStudio", "MIT"),
    gh("jonathanmcdermid/Hopper-Chess-3D", "master", "objects/{p}.obj", LOWER, "Hopper-Chess-3D", "jonathanmcdermid", "MIT", "lowpoly"),
    {"id": "polyhaven", "title": "Chess Set (Poly Haven), the copy already in the team's repo", "author": "Riley Queen", "license": "CC0 1.0", "page": "https://polyhaven.com/a/chess_set", "single": True, "up": "auto",
     "style": "staunton", "pick": r".", "files": [(REPO_SET % t, n + ".obj") for t, n in zip("KQRBNP", LOWER)]},
]


def pr(mid, title, author, lic, style="staunton"):
    """A Printables model: its "all model files" zip, saved by hand from the model page in a browser (the site sits behind a bot check)."""
    return {"id": f"pr{mid}", "title": title, "author": author, "license": lic, "page": f"https://www.printables.com/model/{mid}", "single": True, "up": "auto", "style": style,
            "files": [(f"{PR_ZIPS}/pr{mid}.zip", f"pr{mid}.zip")]}


PR_ZIPS = os.path.expanduser(os.environ.get("PR_ZIPS", "~/chess180/assets_ext/piece_models/extra3_zips"))  # Printables zips, downloaded by hand in a logged-in browser
SOURCES3 = [  # Printables, licences CC BY / CC BY-SA / public domain only (as listed on each model page, 2026-12-03)
    pr(417138, 'Chess Pieces', 'ParasitKegel', 'CC BY 4.0', 'staunton'),
    pr(511784, 'Chess Pieces', 'grizzie17', 'CC BY-SA 4.0', 'staunton'),
    pr(769329, 'Contemporary Chess Set', 'Science_Envisions', 'CC0 1.0', 'modern'),
    pr(276528, 'Modern chess pieces', 'Chris', 'CC BY 4.0', 'modern'),
    pr(856037, 'Another set of Chess Pieces', 'grizzie17', 'CC BY-SA 4.0', 'staunton'),
    pr(784975, 'Chess pieces', 'Fatih Mazı', 'CC0 1.0', 'staunton'),
    pr(237487, 'Classic Chess Set – Parametric Design (FreeCAD) - -ajedrez', 'antonio2709', 'CC BY 4.0', 'staunton'),
    pr(823609, 'Staunton Style Chess Pieces', 'grizzie17', 'CC BY-SA 4.0', 'staunton'),
    pr(1309338, 'Staunton Chess Pieces (No Supports Required)', 'MadeByAdam', 'CC BY 4.0', 'staunton'),
    pr(1561942, 'Classic Chess Set', 'printsRus', 'CC BY 4.0', 'staunton'),
    pr(154578, 'Staunton Travel Chess Set', 'WhatWouldAnEngineerDo', 'CC BY-SA 4.0', 'staunton'),
    pr(235120, 'Simple/Classic Chess Set', 'lmatters', 'CC BY 4.0', 'modern'),
    pr(823478, 'Chess Pieces for Beginners', 'grizzie17', 'CC BY-SA 4.0', 'staunton'),
    pr(842556, 'Chess pieces', 'Dennis_Rez', 'CC0 1.0', 'staunton'),
    pr(1471719, 'Modern Chess Set', 'GD 3D', 'CC0 1.0', 'modern'),
    pr(385275, 'Herman Ohme Minimalist Chess Set', 'Reesesben', 'CC0 1.0', 'modern'),
    pr(176632, 'Simple Chess Set', 'moxieman19', 'CC BY 4.0', 'modern'),
    pr(719698, 'Low Poly Chess Set', 'Spikeon Studio', 'CC BY 4.0', 'lowpoly'),
    pr(520961, 'Czech Club Chess Set (Prusa Fusion 360 Course)', 'IvyMike', 'CC0 1.0', 'staunton'),
    pr(398530, 'Minimalistic Chess Set', 'PrintFabLab', 'CC BY 4.0', 'modern'),
    pr(1574854, 'Chess Pieces', 'Fazal', 'CC0 1.0', 'staunton'),
    pr(1476465, 'A low poly chess set', 'GD 3D', 'CC0 1.0', 'lowpoly'),
    pr(130604, 'Minimalist Chess Set', 'Lambtor', 'CC BY 4.0', 'modern'),
    pr(36031, 'Simply Modern Chess Set', 'Nicola T.', 'CC BY 4.0', 'modern'),
    pr(1168909, 'Low poly chess pieces shaped to have sort of a "hand carved" style', 'Lief Erikson', 'CC0 1.0', 'lowpoly'),
    pr(334868, 'Modern Chess Set', 'FreshAndClean', 'CC BY 4.0', 'modern'),
    pr(1552876, 'Simple set of chess pieces', 'yahoowilson', 'CC BY-SA 4.0', 'modern'),
    pr(55016, 'Weighted Chessmen, Simplified Staunton Style', 'Jérémy Reeder', 'CC BY 4.0', 'staunton'),
    pr(1756883, 'The Simple Chess Set', 'D&E 3D Designs', 'CC BY-SA 4.0', 'modern'),
    pr(1573131, 'Chess Pieces', 'Awesome-XV', 'CC BY-SA 4.0', 'staunton'),
    pr(1017099, 'Simple (mini) Chess Set', 'Gramps57', 'CC BY-SA 4.0', 'modern'),
    pr(449976, 'Real Simple Chess Set', 'John Strand', 'CC BY-SA 4.0', 'modern'),
    pr(220183, 'Simple chess set', 'SlakrHakr', 'CC0 1.0', 'modern'),
    pr(402394, 'Low Poly Chess Set.stl', 'Olegonelove', 'CC BY-SA 4.0', 'lowpoly'),
    pr(356209, 'Low-Poly, Easy Print Chess Set', 'LandoRi', 'CC BY 4.0', 'lowpoly'),
    pr(1837122, 'Modern Minimalist Chess Set', 'Rod Danesh', 'CC0 1.0', 'modern'),
]


def piece_type(stem):
    s = re.sub(r"([a-z])([A-Z])", r"\1 \2", stem).replace("_", " ").replace("-", " ")
    return "".join(t for t, r in RX.items() if r.search(s))


def safe(name):
    return re.sub(r"[^A-Za-z0-9._-]", "_", os.path.basename(name))[-80:]


if __name__ == "__main__":
    root = sys.argv[1]
    os.makedirs(f"{root}/glb", exist_ok=True)
    manifest, report = [], []
    for s in {"2": SOURCES2, "3": SOURCES3}.get(sys.argv[2] if len(sys.argv) > 2 else "", SOURCES):
        raw = f"{root}/raw/{s['id']}"
        os.makedirs(raw, exist_ok=True)
        meshes = []
        for url, fname in s["files"]:
            dst = f"{raw}/{fname}"
            if url.startswith("/"):  # a file already on this machine
                if os.path.exists(url) and not os.path.exists(dst):
                    os.symlink(url, dst)
                if not os.path.exists(dst):
                    report.append((s["id"], "MISSING LOCAL FILE " + url[-60:]))
                    continue
            elif not (os.path.exists(dst) and os.path.getsize(dst) > 0):
                r = subprocess.run(["curl", "-sS", "-L", "--fail", "--retry", "2", "--max-time", "900", "-A", "chess-piece-research/0.1 (course project)", "-o", dst, url], capture_output=True, text=True)
                if r.returncode != 0:
                    report.append((s["id"], "DOWNLOAD FAILED " + r.stderr.strip()[:80]))
                    if os.path.exists(dst):
                        os.remove(dst)
                    continue
            if fname.endswith(".zip"):
                try:
                    with zipfile.ZipFile(dst) as z:
                        for n, info in enumerate(z.infolist()):
                            ext = os.path.splitext(info.filename)[1].lower()
                            if info.is_dir() or ext not in (".stl", ".obj", ".glb") or info.file_size > 150e6:
                                continue
                            out = f"{raw}/{n:03d}_{safe(info.filename)}"
                            if not os.path.exists(out):
                                with z.open(info) as src, open(out, "wb") as fh:
                                    while True:
                                        chunk = src.read(1 << 20)
                                        if not chunk:
                                            break
                                        fh.write(chunk)
                            meshes.append((out, os.path.basename(info.filename)))
                except zipfile.BadZipFile:
                    report.append((s["id"], "BAD ZIP"))
            else:
                meshes.append((dst, fname))
        used = []
        for path, orig in meshes:
            if s.get("pick") and not re.search(s["pick"], orig, re.I):
                continue
            stem, ext = os.path.splitext(orig)
            uid = f"{s['id']}_{safe(stem)}"
            entry = {"uid": uid, "name": f"{s['title']} / {orig}", "set": s["id"], "license": s["license"], "user": s["author"], "url": s["page"], "single": s["single"], "up": s["up"], "style": s["style"]}
            if s["single"]:
                t = piece_type(stem)
                if len(t) != 1 or (PARTS.search(stem) and not s.get("pick")):
                    continue
                entry["type"] = t
            link = f"{root}/glb/{uid}{ext.lower()}"
            if not os.path.exists(link):
                os.symlink(os.path.abspath(path), link)
            manifest.append(entry)
            used.append(entry.get("type", "scene"))
        report.append((s["id"], f"{len(meshes)} mesh files, used: {''.join(sorted(used)) if s['single'] else len(used)}"))
    json.dump(manifest, open(f"{root}/manifest.json", "w"), indent=0)
    for r in report:
        print("%-18s %s" % r)
    print("entries", len(manifest), "| sources", len({m["set"] for m in manifest}))
    print("EXTRA_DONE")
