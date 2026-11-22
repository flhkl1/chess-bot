"""Writes ik_chess/assets/piece_sets.json: published dimensions (mm) per set with provenance. PUBLISHED numbers are quoted from the
vendor pages in `source`; everything else is ESTIMATED by the stated method. Run: python scripts/build_piece_set_specs.py"""
import json
from pathlib import Path

FIDE_H = dict(K=95, Q=85, B=70, N=60, R=55, P=50)
B1 = dict(K=(95, 36), Q=(81, 36), B=(73, 33), N=(70, 33), R=(61, 33), P=(52, 30))   # Chessbazaar Championship 3.75": published (h, base)
FIDE_URL = "https://handbook.fide.com/chapter/StandardsOfChessEquipment2022"
FIDE2026 = "https://handbook.fide.com/chapter/ChessEquipmentWithoutElectronicComponenets032026"
CB = "https://www.chessbazaar.com/"


def est_from_king(kh, kbase, note, kmass=None, published=("K",), **over):
    """Non-king pieces ESTIMATED: heights = FIDE nominal scaled by kh/95; base diameters = the Chessbazaar 3.75in table's per-piece bases scaled by the height ratio."""
    f = kh / 95.0
    out = {}
    for L in "KQRBNP":
        if L == "K":
            out[L] = dict(h=kh, base=kbase, status="PUBLISHED")
        else:
            h = round(FIDE_H[L] * f, 1)
            out[L] = dict(h=h, base=round(B1[L][1] * f, 1), status="ESTIMATED", note=note)
    for L, d in over.items():
        out[L].update(d)
    return out


def table(rows, status="PUBLISHED"):
    return {L: dict(h=h, base=b, status=status) for L, (h, b) in rows.items()}


SETS = {
 "fide_c02": dict(name="FIDE C.02 nominal (heights 95/85/70/60/55/50 mm, base = 45% of height, the middle of 40-50%)", design="staunton", material="wood", material_class="wood", weighted=False, square_mm=55,
   pieces={L: dict(h=FIDE_H[L], base=round(0.45 * FIDE_H[L], 1), status="PUBLISHED (height) / midpoint of the 40-50% rule (base)") for L in FIDE_H},
   source=dict(url=FIDE_URL, quote="The height of the pieces, in descending height order, is as follows: King – 9.5 cm, Queen – 8.5 cm, Bishop – 7 cm, Knight – 6 cm, Rook – 5.5 cm and Pawn – 5 cm. ... The diameter of a piece's base should measure 40-50% of its height. ... The side of the square should measure 5-6 cm. Four pawns should fit on one square.", licence="FIDE Handbook text, facts only"),
   notes="Square 55 mm = middle of the FIDE 5-6 cm range. Mass ESTIMATED from a boxwood density."),
 "uscf_regulation": dict(name="US Chess regulation plastic, single weighted, 3.75in king", design="staunton", material="weighted plastic", material_class="plastic", weighted=True, square_mm=57.15, set_mass_g=None,
   pieces=est_from_king(95.25, 38.1, "ESTIMATED: FIDE nominal heights scaled by king/95; bases from the Chessbazaar 3.75in table scaled by the height ratio"),
   source=dict(url="https://www.uscfsales.com/", quote="3.75\" King Height with 1.5\" King Base Diameter (USCF Sales single weighted regulation plastic chess pieces; found via search, page 403 on fetch)", licence="vendor listing, dimensions only"),
   notes="Only the king is published. Square 57.15 mm (2.25 in) = the USCF Sales guide's tournament-standard square."),
 "dgt_plastic_95": dict(name="DGT plastic 95 mm king (weighted, felt bases)", design="staunton", material="weighted plastic", material_class="plastic", weighted=True, square_mm=55, set_mass_g=800,
   pieces=est_from_king(95, 42.5, "ESTIMATED: FIDE nominal heights; bases from the Chessbazaar table", **{}),
   source=dict(url="https://www.digitalgametechnology.com/", quote="DGT: king 95 mm, 800 g set, 55 x 55 mm squares; ChessHouse: 'Base size: 1 11/16\" (42.5 mm)', king weight 2.1 oz (59.5 g) for the weighted electronic 3.75in set", licence="vendor listing, dimensions only"),
   notes="King h/base/mass and the 800 g set mass published; the other pieces ESTIMATED."),
 "triple_weight_375": dict(name="Triple-weighted regulation plastic, 3.75in king (US Chess / Wholesale Chess class)", design="staunton", material="triple-weighted plastic", material_class="plastic", weighted=True, square_mm=57.15, set_mass_g=1128,
   pieces=est_from_king(95.25, 38.1, "ESTIMATED: as uscf_regulation"),
   source=dict(url="https://www.wholesalechess.com/", quote="triple weighted regulation 3.75\" king, 1.5\" base; the 1128 g set mass is the ChessHouse DGT FIDE weighted set (3 3/4\" king, 1.9 oz king, 39.8 oz for 34 pieces: https://www.chesshouse.com/products/dgt-fide-chess-pieces), used as the weight anchor", licence="vendor listings, dimensions only"),
   notes="Same dimensions as uscf_regulation; mass 1128 g/34 pieces spread by volume (ESTIMATED), i.e. about twice a hollow plastic set."),
 "wood_championship_375": dict(name="Wooden Championship Series 3.75in (ebonized/natural boxwood, weighted)", design="staunton", material="boxwood, weighted", material_class="wood", weighted=False, square_mm=57, set_mass_g=1200,
   pieces=table(B1),
   source=dict(url=CB + "the-championship-series-chess-pieces-in-ebonized-boxwood-3-75-king-with-board.html", quote="King 3.75\" (95 mm) 1.41\" (36 mm) Queen 3.18\" (81 mm) 1.41\" (36 mm) Bishop 2.87\" (73 mm) 1.29\" (33 mm) Knight 2.75\" (70 mm) 1.29\" (33 mm) Rook 2.40\" (61 mm) 1.29\" (33 mm) Pawn 2.04\" (52 mm) 1.18\" (30 mm)", licence="vendor listing, dimensions only"),
   notes="All heights and bases PUBLISHED. 1200 g set mass published (page also says 4200 g, probably with board). Square 57 mm: House of Staunton lists 2.25 in for its 3.75in Championship (search snippet, ESTIMATED)."),
 "wood_classic_409": dict(name="Wooden Classic Series cone-shaped 4.09in (boxwood, iron-stud weighted)", design="staunton", material="boxwood, weighted", material_class="wood", weighted=False, square_mm=55, set_mass_g=940,
   pieces=table(dict(K=(104, 36), Q=(89, 34), B=(73, 32), N=(66, 32), R=(56, 32), P=(50, 29))),
   source=dict(url=CB + "the-classic-series-cone-shaped-chess-pieces-in-ebonized-boxwood-natural-boxwood-4-09-king.html", quote="King 104 mm / base 36 mm, Queen 89/34, Bishop 73/32, Knight 66/32, Rook 56/32, Pawn 50/29; 940 g approx.; recommended square 55 mm", licence="vendor listing, dimensions only"),
   notes="All heights and bases published. Cone-shaped pieces have a narrow base for their height."),
 "wood_war_admiral_44": dict(name="Wooden War Admiral 4.4in luxury (ebony / antiqued boxwood)", design="staunton", material="ebony / boxwood", material_class="wood", weighted=False, square_mm=57, set_mass_g=1440,
   pieces=table(dict(K=(112, 44), Q=(100, 41), B=(87, 38), N=(84, 38), R=(71, 37), P=(65, 32))),
   source=dict(url="https://www.chessbazaar.com/products/war-admiral-luxury-chess-pieces-4-4-king-handcrafted-staunton-design-in-ebony-wood-antiqued-boxwood", quote="King 112 mm / base 44 mm, Queen 100/41, Bishop 87/38, Knight 84/38, Rook 71/37, Pawn 65/32; 1440 g; recommended square 55 mm (from the vendor's catalogue data; page not opened directly)", licence="vendor listing, dimensions only"),
   notes="Oversize king (112 mm): the tall end of the range; 57 mm square used so four pawns (32 mm) fit and the king base (44 mm) fits with margin."),
 "club_3in": dict(name="Club plastic 3in king (Chess House 3\" standard)", design="staunton", material="plastic", material_class="plastic", weighted=False, square_mm=44.45,
   pieces=est_from_king(76.2, 31.75, "ESTIMATED: FIDE nominal scaled by 76.2/95; bases from the Chessbazaar table scaled by the height ratio", P=dict(h=38.1, status="PUBLISHED")),
   source=dict(url="https://www.chesshouse.com/products/3-plastic-standard-chess-pieces", quote="3\" king, 1.25\" (31.75 mm) king base, 1.5\" (38.1 mm) pawn, 1.75\" (44.45 mm) square (search snippet; page 403 on fetch)", licence="vendor listing, dimensions only"),
   notes="King, king base, pawn and square published; Q/R/B/N ESTIMATED."),
 "dubrovnik_375": dict(name="Dubrovnik (1950 Fischer) 3.7in king, ebonized boxwood, weighted (Chessbazaar reproduction)", design="dubrovnik", material="boxwood, weighted", material_class="wood", weighted=False, square_mm=55,
   pieces=dict(K=dict(h=94, base=39, status="PUBLISHED"), Q=dict(h=79, base=38, status="PUBLISHED height / ESTIMATED base"), R=dict(h=52, base=34, status="PUBLISHED height / ESTIMATED base", note="rook height looks short in the listing"), B=dict(h=73, base=34, status="PUBLISHED height / ESTIMATED base"), N=dict(h=64, base=34, status="PUBLISHED height / ESTIMATED base"), P=dict(h=47, base=32, status="PUBLISHED")),
   source=dict(url=CB + "1950-reproduced-dubrovnik-bobby-fischer-chessmen-version-3-0-in-ebonized-box-wood-3-75-king.html", quote="Dubrovnik 3.7in: K 94, Q 79, R 52, B 73, N 64, P 47 mm; king base 39, pawn base 32 mm (from search-result summaries; page 429 on fetch)", licence="vendor listing, dimensions only"),
   notes="Stylised procedural lathe profile (proportions ESTIMATED from photos), knight = the Staunton mesh warped to these dimensions. Square 55 mm ESTIMATED (typical for a 3.75in king)."),
 "dubrovnik_380": dict(name="Dubrovnik 3.8in king (Royal Chess Mall, antiqued boxwood)", design="dubrovnik", material="boxwood", material_class="wood", weighted=False, square_mm=57,
   pieces=dict(K=dict(h=97, base=41, status="PUBLISHED height / ESTIMATED base"), Q=dict(h=86.4, base=39, status="PUBLISHED height / ESTIMATED base"), R=dict(h=55.9, base=35, status="PUBLISHED height / ESTIMATED base"), B=dict(h=76.2, base=35, status="PUBLISHED height / ESTIMATED base"), N=dict(h=71.1, base=35, status="PUBLISHED height / ESTIMATED base"), P=dict(h=48.3, base=33, status="PUBLISHED")),
   source=dict(url="https://royalchessmall.in/products/1950s-fischer-dubrovnik-chess-pieces-only-set-antiqued-boxwood-3-8-king", quote="3.8in king Dubrovnik: K 97, Q 86.4, R 55.9, B 76.2, N 71.1, P 48.3 mm; pawn base 33 mm (from search-result summaries)", licence="vendor listing, dimensions only"),
   notes="Same design as dubrovnik_375, taller by about 3 mm; base diameters ESTIMATED (king 39 mm published for the 3.7in model, scaled)."),
 "bauhaus_2in": dict(name="Bauhaus (1923 Hartwig) reproduction, 2in king, boxwood", design="bauhaus", material="boxwood", material_class="wood", weighted=False, square_mm=35,
   pieces=dict(K=dict(h=50, base=29, status="PUBLISHED"), Q=dict(h=50, base=29, status="PUBLISHED height (listing, suspicious: equals the king)"), R=dict(h=29, base=29, status="PUBLISHED as listed (suspicious: equals the base)"), B=dict(h=30, base=29, status="PUBLISHED as listed (suspicious)"), N=dict(h=29, base=29, status="PUBLISHED as listed (suspicious)"), P=dict(h=19, base=19, status="PUBLISHED")),
   source=dict(url="https://royalchessmall.com/products/reproduced-1923-bauhaus-chess-pieces-only-set-bud-rosewood-boxwood-2-king", quote="Bauhaus 2in king: K 50, Q 50, R 29, B 30, N 29, P 19 mm; king base 29 mm (search-result summaries; R/B/N heights equal the base width, probably mislabelled)", licence="vendor listing, dimensions only"),
   notes="Replaced below: R/B/N/Q heights are ESTIMATED from the design's proportions (Hartwig: K 50, Q 42, B 38, N 34, R 30, P 19, where the vendor figures look wrong). Square 35 mm ESTIMATED (king/square 1.4)."),
}

# Bauhaus heights corrected by estimate (the vendor's R/B/N = base figures are implausible)
SETS["bauhaus_2in"]["pieces"].update(Q=dict(h=42, base=29, status="ESTIMATED (vendor lists 50)"), B=dict(h=38, base=29, status="ESTIMATED (vendor lists 30)"), N=dict(h=34, base=29, status="ESTIMATED (vendor lists 29)"), R=dict(h=30, base=29, status="ESTIMATED (vendor lists 29)"))

# stylised procedural profiles (z/h, r/(base/2)) for the non-Staunton designs; knights stay the warped Staunton mesh
DUB = dict(
 K=[(0, 1), (.06, 1), (.12, .78), (.5, .45), (.58, .52), (.64, .78), (.86, .86), (.88, .55), (.93, .25), (1, .22)],
 Q=[(0, 1), (.06, 1), (.12, .78), (.5, .42), (.58, .5), (.66, .82), (.85, .88), (.93, .5), (1, .12)],
 R=[(0, 1), (.08, 1), (.2, .72), (.6, .62), (.7, .9), (.8, .92), (1, .92)],
 B=[(0, 1), (.07, 1), (.18, .62), (.55, .4), (.62, .68), (.8, .62), (.92, .4), (1, .12)],
 P=[(0, 1), (.08, 1), (.16, .72), (.45, .42), (.55, .55), (.65, .85), (.85, .8), (.96, .45), (1, .15)])
BAU = dict(
 K=[(0, 1), (.7, 1), (.7, .6), (1, .6)],
 Q=[(0, 1), (.75, 1), (.78, .8), (.95, .6), (1, .3)],
 R=[(0, 1), (.9, 1), (.9, .8), (1, .8)],
 B=[(0, 1), (.65, 1), (.65, .7), (.9, .5), (1, .2)],
 P=[(0, 1), (.55, 1), (.6, .9), (.9, .7), (1, .3)])
for k, prof in (("dubrovnik_375", DUB), ("dubrovnik_380", DUB), ("bauhaus_2in", BAU)):
    for L, p in prof.items():
        SETS[k]["pieces"][L]["profile"] = p

out = Path(__file__).resolve().parents[1] / "ik_chess" / "assets" / "piece_sets.json"
json.dump(SETS, open(out, "w"), indent=1)
print("wrote", out, len(SETS), "sets")
