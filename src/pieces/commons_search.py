# ruff: noqa: SIM115
"""List openly licensed Wikimedia Commons photos of single chess pieces (candidates for image-to-3D).

  python src/pieces/commons_search.py --out data/pieces/photos/candidates.json
Uses the public MediaWiki API with a generic User-Agent; keeps only CC / public-domain files.
"""

import argparse
import json
import re
import time
import urllib.parse
import urllib.request

UA = "chess-piece-research/0.1 (course project; image licence survey)"
API = "https://commons.wikimedia.org/w/api.php"
QUERIES = [
    "chess knight piece",
    "chess king piece",
    "chess queen piece",
    "chess bishop piece",
    "chess rook piece",
    "chess pawn piece",
    "Staunton chess piece",
    "wooden chess piece",
    "glass chess piece",
    "chess set pieces",
    "Lewis chessmen",
    "travel chess set",
    "plastic chess pieces",
    "metal chess piece",
    "chessmen white background",
    "chess piece isolated",
    "modern chess set",
    "marble chess pieces",
    "ivory chess piece",
    "brass chess piece",
]


def get(params):
    url = API + "?" + urllib.parse.urlencode({**params, "format": "json"})
    for _ in range(3):
        try:
            return json.load(
                urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": UA}), timeout=40)
            )
        except Exception:  # noqa: BLE001
            time.sleep(2)
    return {}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    seen = {}
    for q in QUERIES:
        d = get(
            {
                "action": "query",
                "generator": "search",
                "gsrsearch": q + " filetype:bitmap",
                "gsrnamespace": 6,
                "gsrlimit": 50,
                "prop": "imageinfo",
                "iiprop": "url|size|extmetadata",
                "iiurlwidth": 800,
            }
        )
        for p in d.get("query", {}).get("pages", {}).values():
            ii = (p.get("imageinfo") or [{}])[0]
            md = ii.get("extmetadata", {})
            lic = md.get("LicenseShortName", {}).get("value", "")
            if (
                not re.match(r"(CC0|CC BY|CC-BY|Public domain|PD|CC BY-SA|Attribution)", lic, re.I)
                or "NC" in lic
                or "ND" in lic
            ):
                continue
            seen[p["title"]] = {
                "title": p["title"],
                "thumb": ii.get("thumburl"),
                "url": ii.get("descriptionurl"),
                "w": ii.get("width"),
                "h": ii.get("height"),
                "license": lic,
                "author": re.sub("<[^>]+>", "", md.get("Artist", {}).get("value", ""))[:80],
                "desc": re.sub("<[^>]+>", "", md.get("ImageDescription", {}).get("value", ""))[:140],
                "query": q,
            }
        time.sleep(0.5)
    json.dump(list(seen.values()), open(a.out, "w"), indent=1)
    print(len(seen), "candidates")


main()
