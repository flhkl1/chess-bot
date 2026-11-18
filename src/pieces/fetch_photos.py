"""Re-download the Wikimedia Commons photos named in subprojects/piece-recognition/photo_manifest.json (skips existing).

  python src/pieces/fetch_photos.py            # -> the manifest's `file` paths under data/pieces/photos/
Generic User-Agent, 3 s between requests (Commons answers HTTP 429 when hammered). Width: 1280 px for hi/, else 800 px.
"""

import json
import os
import time
import urllib.parse
import urllib.request

UA = {"User-Agent": "chess-piece-research/0.1 (course project; image licence survey)"}
for m in json.load(open("subprojects/piece-recognition/photo_manifest.json")):
    path = m["file"]
    if os.path.exists(path) and os.path.getsize(path) > 5000:
        continue
    os.makedirs(os.path.dirname(path), exist_ok=True)
    width = 1280 if "/hi/" in path else 800
    q = urllib.parse.urlencode({"action": "query", "titles": m["title"], "prop": "imageinfo", "iiprop": "url", "iiurlwidth": width, "format": "json"})
    for _ in range(3):
        try:
            info = json.load(urllib.request.urlopen(urllib.request.Request("https://commons.wikimedia.org/w/api.php?" + q, headers=UA), timeout=40))
            url = list(info["query"]["pages"].values())[0]["imageinfo"][0]["thumburl"]
            open(path, "wb").write(urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60).read())
            print("fetched", path)
            break
        except Exception as e:  # noqa: BLE001
            print("retry", path, str(e)[:60])
            time.sleep(10)
    time.sleep(3)
