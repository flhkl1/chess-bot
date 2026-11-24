"""Regression test: two queues that reuse the same qids must never share image URLs or accept each other's answers.
Bug (2026-11-23): index.html built /crop/<qid>.jpg, the server cached images for 300 s, so after switching queues the browser could show queue A's cached crop for queue B's identical qid,
and the answer was saved against B's qid. Contract after the fix: /api/queue carries a per-queue token v; index.html appends ?v=<v> to every image URL; POST /api/answer must carry the live v (else 409).
Run: python tools/label_ui/test_stale_cache.py"""
import json, sys, tempfile, threading, unittest, urllib.request, urllib.error
from http.server import ThreadingHTTPServer
from pathlib import Path
import cv2, numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import server


def make_queue(d, colour):
    d = Path(d); img = np.full((300, 400, 3), colour, np.uint8); cv2.imwrite(str(d / "img.jpg"), img)
    items = [dict(qid=f"lr00_{sq:02d}", image=str(d / "img.jpg"), corners=[[50, 250], [350, 250], [350, 50], [50, 50]], sq=sq, guesses=[[0, 0.9, "x"]], group="b") for sq in (0, 1)]
    (d / "queue.jsonl").write_text("".join(json.dumps(i) + "\n" for i in items))
    return d / "queue.jsonl", d / "answers.jsonl"


def serve(qa):
    st = server.State(*qa); H = type("H", (server.Handler,), {"st": st}); srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start(); return srv, f"http://127.0.0.1:{srv.server_address[1]}"


def get(u):
    r = urllib.request.urlopen(u); return r.read(), r.headers


class T(unittest.TestCase):
    def test_queues_with_same_qids_cannot_collide(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            sa, ua = serve(make_queue(a, (0, 0, 255))); sb, ub = serve(make_queue(b, (255, 0, 0)))
            try:
                qa, qb = json.loads(get(ua + "/api/queue")[0]), json.loads(get(ub + "/api/queue")[0])
                self.assertEqual(qa[0]["qid"], qb[0]["qid"])  # same qid in both queues, as in real life
                self.assertIn("v", qa[0], "/api/queue must carry a per-queue token v")
                self.assertNotEqual(qa[0]["v"], qb[0]["v"], "two different queues must have different tokens")
                self.assertTrue(all(i["v"] == qa[0]["v"] for i in qa))
                html = (HERE / "index.html").read_text()
                self.assertIn("?v=", html, "index.html must put the token into every image URL")
                ca = get(ua + f"/crop/{qa[0]['qid']}.jpg?v={qa[0]['v']}")[0]; cb = get(ub + f"/crop/{qb[0]['qid']}.jpg?v={qb[0]['v']}")[0]
                self.assertNotEqual(ca, cb, "sanity: the two queues render different pixels for the same qid")
                req = urllib.request.Request(ub + "/api/answer", data=json.dumps(dict(qid=qb[0]["qid"], answer=0, v=qa[0]["v"])).encode(), method="POST")
                with self.assertRaises(urllib.error.HTTPError) as cm:
                    urllib.request.urlopen(req)
                self.assertEqual(cm.exception.code, 409, "an answer carrying another queue's token must be refused")
                self.assertEqual(len(sb.RequestHandlerClass.st.answers), 0)
                ok = urllib.request.Request(ub + "/api/answer", data=json.dumps(dict(qid=qb[0]["qid"], answer=0, v=qb[0]["v"])).encode(), method="POST")
                self.assertEqual(urllib.request.urlopen(ok).status, 200)
            finally:
                sa.shutdown(); sb.shutdown()

    def test_images_without_or_with_wrong_token_fail_visibly(self):
        # a tab opened before a server restart runs old JS: it requests /crop/<qid>.jpg with no ?v= (or another queue's). It must NOT get a plausible square.
        with tempfile.TemporaryDirectory() as a:
            sa, ua = serve(make_queue(a, (0, 0, 255)))
            try:
                q = json.loads(get(ua + "/api/queue")[0]); qid, v = q[0]["qid"], q[0]["v"]
                for kind in ("crop", "frame"):
                    for bad in ("", "?v=", "?v=deadbeef"):
                        with self.assertRaises(urllib.error.HTTPError, msg=f"{kind}{bad!r} must fail") as cm:
                            urllib.request.urlopen(ua + f"/{kind}/{qid}.jpg{bad}")
                        self.assertEqual(cm.exception.code, 409)
                    self.assertEqual(urllib.request.urlopen(ua + f"/{kind}/{qid}.jpg?v={v}").status, 200)
            finally:
                sa.shutdown()

    def test_review_note_is_passed_to_the_page(self):
        # review queues put 'you: X / model: Y' in item["shown"]; the page must have an element that displays it
        with tempfile.TemporaryDirectory() as a:
            qp, ap = make_queue(a, (0, 0, 255)); items = [json.loads(l) for l in qp.read_text().splitlines()]
            items[0]["shown"] = "you: White pawn / model: White bishop"; qp.write_text("".join(json.dumps(i) + "\n" for i in items))
            sa, ua = serve((qp, ap))
            try:
                q = json.loads(get(ua + "/api/queue")[0])
                self.assertEqual(q[0].get("shown"), "you: White pawn / model: White bishop")
                html = (HERE / "index.html").read_text()
                self.assertIn('id=shown', html, "index.html needs an element for item.shown")
                self.assertIn("it.shown", html, "show() must fill it from item.shown")
            finally:
                sa.shutdown()


if __name__ == "__main__":
    unittest.main(verbosity=2)
