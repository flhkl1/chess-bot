"""Unit tests for the percep-data tools: Roboflow class mapping (refuses corrupted class files), the alternation board check, and the fold scripts (review2 per mode, quad, label_history).
Run: python -m pytest src/pieces/percep_data/test_percep_data_tools.py   (about 3 s)"""
import json, subprocess, sys, tempfile, unittest
from pathlib import Path
import cv2, numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from board_check import alternation_snr
from physical_check import is_physical
from rf_loader import cls_map, parse
NAMES12 = ['black_bishop', 'black_king', 'black_knight', 'black_pawn', 'black_queen', 'black_rook', 'white_bishop', 'white_king', 'white_knight', 'white_pawn', 'white_queen', 'white_rook']


def run(script, *args):
    r = subprocess.run([sys.executable, str(HERE / script), *map(str, args)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout


class TestClassMap(unittest.TestCase):
    def test_parse_common_spellings(self):
        for n, want in (('white-king', 6), ('Black_Pawn', 7), ('w-rook', 4), ('Black Rook', 10), ('wking', 6), ('bpawn', 7), ('white_queen', 5), ('black knight', 8)):
            self.assertEqual(parse(n), want, n)

    def test_unmappable_names_give_none(self):
        for n in ('10', 'chess-pieces', '- annotate- and create datasets', 'bishop', 'BK'):
            self.assertIsNone(parse(n), n)

    def test_cls_map_needs_all_twelve(self):
        self.assertIsNotNone(cls_map([dict(id=i, name=n) for i, n in enumerate(NAMES12)]))
        self.assertIsNone(cls_map([dict(id=i, name=n) for i, n in enumerate(NAMES12[:11])]), 'eleven classes must be refused')
        self.assertIsNone(cls_map([dict(id=i, name=f'This dataset was exported via roboflow.com {i}') for i in range(12)]), 'README text as class names must be refused')


class TestBoardCheck(unittest.TestCase):
    def test_checkerboard_vs_flat_vs_lines(self):
        board = np.kron(np.indices((8, 8)).sum(0) % 2, np.ones((32, 32))).astype(np.uint8) * 180 + 40
        board = cv2.cvtColor(board + np.random.default_rng(0).integers(0, 6, board.shape, dtype=np.uint8), cv2.COLOR_GRAY2BGR)
        corners = [[0, 0], [255, 0], [255, 255], [0, 255]]
        self.assertGreater(alternation_snr(board, corners), 5)
        flat = np.full((256, 256, 3), 120, np.uint8); self.assertLess(alternation_snr(flat, corners), 1.0)
        lines = flat.copy()
        for k in range(0, 256, 32): lines[k:k + 2] = 30; lines[:, k:k + 2] = 30
        self.assertLess(alternation_snr(lines, corners), 1.0, 'a ruled grid without alternating squares is not a chess board')


class TestRfClassMap(unittest.TestCase):
    def test_abbreviations_and_refusals(self):
        import rf_loader as L
        m = L.cls_map([dict(id=i, name=n) for i, n in enumerate(['BB', 'BK', 'BKN', 'BP', 'BQ', 'BR', 'WB', 'WK', 'WKN', 'WP', 'WQ', 'WR'])])
        self.assertEqual(sorted(m.values()), list(range(1, 13)))
        names = ['WP', 'WKN', 'WB', 'WR', 'WQ', 'WK', 'BP', 'BKN', 'BB', 'BR', 'BQ', 'BK']
        self.assertEqual([m2 for m2 in (L.cls_map([dict(id=i, name=n) for i, n in enumerate(names)])[i] for i in range(12))], list(range(1, 13)))
        self.assertIsNone(L.parse('BK'), 'a lone abbreviation stays unmappable')
        self.assertIsNone(L.cls_map([dict(id=i, name=str(i)) for i in range(12)]), 'bare numbers must be refused, not guessed')
        self.assertIsNone(L.cls_map([dict(id=i, name=n) for i, n in enumerate(['BB', 'BK', 'BKN', 'BP', 'BQ', 'BR', 'WB', 'WK', 'WKN', 'WP', 'WQ'])]), '11 classes refused')


class TestPhysical(unittest.TestCase):
    def test_digital_vs_textured_board(self):
        corners = [[0, 0], [255, 0], [255, 255], [0, 255]]
        base = (np.indices((8, 8)).sum(0) % 2)
        digital = cv2.cvtColor(np.kron(base, np.ones((32, 32))).astype(np.uint8) * 150 + 60, cv2.COLOR_GRAY2BGR)
        self.assertFalse(is_physical(digital, corners), 'identical squares = screen capture')
        rng = np.random.default_rng(1); shade = np.kron(rng.integers(-14, 14, (8, 8)), np.ones((32, 32)))
        textured = np.clip(np.kron(base, np.ones((32, 32))) * 150 + 60 + shade + rng.normal(0, 3, (256, 256)), 0, 255).astype(np.uint8)
        self.assertTrue(is_physical(cv2.cvtColor(textured, cv2.COLOR_GRAY2BGR), corners), 'square-to-square shading = physical board')
        low = cv2.cvtColor(np.kron(base, np.ones((32, 32))).astype(np.uint8) * 8 + 100, cv2.COLOR_GRAY2BGR); self.assertFalse(is_physical(low, corners), 'very low contrast grey theme')


class TestFolds(unittest.TestCase):
    def test_fold_review2_counts_by_mode(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d); mf = d / 'm.jsonl'; mf.write_text(json.dumps(dict(path='images/cc_photos/commons_a.jpg', labels=[1] * 64)) + '\n')
            q = [dict(qid=f'r2_{i}', manifest_file=str(mf), manifest_path='images/cc_photos/commons_a.jpg', sq=i, final_label=1, reader=2) for i in range(3)]
            (d / 'q.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in q))
            (d / 'a.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in [dict(qid='r2_0', answer=1), dict(qid='r2_1', answer=2), dict(qid='r2_2', answer='cant')]))
            (d / 'm_modes.jsonl').write_text(''.join(json.dumps(dict(board='commons_a.jpg', sq=i, mode=m)) + '\n' for i, m in enumerate(['other_type', 'pawn_to_bishop', 'qkb_mixup'])))
            out = run('fold_review2.py', d / 'q.jsonl', d / 'a.jsonl', '--modes', d / 'm_modes.jsonl', '--apply')
            self.assertIn("'kept_final': 1", out); self.assertIn("'to_reader': 1", out); self.assertIn("'cant': 1", out)
            self.assertIn('mode pawn_to_bishop {\'to_reader\': 1}', out)
            row = json.loads(mf.read_text()); self.assertEqual(row['labels'][1], 2, 'the new answer wins'); self.assertEqual(row['labels'][2], -1, "can't tell hides the square")
            self.assertEqual([e['outcome'] for e in row['label_history']], ['kept_final', 'to_reader', 'cant'])

    def test_fold_quad_keeps_cant_hidden_and_history(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d); mf = d / 'm.jsonl'; mf.write_text(json.dumps(dict(path='images/x.jpg', labels=[3] * 64, hidden=0, label_history=[])) + '\n')
            q = [dict(qid=f'qv_{i}', manifest_file=str(mf), manifest_path='images/x.jpg', sq=i, first_label=1, second=2, third=1, model_guess=2) for i in range(2)]
            (d / 'q.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in q))
            (d / 'a.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in [dict(qid='qv_0', answer=1), dict(qid='qv_1', answer='cant')]))
            out = run('fold_quad.py', d / 'q.jsonl', d / 'a.jsonl', '--apply')
            self.assertIn("'same_as_1st': 1", out)
            row = json.loads(mf.read_text()); self.assertEqual((row['labels'][0], row['labels'][1], row['hidden']), (1, -1, 1))
            self.assertTrue(row['label_history'][1]['unresolved'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
