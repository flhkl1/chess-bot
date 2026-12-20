"""The table slots a taken piece has been put on, kept on disk so that no drop ever lands on a piece an earlier drop left there
(2026-12-18). Until now the next free slot was a counter in the twin (World.tray_next) that every relaunch reset to the first slot,
so the first capture of each launch went onto the first piece of an earlier one; a slot the arm cannot reach was also counted as used
for good, so the next piece could land on the slot after the piece that had skipped it.

ledger file (CL_TRAY_LEDGER, default ~/Desktop/chess/run_logs/tray_ledger.json):
    {"version": 1, "slots": {"2": {"piece": "p", "game": "game1218a", "time": "2026-12-18T10:41:07"}}, "history": [...]}
A slot in it is never used again. It is emptied only on purpose: CL_TRAY_RESET=1 at launch (the person emptied the box; the old file is
kept next to it as tray_ledger.json.<time>.bak). CL_TRAY_LEDGER=off: the old counter, nothing written.
    python tray_ledger.py show | reset
"""
import json
import os
import sys
import time

DEFAULT = os.path.expanduser("~/Desktop/chess/run_logs/tray_ledger.json")


def enabled():
    return os.environ.get("CL_TRAY_LEDGER", "").strip().lower() != "off"


def path():
    p = os.environ.get("CL_TRAY_LEDGER", "").strip()
    return os.path.expanduser(p) if p and p.lower() != "off" else DEFAULT


def path_for_run(dry, out):
    """A dry (twin) run never writes the real box's ledger: without CL_TRAY_LEDGER it keeps its own in its out folder (a twin capture
    written to the real ledger would hold a slot no piece stands on)."""
    if dry and not os.environ.get("CL_TRAY_LEDGER", "").strip():
        return os.path.join(os.path.abspath(out or "."), "tray_ledger_dry.json")
    return path()


def should_reset(n_pieces_on_board, ledger_slots, keep_env=None):
    """Launch rule (2026-12-20): with all 32 pieces on the board nothing has been taken, so the box is empty and a ledger that still
    holds slots is stale. True: reset it. CL_TRAY_KEEP=1 (keep_env == "1") keeps the ledger as it is."""
    if keep_env is None:
        keep_env = os.environ.get("CL_TRAY_KEEP")
    return bool(ledger_slots) and n_pieces_on_board == 32 and keep_env != "1"


class Ledger:
    def __init__(self, file=None, game="?", reset=None):
        self.file, self.game = file or path(), game
        self.slots = {}                      # int slot -> dict(piece, game, time)
        self.history = []
        if reset is None:
            reset = os.environ.get("CL_TRAY_RESET", "") == "1"
        self.load()
        if reset and (self.slots or os.path.exists(self.file)):
            self.reset()

    def load(self):
        try:
            d = json.load(open(self.file))
        except FileNotFoundError:
            return
        except (ValueError, OSError) as ex:      # a damaged file is never silently emptied: set aside, the box is then taken as empty
            bad = f"{self.file}.damaged.{time.strftime('%Y%m%d_%H%M%S')}"
            os.replace(self.file, bad)
            print(f"tray ledger {self.file} unreadable ({ex}); kept as {bad}", file=sys.stderr)
            return
        self.slots = {int(k): v for k, v in d.get("slots", {}).items()}
        self.history = list(d.get("history", []))

    def save(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.file)), exist_ok=True)
        tmp = f"{self.file}.tmp{os.getpid()}"
        with open(tmp, "w") as f:
            json.dump(dict(version=1, slots={str(k): v for k, v in sorted(self.slots.items())}, history=self.history[-200:]), f, indent=1)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.file)

    def reset(self):
        """The box was emptied on purpose: the old file is kept, the ledger starts empty."""
        if os.path.exists(self.file):
            os.replace(self.file, f"{self.file}.{time.strftime('%Y%m%d_%H%M%S')}.bak")
        self.slots, self.history = {}, []
        self.save()

    def occupied(self):
        return set(self.slots)

    def taken_map(self):
        """{slot: (white, 'P'|'N'|...)} for the twin: upper case = a white piece."""
        return {k: (v["piece"].isupper(), v["piece"].upper()) for k, v in self.slots.items()}

    def next_free(self, n_slots, first=0, ok=lambda idx: True):
        """The first slot in [first, n_slots) that holds no piece and for which ok(idx) (reachable for this piece); None: none left."""
        for idx in range(first, n_slots):
            if idx not in self.slots and ok(idx):
                return idx
        return None

    def add(self, idx, piece, game=None):
        """A piece was put on slot idx. Writes at once. A slot that already holds one is a bug: refused loudly, nothing overwritten."""
        if idx in self.slots:
            raise ValueError(f"table slot {idx} already holds {self.slots[idx]['piece']} (game {self.slots[idx]['game']}): a drop there would land on it")
        self.slots[idx] = dict(piece=piece, game=game or self.game, time=time.strftime("%Y-%m-%dT%H:%M:%S"))
        self.history.append(dict(op="add", slot=idx, **self.slots[idx]))
        self.save()

    def release(self, idx):
        """The person put the piece back on the board (a taken move undone): its slot is free again."""
        if idx in self.slots:
            self.history.append(dict(op="release", slot=idx, piece=self.slots[idx]["piece"], game=self.game, time=time.strftime("%Y-%m-%dT%H:%M:%S")))
            del self.slots[idx]
            self.save()


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "show"
    L = Ledger(reset=False)
    if cmd == "reset":
        L.reset()
    print(L.file, {k: f"{v['piece']} ({v['game']})" for k, v in sorted(L.slots.items())})
