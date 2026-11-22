"""Read-only line-quality test: raw ping packets, counting byte-exact replies.

A clean reply to a ping of ID n is `ff ff n 02 00 checksum`. Prints how many of --n came back exact
and the most common wrong replies:
  - empty ('')             -> no reply: motor unpowered, unplugged, or wrong ID
  - flipped bits           -> noisy line: bad 3-pin cable / socket (2026-11-09: 21/100 with the old
                              shoulder cable, 70/100 after swapping it, 100% once fully seated)
  - garbage + some exact   -> two motors share the ID and reply on top of each other
Writes nothing, moves nothing.

  python src/robot/motors/ping_quality.py /dev/ttyACM1 --ids 5 6 --n 30
"""

import argparse
import time
from collections import Counter

import serial

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--ids", type=int, nargs="+", default=[1])
ap.add_argument("--n", type=int, default=100)
a = ap.parse_args()

s = serial.Serial(a.port, 1_000_000, timeout=0.1)
for i in a.ids:
    expected = bytes([0xFF, 0xFF, i, 2, 0, (~(i + 2)) & 0xFF])
    ok, bad = 0, Counter()
    for _ in range(a.n):
        pkt = [0xFF, 0xFF, i, 2, 1]
        pkt.append((~sum(pkt[2:])) & 0xFF)
        s.reset_input_buffer()
        s.write(bytes(pkt))
        time.sleep(0.02)
        r = s.read(64)
        if r == expected:
            ok += 1
        else:
            bad[r.hex(" ")] += 1
    print(f"id {i}: {ok}/{a.n} exact; most common wrong replies: {bad.most_common(5)}")
s.close()
