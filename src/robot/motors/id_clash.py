# Read-only: check if two servos share an ID (replies collide intermittently).
import collections
import sys

import scservo_sdk as scs

ph = scs.PortHandler(sys.argv[1])
pk = scs.PacketHandler(0)
assert ph.openPort()
ph.setBaudRate(1_000_000)
for sid in (1, 2, 4):
    res_count = collections.Counter()
    pos = collections.Counter()
    for _ in range(60):
        v, res, err = pk.read2ByteTxRx(ph, sid, 56)  # Present_Position
        res_count[pk.getTxRxResult(res)] += 1
        if res == scs.COMM_SUCCESS:
            pos[v // 20 * 20] += 1
    print(f"id {sid}: results={dict(res_count)} positions~={dict(pos)}")
ph.closePort()
