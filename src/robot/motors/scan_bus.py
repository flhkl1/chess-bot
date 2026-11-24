# Read-only scan: ping servo IDs on a Feetech bus. Writes nothing, moves nothing.
import sys

import scservo_sdk as scs

port = sys.argv[1]
ph = scs.PortHandler(port)
pk = scs.PacketHandler(0)
assert ph.openPort(), "cannot open port"
for baud in (1_000_000, 500_000, 115_200):
    ph.setBaudRate(baud)
    found = {}
    for i in range(0, 21):
        model, res, err = pk.ping(ph, i)
        if res == scs.COMM_SUCCESS:
            found[i] = model
        elif res != scs.COMM_RX_TIMEOUT:
            found[i] = f"garbled({pk.getTxRxResult(res)})"
    print(baud, found)
ph.closePort()
