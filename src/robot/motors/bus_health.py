"""Read-only health check of a Feetech bus: which IDs answer, how reliably, and at what supply voltage.

Pings IDs 0..--max-id at 1 Mbaud, --tries times each, and reads Present_Voltage (addr 62, 0.1 V units)
from every ID that answered. A healthy SO-101 arm shows IDs 1-6 at tries/tries.
Writes nothing, moves nothing.

  python src/robot/motors/bus_health.py /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00
"""

import argparse

import scservo_sdk as scs

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--tries", type=int, default=20)
ap.add_argument("--max-id", type=int, default=10)
a = ap.parse_args()

ph = scs.PortHandler(a.port)
pk = scs.PacketHandler(0)
assert ph.openPort(), f"cannot open {a.port}"
ph.setBaudRate(1_000_000)
for i in range(0, a.max_id + 1):
    ok, err = 0, ""
    for _ in range(a.tries):
        _, res, e = pk.ping(ph, i)
        if res == scs.COMM_SUCCESS:
            ok += 1
            err = pk.getRxPacketError(e)
    if ok:
        v, res, _ = pk.read1ByteTxRx(ph, i, 62)
        volts = v / 10 if res == scs.COMM_SUCCESS else "?"
        print(f"id {i}: {ok}/{a.tries} voltage {volts} V {err}")
ph.closePort()
