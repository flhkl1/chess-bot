# SO-101 motor bus tools

Scripts used to bring up the two arms on 2026-11-09. The story behind each one is in `docs/LOG.md`.
They need lerobot / `scservo_sdk`, e.g. the lelab env: `~/.local/share/uv/tools/lelab/bin/python`.
Close LeLab's calibration (or anything else using the port) first: only one program can hold the port.

| Script | Writes to motors? | Use |
|---|---|---|
| `bus_health.py <port>` | no | which IDs answer, N/N reliability, supply voltage. First thing to run |
| `lerobot_handshake.py <port>` | no | lerobot's own pre-calibration check, N times in a row |
| `ping_quality.py <port> --ids ...` | no | raw byte-exact ping counts: tells noise from ID collisions from silence |
| `scan_bus.py <port>` | no | quick scan of IDs 0-20 at three baud rates |
| `id_clash.py <port>` | no | Present_Position spread on IDs 1, 2, 4: a shared ID shows two clusters |
| `setup_remaining_v1.py` | yes (ID, baud) | lerobot `setup_motor` for two joints. Fails on a noisy line |
| `setup_remaining_v2.py` | yes (ID, baud) | same with known start ID/baud + retries. Use this one |
| `fix_wrist_flex.py` | yes (ID) | moves wrist_flex from ID 6 to 4, with the gripper unplugged |
| `swap_ids.py <port> A B` | yes (ID) | swaps two motors' IDs through a temporary ID |

The port paths written into the scripts are the follower's. The leader is
`/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00`.
