# Lab notebook

Everything done on the project's hardware and machines, in order, at full detail, so it can be
distilled into the write-up later. `RESULTS.md` keeps the measured experiment numbers; this file
keeps *how we got there*: every install, error, diagnosis, dead end and fix.

**Rules for new entries**
- Append at the bottom, under a dated heading. Times are local (Pacific) when known.
- For each step: what we tried, the exact command, what it printed (trimmed to what matters),
  what we concluded and why, and what changed on the machine or the robot.
- Record failures and dead ends too, with the reason they failed.
- If something is reconstructed later rather than written at the time, say so.
- Scripts that touched the robot are kept in `src/robot/motors/` and referenced by name.

---

## Inventory (as of 2026-11-09)

### Desktop PC (`jack-MS-7D75`)
| Part | Detail |
|---|---|
| OS | Ubuntu 24.04 (noble), kernel 7.0.0-38-generic |
| GPU | AMD Radeon RX 6800 / 6800 XT (Navi 21, PCI `1002:73BF`, ROCm arch `gfx1030`), 16 GiB VRAM, `amdgpu` driver. Plus the CPU's integrated Raphael GPU (`1002:164E`). **No NVIDIA GPU.** |
| RAM / disk | 14 GiB RAM; 393 GB disk, ~219 GB free on 2026-11-09 |
| User groups added for the robot | `dialout` (2026-10-25, serial ports), `render` + `video` (2026-11-09, GPU compute) |

### Robot hardware
| Part | Detail |
|---|---|
| Arms | SO-101 leader + SO-101 follower, 6 × Feetech STS3215 each (model number 777) |
| Leader motors | 7.4 V version. Supply: 5 V (reads 5.4-5.6 V at the motors) |
| Follower motors | 12 V version. Supply: 12 V (reads 12.2-12.4 V at the motors) |
| Controller boards | 2 × QinHeng CH343 USB-serial (USB ID `1a86:55d3`), one per arm |
| Leader board | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90151704-if00` (usually `/dev/ttyACM0`) |
| Follower board | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00` (usually `/dev/ttyACM1`) |
| Cameras | Logitech HD Pro Webcam C920 (`/dev/video0`; `video1` is its metadata node). "Global Shutter Camera" (`/dev/video2`; `video3` is its metadata node), connected 2026-11-09 |

Motor ID map (SO-101 standard, what lerobot expects): 1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex,
4 wrist_flex, 5 wrist_roll, 6 gripper. All at 1,000,000 baud.

Always address the boards by their `/dev/serial/by-id/...` path. `ttyACM0`/`ttyACM1` can swap when
boards are replugged.

### Software on the PC
| What | Where | Version / note |
|---|---|---|
| uv | `~/.local/bin/uv` (from astral.sh installer) | 0.13.5. A snap `astral-uv` 0.12.21 is also installed but shadowed (it comes later in PATH) |
| git, build-essential, python3-dev | apt | needed to build lerobot's dependencies |
| LeLab (HF's web UI for LeRobot) | `uv tool install`, env at `~/.local/share/uv/tools/lelab` | lelab 0.1.0, lerobot 0.6.0, torch 2.11.0+cu128 (CUDA build, so CPU-only on this PC) |
| hf CLI | `~/.local/bin/hf` (installed alongside lelab) | huggingface_hub 1.33.0 |
| chess-bot ROCm env | `chess-bot/.venv-rocm` | Python 3.12, torch 2.10.0+rocm7.0 (HIP 7.0.51831), lerobot 0.6.1, mujoco 3.12.0, torchcodec 0.10.0 |

---

## 2026-10-25: Installing LeLab

Goal: get Hugging Face's LeLab (browser UI for calibrating, recording, training and running SO-101s).

1. `sudo snap install astral-uv --classic` → uv 0.12.21 (snap). Then also the official installer
   (`curl -LsSf https://astral.sh/uv/install.sh | sh`) → uv 0.13.5 in `~/.local/bin`, which comes
   first in PATH. Both are still installed; the snap copy is unused (`sudo snap remove astral-uv` if
   it ever confuses anything).
2. `uv tool install --with-executables-from huggingface_hub git+https://github.com/huggingface/leLab.git`
   - **Failure 1:** `Git executable not found`. lelab depends on lerobot from git (`v0.6.0`).
     Fix: `sudo apt install -y git` (git 2.43.0).
   - **Failure 2:** building `evdev==2.0.0` failed: `No such file or directory: 'x86_64-linux-gnu-gcc'`.
     Dependency chain: lelab → `lerobot[core-scripts]` → `pynput` → `evdev`, which compiles a C
     extension. There was no C compiler and no Python headers (`/usr/include/python3.12/Python.h`
     missing; `python3-dev` not installed).
     Fix: `sudo apt install -y build-essential python3-dev`.
   - Third try succeeded: 145 packages resolved, including torch 2.11.0+cu128. Installed executables:
     `lelab`, `hf`, `huggingface-cli`, `tiny-agents`.
3. `lelab` serves the UI at http://localhost:8000 (uvicorn on 127.0.0.1:8000) and opens the browser.
   On start it logs `HF auth check: not authenticated` (no Hugging Face login yet; only needed for
   Hub uploads / cloud jobs).

## 2026-10-25: First calibration attempts (leader on `/dev/ttyACM0`)

### Problem 1: serial-port permission
- Calibration failed with `PermissionError: [Errno 13] Permission denied: '/dev/ttyACM0'`
  (lerobot wraps it as `ConnectionError: Could not connect on port '/dev/ttyACM0'`).
- `/dev/ttyACM0` and `/dev/ttyACM1` are `crw-rw---- root dialout`; the user was not in `dialout`.
  `lsusb` showed both boards (`1a86:55d3 QinHeng Electronics USB Single Serial`) and the C920.
- Fix: `sudo usermod -aG dialout jack`. Group changes only apply to new logins, so lelab was restarted
  as `sg dialout -c ~/.local/bin/lelab`; checked in `/proc/<pid>/status` that the python process had
  group 20 (dialout). After a later re-login, plain `lelab` works.

### Problem 2: "Missing motor IDs 1-6", nothing on the bus
- Next calibration error: `FeetechMotorsBus motor check failed ... Found: {}`; on disconnect,
  `Failed to write 'Torque_Enable' on id_=1 ... Incorrect status packet!`.
- A read-only ping scan of IDs 0-20 at 1 M / 500 k / 115.2 k baud on both ports (first version of
  `src/robot/motors/scan_bus.py`) found **nothing** on either arm.
- lerobot's `broadcast_ping` on `/dev/ttyACM0` then reported
  `{1: '[RxPacketError] Input voltage error!'}`: one motor was answering, but flagging its supply
  voltage as out of range. Reading its registers mostly returned `Incorrect status packet`; the model
  number read once as 777 (STS3215).
- **Cause found by the user: the supplies were swapped. The leader (7.4 V motors) was on the 12 V
  supply** and the follower on the 5 V one. The STS3215's over-voltage protection explains the voltage
  error flag (with the flag set, the motor won't enable torque, so the motors weren't driven).
- After swapping the supplies back, every leader motor still answered as ID 1, and always garbled:
  pings of ID 1 gave `Incorrect status packet` 5/5 on both ports, IDs 2-6 gave `no status packet`.
  Conclusion: **all six motors on each arm were still on the factory ID (1)** and replied on top of
  each other. They needed `lerobot-setup-motors` (one motor at a time, starting from the gripper).
- 12 V exposure on the leader: worried about damage. Evidence it was fine: the motor kept answering
  with a proper error packet under 12 V, and on 2026-11-09 all six leader motors answered cleanly
  with no error flags at 5.4-5.6 V (see below). So no damage was detected.

### Not captured: what happened between 2026-10-25 evening and 2026-11-09 afternoon
*Reconstructed from files on disk, not written at the time.* The calibration directory has
`robots/so_follower/Leader.json` (2026-10-25 21:19) and `teleoperators/so_leader/Leader.json`
(2026-10-25 21:17): **both arms were set up and calibrated that evening** under a LeLab robot named
"Leader" (which used `Leader.json` for *both* arms). The follower's Oct 25 file has elbow_flex /
wrist_flex homing offsets of +1097 / −1945, opposite in sign to the 2026-11-09 calibration
(−1155 / +1962). This is consistent with the elbow/wrist IDs having been swapped since October
(fixed 2026-11-09, below).

---

## 2026-11-09: Follower motor setup, wiring and ID problems

Times come from file mtimes and udev timestamps where noted.

### 17:42: ID clash checks (results not recorded)
Scripts `scan_bus.py` and `id_clash.py` (both in `src/robot/motors/`) were written and run at 17:42
to check for motors sharing an ID on the follower (`id_clash.py` reads Present_Position 60× from
IDs 1, 2 and 4; a shared ID shows up as intermittent errors and two clusters of positions). Their
outputs were not saved. The follow-up at 18:10 re-ran motor setup for only shoulder_lift and
shoulder_pan, so the clash was on those joints. The previous follower calibration was moved aside
as `Follower.json.old-20261109`.

### 18:10: `setup_remaining_v1.py` fails: "Motor 'shoulder_lift' was not found"
- `src/robot/motors/setup_remaining_v1.py` calls lerobot's `bus.setup_motor()` for shoulder_lift
  then shoulder_pan, with only that motor connected to the board.
- Error: `RuntimeError: Motor 'shoulder_lift' (model 'sts3215') was not found. Make sure it is connected.`
- Ruled out: permissions (user in dialout), another process holding the port (`fuser` empty),
  wrong board (the by-id link resolves to ttyACM1).
- Broadcast ping at every lerobot baud (1M, 500k, 250k, 128k, 115.2k, 57.6k, 38.4k, 19.2k) → `None`.
  Direct ping of ID 1 → `Incorrect status packet`.
- Raw bytes (`ping_quality.py` logic): pings of ID 1 sometimes returned the exact reply
  `ff ff 01 02 00 fc`, and sometimes junk (`21 22 20`, `41 21 fe`).
- 100 pings: **21/100 exact**. Wrong replies were bit flips, not silence: `ff 60 30 fe` ×25,
  `21 22 20` ×12, `41 a1 fd` ×11, `ff ff 01 02 80 fe` ×4 (one flipped bit vs `...00 fc`).
- Diagnosis: one healthy motor at ID 1, but a **noisy data line**: the 3-pin cable or socket between
  the board and the motor. A leader-port comparison at the same moment gave 0/30 on every ID (the
  leader's supply was off, see 18:3x), so it couldn't serve as a reference.

### New cable: 21% → 70% clean, but lerobot's search still fails
- The user swapped the board→shoulder_lift cable. Re-test: **70/100 exact** on ID 1, and the 30
  failures were empty replies (no corrupted bytes). ID 2: 0/100 (expected, the motor was still ID 1).
- `setup_motor()` still failed. Reading `lerobot/motors/motors_bus.py::setup_motor` and
  `feetech.py::_find_single_motor_p0`: when no starting baud/ID is given, lerobot finds the motor with
  **one broadcast ping per baud rate**, and a single missed reply means "not found".
- `setup_motor(motor, initial_baudrate=..., initial_id=...)` skips that search. A new STS3215 is
  always ID 1 at 1 Mbaud, so `src/robot/motors/setup_remaining_v2.py` passes those values, checks
  with up to 20 unicast pings that the motor is there, retries the write up to 10×, and confirms the
  new ID answers before moving on (it skips a motor that already has its target ID).
- Result: `'shoulder_lift' motor id set to 2`, `'shoulder_pan' motor id set to 1`.

### ~18:30: Calibration fails on both arms
LeLab's `/calibration-status` endpoint (`curl localhost:8000/calibration-status`) returns the last
error, which was useful because LeLab's own terminal wasn't readable from here.
- **Leader:** `Missing motor IDs 1-6`, found `{}`. Scan at 1M/500k/115.2k: nothing at all.
  **Cause: the leader's power supply wasn't delivering** (the user found and fixed it). The USB side
  of the board is powered separately over USB, which is why the port still showed up.
  After the fix, all six leader motors answered at 5.4-5.6 V with no errors, which also answers the
  12 V damage question.
- **Follower:** found {1, 2, 3, 5}, missing 4 and 6. A unicast scan of every ID 0-252 at 1M/500k/115.2k
  found only [1, 2, 3, 5]. Motor 5 (after 4 in the chain) answering showed the bus passes through
  motor 4's connectors.

### LeLab robots
The user created a LeLab robot "d" (leader `/dev/ttyACM0`, follower added later as `/dev/ttyACM1`),
then later one called "New". Leader calibration as "d" succeeded at 18:37 (`so_leader/d.json`).

### 18:37-18:50: Follower gripper "flaky", actually an ID collision
- Follower scan, 20 pings per ID: IDs 1, 2, 3, 5 at 20/20 (12.2-12.4 V, so the 12 V supply suits these
  12 V motors and none report voltage errors); **ID 4 0/20, ID 6 2/20**.
- First guess: a loose gripper cable. The user replugged the USB (udev shows ttyACM1 re-created at
  18:37) and then the wrist_roll→gripper cable. No change (ID 6: 1/20).
- Raw replies over 30 pings: ID 5 → `ff ff 05 02 00 f8` 30/30. ID 6 → `ff 87 83 80` ×11, exact
  `ff ff 06 02 00 f7` ×8, `b4 01 ff` ×6, others ×2.
- Diagnosis: **garbage mixed with exact replies = two motors answering the same ID**. With ID 4 never
  answering, wrist_flex had been given ID 6 (the gripper's) during an earlier setup. The 2/20 "clean"
  rate was the odd ping where the two replies didn't overlap.
- Fix: `src/robot/motors/fix_wrist_flex.py`. With the wrist_roll→gripper cable unplugged, the only
  ID-6 motor is wrist_flex. The script requires ID 6 at ≥ 18/20 clean (only one motor) and ID 4 silent
  before writing, calls `setup_motor("wrist_flex", initial_baudrate=1_000_000, initial_id=6)`, then
  confirms:
  ```
  ID 4: 0/20 clean, ID 6: 20/20 clean
  After: ID 4: 20/20 clean, ID 6: 0/20 clean
  wrist_flex is now ID 4. Plug the gripper back in.
  ```
- After plugging the gripper back in: **IDs 1-6 all 20/20, 12.3-12.4 V.**
- The first follower calibration as "d" was saved at 18:58 (`so_follower/d.json`).

### ~19:00: elbow_flex and wrist_flex reversed
- During the follower calibration the user saw elbow_flex and wrist_flex moving the other's joint, and
  stopped it. LeLab's status showed `"message": "Calibration stopped"` with recorded ranges.
- Fix: `src/robot/motors/swap_ids.py <follower> 3 4` swaps through temporary ID 10. Disabling torque also
  unlocks the EEPROM (lerobot's `_disable_torque` writes Torque_Enable=0, Lock=0); the ID register is
  at address 5. Output:
  ```
  moved 3 -> 10
  moved 4 -> 3
  moved 10 -> 4
  {1: '10/10', 2: '10/10', 3: '10/10', 4: '10/10', 5: '10/10', 6: '10/10'}
  ```
- Any follower calibration made before this swap (`d.json`, Oct 25 `Leader.json`) has elbow/wrist
  offsets on the wrong motors. Use `New.json`.

### ~19:00-19:10: Leader "failing" again: intermittent power
- LeLab: leader `Missing motor IDs 1-6`, found `{}` (leader board re-enumerated at 19:00).
- A scan right after showed **all six leader motors 5/5 clean**. Then lerobot's exact handshake
  (`lerobot_handshake.py`) failed 5/5, and repeating the plain scan seconds later also found nothing.
  Since the same code worked and then didn't, the motors were losing power intermittently.
- The user fixed the PSU connection. Stability test: all six answered in each of 10 rounds over ~5 s,
  5.4-5.6 V, no error flags; lerobot handshake **3/3 OK**.

### Calibration files on disk at the end of 2026-11-09
`~/.cache/huggingface/lerobot/calibration/` (`homing_offset`, `range_min-range_max` in raw ticks, 0-4095):

| File | saved | Valid? |
|---|---|---|
| `teleoperators/so_leader/New.json` | 19:08 | **current leader** |
| `robots/so_follower/New.json` | 19:12 | **current follower** (after the 3⇄4 swap) |
| `teleoperators/so_leader/d.json` | 18:37 | leader, OK but older |
| `robots/so_follower/d.json` | 18:58 | follower, made before the ID swap; don't use |
| `*/Leader.json` | 2026-10-25 | old; the follower one has elbow/wrist reversed |
| `robots/so_follower/Follower.json.old-20261109` | moved aside 2026-11-09 | old |

Current values (`New.json`):

| Joint | Leader offset / range | Follower offset / range |
|---|---|---|
| shoulder_pan (1) | 1852 / 958-3392 | −1851 / 741-3412 |
| shoulder_lift (2) | −1714 / 819-3166 | −1962 / 824-3144 |
| elbow_flex (3) | −1883 / 901-3097 | −1155 / 808-3006 |
| wrist_flex (4) | 1842 / 901-3193 | 1962 / 971-3261 |
| wrist_roll (5) | 1051 / 140-3962 | 873 / 214-4052 |
| gripper (6) | −1456 / 1320-2503 | 1388 / 1274-2732 |

### Hardware lessons (for the write-up)
1. **Every SO-101 failure today looked like the same software error** (`Missing motor IDs`), but had
   five different physical causes: wrong-voltage supply, factory-default IDs, a noisy cable, a
   duplicated ID, and an unpowered or intermittent supply. The raw bytes tell them apart:
   | Raw reply pattern | Cause |
   |---|---|
   | error flag `Input voltage error` | supply voltage wrong for the motor version |
   | silence on every ID, port present | motor supply off (the USB side is powered separately) |
   | only ID 1 answers, always garbled | all motors still at factory ID 1 |
   | one ID: mostly bit-flipped, some exact | noisy 3-pin cable / socket |
   | one ID: garbage + some exact, another ID silent | two motors share an ID |
   | works, then silence seconds later | intermittent supply |
2. lerobot's motor search and handshake don't retry, so one dropped reply fails them. Passing the
   known baud and ID to `setup_motor()` with retries made setup work on a marginal line.
3. The two motor versions look identical and report the same model number (777). The only on-bus
   difference seen: the 7.4 V motors flag `Input voltage error` at 12 V; the 12 V motors don't.
4. Always use `/dev/serial/by-id/` paths. `ttyACM*` numbering changes on replug.

---

## 2026-11-09 (evening): chess-bot project setup on the Linux PC

### Repo state
`~/Desktop/chess/chess-bot`, cloned from `github.com/flhkl1/chess-bot` (private), at `ed95e20`. Work from
here on happens on the branch `docs/hardware-log`. The README, PLAN and RESULTS so far were done on the
Mac and in sim. The setup docs (`docs/SETUP.md`) are Mac-only (conda, `mjpython`, MPS).

### Cameras
`/dev/video0` = Logitech C920, `/dev/video2` = Global Shutter Camera (connected this evening). Planned
use: global shutter on the wrist (no motion blur while the arm moves), C920 overhead for board
detection. Not mounted yet.

### Downloads
- `git clone https://github.com/Kripner/vla-chess.git third_party/vla-chess`. HEAD = `0990d84`, the
  commit the project pins (`src/policy/README.md`).
- `hf download Kripi/so101-chess-king-moves-real --repo-type dataset --local-dir data/kripner_king`:
  public, 35 files, 3.31 GB (3.1 GiB on disk), exit 0. LeRobot v3: `so_follower`, 30 fps, 261 episodes;
  features `observation.state` [6], `action` [6], `observation.images.overhead` and `.wrist`
  720×1280×3, `observation.current` [6], `language_persistent`.
- `hf download lerobot/pi05_base` → HF cache, 14.5 GB, public, exit 0.
- ChessReD: not downloaded (not on Hugging Face; only needed to retrain the square classifiers).

### Where π0.5 runs
- **Training on Colab Pro** (the user has it). `src/policy/train_pi05.ipynb` is already written for a Colab
  A100 (bf16, effective batch 32, top 18 VLM layers, checkpoints to Drive).
- **Live inference has to run on this PC.** Colab can't reach the USB arm, and Kripner's deployment loop
  asks for a 10-action chunk at 15 Hz with real-time chunking (`--rtc-delay 5` ≈ 0.33 s of slack).
  vla-chess has no remote-inference mode. Kripner's README: `--offload` runs π0.5 on a 4 GB GPU with
  weights streamed from host memory.
- Options considered: (1) ROCm PyTorch on the RX 6800 (chosen first), (2) policy server on Colab plus
  a tunnel (would need new code, and every step pays network latency), (3) CPU (too slow for 15 Hz).

### ROCm setup
1. `/dev/kfd` (GPU compute) is `root:render` and the user wasn't in `render`.
   `sudo usermod -aG render,video jack`. Until the next login, GPU commands run under `sg render -c ...`.
2. Version choice: lerobot 0.6.1 needs `torch>=2.7,<2.12`. ROCm wheels on download.pytorch.org (cp312):
   rocm6.3/6.4 → torch 2.9.x, rocm7.0 → 2.10.0, rocm7.1 → 2.12.1+ (too new). Picked **torch 2.10.0+rocm7.0**.
   The wheel includes the ROCm runtime, so no system ROCm install is needed, only the in-kernel
   `amdgpu` driver.
3. ```
   uv venv -p 3.12 .venv-rocm
   uv pip install -p .venv-rocm/bin/python torch==2.10.0 torchvision --index-url https://download.pytorch.org/whl/rocm7.0
   uv pip install -p .venv-rocm/bin/python -r third_party/vla-chess/requirements.txt
   ```
   uv kept the ROCm torch (its version satisfies lerobot's range) and installed lerobot 0.6.1,
   mujoco 3.12.0 and the rest (94 packages).
4. **torchcodec mismatch:** uv picked torchcodec 0.11.1 (built for torch 2.11). Pinned
   `torchcodec==0.10.*` (0.10.0 matches torch 2.10). It still fails to load (`Could not load
   libtorchcodec`): it needs the system FFmpeg libraries, and only `libavutil58` is installed.
   **To do: `sudo apt install ffmpeg`.** This only affects decoding the dataset videos.
5. GPU check, `sg render -c ".venv-rocm/bin/python ..."`:
   ```
   available True | device AMD Radeon Graphics | arch gfx1030 | VRAM 16.0 GiB
   bf16 matmul 4.7 TFLOPS     (4096×4096, 50 iterations)
   ```
   Harmless warning: `/opt/amdgpu/share/libdrm/amdgpu.ids: No such file or directory` (only affects the
   marketing name). **The GPU computes under ROCm.**
6. Next: time one π0.5 action chunk in bf16 on the GPU (target: well under 0.33 s). This is blocked on the
   PaliGemma tokenizer: π0.5's tokenizer comes from `google/paligemma-3b-pt-224`, which is **gated**
   (manual license acceptance). The user has to accept the license on huggingface.co and run
   `hf auth login`, and will need the same token on Colab.

### Open items
- [ ] Accept the PaliGemma license and run `hf auth login` (user)
- [ ] `sudo apt install ffmpeg` (user)
- [ ] π0.5 inference timing on the RX 6800
- [ ] Mount the cameras (overhead + wrist); run `src/board/detect.py` live on the overhead camera
- [ ] ChArUco intrinsics + table calibration (`src/robot/calib_charuco.py`, `table_calib.py`)

---

## 2026-11-10: not captured here
*Noted 2026-11-11.* Work happened on 2026-11-10 that this log didn't record: the repo moved to branch
`fix/detect-early-exit` (merging `usable-pipeline` and `origin/main`; commits include "log the pi0.5 run
and the stage-mark check on real demos" and "add ChessReD classifier weights"), and these files
appeared: `results/live_board_labelled.jpg` (22:54) and `src/policy/train_pi05_part2.ipynb` (23:25).
Add the details here if they aren't already in RESULTS.md or the commit messages.

## 2026-11-11: Launching LeLab after a reboot
- The PC was rebooted (kernel now 7.0.0-42-generic). After a fresh login the user's groups include
  `dialout` and `render`, so the `sg dialout` / `sg render` workarounds are no longer needed.
- Both arm boards present: leader `...5B90151704` → `/dev/ttyACM0`, follower `...5B91027328` →
  `/dev/ttyACM1`. Cameras: `/dev/video0-3` (C920 + global shutter, two nodes each).
- Started with plain `cd ~ && lelab` in a terminal tab: server PID 7167, `Uvicorn running on
  http://127.0.0.1:8000`, startup at 17:08:42.

## 2026-11-21: Teleoperation set up in LeLab
- Pre-check with `src/robot/motors/bus_health.py <port> --tries 10` on both boards (LeLab not yet running,
  so the ports were free):
  ```
  leader   (…5B90151704, ttyACM0): ids 1-6 all 10/10, 5.4-5.5 V, no error flags
  follower (…5B91027328, ttyACM1): ids 1-6 all 10/10, 12.2-12.3 V, no error flags
  ```
  So the hardware was unchanged since 2026-11-09: IDs, wiring and supplies all fine.
- Started LeLab (`cd ~ && lelab`). On open it offered an update ("31 commits behind"); chose **Later**
  so the software stays the same as during calibration. The header shows the user logged in to
  Hugging Face as `jackyang03` (so `hf auth login` was done at some point after 2026-11-11).
- LeLab robot configs (`curl localhost:8000/robots`):
  | Robot | Leader | Follower | Calibration | Cameras |
  |---|---|---|---|---|
  | `New` | `/dev/ttyACM0` | `/dev/ttyACM1` | `New.json` (2026-11-09, current) | index 0 "dsf", index 2 "sdf" |
  | `Leader` | by-id leader | by-id follower | `Leader.json` (2026-10-25) | index 0 "1", index 2 "2" |

  `Leader` must not be used: its follower calibration predates the elbow/wrist ID swap (see
  2026-11-09). `New` uses ttyACM paths, which are correct today but could swap after a replug; check
  `ls -l /dev/serial/by-id/` if teleop moves the wrong arm.
- Selected robot `New` in the home page's robot box → status **Ready**, yellow **Teleoperation** button.
  Teleop itself was left for the user to start while watching the arms.

## 2026-11-21: Third camera ("weewr") shows nothing in LeLab: USB 2.0 bandwidth
- Symptom: in LeLab, robot `New`, a third camera added as "weewr" (`camera_index` 4) shows no picture.
- The new camera: "USB2.0_CAM1", Sonix chip (USB `05a3:9230`, `lsusb` calls it "ARC International
  Camera"), plugged in at 10:37 → `/dev/video4` (+ metadata node `video5`),
  `/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0`.
  Formats: MJPG and YUYV at 1920×1080 … 640×480.
- **Camera indexes changed after the reboot**: the global shutter is now `/dev/video0` and the C920 is
  `/dev/video2` (on 2026-11-09 it was the other way round). LeLab's `New` robot has "dsf" = index 2
  (now the C920), "sdf" = index 0 (now the global shutter), "weewr" = index 4. Use `/dev/v4l/by-id/`
  paths when we write our own camera code.
- Diagnosis:
  1. `fuser /dev/video*`: all three cameras were held by PID 3671 = **Firefox** (snap). LeLab's camera
     previews stream through the browser (getUserMedia; the `device_id` in LeLab's config is a browser
     device ID). OpenCV couldn't open any camera while Firefox held them (UVC streams to one program).
     Plain `open()` worked, so permissions were fine (user in `video`).
  2. V4L2 ioctls (QUERYCAP / ENUM_FMT / G_FMT work while another program streams): all three cameras
     were set to **640×480 YUYV (uncompressed)** by the browser.
  3. `lsusb -t`: all three cameras (ports 1-2, 1-3, 1-8), both arm boards, the Bluetooth adapter and
     two USB audio devices are on **Bus 001, a single 480 Mbit/s USB 2.0 controller**.
  4. `journalctl -k`, 10:38:26: `usb 1-8: Not enough bandwidth for new device state` /
     `Not enough bandwidth for altsetting 5`.
- Cause: uncompressed 640×480 YUYV at 30 fps is ~147 Mbit/s per camera, and UVC cameras reserve
  isochronous bandwidth up front. Two cameras fit on the shared USB 2.0 bus; the third couldn't
  reserve its share, so it opened but delivered no frames.
- Fix options: (a) plug the camera into a port on a different USB controller (the PC has separate
  controllers: Bus 002 is USB 3 at 20 Gbit/s, buses 003-007 are other controllers); (b) make the
  cameras stream MJPG (compressed, a small fraction of the bandwidth) instead of YUYV; (c) lower the
  resolution or fps.
- 10:40:45 the user moved the camera: `usb 1-8: USB disconnect`, then at 10:40:47 it reappeared as
  **`usb 1-5.1`**, port 1 of the USB 2.0 hub on Bus 001 port 5 (the hub the keyboard is on). So it's
  **still on the same 480 Mbit/s controller** as the other two cameras and the arms. No new bandwidth
  error at 10:41, but at that moment Firefox was streaming only two cameras (global shutter + this one;
  the C920 was idle), so it would likely recur with all three running.
- Re-plugging renumbered it: now `/dev/video5` (+ `video6`). LeLab's "weewr" config still says
  `camera_index: 4`, which no longer exists. It needs re-selecting in LeLab.
- The USB controllers with nothing on them yet: Bus 002 (USB 3, 20 Gbit/s, a 5 Gbit/s hub on port 5),
  Bus 004 and Bus 006 (10 Gbit/s), and Buses 003, 005 and 007 (USB 2.0 side of other controllers). Any of those
  gives the camera its own bandwidth.

## 2026-11-21 (cont.): repo review, camera feeds, smaller board
- The user swapped the large chessboard for a **smaller board** (square size not yet measured).
- Local clone `~/Desktop/chess/chess-bot` is the only copy on disk. Local branch `fix/detect-early-exit`
  (a52fe51, 2026-11-10) is **428 commits behind `origin/main`** (mostly Andrew Boldi, 2026-11-10…20:
  perception/piece reader (DINOv2), anti-tip/base frame and print kit, slim fingertips, IK branches
  `ik-*`, checklist). `origin/main` was extracted read-only with `git archive origin/main | tar -x`
  into a scratch folder for review, so the working tree (with uncommitted LOG.md, motor scripts)
  wasn't touched. Review of what it adds and of the IK path: see the next entry.
- Camera state at 10:44-10:45 (LeLab log): the user re-added the Sonix camera in LeLab's `New` robot as
  **"hg", `camera_index` 5, `rotation` 90** (replacing "weewr" at index 4). It is still on Bus 001 (the
  shared USB 2.0 controller), so the bandwidth limit can come back with all three cameras streaming.
- All three cameras were held by Firefox (PID 3671, the user's browser with LeLab open), so frames
  couldn't be grabbed from scripts. LeLab's `/camera-feed/{cam_key}` endpoint only streams during an
  active recording (`409 No active recording session` otherwise).
- Found while checking: LeLab's installed `server.py` was **patched locally on 2026-10-25 20:56**
  (backup `server.py.orig` next to it). The patch makes `/available-cameras` list a camera even when
  the browser preview is holding it (falls back to `/sys/class/video4linux/videoN/index == 0`). A LeLab
  update would overwrite this.
- 11:0x: the user closed LeLab in Firefox; all cameras free (`fuser` empty). One frame grabbed from each,
  using the `/dev/v4l/by-id/*-video-index0` links, OpenCV V4L2, **MJPG at 1280×720** (20 warm-up reads).
  All three delivered frames. Saved in `results/smallboard_2026-11-21/`:
  | File | Camera | Device | View |
  |---|---|---|---|
  | `046d_video2.jpg` | Logitech C920 | `/dev/video2` | high oblique view of the whole board from the far side; the follower at bottom right |
  | `Global_video0.jpg` | Global Shutter | `/dev/video0` | **wrist camera** on the follower's gripper, between the fingertips; at rest it faces the ceiling |
  | `Sonix_video5.jpg` | Sonix USB2.0_CAM1 | `/dev/video5` | side view, mounted rotated 90° (LeLab `rotation: 90`); sees the follower, board, leader |
- The new board: a **folding magnetic travel set** (hinge across the middle, between ranks 4 and 5), on a
  grey mat. Rank/file labels are printed on the frame. Test pieces on it: a white king and a white pawn.
  The follower's base sits on a block right at the board's near edge (side view).
- **Board detector on the new board** (`origin/main` `src/board/detect.py::global_detect`, C920 frame,
  lelab env's OpenCV, CPU): found the full 8×8 grid, score 43, 2.65 s. Outer corners (px):
  (555,592) (975,504) (845,158) (488,205). Square ≈ 45-54 px depending on the side (perspective).
  The overlay `c920_detect.jpg` lines up with the squares, even with the gripper cables lying across the
  board. Square size in mm is not known yet: it needs a ruler measurement or the table calibration.

### What `origin/main` + the `ik-*` branches add (review by a read-only subagent, 2026-11-21)
Sources are on `origin/main` unless a branch is named. Nothing here has been run on our hardware.
- **Perception:** a DINOv2 ViT-S piece reader that reads all 64 squares at once (99.1% of squares on held-out video,
  but overhead king recall only 14%); a rules-layer move reader (84% top-1, `src/pieces/rules/`); a wrist-probe
  uncertainty model; a labelling UI; a ~17k-image dataset.
- **Board geometry:** `src/robot/board_geometry.py` (+ `docs/board_geometry.md`) builds `calib/board_model.json`
  (corners, `square_mm`, height, yaw) from two calibrated cameras. `src/board/detect.py` is scale-free.
- **Game:** `src/game/play_chess.py` + `physical.py` (Stockfish). Only king moves are robotic; other steps are
  printed for a person.
- **Hardware:** a "long" follower design (+140/150 mm links, for 57 mm squares), a print kit, anti-tip base
  clamps, slim fingertips. **None built or printed.** Main's README/AGENTS now route teleop and recording through
  `teleop_long.py` / `record_long.py` for the long arm; we have the stock arm.
- **Policy:** `pi05_king_reach_v1` (stock arm, sim) scores **0/4 easy, 0/4 hard** closed-loop in Kripner's sim; the
  long-arm v1 scores 0/30 (`pi05-extended:RESULTS.md`). No checkpoint in the repo is a working starting point.
- **IK, the answer to "can we move pieces with IK now?": PARTLY.**
  - `ik-chess` (unmerged): a full IK chess player in MuJoCo (damped least-squares IK, collision-checked
    pick/place, castling/en passant/promotion). Sim only. Sim first-try success, stock arm on 30 mm squares:
    65% with an oracle, 35% aiming at square centres, 52% with the wrist camera
    (`ik-release:ik_chess/docs/REPORT.md`).
  - `ik-real` (unmerged, last commit d4da652d, 2026-11-17): `ik_chess/real/` (run.py, session.py, safety.py,
    driver.py, touch.py, handeye.py…), a real-arm CLI. **Its own doc says "NOT verified on a real arm, by
    anyone"** (`ik_chess/docs/REAL_ROBOT.md:43-44`); only 63 hardware-free unit tests. It also lacks the later
    planner fixes from `ik-chess`.
  - Defaults to change for us in `calib/ik_real.json`: `arm: "stock"` (default `extended`), `robot_id: "New"`
    (default `follower`), ports, `cam_overhead` / `cam_wrist`, `robot_color`, `setup.piece_scale` = our king
    height / 63 mm. Its arm calibration is read from `$HF_LEROBOT_CALIBRATION/robots/so_follower/<id>.json`, and
    `setup/env.sh` points that at the repo's `calib/lerobot`, so our `New.json` has to be copied there.
  - Its calibration chain: (1) ChArUco intrinsics per camera → `calib/camera_intrinsics_*.json`;
    (2) overhead extrinsics from jaw-tip touches (`run.py fk`, then `rigid_fit` / `camera_pose_from_points`,
    Python calls with no CLI) → `calib/extrinsics_overhead.json`; (3) joint offsets
    `calib/joint_residual_deg.json`; (4) `calib/board_model.json` from `board_geometry.py`, then refined by
    `run.py touch`; (5) optional wrist hand-eye (`handeye-capture` / `handeye-solve`) for `wrist_refine`.
  - Safety: nothing moves without `--execute` / `--hover` and typing `MOVE THE ARM`. The bring-up ladder goes
    `selfcheck` → `plan` (dry) → `touch` (empty board) → `hover-test` → `move --hover` → `move` (one pawn,
    `--no-recogniser`).
- **Board size in code:** Kripner hard-codes `CELL = 0.2475/8` (30.9 mm) in `third_party/vla-chess/chess/task.py:21-31`,
  which feeds his sim, expert, `run_policy.py` / `check_setup.py` and `prepare_demos.py`. No flag; it has to be
  patched. The IK code reads `square_mm` from `board_model.json` and scales pieces by `piece_scale`. The stock
  arm reaches every square at ≤ 15° tilt up to 30 mm squares, so **a smaller board suits the stock arm.**
- **Policy adaptation tools:** `record_demos.py` (pass `--follower-id New`; the default is the long arm's id) →
  `prepare_demos.py` → Colab `train_pi05.ipynb` part 3. A sim generator for other board sizes,
  `apply_extended_arm.py --arm short --cell-mm S` (branch `pi05-extended`). An IK → LeRobot dataset exporter
  (`ik-teaches-vla-s0:src/ikteach/`), set up for the long arm and 57 mm squares.

### Camera intrinsics: ChArUco calibration (started 2026-11-21)
- The repo tool is `src/robot/calib_charuco.py` (identical on our branch and `main`): board 7×5 squares,
  `DICT_5X5_100`, marker = 0.75 × square, printable PDFs at `calib/charuco_7x5_30mm_{letter,a4}.pdf`. Its
  `capture` mode is a matplotlib window where you press SPACE to save.
- `main`'s `calib/camera_intrinsics_wrist.json` is for an **InnoMaker U20CAM-1080P** (95 views, RMS 0.58 px,
  fx 827). Our wrist camera is a different model, "Global Shutter Camera" (`32e4:0234`), so we need our own.
- The ChArUco square size doesn't change intrinsics (K, distortion), only extrinsic distances, so
  `--square_mm 30` is fine for this step even if the print is slightly scaled. Measure it before any metric use.
- New tool **`src/robot/calib_autocapture.py`**: hands-free capture. It keeps a frame when ≥ 12/24 ChArUco
  corners are seen, the image is sharp (Laplacian variance > 40), the board has held still 0.5 s, and its
  (centre x, centre y, size, angle, aspect) differs from every kept frame by > 0.08 (L1). It tracks a 3×3
  coverage grid and prints which image regions are still empty. At 25 frames it runs `calib_charuco.calibrate`
  and writes `calib/camera_intrinsics_<camera>.json` in Kripner's format (`kripner_json`) plus `square_mm` and
  the photo folder. The lelab env's OpenCV is a headless build (`GUI: NONE`), so instead of a window it rewrites
  `calib/photos/preview_<camera>.jpg` every 0.5 s. Photos go to `calib/photos/<camera>/` (gitignored).
- Before the board was put in view, no ArUco markers were visible on any camera (all dictionaries tried).
- Overhead run started:
  `python -I src/robot/calib_autocapture.py --camera overhead --source /dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0 --square_mm 30 --model "Logitech HD Pro Webcam C920 (046d:08e5)"`
- Overhead capture, first minutes: the ChArUco sheet (header confirms 7×5, DICT_5X5_100, 30 mm, markers
  22.5 mm) is **taped flat on a wooden board lying on the table**, centred in the C920's view; 20/24 corners
  detected. The tool kept 3 near-identical frames (corner-subset jitter moved the features just past the
  0.08 novelty threshold), then stopped at new-ness 0.00. Intrinsics need many tilted, spread-out views, so
  the user has to lift and move the wooden board. Keep the flat-on-the-table placement for later: it's
  exactly what the extrinsics step needs.

### Full calibration plan (following `ik-real:ik_chess/docs/REAL_ROBOT.md` §4-5 and `docs/board_geometry.md` A-C)
- `origin/ik-real` checked out as a separate worktree: `git worktree add --detach ../chess-bot-ik-real
  origin/ik-real` → `~/Desktop/chess/chess-bot-ik-real` at d4da652d (2026-11-17). Its environment is being built
  with `bash setup/linux_env.sh` (.venv with `lerobot[pi,dataset,feetech]==0.6.1`, mujoco 3.12.0, Kripner's
  code at 0990d84, ~8 GB; IK runs on CPU).
- The guide is written for the extended arm. Its `run.py fk` free-drive tool computes FK with the config's
  `arm` twin (`ik_chess/real/twin.py` passes `cfg.arm` to the layout and `SimWorld`), so `"arm": "stock"` in
  `calib/ik_real.json` should give stock-arm FK. Not yet verified.
- Order:
  1. Intrinsics per camera: overhead (C920), wrist (global shutter), and the side camera if it serves as the
     second ("diagonal") view. Accept RMS < 0.7 px.
  2. Extrinsics `T_robot<-camera` (board_geometry.md A.3): ChArUco flat on the table, one photo per camera
     with the arm out of view; free-drive the jaw tip onto ≥ 4 well-spread inner corners and record FK with
     `run.py fk --out calib/touches.csv`; `rigid_fit` (expect 1-2 mm residual) → `camera_pose_from_points` per
     camera (RMS < 1 px) → `calib/extrinsics_overhead.json`.
  3. Joint offsets from the hover test → `calib/joint_residual_deg.json` (largest deviation < 3 mm).
  4. Board model (board_geometry.md B): board corners a1, h1, h8, a8 in each view → `board_geometry.py` →
     `calib/board_model.json` (gives the measured `square_mm` and the top-surface height). With the default
     `robot_color: black`, rank 8 must be the edge nearest the arm.
  5. Touch verification and refinement on an empty board: `run.py touch --execute --slow` (residuals < 2 mm).
  6. Optional: wrist hand-eye (`handeye-capture` / `handeye-solve`) before wrist-guided grasps.

### ik-real environment on this PC
- `bash setup/linux_env.sh` in `~/Desktop/chess/chess-bot-ik-real`: exit 0. `.venv` has torch 2.11.0+cu130 (CUDA
  build, so CPU-only here, which is fine: IK doesn't need a GPU), lerobot 0.6.1, mujoco 3.12.0; it cloned Kripner's
  code at 0990d84 into its own `third_party/vla-chess` and downloaded only the `meta/` of Kripner's dataset.
- `pytest ik_chess/real/tests` as written in REAL_ROBOT.md §3 **failed at collection, 8 errors**, two separate causes:
  1. `MUJOCO_GL=osmesa` → `AttributeError: 'NoneType' object has no attribute 'glGetError'`: the OSMesa library
     isn't installed here. **Fix: `MUJOCO_GL=egl`**, which works on this PC (AMD + Mesa). The guide's note that
     "EGL does not work on this machine" was about Andrew's machine.
  2. With EGL: `AttributeError: module 'chess' has no attribute 'WHITE'` in `ik_chess/ik_chess/scene.py:27`.
     `setup/env.sh` does `export PYTHONPATH="$VLA_CHESS:..."`, which puts Kripner's repo FIRST, and his top-level
     package is also named `chess`, so it hides python-chess. `ik_chess/real/paths.py` already appends
     Kripner's repo to the END of `sys.path` itself. **Fix: `export PYTHONPATH=` after `source setup/env.sh`.**
- With both fixes: **60 passed, 3 skipped in 68 s.** The 3 skips are the recogniser tests ("real frames/checkpoint
  missing"); we run with `--no-recogniser`.
- Working shell prelude for ik-real on this PC:
  ```
  cd ~/Desktop/chess/chess-bot-ik-real && source setup/env.sh && export MUJOCO_GL=egl PYTHONPATH=
  ```

## 2026-11-21 (afternoon): IK-only chess on the stock arm + small board: calibration started
- Goal (user): play chess with the IK-only code (`chess-bot-ik-real` worktree) on the STOCK follower `New` and the
  small board, with the C920 + Sonix as the two fixed cameras and the global-shutter wrist camera.
- C920 autofocus was ON. Locked: autofocus 0, focus 40 (sweep 0-90 on the flat ChArUco: 40 sharpest, 50+ loses
  corners). The setting survives re-opening the device; it is lost on replug/power cycle (re-run the sweep then).
- Old overhead photos (taken with autofocus on) moved to `calib/photos/overhead_old_autofocus/`. A stale
  `calib_autocapture.py` from the morning session (PID 11334) was still holding the C920; stopped.
- ik-real worktree: `calib/lerobot/robots/so_follower/New.json` copied from the LeRobot cache (2026-11-09
  calibration); Kripner's InnoMaker wrist intrinsics renamed `camera_intrinsics_wrist.kripner_innomaker.json` so
  they are not used for our global-shutter camera; `calib/ik_real.json` written (stock arm, id New, by-id port and
  camera paths, Sonix as `cam_diagonal`, `use_recogniser: false`).
- `run.py selfcheck --allow-nominal-board` with `arm: stock` fails: `home: no ready pose` (nominal 30.9 mm board
  238 mm out). To investigate once the real board model exists.

### Calibration results (2026-11-21 afternoon)
- ChArUco print is scaled: 7 squares = 199 mm -> **28.43 mm squares** (not 30). Intrinsics are scale-free; all metric
  steps use 28.43.
- Intrinsics (1280x720, ~25 views each, `calib_autocapture.py`, new `--max_per_cell` coverage cap):
  C920 (focus locked 40) 0.33 px, fx 939, k1-only model (views were all central; the full model blew up at the edges);
  Sonix side 0.47 px, fx 517, 102 deg, full model; wrist (AF off, focus 750) 0.37 px, fx 493, 105 deg, full model.
  Files: chess-bot `calib/camera_intrinsics_{overhead,side,wrist}.json`, copied to ik-real `calib/` (side -> `diagonal`).
- Arm <-> sheet: new free-drive tool `ik_chess/real/touch_live.py` (live nearest-corner readout, typed labels, logs
  joint angles) + `fit_touch_offsets.py` (rigid + joint offsets, flat-sheet and vertical-jaw priors). 12 touches,
  2 outliers (9, 14) dropped: 3.9 mm rms, leave-one-out median 5.0 mm. Offsets written to ik-real
  `calib/joint_residual_deg.json`: shoulder_lift +4.31, elbow_flex +3.77, wrist_flex -11.68 (the wrist value is
  suspicious: check the jaw is vertical at the hover test).
- Gripper conversion bug for our arm: the jaw was homed ~758 ticks lower than Kripner's, so raw-tick passthrough made
  "closed" = 52 % open. Added `gripper_map: "percent"` (closed->closed) to JointBridge/Units/Config; on in our config.
- Side camera got bumped; re-located through the (unmoved, checked to 0.5 px) C920 with one shared ChArUco snapshot.
- Board (two-view, all 81 lattice points): flat to 0.18 mm, hinge halves 0.3 deg apart; true square **27.25 mm**,
  **hinge gap 2.1 mm** between ranks 4 and 5 (new `Layout.hinge_gap`, config `setup.hinge_gap`); board top
  **-20.8 mm** (below the arm's base plane: the arm stands on a block) and tilted **2.7 deg** (far edge ~10 mm higher)
  in the arm's FK frame. rank 8 nearest the arm (robot = Black); labels match the board's printing.
- Blocker: the planner's scene needs the board top above the arm base plane (selfcheck: `size must be positive in
  geom 'tray0'`). Fix chosen: raise and level the board, re-measure.
- **Board below the arm base, handled in software** (user's choice over removing the book): new `Layout.arm_raise`
  (the arm's base height above the table; the scene used Kripner's fixed 5.5 mm `ARM_RAISE`), config
  `setup.arm_raise = 0.0431` (book ~43 mm, from: chessboard 16.8 mm thick = ChArUco height change when the board went
  under it; board top was -20.8 mm). All ik-real calibration files shifted +37.6 mm in z (backups in
  `calib/before_arm_raise/`); board top now 16.8 mm above the table. NOTE: `src/robot/wrist_cam.py` still has its own
  ARM_RAISE = 5.5 mm (wrist projection / hand-eye only; wrist_refine is off).
- `run.py selfcheck` now OK (stock arm ready pose found). Rung 0 dry plans on the measured board, default piece scale
  0.88 (= 27.25/30.9): O-O (e8g8) OK 16.3 s, Nf6 OK 11.9 s; every pawn move FAILS "grasp: jaw closed on nothing".
  At piece_scale 1.0 e7e5 plans OK. Cause: thinner pawn (9.6 mm at the grasp height), the jaw closes fully beside it;
  the TCP is deliberately several mm off the square centre at every grasp (pad geometry), so this is a margin
  problem for small pieces, not a targeting bug. Next: the real piece sizes (king height, pawn diameter) -> piece_scale.
- **Pieces measured from the cameras** (user requirement: never assume pieces scale with the board). New
  `ik_chess/real/measure_pieces.py`: empty-board vs pieces frames from both fixed cameras (brightness matched per
  channel; exposure + white balance locked: C920 156, Sonix 300, set on EVERY open because the C920 forgets its manual
  exposure value), visual hull per square for height, per-view silhouette width at known depth for the radius every
  5 mm, piece centre refined from the hull. The start position is too crowded (pieces overlap in both views), so it
  measures one isolated white piece per type on squares chosen to not overlap in either camera
  (K d4, Q f4, B c5, N g3, R b6, P b2). Result (mm): king 53, queen 50, knight 40, bishop 36, rook 33, pawn 28; narrowest
  radius 6.1 / 6.6 / 5.1 / 4.5 / 6.8 / 4.1. Saved `calib/piece_profiles.json`; planner loads it through
  `setup.piece_profiles` (new `geometry.register_piece_profiles`, set name hashed because meshes are cached by name),
  scale 1.
- Rung 0 (dry plans, measured board + measured pieces, stock arm): OK for pawns on a/d/h files (incl. across the
  hinge), knight, bishop, both rooks, queen, king, capture to the tray, en passant, O-O and O-O-O (11.6-20.1 s).
  FAILS: promotion b2b1q "carry: no clear transport path" (tray/spare queen; trays not taught yet).
- **First powered run (hover-test d4,e4,d5,e5 --slow --execute), 12:53:** rejected by the safety layer before any
  motion ("trajectory rejected, nothing was moved"; torque stayed on holding the pose). The arm was parked UPRIGHT
  (TCP z 342 mm, on its stops): shoulder_lift -103.8, elbow 87.6, wrist_flex -105.7 (model deg) vs allowed
  -99.9 / 83.2 / -93.7, TCP above the 0.30 m box. Findings and fixes (ik-real worktree, uncommitted):
  1. `Units.joint_limits_rad` ignored the joint offsets (readings are shifted by `joint_residual_deg`, the LeRobot-range
     limits were not). Now computed through `from_lerobot`, so a joint on its stop reads ON the limit: with that the
     upright pose sits at the calibrated stops (lift -103.3, elbow 88.0, wrist -106.3), confirming the offsets.
  2. The sim model's joint ranges (Kripner MJCF: wrist +-95) are narrower than our arm's real range and were never tied
     to the LeRobot calibration (user's point). Kept as the planner's limits, but `validate_trajectory` now allows a
     START outside the limits if each such joint only moves back toward its range (and must get back in), and a start
     outside the TCP box if the TCP never gets > 5 mm further outside and ends inside. Tests added
     (test_safety_replay: 13 pass).
  3. `workspace_z_m` max 0.30 -> 0.34 (= 0.30 + the 37.6 mm arm raise).
  4. Even so, the straight joint path from upright to the ready pose swings the wrist ~200 deg over the top (TCP > 360 mm),
     so the first run must start from the planner's parking pose HOME_Q (from there leave-home + hover pass every check
     at slow speed). New `ik_chess/real/park_guide.py`: free-drive with per-joint error to HOME_Q, live render now vs
     target (`--preview`), spoken hints. HOME_Q in our LeRobot degrees: pan -99.9, lift -98.4, elbow 37.3, wrist_flex
     100.3, wrist_roll -10.3.
- **Parking pose = the arm's own upright rest** (user decision). The planner's HOME_Q (pan -97 deg, folded sideways) exists
  to keep the LONG arm out of the overhead camera; on the stock arm with the small board the upright rest blocks
  neither camera (all board/piece photos today were taken with the arm upright). Pose read read-only from the servos
  (bus sync_read, `disconnect(disable_torque=False)`; torque was already OFF on every joint, the arm rests on its
  stops): LeRobot deg pan 6.29, lift -102.42, elbow 96.26, wflex -99.78, wroll 1.67, gripper 0.55 % -> model deg
  [8.79, -103.71, 87.62, -105.46, 11.93, -9.4]. New config key `home_q_deg` (Twin sets `arm.HOME_Q` in place before
  anything uses it); saved in `calib/rest_pose_read.json`.
  Leaving/returning swings the wrist ~200 deg over the top (TCP up to 405 mm, right above the base), so
  `workspace_z_m` = [0.002, 0.42] and `workspace_xy_m` y_min = -0.03 (the parked TCP is 5 mm in front of the robot
  origin). Dry run, slow speed: leave home 6.4 s, hover d4-e5 16.8 s, go home 9.6 s, all PASS safety; e7e5 and O-O
  still plan. ik_chess/real tests: 61 pass, 1 env-dependent fail (test_cli, osmesa / measured board present).

## 2026-12-03 (evening): long follower on the home rig: calibration, teleop, IK reach (agent notes)
- **Hardware:** Jack's stock follower `New` converted onto the printed long links (+140/+150 mm, 70 mm spring); same
  six 12 V servos and board (…5B91027328). Same small board, cameras and placement as the stock rig of 2026-11-21.
  Bus check (read-only `bus_health.py`): follower ids 1-6 10/10 at 12.2-12.4 V, leader 10/10 at 5.4-5.5 V.
- **Backups** of every calibration before today: `~/Desktop/chess/backups/lerobot-calibration-20261203/` (13 files, SHA256SUMS).
- **Spring finding:** by hand the shoulder only goes back to about raw 1815 (-20 deg from the middle pose); further
  back the spring bows sideways and pops. The design assumed it goes slack down to the post (-60 deg). Model pin
  distances (`after_session._sim_len_mm`): 87 mm at 0 deg, 67 mm at -20, 54 mm at -45. With Lp 73.8 mm the spring is
  taut at -12.6 deg and the hook play is used up by about -17 to -19 deg, which matches what was seen (evidence for
  Lp ~73.8 over 62.6, #408). A hand sweep also reached +111 deg (spring ~38-41 N at the 40 N rating): inspect the ear.
- **Calibration (LeLab 0.1.0 / LeRobot 0.7.0):** LeLab names the file after the LeLab robot, so the follower
  calibration was saved at 17:55 as `robots/so_follower/New.json` (cache); shoulder_lift range 1337-3115 (-62.5 to
  +93.8 deg from the middle pose). Copied byte for byte to `calib/lerobot/robots/so_follower/so101_long_follower.json`.
  The leader kept its 2026-11-09 calibration (id `New`). `read_long.py` (new, read-only): both arms' registers match.
- **LeLab teleop on the long arm** (robot "New", stock path) was run and felt janky: it copies normalized degrees, so
  the follower was off by shoulder 20.5, wrist_flex 7.7, elbow 7.0, roll 6.5, pan 4.6 deg, with no step limit.
  `teleop_long.py` corrects exactly these. Stage 1 dry run (`scripts/long_arm/teleop.sh dry`): offsets as computed,
  loop 29.9 Hz of 30, leader read 1.5 ms median / 2.2 ms max, no overruns: polling is not the bottleneck.
  Teleop runs with `--lift-limits -17 75`.
- **IK player, dry only** (`calib/ik_real_long.json`: arm `long`, zero residuals, new `shoulder_lift_min_deg` -17,
  sideways parking pose pan -90; run with the ik-real venv, `.venv-rocm` has no scipy). IK reach scan, squares out
  of reach at grasp / 92 mm hover: current placement 13 / 30 (ranks 6-8); lift floor -30: 0 / 12; -55: 0 / 0. Board
  moved 80 mm further from the base: 0 / 6; 110 or 140 mm: 0 / 0. Full planner with the board moved 140 mm: hover
  over all 64 squares OK (60 s, planned in 18.6 s); e7e5 OK (11.9 s, planned 33 s, 4.8 mm approach clearance),
  g8f6 OK (8.3 s, planned 37 s, 3.0 mm). Next: move the board (re-measure it from both cameras) or fix the spring;
  then corner touches for this arm's joint residuals; T11; one slow hover before any pick. Nothing has moved under
  the IK player.
- **Evening (new operator):** base flat on the table (riser pads removed), small board moved so rank 8's near edge is
  ~263 mm from the pan axis (fit below). **T11 base clamp test: passed** (operator report; numbers not recorded here).
  E-stop rehearsal skipped at the operator's decision. Teleop touches (`scripts/long_arm/teleop.sh touch`, folded ready pose +
  6 s slow start) -> `scripts/long_arm/fit_board_touches.py`: residuals shoulder_lift +9.88, elbow_flex -8.53, wrist_flex
  +11.75 deg, rms 5.4 mm, leave-one-out median 7.5 mm (`calib/board_model_long.json`, `calib/joint_residual_long.json`).
  IK config `calib/ik_real_long.json`: lift floor -7 deg planner frame (= servo -17), typed confirmation off (operator
  request); dry plans OK for hover, e7e5, g8f6, b8c6, e8g8. Launcher: `scripts/long_arm/ik.sh`.
