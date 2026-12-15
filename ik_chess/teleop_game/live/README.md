# Long Arm Live: drive the real long arm from the browser

A game page on this laptop that drives the **real** long arm on the rig, live, with the keyboard or an Xbox / PlayStation controller. The page shows:
- the rig's three cameras;
- a board map drawn from the arm's own model, which works in the dark;
- a night view (L) for a dark room: the wrist camera at a 1 s exposure, and the overhead camera at its longest exposure with its frames averaged.

Missions walk through an opening move by move, timed and scored. The 3D simulator version (`../sim.py`, `../index.html`) is shelved.

## Run it

    cd ik_chess/teleop_game/live
    python3 server.py --push     # once after changing bridge.py / robot_teleop.py: copies them to ~/Desktop/chess/teleop_game on the robot PC
    python3 server.py            # then open http://localhost:8771  (dry run: http://localhost:8771/?dry=1, nothing moves)

It needs the `chessbot` command, signed in. Only one session runs at a time. The panel agent and the runs share the arm lock, so the game refuses to start while a job holds the arm.

## How it connects

    browser --WebRTC data channels (ctl / in / vid)--> bridge.py on the robot PC --stdin/stdout--> robot_teleop.py --> LeRobot driver
       \--HTTP--> server.py --`chessbot run -`--> (signaling: the offer goes in, bridge.py prints the answer)

The `chessbot run` stays open as the lifeline. Disconnect, Ctrl-C on the server, or the server dying all send Ctrl-C to the robot side: the arm holds and the controller ends.

## Safety (robot_teleop.py)

- **Deadman 0.3 s:** with no input, the arm holds.
- **Lost link:** the arm holds and the session ends.
- **E-STOP:** Esc, the Back button, or the red button.
- **Limits:** every command goes through the runner's own `command_ok` (joint limits, workspace box) after sag compensation.
- **Floors:** the tool point stays above the board top + jaw depth + 2 mm. The lowest point of the whole hand (jaws, gripper, wrist housing, camera; convex hulls of the model's meshes) stays 1 mm above the board top. A leaning gripper swings the wrist housing below the jaw tips: at 50° of lean and grasp height it would reach 26–38 mm under the board.
- **Rate caps:** joint rate is capped at half the configured joint speeds, plus LeRobot's 6° step clamp.
- **Blocked joint:** a joint that lags more than `track_tol_deg` for longer than `track_time_s` freezes the arm. Back off, then press R.
- **Jaws:** they close until they meet something, then squeeze `grip_squeeze_deg` and hold.
- **Ready pose (H):** straight up to a safe height, then the runner's own checked path (via home when it starts far from it). It takes about 25 s, and the page doesn't update during it. Esc aborts it (the runner raises SafetyAbort), and the arm holds where it is.
- **No sag ratchet:** the controller keeps the servos' goals when it connects and when it stops, and starts from what they hold. The driver's goal := present lets the arm sag one gravity step each time: 20 mm over an evening of reconnects. The jaws keep their goal, so a held piece stays squeezed across a reconnect. A stop uses goal := present only when the arm lags the command by more than 3°, which ends a push.

## Gamepads (DualShock 4 and Xbox, USB or Bluetooth)

Andrew approved the controller on 2026-12-14 ("make sure you can also connect a ps4/xbox controller to the computer to control it"). The mapping is `pad_map.js`; the game, the dry test page and the node test all use it.

Only pads with the browser's `standard` layout drive the arm: on other pads a resting trigger can read as a full stick deflection, and View is not E-STOP. The page shows a red chip and keeps to the keyboard. A DualShock 4 and an Xbox pad use the same indices:

| Input (DualShock 4 / Xbox) | Does |
|---|---|
| left stick | move on the board (up = away from you), camera-relative |
| right stick | x = yaw, y = tilt |
| RT / LT (R2 / L2) | up / down (the d-pad up and down do the same) |
| LB (L1), held | precision speed |
| View / Share | E-STOP |
| Menu / Options | resume after an E-STOP or a freeze |
| A / Cross | grip toggle |
| B / Circle | ready pose (H) |
| RB (R1) | next camera |
| Y / Triangle, X / Square | finish mission, next mission |

The deadman is the robot side's 0.3 s rule: the page streams the sticks at 30 Hz, and with no input for 0.3 s the arm holds. A controller that was driving and then goes away (unplugged, the Bluetooth link drops, the pad sleeps) or a tab that loses focus (browsers hide the pad from an unfocused tab) sends one E-STOP, so the arm holds like after a lost link; press Resume (R or Menu) after reconnecting. Plugging a pad in later (hot-plug) works: press any button once, because browsers hide a pad until it is touched.

### Dry test page (no arm)

    python3 server.py        # then open http://localhost:8771/pad.html

It shows every axis and button live, the command the game would send for the current input, and a line each time the game would send E-STOP. It never opens a connection to the arm. The mapping logic is also tested without a browser or pad:

    node test_pad_map.mjs        # simulated pad states (also run by CI: test_pad_map.py)

### Pairing on Linux

Drivers on this laptop (kernel 7.0): `hid_playstation` (DualShock 4 and DualSense), `hid_sony`, `xpad` (Xbox, USB), `hid_microsoft`. `bluetoothctl` is installed. Check with `modinfo hid_playstation xpad | grep filename` and `lsmod | grep -E "hid_playstation|xpad"`. If the driver is not loaded, `sudo modprobe hid_playstation xpad`.

- **USB:** plug the cable in. `ls /dev/input/js*` or `evtest` lists it; the page sees it after the first button press. The DualShock 4 appears as "Wireless Controller", Xbox as "Xbox ... Controller".
- **Bluetooth, DualShock 4:** hold Share and the PS button together until the light bar flashes quickly (pairing mode), then:

      bluetoothctl
      power on
      agent on
      scan on                  # wait for "Wireless Controller"; note its address AA:BB:CC:DD:EE:FF
      pair AA:BB:CC:DD:EE:FF
      trust AA:BB:CC:DD:EE:FF
      connect AA:BB:CC:DD:EE:FF
      scan off

  Later sessions: press the PS button; because the pad is trusted it reconnects by itself.
- **Bluetooth, Xbox:** hold the pairing button on top (next to the USB port) until the Xbox logo flashes fast, then the same `scan on`, `pair`, `trust`, `connect` steps (the pad is listed as "Xbox Wireless Controller"). Xbox pads over Bluetooth need `hid_microsoft` and recent firmware; an older Xbox One pad usually needs `xpadneo` (a DKMS driver, not installed here: `dkms status`). If the page says "non-standard layout", plug the pad in by USB instead.
- **Check:** `bluetoothctl devices Connected`, then open `pad.html`. If a pad connects but `pad.html` shows "mapping ''", the browser did not recognize it: use the cable.

## Driving

- **Moves** are relative to the big view. On the board map, W = away from the robot.
- **Auto-lean:** when the tilt you hold can't reach any further, the gripper leans by itself (up to 30°/s). While you drive across the board it eases back toward your preferred tilt (your last Q/E tilt, else straight down).
- **Height gauge:** the map's gauge marks the pawn's and the king's tops. Below the king's top you can knock pieces over when crossing.

## A dark room

Nothing at the rig makes light. On 2026-12-06 at night every camera was black at its locked settings. At its longest exposure the overhead camera sits at about 4/255: one frame is noise, but about 16 averaged show the squares and cables (`night_probe.py`). The side camera stays black: it keeps 30 frames a second whatever exposure it is set to. A full-white window on the robot PC's screen changed no camera's brightness (`light_probe.py`): the screen faces away, is off, or the window was covered; the test can't tell which. Someone has to switch a light on, or the rig needs its own lamp.

- **The page** opens on the board map when every camera is dark.
- **Night view (L, or the button), wrist:** the wrist camera switches to a manual 1 s exposure at full gain. It gives about 2 pictures a second. The robot side balances the color (the night light is strongly blue) and brightens the picture. While the arm holds still it averages the pictures, so they clear up within about 2 s; moving restarts the average. In the dark room it showed the whole board from the ready pose.
- **Night view, overhead:** the overhead camera switches to its longest exposure (0.2 s) at full gain and drops to 4 frames a second by itself. Its picture is the gray running mean of the last 16 frames (4 s), stretched; it isn't reset when the arm moves, so the board stays visible and a moving arm smears. In a lit room the picture passes through unstretched (overexposed), and the page says to turn the night view off.
- **The side camera** has no night view.
- **Restoring the cameras:** the wrist camera isn't in `camera_color.json`, so nothing else re-locks it. Each night camera's own settings are saved in `$XDG_RUNTIME_DIR/teleop_wrist_night.json` while the night view is on. Turning the view off, ending the session, or the next session after a crash puts them back. A camera that isn't open stays in the file until a run that has it.

## Tests on the rig

    python3 test_controller.py                  # dry: hello, status, frames
    python3 test_controller.py --mv 0,1,0 --secs 6   # dry: drive 24 cm out (auto-lean)
    python3 test_controller.py --live --seq "0,0,1:1;0,1,0:1;0,-1,0:1"   # live: up 4 cm, out and back
    scripts/long_arm/ik_py.sh ../teleop_game/reach_check.py              # dry: which tilts reach each square
    scripts/long_arm/ik_py.sh ../teleop_game/geom_check.py               # dry: every mission square at grasp height and floor, hand clearance
    python3 test_controller.py --night 10       # dry: night view on 10 s (wrist + overhead frames saved), then off; checks the status and frame rates
    scripts/long_arm/ik_py.sh ../teleop_game/night_probe.py              # cameras only: overhead + side at their longest exposure, MJPG and YUYV, real frame rate, averaged pictures
    scripts/long_arm/ik_py.sh ../teleop_game/light_probe.py              # cameras only: brightness with a full-white window on the robot PC's screen

On this laptop, no robot needed:

    python3 night_offline_check.py              # the night view's switching, saving, restoring and pictures, with fake cameras
    python3 lock_offline_check.py               # the refusal when another program holds the arm names it (a stand-in run on a temp lock)

On this laptop, with server.py running:

    node cdp_test.mjs "http://localhost:8771/?dry=1" OUT_DIR    # dry page smoke test (headless Chromium)
    node cdp_live.mjs "http://localhost:8771/" OUT_DIR          # LIVE: moves the real arm (see the file's first line)
    node cdp_live_h.mjs "http://localhost:8771/" OUT_DIR        # LIVE: E-STOP during the ready-pose move, resume, H again
    node cdp_night_end.mjs "http://localhost:8771/?dry=1" OUT_DIR  # dry: night view on, then Disconnect: the wrist camera's settings come back

When another program holds the arm, the game refuses and the page names it, e.g. "The arm is in use by another program:
run_real.py pick (pid 425472, running 1 min). Connect again when it ends, or stop it if it is yours." (Only programs of the
robot PC's own user can be named.)

A refused session must say why on the page (the controller refuses before the browser's channel opens; the bridge holds the
message and sends it then). No arm or camera is touched:

    chessbot run "mkdir -p teleop_game/bridgetest"
    chessbot put bridge.py teleop_game/bridgetest/bridge.py
    chessbot put fake_refuse_teleop.py teleop_game/bridgetest/robot_teleop.py
    TELEOP_REMOTE_DIR=teleop_game/bridgetest python3 server.py --port 8772 &
    node cdp_refused.mjs "http://localhost:8772/?dry=1" OUT_DIR    # PASS: the banner says the arm is in use
    chessbot run "rm -rf teleop_game/bridgetest"
