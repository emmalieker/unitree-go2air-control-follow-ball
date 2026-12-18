# Unitree Go2 Control (Follow Ball) – the Go2 robot dog follows a ball

A **Unitree Go2 robot dog** (quadruped) follows a coloured ball that it sees with its own front camera. When the ball is out of sight it sits. Show it the ball again and it stands up and follows. Its body tilts up and down to keep the ball in view, and its front LED shows whether it sees the ball. A simpler version without tilt and LED is [unitree-go2air-control-follow-ball-lite](https://github.com/emmalieker/unitree-go2air-control-follow-ball-lite). It belongs to the same family as [unitree-go2air-control-keyboard](https://github.com/emmalieker/unitree-go2air-control-keyboard) and [unitree-go2air-control-gestures](https://github.com/emmalieker/unitree-go2air-control-gestures).

<table><tr>
<td align="center" valign="top" width="270"><img src="docs/follow_ball_real.gif" width="270" height="480" alt="Real Go2 Air following a blue ball held by a person"><br><sub>Real Go2 Air following a blue ball</sub></td>
<td align="center" valign="top" width="480"><img src="docs/follow_ball_demo.gif" width="480" height="270" alt="Go2 digital twin following a tennis ball: stands up when it sees the ball, follows, turns, backs up, looks down at the ball on the floor, sits when the ball is gone"><br><sub>Digital twin (MuJoCo) driven by the unchanged script: stands up when it sees the ball, follows, turns, backs up, looks down at the ball on the floor and sits when it is gone. Inset: the script's camera window.</sub></td>
</tr></table>

**How it works.** OpenCV finds the largest *round* blob of the ball's colour (HSV threshold, roundness = blob area ÷ enclosing-circle area). The ball's apparent width, its real diameter and the camera's field of view give a distance estimate. The dog then sends Sport API `Move` commands (forward speed + turn rate) over WebRTC to keep the ball centred and at a set distance. Tilting uses the Sport API `Euler` command (body pitch) and the LED uses the VUI command (`rt/api/vui/request`, api 1007), as in the library's [vui.py example](https://github.com/legion1581/unitree_webrtc_connect/blob/master/examples/go2/data_channel/vui/vui.py). Sitting and standing are *virtual remote-control button presses* on the `rt/wirelesscontroller` topic, the same message the Unitree app sends, so no jailbreak or SDK/EDU access is needed. Connection and video use [unitree_webrtc_connect](https://github.com/legion1581/unitree_webrtc_connect). The controller message format comes from [legion1581/unitree_ui – remote-control.md](https://github.com/legion1581/unitree_ui/blob/main/docs/remote-control.md).

<p align="center"><img src="docs/camera_view.png" width="360" alt="The dog's camera view with the script's overlay: ball outline, ball circle, centre box and turn dead band"><br><sub>The dog's camera view with the script's overlay: detected ball outline (yellow), smoothed ball circle (green), centre box (key <code>c</code> calibrates from it) and the turning dead band (vertical lines). Blue 9 cm ball, <code>OBJECT = "custom"</code>.</sub></p>

> **Tested on:** Go2 Air, firmware < 1.1.12, macOS, local Wi-Fi network (STA mode), with a blue 9 cm ball (`OBJECT = "custom"`). The tennis-ball preset (repo default) is detected while the dog sits, but when it stands the camera's auto-exposure can wash the ball out to white so it is lost (see *Known limitations*). Tilting worked in a first live test of v1.5 (small angles); the v1.6 full-tilt mode and the LED colours are not yet tested on the dog. Check the pitch sign with key `t`. Other models and firmware versions are untested. Firmware ≥ 1.1.15 needs a per-device AES key (see the library README).

## Behaviour

| Ball distance (estimated) | What the dog does | Status on screen |
|---|---|---|
| farther than `MAX_FOLLOW_M` (1.5 m) | ignores it (treated as not seen) | LOST |
| `STOP_M` (0.3 m) … 1.5 m | walks toward it, turning to keep it centred | FOLLOWING / TURNING |
| `BACK_M` (0.2 m) … 0.3 m | stays put, only turns | HOLDING / TURNING |
| closer than 0.2 m | backs up slowly | BACKING UP |
| not seen for `SIT_AFTER_LOST_S` (1.5 s) | stops, levels out and sits | SEATED |

**Tilt.** Body pitch follows the ball up and down. In `TILT_MODE = "full"` (default) the dog tilts fully up (`PITCH_UP_MAX` 0.3 rad) or down (`PITCH_DOWN_MAX` 0.5 rad) when the ball is beyond `DEAD_Y` (0.4) above or below centre, and levels again when the ball moves past `RELEVEL_Y` the other way. `"track"` tilts gradually (`K_PITCH`). The dog only tilts while the ball is closer than `TILT_NEAR_M` (0.8 m); farther away it walks and turns as usual, and it levels again once the ball is farther than 1.0 m. The tilt is re-sent `TILT_HZ` times per second so the posture is held. With `WALK_WHILE_TILTED = True` (default) the dog keeps walking and turning while tilted. Set it to `False` and the dog neither walks nor turns while tilted, so a ball held at shoulder height makes it stop and look up instead of walking into the person. If the ball leaves the image at the top or bottom edge, it keeps tilting that way for `LOST_TILT_S` (1.5 s) before sitting.

**LED indicator.**

| LED | Meaning |
|---|---|
| steady green | ball seen |
| steady red | ball not seen |
| flashing red | locked (paused with `f`, or after the e-stop) |

Each LED command lasts `LED_REFRESH_S` + 1 s and is re-sent while the state lasts, so the LED returns to normal by itself if the script stops.

Seated, seeing the ball for `WAKE_HOLD_S` (1 s) makes it stand up (L2+X) and follow. With `REARM_HIDE = True` (default off) the ball must first be **out of view** for `REARM_S` (1 s), which stops a sit/stand loop if its upward-looking camera keeps seeing the ball.

## Keys (video window focused)

| Key | Function |
|---|---|
| `f` | Start / pause following (starts paused; pausing sits) |
| `0` | **Soft emergency stop** (Damping, L2+B); also pauses |
| `1` | Reset / Stand up from a fall (L2+X) |
| `2` | Sit (R1+B); also pauses, `f` resumes |
| `t` | Tilt test: nose down by `PITCH_DOWN_MAX` for 2 s, then level. If the nose goes **up**, set `PITCH_SIGN = -1` |
| `l` | Calibrate the colour from a round object inside the centre box (objects outside the box are ignored; size kept) |
| `c` | Next camera (`CAMERA_SOURCES`: dog/twin camera, laptop camera 0, camera 1); pauses following, `f` resumes |
| `n` | Next object: cycles through the presets, then `"custom"` (the dog stops and sits; the current object is shown on screen) |
| `q` / Esc | Quit (sends StopMove first) |

Keys `0`, `1`, `2`, `t` and the LED are sent even with `DRY_RUN = True`.

### What the actions look like

Rendered in a MuJoCo digital twin of the Go2: sit and stand from joint motions recorded on a real Go2 Air, tilts from the Sport API <code>Euler</code> command the script sends.

<table>
<tr><td align="center"><img src="docs/actions/damping.gif" height="120" alt="Damping (soft e-stop)"><br><code>0</code> Damping (soft e-stop)</td><td align="center"><img src="docs/actions/stand_up.gif" height="120" alt="Stand up / reset"><br><code>1</code> Stand up / reset</td><td align="center"><img src="docs/actions/sit_down.gif" height="120" alt="Sit Down"><br><code>2</code> Sit Down</td></tr>
<tr><td align="center"><img src="docs/actions/tilt_down.gif" height="120" alt="Tilt down"><br>Tilt down<br><sub>ball low, <code>PITCH_DOWN_MAX</code> 0.5 rad; key <code>t</code> tests it</sub></td><td align="center"><img src="docs/actions/tilt_up.gif" height="120" alt="Tilt up"><br>Tilt up<br><sub>ball high, <code>PITCH_UP_MAX</code> 0.3 rad</sub></td><td align="center"><img src="docs/actions/tilt_up_down.gif" height="120" alt="Tilt range: up to down"><br>Full tilt range<br><sub>up 0.3 rad to down 0.5 rad</sub></td></tr>
</table>

## Setup

```bash
brew install portaudio        # macOS only; needed by a dependency of unitree_webrtc_connect
pip install -r requirements.txt
python3 go2_follow_ball.py
```

Put the robot and the laptop on the same Wi-Fi network and **close the Unitree app**, because the robot accepts only one WebRTC client at a time. The script finds the robot automatically. If that fails, set `ROBOT_IP` or `SERIAL_NUMBER`. Type `yes` in the terminal to start.

`DRY_RUN = False` (default) lets the dog walk. Set it to `True` to show the commands on screen without sending any motion. To test detection without the robot, set `ROBOT_CONNECT = False` and `CAMERA_SOURCE = 0` (laptop camera).

## Test in the digital twin (MuJoCo)

With the `unitree-go2air-digital-twin` folder next to this one, run (macOS and Windows; the launcher starts the twin if none is running and leaves it open):

```bash
python run_with_twin.py                              # e.g. ~/.venvs/go2/bin/python or ..\.venv\Scripts\python
```

The script runs unchanged but talks to the simulated dog. Set `DRY_RUN = False` to see it walk; `TWIN_DIR=...` points to the twin if it lives elsewhere.

## Configuration

Everything is set in the **MASTER VALUES** block at the top of `go2_follow_ball.py`:

- **Object:** `OBJECT = "tennisball"` (default), another key of `OBJECT_PRESETS`, or `"custom"` = learn a new object on the fly: the dog sits, you hold any round object about `LEARN_DIST_M` (0.55 m) from the lens inside the centre box (`LEARN_BOX`), and after `LEARN_HOLD_S` (2 s) of steady detection its colour and diameter are locked for this run. A preset line to paste into `OBJECT_PRESETS` is printed. The round object is found without a known colour (k-means colour groups in the box; the round group covering the centre wins). The learned diameter scales with the hold distance (±10 cm gives about ±18 %).
- **Detection:** `MIN_ROUNDNESS` (0.5), `CAMERA_HFOV_DEG` (78, the effective field of view at the image centre measured on a Go2 Air; the lens is fisheye, so the edges are wider).
- **Distances:** `MAX_FOLLOW_M`, `STOP_M`, `BACK_M`.
- **Speeds:** `MAX_FWD` 0.4 m/s, `MAX_BACK` 0.2 m/s, `MAX_YAW` 0.8 rad/s (the script refuses values above its safe range).
- **Tilt:** `TILT_TRACK`, `TILT_MODE`, `DEAD_Y`, `RELEVEL_Y`, `TILT_SETTLE_S`, `TILT_NEAR_M`, `TILT_RELEVEL_M`, `TILT_AFTER_STAND_S`, `K_PITCH`, `PITCH_UP_MAX`, `PITCH_DOWN_MAX`, `PITCH_SIGN`, `WALK_WHILE_TILTED`, `LOST_EDGE_Y`, `LOST_TILT_S`.
- **LED:** `LED_ON`, `LED_BALL`, `LED_LOST`, `LED_LOCKED`, `LED_FLASH_MS`, `LED_REFRESH_S`.
- **Sitting:** `REARM_HIDE`, `SIT_AT_START`, `SIT_WHEN_LOST`, `SIT_ON_PAUSE` and their timings.

Every command sent is logged with timestamps to `logs/` (git-ignored).

## Known limitations

- **Colour only.** Anything of the ball's colour that is round enough and big enough can be taken for the ball. Keep other objects of that colour out of view.
- **Auto-exposure.** The camera exposure cannot be set over WebRTC as far as we know. Against bright backgrounds a yellow tennis ball can turn white and be lost when the dog stands up. Recalibrating with `l` while the dog stands may help.
- **Distance** is an estimate from apparent size: it depends on `CAMERA_HFOV_DEG` and the ball's real diameter. Check it once with the ball at a measured 1 m.

## Author

Emma L. D. Lieker, 2026-12-02 (1.7.0: 2026-12-16), version 1.7.0

## Acknowledgements

Thanks to ARAYA Inc., Tokyo, Japan, for letting me use their Unitree Go2 Air to develop and test these scripts.

## License and citation

[MIT](LICENSE). If you use this in your work, please cite it using [CITATION.cff](CITATION.cff) (GitHub's "Cite this repository" button).

## ⚠️ Disclaimer

Use at your own risk. **The dog walks.** Use a large clear area with nobody between the dog and obstacles, and keep the physical remote in hand as an independent stop (L2+B). This project is not affiliated with Unitree Robotics.
