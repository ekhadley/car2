# RAV4 lane keeping

A webcam finds the lane, and the car's own power steering motor turns the wheel by a few degrees to stay in it. The car is a 2015 RAV4 LE (FWD, built in Japan) and the target is mostly straight roads. The goal is hands-off lane keeping: the driver watches the road, keeps their hands off the wheel, and takes over when needed. The older version, for another car, is `ekhadley/car` on GitHub: yellow color threshold plus PID.

Status on 2026-12-31: **everything is connected in one program, `drive.py`. On 2026-12-31 it followed a lane on a road for the first time, for 3 minutes and 40 seconds at up to 57 mph, without the driver stepping in.**

- **Seeing the lane** works on recorded video, and live on Gale at about 18 pictures per second.
- **Steering** works in the parked car: pushes, holding an angle, and the driver taking over. On 2026-12-31 it also held wheel angles at 10 to 17 mph on an empty road. See `notes/power_steering_computer.md`.

[`notes/steering_system.html`](notes/steering_system.html) shows how the parts of the planned system fit together, how far each one is, and what is still open. It is a living document: update it once something is solid, not during testing.

## Driving

**Plug the hub's USB-C cable into Gale. Its lid can stay closed.** That wakes Gale, a chime says that it found the car, and everything starts. A voice then says how it is: waiting for the engine, ready, or what is missing. `plug.py` does this. It runs whenever Gale is on, and needs no desktop and no internet. When the engine is on, the car stands still and nobody pushes the wheel with more than 1 Nm, it switches pass-through on. Setting cruise control then starts the lane keeping. Unplugging the parked car ends everything, and Gale sleeps.

- **Gale has to be asleep, not shut down.** Plugging something in doesn't turn it on.
- **With its lid closed, Gale sleeps** when nothing is plugged in. After waking up it waits 32 seconds for the car's devices first. `plug.py` decides this.
- **Plug the cable only into the USB-C port.** On 2026-12-31 its plug went into the HDMI or USB-A port next to it by accident, and Gale switched off at once (Ethan; the kernel's log has "internal CPU shutdown event"). It started again and the USB-C port worked. Gale's logs of 2026-12-16, 23 and 29 also end, as it went to sleep. Why isn't known. An empty battery is possible.
- **When the cable comes out while driving** and goes back in, everything comes back, also while the car moves (Ethan's choice). It steers again after cruise control is set again. The same goes when `drive.py` fails: a voice says "Lane keeping stopped. Take the wheel.", and "ready" when it is back. The relays have switched on in the moving car once, at 60 mph on a straight road.
- **The dashboard is always up** at `http://gale:7441`, also on the phone. Without the car it shows which devices are there, and when `drive.py` fails, why. When Hyprland runs, Firefox opens it: when the desktop starts, whenever the lid is opened, and when the cable is plugged in.
- **It sets Gale's volume to 100%** while the cable is plugged in, so that the warnings can be heard, and puts it back afterwards.
- **Video** can be switched off on the dashboard, from the next start on. It is about 31 GB per hour. The other recordings are about 0.3 GB per hour and go on, and so does the learning.
- **Setting this up:** `python tools/gale.py install`, and then the command that it prints, which needs Gale's password.

**For testing, from Tav:** `python tools/gale.py start` brings the committed code to Gale, starts everything there and says what is wrong, if anything. `bring` (only copies the code), `status`, `stop` (ends everything but the dashboard, until the cable is plugged in again or somebody presses Start on the page), `fetch` (copies the recordings) and `flash` (installs the ESP's program) work the same way. On Gale itself, `.venv/bin/python live/start.py` starts what is there. The page is http://localhost:7441, and it also opens on the phone over Tailscale. The docstring of `drive.py` has the options.

`start` also keeps Gale awake with the lid closed. `recorder.py` runs next to `drive.py` and records lost USB connections, the network, sleep and the battery. When a device drops out it plays two low tones, and if the car stands still it also sends a message to the phone. **Run `tools/gale.py stop` after a drive, or Gale stays awake and empties its battery.**

- **Modes:** Off (relays off), Pass through, and Follow lane. From Pass through, lane following also starts when cruise control starts to hold a speed (SET or RESUME), and it ends when that ends (CANCEL, the brake or the main switch). Cruise control only sets above about 25 mph (general knowledge, not tested), so below that it takes the dashboard. Two test modes hold an angle or push with a fixed torque, also while parked.
- **What it does when you steer or brake** can be switched on the page, because it isn't decided yet: give way and come back, or stop; go on, or wait.
- **What looks at the road** can be chosen on the page: openpilot's driving model (`comma.py`, the default) or our lane network. The model says how hard the car should be turning, and `steer.py` makes a wheel angle of it. A small correction brings the car to the learned place in the lane.
- **When openpilot's model is unsure of both lines**, it keeps steering, beeps after 1 second, and gives up after 4.
- **When our network's lines are bad**, the page shows the points that the network gave in red, says what is wrong (missing, ragged, jumped, or not fitting the other line), and draws the line that it assumes dashed. While steering, it beeps after 1 second without both lines. When it loses the lane, the push fades over 0.7 seconds instead of ending at once, so that the wheel doesn't spring back in a curve. That also means it steers without seeing the lane for up to 1.7 seconds.
- **In pass-through it still shows the angle that it would steer to**, next to the real one. That compares it with the driver without letting it steer.
- **It learns while driving** and keeps it in `data/learned.json`: how hard the wheel pulls back and how much it sticks at each speed, and any steady pull (while it steers, `wheel.py`), and where in the lane you like to be (while you steer on straight road, `steer.py`). The dashboard shows the values and how far the wheel is off on average, and says when that gets too much. The slider for the place in the lane sets it at once. `python tools/learning.py DRIVE` tries the learning on wheel models.
- **At the desk:** `python live/drive.py --test drive_2026-12-25_09-47-08 --at 440` plays a recorded drive, with a pretend car and ESP. "Source" on the page switches between the recorded drives and the real camera and car, and the bar under the picture pauses and moves the recording. The menu lists the drives in `data/` that have a `DRIVE.aim.json`, which `drive.py` writes with each recording. For any other drive, `calibrate.py --old` writes it. It plays only the parts listed in `data/DRIVE.parts.json`, if there is one. The night drive of 2026-12-30, 17:08:30, is joined from the usable stretches of ten recordings, because the camera's USB connection kept dropping. Its car log is cut to match.
- **After the camera was moved:** record a few minutes of straight road, then `python live/calibrate.py data/DRIVE.mkv --start S --end S`. When the camera points far from where it did on the first drive, it needs a rough shift too (`--near`, explained in its docstring). In the drive of 2026-12-25 the camera pointed 14 pixels to the side, and the wanted angle was wrong by 2 to 3 degrees until that was corrected.
- **Afterwards:** `python tools/gale.py fetch`, then `python tools/report.py` for faults, dropouts, tests and plots of the newest drive. After `python video/finish.py data/drive_DATE.mkv`, the viewer shows the drive with the real wheel angle, the pushes and when it was steering.

**Folders:** `live/` holds everything that runs in the car, `tools/` what is used on Tav around a drive, `video/` the tools for recorded drives, `scratch/` tests and one-off scripts, `firmware/esp/` the ESP's program, and `board/` the circuit board. Scripts are started from the project's folder. `video/` and `scratch/` use modules from `live/`, never the other way round.

| In `live/` | Job |
|---|---|
| `drive.py`, `dashboard.html`, `web.py` | the program, its page and the web server |
| `comma.py` | openpilot's driving model: looks at the road and says how to steer |
| `pilot.py` | decides when it steers and when it stops |
| `wheel.py` | turns a wanted angle into a push |
| `car.py`, `can_adapter.py` | read the car's messages |
| `esp_link.py`, `firmware/esp/` | the ESP and its program |
| `plug.py`, `voice/`, `car-plug.service`, `90-car.rules` | always run: show the dashboard, start the rest when the cable is plugged in, look after it, and say how it is |
| `start.py`, `recorder.py` | start it all on Gale, and record what goes on around it |
| `recordings.py` | finds the recorded drives that can be played |
| `fake_car.py`, `test_drive.py` | the pretend car, and tests of the whole program with it, including failures |

**Tests, nothing real connected:** `python live/test_drive.py` (about 25 s, needs the drive of 2026-12-25 and its CAN log in `data/`) and `python firmware/esp/test_core.py`.

**Driving in pass-through without `drive.py`:** `pass_log.py` does it with the older ESP program and logs it, and `drive_log.py` logs a drive on stock steering. The commands are under "Drive in pass-through" in `notes/power_steering_computer.md`.

## Working on recorded drives

| Step | Command | Result |
|---|---|---|
| Record, on Gale | `~/lanecam/record.sh` (`record.sh` here is a copy) | `~/lanecam/drive_DATE.mkv`, 1280x720 MJPEG, 30-40 GB per hour. Copy it to `data/` |
| Browser copy | `ffmpeg -i data/DRIVE.mkv -c:v h264_nvenc -preset p4 -cq 28 -g 15 -pix_fmt yuv420p -movflags +faststart data/DRIVE.mp4` | video for the viewer |
| Detect | `python live/lanes.py data/DRIVE.mkv` | `DRIVE.res18.json`, raw points of the two lines. About 100 frames/s on Tav |
| Clean | `python live/track.py data/DRIVE.res18.json` | `DRIVE.res18-clean.json`, a trusted lane or "off" for each frame |
| Steer | `python live/steer.py data/DRIVE.res18-clean.json` | adds the wheel angle to that file. Rerun it after every `track.py` |
| openpilot | `python live/comma.py data/DRIVE.mkv` | `DRIVE.comma.npz`: the lanes, path, steering and speed from openpilot 1.0's driving model. |
| Simulate | `python video/simulate.py data/DRIVE.mkv START END` | `figures/simulated_*.mp4`: both systems steer a simulated car through that part of the drive, side by side |
| Watch | `job start car-viewer -- .venv/bin/python video/viewer.py` | http://tav:7440, and `/label` for labeling |

Use the python in `.venv`. The docstring at the top of each script describes its method and its output.

- **openpilot's model:** the small one of openpilot 1.0 (MIT license), in `models/openpilot_1.0_small.onnx`. `comma.py` says where to get it.
- **Detector:** Ultra-Fast-Lane-Detection v2 with TuSimple weights, in `models/`, from [PINTO_model_zoo entry 324](https://github.com/PINTO0309/PINTO_model_zoo/tree/main/324_Ultra-Fast-Lane-Detection-v2) (its `download.sh`). It sees a crop of the frame (`VIEW` in `lanes.py`) that matches its training videos. With the full frame, the left line is badly wrong.
- **Cleanup:** fits a smooth line to each side, then checks lane width, parallel lines and sudden jumps. It can follow one line for up to 2 seconds, and keeps the last lane for up to 0.3 seconds when it sees neither. Those limits come from hiding lines in the four drives, see the comments in `track.py`. It only uses the past, so it can run live.
- **Steering:** pure pursuit, aiming 1.5 seconds ahead, limited to 1.5 m/s² of sideways acceleration (9 degrees at the wheel at 55 mph), 15 degrees and 20 degrees per second. The 1.5 is Ethan's choice and the rest are Claude's guesses, not tuned on a car. The sideways limit also holds for openpilot's model.

Git holds the code, the labels with their pictures, and the viewer's marks. Drive videos, detections, models and figures are not in it: the first drive's video exists only on Tav (`data/`) and Gale (`~/lanecam/`).

## Evaluation

- `data/labels/labels.jsonl` holds hand labels for 150 of the 215 pictures in `frames.json`. **They can't be regenerated.** If a picture appears twice, the last line counts.
- `python video/evals.py RUN.json ...` scores runs. "WRONG" means a trusted lane whose center is over 30 cm off, or a lane where there is none.
- `python video/stress.py` repeats this with damaged video. `python video/gallery.py data/DRIVE.res18.json` makes `figures/raw_vs_clean.html`.
- **Choose settings on the tune split only.** The test split has not been scored. The limits in `track.py` were chosen after looking at the whole drive, so only a new drive is a fully fair test.
- Don't rerun `pick_frames.py`: it picks the pictures that the labels belong to.

Tune split, frames right / WRONG / off:

| | Raw `res18` | Cleaned |
|---|---|---|
| Random highway (35) | 35 / 0 / 0 | 34 / 0 / 1 |
| Hard frames (34) | 8 / 20 / 6 | 20 / 2 / 12 |

The two wrong ones, at 4:32 and 17:26, are where the right edge leads away at a junction. With 0 wrong in the 35 random ones, the true rate could still be about 10%. Two labels of the same line are typically 1 cm apart. The larger `res34` model is not clearly better.

## Known problems

- **Auto exposure gets stuck at its darkest value.** The first drive is dark and purple from 11 to 29 minutes. On 2026-12-31 it happened within 12 seconds of a U-turn, probably when the camera faced the low sun. After a reset it can also stop at a value that is too bright. `drive.py` watches the brightness of the road, and after half a second sets a better exposure and gives it back to the camera (`watch_exposure`). At night it leaves the camera alone. By hand: `v4l2-ctl -c auto_exposure=1`, set `exposure_time_absolute`, then `auto_exposure=3`.
- **Rain:** in samples of the wet drive of 2026-12-23, 13:27, the lane was trusted in about 20% of the frames, against 85% that morning.
- **Slow to switch on:** one bad frame restarts the half-second wait.
- **One-line mode is the riskiest part.** Where the road widens at a side road, it can follow the edge that leads away: more than 30 cm off at 4:32 and 17:26 of the first drive. Stopping sooner when the lines disagree was tried: it doubled to quadrupled the dropouts and did not reliably prevent these.
- **A camera turned sideways is not detected.** A 2 degree tilt is.
- **The model's own confidence is useless:** it barely drops when a line is wrong.
- OpenCV seeking by time in the mkv is off by up to a few tenths of a second. Read frames by packet position, as `pick_frames.py` does.

## Guesses to replace with measurements

| Value | Now | How to get it |
|---|---|---|
| Lens height | 1.52 m, from assuming a 12 ft lane | tape measure |
| Lens distance from the car's centerline | unknown; it aims for the usual 30 cm right of the lane center | tape measure |
| Speed | `steer.py` alone assumes 55 mph. `drive.py` uses the car's | |
| Steering ratio, understeer | 18.5 and 0.0014 s²/m, fitted to the drive of 2026-12-25. Only 32 s of it were above 80 km/h | the same fit with more highway |
| Focal length | 907 px | calibrate the camera |

`HORIZON`, `CENTER_X` and `VIEW` belong to the camera's aim in the first drive. For any other aim, `calibrate.py` measures the difference.

## Hardware

- **Camera:** Logitech "1080P Pro Stream", taped behind the mirror. It needs a rigid mount. Current aim, measured on 2026-12-30: far end of the road 57% of the way down the picture and 47% across.
- **Steering:** an ESP32 between the torque sensor and the power steering computer. Wiring and use are in `notes/power_steering_computer.md`.
- **CAN adapter:** an MKS CANable V2.0 Pro, with patched firmware because the seller's ignores listen-only mode. It goes on the OBD port with its termination off, in listen-only mode while driving. Wiring and firmware are in `notes/power_steering_computer.md`. On Gale, `python scratch/canlog.py` in `~/lanecam` records, and `python scratch/probe_lka.py` is the parked test of the power steering computer, which sends to the car. Both need `can_adapter.py` next to them. Steering angle, driver torque, pedals, gear and blinkers were read from the parked car on 2026-12-24.

## Next

The steering hardware has its own list, in `notes/power_steering_computer.md`. On the software side:

1. **Try the learning on the road** (`live/wheel.py`, `live/steer.py`). It has only run on models of the wheel.
2. **Record a drive with the new camera mount**, in daylight. The camera is calibrated from the night drive of 2026-12-30, and its USB connection kept dropping there.
3. **Compare the wanted angle with the driver's** on that drive, then tune: look-ahead time, limits, and whether it weaves.
4. **How handing over and braking should work:** try both choices on the road.
5. **Lane detection:** rain and wipers, one-line mode, the slow start. Label some of the new footage as a fresh test.
6. Slow trim for wind and road slope. It can only be tuned while driving.

What can go wrong, and what hasn't been tested, is under "Risks" in `notes/power_steering_computer.md`.
