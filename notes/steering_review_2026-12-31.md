# Steering safety and reliability review • 31 December 2026

**Status, 31 December 2026.** Ethan had an agent check this review and fix a part of it. The fixes were tested at the desk, not in the car. What the checks found is in the [notes](power_steering_computer.md#checks-of-the-steering-review-2026-12-31). The text below describes the code before the fixes.

| Finding | Status |
|---|---|
| 2, 3, 5, 6, 16, 17, 21 | Fixed in the programs on the laptop: old ESP answers are left out, Off and faults last, a pause can't make the target jump, the push only shrinks when the lane is lost, a voice says when the steering ended by itself, Stop without a cable doesn't block the next start, and the wheel model pushes as fast as the ESP. Nothing on the ESP was changed, so its own checks that 2 and 3 propose don't exist |
| 1 | Open, for Ethan to decide: a closer limit for the sum of the sensor's signals, on the ESP. Why a knock on the box cuts the assist is still not known |
| 9, 12, 18 | Confirmed, not fixed |
| 4, 7, 8, 10, 11, 14, 15 | Read in the code, not repeated, not fixed. The agent judged 4 and 8 to matter less than written here: the car repeats the cruise message about every second, and the test modes skip the checks on purpose |
| 13, 19, 20, 22, 23, 24 | Not checked |

**Review recommendation.** Pause public-road steering tests while the sensor path, driver override and unintended engagement issues remain open. Selecting Off still leaves the relay contacts and splices in the driver's steering signal path. The project records a loss of assist with the box unpowered.

These are 24 findings and proposals for review. The priorities and proposed checks are the reviewers' judgments. They do not establish an agreed design, a measured failure rate or a safe operating limit.

| Where to start | Findings | Main question |
|---|---|---|
| [First priorities](#first-priorities) | 1–8 | Can the box add torque when the driver expects it to stop? |
| [Additional steering risks](#additional-steering-risks) | 9–14 | Can a bad input, retained correction or output fault affect steering? |
| [Warnings and startup](#warnings-startup-and-everyday-reliability) | 15–20 | Will the operator know what is running and whether it is working? |
| [Testing and recordings](#what-the-tests-and-recordings-can-miss) | 21–24 | Can the simulation, logs or viewer give false reassurance? |
| [Proposed regression checks](#proposed-regression-checks) | 1–24 | How would we check a fix offline? |

## Evidence and scope

The review covered the working tree based on `2c993cf`, including the uncommitted wheel learning and control changes. The recordings came from earlier builds. Four reviewers examined the controller and integration, ESP firmware and hardware, vision and evaluation, and operations. Source paths below are relative to the repository root. The local drive logs and figures are outside Git.

**Confidence.** The reviewers put about 99% confidence on reproduced software behavior and 95% on directly traced code paths unless indicated. These judgments apply to the specified input conditions. The frequency of those conditions on the road and the physical response of the vehicle remain unknown.

**Units and modes.** Added Nm means the torque the box represents to the power steering computer. Motor torque, wheel motion and vehicle trajectory require separate measurements. In Off, the relays connect the sensor directly to the steering computer. In pass-through, the ESP recreates the driver's signal with zero requested addition. In lane mode, the program can add a push. The vision model counts right as positive. The controller and ESP count left as positive.

For external context, see NHTSA's [functional safety assessment of automated lane centering](https://www.nhtsa.gov/sites/nhtsa.gov/files/documents/13498a_812_573_alcsystemreport.pdf), especially its discussion of driver override, steering system health and handoff.

## How failures can combine

**The recorded interruption at about 60 mph** connects findings 2, 3, 5, 16 and 22. The [drive notes](power_steering_computer.md#plugging-in-starts-everything-2026-12-31) describe the recovery. Times below are local on December 31.

| Time | Evidence | What remains uncertain |
|---|---|---|
| 17:17:32 | A 393 ms gap between decisions ended with 20 ESP sensor blocks arriving together. The last row still says steering at full share. | Why the laptop stalled and how old each input was when used. |
| 17:17:33 | The earlier program encountered a damaged CAN adapter line, `72B`, and exited the control loop. The recorder saw the process disappear. | Whether the driver heard the program's own warning. The reviewed parser skips this malformed line. |
| During recovery | There was a 1.497 s gap between steering-fault messages. Pass-through returned about 1.8 s after the failure with wheel angle 1.6° and hands near 0.1 Nm. | No steering fault was reported around the gap. The transition itself is incompletely observed. Behavior under load is untested. |
| 17:17:38 | The health sample showed 54 excess replies and 118 garbled lines. | The counter alone cannot establish what was repeated or whether it affected control. |
| 17:17:43 | The log shows cruise ending, then engaging and steering resuming. | This was a fresh cruise transition. The unintended re-engagement cases below were reproduced separately offline. |

The local evidence is in `data/drive_2026-12-31_17-09-25.control.csv`, its matching sensor and CAN logs, the next run starting at 17:17:34 and `data/health_2026-12-31_17-09-23.jsonl` lines 220–258.

**Two further combinations to test.** A frozen picture can keep lane confidence high, while a stale frame rate keeps the supervisor reporting Ready. If vision eventually gives up, the controller can increase torque during the fade (7, 15, 6). Separately, a replay tab can survive a source switch, issue a live test request and lose its connection while the request remains active (8, 19). Both are plausible chains assembled from separate checks. Neither was observed end to end in the car.

## First priorities

### 1. A bad sensor signal can be turned into plausible steering input, even in pass-through

[`firmware/esp/src/core.c:30–36,46–55,71–86`](../firmware/esp/src/core.c#L30) · [`live/drive.py:449–455`](../live/drive.py#L449) · [`notes/power_steering_computer.md:803–807`](../notes/power_steering_computer.md#L803)

**Reproduced in compiled C.** With zero added push, changing the ADC readings from (1748, 1766) to (1348, 1766) mV in one millisecond changed the estimated output from +0.014 to −2.387 Nm. The sum still passes. The code regenerates two complementary outputs, hiding the original discrepancy. Changing the inputs to (2248, 1266) mV produced about +5 Nm. The 3 Nm and 15 Nm/s limits apply only to the added part. Nine bad milliseconds followed by one accepted sample can also avoid the fault indefinitely. The laptop logs jumps after the fact.

**Separate physical evidence.** Moving the unpowered box has caused loss of assist. In a separate test, knocks with the relays at rest produced +7 Nm readings and a fault. The notes report both wires moving by up to about 800 mV in the monitored test. The recorded extremes do not establish the exact simultaneous pair or what would happen with the relays energized. The largest single-millisecond changes in pass-through in the 15:36:11, 17:09:25 and 17:17:34 logs were 44, 87 and 32 mV respectively. The jump logger uses 200 mV.

**Proposal.** Treat the unresolved connection fault as independent of software. On the ESP, check each channel, rapid differential changes and repeated short failures before reconstructing the signal. Establish thresholds and the response to a fault on a disconnected bench using normal turns and transient faults. An unnecessary relay transition can itself interrupt assist. A hard rate limit on all driver input could also delay a real evasive maneuver.

### 2. A stale ESP reply can suppress driver takeover

[`live/esp_link.py:44–65`](../live/esp_link.py#L44) · [`live/pilot.py:88–106,110–139`](../live/pilot.py#L88) · [`firmware/esp/src/core.c:57–80`](../firmware/esp/src/core.c#L57)

**Reproduced with the lane controller and compiled ESP core.** At 26.8 m/s, fixed wheel angle 0°, target +5°, the controller reached +3 Nm. The simulated driver opposed it with −2.744 Nm. With healthy replies the added torque reached zero in about 220 ms. Dropping only the replies held +3 for about 520 ms. Repeating the previous valid reply held +3 through the entire 1.6 s test. The ESP sees the new driver input and passes it through, but the stale laptop keeps adding torque against it. The ESP timeout sees a stream of new commands.

Every valid reply refreshes the laptop's timer. The echoed number and uptime do not have to advance. The firmware also accepts repeated commands. After a moving restart the recorder showed **54 excess replies and 118 garbled lines** at 26.86 m/s (`data/health_2026-12-31_17-09-23.jsonl:254`). This supports a real link anomaly. It does not establish that stale replies controlled an actual takeover.

**Proposal.** Enforce a final driver override on the ESP using current sensor values. Require recent advancing replies tied to requests in this run, invalidate prior traffic on restart, and reject expired or duplicate actuation. Allow individual lost responses without accepting indefinite repeats. Exercise each direction of the link separately.

### 3. Off and fault lockouts have several ways back to steering

[`live/drive.py:456–483`](../live/drive.py#L456) · [`live/pilot.py:44–48,95–108`](../live/pilot.py#L44) · [`live/plug.py:107–135`](../live/plug.py#L107) · [`firmware/esp/src/core.c:62–65`](../firmware/esp/src/core.c#L62)

- **Fake car and recorded video.** After explicitly selecting Off and confirming the ESP was Off, a cruise SET at 21.8 m/s switched the relays on and reached lane steering. When Off and SET arrived in the same control tick at 25 m/s, SET won without an Off command. This also bypasses the supervisor's wait for the first standstill.
- **Supervisor simulation.** After manual Off or a sensor fault at 25 m/s, losing only the angle message long enough for one supervisor observation cleared the lockout. Recovery requested pass-through. Even a failed first switch can set the permission to reconnect while moving because the supervisor counts a request with `state=switching, esp=off` as success.
- **Pilot plus ESP simulation.** The laptop saw 0.003 Nm, then the driver reached 2.53 Nm before START arrived. The relay still switched. The ESP checks the sum, with no local calm-wheel check.

**Proposal.** Put the final decision in one place in the control loop. Off and faults win over SET. Only confirmed, authorized pass-through can start lane following. Keep first startup, explicit Off, a fault and an authorized moving reconnect distinct. A missing message is insufficient evidence of ignition off. Check the wheel again on the ESP at switching time. This retains the requested reconnect behavior after a genuine dropout.

### 4. A lost cruise message can leave steering on through braking

[`live/car.py:5,21–23,67–74`](../live/car.py#L5) · [`live/drive.py:475–482`](../live/drive.py#L475) · [`live/pilot.py:42,63–79`](../live/pilot.py#L42)

**Fake car.** Started via cruise, suppressed only 0x399, then held 0x224 brake true. After three seconds it still showed steering, cruise true, brake true and no missing messages. Restoring the cruise-off frame ended it. The controller forgets whether the dashboard or cruise requested lane mode. The dashboard default of continuing through braking therefore applies if the cruise cancellation is lost.

In four December 31 recordings the median 0x399 interval was 1.02 s, with earlier updates on changes. Even one dropped cancellation can cost roughly a second. A dropped blinker-on update can cost around 10 s on 0x614. The intervals were measured. The lost updates are hypothetical.

**Proposal.** Preserve how steering was engaged. End cruise-initiated steering on the independent brake signal, expire stale cruise status and require a fresh transition to re-engage. Preserve the separate dashboard policy. Check whether a faster redundant blinker signal exists before relying on the sparse one.

### 5. A control stall can reapply torque and overshoot the angle limit

[`live/drive.py:417–445,482–483`](../live/drive.py#L417) · [`live/can_adapter.py:55–67`](../live/can_adapter.py#L55) · [`live/wheel.py:111–131`](../live/wheel.py#L111) · [`live/test_drive.py:110–119`](../live/test_drive.py#L110)

**Recorded.** At 17:17:32 and 26.8 m/s, control decisions were 393 ms apart. Twenty consecutive 20 ms ESP blocks received one timestamp. The next row still says steering at full share, reports +1.906 Nm from the ESP and asks for +0.992 Nm. The CAN torque reading had already fallen to +0.65. See `data/drive_2026-12-31_17-09-25.control.csv:24344–24345` and the matching `.sensor.txt:24351–24370`. This is strong evidence of a backlog, distinct from the later 17:19 wall-clock jump. That drive ran `bd96493`.

**Offline replay.** Freezing the control process for 650 ms while the fake car and ESP kept running let the ESP reach zero. On resume, a fixed push returned to 3 Nm without another request. In a separate lane replay, steering resumed within about 120 ms. Buffered data gets the current read time. The full time gap also enters the controller as one step. At 25 m/s a step from straight to the 8.99° limit gave a peak **internal target of 17.02°** after one 380 ms gap, versus 9.25° at regular 20 ms steps. The wheel itself was held fixed.

**Proposal.** On a missed control deadline, stop adding torque, discard the backlog, clear transient state and require fresh inputs and deliberate re-engagement. Check elapsed time again immediately before sending. Bound the final moving target and its velocity, including after driver handoff. The cost is a disengagement on a long laptop stall. The current freeze test checks that the process survives resumption, without checking whether torque returns.

### 6. The lane-loss fade can increase torque or reverse it after the stop tone starts

[`live/pilot.py:122–139`](../live/pilot.py#L122) · [`live/wheel.py:111–126`](../live/wheel.py#L111) · [`live/drive.py:484–488`](../live/drive.py#L484)

| Wheel held at | Last requested angle | Duration before loss | ESP push just before loss | Peak after loss | Time to peak |
|---|---|---|---|---|---|
| 0° | +8° | 120 ms | +1.85 Nm | +2.49 Nm | 106 ms |
| +1° | −3° | 40 ms | +0.67 Nm | −1.73 Nm | 182 ms |

The local plot is `figures/steering_review_fade_2026-12-31.png`. The table preserves both results for checkouts without the plot.

**Reproduced.** I ran the pilot every 20 ms and compiled C core every millisecond, with fresh healthy inputs, 25 m/s and the wheel fixed. After settling at the current angle, I supplied a final target and then no lane. The first run increased the push. The second reversed it. Both reached zero by 700 ms.

Only the share declines. The controller keeps pursuing the last target. The state immediately says Waiting and the program requests the stopped sound. The freeze test checks small increments only until the first zero, so it can miss a reversal.

**Proposal.** Keep the benefit of gradual unloading in a curve, but constrain actual added torque during loss to the same direction and a declining magnitude. Distinguish a takeover warning from confirmation of zero. Test both signs through the entire fade, including a returning lane and driver opposition.

### 7. The default model can steer without usable pictures

[`live/comma.py:127–133,180–202`](../live/comma.py#L127) · [`live/drive.py:125–160,261–285,435–442,501–505`](../live/drive.py#L125)

**Reproduced with the local OpenVINO network at 25 m/s.** Black video from startup yielded a +0.95° rightward request from 2.00 through 4.00 s. The first frame initializes the “last sure” time even if the model has never seen a line. Warmup ends after 2 s and the timeout is 4 s. A single line in one frame above 0.2 resets the timeout.

Fresh random pixels with values 10–14, seed 2026, shift [−107, 19], 201 frames at 20 Hz, yielded “both” at 10 s, confidence 0.213 and 0.204 and a +0.95° rightward request. Repeating the frame at 160 s in the 15:58:47 drive for eight seconds also stayed eligible, with final line confidences 0.652 and 0.784. A real recording has two road-region means of 254.9/255 while steering with both confidences above 0.93 (`data/drive_2026-12-31_15-58-47.lanes.jsonl:1642–1643`). That does not establish a wrong turn there.

The 0.4 s age check starts when Python has received the JPEG. Capture, recording stalls, ffmpeg and the pipe precede that timestamp. A stream of repeated pictures looks fresh. After a gap, the sampling schedule resets while the model memory and warmup survive.

**Proposal.** Require positive evidence before acquisition and after a gap. Separate that from the grace period for a lane already acquired. Carry the [capture timestamp and sequence](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html) through the pipeline. Test frozen scenes while moving, saturation and low contrast independently of lane confidence. Night recordings contain genuinely dark roads, so a mean-brightness cutoff alone would lose useful operation. If automatic exposure restoration fails, verify the camera mode directly. The current path can leave manual exposure active when brightness comes back in range (`drive.py:121–125,242–258`).

### 8. Replay and destructive test controls share live steering authority

[`live/drive.py:308–334,456–474,554–589`](../live/drive.py#L308) · [`live/pilot.py:63–79,134–139`](../live/pilot.py#L63) · [`live/dashboard.html:94–121,163–171,434–441`](../live/dashboard.html#L94)

- **Traced.** The test-only `--video` option by itself can use recorded frames with automatic discovery of the real steering box and CAN adapter. Cruise remains enabled and the page identifies the source as live. The normal `--test` replay option substitutes fake devices.
- **Reproduced in memory.** With the simulated brake held, brake pause selected and speed 25 m/s, fixed Push still reached 3 Nm. Angle and Push bypass lane-specific gear, speed, blinker and brake gates. They have no expiry if the page closes. Crash and Hang are also accepted while moving. The prior parked crash tests recorded a false 7 Nm sample in three of four cases (`notes/power_steering_computer.md:693`).
- **Traced across two tabs.** A tab displaying a recording can send an unqualified command after another tab switches to live. Requests carry no run, source or age. A delayed command can also outlive the view that issued it. I verified acceptance by the handler, without exercising browser races on Gale.

**Proposal.** Keep video injection in the fake-device harness. Tie commands to the displayed run and source and reject stale ones at execution. Keep crash and hang out of normal live operation. Put intentional rolling tests behind explicit separate arming with continuous limits, expiry and release on loss of the operator. A parked-only rule for every test would remove an existing workflow. Keep stopping easy.

**Access boundary.** `live/web.py:5–11,28–36` trusts the entire shared address range on all interfaces. [Tailscale documents that range as shared with carrier networks](https://tailscale.com/docs/concepts/tailscale-ip-addresses). Use actual interface and operator authorization for write access. I did not test external reachability or inspect Gale's network rules.

## Additional steering risks

### 9. Invalid numbers can become full right steering

[`live/comma.py:191–202`](../live/comma.py#L191) · [`live/steer.py:88–101`](../live/steer.py#L88) · [`live/drive.py:396–408,438–442`](../live/drive.py#L396) · [`live/pilot.py:77,137–139`](../live/pilot.py#L77)

**Injected fault.** A nonfinite lane value (NaN) survives the missing-value check. Python's ordered minimum and maximum select the negative angle bound. At 25 m/s with a fixed straight wheel the pilot sought −8.99° and asked for −3 Nm. A nonfinite offset can also contaminate the saved correction and produce invalid JSON for the browser. I saw no evidence the model actually emitted NaN on those drives. Validate finiteness and bounds before use, learning, loading and saving. Invalid data should suspend steering and give a clear reason.

### 10. Off preserves controller memory, and the two takeover settings differ before takeover

[`live/pilot.py:44–48,83–86,105–125`](../live/pilot.py#L44) · [`live/wheel.py:100–130`](../live/wheel.py#L100)

**Reproduced.** Pass clears the wheel controller. Off returns without clearing its target, motion or accumulated error. With a fixed wheel at zero and +3° requested for 3 s, a direct Off → lane transition with a fresh zero target still asked for +1.45 Nm after one second. The same experiment from a fresh controller has a smaller baseline because of its default pull. An intervening Pass clears the old error. Reset transient state on every exit from control and initialize from the measured wheel angle on entry.

With +5° requested at 25 m/s, the wheel fixed straight and −2.4 Nm of driver opposition, “it stops” still requested +3 Nm, versus +0.2 Nm for “it gives way.” Stop bypasses gradual reduction until the 2.5 Nm threshold. Consider retaining gradual reduction for both and letting Stop decide whether to remain disengaged. The cost is less assistance when the driver is deliberately helping.

### 11. The car reader accepts plausible but corrupted values

[`live/can_adapter.py:14–19,55–67`](../live/can_adapter.py#L14) · [`live/car.py:17–64`](../live/car.py#L17) · [`live/drive.py:428–434`](../live/drive.py#L428)

**Measured and injected.** All 371,626 frames of IDs 025, 260 and 0B4 in the four runs below matched the low byte of the sum of the two ID bytes, payload length and all preceding payload bytes. The reader checks hex format and the transmitted length only. A single hex digit change in a recorded 0B4 frame passed and changed decoded speed from 6.71 to 18.09 m/s. A self-consistent short angle frame can instead raise an exception and end control. I found no corrupted checksum among those samples.

Require known lengths and validated per-ID checks before updating freshness. Avoid applying that checksum indiscriminately to IDs such as 399. The fake adapter rewrites payloads and would need corresponding valid fixtures. The adapter also discards the setup response after requesting listen-only operation (`can_adapter.py:44–50`). Its firmware identifier and a requested mode alone do not verify the effective mode.

### 12. A steering correction learned at highway speed carries into low speeds

[`live/steer.py:72–101`](../live/steer.py#L72) · [`live/drive.py:396–408,438–442,472–473,498–500`](../live/drive.py#L396)

**Measured and calculated.** The saved bend reached −0.2 m/s² in the 17:17:34 recording. At the limit it adds 1.20° at 25 m/s and 9.11° at 8 m/s before the final clamp. Below 13 m/s it can still act but cannot adapt. Changing the aim slider leaves it in place. The [first lane-following notes](power_steering_computer.md#first-lane-following-on-a-road-2026-12-31) describe a 0.3 m bias on one lower-speed stretch. Its cause remains uncertain.

Keep the long-term position preference distinct from short-term steering trim. Reset or decay trim on major speed, mode or preference changes and warn on sustained saturation. This trades some repeatability on a familiar road for less bias on the next road.

### 13. The alternate tracker can pass evaluation with impossible geometry where it steers

[`live/track.py:84–92,136–168`](../live/track.py#L84) · [`live/steer.py:62–68`](../live/steer.py#L62) · [`video/evals.py:20–21,37–50`](../video/evals.py#L20)

**Reproduced.** At 25 m/s the aim is 37.5 m ahead. The first usable sampled row is 438, about 29 m out. Movement and scoring use rows 620 and 500, about 6 and 13 m. The width test omits differences in curvature. In 42 synthetic frames at 20 Hz, changing only the right line's curvature coefficient from 0 to 4000 produced a trusted pair, 3.64 m fitted width, 8.02 m projected width at the aim point and +8.98° right, nearly the limit. The evaluator scored it right. Negating the coefficient can produce crossing lines. The cleaned run `data/drive_2026-12-22_09-54-51.res18-clean.json` at 1044.484 s projected 8.09 m there.

Validate both edges and their separation through the distance actually used. Shorten the look-ahead or decline to steer when the fit is unsupported. Evaluate the resulting angle too. This finding concerns the optional detector.

### 14. The box reports intended outputs and can switch without confirmation

[`firmware/esp/src/main.c:107–113,130–144`](../firmware/esp/src/main.c#L107) · [`live/drive.py:513–515,534–539,590–592`](../live/drive.py#L513) · [`live/start.py:34–39,51–66,139–150`](../live/start.py#L34)

The boot test reads high and low levels. Runtime status reports intended DAC values. The car's independent report of the torque it sees on the wires is logged but never checked for sustained mismatch. A failed contact could look like pass-through until the car reports a fault. Use time-aligned evidence allowing for saturation, switching and measurement delay. An instantaneous comparison risks false trips. The largest single-row discrepancy in three sampled drives was 1.88 Nm, while the 99th percentile was at most 0.30 Nm.

An operator restart or flash can pass the movement guard on missing state, absent speed or an error even with known speed. The dashboard restart path also accepts a restart during steering. Shutdown writes one Off command without awaiting confirmation. A camera-thread failure deliberately requests zero added torque while keeping pass-through. A subsequent restart or flash therefore cannot assume the relay is physically off. Require verified stationary conditions for disruptive maintenance and distinguish confirmed release from unknown. Keep an emergency stop independent of maintenance checks.

**Future board.** `board/README.md:3,30–40` describes an unbuilt board with different pins, output hardware and planned readback. `board/circuit.py:28` grounds the MCP4822 synchronization input. The [Microchip data sheet, sections 3.5 and 5](https://ww1.microchip.com/downloads/en/DeviceDoc/20002249B.pdf) explains the output latch. Test interruption between channel writes and output mismatch on a bench. This is a design question for the new board, separate from observed faults on the current box.

## Warnings, startup and everyday reliability

### 15. The dashboard can look healthy after control or the camera has stopped

[`live/drive.py:296–302,523–530`](../live/drive.py#L296) · [`live/plug.py:85–86,107–121`](../live/plug.py#L85) · [`live/start.py:90–107`](../live/start.py#L90) · [`live/dashboard.html:410–466`](../live/dashboard.html#L410)

**Reproduced with synthetic snapshots.** Repeating an unchanged state for 600 s still counted as answered. A 45 s old image with a stored nonzero frame rate still yielded Ready. The dashboard has its own thread, so a blocked control loop can keep returning its last snapshot. A frozen camera can also retain the previous rate while the pilot waits. On the page, unchanged timestamps leave the previous banner intact.

Have the supervisor monitor advancing decision and image counters against its own clock and distinguish connected, ready, steering, handing back and unknown. Mark stale controls and images immediately. Require a fresh ESP confirmation before saying Ready. Avoid automatically cycling relays on a UI timeout.

### 16. A process exit or late audio startup can swallow the warning

[`live/recorder.py:122–140,161–163`](../live/recorder.py#L122) · [`live/plug.py:263–266,285–293`](../live/plug.py#L263) · [`live/drive.py:350–352,484–488`](../live/drive.py#L350)

**Reproduced with mocks.** A moving lane-following snapshot followed by no process produced a log entry and no recorder alert. The recorder alerts only on a returned error or an observed device loss. A supervisor restart can hide either transition. In the 17:17:33 incident the recorder logged disappearance and return. Whether the driver heard the program's own tone is unknown. Also, when audio became available four seconds after readiness, the supervisor had already marked the sentence spoken. Only the chime played. This applies to fault phrases too.

Make unexpected loss of active steering independently audible. Keep pending audio separate from displayed text and check playback completion. The recorder's monitoring thread can die while the main journal reader keeps the unit alive. Supervise both.

### 17. Stop while unplugged can disable the next autostart

[`live/start.py:139–146`](../live/start.py#L139) · [`live/plug.py:89–99,261–262,309,318–322`](../live/plug.py#L89)

**Reproduced with mocked devices.** Stopping when no cable is present sets Hold. The idle path never sees an unplug transition to clear it. On the next connection the daemon stays held and neither wakes the rest nor starts control. Scope Hold to the connected session. Include a test for lid close and sleep during the five-second unplug debounce.

### 18. Starting from camera-only mode can repeatedly crash the supervisor

[`live/plug.py:115–135,318–329`](../live/plug.py#L115) · [`live/dashboard.html:388–390`](../live/dashboard.html#L388) · [`live/start.py:109–116`](../live/start.py#L109)

**Reproduced with a partial snapshot.** With all devices present, releasing Hold on a camera-only process can reach `abs(None)` because there is no hands reading. The service restarts into the same situation. A separate status call can read mode before the first control snapshot exists. Recognize partial and starting configurations before using steering fields.

### 19. Some dashboard actions can fail silently or leave stale information

[`live/dashboard.html:113–144,410–466`](../live/dashboard.html#L113) · [`live/drive.py:308–334,456–475`](../live/drive.py#L308)

**Traced.** Most controls ignore HTTP errors. Even a successful response generally means queued, with no indication of application or rejection. A bad setting can raise in the control loop. The image loop catches TypeError only, so a decode rejection of another type can terminate image polling while telemetry continues. Escape or space sends Pass whenever the cached mode differs from Off, including an unknown mode. A stale stop shortcut can thus request relay activation. Provide a stop-only action that never increases authority, validate requests before queuing and reflect actual applied state.

### 20. Deployment can report success or show a version that is not running

[`tools/gale.py:53–75,95–125`](../tools/gale.py#L53) · [`live/drive.py:294–295,401`](../live/drive.py#L294)

**Traced.** The stop wrapper prints the remote result and discards its exit code. Status prints the checkout commit. A code transfer can update that checkout before a restart is refused, while the old process continues and serves newly read dashboard HTML. Propagate failures, expose the running commit and reject incompatible UI commands. Keep deployment, activation and reporting distinct.

## What the tests and recordings can miss

### 21. The bench changes torque more slowly than the ESP

[`tools/bench.py:145–160`](../tools/bench.py#L145) · [`firmware/esp/src/core.c:66–80`](../firmware/esp/src/core.c#L66) · [`live/wheel.py:126–145`](../live/wheel.py#L126) · [`tools/learning.py:27–53`](../tools/learning.py#L27)

**Reproduced.** The simulator freezes the output for the first 5 ms of every 20 ms decision. The real core keeps following the previous command. At 200 ms of a 3 Nm step with the same 5 ms delivery delay, the bench reached **2.25 Nm** and compiled C reached **2.925 Nm**. Effective sustained rise is 11.25 versus 15 Nm/s. Reversals also differ. Carry the old command until the new one arrives. Compare both directions and dropped commands against the compiled core before relying on rankings. The bias in closed-loop overshoot may go either way.

The new learner estimates motor help from the requested push before the ESP slew limit, without measured driver input. In the four earlier drives, absolute differences over 0.5 Nm between a full-share lane request and the next reported ESP push occurred in about 8–19% of adjacent decisions under 40 ms apart. Some of this is reporting latency. The statistic does not measure learning error. Replay breakaways with aligned delivered torque and driver input and compare learned values. The 11-test bench fit covers 11–17 mph, so highway results remain extrapolations.

### 22. A fast restart cuts off the diagnostic window

[`live/drive.py:357–363,540–542`](../live/drive.py#L357) · [`live/plug.py:107–110,273–279`](../live/plug.py#L107) · [`live/start.py:60–66,79–81`](../live/start.py#L60) · [`tools/report.py:43–52`](../tools/report.py#L43)

The intended 20 seconds of post-error CAN logging belongs to a daemon thread in the process being restarted. In the 17:17:33 failure, logging continued about 0.104 s after the last decision and the next steering-fault message came 1.497 s after the preceding one. Keep collection independent or mark the missing interval explicitly. A silent interval cannot confirm a clean switch.

The report computes gaps only between two samples. In the 10:55:18 run it missed 159.3 s at the end without 025, possibly ignition off. Wall-clock corrections can conversely look like pauses. Log monotonic acquisition and decision times alongside wall time, and label leading and trailing gaps.

### 23. Evaluation can score the wrong drive, or a model that declined to steer

[`video/evals.py:37–50,79–92`](../video/evals.py#L37) · [`video/stress.py:65–75`](../video/stress.py#L65)

The nearest timestamp wins regardless of drive identity or coverage. A short or unrelated run can silently receive scores against December 22 labels. The evaluator also infers Off from missing coordinates. Openpilot can return coordinates while declining to steer. In the 15:58:47 and 17:09:25 logs all 2,027 and 1,732 Off frames respectively still had the four sampled coordinates. Validate drive and time coverage, respect explicit state and distinguish detection quality from steering eligibility. The existing stress script exercises the alternate detector. It gives no coverage for the default controller's temporal behavior.

### 24. The viewer can load camera metadata as a detection run

[`video/viewer.py:27–28`](../video/viewer.py#L27) · [`video/viewer.html:80,336–355`](../video/viewer.html#L80) · [`video/finish.py:25–45`](../video/finish.py#L25)

The run list includes aim and parts JSON. With only aim and live available, aim sorts first and lacks the required rows. The local listing reproduced the bad entry. Filter by run schema. Also preserve the active model and the corrected, limited target per decision. The current export uses the first model name and the raw frame steering output, so a replay can misrepresent what drove the wheel.

## Suggested order of work

1. **Contain unintended actuation.** Keep the unresolved physical assist loss separate from the software backlog. Isolate test and replay operation, make stop dominant and enforce driver override and signal checks locally. Test without vehicle actuation.
2. **Make stale input detectable.** Exercise the ESP link, car data, camera and control deadlines independently. Test loss in one direction, duplicate old data, then recovery under driver load. Verify no automatic return of added torque after a control fault.
3. **Make handoff observable.** Trace actual push until zero, through both signs and fresh lane reacquisition. Confirm the alert is delivered even when the steering process dies and that dashboard commands cannot cross sessions.
4. **Recheck learning and evaluation.** Compare bench traces with compiled firmware, then run vision loss, repeated frames, exits and speed changes through the complete offline stack. Fix the supervisor and reporting cases alongside their regression tests.

The biggest simplification would be to let the supervisor own process lifetime and have the control loop decide whether steering is allowed from current evidence. Give the ESP final authority to remove an added push. This removes the need for the supervisor to infer safety state from dashboard text such as “the ESP …” and makes combinations like Off plus SET directly testable.

## Proposed regression checks

These are proposed tests for the fixes. The next section lists the checks actually run. Use simulated devices and the host build of the ESP core for software tests. Electrical measurements would need a separate disconnected bench. Several tests depend on a decision about when to allow re-engagement or how to respond to a sensor fault.

| Finding | Offline test | What to check |
|---|---|---|
| 1 | Replay normal turns, the one-wire step, opposite steps and repeating nine-bad, one-good samples. | Detect implausible input before converting it to torque. Check real fast turns for false trips. |
| 2 | Repeat a valid reply while the driver opposes a push. Test a silent return path, duplicated commands and an ESP reboot separately. | Local override removes the addition despite continued laptop commands. Old traffic cannot keep the link fresh. |
| 3 | Combine Off with SET, drop only 025 after a fault, fail the first switch, and change hands between the last reply and START. | No relay activation in those cases. A genuine authorized reconnect still works. |
| 4 | Drop the cruise cancellation, hold the brake and keep other messages current. Repeat using dashboard engagement. | Cruise steering ends on braking. Dashboard behavior follows the selected brake policy. |
| 5 | Freeze and resume the controller with queued messages. Inject 380 ms between two decisions at the angle limit. | Track torque after resumption, check the final target against its limit and reject stale inputs. |
| 6 | Repeat both cases in the table, reverse the signs, and add driver input and a returning lane. | Check every ESP sample through release. A zero crossing alone cannot count as a successful fade. |
| 7 | Use black, low-contrast, saturated, delayed and repeated video, then a valid night clip. | Require usable fresh frames for acquisition and recovery. Measure false disengagements on genuine night footage. |
| 8 | Switch replay to live with a stale tab, then delay a queued request and disconnect during a test. Use fake ports throughout. | No command crosses runs. Unarmed tests cannot actuate. An armed test expires on operator loss. |
| 9 | Inject NaN and infinities into the target, lane offset and stored correction. | No saturated command, invalid dashboard JSON or corrupted saved state. |
| 10 | Accumulate error, select Off, then request straight. Sweep driver opposition on either side of the takeover threshold. | Compare with a fresh controller and check both takeover settings against the intended behavior. |
| 11 | Feed valid recorded frames, a changed hex digit, a short frame and a setup failure. | Reject invalid frames before refreshing their age. Report unconfirmed adapter mode. |
| 12 | Apply maximum bend while slowing from 25 to 8 m/s, change the aim and restart. | Check the correction, warning and retained state against the chosen persistence policy. |
| 13 | Make the two fitted lines diverge or cross at the aim point while plausible at the near rows. | Neither the tracker nor the evaluator reports an unqualified success. |
| 14 | Simulate a stuck output, lost Off acknowledgement and missing speed during a maintenance request. | Distinguish unknown from confirmed release. Block disruptive maintenance without evidence of standstill. |
| 15 | Leave HTTP responding while freezing control and camera counters separately. | Ready expires, the stale component is identified and stale controls cannot start steering. |
| 16 | Kill the fake controller, delay audio readiness and stop only the recorder's monitoring thread. | An independent observer detects each failure. Verify actual delivery of the current warning once audio is available. |
| 17 | Stop while unplugged, then connect. Repeat with a lid close during unplug debounce. | The next session starts normally. Hold still works for the current session. |
| 18 | Release Hold on a camera-only snapshot and request status during startup. | No exception, restart loop or relay request with incomplete data. |
| 19 | Return a rejected request, stall a queued setting, fail image decoding and press Escape with unknown mode. | Show rejection or uncertainty. The stop action cannot activate relays. |
| 20 | Mock a refused remote stop and a checkout update while the old process stays up. | Failure propagates to the caller and the running version remains identifiable. |
| 21 | Apply steps, reversals and missing commands to the bench and compiled core with identical delivery times. | Compare the full push traces, then reassess controller rankings and learning with aligned torque data. |
| 22 | Restart during post-error logging and end a log with one missing ID. Inject a wall-clock jump. | Mark missing coverage at either end. Distinguish clock changes from a real backlog. |
| 23 | Supply the wrong drive, a partial time range and an Off frame with complete coordinates. | Reject mismatched labels and separate model availability from geometric accuracy. |
| 24 | List a drive with aim, parts and live JSON, then replay a model switch with nonzero trim. | Only valid runs are selectable. Display the model and actual limited target for each decision. |

## Checks performed during the review

- Passed `python live/test_drive.py` (23), `python firmware/esp/test_core.py` (15), `python tools/test_tools.py` (26) and `python scratch/test_plug.py`. The drive suite deliberately kills camera and control processes. Its expected camera exception and pipe errors appeared.
- Ran `python tools/bench.py score`. The reported score was 2.57 on the current tree, subject to finding 21. Used the report and log readers for December 31 drives starting 15:36:11, 15:58:47, 17:09:25 and 17:17:34. The most recent drive builds differ from this working tree.
- Additional checks used the host-compiled ESP decision logic, simulated serial ports, recorded video, the local OpenVINO model, synthetic signals, fixed-angle controller tests and mocked supervisor states. No tuning, relabeling or held-out scoring.
- No car, live Gale, flash, actual ESP timing, relay contacts, electrical measurements, board build, browser session, actual audio delivery or road response were tested. The review did not cover every scratch experiment or the model’s training. The tests establish specific software behaviors. They cannot certify the vehicle.
