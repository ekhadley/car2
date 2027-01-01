# Steering with the car's own power steering computer

Status on 2026-12-31. **`drive.py` and the ESP's C program steer the parked car**, and hold angles without swinging. The route is option E: an ESP32 sits between the torque sensor and the steering computer. It copies the driver's own push, so the power assist feels normal, and adds a push of up to 3 Nm. The car's own motor then turns the wheel, holds an angle, and gives way when the driver pushes back. No new computer, and nothing on the steering wheel.

The car was driven in pass-through on 2026-12-31, and at 10 to 17 mph the program turned the wheel and held angles. It has not followed a lane. Two relays connect the sensor straight to the computer when the ESP stops, and in the parked car a crash and a freeze went without a fault, also during a push. Percentages are Claude's guesses. For the limits and where they come from, see "Limits in the programs", and for what can go wrong, "Risks".

## The idea

The car, a 2015 RAV4 LE, already has a strong electric motor on the steering column. Its power steering computer drives that motor, and according to Toyota's service manual, **it already takes steering torque requests from another computer**: the brake computer asks it to nudge the wheel during a skid. If we can send a request like that ourselves, the car can hold the lane without a servo or anything attached to the steering wheel.

What we don't know is whether those requests are strong enough, can last long enough, and are accepted during normal driving.

Why it is worth trying before a mechanical build:

- Nothing on the wheel, so nothing to detach for big turns and nothing near the airbag.
- The driver takes over by turning the wheel, with power assist still helping them.
- The first steps only need the CAN adapter and an OBD plug, which the project needs anyway for steering angle and speed.

## What the service manual says

From Toyota's 2014 RAV4 manual, unless marked otherwise. The car is a 2015, the same generation, but no 2015 manual has been checked. Links are at the end.

### The request from the brake computer

- "The power steering ECU assembly controls the assist torque for the power steering motor based on the assist torque request sent from the skid control ECU." [1]
- Toyota lists four uses [5]: braking and accelerating with more grip on one side than the other, front wheels sliding, and rear wheels sliding. When the front slides, it can also add resistance against the driver turning too far. So the request can push in either direction, including against the driver.
- It travels over CAN. The brake computer's signal table lists one entry to the power steering computer, "VSC data signal" [6].
- The manual does **not** give the message ID, its format, its strength, how long it may last, or the conditions for accepting it.

### The network

- The power steering computer, brake computer, engine computer, steering angle sensor and the OBD port are all on the same bus, called the V bus, at 500 kbit/s [7]. No gateway sits between them. So an adapter on the OBD port should see the steering angle and the brake computer's request (~95%).
- The factory lane departure alert, on cars that have it, uses a camera on the same bus. It only sounds a buzzer and blinks a light [8]. The manual describes no steering from it.

### The hardware

| | |
|---|---|
| Part number | `89650-42151`, read from the label in this car on 2026-12-28. The label also says `EPS12-061`, `D2`, `EATCEC0297`, `000561` and `4Z19`. The computer answers request `1A81` with `42151`. Toyota's catalog number for the same unit is `89650-42161`. Canada-built 2014-15 cars have `0R020` on the label, sold as kit `0R030` [9] |
| Maker | NSK. The label on an `0R020` also says `EPS12-030` |
| Location | Bolted to the power steering motor, on the column under the dash |
| Motor | 3-phase brushless, turns the column through a worm gear. The computer boosts battery voltage, and the motor phases swing between 4 and 35 V |
| Torque sensor | Measures the twist of a torsion bar, so it reads the driver's effort. Two signals, both about 2.5 V at rest, that move in opposite directions. The computer reports a fault if they disagree |
| Motor position | Resolver built into the motor |
| Data plug `h1` | Pin 1 ignition power, pin 4 CANH, pin 8 CANL, pin 5 TS (to the OBD port) |
| Power plug `h2` | Pin 1 battery, pin 2 ground |
| Unknown | Processor, maximum motor current, assist torque limit |

Readable with Toyota's Techstream software, and probably with our own diagnostic requests: driver torque, commanded and actual motor current, motor angle, motor voltages and board temperature [3].

### When something goes wrong

| Problem | What it does [4] |
|---|---|
| Torque sensor, motor or motor position fault | Assist reduced or off |
| Loses the brake computer (`U0129`) | Assist reduced, warning light on |
| Loses the engine computer (`U0100`) | Assist off |
| No vehicle speed for 3 seconds (`C1541`) | Assist set as if driving 87 mph, so heavy steering when parking |
| Motor or board gets hot | Assist reduced |

With assist off, the wheel still steers the car by hand, with much more effort at low speed.

## Ways to do it

| | Option | Odds | Notes |
|---|---|---|---|
| **A** | **Copy the brake computer's torque request** | ~25% | Uses a feature that this computer has. Limits are unknown |
| **B** | Send the lane keeping message that 2016-18 RAV4s use | ~1% | Message `0x2E4`, format public in [opendbc](https://github.com/commaai/opendbc). Tried while parked, with zero steering and with up to 500 of the 1500 that later RAV4s allow: no reaction. The messages were correctly formed, and this computer's status never shows a state that a lane keeping unit rests in |
| **C** | Fit the computer from a 2017-18 RAV4, tested in this car while parked | ~60% | openpilot steers those cars through it, and Toyota lists the same column and motor for 2013-18. See below |
| **D** | Change the software in this computer | ~10% | Nobody seems to have published this for a 2013-15 RAV4. Only ever on a spare |
| **E** | **Shift the torque sensor signals a little** | Works while parked, unknown while moving | Being worked on. See below |

Driving the motor directly is ruled out: its three phases bolt straight to the computer, and two drivers can't share a motor.

If all of these fail, the fallback is mechanical: a gear ring behind the wheel with a stepper, or a servo pushrod that pops off.

### E: the catch

The computer treats a shifted signal as the driver pushing on the wheel, so none of the limits of a lane keeping request apply. If both signals shift by the same amount in opposite directions, its cross-check can't notice. A fault in our circuit would therefore steer the car, up to whatever the circuit allows. So the circuit must:

- pass the driver's real signal on when the microcontroller fails, through a relay (built, see "What the relay circuit has to do"),
- add equal and opposite shifts to the two signals (done in the ESP's program),
- limit the shift. **Today only the ESP's program does that**, at 2 Nm. A wrong program could fake up to about 5 to 6 Nm, which the computer would accept.

It has to sit in between. Tapping is enough for listening, but the sensor holds its voltage too firmly to be pushed around. Only wires 2 and 7 are intercepted. Ground (1) is shared, and 3 and 5 stay as they are.

A [torque interceptor](https://moretorques-organization.gitbook.io/original-torque-interceptor-installation) of this kind exists in openpilot's Mazda community. Whether it would work here has not been checked.

### A: the catch

The brake computer sends its message all the time. If we send a second copy, the two conflict and the power steering computer sees both. So a working version probably needs a small box **between** the bus and the power steering computer, at plug `h1`. It would pass everything through unchanged and alter only the torque request. That means:

- It must let real skid requests through, and they must always win over ours.
- If it crashes or loses power, a relay must connect the original wires again. Otherwise the car loses assist, as in the table above.

### C: the catch

- **The assist map is the main open risk.** After a swap, the computer picks an "assist map" by checking which engine, brake and body computers are in the car [4]. With parts it doesn't expect, it runs on a default map and may keep its warning light on. A 2016-18 computer may not recognize this car's parts, and no source covers this case. The codes to watch for are `C1581` (map not written), `C1582` (map mismatch) and `C1567` (computers don't match) [14].
- Writing the map doesn't need Toyota's software: connect OBD pins 12 (TS) and 4 (CG), turn the ignition on, and wait 5 seconds.
- **Torque sensor calibration may be needed.** On Toyotas, a replaced computer without it sets `C1515` and gives no assist [14]. It is done with Toyota's Techstream software and a cable. The recall instructions don't list it as a separate step.
- **Fit:** Toyota's catalog lists the same column, motor, column wiring and computer brackets from 2013 through 2018, and only the computer's number changes in late 2015 [12]. So a 2016-18 computer very likely bolts on (~90%) and plugs in (~80-85%). In listing photos, an `0R020` and a 2016 `0R060` are both made by NSK, and the case, mounting points, motor terminals and all four plugs look alike (`figures/eps_connectors_2013_vs_2016.png`, only on Tav). The pin order of the two car-side plugs is unproven.
- **Messages it needs:** bench notes for the 2017 Corolla's lane keeping computer [13] list wheel speeds `0x0AA`, steering angle `0x025`, speed `0x0B4` and engine speed `0x1C4`. All four are on this car's bus with the same length as in 2016-18 RAV4s, and with valid checksums where the message has one. The notes also list one camera message, almost certainly `0x48B` with the fixed bytes `66 06 08 0A 02 00 00 00`, and say elsewhere that steering works without camera messages. This car doesn't send `0x48B`, so we may have to.
- **Earlier swaps:** none is published for a 2013-15 RAV4, working or failed. Swapping only the computer gave working steering over CAN in a 2014-16 Corolla with a 2017 computer, where the guide calls the plugs identical [15], and in a 2017 Lexus RC F [16]. Neither write-up mentions calibration or steering feel.
- The manual removes the whole steering column to get the computer out. The recall instructions do it with the column in place: knee airbag off, 3 motor terminal bolts (3.2 N·m), 2 mounting bolts (20 N·m) and 4 plugs [9].

### C: which computer

The number on a unit's label differs from the number in Toyota's catalog, and used parts are listed by the label.

| Car | Label | Catalog | Lane keeping |
|---|---|---|---|
| This car: Japan-built, 10/2014 to 10/2015 | `42151` | `42161` | no |
| Canada-built 2014-15 | `0R020`, `0R021` | `0R030`, `0R031` | no |
| 2016 gas | `0R060`, `42190` | `0R090`, `42260` | only with the Safety Sense package: standard on Limited, optional on XLE and SE, not offered on LE |
| **2017-18 gas** | **`0R061`, `42191`** | `0R091`, which also replaces `42261` | **standard on every US car** [17] |
| Hybrid | unknown | `42290`, `42291` | avoid: different part |

- The label numbers for 2016-18 come from listing titles and are inferred (~75%). `0R` numbers are for Canada-built cars and `42` numbers for Japan-built ones, but Toyota sells `0R091` as the replacement for both, so either should do in this car.
- The catalog has one computer number per plant and date, whatever the trim. A 2016 LE unit is probably the same hardware (75-80%), but a 2017-18 donor removes the question.
- The known software IDs of 2016-18 gas RAV4s that openpilot steers are `8965B42063`, `42073`, `42082` and `42083` [10]. Only `42083` is tied to a year (2017). Nothing public maps a software ID to a label number.

### C: testing a swapped computer

`0x262` reports the lane keeping state in byte 3 (the state is that byte divided by 2) [10]:

| Byte 3 | State | Meaning |
|---|---|---|
| `00` | 0 | What this car's own computer always sends. A lane keeping unit doesn't rest here |
| `02` | 1 | Ready |
| `06` | 3 | Lane keeping messages are missing. A lane keeping unit rests here when nothing sends `0x2E4` |
| `0A` | 5 | Steering |
| `12` | 9 | Temporary fault, about 2 seconds |
| `22` | 17 | Fault until the car is restarted, from high driver torque for too long during a request |

1. Read `0x262` with nothing sent. `06` means that the unit has lane keeping.
2. Send `0x2E4` at 100 per second with zero steering and the request bit off (`probe_lka.py`). Expect `02`.
3. If it stays at `00` or `06`, add `0x48B`, once per second and then 40 per second.
4. Only then set the request bit with a small steering amount.

Limits that openpilot keeps on these cars, to copy: at most 1500, raise by at most 15 per message and lower by at most 25 (above 45 the RAV4 faults), and drop the request when the driver's torque reaches 500. The wheel turning faster than 100 degrees per second for too long also causes a fault. Full strength gives about 2.1 m/s² of sideways acceleration, enough for normal highway curves and not for tight ramps.

## What this car sends

From parked logs on 2026-12-24, engine off and on: 99 message IDs, about 1,000 messages per second. `python scratch/canlog.py SECONDS` on Gale records, and the logs are `data/can_*.log`. Bytes count from 0.

| Signal | Message | Where | Checked |
|---|---|---|---|
| Steering angle, degrees | `0x025`, 83 per second | low 12 bits of bytes 0-1, signed, x1.5, plus the high half of byte 4, signed, x0.1 | Followed the wheel from -527 to +474. Read -2.9 when centered by eye |
| Driver torque | `0x260`, 50 per second | bytes 1-2, signed | Near 0 with hands off, stops at 700 either way. 0.01 Nm |
| Assist torque | `0x260` | bytes 5-6, signed | Same direction as the driver's torque while turning, up to about 13,000. Units unknown |
| Speed, km/h | `0x0B4` | bytes 5-6, x0.01 | Only at a standstill |
| Engine speed, rpm | `0x1C4` | bytes 0-1, x0.78125 | 0 with the engine off, about 1,200 idling cold |
| Brake pedal | `0x224` | byte 0, `0x20` | Yes |
| Gas pedal | `0x2C1` | byte 6 | Yes |
| Gear | `0x3BC` | byte 1: `20` P, `10` R, `08` N, `00` D | Yes |
| Blinkers | `0x614` | byte 3: `10` left, `20` right, `30` off | Yes |
| Cruise control main switch | `0x399` | byte 1, `0x10` | One press on and off |
| Cruise control holds a speed | `0x399` | byte 1, `0x02` | 22 times in the drives of 2026-12-30 and 31, at 39 to 62 mph. The brake ended 5 of them, and the bit went off within 0.03 s |

`0x2E4`, the lane keeping message of later RAV4s, was never on the bus. But this car does send `0x262`, 25 per second. In opendbc's 2010 Prius file, `0x262` is the power steering computer's status, with fields for its state and its lane keeping state. Here it is always `00 00 00 00 69`, a valid message with both fields at 0, engine on or off. A lane keeping computer rests at state 3 when nothing sends `0x2E4`, and moves to 1 or 5 when something does. This one stays at 0 in both cases, so it very likely has no lane keeping function (~85%).

Of the 51 message IDs that opendbc defines for 2016-18 RAV4s, 23 are on this car, all with the same length except `0x399`. The missing ones belong mostly to parts that this car lacks (camera, radar, hybrid system), plus a few brake and stability messages: `0x0A6`, `0x228`, `0x230`, `0x320`. `0x020` and `0x263` are on this car and not on a 2017 RAV4.

Public lists for other Toyotas (opendbc, including the 2010 Prius and 2009 iQ) don't name the brake computer's torque request. `0x223` is one candidate, a guess: all zeros while parked, 41 per second, with an ID next to the brake message `0x224`.

### What the skid request would look like

A CAN message is an ID and up to 8 bytes, and nothing suggests that this car signs or encrypts them. So option A needs to learn which message carries the request and which bytes hold the direction and strength. The brake computer probably sends zeros except during a skid, so it can't be picked out of parked logs.

## The parked lane keeping test

`probe_lka.py` answers whether the steering computer reacts to `0x2E4` at all (option B). It has been run against a simulated adapter that replays the parked logs, including cases where the car moves, leaves Park, goes quiet, or the wheel turns. 

**Result on 2026-12-24, 18:14, engine on, in Park: no reaction.** All 1,000 messages went out and were acknowledged on the bus. `0x262` stayed at `0000000069`, `0x394` did not change, and the wheel did not move. An acknowledgement only means that some computer received the message intact, not that the steering computer uses it. Log: `data/can_2026-12-24_18-14-39_probe.log`.

**Result on 2026-12-24, 18:20, asking for real steering (`probe_lka.py 500`): no reaction.** 750 messages with "please steer" on, going 0, +500, -500, 0. `0x262`, the wheel angle (-2.7 to -2.6 degrees) and the assist torque all stayed at their idle values. Log: `data/can_2026-12-24_18-20-14_probe.log`. The wheel movement 3.7 seconds after sending ended was the driver bumping it. The assist reading also jumps to about -150 for a single sample now and then, with or without anything being sent.

It sends `0x2E4` 100 times a second for 5 seconds with the "please steer" bit off, then 5 seconds with it on. The steering amount is zero in every message. It listens for 5 seconds before and after. With an amount after the script name, up to 500, it asks for real steering instead, slowly to one side and then the other.

1. Wire the pigtail as below, with the `120R` jumper off. Park outside, because the engine has to run.
2. Engine on, in Park, parking brake on, wheel centered. **Hands and arms off the wheel.**
3. On Gale: `cd ~/wgmn/car && python scratch/probe_lka.py`. It takes about 20 seconds, and Ctrl+C stops it.
4. Watch for warning lights. If one comes on, turn the car off and on again. Don't drive until the light is gone and the steering feels normal.

| Result | Meaning |
|---|---|
| `0x262` changes while sending | The computer reads the lane keeping message. Next: look up what the new state means, then plan a test with a very small steering amount |
| `0x262` stays the same | Option B is unlikely, but not ruled out: the computer may also expect other messages from the lane keeping camera. Next: options A and C |
| A power steering warning light, or `0x394` changes | It noticed something and disliked it. Stop and look at the log |

## The wider parked tests

2026-12-27, engine on, in Park. **No steering reaction to anything**: `0x262`, the wheel angle and the assist torque stayed at rest.

| Sent | Script | Log on Gale |
|---|---|---|
| `0x0B4` with up to 400 either way in bytes 2-3, with and without the ABS flags of `0x223`. `0x2E4` with `0x48B`, up to 1500 either way | `probe_request.py` | `can_2026-12-27_10-51-15_request.log` |
| 214 variants of `0x020`, `0x223`, `0x1AA`, `0x0B4` | `probe_sweep.py known` | `can_2026-12-27_11-00-47_sweep.log` |
| 1,688 unused IDs below `0x700`, a steering amount of 500 in four layouts | `probe_sweep.py unused` | `can_2026-12-27_11-02-26_sweep.log` |

**Side effects, noticed by the driver afterwards:** the drive mode went from Eco to Sport, and the display language changed to Spanish. The sweep of unused IDs is the likely cause (~85%), and which ID did it is unknown. Other settings may have changed too. During that sweep `0x1C8` went from `80` to `00` for 0.7 s, while IDs `0x360`-`0x368` were being sent, and the network messages `0x440`, `0x442` and `0x443` changed for a few seconds while `0x43A`-`0x484` were being sent.

`0x0B4` bytes 2-3 are a signed number that is zero in the drive of 2026-12-25 except during its four ABS stops, where it ran from -420 to +193. It may be the steering request (~40%).

## What the computers say about themselves

`read_diag.py` asks every computer in the parked car for its part number, version, fault codes and live values. It can only send requests that read. Run on 2026-12-24 with the engine on. Requests go to an address, and the answer comes on that address + 8. The raw answers are in `data/diag_*.txt`, which hold the VIN, so they stay out of git.

| Address | Computer | Version | Fault codes |
|---|---|---|---|
| `7A1` (also answers at `7A0`) | Power steering | **`8965B42053`** | none |
| `7B0` | Brake / skid control | `F152642361` | `C1241`: supply voltage too low, on other Toyotas. When it was set is unknown |
| `7E0` | Engine | `342G4000`, `54210000` | none |
| `780`, `784` | Airbag | `8917F42111` | none |
| `7C4` | Unknown, perhaps air conditioning | `886504252004` | none |
| `7D0` | Unknown, perhaps the radio | `42190` | `U0140`: lost contact with the body computer |
| `710`, `7B2`, `7C0`, `7C6` | Unknown | | none |
| `721`, `7A6`, `7D4` | Unknown, answer only "I am here" | | |

`8965B42053` is not among the known 2016-18 lane keeping versions (`8965B42063`, `42073`, `42082`, `42083`), but looks like an earlier one of the same series. That suggests similar parts. It does not prove that a newer computer fits or works.

Request `1A81` returns what looks like the end of each computer's part number: `42151` from the power steering computer, `42U60` from the engine computer, `42552` from the brake computer and `42270` from the airbag computer.

The VIN that the engine computer reports says model year 2015, built in Japan, FWD LE.

**Live values of the power steering computer** (request `21 xx`), matched against the bus while the wheel was turned (`data/diag_2026-12-24_18-26-06_wheel.txt`, from about 18:27:47):

| Request | Meaning | Based on |
|---|---|---|
| `2107`, `2108` | Probably the commanded and the actual motor current, signed. Which is which is unknown | Both follow the assist torque in `0x260` (correlation 1.0) |
| `2115` | Driver torque, signed | Follows the driver torque in `0x260` (correlation 1.0) |
| `211A`, `211B`, `211C` | Probably supply voltages, in 0.1 V | About 14.5 |
| `2119` | Perhaps the motor's raised supply voltage, in 0.1 V | About 28.9 |

These are what to watch in the parked tests. For the skid test, `2107` shows whether the motor is doing something that the driver's torque doesn't explain, but asking for it means sending on the bus.

## The torque sensor plug

The middle of the three small plugs on the computer, reached through the gauge cluster opening. Looking at the **front** of the plug (the end that goes into the computer) with the latch on top:

| | 1st | 2nd | 3rd | 4th |
|---|---|---|---|---|
| Top | 1: ground | 2: signal `TRQ2` | 3: power, about 9 V | empty |
| Bottom | 5: reference, 3.36 V | empty | 7: signal `TRQ1` | empty |

- **Checked on this car (2026-12-28):** which holes have wires, about 9 V between pins 3 and 1, and that the computer sees both signals. The names of pins 2, 5 and 7 come from the 2014 manual.
- All the wires are black. Standard jumper pins fit the front of the plug, and sewing needles reach the contacts from the back. The connector type is unknown.
- **The splice:** wires 2 and 7 are cut behind the plug. All four ends have runners, and ground has a runner too. They go to the glove box (see "Where everything goes"). For normal steering, red joins black and green joins white.
- **To reach it:** the gauge cluster comes out (trim, 2 screws, 2 clips, 2 connectors). The computer's plugs are then within reach of a hand.
- Connect and disconnect the plug only with the car off. It locks with a click.

**What the computer sees.** Requests `2121` and `2122` are the two signal voltages, one byte each, x 4.9725 / 255 V. `2121` is probably `TRQ1` (~75%, from the direction it moves).

| | Measured while parked, 2026-12-28 |
|---|---|
| At rest | 2.515 V each, steady |
| Per Nm of driver torque | `2121` -0.12 V, `2122` +0.12 V |
| Range while turning almost to both stops | 1.1 to 3.9 V. The manual allows 0.3 to 4.7 V |
| Sum of the two | 4.91 to 5.13 V. The manual allows 4.85 to 5.35 V |
| Driver torque at rest | 0.2 Nm |

That is with the splice in place: 6,722 readings over 50 seconds in `data/splice_2026-12-28_13-32-30.csv`, with no missing readings and no active fault. At about 130 readings per second, a dropout under 10 ms could be missed. The car was driven through the splice on 2026-12-29, including around the block with the long wires, before the relays were in.

**The fault when the signals are missing:** `C1513`, with no assist. Request `1381` gives the active faults (`53 00` is none), while `1380` and `1382` keep showing `C1513` as history (`53 01 5513`). In that state both voltages read 0, `0x394` is `3300` instead of `0000`, and byte 0 of `0x260` is `06`. 

**The computer holds the "off" state for a while after the car is turned off.** Restarts after 10 seconds to about 4 minutes off did not bring the steering back, even with the wires joined directly. It came back both times after about 15 minutes or more. How long it really needs is unknown, and holding the state is our explanation (~65%), not Toyota's: the manual says that `C1513` returns to normal when the ignition is switched on again [18]. The other explanation is a contact that comes and goes.

- `eps_clear.py` erases the stored codes (request `14`, answer `54`). The steering stays off, both voltages stay at 0, and `0x394` stays `3300`. After a restart in that state no new code appears, so an empty code list does not mean that all is well.
- It has no restart request: `11` in every form is answered "not supported".
- Disconnecting the battery for a minute should clear it (~85%, untried).
- In that state the meter read 0 V on both sides of both splices, so the computer probably cuts the sensor's power (~90%). The manual warns that its terminals may read 0 V while the steering warning is on [2].

**The computer loads each signal wire with about 1k to ground**, measured with the car off (~90%). With a wire open, its voltage reads 0. So a resistor in the wire takes a large share of the signal: 470 ohms should leave 1.7 V and 4.7k 0.4 V, and both caused `C1513`. About 35 ohms is the most that fits the allowed sum.

**How fast it reacts:** with the green/white joint pulled open while running, the computer started to cut the sensor's power after 15 to 28 ms, and the assist was off within 45 ms (`data/splice_2026-12-28_15-56-28.csv`).

**The sensor holds its voltage firmly.** 47k from either joint to ground moved the torque reading by at most 0.01 Nm, so the sensor behaves like less than about 50 ohms when pulled down. Pushing up has not been tried.

**Splice colors:** black (`2122`, probably wire 2) and white (`2121`, probably wire 7) go to the computer, red and green to the sensor.

`eps_check.py` reads the fault codes and torque values, `eps_clear.py` erases the codes, and `eps_record.py` records the voltages.

## Reading and sending on the bus

**Adapter:** [MKS CANable V2.0 Pro](https://www.amazon.com/dp/B0GJSRZLBV). It can send and receive, and it isolates the laptop from the car. It has screw terminals only.

**OBD plug:** a male OBD-II plug with bare wires ("OBD2 pigtail").

| OBD pin | Wire color | Adapter terminal |
|---|---|---|
| 6 | green | H |
| 14 | brown/white | L |
| 5 (signal ground) | yellow | G |

The wire colors are from the seller's pin map for this pigtail, and they are not a standard:

| Pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Color | black | brown | red | orange | yellow | green | blue | purple |

| Pin | 9 | 10 | 11 | 12 | 13 | 14 | 15 | 16 |
|---|---|---|---|---|---|---|---|---|
| Color | gray | white | pink | light green | black/white | brown/white | red/white | green/white |

- **OBD pin 16 (green/white) is always live at 12 V.** Tape off its wire and every other unused one.
- Check the three used wires against their pins with a multimeter before plugging in. The seller's chart is unverified, and its connector drawing puts pins 9 to 16 on the wide row, where the standard has pins 1 to 8.
- Take off the `120R` jumper, because the car's bus already has its resistors. With the car off, pins 6 and 14 should read about 60 ohms between them.
- **The adapter runs a patched slcan firmware**, `firmware/canable_listen_only_fixed.bin`. The seller's firmware ignores the listen-only command and stays in normal mode. Don't flash the stock one for use in the car. `firmware/listen_only_fix.patch` is the change, against commit `b158aa7` of [canable2-fw](https://github.com/normaldotcom/canable2). The seller's firmware is saved as `firmware/canable_original.bin`.
- To flash: plug in while holding BOOT, then `dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D FILE.bin`.
- To check listen-only: with nothing wired to the adapter and right after plugging it in, run `python scratch/silent_test.py`. Error register `0` after the `M1` sends and `10` after the `M0` sends is a pass. Never run it in the car, because it sends messages.
- It is a serial port, `/dev/ttyACM0`. Commands end with a carriage return: `S6` for 500 kbit/s, `M1` for listen-only, `O` to open, `C` to close. `M1` must come before `O`, and it is off after every replug.
- Tav and Gale have the drivers. Opening the port needs the `uucp` group.
- A normal send needs another device on the bus to acknowledge it, so sending from the adapter alone on a desk fails. In the car, the other computers acknowledge it.

## Plan

### Option E, being worked on

**The circuit: the ESP in the middle, with relays.** The ESP reads the sensor on red and green, and creates the voltages for black and white. Two relays choose what the computer hears: at rest the sensor, switched on the ESP.

**Wiring in the car, 2026-12-29:** ESP `GND` to pin 1. Red to `D35` and green to `D34`, each through 3.3k, with 6.8k from the pin to `GND`. `D26` feeds black and `D25` feeds white through the relays. `D23` switches both relays. Both pairs are the other way round than first planned. This follows from the measurements (the direction of the computer's torque value), and `esp_main.py` is written for it. Red and green must never touch an ESP pin directly, because they can reach 4.7 V.

**Order:**

1. Start the engine whenever you like. With the relays off, the steering is stock.
2. On Gale: `cd ~/wgmn/car && tmux new -d -s hold "python -u scratch/hold.py >> hold.out 2>&1"`. The relays stay off.
3. Hands off the wheel, `python scratch/passthrough.py`: the relays switch, and the driver's push passes through the ESP from now on.
4. `python scratch/push.py 20`, or `python scratch/hold_angle.py 10 -10`. Both move the wheel.
5. To go back to the sensor: `echo off > LEVELS`. With the relays off, the ESP can be reprogrammed or unplugged while the engine runs.

**Results through the relays, 2026-12-29, 18:45 to 19:03, engine on, in Park.** No fault in any of them (`0x394` stayed 0, `1381` stayed `5300`):

| Test | Result |
|---|---|
| Sensor to ESP and back, hands off | about 8 times each way |
| Driver steering through the ESP | normal, up to 5.2 Nm |
| +10, +20, -20 steps | the computer saw 0.89, 1.91 and -1.88 Nm. The wheel moved 0.8 and 12.4 degrees left, 20.2 right |
| `hold_angle.py 10 -10` | reached 10.8, -9.8 and 0.0 degrees. Within 1 degree after 3.0, 3.4 and 5.8 s |
| Driver takes over from 10 degrees left | the push ended at 2.55 Nm from the hands, 0.7 s after they started, with the wheel already at the center. A small jerk, not strong |
| Program error in the ESP, hands off | not noticed by the computer |
| Program hangs, hands off, twice | false torque of up to 7 Nm in single messages, the wheel moved 0.1 degrees |
| ESP's USB cable pulled, hands off | 7 Nm in one message, the wheel did not move |
| Program hangs during a 2 Nm push | wrong torque for about 0.1 s. The wheel went from 8 left to 3 right in about 0.5 s |
| `hold.py` frozen for 26 s during a 2 Nm push | the push ended after 0.2 s, and the driver's steering kept its assist |

- With the relays off, the computer sees 0.597 Nm per 100 mV of difference at the ESP's pins, plus 0.11 Nm. `esp_main.py` uses this so that both paths look the same: 0.00 Nm with hands off.
- When the added push stops, the assist follows within about 20 ms.
- **An answer from the ESP goes missing every 20 to 90 seconds.** Why is not known. The ESP does not restart. `hold.py` logs it and carries on, and it stops after 3 in a row. Both ends ignore garbled commands.
- **Not tested:** a sensor wire that opens, a failure while the driver is turning the wheel, and an added push while moving. Each failure was tried only once or twice.
- `fail_idle.py` and `fail_midpush.py` repeat the failure tests. The data is in `data/*_2026-12-29_18-*` and `19-*`.

**Drive in pass-through, without a push:** `pass_log.py` switches to pass-through by itself, once the sensor has had power for 15 seconds and the wheel has been left alone for one. Two rising tones from Gale mean on, three low ones mean that it ended. To end it by hand, unplug the ESP. Everything can be started before anything is plugged in, needs no network, and reconnects by itself. The lid can be closed. On Gale:

```sh
systemd-run --user --unit stay-awake systemd-inhibit --what=sleep:idle:handle-lid-switch sleep infinity
systemd-run --user --unit pass-log -p Restart=always -p RestartSec=3 -p StartLimitIntervalSec=0 --working-directory=$HOME/wgmn/car /usr/bin/python -u scratch/pass_log.py
systemd-run --user --unit can-log -p Restart=always -p RestartSec=3 -p StartLimitIntervalSec=0 --working-directory=$HOME/wgmn/car /usr/bin/python -u -c 'import sys; sys.path.insert(0, "scratch"); import drive_log as d; d.forever("bus", d.log_bus, d.FOLDER / f"can_{d.DATE}_drivelog.log")'
systemd-run --user --unit lane-cam -p Restart=always -p RestartSec=3 -p StartLimitIntervalSec=0 $HOME/wgmn/car/scratch/record.sh
```

Gale has two USB ports, so it is the ESP and either the CAN adapter or the camera. Afterwards: `systemctl --user stop pass-log can-log lane-cam stay-awake`, and copy the files of that day from `~/lanecam`. To record a drive on stock steering instead, run `drive_log.py` alone. `pass_log.py` and `drive_log.py` both use the ESP, so never run both.

### Before the relays, 2026-12-28

The ESP's outputs went straight to black and white, with 330 and 680 ohms on red and green. The programs had a mode with fixed levels (`206 204`), which they no longer have.

**First pushes, 2026-12-28 16:18, engine on, in Park** (`data/push_2026-12-28_16-*.csv`):

| Push seen by the computer | Assist (`0x260`) | Wheel |
|---|---|---|
| 0.21 Nm (both wires at 2.516 V) | about 0 | still |
| +1.20 Nm | 1,100 | +3 degrees |
| +2.18 Nm | 3,140 | +16 degrees |
| -0.76 Nm | -380 | -1 degree |
| -1.76 Nm | -2,400 | -16 degrees |

- One step apart is 0.098 Nm. The computer sees 0.21 Nm when both wires are equal, so no push is about 2 steps below the middle.
- Assist starts at about 0.5 Nm and then rises steeply. It follows the commanded shift within one 0.5 s average, but the delay has not been measured properly.
- At a constant push the wheel stops at an angle, held back by the parked tires, and moves partly back when the push ends.

**Pass-through, 2026-12-28 16:41** (`data/hold_2026-12-28_16-38-25.csv`): 60 seconds with the driver turning the wheel, no shaking and no fault, with pushes up to 8 Nm. The ESP copies up to about 5 Nm and adds a delay of about 1.5 to 3 ms. The sensor's two signals add up to 3,471 mV at the pins, within about 30 mV. In all, pass-through ran for 9.5 minutes without a problem. What the ESP does when the sensor's signals fail is written but not tested.

| Push added to pass-through | Wheel, hands off |
|---|---|
| +20 steps (2 Nm) | 19 degrees left |
| -20 steps | 18 degrees right |

**The driver against a 2 Nm push** (`data/push_2026-12-28_16-45-*.csv`, `16-47-50`, `16-48-14`): holding the wheel still took about 1.9 Nm against the left push and 1.1 Nm against the right one, and the wheel did not move at all. The motor backs off, because the computer only sees the sum of both pushes. Turning 50 to 75 degrees against the push took about 5.3 Nm, and 3.4 Nm without a push.

**Holding an angle** (`hold_angle.py 10 -10`, `data/angle_2026-12-28_16-50-39.csv`), hands off:

| Target | Reached | Time to get within 1 degree | Push |
|---|---|---|---|
| 10 left | 9.6 | 2.5 s | 19 steps |
| 10 right | 9.3 | about 4 s from 10 left | 15 steps |
| 0 | 0.7 right, then 0.6 left | about 4 s | 12 to 13 steps |

It did not wobble. The slow part is the 1.2 steps per degree and second of the controller, and the tires' grip. The takeover by the driver (2.5 Nm) has only been tested in simulation.

**Laptop freeze in the middle of a 2 Nm push** (`data/push_2026-12-28_16-57-10.csv`): the added push was gone within about 30 ms, and the wheel went back from 10.6 left to 1.1 degrees right in about 0.3 s. The ESP then has to keep passing the driver's push on without the laptop. In this run it ran out of memory after 3 seconds and let go, and the computer faulted. The program now frees memory all the time and survived 35 seconds of silence on its own, but the freeze has not been repeated in the car. To freeze `hold.py` for a test, stop the tmux server too, or tmux wakes it up.

**Does the computer watch the wires with the engine off?** On 2026-12-28 the ESP lost power at 16:29, at most 7 minutes after the engine went off, and both wires were at 0 V until 16:37. The start at 16:39 had no fault. Shorter times are untested. In pass-through the ESP lets go when the sensor loses its power, so with the present programs, switch the relays off first (`echo off > LEVELS`).

**USB drops are a real risk.** Gale lost the ESP's USB connection several times while cables were being moved, and once at 17:06 with nobody known to be touching it. That time the ESP reported a brownout. Each drop stops the outputs. The ESP needs a cable that locks, or its own power supply.

**How long a fault lasts, still open.** With the engine off for about 4 minutes or less, the steering stayed out. With 10 to 16 minutes it came back. An 8-minute try was cut short by a USB drop.

### What the relay circuit has to do

The relay reconnects red to black and green to white whenever the ESP is not in charge.

- **Without power, the sensor is connected to the computer** (normally closed contacts). Both wires switch together: two single relays with their coils driven by one transistor, or one relay with two changeover contacts. The wiring diagram is in `steering_system.html`.
- **Common:** black and white. **Normally closed:** red and green. **Normally open:** `D26` and `D25`.
- **Less than about 35 ohms** in each closed path, contacts and wires together. Better a few ohms.
- **It must drop out when the program stops, not only when the power does.** In the freeze test the ESP crashed with its power still on, and a pin that is simply high stays high after such a crash. The ESP's hardware watchdog covers this: it resets the chip, which lets go of the pin (`D23`). The line from `D23` to `IN` on both boards has no resistor, neither in series nor to ground. The boards stay off when nothing drives the pin, and they dropped out in every crash and cable test in the car.
- **The computer accepts the gap while it switches.** A wire is open for a few milliseconds, and the computer starts to cut the sensor's power 15 to 28 ms after a wire opens.
- **3.3k and 6.8k on red and green** load the sensor little, also with the ESP unpowered. 330 and 680 ohms could pull its voltages too low for the allowed sum.
- **A gain for testing:** with the relay closed, the ESP can be reprogrammed or unplugged while the engine runs.

**Measured at the desk, 2026-12-28,** without the car. The relays are on AEDIKO self-locking boards (`HCW-253`, relay `JQC3F-05VDC-C`). With the 8-pin chip taken out of its socket, the relay follows socket pin 6: high is on, and it doesn't latch. The board seems to have its own base resistor (~90%).

| | To the ESP | Back to the sensor |
|---|---|---|
| Old contact opens after the relay pin changes | 1.6 to 2.1 ms | 3.5 ms (first board), 4.8 ms (second) |
| Both contacts open | 1.7 to 2.1 ms | 0.5 to 0.9 ms |
| From the first opening until the bouncing ends | 2.2 to 2.6 ms | 6.5 to 8.2 ms |
| Bouncing ends, after the relay pin changes | 4.0 to 4.4 ms | 10.1 to 10.9 ms (first), 12.9 ms (second) |

This covers a 5 V supply and the ESP's `VIN`, which differed little. The ESP ran both coils at once from Tav's USB for over a minute without dropping out. After a crash the ESP's outputs die at the reset, so a wire has no signal until its relay falls back: about 6 ms, then bouncing until 13 ms on the slower board. That is close to the 15 ms at which the computer has started to react. The AITRIP boards in the car have not been timed. `scratch/relay_timing.py` measures it, and its first line has the wiring.

**A crash resets the ESP within 50 ms.** The chip's RTC watchdog, set through its registers to 50 ms, reset it 46 to 48 ms after the last sign of life in 8 of 8 tries: a program error, an endless loop, and a loop with interrupts off. It did not go off during 6 seconds of normal running. The reset lets go of `D23`, so no separate toggle circuit is needed. `scratch/watchdog_test.py` repeats this. `esp_main.py` uses it.

**The box:** a printed case for the ESP and two AITRIP 3V relay boards (Amazon B08W3XDNGK, high-level trigger, coil `JQC3F-03VDC-C`), which replace the HCW-253 boards measured above. All parts are printed; the lid has not been tried on it yet. It is 87 x 112 x 36 mm, has a clamp for the five wires (ground, black, red, white, green) and one that holds the USB cable next to its plug, and its lid is taped on. The ESP lies with its pins up. A test print fit the ESP, the plug and the wires. It works in the car. There is no mount for the resistors, the transistor or other loose parts. The files are in `~/wgmn/printer/prints/steering-box/`.

### Relay contact resistance

The AITRIP relays stay in the car for road use, and their contact resistance is measured over time (Ethan, 2026-12-29). They are made for large currents, and the signals draw only about 2.5 mA (calculated from the 1k load). A film on the contacts could raise the resistance until the computer reports `C1513` and the assist stops. How likely that is with these relays is unknown.

- **With a multimeter:** car off, ESP unplugged, meter zeroed by touching its probes together. Measure from the red wire to the black one and from the green wire to the white one, on the wires at the relays' screw terminals, so that the terminals are included. Wiggling the wires shows a loose one. Switching the relays can rub a film off, so a reading taken before they click shows more.
- **With `python scratch/eps_record.py 30`:** engine on, in Park, hands off, relays off. The average of `v21` + `v22` includes the long wires, but one step of either voltage is about 8 ohms, so it only shows large changes. It was 5.03 V before the relays and the long wires (measured 2026-12-28).
- **Reading it:** good contacts should be well under 1 ohm (general knowledge). About 35 ohms per wire is the most that the computer's allowed sum leaves room for (calculated, see "The torque sensor plug"). A trend or a jumping value says more than any single limit. If it gets worse, the options are switching the relays a few times, new ones of the same kind, or a small signal relay with gold-plated contacts such as the Omron `G5V-2-H1-DC5` (about $4, needs a transistor, a diode and its own mounting spot).

| Date | Red to black | Green to white | `v21` + `v22` | Notes |
|---|---|---|---|---|

### Where everything goes

**Everything sits in the glove box:** the ESP and relay box, the CAN adapter's USB plug, the camera's plug and a USB hub. One cable goes from the hub to Gale on the passenger seat.

- **Sensor wires:** black, white, red, green and ground run from the splice under the dash to the glove box, five wires in all.
- **CAN adapter:** right behind the driver's seat, at the end of the OBD pigtail, which is about 3 feet (0.9 m) long. From there a USB-C to USB-A cable runs to the hub in the glove box. Don't lengthen the pigtail: the usual guideline for CAN wires is about 1 m, and errors would be on the bus that the brakes and steering use.
- **Ground comes from pin 1 at the splice, over its own wire. Never use the frame, and never connect both.**
    - The ESP makes its 2.5 V against its own ground, and the steering computer measures it against pin 1. A difference between the two grounds shifts both signals the same way, so their sum moves by twice as much.
    - From the present levels (sum 5.03 V, allowed 4.85 to 5.35 V), a ground 90 mV below pin 1 is enough for a fault. The motor's current through 2 to 3 milliohms in the computer's ground wire would do that. This is calculated, not measured. A frame bolt near the column has continuity to pin 1, but that test does not show a voltage under load.
    - With both connected, part of the motor's current could flow through the thin sensor ground.
- **The relay does not protect the long wires.** If black, white, red or green breaks between the splice and the glove box, the assist stops with or without the ESP. The joints are soldered, superglued and taped. Wires that are tied down along the way and before the box, with enough slack for the glove box to open, pull less on the terminals.
- **Normal steering with the long wires feels fine** (2026-12-29, by feel). There are no fault codes with them, with or without the ESP in charge. The way there and back counts toward the 35 ohms.

Toyota's [light kit instructions](https://www.toyotapartsdeal.com/resources/installation/tpd/18_my17%20rav4-hv%20interior%20light%20kit%20issa.pdf) for the 2017 RAV4 show on pages 2 to 6 and 13 to 14 how to take out the glove box, radio and cluster, and a wire route from the cluster past the radio to the passenger side. A copy is in `figures/toyota_light_kit_wire_route.pdf`.

### The new programs

`drive.py` and the ESP's program in C replace `hold.py`, `passthrough.py`, `push.py`, `hold_angle.py` and `esp_main.py`, which are in `scratch/`. The C program is on the car's ESP since 2026-12-31. `fake_car.py` runs its real decision code in the tests at the desk.

- **Install the ESP's program**, relays off, car standing: `python tools/gale.py flash` from Tav, or on Gale `cd ~/wgmn/car/firmware/esp && uvx --offline --python 3.13 platformio run -t upload`. Gale has everything for this without internet.
- **The program sends every reading of the sensor**, 1,000 per second, and its USB line runs at 460,800 baud. Version 3 does that only while commands come, and stops a second after the last one. `drive.py` needs version 3. **The car's ESP has version 2** (2026-12-31, 13:13), so run `tools/gale.py flash` before the next test. Until then `drive.py` stops with an error, and the steering stays stock.
- **Glitches of the sensor's signals:** `drive.py` saves all readings in `data/drive_DATE.sensor.txt`, about 30 MB per hour, and reports a jump of over 200 mV within a millisecond. `tools/report.py` draws the 30 s around each one. The recording runs as long as `drive.py` does, also with the relays off. Each value is the average of 4 samples within about a third of a millisecond, so a break shorter than that looks smaller than it is.
- **Go back to MicroPython:** `uvx --offline --python 3.13 esptool --port /dev/ttyUSB0 erase-flash`, the same with `write-flash 0x1000 ~/lanecam/esp/esp32_micropython_v1.29.0.bin`, then `uvx --offline --python 3.13 mpremote connect /dev/ttyUSB0 cp ~/lanecam/esp/esp_main.py :main.py`.
- **Run it:** `drive.py`, see "Driving" in the README. Crash and hang, for the failure tests, are buttons under "Tests".

What is different on the ESP, and why:

| | MicroPython | C |
|---|---|---|
| Loop | about 2.7 ms | 1 ms, on a processor of its own, so USB can't hold it up |
| Smallest change of the output | 0.098 Nm | 0.049 Nm, by moving one wire at a time |
| Speed of the added push | jumps | at most 15 Nm/s |
| Laptop goes silent | push gone after 200 ms at once | starts to fade after 100 ms, gone after 300 ms at the most |
| Restart after a hang | 50 ms | 10 ms |
| Sensor signals wrong | relays back after 10 loops, about 27 ms | after 10 ms, and until then the last good signal |
| Garbled commands | known ones are accepted | every line has a checksum |
| After a restart | a push command switches the relays on again | stays off until it is switched on |

It is C and not Rust because the voltages in this file were measured with Espressif's own ADC calibration, which C uses directly.

**How the wheel answers to torque**, fitted to Ethan's steering in the drive of 2026-12-25 (R² 0.7 to 0.8):

| Speed | To hold the wheel off center | Friction |
|---|---|---|
| 20 to 40 km/h | 0.06 Nm per degree | 0.51 Nm |
| 40 to 60 | 0.11 | 0.54 |
| 60 to 80 | 0.12 | 0.56 |
| 80 to 100 (33 s only) | 0.27 | 0.60 |

Moving it takes another 0.018 Nm per degree per second. So 2 Nm should hold about 13 degrees at 40 to 50 mph. In a calculation with this model, the controller of `hold_angle.py` would weave by about 1 m in the lane, because it takes seconds to overcome the friction. The real car will differ.

### Two highway drives, 2026-12-30

About an hour each way on the same two-lane road, north and then south, up to 64 mph. The relays were at rest, the ESP only watched, and Ethan steered (`drive_log.py`, `data/*_2026-12-30_11-33-31_drivelog.*` and `data/*_2026-12-30_14-33-18_drivelog.*`). All of this is measured from the logs unless it says otherwise.

| Speed | To hold the wheel off center, Nm per degree: 12-25, out, back | Steady torque to the left when going straight, Nm: out, back | Assist at 1 Nm and at 1.5 Nm, raw units, out |
|---|---|---|---|
| Parked | | about 0 | 766 and 1,645 |
| 12 to 25 mph | 0.06, 0.05, 0.05 | 0.46, 0.47 | 292 and 615 |
| 25 to 37 | 0.11, 0.10, 0.11 | 0.51, 0.36 | 283 and 561 |
| 37 to 50 | 0.12, 0.18, 0.19 | 0.58, 0.52 | 268 and 532 |
| above 50 | 0.27, 0.25, 0.24 | 0.78, 0.35 | 234 and 483 |

- **No fault and no dropout in either drive.** The ESP's torque reading stayed within about 0.1 Nm of the car's and didn't drift.
- **The assist is about 30% of the parked one above 50 mph.** The drive of 2026-12-25 agrees within about 12%, except parked, where it had few readings.
- **Holding an angle at 37 to 50 mph** took about 50% more than the table above and `wheel.py` say.
- **There is a steady pull to the right that the driver holds against.** It was there on 2026-12-25 too (0.40 Nm at 12 to 25 mph, 0.50 above 50), before the wires were cut, so the box is not the cause. The slope of the road, the car's alignment or a resting hand could each cause it. Above 50 mph it was larger on the way out on every stretch. Wind had the right direction for that, but the nearest airports recorded only 0 to 6 mph, which should explain half of the difference at most (calculated with a guessed side force). `wheel.py` can only make up for the pull with its slowly growing part, which stops at 1.0 Nm.
- **Straight ahead is not a fixed angle.** On the same straight stretches the wheel read -0.4 and -0.6 degrees on the way out, and -1.6 and -1.5 on the way back. `car.py` uses a fixed -2.4 (`STRAIGHT`, from the drive of 2026-12-25). Being 2 degrees off would put the car about 0.4 m to the right with the lane follower of `steer.py` (calculated). It has not been worked out for openpilot's model.
- **Torque in curves:** the bends at about 60 mph, 17 to 24 degrees of turn each, took 1.3 to 1.9 Nm from the driver. Above 37 mph it was under 2 Nm 99.8% of the time. A push doesn't have the force of the hands, so it would need more.

None of this has been turned into code changes. Ethan's view is that the end-to-end tests come first, since much will change with them. Calibrating at every start might be useful (Ethan), but which calibrations are needed is not decided.

### First drive in pass-through, 2026-12-31

18 minutes in pass-through, 13 of them moving, 8.4 miles, up to 66 mph, with the MicroPython program and no added push (`pass_log.py`, `data/*_2026-12-31_07-4*`). Measured from the logs unless it says otherwise.

- **No steering fault, and pass-through never dropped out.** Neither USB connection was lost before the cables were unplugged at the end, in Park.
- **The steering computer saw the driver's torque** within about 0.1 Nm (5 to 95%: -0.11 to +0.04).
- **Up to 1.5 Nm, the assist was the same as in the stock drives of 2026-12-30**, within about 7%, when only moments with the wheel equally still or equally moving are compared. Above 50 mph, wheel still, to the left: 236 against 237 and 241 at 1 Nm, and 473 against 483 and 482 at 1.5 Nm (only 1 s of readings today).
- **The 5 Nm limit lowers the most assist by about 20%.** It peaked at about 9,700 today and 11,800 to 12,000 in the stock drives, always at under 3 mph. In stock steering the computer's reading stops at 7.00 Nm. Apart from the deliberate cranking, the hands were over 4.5 Nm for about 3 s, with up to 8.5 Nm at 5 mph.
- **The motor helps little against fast, large movements.** In the 4 Hz shaking it gave about 50 to 55 units per Nm, at 3 to 4 Nm. Slow steering at that speed gets about 230 at 1 Nm, and more per Nm at higher torque. In all three drives a wheel that was turning at over 5 degrees per second in the direction of the torque got less than a still one at the same torque: 129 to 187 against 203 to 241 at 1 Nm above 50 mph. The computer probably damps the wheel's speed (~80%, an agent's reading). For small movements in normal driving, the assist per Nm hardly drops up to 3 Hz.
- **Straight ahead on the highway** was a wheel angle of about 0.8 degrees with a torque of about 0.5 Nm to the left (medians above 50 mph, `car.py`'s zero, not limited to straight road). That is between the two drives of 2026-12-30.
- **Shaking the wheel fast, at 56 and 53 mph:** about 4 times a second, up to 20 degrees to each side and about 9 Nm. The computer saw at most -4.5 and +5.1 Nm, the limit of the ESP's outputs, and reported no fault. Ethan did this on purpose. Before that, at a stop at 07:50:16, he cranked the wheel by about 160 degrees to each side, with up to about 11 Nm. He noticed nothing unusual, and no warning light came on.
- **Garbled answers:** in 6 of about 52,000, the first letter was replaced by 64 bytes of `ff` and the rest was intact. 64 bytes is the size of one USB packet, so the fault is probably in the USB chip or its driver, not in the ESP's program (~80%). It may be the same thing as the answers that went missing on 2026-12-29.
- **Ignition off during pass-through, partly covered:** it was turned off in Park at 08:02:12. The sensor still had power 3 seconds later, when the ESP was unplugged in pass-through. No warning light (Ethan). The next start has not been checked for a fault, and neither has staying in pass-through until the sensor loses its power.
- **Not covered:** the ESP dying while the wheel is being turned, and any added push while moving.

### Parked tests of the new programs, 2026-12-31

Engine on, in Park, hands off unless it says otherwise. Data: `data/*_2026-12-31_09-40-34*`, `10-*`. No steering fault in any of them, and no lost message apart from the failures made on purpose.

| Test | Result |
|---|---|
| Start after ignition off in pass-through that morning | no fault. `0x394` showed `4300` for 3 s, as at every start |
| Driver steering through the C program, 200 degrees each way, up to 4.7 Nm | the car saw the same torque within 0.1 Nm. Felt normal (Ethan) |
| Push of 1, 2 and 3 Nm for 4 s | 0 to 3, 15 to 19, and 32 to 37 degrees |
| Driver takes over from a 2.2 Nm push | given way within 0.1 s, and the push was gone 0.25 s later. "Totally smooth" (Ethan). Past 45 degrees it ended the mode and didn't come back |
| Program error, and hang, without a push and during 2 Nm | no fault. The wheel went back 11 degrees. The car saw a false 7 Nm in single messages |

**Two bugs found on the real chip, both fixed.** After a program error the relays stayed on for about 120 ms, until the program ran again (measured by reading the pin at the next start, 4 of 4). Now the panic handler releases `D23` first (4 of 4, from either processor). And the program heard no commands at all, because nothing connected the USB line's pins without the console.

**The controller.** The first one in `wheel.py` kept swinging by up to 26 degrees, about 1.4 times a second. It corrected too sharply for how late the motor answers, and nothing slowed the wheel down. A faster push alone made it worse. What replaced it is described in `wheel.py`:

- **The motor's help** follows from the torque that the computer sees: nothing below 0.32 Nm, then a bend, then 2.28 thousand units per Nm. With a lag of 50 ms this explains over 99% of it, parked. The controller works in units of help and turns that into a push at the end. For the help at speed it uses the shares measured on 2026-12-30.
- **The turning speed of the wheel** is in `0x025`: low half of byte 4 and byte 5, signed, degrees per second. It matches the change of the angle (slope 0.99).
- **Gains by trying them in the car:** with `KP` at 0.6 and more it swings, at 0.4 small corrections are unsteady, at 0.35 and less it is steady. `KP` is 0.25.
- **With `KP` 0.2 to 0.3:** corrections of 2 degrees ended within 0.4, a wanted angle that moved by 5 degrees either way in 4 s was followed within 0.7 on average, and after a knock of 20 degrees the wheel was back within 1 s. Each was tried once.
- **Hands off, the sensor reads the wheel's own weight:** about 0.5 Nm for every 1,000 degrees/s², up to 1.7 Nm while it swung. That is enough to make the program think that the driver is pushing.
- **No model of the parked wheel fit well.** The tires twist, hold and let go. The gains are for the parked car, and how the wheel behaves while rolling is not measured. `scratch/measure_wheel.py` and `scratch/fit_wheel.py` can be adapted for that.

**3 Nm may be too little at speed** (calculated): above 50 mph it gives about as much help as 1.4 Nm does parked.

### First pushes in a rolling car, 2026-12-31

On an empty country road at 10 to 17 mph, hands off, with `scratch/measure_rolling.py`. Logs on Gale: `drive_2026-12-31_10-23-55`, `10-48-04` and `10-55-18`. No fault, no lost message. The driver took over several times with about 2 Nm, and the push let go each time.

| Test | Result |
|---|---|
| Push of 1 Nm | nothing to the left, 7 degrees to the right |
| Push of 1.5 Nm | 10 degrees left, 21 right |
| Hold 5 degrees each way, gains from the parked car | overshot by 6 to 13 degrees, then settled |
| The same, gains from a first model | overshot by 6 to 7, settled in about 1 s |
| The same, with a smooth wanted angle and gains from the model with the controller in the loop | overshot by 0 to 1.3 to the left and 2.4 to 3.5 to the right |
| Hold 10 degrees each way, same settings | overshot by 2.7 left and 4.9 right |

- **The rolling wheel is much lighter than the parked one:** friction about 0.2 to 0.3 of help (in thousands), against roughly 1.2 to 2 parked.
- **The last model predicted 0.3 degrees of overshoot, and it was up to 5.** In the logs the wheel sticks and then jumps, by 3 to 7 degrees at a time, and it stayed up to 1.7 degrees off the wanted angle. The model has the same friction for a still and a moving wheel, which is the likely reason (~75%, an agent's reading).
- **Straight ahead** read +0.8 in `car.py`'s angle, at 34 to 67 mph (3 minutes). With 0 as the target the car drifted to the right.
- **The motor's help** at each speed, compared with parked, is in `wheel.py`, from the drive there.

### Why the rolling wheel overshoots, 2026-12-31

From the tests above, with the model in `tools/bench.py`. An agent's analysis, not yet tried in the car.

- **The push can't turn around fast enough (~80%).** In the test at 10:57:17 the wheel broke loose at about 60 degrees per second. The controller asked to brake 20 ms later, but at 15 Nm per second (`GROW` and `SHRINK` in `core.c`) the push needed another 0.16 s to change its direction. The wheel went 3.5 degrees too far meanwhile.
- **The friction grows with the motor's force:** 0.17 of help, plus about 45% of the help itself. Such a model predicted the drives that it wasn't fitted to better than one with more friction at rest, in 3 of 3 drives. A worm gear between motor and column behaves like that (general knowledge).
- **The car's messages are late:** the torque in `0x260` is about 13 ms old when Gale reads it (measured against the ESP), and the turning speed in `0x025` is evened out over about 24 ms (fitted).
- **While the wheel speeds up, the sensor reads 0.7 Nm per 1,000 degrees/s²** of its own weight, against 0.5 parked. When the wheel brakes, that pushes on in the old direction.
- **On the model, two changes help**, each alone: letting the push change by 40 Nm per second in place of 15 (average overshoot 0.1 degrees in place of 0.9), or `MAX_ACC` 30 in place of 80, so that the wanted angle moves more gently (also 0.1). The first costs a safeguard: a wrong push would reach 3 Nm in 0.08 s and not 0.2. The second costs quickness, and can be set while `drive.py` runs.
- **How far to trust the model:** predicting each drive from the two others, it ranked the three versions of the controller correctly, but its average overshoot was 6.4, 4.7 and 0.4 degrees where the wheel did 9.5, 4.8 and 1.9. All tests were at 11 to 17 mph.

**Gale slept during the restart at 10:46.** Only `drive.py` kept it awake with the lid closed, so ending it to restart it suspended Gale in the same second, until the lid was opened 90 s later. `start.py` now holds Gale awake with a unit of its own, `car-awake`.

### First lane following on a road, 2026-12-31

`data/*_2026-12-31_15-36-11*`, with openpilot's model, started and ended with cruise control. 48 s at 33 to 43 mph and 172 s at 54 to 57 mph. No steering fault, and the driver didn't step in. Ethan felt safe. He noticed a little weaving, and that it was slightly closer to the left line than he likes.

- **The wheel came 0.7 to 0.8 s after the wanted angle.** At 55 mph the car swayed about every 5.5 s, with a standard deviation of 0.14 m, and the wheel by about 1 degree each way. The push stayed under 2.2 Nm.
- **Why:** the gains were from 10 to 17 mph. At 55 mph the wheel pulls back to the center much harder, about 0.13 of help per degree (1 s averages, r² only 0.23), and the wheel stood still 92% of the time until the push had grown enough. The model of `tools/bench.py` with that pull and a friction of 0.17 to 0.25 came late by 0.70 to 1.14 s, and the car by 0.82.
- **Place in the lane:** 0.28 m right of the middle (median, at the camera) at 55 mph. Ethan's own driving had the same median, but that was only 16 s.
- **The camera sent an empty picture about 45 times a minute.** They are left out, which leaves a gap of about 0.1 s. They follow the size of the pictures: it climbs from about 113 KB to 300 to 430 KB, then usually two pictures are lost and it starts at 113 KB again, mostly every 2.7 s. It happened just as often while standing as while driving, and at the same rate on 2026-12-25, so the cable, the hub and the vibration are unlikely causes. Why (an agent's reading, ~85%): the camera aims for about 390 KB per picture, 12 MB per second. With enough detail in view it gets there at a middling quality and stays steady: 8 minutes without a gap. With less detail, as on an open road or with a stuck dark exposure, it raises the quality step by step (the mean of the JPEG's brightness table went from 12.6 to 2.0, where lower is finer) until a step makes a picture that is too big, and starts again. So less sharpness or fewer pictures per second would probably make it worse. Not tried: 60 pictures per second, which should halve the size that it aims for.

**What it learns since then** (`Learned` in `wheel.py`, `Place` in `steer.py`): when the wheel stays behind the wanted angle, the parts of the push that should have moved it grow: the pull toward the center at that speed, the friction and the steady pull. That needs no test movements. On the model at 56 mph, with a friction of 0.17 and starting from zero, the wheel came about 0.45 s late after 2 to 3 minutes in place of 1.34 s (`tools/learning.py`). With the camera's pictures in the loop the car moved over to its place in about 60 s (`scratch/simulate_learning.py`).

- **Limits:** every learned value has one, and with all of them at the limit the model still followed the lane. The learned friction tends to come out too high, because the wheel is always a little late.
- **Second try, 15:51** (`data/*_2026-12-31_15-50-29*`): 15 s at 28 to 35 mph, with a version that pushed against friction at every change of the wanted angle. The wheel shook about 1.5 times a second, in bursts of up to 1.8 degrees (standard deviation), and the learned friction grew from 0.20 to 0.25 meanwhile. The model shook in the same way. That is why friction follows only slow movements now (`SLOW`), shrinks when the wheel shakes (`SHAKING`), and `KP` is 0.15. On the model this brought the shaking from about 2 degrees to 0.4 or less, and cost some quickness.
- **Third try, on the way home at 16:00** (`data/*_2026-12-31_15-58-47*`), with the calmer version: 241 s of lane following, 157 s of them above 50 mph. No steering fault. Ethan called it seamless.

| | First run, 15:38 | Way home, 16:00 |
|---|---|---|
| Wheel late, above 50 mph | 0.82 s | 0.58 s |
| Wheel off the wanted angle on average, above 50 mph | 0.58 degrees | 0.41 |
| Sway in the lane quicker than 10 s, above 50 mph | 0.127 m | 0.124 m |
| Slower drift in the lane, above 50 mph | 0.077 m | 0.116 m |
| Seconds with shaking over 0.8 degrees, 28 to 40 mph | 7% (43% in the second try) | 0% of 41 s |

- **Still open from that run:** the sway in the lane is hardly smaller, although the wheel follows better. The slow drift is larger, perhaps because the place in the lane is now learned at the same time (a guess). At 28 to 40 mph the car was 0.3 m left of its learned place: the correction (`bend`) that it had learned at 55 mph was to the left, and changes slowly. At 24 mph it shook a little in 12 s of steering.
- **Learned at 55 mph:** spring 0.20 to 0.25, close to its limit of 0.25, and friction 0.25, at its limit.

**First drive in the dark, 17:11 to 17:21** (`data/*_2026-12-31_17-09-25*`, `17-17-34*`): 426 s of lane following, 292 s of them above 45 mph, up to 60 mph. No steering fault. Above 45 mph the model was sure of both lines 100% of the time, with a road brightness of 8 to 10.

- **The quick sway in the lane** above 45 mph was 0.072 and 0.100 m in the two parts, against 0.126 on the first run and 0.120 on the way home. The wheel was 0.58 and 0.42 s late. Other stretches of road, so only a hint.
- **Below 45 mph** the car sat about 0.1 m left of the middle to 0.06 m right of it, and not at its learned place.
- **One damaged line from the CAN adapter (`72B`) stopped the program at 60 mph,** at 17:17:33. The steering went back to the driver, and `plug.py` had pass-through on again about 2 s later: the first time that the relays switched on in the moving car. Damaged lines are now left out and counted.
- **Gale's clock jumped forward by 0.4 to 1.2 s** three times that day, when it got the time over the hotspot. The ESP's clock counted 0.02 s meanwhile. At 17:19:17 the picture seemed a second old, and the steering paused for a moment. The age of a picture is now measured with a clock that doesn't jump.

### Why the car weaves, and the kick, 2026-12-31

From the four drives with highway lane following that day, 15:36 to 17:22, and a simulation. The kick has not been tried in the car.

- **The wheel sticks (measured).** Above 50 mph the car sways about every 4 to 5.5 s in most stretches, by 4 to 10 cm (standard deviation, 0.1 to 0.6 Hz). The wheel stands still 50 to 65% of the time, and is typically 0.75 degrees off when it breaks free. It comes 0.35 to 0.95 s after the wanted angle. The car then turns with the wheel almost at once.
- **Friction makes the delay, not the camera or the computer (simulated, 55 mph).** With the friction the car swayed by about 6 cm. Without the camera's and computer's delay it was 6.3 to 6.5, with half the friction 2.7 to 3.4, and with none 1.9 to 2.5.
- **What frees the wheel (measured):** about 0.35 of help, at 31 and at 56 mph, from 419 breakaways. The pull toward the center is about 0.11 per degree at 56 mph and 0.06 at 31. The rule that learned from "the wheel is behind" had arrived at 0.20 to 0.25 for that pull.
- **The kick** (`wheel.py`): help in the direction of the error, as large as the friction that it learned at that speed. Friction, spring and pull are now learned only from the moments when the wheel breaks free. Replayed on the recorded drives, this got to a friction of about 0.4 from a start at 0 and from a start at 0.5.
- **Simulated at 55 mph with the camera in the loop,** 50 s each: the sway was 3.8, 4.0 and 5.4 cm, against 5.7, 6.2 and 6.4 before. Starting with a friction of 0 it was still 6.2 in the first minute, and with 0.4 it was 3.5.
- **Shaking at low speed is the risk.** The model says 0.24 to 0.46 degrees at 34 mph, against 0.13 to 0.33 before. For the version that shook in the car at 15:51 it says 0.43 to 1.38, and the car did 0.72. With everything learned at its limit, a light wheel shakes by up to 2.7 degrees at 22 mph on the model, until the detector has brought the kick down.
- **Shaking is now seen in the wheel's own quick movements** (`QUICK`, `SHAKING`), and lowers the kick only at that speed. In the recorded drives that measure was 0.62 degrees where the wheel shook and 0.08 to 0.28 in the calm ones. The one before looked at the error: 0.65 against 0.23 to 0.43. It took lateness for shaking, and on the model it then removed the kick.
- **Halving and doubling** `KICK_AT`, `LEARN` and `FORGET` changed little on the model, except that `KICK_AT` 1.0 makes the wheel later at 56 mph (0.28 s, against 0.17). `SHAKING` matters more: at 0.2 most of the kick is lost at low speed.
- **Not built:** learning the delay that openpilot's model is told (`STEER_DELAY`, a guess of 0.275 s). At 0.65 it answers about 0.2 s earlier at 55 mph. With fixed numbers, a kick and a delay of 0.6 together got to about 2.9 cm.

### Checks of the steering review, 2026-12-31

`notes/steering_review_2026-12-31.md` lists 24 findings of other agents. An agent repeated the important ones with the real `pilot.py` and `core.c`, and looked for them in that day's recordings. Everything here was tried at the desk only, not in the car.

- **The wheel model pushes as fast as the ESP.** In `tools/bench.py` the old command goes on until the new one arrives, as in `core.c`. With that, the kick still makes the wheel about half as late, with about the same shaking (22 to 56 mph, 8 wheels). One run with the camera in the loop swayed by 3 to 7 cm in each 10 s. The simulated numbers in the section about the kick are from a model whose push changed 25% slower.
- **Old answers from the ESP** came in 7 of 12 starts of `drive.py`, 41 to 54 of them, and never during a run. `esp_link.py` takes an answer only when its number is newer than the last one. The dashboard shows how many it left out.
- **The longest pause of the program while steering** was 0.39 s, at 60 mph. Why isn't known. In one step the target moved by 0.9 degrees, away from the wanted angle. The steering counts at most 0.04 s for one decision.
- **The sum of the sensor's two signals** was 3478 to 3689 mV at the pins in 55 minutes of that afternoon. The ESP accepts 3097 to 3770. One wire that reads too low can look like up to about 2.6 Nm from the driver before the ESP notices (calculated). With a lower limit of 3400 mV that would be about 0.8 Nm. It costs installing the ESP's program again, and a limit that is closer to normal values. Not decided.

### How openpilot steers and calibrates itself

Read in its source code on 2026-12-31. The links go to the versions that were read. This is about cars that take a torque request, such as the 2016-18 RAV4. Nothing of it is built here.

**It has no model of the steering wheel, and it makes no test movements.** It works in sideways acceleration ([`latcontrol_torque.py`](https://github.com/commaai/openpilot/blob/df68acc52d5acbe3cebcd71ff9e20e4064ca56b8/openpilot/selfdrive/controls/lib/latcontrol_torque.py)):

    torque = (wanted sideways acceleration - road slope - offset + friction boost + feedback) / motor strength

- **The feedback is P and I only,** with the same gains for every car that is steered this way. P is much higher at low speed. The code says that the simple relation holds above about 25 mph.
- **It allows for the delay:** the error is what the car does now against what was asked for one delay ago.

What it learns while driving:

| Value | When it learns | Limits |
|---|---|---|
| Motor strength, friction, offset ([`torqued.py`](https://github.com/commaai/openpilot/blob/df68acc52d5acbe3cebcd71ff9e20e4064ca56b8/openpilot/selfdrive/locationd/torqued.py)) | It steers itself, above 34 mph, no hands. At least 4,000 points at 20 a second (200 s), with pushes of different sizes both ways | Strength within 30% and friction within 50% of a [preset for the car model](https://github.com/commaai/opendbc/blob/992f4c6c641f5d0ccb9e2de442d2e2436fbd59ac/opendbc/car/torque_data/params.toml) |
| Straight ahead, steering ratio, tire stiffness, road slope ([`paramsd.py`](https://github.com/commaai/openpilot/blob/df68acc52d5acbe3cebcd71ff9e20e4064ca56b8/openpilot/selfdrive/locationd/paramsd.py)) | Above 2 mph, with the wheel within 45 degrees, also when the driver steers | Ratio from 0.5 to 2 times the preset |
| Delay from request to turning ([`lagd.py`](https://github.com/commaai/openpilot/blob/df68acc52d5acbe3cebcd71ff9e20e4064ca56b8/openpilot/selfdrive/locationd/lagd.py)) | It steers itself, above 50 mph, for at least about 2 minutes | 0.15 to 0.65 s |
| Where the camera points ([`calibrationd.py`](https://github.com/commaai/openpilot/blob/df68acc52d5acbe3cebcd71ff9e20e4064ca56b8/openpilot/selfdrive/locationd/calibrationd.py)) | Above 15 mph on fairly straight road, at least 25 s | |

It keeps most of these between drives and changes them slowly, so it relies on good starting values and not on a new calibration at each start.

**What this could mean here** (an agent's reading, not tested):

- Above about 30 mph, the same formula may do without a good model of how the wheel sticks and jumps (~70%). It treats friction as one number, while the tests here suggest that friction grows with the motor's force (see above). At 10 to 17 mph, where the tests so far were, it doesn't learn strength or friction, and relies on a high P.
- Straight ahead is probably the first value to learn live, then motor strength and friction as slow corrections.
- Its numbers for the RAV4 don't carry over. Those cars take a torque request directly, and here the push goes through the curve of the motor's help, which also fades with speed. That curve is measured (`wheel.py`) and could go in front of the formula.
- The recorded drives can give rough starting values. They are rough because the driver's hands turned the wheel too.

### Plugging in starts everything, 2026-12-31

`plug.py` on Gale, with the real hub, ESP, CAN adapter and camera. How to use it is in the README. The times are from Gale's log.

| What | Result |
|---|---|
| Hub plugged in, Gale asleep with its lid closed | twice: it woke, and "ready" came 6.9 and 6.6 s after that. About 2 s of this is the wait before anything is said |
| Hub plugged in, Gale awake | once: "ready" after 6.1 s |
| Unplugged while parked, twice | `drive.py` ended after 5 s, and Gale slept within 8 s with its lid closed |
| `drive.py` failed while it steered at 60 mph (17:17:33) | pass-through was on again 1.8 s later, with the wheel at 1.6 degrees and 0.1 Nm from the hands. The car reported no steering fault. It steered again 9 s later, when cruise control was set again |
| Gale switched on with the hub plugged in | `drive.py` failed 6 times in 90 s, because it needed Tailscale's address. It doesn't any more. Not repeated since |

- **Only one case of the relays switching on while moving is measured,** with a straight wheel and light hands. In a curve it is untested. `plug.py` waits until the hands push with less than 1 Nm.
- **systemd-logind can let Gale sleep again right after the cable woke it:** after 19 s at 16:45, and after 40 ms at 17:33. Since then `plug.py` blocks that, and waits 32 s for the car's devices (an agent's choice, just above the 30 s in logind's settings). Tested with a pretend lid only.
- **The cable's plug in the wrong port switches Gale off** (17:34, HDMI or USB-A, by accident). Covering those ports would prevent it. Software can't.
- **The CAN adapter came up in its bootloader** at two of the first plug-ins through the hub, both about a second after it was unplugged. Why isn't known: the quick replug, or its BOOT button being pressed. `plug.py` notices it and says to unplug for five seconds. That advice is a guess.
- **Not tested in the car:** the chime, the dashboard without `drive.py`, a start without Hyprland, and the cable coming out while driving. Heat and sound with Gale closed in the backpack are also unknown.

### Parked tests of version 2 of the ESP's program, 2026-12-31

Engine on, in Park, hands off unless it says otherwise. Data: `data/*_2026-12-31_12-54-46*` and `13-09-07*`. No steering fault in any of them.

| Test | Result |
|---|---|
| Driver steering in pass-through, from 87 degrees left to 55 right, up to 4.9 Nm | the car saw the same torque within 0.12 Nm in 99% of the rows. The larger differences were at the first jerk of the wheel, where the two readings are not from the same moment |
| Push of 1 Nm for 4 s | 0.3 degrees left, 1.5 right |
| Push of 2 Nm for 4 s | 17 degrees left, 19 right |
| Hold 5 degrees left, 5 right, then 0, for 4 s each | ended within 1.3 degrees, no overshoot, within 1 degree after 3.2 to 3.8 s |
| Program error, and hang, without a push and during 2 Nm | the wheel went back 13 degrees. The car saw a false 7 Nm in one message in 3 of the 4 |
| ESP's USB cable pulled, without a push and during 2 Nm at 16 degrees | the relays went back to the sensor. No fault when the car's messages were read again, after about 1 to 2 minutes. A fault would still have been there, since it stays until the car was off |

- **What the car saw at the moment that the cable was pulled is not recorded** in these tests, because the log ended with `drive.py`. It now goes on for 20 s after an error.
- **The USB line can get stuck when the ESP was just plugged in.** Gale then read the same few bytes thousands of times, and `drive.py` said that the ESP does not answer. It happened once in two starts after the cable was plugged in or the program was installed, and starting again fixed it. The first start after the installation was probably the same (~85%): it had 384 garbled lines and about 54 more valid answers than questions, so old data was repeated. Version 1 never did this, and it only spoke when asked, while version 2 also sent readings when nothing on Gale took them. That is why version 3 waits for commands. Whether it helps is not tested (~75% that it does, an agent's guess).
- While it ran, up to 5 more lines were garbled, and 20 ms of sensor readings were lost.

### Next steps

In no fixed order. What the road and empty lot tests show will change this list.

- Knocking on the box to see the glitch that cut the assist is not planned any more (Ethan, 2026-12-31). `drive.py` still reports and records a jump of the sensor's signal if one happens by itself.
- Install version 3 of the ESP's program. Then plug its cable out and in and start `drive.py`, a few times, to see whether the USB line still gets stuck.
- Try `MAX_ACC` 30 in the rolling tests, and test at higher speeds. Everything so far is from 10 to 17 mph.
- Decide how much more than 3 Nm to allow. The outputs reach about 5, shared with the driver's torque.
- Turn the ignition off during pass-through, leave the ESP plugged in for a minute, and look for a fault at the next start.
- Failures not tried yet: a sensor wire opens, and the ESP dies while the driver is turning the wheel.
- Try ways of handing over between the driver and the program (see "Open design questions").
- Measure the delay from a push to the motor current.
- Bigger angles. The driver's own turns at 13:32 on 2026-12-28 needed about 3.7 Nm at 60 to 180 degrees, 4.5 Nm at 240 to 300 and 5.4 Nm near the stops, parked. The ESP can fake about 5 Nm.
- First readings of the relay contact resistance.

### Limits in the programs, and where they come from

The first table is for the earlier programs, and the second for `drive.py`. All of these were picked for parked tests or by calculation, and are easy to change. The 2 Nm and 15 degrees in particular will probably change after driving tests, because nobody knows yet how much push a moving car needs.

| Value | Where | Source | What it costs |
|---|---|---|---|
| At most 2 Nm of added push (20 steps) | `MAX_PUSH` in `esp_main.py`, `hold_angle.py` and `push.py` | Claude's guess. Later tests: the driver held the wheel still against it with 1.1 to 1.9 Nm, parked | Less steering. Parked, it turns the wheel about 19 degrees |
| At most about 5 Nm for driver and added push together | `MAX_SHIFT` in `esp_main.py` | The top of the ESP's output range, measured | Above 5 Nm from the driver, the assist stops growing in pass-through. An added push uses up part of the 5 Nm |
| Targets within 15 degrees | `hold_angle.py` | From the 2 Nm test, parked: it reaches about 19 | No larger targets, although a rolling car may need less push for them |
| Stop past 45 degrees (`hold_angle.py`) or 30 degrees of turning (`push.py`) | `MAX_ANGLE`, `MAX_TURN` | Claude's guess, some room above the targets | Ends the push when the driver makes a larger turn |
| Driver takes over at 2.5 Nm | `TAKEOVER` in `hold_angle.py` | Claude's guess. Tried once: small jerk, felt fine to Ethan | Lower lets go sooner but may react to bumps. Higher needs more force |
| Only in Park | `hold_angle.py`, `push.py`, `eps_check.py`, `eps_clear.py`, `eps_record.py` | Claude's choice for the parked tests. `passthrough.py` has no such check | Has to change in `hold_angle.py` before any driving test |
| Drop the push after 200 ms without a command | `TIMEOUT` in `esp_main.py` | Claude's guess. Commands come about every 30 ms, so it survives about 6 lost ones. Tested with a frozen laptop | A wrong push can last 0.2 s after the laptop freezes. Shorter would react to small hiccups |
| Pass-through on after 15 s of sensor power and 1 s of a calm wheel | `pass_log.py` | Claude's choice, so that the engine has probably started. The calm limits are those of `passthrough.py` | Without the bus it doesn't know the speed, so it can also switch on while driving |
| After a dropout, stay on the sensor until the ignition was off | `pass_log.py` | Claude's choice, so that a loose cable doesn't keep switching the relays | One dropout ends the test for that drive |
| Restart the ESP after 50 ms without a sign of life | `WATCHDOG` in `esp_main.py` | Claude's choice. The slowest loop measured in the car was 3.4 ms | The computer gets a frozen signal for up to 50 ms after a hang. Shorter is possible but leaves less room |
| Sensor signals must add up to 4.6 to 5.6 V | `SUM_LOW`, `SUM_HIGH` in `esp_main.py` | Claude's choice, a little wider than the computer's own 4.85 to 5.35 V (Toyota's manual). It did not trigger in the recordings of 2026-12-29 | It may accept a sensor that the computer would reject |
| Middle level, volts per step, Nm per step | `MIDDLE`, `OFFSET`, `MV_PER_STEP`, `NM_PER_STEP` | Measured in the car, 2026-12-28 and 29 | |
| How fast it corrects the angle | `P`, `I`, `CLOSE` in `hold_angle.py` | Claude's guesses. No wobble while parked | Slow: about 3 s for 10 degrees. Will need new values for a moving car |

| Value, new programs | Where | Source | What it costs |
|---|---|---|---|
| At most 3 Nm of added push | `core.c`, `pilot.py` | Ethan's choice, so that it can hold 1.5 m/s² of sideways acceleration at 55 mph. By the fit in `wheel.py` that takes about 2.8 Nm. Only up to 2 Nm was tried in the car | A wrong push is up to 50% stronger than in the parked tests |
| Push changes by at most 15 Nm/s | `core.c` | Claude's choice, after Ethan asked for a response that isn't too weak or slow. The parked gains were found with it | It softens jumps less: a wrong push reaches 3 Nm in 0.2 s |
| Push fades after 100 ms without a command | `core.c` | Claude's choice. Commands come every 20 ms | A laptop hiccup that is longer than that is felt as a short dip |
| Gives way to the driver between 1.0 and 2.5 Nm, and comes back within 1 s | `GIVE_WAY`, `RETURN` in `pilot.py` | Claude's guess. Ethan's usual torque while driving is 0.7 Nm, and over 1.2 to 1.4 in a tenth of the time (measured) | A driver who holds the wheel firmly weakens the steering |
| Follows the lane from 29 to 112 km/h | `LANE_SPEEDS` in `pilot.py` | Claude's guess | Nothing below that |
| Waits while a blinker is on, out of D, or without a lane | `pilot.py` | Claude's choice | It comes back by itself, with a sound |
| When the lane is lost, the push only shrinks, over 0.7 s | `FADE` in `pilot.py` | Claude's guess. It protects against a push that grows or turns around just after the lane is gone | It doesn't correct the wheel any more in that time |
| Cruise control starts the steering only from pass-through | `drive.py` | Claude's choice, so that Off and faults last | After Off, pass-through has to be switched on at the dashboard |
| Off and faults last until all of the car's messages stop | `plug.py` | Measured: with the ignition off, all six went silent in every recording that shows it | After a fault it takes switching the car off, or the dashboard |
| At most 15 degrees, and 1.5 m/s² of sideways acceleration | `steer.py` | 15 is Claude's guess, 1.5 is Ethan's choice. In the recorded drives he used more than 1.5 about 0.5% of the time | Tighter curves are left to the driver |
| The lane may be 0.4 s old | `MOST_LANE_AGE` in `drive.py` | Claude's guess. Usual is about 0.1 s | A frozen camera is noticed that much later. In the tests the push was gone after about 0.5 s |
| Relays switch on only with less than 1 Nm from the hands | `CALM` in `pilot.py` | Claude's choice, since switching was only tried hands off. Switching off has no such check | Let go of the wheel for a moment to switch on |

**Why the push limit is on the ESP:** the ESP is the last step before the steering computer, so its limit also holds when a program on the laptop is wrong. It costs very little: raising it means reinstalling `esp_main.py`, which works with the engine running and the relays off. The laptop can always use a lower limit. The ESP is not on the car's bus, so anything that needs the brake, speed or wheel angle has to be on the laptop, unless the ESP gets its own bus connection.

**The ESP:** an ESP32 DevKit V1 (chip ESP32-D0WD-V3) with MicroPython 1.29.0, on Gale's USB. `scratch/esp_main.py` is its `main.py`. `D25` and `D26` are its two analog outputs, 8 bits each. When no command comes for 200 ms it only drops the added push. To install it: `uvx mpremote connect /dev/ttyUSB0 cp esp_main.py :main.py`.

- Use pin 1 as ground, never the frame (see "Where everything goes"), and Gale has run on its battery while the circuit is connected. The ESP's USB is not isolated, so a charger could add a second path to ground or noise on the signals (Claude's caution, not tested). The cost is Gale's battery life on a drive.
- Don't power anything from pin 3, which supplies the sensor.

### The other options, not needed while option E works

1. **Listen only.** Log the bus from the OBD port during a normal drive, with the adapter in listen-only mode.
   - Confirm the speed, and find what the steering angle reads on a straight road.
2. **First sends, parked.**
   - The computer's software version is `8965B42053`.
   - Option B got no reaction, with or without a steering amount.
3. **Find the torque request**, listen-only. Log while the stability control works, at low speed in a large empty lot with snow or loose gravel. Braking with one side on a slippery patch is the first case that Toyota describes.
   - Look for a value from the brake computer that rests at zero and swings both ways only during these events.
   - Check it against motor current that the driver's own torque doesn't explain.
   - **If no such value appears, drop option A.**
4. **Option C in this car, parked.** There is no bench and no spare column: the car is the test rig, and the original computer goes back in if anything is wrong. Steps 1 and 3 don't have to come first.
   - Buy one computer from a 2017-18 gas RAV4 (see "Parts to buy").
   - **Desk check before fitting:** power it from a small 12 V source with only the CAN adapter attached, `120R` jumper on, and read its software ID (request `1A8801` to `7A1`). It will report the missing motor and sensor but should still answer (~85%, untried). A match to `8965B42063`, `42073`, `42082` or `42083` means that it is the right kind of unit. Otherwise return it.
   - **Fit it**, following the recall instructions [9], with the battery disconnected. Write the assist map. Check for a warning light and for normal assist while parked.
   - **Test it** as in "C: testing a swapped computer".
   - Measure how much torque it gives, how long it lasts before it times out or faults, what happens when the message stops, freezes or has a bad value, and how hard it is to overpower by hand.
5. **Decide.** It is good enough only if it gives normal power steering with no warning light, can hold a steady, small torque for minutes, stops by itself when messages stop, and is easy to overpower.
6. **An empty lot at low speed.**

Option A is the fallback if the swap fails. Testing it needs the box between the bus and the computer, because the brake computer's own message can't be removed from the bus any other way.

If this works, `steer.py` needs one more layer. The computer takes a **torque**, while `steer.py` outputs a wheel **angle**, so a small loop has to adjust torque until the measured angle matches. `hold_angle.py` is that loop.

## Parts to buy

One computer from a 2017-18 gas RAV4, with `42191` or `0R061` on the label, from a seller who takes returns. No spare column and no bench power supply. Used units are plentiful: about 200 in junkyard listings on car-part.com from $40, median about $100, and $60-150 on eBay. New is $535-590.

Prices are from eBay on 2026-12-24. **No label photo has been looked at**, so ask each seller for a clear photo of the label and the donor's year or VIN.

| Listing | Price | Notes |
|---|---|---|
| [Computer from a 2017 Japan-built LE](https://www.ebay.com/itm/147361634947) | $148, or $133 with coupon | Donor VIN given, 30-day returns paid by the seller, 6-month warranty. Listed under catalog numbers, label unknown |
| [`42191`](https://www.ebay.com/itm/920061309714) | $80 | Year not stated |
| [`0R061` from a 2018](https://www.ebay.com/itm/168844495785) | $58 + $21 shipping | |
| [`0R061`](https://www.ebay.com/itm/227509864360) | $79 | Year not stated |

Possible extra: a cable for Toyota's Techstream software, if the torque sensor calibration is needed.

A spare computer like this car's (label `42151`, [about $110](https://www.ebay.com/itm/401940466699)) is only useful for option A or D. Not one from the recall's build window.

Option A in the car also needs a box with two CAN connections and a bypass relay.

## Risks

What can go wrong, how sure we are, and what avoiding it would cost.

**The setup in the car**

- **Any break in the sensor's path stops the assist suddenly:** splice, long wires, screw terminals or relay contacts, with or without the ESP. The wheel gets heavy but still steers, which matters most in a slow turn. The assist then stays off until the car has been off for a while (measured: 4 minutes was too short, 10 to 16 was enough). The joints are soldered, superglued and taped.
- **It has happened: bumping the box cut the assist** (Ethan, reported 2026-12-30). With the engine on, he accidentally wiggled the box while mounting the camera. A steering fault light came on and the assist went out. The ESP and everything else was unplugged (Ethan), so the relays were at rest and the break was in the straight path from sensor to computer, not in the ESP or its program. The assist was back on 2026-12-30 at 09:36, and shaking the box cut it again within 20 seconds, with `C1513` (`data/can_2026-12-30_09-36-11_startup.log`). The torque reading jumped from 0 to +7.00 Nm in one message, went back to 0, and did so again 0.32 s later, right before the fault. A lost green/white signal gives +7, as when that joint was pulled on 2026-12-28, and a lost red/black one alone should give -7 (calculated from its direction). An opening and a short to ground look the same. **Tests later that day:** with the car off and the relays switched on, shaking and wiggling broke nothing between `COM` and the computer, and knocks gave breaks of at most 0.13 ms (`wiggle.py`). With the engine on, the relays at rest and the ESP watching green and red, shaking did nothing, but three knocks each gave +7 Nm for one message, and the last one a fault (`data/shake_2026-12-30_11-10-09.csv`). At each knock green and red both swung by up to about 0.8 V at the ESP's pins, in both directions, for about 10 ms. Neither reached 0 before the fault, so a plain break of the green wire is unlikely (~10%). That both move points to something they share, but what is still open: both relays bouncing at once (Ethan's idea, ~40%, an agent's guess), the sensor's power or ground, or parts touching inside the box. **Two hours of driving didn't trigger it** (2026-12-30, up to 64 mph, relays at rest). While moving, neither signal changed by more than 0.25 V within 10 ms at the ESP's pins, which turning the wheel does too. So ordinary road bumps didn't do what a knock on the box does, but a hard knock while driving still could. To find it, with the car off and the ESP unplugged: measure red to black and green to white while wiggling one wire at a time, then each of the four wires to ground.
- **In normal driving the car runs either straight through the relays or in pass-through** (Ethan, 2026-12-29). Straight through, only the wires and contacts can fail. In pass-through the ESP, its program and its USB power can too. The relays then switch back to the sensor, which went without a fault in every parked test. Pass-through also makes the assist feel slightly stronger, which Ethan prefers.
- **Untested: the ESP dying while the driver is turning the wheel.** After a crash the computer has no signal for about 6 ms, then bouncing until about 13 ms (measured at the desk on the earlier relay boards). It starts to react after 15 to 28 ms (measured in the car). A hang holds the last push for up to 50 ms before that. So losing the assist in a turn is possible. A parked try costs one run of `fail_idle.py`, and maybe 10 to 16 minutes of waiting if it faults.
- **USB power:** it dropped several times on 2026-12-28 while cables were moved, and once for no known reason. In pass-through each drop is a switch back to the sensor.
- **A wrong program on the ESP** could fake 5 to 6 Nm (calculated). A limit in hardware would rule that out, but it needs extra parts and makes the limit harder to change while we still don't know the right one. Not decided.
- **How much a push does in a moving car is unknown.** The computer assists less at speed, and a push gives only the assist, without the driver's own force. So holding an angle at speed probably takes a bigger push than the driver's torque in the drives (~85%, an agent's guess). See "Two highway drives, 2026-12-30". An empty lot is the cheapest place to start.
- **Recall 15V144** covers some RAV4s built from August 18 to November 21, 2014, with a bad resistor in this computer that can cut the assist. This car's computer has a different part number (`42151`) from the recalled one (`0R020`), so it probably isn't affected (~85%). Entering the VIN at nhtsa.gov/recalls would settle it.

**Sending on the bus**

- Option E doesn't need it. `passthrough.py` and `hold_angle.py` only listen. `push.py` and the `eps_*` programs send requests that read, and `eps_clear.py` erases codes.
- Sending unknown messages has side effects: on 2026-12-27 it probably changed the drive mode and the display language. `drive_test.py` sent possible steering requests while driving in an empty lot that day, without a reaction or a warning.

**Working on the column and the computer**

- Toyota's manual says to disconnect the battery and wait at least 90 seconds before working near the airbags.
- For option C: the original computer is the way back if a replacement doesn't work, and it should keep its own settings (~85%). A mismatched replacement could run without assist. For option D: a failed flash could leave the car without power steering, which is why a spare makes sense.
- For option A: it alters a message that belongs to the stability control. A mistake could cancel a real skid correction or push the wrong way.

## Open design questions

These need road tests, and the answers will change with what we learn.

- **Calibrating itself** (Ethan's idea, 2026-12-31). About 30 seconds of driving would measure torque and how the wheel responds, that would be used for the drive, and it would be updated live when it turns out to be off. The road, the camera's position and the torque sensor can all shift between drives, and the gains found at 12 mph don't have to hold at other speeds. The model in `tools/bench.py` has seven numbers, and these could be what it learns. A first version learns three of them, without test movements: see "First lane following on a road". openpilot learns more slowly: see "How openpilot steers and calibrates itself".
- **Handing over between the driver and the program.** `hold_angle.py` drops its push all at once at 2.5 Nm. That is simple and clear, but gives a small jerk and has to be switched on again. The push could instead fade as the driver pushes and come back afterwards. Then small corrections don't end it, but it is less clear who is steering. Ethan doesn't want every touch of the wheel to switch it off.
- **The brake.** Switching off at the brake is familiar and always within reach, but it ends lane keeping every time the car slows down. Staying on needs another quick way to switch off. For the first road tests, lane keeping is on while cruise control holds a speed (Ethan's choice), so the brake ends it. When it was switched on at the dashboard, the brake doesn't.
- **How much force and angle to allow** on the road.
- **How the driver knows that it is on or off:** sound, light, or just the feel of the wheel.

## Open questions

1. **Can the request steer during normal driving, or only during a skid?** This decides option A.
2. How strong is it? Highway corrections probably need 1-3 Nm at the wheel, which is also a guess.
3. Does a 2017-18 computer accept this car's other computers when the assist map is written? This decides option C, and only the car can answer it.
4. Do the pins of the two car-side plugs carry the same signals on a 2017-18 computer?
5. Does it need the camera message `0x48B`?

## Sources

2014 RAV4 service manual, on jdmfsm.info:

1. [Power steering: overview](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/ncf/contents/NM1000000005PV0.html), and the [list of steering pages](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/site/s/ncf-55.html)
2. [Power steering: control and fail-safe](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/ncf/contents/NM1000000005PUU.html), and [pins and voltages](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507H.html)
3. [Diagnostic data list](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507Z.html)
4. [Fail-safe chart](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507K.html), [speed signal fault](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507R.html), [assist map writing](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507F.html) and [map mismatch](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507V.html)
5. [Brake control: cooperation with the power steering](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/ncf/contents/NM1000000005PUG.html)
6. [Brake control: signals between computers](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM1000000005E4D.html)
7. [CAN overview](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/ncf/contents/NM1000000005G0F.html) and [bus diagram, cars built from November 2013](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000BMBH.html)
8. [Lane departure alert](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/ncf/contents/NM100000000BOM4.html)

Recall 15V144:

9. [Repair instructions](https://static.nhtsa.gov/odi/rcl/2015/RCRIT-15V144-3417.pdf) (part number, removal through the gauge cluster) and [defect report](https://static.nhtsa.gov/odi/rcl/2015/RCLRPT-15V144-4217.PDF) (build dates)

Later RAV4s and the swap:

10. [opendbc Toyota software versions](https://github.com/commaai/opendbc/blob/master/opendbc/car/toyota/fingerprints.py) (the four known 2016-18 steering computer versions)
11. Listing photos behind the plug comparison: [`0R020`](https://www.ebay.com/itm/286309241830) and [`0R060`](https://www.ebay.com/itm/800607880795)
12. Toyota's catalog on toyotapartsdeal.com: [computers](https://www.toyotapartsdeal.com/parts-list/2017-toyota-rav4-jpp/electrical/switch_relay_computer.html) and [column and motor](https://www.toyotapartsdeal.com/parts-list/2017-toyota-rav4-jpp/power_train_chassis/steering_column_shaft.html). Change the year (2013-2018) and the plant (`jpp` Japan, `nap` Canada) in the address
13. [RetroPilot's bench notes for the 2017 Corolla computer `89650-02B50`](https://github.com/RetroPilot/ecu_can_docs/tree/HEAD/EPS/89650-02B50): the messages it needs and its states
14. [Toyota power steering calibration and codes](https://automotivetechinfo.com/2020/10/understanding-toyota-electronic-power-steering-eps/), and a [code list for the RAV4](https://toyota-club.net/files/techdata/dtc/ch_st_eps_rav4.htm) that doesn't say which generation
15. [2014-16 Corolla retrofit guide](https://medium.com/@riveai/2014-2016-corolla-openpilot-retrofit-guide-59bd040f1cc7), and its software, [wocsor's openpilot fork](https://github.com/wocsor/openpilot/blob/corolla_11g/selfdrive/car/toyota/values.py), which holds the fake camera messages
16. [Lane keeping added to a 2017 Lexus RC F](https://www.clublexus.com/forums/rc-f-2015-present/958646-adding-lane-keep-assist-to-17-rc-f-for-self-driving.html)
17. Which cars had lane keeping: [2017 press release](https://pressroom.toyota.com/2017-rav4-gains-new-grades-standard-toyota-safety-sense/) and the [2016 dealer source book](https://pictures.dealer.com/antiochtoyotascion/7b539a660a0e0acc0800654524f975a8.pdf)

18. [Torque sensor faults `C1511`-`C1514`](https://www.jdmfsm.info/Auto/Japan/Toyota/RAV4/XA40%20RAV4%20%282012-2018%29/2014%20RAV4%20ASA42%20ASA44%20Service%20Manual%20USA%20%28N00023%29/N00023/manual/repair/contents/RM100000000507N.html), in the 2014 manual. `C1513` means that the two signals disagree too much

Don't use trav4.net's steering pages. They are labelled for this generation, but the text describes the 2006-12 RAV4.
