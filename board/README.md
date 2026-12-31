# Steering interceptor board

The circuit of option E in `../notes/power_steering_computer.md`, on one board: 97 x 80 mm, two layers. Designed on 2026-12-30. Ethan ordered the boards and parts on 2026-12-31. Not built yet. The values below are an agent's choices unless it says otherwise.

- `circuit.py` is the circuit: every part and the net on each pin. `make_schematic.py` and `make_pcb.py` turn it into the KiCad project. Change these, not the KiCad files, because `./build.sh` overwrites them.
- `./build.sh` rebuilds everything, runs KiCad's checks, and writes to `out/`: `top.png`, `schematic.pdf`, `erc.txt`, `drc.txt`, `print.pdf` (real size, print at 100 %) and `factory.zip`. KiCad runs in Docker (`kicad.sh`).
- `parts.csv` is the parts list, with links. Prices are from search results of 2026-12-31. Order the relay with `-Y` in its name, the pins of the other one are spaced differently.

## Plugs

| Plug | Pins |
|---|---|
| Sensor, DE-9 male on the board | 1 and 2 red, 6 and 7 black, 4 and 5 green, 8 and 9 white, 3 ground (pin 1 of the torque sensor plug). The metal shell is not connected, so that it can't bring in the car frame's ground |
| Bypass, a second one of the board's DE-9 with wires soldered between its legs | 1 to 6, 2 to 7, 4 to 8, 5 to 9. On the car's cable it replaces the box: red to black and green to white |
| CAN | H and L only, no ground |
| USB | the ESP32 board's plug marked UART. It has its own chip, so the laptop keeps the port when the ESP32 restarts |
| 12 V, later | needs a fuse of about 1 A in the wire. Its minus is not connected to the board's ground |

## How it works

| Part | Why |
|---|---|
| Relay K1, Omron G6K-2P-Y, 4.5 V | At rest it joins red to black and green to white. Gold-alloy contacts for at least 10 uA, release within 3 ms (datasheet). 4.5 V and not 5 V because the ESP32 board's diode takes about 0.3 V. When hot it needs about 4.3 V (calculated). With less it stays at rest |
| D1, 15 V | Ends the coil's current quickly, so that the relay drops out sooner than with a plain diode |
| DAC U2, MCP4822 | 0 to 4.096 V in steps of 1 mV, with its own reference. It can give about 12 mA (datasheet, figure 2-27), and the steering computer takes up to about 4 mA. Through R4 and R5 the wires reach about 4.0 V. The highest in the car was 3.9 V (measured) |
| U3, 74AHCT125 | The DAC wants more than the ESP32's 3.3 V on its inputs |
| 15k and 22k on each wire | 4.7 V becomes 2.8 V for the ESP32's inputs, which are good up to about 2.9 V |
| CAN chip U4, SN65HVD230 | It can only listen until jumper JP1 is put on |

ESP32 pins: `IO4` red, `IO5` green, `IO6` black, `IO7` white, `IO10` CS, `IO11` data and `IO12` clock of the DAC, `IO14` relay, `IO15` CAN receive, `IO16` CAN send.

## What the new firmware has to take care of

- **A program error must switch the relay off.** ESP-IDF 6.1.1 answers one by restarting only the processors (`panic_restart` in `panic_handler.c`), and it swaps our 10 ms watchdog for one of 1 s. The pins probably keep their state meanwhile (~85 %), and the DAC keeps its voltage, so the last push would go on until the program starts again. The first thing in the panic handler should be to set `IO14` low. The same applies to `../firmware/esp` on the older ESP32, where the pin is `D23`.
- **Match the outputs to the sensor.** R4 and R5 take about 2 %, and the DAC is off by up to 2 %. Uncorrected, the sum of the wires could fall to 4.82 V, and the computer's lowest is 4.85 V (calculated). With the relay at rest, black and red are the same wire, and white and green too, which shows how the four inputs differ. With the relay on, black can then be adjusted to read as red does.
- **Limit both wires together** at the end of the range, or their sum becomes wrong.
- **Check black and white after switching.** If they don't follow the DAC, the relay didn't switch.

## Checked on 2026-12-30

- KiCad's checks: no electrical errors, nothing unconnected, board and schematic agree. One layout error is left on purpose: pin 7 of U2 touches the front ground plane at one place and not two. The back plane reaches it too.
- A second agent compared every pin with the datasheets and followed the copper of the resting path. It found no wiring error.
- Not checked: anything on real hardware. On the bench before the car: both outputs into 1k resistors, the time the relay needs, a program error, a hang and a pulled USB cable, and that the CAN chip hears the bus without the jumper.
