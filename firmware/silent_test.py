"""With retries on and nobody to acknowledge, normal mode retries forever, so 150 frames overflow the 64-slot queue (error bit 4, 0x10). Listen-only drops them. M1 goes first because error bits stay set until power-off."""
import glob
import os
import select
import time
import tty

PORT = glob.glob("/dev/serial/by-id/*CANable2*")[0]
fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
tty.setraw(fd)


def cmd(text, wait=0.05):
    os.write(fd, text.encode() + b"\r")
    time.sleep(wait)
    out = b""
    while select.select([fd], [], [], 0.05)[0]:
        out += os.read(fd, 4096)
    return out


cmd("C")
print("version", cmd("V"))
for mode in ["M1", "M0"]:
    cmd("C"), cmd("S6"), cmd("A1"), cmd(mode)
    print(mode, "before", cmd("E"))
    cmd("O")
    for i in range(150):
        cmd("t1230", 0.003)
    print(mode, "after 150 sends", cmd("E"))
    cmd("C")
os.close(fd)
