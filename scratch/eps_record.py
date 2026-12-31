"""Record the torque sensor voltages of the parked car. Run on Gale: python scratch/eps_record.py SECONDS

It SENDS diagnostic requests that only read (2121, 2122 and 2115 to the power steering computer), about 130 rounds per second. It stops if the car moves.
Writes ~/lanecam/splice_DATE.csv: seconds, the two signal voltages, driver torque in Nm, then from the bus: driver torque, assist torque, wheel angle, 0x394, and byte 0 of 0x260. The two voltages are read a few ms apart, so their sum is slightly off while the torque changes fast.
"""
import sys
import time

from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter
seconds = float(sys.argv[1])
a = Adapter()
a.open(listen_only=False)
bus = {}
s16 = lambda b: int.from_bytes(b[:2], "big", signed=True)
def read(sec, want=None):
    end = time.time() + sec
    while time.time() < end:
        for i, d in a.read(max(end - time.time(), 0)):
            bus[i] = bytes.fromhex(d)
            if i == "7A9" and want and bus[i][1] == 0x61 and bus[i][2] == want:
                return bus[i][3:1 + bus[i][0]]
read(2)
assert bus["3BC"][1] == 0x20, "not in Park"
start = time.time()
path = time.strftime("/home/ek/lanecam/splice_%Y-%m-%d_%H-%M-%S.csv")
with open(path, "w") as f:
    f.write("t,v21,v22,torque_nm,bus_torque,assist,angle,status394,byte260\n")
    while time.time() - start < seconds:
        assert bus["0B4"][5] == bus["0B4"][6] == 0, "moving"
        r = []
        for p in (0x21, 0x22, 0x15):
            a.send("7A1", bytes([2, 0x21, p]).ljust(8, b"\0"))
            r.append(read(0.2, p))
        if None in r:
            f.write(f"{time.time()-start:.3f},no answer\n")
            continue
        e, g = bus["260"], bus["025"]
        ang = (g[0] << 8 | g[1]) & 0xFFF
        ang = (ang - 4096 if ang > 2047 else ang) * 1.5
        f.write(f"{time.time()-start:.3f},{r[0][0]*4.9725/255:.4f},{r[1][0]*4.9725/255:.4f},{s16(r[2])/100},{s16(e[1:3])},{s16(e[5:7])},{ang},{bus['394'].hex()},{e[0]:02x}\n")
a.close()
print(path)
