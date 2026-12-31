"""Record the bus while the ESP goes away. python scratch/fail_idle.py WAIT_SECONDS [COMMAND]. Without COMMAND it waits for the USB cable to be pulled."""
import glob, os, subprocess, sys, time
os.chdir("/home/ek/lanecam"); sys.path.insert(0, "/home/ek/lanecam")
from can_adapter import Adapter
log = sorted(glob.glob("hold_*.csv"))[-1]
assert open("LEVELS").read().strip() == "p 0"
adapter = Adapter(); adapter.open(listen_only=True)
rows, start, gone, size = [], time.time(), None, 0
grown = time.time()
while time.time() - start < float(sys.argv[1]) and not (gone and time.time() - gone > 3):
    if len(sys.argv) > 2 and time.time() - start > 1.5 and open("LEVELS").read().strip() == "p 0":
        open("LEVELS.new", "w").write(sys.argv[2]); os.rename("LEVELS.new", "LEVELS")
    for i, d in adapter.read(0.02):
        if i in ("260", "394", "025"): rows.append((time.time(), i, bytes.fromhex(d)))
    if os.path.getsize(log) != size: size, grown = os.path.getsize(log), time.time()
    if gone is None and time.time() - grown > 0.25: gone = grown
adapter.close()
if gone is None: sys.exit("nothing happened")
name = time.strftime("gone_%Y-%m-%d_%H-%M-%S.csv")
signed = lambda b: int.from_bytes(b, "big", signed=True)
def angle(d):
    s = signed(d[:2]) & 0xFFF; t = d[4] >> 4
    return (s - 4096 if s > 2047 else s) * 1.5 + (t - 16 if t > 7 else t) * 0.1
with open(name, "w") as f:
    for t, i, d in rows: f.write(f"{t:.4f},{i},{d.hex()}\n")
near = [(round(1000 * (t - gone)), i, d) for t, i, d in rows if -300 < 1000 * (t - gone) < 3000]
print(name, "last ESP answer at 0 ms")
for t, i, d in near:
    if i == "260" and (abs(signed(d[1:3])) > 20 or abs(signed(d[5:7])) > 300): print(f"{t} ms: seen {signed(d[1:3]) / 100:.2f} Nm, assist {signed(d[5:7])}, byte0 {d[0]:02x}")
wheel = [angle(d) for t, i, d in near if i == "025"]
print(f"wheel from {wheel[0]:.1f}, lowest {min(wheel):.1f}, highest {max(wheel):.1f}, end {wheel[-1]:.1f} degrees. 0x394: {sorted({d.hex() for t, i, d in near if i == '394'})}")
print("\n".join(l for l in subprocess.run([sys.executable, "eps_check.py"], capture_output=True, text=True).stdout.split("\n") if any(k in l for k in ("0x394", "138", "2115"))))
