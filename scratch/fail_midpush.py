"""THIS MOVES THE STEERING WHEEL. Ramp to a push, hold it, then break the ESP's program or stop hold.py. python scratch/fail_midpush.py STEPS hang|freeze. Needs pass-through on."""
import glob, os, signal, subprocess, sys, time
os.chdir("/home/ek/lanecam"); sys.path.insert(0, "/home/ek/lanecam")
from can_adapter import Adapter
peak, how = int(sys.argv[1]), sys.argv[2]
assert abs(peak) <= 20 and how in ("hang", "freeze") and open("LEVELS").read().strip() == "p 0"
def output(text):
    open("LEVELS.new", "w").write(text); os.rename("LEVELS.new", "LEVELS")
signed = lambda b: int.from_bytes(b, "big", signed=True)
def angle(d):
    s = signed(d[:2]) & 0xFFF; t = d[4] >> 4
    return (s - 4096 if s > 2047 else s) * 1.5 + (t - 16 if t > 7 else t) * 0.1
adapter = Adapter(); adapter.open(listen_only=True)
rows, bus, died, frozen = [], {}, None, None
begin = time.time()
try:
    while (t := time.time() - begin) < (10 if how == "hang" else 32):
        for i, d in adapter.read(0.01):
            bus[i] = bytes.fromhex(d)
            if i in ("260", "394", "025"): rows.append((time.time(), i, bus[i]))
        if t < 1: continue
        assert bus["3BC"][1] == 0x20 and bus["0B4"][5] == bus["0B4"][6] == 0 and bus["394"] == b"\0\0" or died, "not parked, or a fault"
        if died is None:
            if abs(angle(bus["025"])) > 35: raise SystemExit("the wheel turned too far")
            output(f"p {round(peak * min(1, (t - 1) / 3))}")
            if t > 6:
                died = time.time()
                if how == "hang": output("hang")
                else:
                    frozen = int(subprocess.check_output(["pgrep", "-f", "^python -u scratch/hold.py"]).split()[0]); os.kill(frozen, signal.SIGSTOP)
finally:
    if died is None or how == "freeze": output("p 0")
    adapter.close()
name = time.strftime("midpush_%Y-%m-%d_%H-%M-%S.csv")
with open(name, "w") as f:
    for t, i, d in rows: f.write(f"{t - died:.4f},{i},{d.hex()}\n")
print(name, how, "at 0 ms")
last = -999
for t, i, d in rows:
    ms = 1000 * (t - died)
    if i == "025": now = angle(d)
    if i == "260" and (-60 < ms < 260 or ms - last >= (400 if ms < 3000 else 1500) and ms > -500): last = ms; print(f"{ms:6.0f} ms: seen {signed(d[1:3]) / 100:+.2f} Nm, assist {signed(d[5:7]):+6d}, byte0 {d[0]:02x}, wheel {now:+.1f}")
print("0x394:", sorted({d.hex() for t, i, d in rows if i == "394"}))
print("\n".join(l for l in subprocess.run([sys.executable, "eps_check.py"], capture_output=True, text=True).stdout.split("\n") if any(k in l for k in ("0x394", "138", "2115"))))
if frozen: print("hold.py is still frozen, process", frozen)
