"""Log the car's CAN bus on Gale, listen-only: python scratch/canlog.py [SECONDS]. Without SECONDS it runs until Ctrl+C. It stops with an error if the adapter is unplugged or the car goes quiet for a second.

Writes ~/lanecam/can_DATE.log, one message per line: unix time, ID in hex, data in hex. The time is when Gale read the message, not when it was on the bus.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else float("inf")
adapter = Adapter()
adapter.open(listen_only=True)
path = Path.home() / f"lanecam/can_{time.strftime('%Y-%m-%d_%H-%M-%S')}.log"
print(f"listening, writing {path}", flush=True)
start = last_print = time.time()
count, ids = 0, set()
try:
    with open(path, "w") as log:
        while time.time() - start < seconds:
            messages = adapter.read(wait=1)
            assert messages, "no messages for 1 second: ignition off, or a car wire is loose"
            now = time.time()
            for msg_id, data in messages:
                log.write(f"{now:.4f} {msg_id} {data}\n")
                ids.add(msg_id)
            count += len(messages)
            if now - last_print > 2:
                last_print = now
                print(f"{now - start:.0f} s: {count} messages, {len(ids)} IDs", flush=True)
finally:
    print(f"stopped after {time.time() - start:.0f} s: {count} messages, {len(ids)} IDs", flush=True)
adapter.close()
