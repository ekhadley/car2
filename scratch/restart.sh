#!/bin/zsh
# On Gale: start live/drive.py again without the camera, and switch pass-through on if the car stands still and the hands are off. From elsewhere: ssh gale wgmn/car/scratch/restart.sh
# It runs as the systemd unit car-drive, and this script as car-restart, so that a lost connection stops neither.
if [[ $1 != inside ]]; then
    systemctl --user reset-failed car-restart 2>/dev/null
    systemd-run --user --quiet --collect --unit car-restart $0:A inside
    sleep 9
    journalctl --user -u car-restart -u car-drive --since -10s --no-pager -o cat
    exit
fi
cd ~/wgmn/car
systemctl --user kill -s INT car-drive 2>/dev/null
for i in {1..20}; do systemctl --user is-active -q car-drive || break; sleep 0.25; done
systemctl --user stop car-drive 2>/dev/null
systemctl --user reset-failed car-drive 2>/dev/null
sleep 1   # systemd-inhibit refuses while the old one is still being cleared away
systemd-run --user --quiet --unit car-drive --working-directory=$HOME/wgmn/car systemd-inhibit --what=sleep:idle:handle-lid-switch --who=drive.py --why="tests in the car" .venv/bin/python -u live/drive.py --only car,esp --quiet
sleep 4
curl -s localhost:7441/state | python3 -c '
import json, sys
s = json.load(sys.stdin)
print({k: s[k] for k in ("mode", "esp", "gear", "speed", "hands", "warning", "error", "missing")})
sys.exit(not (s["speed"] == 0 and abs(s["hands"]) < 0.6 and not s["warning"] and not s["error"]))' && curl -s -X POST -H "Content-Type: application/json" -d '{"mode":"pass"}' localhost:7441/set && sleep 0.7 && curl -s localhost:7441/state | python3 -c 'import json, sys; s = json.load(sys.stdin); print("now", s["mode"], s["esp"], s["why"])'
