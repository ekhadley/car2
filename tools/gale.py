"""Bring the newest code to Gale and run it there, from Tav:

    python tools/gale.py start [OPTIONS OF drive.py]     copy the committed code, check it, start drive.py again, and say whether it is healthy
    python tools/gale.py bring                           only copy the committed code. For when the car isn't connected
    python tools/gale.py install                         copy the code, and set Gale up to show the dashboard all the time and to start by itself when the car's cable is plugged in
    python tools/gale.py status                          what runs there now, and what the recorder saw in the last 10 minutes
    python tools/gale.py flash                           install the ESP's program too, then start. Only with the car standing still. It leaves the steering stock meanwhile
    python tools/gale.py fetch [DATE]                    copy the recordings of that day (today) to data/
    python tools/gale.py stop                            end everything but the dashboard. With its lid closed, Gale then goes to sleep

What changes something runs on Gale as a systemd unit, so a lost connection doesn't interrupt it. This asks again until Gale answers, for up to 2 minutes.
"""
import re
import subprocess
import sys
import time
from pathlib import Path

PROJECT = Path(__file__).parent.parent
FOLDER = "wgmn/car"
SSH = ["/usr/bin/ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=3"]
PATIENCE = 120   # seconds


def gale(command):
    """Run it on Gale, again if the connection fails. So only for commands that may run twice. Returns (exit code, output)."""
    end = time.monotonic() + PATIENCE
    while True:
        done = subprocess.run([*SSH, "gale", f"cd {FOLDER} && {{ {command}\n}}"], capture_output=True, text=True, stdin=subprocess.DEVNULL)
        if done.returncode != 255:
            return done.returncode, (done.stdout + done.stderr).strip()
        if time.monotonic() > end:
            sys.exit(f"no connection to Gale for {PATIENCE} s: {done.stderr.strip()}")
        print("no connection to Gale, trying again")
        time.sleep(3)


def git(*words):
    return subprocess.run(["git", *words], cwd=PROJECT, capture_output=True, text=True, check=True).stdout.strip()


def without_recordings(changes):
    """What git status says, without the camera's aim that drive.py writes next to each recording."""
    return "\n".join(line for line in changes.splitlines() if not re.fullmatch(r"\?\? data/drive_[\d_-]+\.aim\.json", line))


def changes_there():
    code, text = gale("git status --porcelain")
    assert code == 0, text
    return without_recordings(text)


def bring_code():
    changed = "\n".join(line for line in without_recordings(git("status", "--porcelain")).splitlines() if not line.startswith("?? scratch/"))   # nothing in the car uses a new experiment
    if changed:
        sys.exit(f"commit first, so that it is known what runs in the car:\n{changed}")
    head = git("rev-parse", "HEAD")
    code, text = gale("git config receive.denyCurrentBranch updateInstead")   # a push then also updates the files there
    assert code == 0, text
    if text := changes_there():
        sys.exit(f"Gale has changes of its own in {FOLDER}. Look at them first:\n{text}")
    end = time.monotonic() + PATIENCE
    while (push := subprocess.run(["git", "push", "--quiet", f"gale:{FOLDER}", "HEAD:main"], cwd=PROJECT, capture_output=True, text=True, env={"GIT_SSH_COMMAND": " ".join(SSH), "PATH": "/usr/bin", "HOME": str(Path.home())})).returncode:
        if "rejected" in push.stderr or time.monotonic() > end:
            sys.exit(f"could not bring the code to Gale:\n{push.stderr}")
        print("the push failed, trying again:", push.stderr.strip().splitlines()[-1])
        time.sleep(3)
    there = changes_there() + gale("git rev-parse HEAD")[1]
    assert there == head, f"Gale has {there} after the push, and Tav has {head}"
    print(f"Gale has the code of {git('log', '-1', '--format=%h, %s')}")


def refresh():
    """Let the dashboard run the new code, unless drive.py runs."""
    print(gale("if [ $(systemctl --user is-active car-drive) = active ]; then echo 'drive.py runs, so the new code comes with the next start'; else systemctl --user restart car-plug; fi")[1])


def run_unit(name, command):
    """Run this on Gale as a unit of its own, wait until it ends and print what it said. Returns its exit code."""
    stamp = f"{name}-{int(time.time())}"
    code, text = gale(f"systemctl --user cat {stamp} >/dev/null 2>&1 || systemd-run --user --quiet --unit {stamp} -p RemainAfterExit=yes -p WorkingDirectory=$HOME/{FOLDER} {command}")
    assert code == 0, text
    while gale(f"systemctl --user show -P SubState {stamp}")[1] in ("running", "start"):
        time.sleep(1)
    code = int(gale(f"systemctl --user show -P ExecMainStatus {stamp}")[1])
    print(gale(f"journalctl --user -u {stamp} -o cat --no-pager _SYSTEMD_USER_UNIT={stamp}.service")[1])
    gale(f"systemctl --user stop {stamp}; systemctl --user reset-failed {stamp}; true")
    return code


def start(options):
    return run_unit("car-start", " ".join([".venv/bin/python", "-u", "live/start.py", *options]))


if __name__ == "__main__":
    what, *options = sys.argv[1:] or ["help"]
    if what == "start":
        bring_code()
        sys.exit(start(options))
    elif what == "bring":
        bring_code()
        refresh()
    elif what == "install":
        bring_code()
        code, text = gale("systemctl --user enable $PWD/live/car-plug.service && systemctl --user daemon-reload && systemctl --user is-enabled car-plug")
        assert code == 0, text
        refresh()
        print("car-plug is installed. Waking up with the lid closed needs the password. Run this on Tav:\n")
        print(f'/usr/bin/ssh -t gale "sudo sh -c \'cp /home/ek/{FOLDER}/live/90-car.rules /etc/udev/rules.d/ && udevadm control --reload && udevadm trigger --action=add --subsystem-match=usb\'"')
    elif what == "flash":
        bring_code()
        code = run_unit("car-flash", ".venv/bin/python -u live/start.py --flash")
        sys.exit(code or start(options))
    elif what == "status":
        print(gale("""git log -1 --format='code: %h, %s'
for u in car-plug car-drive car-recorder car-awake; do echo "$u: $(systemctl --user is-active $u)"; done
.venv/bin/python live/start.py --status
echo "last 10 minutes:"; .venv/bin/python live/recorder.py --last 10""")[1])
    elif what == "fetch":
        day = options[0] if options else time.strftime("%Y-%m-%d")
        print(gale("sync")[1], end="")
        kinds = [f"--include={kind}_{day}_*" for kind in ("drive", "can", "health")]
        sys.exit(subprocess.run(["rsync", "-a", "--partial", "--info=stats1,name1", "-e", " ".join(SSH), *kinds, "--exclude=*", f"gale:{FOLDER}/data/", f"{PROJECT}/data/"]).returncode)
    elif what == "stop":
        print(gale(".venv/bin/python live/start.py --stop")[1])
    else:
        sys.exit(__doc__)
