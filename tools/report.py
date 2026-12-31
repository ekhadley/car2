"""What happened in a drive: python tools/report.py [DRIVE ...]     without a name, the newest one. Get the recordings with tools/gale.py fetch first.

Prints faults, gaps, lost connections, straight ahead, every push and held angle, and how the lane's angle compares with the driver's. Draws figures/report_DRIVE.png, and figures/jump_DRIVE_N.png with the 30 seconds around each jump of the torque sensor's signals.
Angles are degrees at the steering wheel and torques Nm, positive to the left, as in drive.py.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from logs import MPH, PROJECT, Drive, clock, drives
from esp_link import JUMP

BACK, INK, DIM, GRID = "#191919", "#efefef", "#9c9c9c", "#333333"
BLUE, ORANGE, AQUA, RED = "#338ced", "#e76624", "#00a888", "#eb6263"
FIGURES = PROJECT / "figures"
AROUND = 15   # seconds before and after a jump
plt.rcParams.update({"figure.facecolor": BACK, "axes.facecolor": BACK, "savefig.facecolor": BACK, "text.color": INK, "axes.labelcolor": DIM, "xtick.color": DIM, "ytick.color": DIM, "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "font.size": 10, "lines.linewidth": 1.4})


def stretches(where, t, least=0.0):
    """Start and end times of the stretches where it holds, if they last this long."""
    edges = np.flatnonzero(np.diff(np.r_[False, where, False].astype(int)))
    return [(t[a], t[b - 1]) for a, b in zip(edges[::2], edges[1::2]) if t[b - 1] - t[a] >= least]


def middle(values):
    low, mid, high = np.nanpercentile(values, (5, 50, 95))
    return f"{mid:+.2f} (5 to 95%: {low:+.2f} to {high:+.2f})"


def overview(d):
    speed = np.nan_to_num(d["speed"])
    dt = np.clip(np.diff(d.t, append=d.t[-1]), 0, 0.2)
    print(f"\n{d.name}: {clock(d.t[0])} to {clock(d.t[-1])}, {(d.t[-1] - d.t[0]) / 60:.1f} min, {(speed * dt).sum() / 1609:.1f} miles, up to {speed.max() * MPH:.0f} mph")
    modes = [f"{m} {dt[d['mode'] == m].sum():.0f} s" for m in np.unique(d["mode"])]
    print("  modes:", ", ".join(modes))


def faults(d):
    t, data = d.car("394")
    seen = [(clock(a), x.hex()) for a, x, before in zip(t, data, [b"\0\0", *data]) if x != before]
    print("  steering fault:", "none" if not seen and len(t) else "NO MESSAGES 0x394" if not len(t) else ", ".join(f"{x} at {a}" for a, x in seen))
    gaps = np.diff(d.t)
    print(f"  longest pause between decisions: {gaps.max() * 1000:.0f} ms" + (f", over 100 ms at {', '.join(clock(x) for x in d.t[1:][gaps > 0.1][:8])}" if (gaps > 0.1).any() else ""))
    t, _ = d.car("025")
    quiet = stretches(np.r_[np.diff(t) > 0.25, False], t)
    print("  car's messages missing for over 0.25 s:", ", ".join(f"{clock(a)}" for a, _ in quiet[:8]) or "never")
    passing = (d["esp"] == "pass") & (np.abs(d["turning"]) < 5) & (np.abs(d["hands"] + d["push"]) < 4.8)
    if passing.sum() > 50:
        print("  torque that the car saw, minus what it should have seen:", middle((d["seen"] - d["hands"] - d["push"])[passing]))


def connections(d):
    if not d.health:
        print("  no recording of the connections (recorder.py did not run)")
        return
    shown = [e for e in d.health if e["kind"] in ("usb", "sleep", "network", "power", "car") or "is gone" in e.get("text", "") or "stopped" in e.get("text", "") or "restarted" in e.get("text", "")]
    print(f"  connections and other events: {len(shown) or 'nothing'}")
    for e in shown[:40]:
        print(f"    {clock(e['t'])} at {np.interp(e['t'], d.t, np.nan_to_num(d['speed'])) * MPH:.0f} mph: {e['kind']}, {e['text']}")
    samples = [e for e in d.health if e["kind"] == "sample"]
    if samples:
        last = next((e["drive"] for e in reversed(samples) if e["drive"]), {})
        print(f"    battery {samples[0]['battery']} to {samples[-1]['battery']}%, hottest {max(e['temperature'] for e in samples):.0f} C, ESP lines garbled: {last.get('garbled')}, sensor readings lost: {last.get('readings_lost')} ms")


def straight(d):
    """Where the wheel is when the car goes straight. car.py's angle should be 0 there."""
    t, yaw = d.yaw()
    if len(t) == 0:
        return
    smooth = np.convolve(yaw, np.ones(80) / 80, "same")   # about a second
    yaw = np.interp(d.t, t, smooth)
    for low, high in ((18, 35), (35, 50), (50, 90)):
        where = (d["speed"] * MPH >= low) & (d["speed"] * MPH < high) & (np.abs(yaw) < 0.3) & (np.abs(d["turning"]) <= 3) & (d["share"] == 0)
        if where.sum() > 500:
            print(f"  straight ahead at {low} to {high} mph ({where.sum() / 50:.0f} s): wheel {middle(d['angle'][where])} degrees, hands {np.nanmedian(d['hands'][where]):+.2f} Nm")


def tests(d):
    found = d.tests()
    for test in found:
        a, b = test.rows.start, test.hands_off
        mph = np.nanmean(d["speed"][a:b]) * MPH
        print(f"  {clock(d.t[a])} {test.kind} at {mph:.0f} mph{'' if b == test.rows.stop else f', driver took over after {d.t[b - 1] - d.t[a]:.1f} s'}")
        for (i, value), (j, _) in zip(test.steps, [*test.steps[1:], (test.rows.stop, None)]):
            j = min(j, b)
            if j - i < 15:
                continue
            if test.kind == "push":
                print(f"    {value:+.1f} Nm: the wheel went from {d['angle'][i]:+.1f} to {d['angle'][j - 1]:+.1f}")
                continue
            j = i + int(np.flatnonzero(np.abs(d["target"][i:j] - value) < 0.1)[-1]) + 1   # until the wanted angle moves on
            before = d["angle"][max(a, i - 60)]
            way = 1 if value > before else -1
            over = max(0.0, (way * (d["angle"][i - 20:j] - value)).max())
            late = np.abs(d["angle"][max(i, j - 25):j] - value).mean()
            print(f"    {value:+.1f} degrees: overshot by {over:.1f}, and was off by {late:.1f} at the end")
    return found


def lane(d):
    wanted = d["wanted"]
    fast = d["speed"] > 8
    driver, steering = ~np.isnan(wanted) & fast & np.isin(d["mode"], ("off", "pass")), ~np.isnan(wanted) & fast & (d["state"] == "steering") & (d["mode"] == "lane")
    if driver.sum() > 250:
        print(f"  the lane's angle minus the driver's, {driver.sum() / 50:.0f} s: {middle((wanted - d['angle'])[driver])} degrees")
    if steering.sum() > 50:
        print(f"  following the lane, {steering.sum() / 50:.0f} s: the wheel minus the wanted angle: {middle((d['angle'] - wanted)[steering])} degrees")
        full = steering & (np.abs(d["asked"]) > 2.95)
        print(f"    at the push limit {100 * full.sum() / steering.sum():.0f}% of that time. Picture to decision: {np.nanmedian(d['lane_age'][steering]) * 1000:.0f} ms, at most {np.nanmax(d['lane_age'][steering]) * 1000:.0f}")


def jumps(d):
    """Jumps of the torque sensor's signals, with a picture of each."""
    sensor = d.sensor()
    if sensor is None:
        print("  no readings of the torque sensor in this drive")
        return []
    t, red, green = sensor
    largest = np.maximum(np.abs(np.diff(red)), np.abs(np.diff(green)))
    at = np.flatnonzero((largest > JUMP) & (np.diff(t) < 0.003))
    groups = np.split(at, np.flatnonzero(np.diff(t[at]) > 1) + 1) if len(at) else []
    print(f"  torque sensor: {len(t) / 1000:.0f} s of readings, jumps of over {JUMP} mV within a millisecond: {len(groups) or 'none'}")
    for n, group in enumerate(groups[:6], 1):
        first = t[group[0]]
        fig, axes = plt.subplots(3, 1, figsize=(12, 8), constrained_layout=True)
        for ax, before, after in ((axes[0], AROUND, AROUND), (axes[1], 0.05, 0.1)):
            part = (t > first - before) & (t < first + after)
            ax.plot((t[part] - first) * (1 if before > 1 else 1000), red[part], color=RED, label="red")
            ax.plot((t[part] - first) * (1 if before > 1 else 1000), green[part], color=AQUA, label="green")
            ax.set_ylabel("mV at the ESP's pins")
            ax.set_xlabel("seconds" if before > 1 else "milliseconds")
            ax.legend(loc="upper right", ncols=2)
        part = (d.t > first - AROUND) & (d.t < first + AROUND)
        axes[2].plot(d.t[part] - first, d["seen"][part], color=BLUE, label="torque that the car saw")
        axes[2].plot(d.t[part] - first, d["hands"][part] + d["push"][part], color=ORANGE, label="hands and push, by the ESP")
        axes[2].set(ylabel="Nm", xlabel="seconds")
        axes[2].legend(loc="upper right", ncols=2)
        axes[0].set_title(f"The torque sensor's signals jumped at {clock(first)}, by up to {largest[group].max():.0f} mV within a millisecond", loc="left")
        path = FIGURES / f"jump_{d.name}_{n}.png"
        fig.savefig(path, dpi=130)
        plt.close(fig)
        print(f"    {clock(first)}: {largest[group].max():.0f} mV, {len(group)} of them within {t[group[-1]] - first:.2f} s, at {np.interp(first, d.t, np.nan_to_num(d['speed'])) * MPH:.0f} mph, ESP in {d['esp'][min(len(d.t) - 1, np.searchsorted(d.t, first))]}. {path}")
    return [t[g[0]] for g in groups]


def draw(d, found, jumped):
    minutes = (d.t - d.t[0]) / 60
    shown = [t for t in found if t.kind == "angle"][-6:]
    fig = plt.figure(figsize=(15, 13 if shown else 9), constrained_layout=True)
    top, *bottom = fig.subfigures(2, 1, height_ratios=(9, 4)) if shown else (fig,)
    axes = top.subplots(4, 1, sharex=True, gridspec_kw={"height_ratios": (2, 3, 3, 1.2)})
    axes[0].plot(minutes, d["speed"] * MPH, color=BLUE)
    axes[0].set_ylabel("mph")
    axes[0].set_title(f"{d.name}, from {clock(d.t[0])}", loc="left")
    near = np.clip(np.abs(np.nan_to_num(d["angle"])[np.nan_to_num(d["speed"]) > 5]), 0, 40)
    most = max(12, np.percentile(near, 99)) if len(near) else 25
    axes[1].plot(minutes, d["angle"], color=BLUE, label="wheel")
    axes[1].plot(minutes, np.where(np.isin(d["mode"], ("angle", "lane")), d["target"], np.nan), color=ORANGE, label="wanted while steering")
    if not np.isnan(d["wanted"]).all():
        axes[1].plot(minutes, d["wanted"], color=AQUA, label="wanted by the lane", linewidth=1)
    axes[1].set(ylabel="degrees, left is up", ylim=(-most, most))
    axes[1].legend(loc="upper right", ncols=3)
    axes[2].plot(minutes, d["hands"], color=BLUE, label="hands")
    axes[2].plot(minutes, np.where(np.isin(d["mode"], ("off", "pass")), np.nan, d["push"]), color=ORANGE, label="push")
    axes[2].set_ylabel("Nm, left is up")
    axes[2].legend(loc="upper right", ncols=2)
    kinds = [("pass-through", d["esp"] == "pass", AQUA), ("program steers", (d["state"] == "steering"), ORANGE), ("brake", d["brake"] == "True", DIM)]
    for row, (name, where, color) in enumerate(kinds):
        axes[3].broken_barh([((a - d.t[0]) / 60, max((b - a) / 60, 0.02)) for a, b in stretches(where, d.t)], (row + 0.15, 0.7), color=color)
    lost = [e["t"] for e in d.health if " gone from " in e.get("text", "")]
    for row, (times, color) in enumerate(((lost, RED), (jumped, RED)), 3):
        axes[3].plot([(x - d.t[0]) / 60 for x in times], [row + 0.5] * len(times), "|", color=color, markersize=11, markeredgewidth=2)
    axes[3].set(yticks=np.arange(5) + 0.5, yticklabels=[k[0] for k in kinds] + ["USB lost", "sensor jump"], ylim=(5, 0), xlabel="minutes", xlim=(0, max(minutes[-1], 0.1)))
    axes[3].grid(axis="y", visible=False)
    if shown:
        for ax, test in zip(np.ravel(bottom[0].subplots(1, len(shown), sharey=True, squeeze=False)), shown):
            part = slice(test.rows.start, min(test.rows.stop, test.rows.start + 1000))
            t = d.t[part] - d.t[part.start]
            ax.plot(t, d["target"][part], color=ORANGE, label="wanted")
            ax.plot(t, d["angle"][part], color=BLUE, label="wheel")
            if test.hands_off < part.stop:
                ax.axvline(d.t[test.hands_off] - d.t[part.start], color=DIM, linestyle=":")
                ax.text(d.t[test.hands_off] - d.t[part.start], 0.02, " driver", color=DIM, transform=ax.get_xaxis_transform())
            ax.set_title(f"{clock(d.t[part.start])}, {np.nanmean(d['speed'][part]) * MPH:.0f} mph", loc="left", fontsize=10)
            ax.set_xlabel("seconds")
        bottom[0].axes[0].set_ylabel("degrees")
        bottom[0].axes[0].legend(loc="upper right")
    path = FIGURES / f"report_{d.name}.png"
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(f"  {path}")


if __name__ == "__main__":
    FIGURES.mkdir(exist_ok=True)
    for name in [Path(a).name.split(".")[0] for a in sys.argv[1:]] or drives()[-1:]:
        d = Drive(name)
        overview(d)
        faults(d)
        connections(d)
        straight(d)
        found = tests(d)
        lane(d)
        draw(d, found, jumps(d))
