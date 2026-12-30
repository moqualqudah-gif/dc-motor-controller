#!/usr/bin/env python3
"""Plot a PID step-response log captured from the firmware console.

The firmware's `step <counts/s> [ms]` command streams CSV:

    ms,setpoint,vel,duty,current_mA
    10,3000,45,4.5,120.3
    ...

Capture it to a file (e.g. `screen -L`, minicom log, or copy-paste),
then:

    python3 tools/plot_step.py steplog.csv
    python3 tools/plot_step.py steplog.csv -o docs/step_response.png

Lines starting with '#', the header row, and console noise (prompts,
partial lines) are skipped, so a raw terminal capture works as-is.
"""

import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLUMNS = ("ms", "setpoint", "vel", "duty", "current_mA")


def read_log(path):
    rows = []
    with open(path, newline="") as f:
        for line in csv.reader(f):
            if len(line) != len(COLUMNS):
                continue  # prompts, banners, partial lines
            try:
                rows.append([float(x) for x in line])
            except ValueError:
                continue  # header row or garbled characters
    if not rows:
        sys.exit(f"error: no data rows found in {path} "
                 f"(expected CSV: {','.join(COLUMNS)})")
    rows.sort(key=lambda r: r[0])
    return [list(col) for col in zip(*rows)]  # columns: t, sp, vel, duty, ma


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log", help="CSV capture from the 'step' console command")
    ap.add_argument("-o", "--out", help="output image (default: <log>.png)")
    ap.add_argument("--title", default=None, help="plot title")
    args = ap.parse_args()

    t, sp, vel, duty, ma = read_log(args.log)
    t = [x / 1000.0 for x in t]  # ms -> s
    out = args.out or str(Path(args.log).with_suffix(".png"))

    fig, (ax1, ax2) = plt.subplots(
        2, 1, sharex=True, figsize=(9, 6.5),
        gridspec_kw={"height_ratios": [3, 2]},
    )

    ax1.plot(t, sp, drawstyle="steps-post", lw=1.2, ls="--",
             color="#888888", label="setpoint")
    ax1.plot(t, vel, lw=1.6, color="#1f77b4", label="velocity")
    ax1.set_ylabel("velocity (counts/s)")
    ax1.legend(loc="lower right")
    ax1.grid(True, alpha=0.3)
    ax1.set_title(args.title or f"Velocity step response — {Path(args.log).name}")

    ax2.plot(t, duty, lw=1.4, color="#2ca02c", label="duty (%)")
    ax2.set_ylabel("duty (%)", color="#2ca02c")
    ax2.tick_params(axis="y", labelcolor="#2ca02c")
    ax2.grid(True, alpha=0.3)

    ax2b = ax2.twinx()
    ax2b.plot(t, ma, lw=1.2, color="#d62728", alpha=0.8, label="current (mA)")
    ax2b.set_ylabel("current (mA)", color="#d62728")
    ax2b.tick_params(axis="y", labelcolor="#d62728")

    ax2.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"wrote {out}  ({len(t)} samples, {t[-1]:.2f}s)")


if __name__ == "__main__":
    main()
