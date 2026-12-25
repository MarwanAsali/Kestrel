"""Run every replay scenario, write the result tables into README.md and draw the plots.

All result numbers in the README come from here. They are the worst of 10 noise seeds.
"""
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import bridge
import replay

ROOT = Path(__file__).parents[1]
IMAGES = ROOT / "docs" / "img"

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
TEXT, MUTED, GRID, TRUTH = "#1f1f1f", "#6b6b6b", "#e4e4e4", "#b0b0b0"

# (requirement, scenario, description, tilt limit, heading limit) - limits from docs/SRS.md
ACCURACY = [
    ("HLR-001, 002", "scripted", "Scripted flight", 4.5, 9.0),
    ("HLR-005", "accel_missing", "Accelerometer missing for 10 s", 4.5, 9.0),
    ("HLR-005", "mag_missing", "Magnetometer missing for 30 s", 4.5, 9.0),
    ("HLR-006", "accel_stuck", "Accelerometer stuck for 20 s", 6.0, 12.0),
    ("HLR-006", "mag_stuck", "Magnetometer stuck for 20 s", 6.0, 12.0),
    ("HLR-008", "turn_10deg", "60 s turn at 10 deg of bank", 4.0, 6.0),
    ("HLR-008", "turn_20deg", "60 s turn at 20 deg of bank", 4.0, 6.0),
]


def results_table():
    lines = ["| Requirement | Case | Worst tilt error | Limit | Worst heading error | Limit |",
             "|---|---|---|---|---|---|"]
    for ids, scenario, text, tilt_limit, heading_limit in ACCURACY:
        s = replay.summary(scenario)
        lines.append(f"| {ids} | {text} | {s['tilt_max']:.1f} deg | {tilt_limit:.1f} deg "
                     f"| {s['heading_max']:.1f} deg | {heading_limit:.1f} deg |")

    scripted = replay.runs("scripted")
    start = [np.flatnonzero(r.valid)[0] for r in scripted]

    def slowest(scenario, condition, after):
        return max(replay.first_time(r, condition(r), after) for r in replay.runs(scenario))

    gyro = ("gyro_missing", "gyro_stuck", "gyro_nan")
    fault_start = replay.SCENARIOS["gyro_missing"][1][0].start
    fault_end = replay.SCENARIOS["gyro_missing"][1][0].end
    stuck_start = replay.SCENARIOS["accel_stuck"][1][0].start
    rows = [
        ("HLR-001", "RMS tilt error, scripted flight",
         f"{replay.summary('scripted')['tilt_rms']:.2f} deg", "1.5 deg"),
        ("HLR-003", "Gyro bias error at 60 s",
         f"{max(np.abs(r.bias_error[-1]).max() for r in scripted):.3f} deg/s", "0.1 deg/s"),
        ("HLR-004", "Time to first valid attitude",
         f"{max(r.time[i] for r, i in zip(scripted, start)):.2f} s", "1.1 s"),
        ("HLR-004", "Tilt error at that moment",
         f"{max(r.tilt[i] for r, i in zip(scripted, start)):.2f} deg", "1.5 deg"),
        ("HLR-004", "Heading error at that moment",
         f"{max(r.heading[i] for r, i in zip(scripted, start)):.2f} deg", "3 deg"),
        ("HLR-006", "Time to flag a stuck accelerometer",
         f"{slowest('accel_stuck', lambda r: r.status & bridge.ACCEL_STUCK != 0, stuck_start):.2f} s",
         "0.2 s"),
        ("HLR-006", "Time to flag a stuck magnetometer",
         f"{slowest('mag_stuck', lambda r: r.status & bridge.MAG_STUCK != 0, stuck_start):.2f} s",
         "1.0 s"),
        ("HLR-007", "Time to report invalid after gyro loss",
         f"{max(slowest(s, lambda r: ~r.valid, fault_start) for s in gyro):.2f} s", "0.2 s"),
        ("HLR-007", "Time to be valid again once the gyro is back",
         f"{max(slowest(s, lambda r: r.valid, fault_end) for s in gyro):.2f} s", "1.5 s"),
    ]
    lines += ["", "| Requirement | Measured | Worst result | Limit |", "|---|---|---|---|"]
    lines += [f"| {' | '.join(row)} |" for row in rows]
    return "\n".join(lines)


def unseen_table():
    s = replay.summary("unseen")
    return "\n".join([
        "| Flight never used for tuning | Worst tilt error | RMS tilt error | Worst heading error |",
        "|---|---|---|---|",
        f"| Steep climbing turn, shallow descending turn, wing rocking (90 s) "
        f"| {s['tilt_max']:.1f} deg | {s['tilt_rms']:.1f} deg | {s['heading_max']:.1f} deg |"])


def gentle_table():
    lines = ["| 60 s turn at | Worst tilt error | Worst heading error | Still reported as valid |",
             "|---|---|---|---|"]
    for bank in (3, 4, 5):
        s = replay.summary(f"turn_{bank}deg")
        lines.append(f"| {bank} deg of bank | {s['tilt_max']:.1f} deg | {s['heading_max']:.1f} deg "
                     f"| {'yes' if s['always_valid'] else 'no'} |")
    return "\n".join(lines)


def style(ax, title, unit):
    ax.set_title(title, loc="left", fontsize=10, color=TEXT)
    ax.set_ylabel(unit, fontsize=9, color=MUTED)
    ax.grid(color=GRID, linewidth=0.8)
    ax.tick_params(colors=MUTED, labelsize=8, length=0)
    ax.spines[:].set_visible(False)


def plot_scripted(path):
    """Estimate against truth, and the error, for one run."""
    seed = replay.TEST_SEEDS[0]
    r = replay.run("scripted", seed)
    log = replay.truth("scripted")
    true = np.degrees(np.column_stack([log[c] for c in ("phi_rad", "theta_rad", "psi_rad")]))
    fig, axes = plt.subplots(2, 3, figsize=(13, 6), sharex=True, layout="constrained")
    for i, name in enumerate(("Roll", "Pitch", "Heading")):
        shown = r.valid
        axes[0, i].plot(r.time, true[:, i], color=TRUTH, linewidth=5, label="JSBSim truth")
        axes[0, i].plot(r.time[shown], (true[:, i] + r.error[:, i])[shown], color=BLUE,
                        linewidth=1.5, label="C filter")
        style(axes[0, i], name, "deg")
        axes[1, i].plot(r.time[shown], r.error[shown, i], color=BLUE, linewidth=1.5)
        style(axes[1, i], f"{name} error", "deg")
        axes[1, i].set_xlabel("time (s)", fontsize=9, color=MUTED)
        axes[1, i].set_xlim(0, r.time[-1])
    axes[0, 0].legend(frameon=False, fontsize=9, labelcolor=TEXT, loc="upper right")
    fig.suptitle(f"Scripted flight: C filter against truth (one run, noise seed {seed})",
                 fontsize=12, color=TEXT)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_turns(path):
    """Error during steady turns, one line per bank angle: the worst run of each."""
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.2), sharex=True, layout="constrained")
    turns = [(4, ORANGE), (10, AQUA), (20, BLUE)]
    for bank, color in turns:
        worst = max(replay.runs(f"turn_{bank}deg"), key=lambda r: r.heading[r.settled].max())
        for ax, error in zip(axes, (worst.tilt, worst.heading)):
            ax.plot(worst.time[worst.valid], error[worst.valid], color=color, linewidth=1.8,
                    label=f"{bank} deg of bank")
    for ax, title in zip(axes, ("Tilt error", "Heading error")):
        style(ax, title, "deg")
        ax.axvspan(10, 80, color="#f5f5f5", zorder=0)
        ax.text(45, 0.97, "turning", transform=ax.get_xaxis_transform(), ha="center", va="top",
                fontsize=9, color=MUTED)
        ax.set_xlabel("time (s)", fontsize=9, color=MUTED)
        ax.set_xlim(0, 90)
        ax.set_ylim(0, None)
    axes[0].legend(frameon=False, fontsize=9, labelcolor=TEXT, loc="upper left")
    fig.suptitle("Steady turns: the gentle one is the dangerous one (worst of 10 runs each)",
                 fontsize=12, color=TEXT)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def fill_in(text, name, table):
    """Replace what is between the <!-- name --> and <!-- /name --> markers."""
    pattern = rf"(<!-- {name} -->\n).*?(<!-- /{name} -->)"
    text, count = re.subn(pattern, lambda m: f"{m[1]}\n{table}\n\n{m[2]}", text, flags=re.S)
    if count != 1:
        raise ValueError(f"expected one {name!r} block in README.md, found {count}")
    return text


def main():
    readme = ROOT / "README.md"
    text = readme.read_text()
    for name, table in (("results", results_table()), ("unseen", unseen_table()),
                        ("gentle", gentle_table())):
        text = fill_in(text, name, table)
        print(table, end="\n\n")
    readme.write_text(text)
    IMAGES.mkdir(parents=True, exist_ok=True)
    plot_scripted(IMAGES / "scripted.png")
    plot_turns(IMAGES / "turns.png")
    print("updated README.md and docs/img/")


if __name__ == "__main__":
    main()
