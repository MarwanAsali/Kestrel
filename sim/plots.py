"""Plot a flight log written by jsbsim_env.py."""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # write files, never open a window
import matplotlib.pyplot as plt
import numpy as np

LINE, TEXT, MUTED, GRID = "#257de0", "#1f1f1f", "#6b6b6b", "#e4e4e4"

# One row per quantity: (y-axis unit, [(CSV column, panel title), ...])
PANELS = [
    ("rad", [("phi_rad", "Roll (phi)"),
             ("theta_rad", "Pitch (theta)"),
             ("psi_rad", "Heading (psi)")]),
    ("rad/s", [("p_rad_s", "Roll rate (p)"),
               ("q_rad_s", "Pitch rate (q)"),
               ("r_rad_s", "Yaw rate (r)")]),
    ("m/s^2", [("fx_m_s2", "Specific force x (forward)"),
               ("fy_m_s2", "Specific force y (right)"),
               ("fz_m_s2", "Specific force z (down)")]),
]
SEGMENTS = ["level", "roll\nleft", "roll\nright", "pitch\nup", "pitch\ndown", "level"]


def load_log(path):
    """Read the CSV into a structured array, one field per column."""
    return np.genfromtxt(path, delimiter=",", names=True)


def plot_flight(log, path):
    fig, axes = plt.subplots(3, 3, figsize=(13, 8), sharex=True, layout="constrained")
    for row, (unit, signals) in zip(axes, PANELS):
        for ax, (column, title) in zip(row, signals):
            ax.plot(log["time_s"], log[column], color=LINE, linewidth=1.8)
            ax.set_title(title, loc="left", fontsize=10, color=TEXT)
            ax.set_ylabel(unit, fontsize=9, color=MUTED)
            ax.set_xlim(0, 60)
            ax.set_xticks(range(0, 61, 10))
            ax.margins(y=0.08)
            ax.ticklabel_format(useOffset=False)
            ax.grid(color=GRID, linewidth=0.8)
            ax.tick_params(colors=MUTED, labelsize=8, length=0)
            ax.spines[:].set_visible(False)
    for ax in axes[0]:  # name the scripted segments under the top row
        for i, name in enumerate(SEGMENTS):
            ax.text(10 * i + 5, -0.04, name, transform=ax.get_xaxis_transform(),
                    ha="center", va="top", fontsize=8, color=MUTED)
    for ax in axes[-1]:
        ax.set_xlabel("time (s)", fontsize=9, color=MUTED)
    fig.suptitle("Scripted flight, JSBSim c172x truth (specific force at the pilot station)",
                 fontsize=12, color=TEXT)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log")
    parser.add_argument("--out", default="logs/flight.png")
    args = parser.parse_args()
    plot_flight(load_log(args.log), args.out)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
