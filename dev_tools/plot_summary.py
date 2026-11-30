import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt

COLORS: list[str] = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]
METRICS: list[tuple[str, str]] = [("rms_error", "RMS error"), ("max_error", "Max error")]


def plot_vessel(summary_path: Path) -> Path:
    with open(summary_path, newline="") as f:
        rows: list[dict[str, str]] = list(csv.DictReader(f))
    runs: list[str] = list(dict.fromkeys(row["run"] for row in rows))
    pids: list[str] = list(dict.fromkeys(row["pid"] for row in rows if row["pid"] != "speed"))
    tunings: list[str] = list(dict.fromkeys(row["tuning"] for row in rows))

    fig, axes = plt.subplots(len(pids), len(METRICS), figsize=(12, 2.4 * len(pids)), sharex=True, squeeze=False)
    for row_index, pid in enumerate(pids):
        for col_index, (metric, label) in enumerate(METRICS):
            ax = axes[row_index][col_index]
            for tuning_index, tuning in enumerate(tunings):
                points: list[tuple[int, float]] = [
                    (runs.index(row["run"]) + 1, float(row[metric]))
                    for row in rows
                    if row["pid"] == pid and row["tuning"] == tuning
                ]
                if points:
                    xs, ys = zip(*points)
                    ax.plot(xs, ys, color=COLORS[tuning_index], linewidth=2, marker="o", markersize=5, label=tuning)
            ax.set_title(f"{pid}  {label}", fontsize=10, loc="left")
            ax.set_ylim(bottom=0)
            ax.grid(True, color="#e5e5e5", linewidth=0.8)
            ax.spines[["top", "right"]].set_visible(False)
    for ax in axes[-1]:
        ax.set_xlabel("run #")
    axes[0][0].legend(fontsize=8, frameon=False)
    fig.suptitle(f"{summary_path.parent.name} {summary_path.stem.removesuffix('_summary')} progression", fontsize=13)
    fig.tight_layout()

    out_path: Path = summary_path.with_suffix(".png")
    fig.savefig(out_path, dpi=120)
    return out_path


if __name__ == "__main__":
    logs: Path = Path(__file__).resolve().parent.parent / "logs"
    vessels: list[str] = sys.argv[1:] or [p.name for p in sorted(logs.iterdir()) if p.is_dir()]
    for vessel in vessels:
        for summary_path in sorted((logs / vessel).glob("*_bench_summary.csv")):
            print(plot_vessel(summary_path))
    plt.show()
