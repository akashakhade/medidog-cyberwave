"""Draw a chart of the stage times saved by test_all_beds.py.

    python plot_results.py      # reads results/all_beds.csv, writes docs/stage_times.png
"""

import csv

import matplotlib
matplotlib.use("Agg")       # draw straight to a file, no window needed
import matplotlib.pyplot as plt

INPUT = "results/all_beds.csv"
OUTPUT = "docs/stage_times.png"
WALKING = "#257de0"
ARM = "#f47230"
TEXT = "#191919"
GREY = "#666666"
# column in the CSV, name on the chart, colour
STAGES = [
    ("stage_1", "To counter", WALKING),
    ("stage_2", "Pick", ARM),
    ("stage_3", "To bed", WALKING),
    ("stage_4", "Place", ARM),
    ("stage_5", "Back to dock", WALKING),
]


def main():
    with open(INPUT, newline="") as file:
        rows = [row for row in csv.DictReader(file) if row["result"] == "PASS"]
    if not rows:
        raise SystemExit(f"No passed missions in {INPUT}. Run test_all_beds.py first.")

    fig, ax = plt.subplots(figsize=(9, 4.4))
    walking = total = 0
    for y, row in enumerate(rows):
        start = 0
        for column, name, colour in STAGES:
            seconds = float(row[column])
            ax.barh(y, seconds, left=start, height=0.5, color=colour, edgecolor="white", linewidth=2)
            if y == 0:      # name the stages once, above the first bar
                ax.text(start + seconds / 2, -0.42, name, ha="center", va="bottom", color=GREY, fontsize=9)
            if colour == WALKING:
                walking += seconds
            total += seconds
            start += seconds
        ax.text(start + 2, y, f"{start:.0f} s", va="center", color=TEXT, fontsize=10)

    ax.set_yticks(range(len(rows)), [f"BED-{row['bed']}" for row in rows], color=TEXT)
    ax.set_ylim(len(rows) - 0.5, -0.9)      # first bed at the top
    ax.set_xlim(0, 180)
    ax.set_xlabel("Simulated time (seconds)", color=GREY)
    ax.tick_params(length=0, labelcolor=GREY)
    ax.xaxis.grid(True, color="#e6e6e6", linewidth=1)
    ax.set_axisbelow(True)
    for side in ax.spines.values():
        side.set_visible(False)

    swatches = [plt.Rectangle((0, 0), 1, 1, color=WALKING), plt.Rectangle((0, 0), 1, 1, color=ARM)]
    ax.legend(swatches, ["Spot walking", "Arm working"], loc="lower left", bbox_to_anchor=(-0.01, 1.0),
              ncols=2, frameon=False, labelcolor=TEXT, handlelength=1, handleheight=1)
    fig.suptitle(f"Walking takes {100 * walking / total:.0f}% of the delivery mission",
                 x=0.02, ha="left", color=TEXT, fontsize=14, fontweight="bold")
    fig.tight_layout()
    fig.savefig(OUTPUT, dpi=160)
    print(f"Saved {OUTPUT}")


if __name__ == "__main__":
    main()
