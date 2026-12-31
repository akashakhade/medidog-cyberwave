"""Run the delivery mission for all 6 beds and save the results to a CSV file.

    python test_all_beds.py                  # all beds, 2 at a time
    python test_all_beds.py --workers 1      # one at a time, for slower computers
"""

import argparse
import csv
import re
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from deliver import Mission
from walk import Sim

BEDS = [1, 2, 3, 4, 5, 6]
MAX_TIME = 400      # stop a mission that takes longer than this (simulated seconds)
OUTPUT = Path("results/all_beds.csv")
COLUMNS = ["bed", "result", "stage_1", "stage_2", "stage_3", "stage_4", "stage_5", "total"]


def test_bed(bed):
    """Run one mission without a window and return its results as a dictionary."""
    row = {"bed": bed}

    def read_log(message):
        # Mission prints lines like "stage 1 took 33.8 s", so read the times from them
        match = re.search(r"stage (\d) took ([\d.]+) s", message)
        if match:
            row[f"stage_{match.group(1)}"] = float(match.group(2))

    sim = Sim(["dock"])
    sim.follower = None
    mission = Mission(sim, bed, read_log)
    steps = mission.run()
    while mission.result is None and sim.data.time < MAX_TIME and not sim.fallen:
        next(steps)
        sim.step()

    row["result"] = "PASS" if mission.result else "FAIL"
    row["total"] = round(sim.data.time, 1)
    return row


def main():
    parser = argparse.ArgumentParser(description="Test the delivery mission for all 6 beds")
    parser.add_argument("--workers", type=int, default=2, help="missions to run at the same time (default 2)")
    args = parser.parse_args()

    rows = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row in pool.map(test_bed, BEDS):
            print(f"BED-{row['bed']}: {row['result']} in {row['total']} s", flush=True)
            rows.append(row)

    OUTPUT.parent.mkdir(exist_ok=True)
    with open(OUTPUT, "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    passed = sum(row["result"] == "PASS" for row in rows)
    print(f"{passed} of {len(rows)} beds passed. Results saved to {OUTPUT}")
    raise SystemExit(0 if passed == len(rows) else 1)


if __name__ == "__main__":
    main()
