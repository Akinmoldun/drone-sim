import csv
import sys
from collections import defaultdict


def main():
    if len(sys.argv) < 2:
        print("usage: plot.py <csv>")
        return
    paths = defaultdict(lambda: ([], []))
    with open(sys.argv[1]) as f:
        reader = csv.DictReader(f)
        for row in reader:
            drone = row.get("drone", "0")
            xs, ys = paths[drone]
            xs.append(float(row.get("x", 0)))
            ys.append(float(row.get("y", 0)))
    try:
        import matplotlib.pyplot as plt

        for drone, (xs, ys) in sorted(paths.items()):
            plt.plot(xs, ys, label=f"drone {drone}")
        plt.xlabel("x (m)")
        plt.ylabel("y (m)")
        plt.title("Drone path")
        plt.axis("equal")
        if len(paths) > 1:
            plt.legend()
        plt.show()
    except Exception as e:
        print("matplotlib unavailable:", e)
        print("points:", sum(len(xs) for xs, _ in paths.values()))


if __name__ == "__main__":
    main()
