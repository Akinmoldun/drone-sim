import csv
import sys

def main():
    if len(sys.argv) < 2:
        print("usage: plot.py <csv>")
        return
    xs, ys = [], []
    with open(sys.argv[1]) as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append(float(row.get("x", 0)))
            ys.append(float(row.get("y", 0)))
    try:
        import matplotlib.pyplot as plt
        plt.plot(xs, ys)
        plt.xlabel("x (m)")
        plt.ylabel("y (m)")
        plt.title("Drone path")
        plt.axis("equal")
        plt.show()
    except Exception as e:
        print("matplotlib unavailable:", e)
        print("points:", len(xs))

if __name__ == "__main__":
    main()
