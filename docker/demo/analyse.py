#!/usr/bin/env python3
"""Tables, checks and the Fig. 5 style map from the outputs of mc_driver."""
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402

TYPES = ["LSL", "LSR", "RSL", "RSR"]
BLOCKS = [10 * i + j for i in range(1, 5) for j in range(1, 5)]
REC = np.dtype([("Tc", "<f8"), ("Ta", "<f8"), ("enderr", "<f4"), ("wperr", "<f4"),
                ("tc", "i1"), ("ta", "i1"), ("block", "i1"), ("roots", "i1")])
SAMPLING = {1: "radius uniform 10-1000 m", 2: "radius uniform 10-100 m", 3: "curvature uniform 0.01-0.1 1/m",
            4: "curvature uniform 0.001-0.1 1/m"}
ADDED = {12: 1, 21: 1, 34: 2, 43: 2}  # path type added to the original table of [7]


def timing(path, name):
    d = np.genfromtxt(path, delimiter=",", names=True)
    out = d["block"] != 0
    red = 100 * (1 - d["ms_class"].mean() / d["ms_all"].mean())
    red_out = 100 * (1 - d["ms_class"][out].mean() / d["ms_all"][out].mean())
    red_med = 100 * (1 - np.median(d["ms_class"]) / np.median(d["ms_all"]))
    d0 = np.hypot(d["xg"] - d["xs"], d["yg"] - d["ys"])
    print("[timing %s] n=%d mean ms: classified %.4f, all four %.4f, reduction %.1f %% (medians %.1f %%, outside 4R only %.1f %%)"
          % (name, len(d), d["ms_class"].mean(), d["ms_all"].mean(), red, red_med, red_out))
    print("  outside 4R (library) %.2f %%, start distance > 4R0 %.2f %%; root searches: outside %.3f, all cases %.3f (baseline 2)"
          % (100 * out.mean(), 100 * (d0 > 4 * d["R"]).mean(), d["roots"][out].mean(), d["roots"].mean()))
    print("  Table II: " + ", ".join("%s %.2f %%" % (t, 100 * (d["type_all"] == i).mean()) for i, t in enumerate(TYPES)))
    b = np.array([(d["block"] == k).sum() for k in BLOCKS]) * 100.0 / out.sum()
    print("  Table III (normalised): " + " ".join("a%d=%.2f" % z for z in zip(BLOCKS, b)))
    return red, red_out, d["roots"][out].mean()


def optimality(path, name):
    r = np.fromfile(path, dtype=REC)
    fin = np.isfinite(r["Ta"])
    print("[opt %s] n=%d, four-type path valid (end and waypoints <= 0.05 m) in %.4f %%" % (
        name, len(r), 100 * (fin & (r["enderr"] <= .05) & (r["wperr"] <= .05)).mean()))
    add = sum(int(((r["block"] == b) & (r["ta"] == t)).sum()) for b, t in ADDED.items())
    print("  optimum of a type added to the original table: %d (%.1f per million)" % (add, 1e6 * add / len(r)))


def figure(out):
    m = np.genfromtxt(os.path.join(out, "map.csv"), delimiter=",", names=True)
    cmap = ListedColormap(["green", "blue", "red", "orange"])
    fig, axes = plt.subplots(2, 2, figsize=(9, 8.5))
    titles = ["(a) no wind", "(b) wind 12.65 m/s", "(c) no wind", "(d) wind 12.65 m/s"]
    for k, ax in enumerate(axes.flat):
        p = m[m["panel"] == k]
        n = int(round(len(p) ** .5))
        near = (k >= 2) & (np.hypot(p["u"], p["v"]) < 280)  # start distance below 4 R0, left white as in the paper
        z = np.where(near | (p["type"] < 0), np.nan, p["type"]).reshape(n, n).T
        lim = np.pi if k < 2 else 1000
        ax.imshow(z, origin="lower", extent=[-lim, lim, -lim, lim], cmap=cmap, vmin=-.5, vmax=3.5, interpolation="nearest")
        ax.set_title(titles[k])
        ax.set_xlabel("start angle [rad]" if k < 2 else "goal x - start x [m]")
        ax.set_ylabel("goal angle [rad]" if k < 2 else "goal y - start y [m]")
    fig.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=cmap(i)) for i in range(4)], labels=TYPES, loc="lower center", ncol=4)
    fig.tight_layout(rect=[0, .04, 1, 1])
    fig.savefig(os.path.join(out, "fig5_types.png"), dpi=110)
    wind = m[m["panel"] == 1]
    print("[figure] panel (b): the library tries all four types in %.1f %% of the cells" % (100 * (wind["block"] == 0).mean()))
    print("[figure] no path or CCC outside 4R: %d cells" % ((m["type"] < 0) & (m["block"] != 0)).sum())


def main():
    out = sys.argv[1]
    demo = "--demo" in sys.argv
    res = {}
    for p in range(1, 5):
        f = os.path.join(out, "timing_P%d.csv" % p)
        if os.path.exists(f):
            res[p] = timing(f, "P%d, %s" % (p, SAMPLING[p]))
        f = os.path.join(out, "opt_P%d.bin" % p)
        if os.path.exists(f):
            optimality(f, "P%d, %s" % (p, SAMPLING[p]))
    figure(out)
    with open(os.path.join(out, "summary.txt")) as fh:
        text = fh.read()
    print(text)
    if not demo:
        return
    with open(os.path.join(out, "unit_tests.txt")) as fh:
        unit = fh.read()

    def val(line, key):
        return int(re.search(r"^%s .*?\b%s=(\d+)" % (line, key), text, re.M).group(1))
    checks = {
        "authors' unit tests": "[  PASSED  ]" in unit and "[  FAILED  ]" not in unit,
        "classified path never slower outside 4R": val("opt", "slower_out") + val("opt", "nopath_out") == 0,
        "library agrees with independent solver": all(
            int(a) >= .995 * int(n) for n, a in re.findall(r"^indep .*? n=(\d+) agree=(\d+)", text, re.M)),
        "no-wind matrix equals enumeration": val("dubins", "bad_far") == 0,
        "appendix example is LSR": "appendix type=LSR" in text,
        "time reduction outside 4R is 37.4 +- 8 points (R0 10-100 m)": abs(res[2][1] - 37.4) <= 8,
    }
    for k, v in checks.items():
        print("[demo] %-62s %s" % (k, "ok" if v else "NOT OK"))
    print("[demo] RESULT: %s" % ("PASS" if all(checks.values()) else "FAIL"))
    sys.exit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
