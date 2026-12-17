#!/usr/bin/env python3
"""Summarise benchmark CSVs into results/summary.md and draw the figures in docs/.

    python3 scripts/analyze.py            # after running ./build/bench and ./build/route --explored
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

RES, DOCS = "results", "docs"
os.makedirs(DOCS, exist_ok=True)
LABEL = {"distance": "shortest distance (metres)", "time": "fastest free-flow time (deciseconds)"}


def load(metric):
    df = pd.read_csv(f"{RES}/bench_{metric}.csv")
    base = df[(df.algo == "dijkstra") & (df.queue == "lazy")].set_index("query")
    return df, base


def summary_tables():
    lines = ["# Benchmark summary", "",
             "1,000 random source-target pairs (seed 42) on the Delhi road graph; one run per query",
             "after 50 warm-up queries. `settled` = nodes popped and finalised. Times are single-threaded.",
             ""]
    for metric in ("distance", "time"):
        df, base = load(metric)
        lines += [f"## Metric: {LABEL[metric]}", "",
                  "| algorithm | queue | w | mean settled | median settled | settled vs Dijkstra | "
                  "mean ms | median ms | speed-up (mean ms) | mean cost / optimal | worst cost / optimal |",
                  "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for (algo, queue, w), grp in df.groupby(["algo", "queue", "weight"], sort=False):
            g = grp.set_index("query")
            ratio = (g.settled / base.settled).mean()
            cost = g.cost / base.cost
            lines.append(
                f"| {algo} | {queue} | {w:g} | {g.settled.mean():,.0f} | {g.settled.median():,.0f} | "
                f"{ratio:.3f} | {g.ms.mean():.2f} | {g.ms.median():.2f} | "
                f"{base.ms.mean() / g.ms.mean():.2f}x | {cost.mean():.4f} | {cost.max():.4f} |")
        lazy = df[(df.algo == "dijkstra") & (df.queue == "lazy")]
        idx = df[(df.algo == "dijkstra") & (df.queue == "indexed")]
        lines += ["", f"Lazy-deletion Dijkstra pushes {lazy.pushes.mean():,.0f} entries per query on average, "
                      f"{lazy.stale_pops.mean():,.0f} of them stale; the indexed heap does "
                      f"{idx.decrease_keys.mean():,.0f} decrease-keys instead. Peak queue size: "
                      f"{lazy.max_queue.mean():,.0f} (lazy) vs {idx.max_queue.mean():,.0f} (indexed).", ""]
    with open(f"{RES}/summary.md", "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines))


def plot_settled_vs_distance():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, metric in zip(axes, ("distance", "time")):
        df, base = load(metric)
        a = df[(df.algo == "astar") & (df.queue == "lazy") & (df.weight == 1.0)].set_index("query")
        km = base.crow_m / 1000
        ax.scatter(km, base.settled / 1000, s=6, alpha=0.45, label="Dijkstra", color="#6B7280")
        ax.scatter(km, a.settled / 1000, s=6, alpha=0.55, label="A*", color="#2563EB")
        ax.set_title(f"{metric} metric")
        ax.set_xlabel("straight-line distance source to target (km)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("nodes settled (thousands)")
    axes[0].legend()
    fig.suptitle("Search effort per query, 1,000 random queries on Delhi")
    fig.tight_layout()
    fig.savefig(f"{DOCS}/settled_vs_distance.png", dpi=150)


def plot_weighted_tradeoff():
    fig, ax = plt.subplots(figsize=(6, 4.2))
    for metric, color in (("distance", "#2563EB"), ("time", "#DC2626")):
        df, base = load(metric)
        xs, ys, ws = [], [], []
        for w in sorted(df[df.algo == "astar"].weight.unique()):
            a = df[(df.algo == "astar") & (df.queue == "lazy") & (df.weight == w)].set_index("query")
            xs.append(base.ms.mean() / a.ms.mean())
            ys.append(100 * ((a.cost / base.cost).mean() - 1))
            ws.append(w)
        ax.plot(xs, ys, "o-", color=color, label=f"{metric} metric")
        for x, y, w in zip(xs, ys, ws):
            ax.annotate(f"w={w:g}", (x, y), textcoords="offset points", xytext=(4, 4), fontsize=8)
    ax.set_xscale("log")
    ax.set_xlabel("speed-up over Dijkstra (mean query time, log scale)")
    ax.set_ylabel("mean extra route cost (%)")
    ax.set_title("Weighted A*: f = g + w·h")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(f"{DOCS}/weighted_astar_tradeoff.png", dpi=150)


def plot_explored():
    import json
    fig, axes = plt.subplots(2, 2, figsize=(10, 10), sharex=True, sharey=True)
    for row, metric in enumerate(("distance", "time")):
        path = f"{RES}/explored_{metric}.csv"
        if not os.path.exists(path):
            continue
        ex = pd.read_csv(path)
        route = json.load(open(f"{RES}/route_{metric}.geojson"))["geometry"]["coordinates"]
        for col, algo in enumerate(("dijkstra", "astar")):
            ax = axes[row][col]
            pts = ex[ex.algo == algo]
            ax.scatter(pts.lon, pts.lat, s=0.3, c=pts.order, cmap="viridis", alpha=0.6)
            ax.plot([p[0] for p in route], [p[1] for p in route], color="#DC2626", lw=2)
            ax.set_title(f"{'Dijkstra' if algo == 'dijkstra' else 'A*'}, {metric}: {len(pts):,} settled")
            ax.set_aspect(1 / 0.878)  # cos(28.6 deg) so the map is not stretched
            ax.set_xticks([]), ax.set_yticks([])
    fig.suptitle("IIT Delhi to India Gate: nodes settled (colour = order) and the route (red)")
    fig.tight_layout()
    fig.savefig(f"{DOCS}/explored_iitd_to_india_gate.png", dpi=130)


if __name__ == "__main__":
    summary_tables()
    plot_settled_vs_distance()
    plot_weighted_tradeoff()
    plot_explored()
