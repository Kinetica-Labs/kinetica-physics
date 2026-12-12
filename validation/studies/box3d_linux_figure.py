"""Рисунок перекрёстного опыта из сохранённых средних целочисленных счётчиков."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def draw(data, output):
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.65), sharey=True)
    fig.subplots_adjust(left=.09, right=.99, top=.80, bottom=.24, wspace=.12)
    colors = ("#006b65", "#aa502c")
    for ax, (scene, values) in zip(axes, data.items()):
        p = values["patches"]
        for x, k, b in ((0, "natural_k", "natural_b"), (1, "k_on_k", "b_on_k"), (2, "k_on_b", "b_on_b")):
            bars = ax.bar([x-.18, x+.18], [p[k], p[b]], width=.34, color=colors, zorder=3)
            ax.bar_label(bars, labels=[f"{p[k]:.0f}", f"{p[b]:.0f}"], padding=3, fontsize=8)
        ax.set(ylim=(0, 950), xticks=[0, 1, 2],
               xticklabels=["Свой ход", "Одна лента K", "Одна лента B"], title=scene)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#d7dcde", linewidth=.6)
        ax.tick_params(axis="both", labelsize=9, length=0)
    axes[0].set_ylabel("Положительные площадки / кадр")
    fig.legend(bars, ("Kinetica", "Box3D"), loc="lower center", ncol=2, frameon=False)
    fig.savefig(output, dpi=160, bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("data", type=Path)
    cli.add_argument("figure", type=Path)
    args = cli.parse_args()
    draw(json.loads(args.data.read_text()), args.figure)
