"""
Visualization for guidance algorithm comparison.
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.cm as cm
from simulator import EngagementResult


COLORS = {
    "PurePursuit": "#e74c3c",
    "ProportionalNavigation": "#2ecc71",
    "AugmentedPN": "#3498db",
    "CLOS": "#f39c12",
}


def plot_engagements(results: list[EngagementResult], save_path: str | None = None) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(15, 7))
    fig.suptitle("Missile Guidance Laws Comparison", fontsize=14, fontweight="bold")

    ax = axes[0]
    ax.set_title("Engagement Geometry (2D)", fontsize=11)

    for res in results:
        color = COLORS.get(res.guidance_name, "gray")
        mh = res.missile_history
        ax.plot(mh[:, 0], mh[:, 1], "-", color=color, linewidth=1.8,
                label=f"{res.guidance_name} (miss={res.miss_distance:.1f}m)")
        ax.plot(*mh[0], "o", color=color, markersize=6)
        ax.plot(*mh[-1], "^", color=color, markersize=8)

    # Target (same for all)
    th = results[0].target_history
    ax.plot(th[:, 0], th[:, 1], "k--", linewidth=2, label="Target", alpha=0.6)
    ax.plot(*th[0], "ks", markersize=8, label="Target start")
    ax.plot(*th[-1], "kX", markersize=10, label="Target end")

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_aspect("equal")

    # --- Bar chart: miss distance ---
    ax2 = axes[1]
    ax2.set_title("Miss Distance Comparison", fontsize=11)
    names = [r.guidance_name for r in results]
    misses = [r.miss_distance for r in results]
    colors = [COLORS.get(n, "gray") for n in names]

    bars = ax2.bar(names, misses, color=colors, edgecolor="black", linewidth=0.7)
    for bar, v in zip(bars, misses):
        ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.3,
                 f"{v:.1f} m", ha="center", va="bottom", fontsize=9)

    ax2.set_ylabel("Miss Distance (m)")
    ax2.set_xticks(range(len(names)))
    ax2.set_xticklabels([n.replace("Navigation", "\nNavigation") for n in names], fontsize=9)
    ax2.axhline(10, color="r", linestyle="--", alpha=0.7, label="Lethal radius (10 m)")
    ax2.legend(fontsize=9)
    ax2.grid(True, alpha=0.3, axis="y")
    ax2.set_ylim(bottom=0)

    plt.tight_layout()
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches="tight")
        print(f"Saved: {save_path}")
    else:
        plt.show()


if __name__ == "__main__":
    from guidance import PurePursuit, ProportionalNavigation, AugmentedPN, CLOS
    from simulator import run_engagement

    TARGET_TURN = 4.0   # deg/s — maneuvering target

    laws = [
        PurePursuit(gain=250.0),
        ProportionalNavigation(N=4.0),
        AugmentedPN(N=4.0),
        CLOS(gain=4.0),
    ]

    results = []
    for law in laws:
        res = run_engagement(law, target_turn_rate=TARGET_TURN)
        t_str = f"{res.intercept_time:.2f}s" if res.intercept_time else "MISS"
        print(f"{law.name:<30} miss={res.miss_distance:6.1f}m  t={t_str}")
        results.append(res)

    plot_engagements(results, save_path="docs/guidance_comparison.png")
