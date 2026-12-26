#!/usr/bin/env python3
"""
Generate comparison plots from results.csv for the MAC Protocol Simulation project.

Usage:
    python3 plot_results.py

Outputs PNG figures into report/figures/:
    - throughput.png
    - loss_rate.png
    - collisions.png
    - avg_delay.png
    - crane_metrics.png
"""

import csv
import os
import sys

try:
    import matplotlib.pyplot as plt
except ImportError:
    print(
        "Error: matplotlib is required to generate PNG plots.\n"
        "Install it with: pip install matplotlib\n"
        "Alternatively, fill in the pgfplots templates directly in report/main.tex.",
        file=sys.stderr,
    )
    sys.exit(1)

CSV_PATH = "results.csv"
OUT_DIR = os.path.join("report", "figures")
LEVELS = ["Low", "Medium", "High"]
PROTOCOL_ORDER = ["Slotted ALOHA", "Priority-Based TDMA", "CSMA-BEB"]
COLORS = {
    "Slotted ALOHA": "#C0392B",
    "Priority-Based TDMA": "#2471A3",
    "CSMA-BEB": "#1E8449",
}


def parse_float(val):
    if val is None or val.strip() == "" or val.strip().upper() == "N/A":
        return None
    return float(val)


def load_results(path):
    data = {}
    protocols_found = []
    with open(path, newline="", encoding="utf-8") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            proto = row["protocol"].strip()
            level = row["level"].strip()
            data[(proto, level)] = {
                "throughput_mbps": parse_float(row["throughput_mbps"]),
                "loss_pct": parse_float(row["loss_pct"]),
                "collision_slots": parse_float(row["collision_slots"]),
                "avg_delay_ms": parse_float(row["avg_delay_ms"]),
                "max_crane_delay_ms": parse_float(row["max_crane_delay_ms"]),
                "crane_late": parse_float(row["crane_late"]),
            }
            if proto not in protocols_found:
                protocols_found.append(proto)

    protocols = [p for p in PROTOCOL_ORDER if p in protocols_found]
    for p in protocols_found:
        if p not in protocols:
            protocols.append(p)
    return data, protocols


def grouped_bar(ax, data, protocols, metric, ylabel, title, fmt="{:.2f}", hline=None, hline_label=None):
    n_proto = len(protocols)
    width = 0.8 / max(n_proto, 1)
    xs = list(range(len(LEVELS)))

    for idx, proto in enumerate(protocols):
        offsets = [x - 0.4 + width * (idx + 0.5) for x in xs]
        values = []
        missing_flags = []
        for level in LEVELS:
            entry = data.get((proto, level), {})
            val = entry.get(metric)
            if val is None:
                values.append(0.0)
                missing_flags.append(True)
            else:
                values.append(val)
                missing_flags.append(False)

        bars = ax.bar(
            offsets,
            values,
            width=width,
            label=proto,
            color=COLORS.get(proto, None),
            edgecolor="white",
            linewidth=0.6,
        )
        for bar, val, missing in zip(bars, values, missing_flags):
            label = "N/A" if missing else fmt.format(val)
            ax.text(
                bar.get_x() + bar.get_width() / 2.0,
                bar.get_height(),
                label,
                ha="center",
                va="bottom",
                fontsize=7,
                rotation=0,
            )

    if hline is not None:
        ax.axhline(hline, color="#7D3C98", linestyle="--", linewidth=1.2, label=hline_label)

    ax.set_xticks(xs)
    ax.set_xticklabels(LEVELS)
    ax.set_xlabel("AGV Traffic Level")
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(axis="y", linestyle=":", alpha=0.6)
    ax.set_axisbelow(True)
    ax.legend(fontsize=8)


def save_single_plot(filename, data, protocols, metric, ylabel, title, fmt="{:.2f}", hline=None, hline_label=None):
    fig, ax = plt.subplots(figsize=(6.8, 4.2))
    grouped_bar(ax, data, protocols, metric, ylabel, title, fmt=fmt, hline=hline, hline_label=hline_label)
    fig.tight_layout()
    out_path = os.path.join(OUT_DIR, filename)
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"Saved {out_path}")


def main():
    if not os.path.exists(CSV_PATH):
        print(f"Error: {CSV_PATH} not found. Run ./sim first.", file=sys.stderr)
        sys.exit(1)

    os.makedirs(OUT_DIR, exist_ok=True)
    data, protocols = load_results(CSV_PATH)

    save_single_plot(
        "throughput.png",
        data,
        protocols,
        "throughput_mbps",
        "Throughput (Mbps)",
        "Throughput vs. Traffic Load",
        fmt="{:.3f}",
        hline=1.024,
        hline_label="Max payload (1.024 Mbps)",
    )
    save_single_plot(
        "loss_rate.png",
        data,
        protocols,
        "loss_pct",
        "Packet Loss Rate (%)",
        "Packet Loss Rate vs. Traffic Load",
        fmt="{:.1f}",
    )
    save_single_plot(
        "collisions.png",
        data,
        protocols,
        "collision_slots",
        "Collision Slots",
        "Collision Slots vs. Traffic Load",
        fmt="{:.0f}",
    )
    save_single_plot(
        "avg_delay.png",
        data,
        protocols,
        "avg_delay_ms",
        "Average Delay (ms)",
        "Average Packet Delay vs. Traffic Load",
        fmt="{:.1f}",
    )

    # Combined crane metrics figure (Max Crane Delay + Late Crane Deliveries).
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.3))
    grouped_bar(
        ax1,
        data,
        protocols,
        "max_crane_delay_ms",
        "Max Crane Delay (ms)",
        "Maximum Crane Delivery Delay",
        fmt="{:.0f}",
        hline=15.0,
        hline_label="Deadline (15 ms)",
    )
    grouped_bar(
        ax2,
        data,
        protocols,
        "crane_late",
        "Late Crane Deliveries (count)",
        "Late Crane Deliveries (delay > 15 ms)",
        fmt="{:.0f}",
    )
    fig.tight_layout()
    crane_path = os.path.join(OUT_DIR, "crane_metrics.png")
    fig.savefig(crane_path, dpi=200)
    plt.close(fig)
    print(f"Saved {crane_path}")


if __name__ == "__main__":
    main()
