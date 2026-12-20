#!/usr/bin/env python3
"""Plot only. Reads the CSV files written by ./sim (all simulation logic is in C)."""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LOW, HIGH = 35.0, 45.0


def load(id_):
    t, th, v = [], [], []
    with open(f"out/{id_}.csv") as f:
        for r in csv.DictReader(f):
            t.append(int(r["t_min"]) / 60.0); th.append(float(r["theta"])); v.append(int(r["valve"]))
    mt, m = [], []
    with open(f"out/{id_}_samples.csv") as f:
        for r in csv.DictReader(f):
            mt.append(int(r["t_min"]) / 60.0); m.append(float(r["meas"]))
    return t, th, v, mt, m


def panel(ax, id_, title, ymax=56, note=None):
    t, th, v, mt, m = load(id_)
    ax.plot(t, th, color="#1b6ca8", lw=1.4, label="soil moisture (model)")
    ax.scatter(mt, m, s=6, color="#555", label="sample", zorder=3)
    ax.axhline(LOW, color="#c0392b", ls="--", lw=0.9)
    ax.axhline(HIGH, color="#27864a", ls="--", lw=0.9)
    for i, x in enumerate(v):
        if x:
            ax.axvspan(t[i], t[i] + 1 / 60.0, color="#2e9bd6", alpha=0.35, lw=0)
    ax.set_ylim(10, ymax)
    ax.set_ylabel("moisture (%)")
    ax.set_title(title, fontsize=10, loc="left")
    ax.grid(alpha=0.25)
    if note:
        ax.text(0.99, 0.05, note, transform=ax.transAxes, ha="right", fontsize=8, color="#1b6ca8")


fig, axs = plt.subplots(3, 1, figsize=(8.2, 8.0), sharex=True)
panel(axs[0], "A", "A. Nominal, 48 h (simulated)")
panel(axs[1], "E0", "E0. Stuck probe reading 20 %, plausibility check off (simulated)", 105)
panel(axs[2], "E", "E. Same stuck probe, check on: one capped cycle, then fault latched (simulated)", 70)
axs[2].set_xlabel("time (hours)")
axs[0].legend(loc="lower right", fontsize=8, frameon=False)
axs[2].text(0.99, 0.05, "blue shading = valve open", transform=axs[2].transAxes,
            ha="right", fontsize=8, color="#1b6ca8")
fig.tight_layout()
fig.savefig("out/fig_stuck_probe.png", dpi=200)

fig, axs = plt.subplots(2, 1, figsize=(8.2, 5.6), sharex=True)
panel(axs[0], "F", "F. Gateway outage starts 1 min after the valve opens (simulated)")
panel(axs[1], "G", "G. Gateway outage hours 14-26 while the valve is closed (simulated)")
axs[1].axvspan(14, 26, color="#e67e22", alpha=0.15, lw=0)
axs[1].set_xlabel("time (hours)")
fig.tight_layout()
fig.savefig("out/fig_link_loss.png", dpi=200)
print("wrote out/fig_stuck_probe.png, out/fig_link_loss.png")
