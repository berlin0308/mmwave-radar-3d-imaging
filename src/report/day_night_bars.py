"""Bar chart for the talk: what changes between the daytime walk and the night walk around the statue.

Three numbers about the photo and one about the radar, each as a day bar and a night bar. They are read
from the JSON files written by src.recon.camera_day_night and src.fusion.orbit_dense, and from the
accumulated radar points (src.recon.day_night). Run as: python -m src.report.day_night_bars
"""
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from ..recon.day_night import orbit_numbers

ROOT = Path(__file__).resolve().parents[2]; FIG = ROOT / "figures"
DAY, NIGHT, INK, MUTE = "#e69f00", "#0072b2", "#10223a", "#51627a"
WALKS = dict(day=("data/raw/2026-11-03.17-01-12", 30, 165, (-13.17, -9.88)), night=("data/raw/2026-11-19.17-55-35", 10, 143, (-2.76, 0.08)))


def main():
    cam = json.load(open(FIG / "camera_day_night.json")); den = json.load(open(FIG / "orbit_dense_day_night.json"))
    radar = {k: orbit_numbers(str(ROOT / tr), t0, t1, np.array(c))["within"] for k, (tr, t0, t1, c) in WALKS.items()}
    share = lambda k: den[k]["summary"]["outline_px"]["distinct"] / sum(den[k]["summary"]["outline_px"].values())
    panels = [("Photo", "brightness\n(median, 0 to 255)", {k: cam[k]["summary"]["brightness"] for k in WALKS}, "{:.0f}", 255),
              ("Photo", "statue outline that has\na color edge", {k: 100 * share(k) for k in WALKS}, "{:.0f}%", 100),
              ("Photo", "depth moved by adding\nthe photo to the fill", {k: den[k]["summary"]["photo_changes_m"]["joint bilateral"] for k in WALKS}, "{:.1f} m", 1.5),
              ("Radar", "points within 0.5 m\nof the LiDAR", {k: 100 * radar[k] for k in WALKS}, "{:.0f}%", 100)]
    plt.rcParams.update({"font.size": 20, "font.family": "DejaVu Sans"})
    fig, ax = plt.subplots(1, 4, figsize=(16, 6.4), dpi=150)
    for a, (who, what, v, fmt, top) in zip(ax, panels):
        for x, (k, col) in enumerate([("day", DAY), ("night", NIGHT)]):
            a.bar(x, v[k], width=0.62, color=col, zorder=2); a.text(x, v[k] + 0.025 * top, fmt.format(v[k]), ha="center", va="bottom", color=INK, fontsize=24, fontweight="bold")
        a.set_xticks([0, 1]); a.set_xticklabels(["day", "night"], color=INK); a.set_xlim(-0.6, 1.6); a.set_ylim(0, top * 1.12); a.set_yticks([])
        a.set_title(what, color=MUTE, fontsize=18, pad=14); a.tick_params(length=0)
        for side in ("top", "right", "left"):
            a.spines[side].set_visible(False)
        a.spines["bottom"].set_color(MUTE)
        a.text(0.5, 1.33, who, transform=a.transAxes, ha="center", va="bottom", color=INK, fontsize=24, fontweight="bold")
    fig.subplots_adjust(left=0.03, right=0.97, top=0.72, bottom=0.1, wspace=0.28)
    fig.add_artist(plt.Line2D([0.755, 0.755], [0.06, 0.94], color="#d9e2ec", lw=2))
    fig.savefig(FIG / "day_night_bars.png"); fig.savefig(FIG / "day_night_bars.pdf")
    print({w: {k: round(float(x), 2) for k, x in v.items()} for _, w, v, _, _ in panels})


if __name__ == "__main__":
    main()
