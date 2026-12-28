"""Generate clean, print-style PNG (1600x900) and SVG benchmark charts
for BLOODFLIGHT host x86-64-v3 (-O3) measurements.

All values come from taskset-pinned boost-clock runs with matching
IEEE-754 checksums across Blood 0.0.25, C (clang 21.1.8), and Rust (rustc 1.96.0).
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "docs", "assets")
os.makedirs(OUT_DIR, exist_ok=True)

# Restrained print / engineering-blog palette (white paper background)
BG = "#FFFFFF"
INK = "#111827"
SUB = "#4B5563"
GRID = "#E5E7EB"
AXIS = "#9CA3AF"

COL_BASE = "#9CA3AF"
COL_V1 = "#D97777"
COL_BLOOD = "#A61C1C"
COL_C = "#2B6CB0"
COL_RUST = "#B7791F"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "axes.edgecolor": AXIS,
    "axes.linewidth": 0.8,
    "figure.facecolor": BG,
    "axes.facecolor": BG,
    "savefig.facecolor": BG,
})

fig = plt.figure(figsize=(12.8, 7.2), dpi=125)  # exactly 1600 x 900 px

# Clean left-aligned title and subtitle
fig.text(
    0.045, 0.925,
    "BLOODFLIGHT host benchmark (x86-64-v3, -O3)",
    fontsize=19, fontweight="bold", color=INK, va="center"
)
fig.text(
    0.045, 0.878,
    "Blood 0.0.25 vs C (clang 21.1.8) vs Rust (rustc 1.96.0) — identical IEEE-754 checksums",
    fontsize=11, color=SUB, va="center"
)

# Subtle hairline rule under title
ax_rule = fig.add_axes([0.045, 0.848, 0.91, 0.002])
ax_rule.axhline(0.5, color=GRID, linewidth=1.2)
ax_rule.axis("off")

# ---------------- Left panel: Full control tick ----------------
ax1 = fig.add_axes([0.205, 0.165, 0.340, 0.605])
ax1.set_title(
    "Full control tick latency (ns/op, lower is better)",
    loc="left", fontsize=11.5, fontweight="bold", color=INK, pad=14
)

tick_labels = [
    "Blood base (f64, w/ sin)",
    "Blood v1 (f64, w/ sin)",
    "Blood v2 (f64, LUT)",
    "Rust v2 (f64, LUT)",
    "C v2 (f64, LUT)",
    "Blood v2 (f32, LUT)",
    "C v2 (f32, LUT)",
    "Rust v2 (f32, LUT)",
]
tick_vals = [230.24, 109.56, 90.20, 86.25, 81.31, 82.75, 78.10, 75.53]
tick_colors = [COL_BASE, COL_V1, COL_BLOOD, COL_RUST, COL_C, COL_BLOOD, COL_C, COL_RUST]

y_pos = np.array([7.55, 6.60, 5.20, 4.30, 3.40, 2.00, 1.10, 0.20])
bars = ax1.barh(y_pos, tick_vals, height=0.60, color=tick_colors, edgecolor="none", zorder=3)

ax1.axhline(5.90, color=GRID, linestyle=":", linewidth=1.0, zorder=2)
ax1.axhline(2.70, color=AXIS, linestyle="--", linewidth=0.8, zorder=2)

ax1.text(294, 6.08, "w/ sin() in loop", color=SUB, fontsize=8.0, ha="right")
ax1.text(294, 2.86, "f64 · 64-IMU LUT", color=SUB, fontsize=8.0, ha="right")
ax1.text(294, 2.44, "f32 · 64-IMU LUT", color=SUB, fontsize=8.0, ha="right")

for bar, val in zip(bars, tick_vals):
    extra = ""
    if val == 109.56:
        extra = "  (2.10x)"
    ax1.text(
        val + 3.5, bar.get_y() + bar.get_height() / 2,
        f"{val:.2f} ns{extra}",
        va="center", ha="left",
        color=INK if val != 230.24 else SUB,
        fontsize=8.6,
        fontweight="bold" if val in (109.56, 90.20, 82.75) else "normal",
    )

ax1.set_yticks(y_pos)
ax1.set_yticklabels(tick_labels, color=INK, fontsize=9.0)
ax1.set_xlim(0, 300)
ax1.set_xlabel("ns / tick", color=SUB, fontsize=9.5, labelpad=8)
ax1.tick_params(axis="x", colors=SUB, labelsize=8.8)
ax1.tick_params(axis="y", length=0, pad=8)
ax1.xaxis.grid(True, color=GRID, linestyle="-", linewidth=0.7, zorder=0)
ax1.set_axisbelow(True)
ax1.spines["top"].set_visible(False)
ax1.spines["right"].set_visible(False)
ax1.spines["left"].set_color(AXIS)

# ---------------- Right panel: f64 math primitives ----------------
ax2 = fig.add_axes([0.620, 0.165, 0.335, 0.605])
ax2.set_title(
    "f64 math primitives (ns/op, lower is better)",
    loc="left", fontsize=11.5, fontweight="bold", color=INK, pad=14
)

prims = ["vec3_cross_norm", "mat3_mul", "quat_mul_rot_unit"]
b_vals = [5.34, 9.18, 33.36]
c_vals = [5.32, 7.60, 32.91]
r_vals = [5.33, 9.23, 33.07]

x = np.arange(len(prims))
w = 0.25
rb = ax2.bar(x - w, b_vals, w, label="Blood 0.0.25", color=COL_BLOOD, zorder=3)
rc = ax2.bar(x,     c_vals, w, label="C (clang 21)", color=COL_C, zorder=3)
rr = ax2.bar(x + w, r_vals, w, label="Rust (rustc 1.96)", color=COL_RUST, zorder=3)

for rects in (rb, rc, rr):
    for rect in rects:
        h = rect.get_height()
        lbl = f"{h:.2f}" if h < 20 else f"{h:.1f}"
        ax2.text(
            rect.get_x() + rect.get_width() / 2, h + 0.55,
            lbl, ha="center", va="bottom", color=INK, fontsize=8.1,
        )

ax2.set_xticks(x)
ax2.set_xticklabels(prims, color=INK, fontsize=8.9)
ax2.set_ylim(0, 40)
ax2.set_ylabel("ns / op", color=SUB, fontsize=9.5, labelpad=6)
ax2.tick_params(axis="y", colors=SUB, labelsize=8.8)
ax2.tick_params(axis="x", length=0, pad=8)
ax2.yaxis.grid(True, color=GRID, linestyle="-", linewidth=0.7, zorder=0)
ax2.set_axisbelow(True)
ax2.spines["top"].set_visible(False)
ax2.spines["right"].set_visible(False)

ax2.legend(
    loc="upper left", frameon=False, fontsize=8.8, labelcolor=INK,
    handlelength=1.1, handletextpad=0.5, borderaxespad=0.6
)

# Plain footnote caption
fig.text(
    0.045, 0.052,
    "Host: AMD Ryzen 3 5300U, Linux 7.3, taskset -c 0, 5-trial boost-clock median. "
    "Control tick runs complementary filter + attitude error + 3-axis PID (D-term LPF) + Quad-X mixer.",
    fontsize=8.6, color=SUB, va="center"
)
fig.text(
    0.045, 0.024,
    "Caveat: Host x86-64-v3 only — not STM32H743/Cortex-M7 WCET or PX4/ArduPilot/Betaflight firmware benchmarks. "
    "Experimental R&D, not flight-ready. Apache-2.0.",
    fontsize=8.6, color=SUB, va="center"
)

png_path = os.path.join(OUT_DIR, "benchmark_x86_64_v3.png")
svg_path = os.path.join(OUT_DIR, "benchmark_x86_64_v3.svg")
fig.savefig(png_path, dpi=125)
fig.savefig(svg_path)
print(f"Wrote {png_path} and {svg_path}")
