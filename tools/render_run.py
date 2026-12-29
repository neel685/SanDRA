"""
Video (MP4 or GIF, by the extension of --out) of closed-loop runs with SUMO traffic, seen from above.

Reads the ``traffic/<run_id>.jsonl`` files of ``tools/closed_loop_eval.py --traffic sumo``.
With several files the runs are shown one below the other, for example original SanDRA
and the lane-less version on the same traffic.

Example:
    python tools/render_run.py results/level3_sumo/traffic/E0_X_r0.jsonl \\
        results/level3_sumo/traffic/E5_X_r0.jsonl --out outputs/level3.mp4
"""

import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter
from matplotlib.patches import Patch, Polygon

EGO_COLOR = "#e34948"
CLASS_COLORS = {"Two-wheeler": "#2a78d6", "Auto": "#eda100", "Car": "#8a8a85", "Bus / truck": "#4a3aa7"}
GROUPS = {"M2W": "Two-wheeler", "Bicycle": "Two-wheeler", "Pedestrian": "Two-wheeler", "M3W": "Auto", "Car": "Car"}
NAMES = {"E0": "Original SanDRA (E0)", "E5": "Lane-less SanDRA (E5)"}


def load(path):
    with open(path) as handle:
        lines = [json.loads(line) for line in handle]
    return lines[0], lines[1:]


def corners(s, d, angle, length, width):
    c, si = np.cos(angle), np.sin(angle)
    half = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * [length / 2, width / 2]
    return np.array([s, d]) + half @ np.array([[c, si], [-si, c]])


def interpolate(a, b, w):
    """State w of the way from frame a to frame b (road users present in both)."""
    ego = [(1 - w) * x + w * y for x, y in zip(a["ego"], b["ego"])]
    users = {k: {q: (1 - w) * v[q] + w * b["users"][k][q] for q in ("s", "d", "angle", "v_lon")}
             for k, v in a["users"].items() if k in b["users"]}
    return ego, users, b


def draw(ax, header, state, t, view):
    ego, users, frame = state
    ax.clear()
    width = header["width"]
    ax.add_patch(plt.Rectangle((0, 0), header["length"], width, color="#efeeea", zorder=0))
    ax.plot([0, header["length"]], [0, 0], [0, header["length"]], [width, width], color="#52514e", lw=1.2)
    for oid, x in users.items():
        code, length, w = header["users"][oid]
        color = CLASS_COLORS[GROUPS.get(code, "Bus / truck")]
        ax.add_patch(Polygon(corners(x["s"], x["d"], x["angle"], length, w), facecolor=color, edgecolor="white", lw=0.6))
    ax.add_patch(Polygon(corners(*ego[:3], *header["ego"]), facecolor=EGO_COLOR, edgecolor="#0b0b0b", lw=1.0, zorder=5))
    ax.set_xlim(ego[0] - 0.4 * view, ego[0] + 0.6 * view)
    ax.set_ylim(-1.5, width + 1.5)
    ax.set_aspect("equal")
    ax.axis("off")
    action = (frame.get("executed") or "").replace("|", " + ").replace("_", " ")
    mode = "FAIL-SAFE: " if frame.get("fail_safe") else ""
    name = NAMES.get(header["run_id"][:2], header["run_id"][:2])
    ax.set_title(f"{name}   {t:.1f} s   {3.6 * ego[3]:.0f} km/h   {mode}{action}", loc="left", fontsize=9,
                 color="#0b0b0b")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("files", nargs="+")
    parser.add_argument("--out", required=True)
    parser.add_argument("--view", type=float, default=80.0, help="visible road length [m]")
    parser.add_argument("--between", type=int, default=4, help="frames per simulation step of 0.2 s")
    parser.add_argument("--slowdown", type=float, default=1.0)
    args = parser.parse_args()

    runs = [load(path) for path in args.files]
    dt, between = runs[0][0]["dt"], args.between
    n = max(len(frames) for _, frames in runs) - 1
    fig, axes = plt.subplots(len(runs), 1, figsize=(10, 1.2 + 1.6 * len(runs)), squeeze=False)
    fig.legend(handles=[Patch(color=EGO_COLOR, label="Ego vehicle")]
               + [Patch(color=c, label=k) for k, c in CLASS_COLORS.items()],
               loc="lower center", ncol=5, frameon=False, fontsize=8)
    fig.subplots_adjust(left=0.01, right=0.99, top=0.93, bottom=0.12, hspace=0.25)

    def update(k):
        i, w = divmod(k, between)
        for ax, (header, frames) in zip(axes[:, 0], runs):
            j = min(i, len(frames) - 2)  # a run that ended early keeps its last frame
            weight = w / between if j == i else 1.0
            draw(ax, header, interpolate(frames[j], frames[j + 1], weight), (j + weight) * dt, args.view)
        return []

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fps = between / dt / args.slowdown
    if args.out.endswith(".gif"):
        writer, dpi = PillowWriter(fps=fps), 90
    else:  # imageio-ffmpeg (requirements/lock.txt) brings its own ffmpeg program
        import imageio_ffmpeg

        matplotlib.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()
        writer, dpi = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]), 190
    FuncAnimation(fig, update, frames=n * between, blit=False).save(args.out, writer=writer, dpi=dpi)
    print(args.out)


if __name__ == "__main__":
    main()
