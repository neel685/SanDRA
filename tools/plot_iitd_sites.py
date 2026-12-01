"""
Overview of the IIT Delhi sites: raw positions, the carriageway band of
``sandra/india/iitd_sites.yaml`` and the straight road the converter
estimates, drawn in the CSV frame. Used to choose and check the bands.

Example:
    python tools/plot_iitd_sites.py --out docs/india/figures/phase1_sites_raw.png
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from sandra.config import PROJECT_ROOT
from sandra.india.iitd import SITES_FILE, CarriagewayData, ClassMap, load_sites, read_csv, rotate

DEFAULT_CLASS_MAP = os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml")


def road_outline(data: CarriagewayData) -> np.ndarray:
    """Corners of the estimated road in the CSV frame."""
    corners = np.array([[0, 0], [data.road.length, 0], [data.road.length, data.road.width],
                        [0, data.road.width], [0, 0]], dtype=float)
    corners += np.array(data.offset)  # back to the rotated frame
    x, y = rotate(corners[:, 0], corners[:, 1], -data.axis_angle)  # back to the CSV frame
    return np.column_stack([x, y])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--site", nargs="+", default=None, help="default: all sites")
    parser.add_argument("--raw-dir", default=os.path.join(PROJECT_ROOT, "data", "raw", "iitd"))
    parser.add_argument("--sites-file", default=SITES_FILE)
    parser.add_argument("--class-map", default=DEFAULT_CLASS_MAP)
    parser.add_argument("--samples", type=int, default=120000, help="points drawn per site")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    sites = load_sites(args.sites_file)
    names = args.site or list(sites)
    class_map = ClassMap.load(args.class_map)
    fig, axes = plt.subplots(len(names), 1, figsize=(13, 3.2 * len(names)), squeeze=False)
    for ax, site in zip(axes[:, 0], names):
        spec = sites[site]
        df = read_csv(os.path.join(args.raw_dir, spec["file"]))
        g = df.groupby("track_id")["x"]
        direction = np.sign(df["track_id"].map(g.last() - g.first()))
        sample = df.sample(min(len(df), args.samples), random_state=0)
        ax.scatter(sample["x"], sample["y"], s=0.2, alpha=0.25,
                   c=np.where(direction.loc[sample.index] > 0, "tab:blue", "tab:red"), rasterized=True)
        labels = []
        for carriageway, cw in spec["carriageways"].items():
            data = CarriagewayData.from_dataframe(df, site, carriageway, cw["direction"], tuple(cw["y_band"]),
                                                  class_map, road_width=cw.get("road_width"))
            for y in cw["y_band"]:
                ax.axhline(y, color="0.4", ls="--", lw=0.8)
            outline = road_outline(data)
            ax.plot(outline[:, 0], outline[:, 1], color="k", lw=1.4)
            labels.append(f"carriageway {carriageway}: {data.road.width:.2f} m x {data.road.length:.0f} m "
                          f"(nominal {cw.get('nominal')} m), edge deviation {data.straightness:.2f} m")
        ax.set_title(f"{site} ({spec['file']}): blue = +x, red = -x, dashed = band, black = estimated road; "
                     + "; ".join(labels), fontsize=8, loc="left")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    axes[-1, 0].set_xlabel("x [m] (CSV frame)")
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=90)
    print(f"written {args.out}")


if __name__ == "__main__":
    main()
