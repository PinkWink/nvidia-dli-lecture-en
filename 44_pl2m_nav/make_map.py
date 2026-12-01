"""Lesson 44: Makes the booth map for Nav2. Draws the border of the booth as walls on the original map.

    python3 44_pl2m_nav/make_map.py            # work/booth/booth_map.pgm · booth_map.yaml

The original map: made by the original directly from its own MuJoCo scene (it says it stands in for a finished SLAM map). It has walls · furniture · pillars and no people.
What is added: the border of the booth (9 × 6 m). The sides without walls open onto the aisle. Walls block them so that Nav2 does not plan paths out into the aisle.
"""
import os

import numpy as np
from PIL import Image

from booth import AREA, MAP, SOURCE_MAP


def read_yaml(path):
    """Read only the needed values from the map settings file."""
    values = dict(line.split(":", 1) for line in open(path).read().splitlines() if ":" in line)
    origin = [float(v) for v in values["origin"].strip(" []").split(",")]
    return values["image"].strip(), float(values["resolution"]), origin


if __name__ == "__main__":
    if not os.path.isfile(SOURCE_MAP):
        raise SystemExit(f"The original map is missing: {SOURCE_MAP}\nDo the setup of Lesson 37 first:  bash ~/nvidia-dli-lecture/37_pl2m_import/prepare_pl2m.sh")
    image_name, resolution, origin = read_yaml(SOURCE_MAP)
    grid = np.array(Image.open(os.path.join(os.path.dirname(SOURCE_MAP), image_name)))      # 0 = occupied, 254 = free. The first row is the largest y
    height, width = grid.shape
    before = int((grid == 0).sum())

    def cell(x, y):
        """Booth coordinates (x, y) → (row, column) of the image."""
        return height - 1 - int((y - origin[1]) / resolution), int((x - origin[0]) / resolution)

    x0, y0, x1, y1 = AREA
    top, left = cell(x0, y1 + resolution)          # draw on the cells just outside the border: nothing inside the booth is erased
    bottom, right = cell(x1 + resolution, y0 - resolution)
    grid[top, left:right + 1] = 0
    grid[bottom, left:right + 1] = 0
    grid[top:bottom + 1, left] = 0
    grid[top:bottom + 1, right] = 0
    os.makedirs(os.path.dirname(MAP), exist_ok=True)
    Image.fromarray(grid).save(MAP.replace(".yaml", ".pgm"))
    with open(MAP, "w") as file:
        file.write(f"image: {os.path.basename(MAP).replace('.yaml', '.pgm')}\nmode: trinary\nresolution: {resolution}\n"
                   f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    print(f"Original map: {width} × {height} cells, {resolution * 100:g} cm per cell, {before} occupied cells")
    print(f"Drew the border of the booth: {int((grid == 0).sum())} occupied cells (+{int((grid == 0).sum()) - before})")
    print(f"Saved: {MAP}")
