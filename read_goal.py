"""Read goal.jpg (a 3x3 grid of colored squares) and work out how to rebuild it with marbles.

Orientation: the TOP of the image is the BACK of the drawing and the BOTTOM is the FRONT
(as if you're standing at the front looking down at it). Left/right match the image.

Build order: one column at a time, left to right. In each column, go back -> middle -> front.

Usage:
    python read_goal.py               # reads goal.jpg, prints everything, writes goal.json (next to this script)
    from read_goal import read_goal   # grid, build_order, counts = read_goal("goal.jpg")
"""
import json
import os
import sys
from collections import Counter

import cv2
import numpy as np

COL_NAMES = ["left", "middle", "right"]
ROW_NAMES = ["back", "middle", "front"]      # image top -> bottom


def classify(bgr):
    """Name a BGR color. Uses HSV so different shades of the same color still match."""
    h, s, v = cv2.cvtColor(np.uint8([[bgr]]), cv2.COLOR_BGR2HSV)[0, 0]   # OpenCV hue is 0-179
    if v < 60:
        return "black"
    if s < 40:
        return "white" if v > 180 else "gray"
    if h < 10 or h >= 165:
        return "red"
    if h < 25:
        return "orange"
    if h < 35:
        return "yellow"
    if h < 85:
        return "green"
    if h < 130:
        return "blue"
    return "purple"


def find_grid(img):
    """Bounding box (x0, y0, x1, y1) of the grid: everything that isn't the white background."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ys, xs = np.where(gray < 230)
    if len(xs) == 0:
        raise ValueError("no grid found (the image is all white)")
    return xs.min(), ys.min(), xs.max() + 1, ys.max() + 1


def read_goal(path="goal.jpg"):
    img = cv2.imread(path)
    if img is None:
        raise FileNotFoundError(path)
    x0, y0, x1, y1 = find_grid(img)
    cw, ch = (x1 - x0) / 3, (y1 - y0) / 3

    grid = [[None] * 3 for _ in range(3)]    # grid[row][col], row 0 = back
    for r in range(3):
        for c in range(3):
            # sample the middle half of the cell so the black grid lines are ignored
            cx0, cy0 = int(x0 + (c + 0.25) * cw), int(y0 + (r + 0.25) * ch)
            cx1, cy1 = int(x0 + (c + 0.75) * cw), int(y0 + (r + 0.75) * ch)
            patch = img[cy0:cy1, cx0:cx1].reshape(-1, 3)
            grid[r][c] = classify(np.median(patch, axis=0).astype(np.uint8))

    build_order = []
    for c in range(3):                        # left -> right
        for r in range(3):                    # back -> front
            build_order.append({
                "step": len(build_order) + 1,
                "color": grid[r][c],
                "col": c, "row": r,           # 0-2 indices
                "where": f"{ROW_NAMES[r]} {COL_NAMES[c]}",
                "offset": (c - 1, r - 1),     # cells from center: x right+, y toward front+
            })

    counts = dict(Counter(color for row in grid for color in row))
    return grid, build_order, counts


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "goal.jpg"
    grid, build_order, counts = read_goal(path)

    print("Grid (top = back, bottom = front):")
    for r, row in enumerate(grid):
        print(f"  {ROW_NAMES[r]:>6}: " + "  ".join(f"{c:<6}" for c in row))
    print("\nBuild order:")
    for s in build_order:
        print(f"  {s['step']}. {s['where']:<14} {s['color']}")
    print("\nCounts:")
    for color, n in sorted(counts.items(), key=lambda kv: -kv[1]):
        print(f"  {color}: {n}")

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "goal.json")
    with open(out, "w") as f:
        # goal_grid[row][col], row 0 = back: the same format as GOAL_GRID in Camera.py
        json.dump({"goal_grid": grid, "build_order": build_order, "counts": counts}, f, indent=2)
    print("\nSaved", out)


if __name__ == "__main__":
    main()
