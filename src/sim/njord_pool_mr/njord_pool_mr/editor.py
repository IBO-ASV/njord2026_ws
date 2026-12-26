"""Offline top-down scenario editor."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.widgets import RadioButtons

from .model import COLORS, read, rotation, shape, validate


def background(path, pool):
    # campus_mapping.io_ply.write_ply binary colored format
    with open(path, "rb") as f:
        header = [f.readline().strip() for _ in range(10)]
        if header[:2] != [b"ply", b"format binary_little_endian 1.0"] or header[3:] != [
            b"property float x",
            b"property float y",
            b"property float z",
            b"property uchar red",
            b"property uchar green",
            b"property uchar blue",
            b"end_header",
        ]:
            raise ValueError("Expected campus_mapping colored.ply")
        n = int(header[2].split()[-1])
        pts = np.memmap(
            path,
            mode="r",
            offset=f.tell(),
            shape=(n,),
            dtype=[("xyz", "<f4", 3), ("rgb", "u1", 3)],
        )[:: max(1, n // 200000)]
        xy = (pts["xyz"][:, :2] - pool["origin"][:2]) @ rotation(
            np.radians(pool["yaw_deg"])
        )
        return xy, pts["rgb"] / 255.0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("pool")
    parser.add_argument("scenario", help="Editable YAML path")
    parser.add_argument("--ply", help="Colored PLY in pool parent coordinates")
    parser.add_argument("--png", help="Render and exit")
    args = parser.parse_args()
    pool = read(args.pool)
    path = Path(args.scenario)
    scene = read(path) if path.exists() else {"objects": []}
    objects = scene["objects"]
    validate(pool, scene)
    bg = background(args.ply, pool) if args.ply else None
    fig, ax = plt.subplots(figsize=(13, 7))
    fig.subplots_adjust(left=0.19)
    buttons = RadioButtons(fig.add_axes([0.02, 0.25, 0.13, 0.55]), [*COLORS, "goal"])
    handles = []

    def render(message=""):
        ax.clear()
        handles.clear()
        w, h = pool["size"]
        ax.set(
            xlim=(-1, w + 1),
            ylim=(-1, h + 1),
            aspect="equal",
            xlabel="X (m)",
            ylabel="Y (m)",
        )
        ax.set_title(
            "Pool MR   |   Click to add • Drag to move • Right click to delete • Enter to save"
        )
        ax.fill([0, w, w, 0], [0, 0, h, h], color="#d7eff9")
        if bg:
            ax.scatter(*bg[0].T, c=bg[1], s=0.2)
        for obj in objects:
            ax.fill(*shape(obj, 0).T, color=COLORS[obj["type"]])
            ax.text(*obj["xy"], obj["type"], va="bottom")
            handles.append((obj, "xy"))
            if obj["type"] == "vessel":
                ax.plot(*np.array([obj["xy"], obj["end"]]).T, "b--o")
                handles.append((obj, "end"))
        if "goal" in scene:
            ax.plot(*scene["goal"][:2], "m*", ms=16)
            handles.append((scene, "goal"))
        ax.grid(alpha=0.3)
        ax.set_xlabel(message or "X (m)")
        fig.canvas.draw_idle()

    drag = None

    def click(event):
        nonlocal drag
        if event.inaxes != ax or fig.canvas.toolbar and fig.canvas.toolbar.mode:
            return
        xy = np.round([event.xdata, event.ydata], 2)
        for obj, key in reversed(handles):
            if np.linalg.norm(xy - obj[key][:2]) < 0.45:
                if event.button == 3:
                    if key == "goal":
                        del scene[key]
                    else:
                        objects.remove(obj)
                    render()
                else:
                    drag = obj, key
                return
        if event.button != 1:
            return
        kind = buttons.value_selected
        if kind == "goal":
            scene["goal"] = [*xy.tolist(), 0]
        else:
            obj = {"type": kind, "xy": xy.tolist()}
            if kind == "vessel":
                obj.update(end=(xy + [0, 3]).tolist(), speed=0.5, size=[1.6, 0.8])
            elif kind == "dock":
                obj.update(size=[1, 5])
            objects.append(obj)
        render()

    def release(event):
        nonlocal drag
        if drag and event.inaxes == ax:
            obj, key = drag
            obj[key][:2] = [round(float(event.xdata), 2), round(float(event.ydata), 2)]
            render()
        drag = None

    def save(event):
        if event.key == "enter":
            try:
                validate(pool, scene)
                path.write_text(yaml.safe_dump(scene, sort_keys=False))
                render(f"Saved {path}")
            except (ValueError, OSError) as e:
                render(str(e))

    render()
    if args.png:
        fig.savefig(args.png)
        return
    for name, cb in [
        ("button_press_event", click),
        ("button_release_event", release),
        ("key_press_event", save),
    ]:
        fig.canvas.mpl_connect(name, cb)
    plt.show()
