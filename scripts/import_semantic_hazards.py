#!/usr/bin/env python3
"""Import four literal semantic rasters without executing the source Lua."""

import argparse
import json
import re
from pathlib import Path

NAMES = {
    "red_hole": ("红方洞口", "红洞", "#e99417"),
    "blue_hole": ("蓝方洞口", "蓝洞", "#687ce7"),
    "red_front_hole": ("红方前洞", "红前洞", "#e85959"),
    "blue_front_hole": ("蓝方前洞", "蓝前洞", "#23a3bf"),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument(
        "--resolution", type=float, required=True, help="Confirmed simulation metres per pixel"
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "src/rmcs_sim/rmcs_sim/semantic_hazards.json",
    )
    args = parser.parse_args()
    source = args.source.read_text(encoding="utf8")
    width = int(re.search(r"\bwidth\s*=\s*(\d+)", source)[1])
    height = int(re.search(r"\bheight\s*=\s*(\d+)", source)[1])
    source_resolution = float(re.search(r"\bresolution\s*=\s*([0-9.]+)", source)[1])
    names = {name: int(number) for number, name in re.findall(r'\[(\d+)\]\s*=\s*"([^"]+)"', source)}
    rows = [
        list(map(int, re.findall(r"\d+", line)))
        for line in source.split("rows = {", 1)[1].splitlines()
        if line.lstrip().startswith("{")
    ]
    if (
        (width, height) != (280, 150)
        or len(rows) != height
        or any(len(row) != width for row in rows)
    ):
        raise ValueError("语义栅格必须与当前 280×150 像素地图逐格对齐")
    if args.resolution != 0.1:
        raise ValueError("当前仿真地图使用 0.1 m/格，不能直接使用源文件的 0.05")
    regions = []
    for name, (label, short_label, color) in NAMES.items():
        number = names[name]
        runs = []
        for y, row in enumerate(rows):
            start = None
            for x, value in enumerate(row + [None]):
                if value == number and start is None:
                    start = x
                elif value != number and start is not None:
                    runs.append([y, start, x - 1])
                    start = None
        if not runs:
            raise ValueError("区域没有栅格: " + name)
        regions.append(
            {"name": name, "label": label, "short_label": short_label, "color": color, "runs": runs}
        )
    result = {
        "version": 1,
        "width": width,
        "height": height,
        "resolution_m": args.resolution,
        "origin": [0.0, 0.0],
        "row_origin": "top_left",
        "source_file": args.source.name,
        "source_resolution_m": source_resolution,
        "alignment": "pixel_aligned_to_RM_SIM; source resolution explicitly overridden",
        "regions": regions,
    }
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(f"Imported {len(regions)} regions at {args.resolution} m/cell -> {args.output}")


if __name__ == "__main__":
    main()
