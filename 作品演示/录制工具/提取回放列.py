#!/usr/bin/env python3
"""将三轴仿真输出中的位置、速度、加速度和参考加加速度原样交给 Qt 界面。"""
import argparse
import csv
import math
from pathlib import Path

COLUMNS = ["time_s"] + [
    name for a in "xyz" for name in (
        f"{a}_ref_mm", f"{a}_actual_mm",
        f"v{a}_ref_mm_s", f"v{a}_actual_mm_s",
        f"a{a}_ref_mm_s2", f"a{a}_actual_mm_s2", f"j{a}_ref_mm_s3")
]


def extract(source: Path, destination: Path) -> int:
    if source.resolve() == destination.resolve():
        raise ValueError("输出文件必须与原始轨迹不同")
    with source.open(encoding="utf-8", newline="") as input_file:
        data = csv.DictReader(input_file)
        missing = set(COLUMNS) - set(data.fieldnames or [])
        if missing:
            raise ValueError(f"原始轨迹缺列：{', '.join(sorted(missing))}")
        previous = -1.0
        count = 0
        with destination.open("w", encoding="utf-8", newline="") as output_file:
            out = csv.DictWriter(output_file, fieldnames=COLUMNS, lineterminator="\n")
            out.writeheader()
            for row in data:
                values = {key: row[key] for key in COLUMNS}
                if not all(math.isfinite(float(value)) for value in values.values()):
                    raise ValueError(f"输入不含完整的 S 型闭环轨迹：第 {data.line_num} 行")
                time = float(values["time_s"])
                if time < 0 or time <= previous:
                    raise ValueError(f"时间戳没有严格递增：第 {data.line_num} 行")
                out.writerow(values)  # 沿用原始字符串，不重采样、不四舍五入。
                previous = time
                count += 1
        if count == 0: raise ValueError("原始轨迹没有记录")
    return count


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path, help="原始 S 型闭环轨迹 CSV")
    cli.add_argument("destination", type=Path, help="输出：Qt 界面读取的 CSV")
    args = cli.parse_args()
    print(f"已复制 {extract(args.source, args.destination)} 个时刻，包含初始状态。")
