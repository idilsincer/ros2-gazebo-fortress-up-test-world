#!/usr/bin/env python3
"""Print per-run and grouped metrics from the benchmark JSON files."""

from collections import defaultdict
import json
from pathlib import Path
import sys


def metric(value, digits=3):
    return "—" if value is None else f"{value:.{digits}f}"


def stats(rows, key):
    values = [row[key] for row in rows if row.get(key) is not None]
    return metric(sum(values) / len(values) if values else None)


def main():
    directory = Path(sys.argv[1]).expanduser() if len(sys.argv) > 1 else Path.home() / "up_week3_runs"
    rows = []
    for path in sorted(directory.rglob("*.json")):
        with path.open() as stream:
            row = json.load(stream)
        if "mission_success" in row:
            rows.append(row)
    if not rows:
        raise SystemExit(f"Koşu sonucu bulunamadı: {directory}")

    print("| Lab. | Işık | Başlangıç (x, y, yaw) | Başarı | Süre (s) | Temas | Yol (m) | RMSE EKF (m) | RMSE ham (m) | Son konum (m) | Son yaw (rad) | Hedef (m) | Merkez |")
    print("|" + "---|" * 13)
    groups = defaultdict(list)
    for row in rows:
        groups[row["maze"], row["lighting"]].append(row)
        final, target = row["final"], row["target"]
        fields = [
            row["maze"].upper(), row["lighting"],
            ", ".join(metric(v, 1) for v in row["start_pose"]),
            "Evet" if row["mission_success"] else "Hayır",
            metric(row["completion_time_s"], 1), str(row["collisions"]),
            metric(row["travelled_path_m"], 1),
            metric(row.get("rmse_position_filtered_m")),
            metric(row.get("rmse_position_raw_m")),
            metric(final.get("position_error")), metric(final.get("yaw_error")),
            metric(target.get("target_distance"), 2),
            metric(target.get("target_centre_error_normalized")),
        ]
        print("| " + " | ".join(fields) + " |")

    print("\n| Grup | Başarı | Temas | Ortalama EKF RMSE (m) | Ortalama ham RMSE (m) | Son hata < %3 |")
    print("|" + "---|" * 6)
    groups["Toplam", ""] = rows
    for (maze, lighting), group in groups.items():
        count = len(group)
        success = sum(run["mission_success"] for run in group)
        contact = sum(run["collisions"] for run in group)
        within = sum(run["final_error_within_3pct"] for run in group)
        label = f"{maze.upper()} / {lighting}" if lighting else maze
        filtered = stats(group, "rmse_position_filtered_m")
        raw = stats(group, "rmse_position_raw_m")
        print(f"| {label} | {success}/{count} (%{100 * success / count:.0f}) | "
              f"{contact} | {filtered} | {raw} | {within}/{count} |")


if __name__ == "__main__":
    main()
