"""Capture settings and non-destructive sample selection."""

import json
from pathlib import Path


def read_capture(folder):
    path = Path(folder) / "capture.json"
    if not path.exists():
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("excluded", []), list):
        raise ValueError(f"采集记录格式错误 {path}")
    if any(type(i) is not int or i < 0 for i in data.get("excluded", [])):
        raise ValueError(f"无效的排除编号 {path}")
    return data


def write_capture(folder, data):
    path = Path(folder) / "capture.json"
    temp = path.with_suffix(".tmp")
    temp.write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temp.replace(path)
