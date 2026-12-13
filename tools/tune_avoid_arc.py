#!/usr/bin/env python3
"""固定入口。各版完整实现保存在 versions 下。"""
from pathlib import Path
from runpy import run_path

_source = Path(__file__).resolve().parents[1] / "versions" / "v3.2.1" / "tools" / Path(__file__).name
_exports = run_path(str(_source))
if __name__ == "__main__":
    raise SystemExit(_exports["main"]())

# 保持已有脚本对串口采集函数等的导入方式。
globals().update({k: v for k, v in _exports.items() if not k.startswith("_")})
