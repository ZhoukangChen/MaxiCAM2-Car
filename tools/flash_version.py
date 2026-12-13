#!/usr/bin/env python3
"""一键选择并烧录任意已归档版本的 NUCLEO 固件（支持 versions/v* 与 v2.0/v3.0 归档）。"""

import argparse
import hashlib
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STLINK_SN = "066EFF574955897167133519"
DEFAULT_CLI = (
    Path.home()
    / "Library/Application Support/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI"
)


def version_sort_key(name: str):
    """按数字段自然排序版本号，例如 v3.6.2 < v3.6.10。"""
    nums = [int(x) for x in re.findall(r"\d+", name)]
    return (nums, name)


def discover_versions() -> dict[str, Path]:
    """扫描所有可烧录版本及其固件源码目录。"""
    found: dict[str, Path] = {}

    # 兼容早期独立归档的 v2.0 / v3.0
    for tag, rel in [
        ("v2.0", "firmware/line_follow_v2_0"),
        ("v3.0", "firmware/line_follow_v3_0"),
    ]:
        p = ROOT / rel
        if p.is_dir():
            found[tag] = p

    # 扫描 versions/v*
    versions_dir = ROOT / "versions"
    if versions_dir.is_dir():
        for d in versions_dir.iterdir():
            if not d.is_dir() or not d.name.startswith("v"):
                continue
            fw_dir = d / "firmware" / "line_follow_v1"
            if fw_dir.is_dir():
                found[d.name] = fw_dir

    return dict(sorted(found.items(), key=lambda kv: version_sort_key(kv[0])))


def find_bin(fw_dir: Path) -> Path | None:
    """查找固件目录下已编译的 .bin 文件（优先取最新修改的）。"""
    build_dir = fw_dir / "build"
    if not build_dir.is_dir():
        return None
    bins = sorted(build_dir.glob("*.bin"), key=lambda p: p.stat().st_mtime, reverse=True)
    return bins[0] if bins else None


def normalize_version_input(raw: str, versions: dict[str, Path]) -> str | None:
    """支持输入 v3.6.9、3.6.9 或序号。"""
    s = raw.strip()
    if not s:
        return None
    keys = list(versions.keys())
    if s.isdigit():
        idx = int(s) - 1
        if 0 <= idx < len(keys):
            return keys[idx]
    if s in versions:
        return s
    if not s.startswith("v") and ("v" + s) in versions:
        return "v" + s
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version", nargs="?", help="版本号（如 v3.6.9 或 3.6.9）")
    parser.add_argument("--list", action="store_true", help="仅列出所有可烧录版本")
    parser.add_argument("--rebuild", action="store_true", help="强制重新编译后再烧录")
    parser.add_argument("--dry-run", action="store_true", help="仅校验固件，不访问设备")
    args = parser.parse_args()

    versions = discover_versions()
    if not versions:
        raise SystemExit("未找到任何可烧录版本目录。")

    if args.list:
        print("可烧录版本列表：")
        for i, (ver, fw_dir) in enumerate(versions.items(), 1):
            b = find_bin(fw_dir)
            status = f"已编译 ({b.name}, {b.stat().st_size} B)" if b else "未编译（烧录时自动编译）"
            print(f"  {i:2d}. {ver:<10s}  {status}")
        return 0

    selected: str | None = None
    if args.version:
        selected = normalize_version_input(args.version, versions)
        if not selected:
            raise SystemExit(f"找不到版本 {args.version!r}，请用 --list 查看可用版本。")
    else:
        print("可烧录版本列表：")
        for i, (ver, fw_dir) in enumerate(versions.items(), 1):
            b = find_bin(fw_dir)
            status = f"已编译 ({b.stat().st_size} B)" if b else "未编译"
            print(f"  {i:2d}. {ver:<10s}  {status}")
        raw = input("\n请输入版本号（如 3.6.9）或序号（Ctrl+C 取消）> ")
        selected = normalize_version_input(raw, versions)
        if not selected:
            raise SystemExit(f"无效输入：{raw!r}")

    fw_dir = versions[selected]
    bin_path = find_bin(fw_dir)

    if args.rebuild or bin_path is None:
        build_sh = fw_dir / "build.sh"
        if not build_sh.is_file():
            raise SystemExit(f"{selected} 缺少 .bin 且找不到 build.sh：{fw_dir}")
        print(f"正在编译 {selected} ...")
        subprocess.run(["sh", str(build_sh)], check=True)
        bin_path = find_bin(fw_dir)
        if bin_path is None:
            raise SystemExit(f"编译完成但未找到 .bin：{fw_dir / 'build'}")

    data = bin_path.read_bytes()
    if not (0 < len(data) <= 65536):
        raise SystemExit(f"固件长度异常：{len(data)} B")
    sha256 = hashlib.sha256(data).hexdigest()

    print(f"\n目标版本：{selected}")
    print(f"固件文件：{bin_path}")
    print(f"文件大小：{len(data)} B")
    print(f"SHA-256 ：{sha256}")

    if args.dry_run:
        print("dry-run 完成，未访问设备。")
        return 0

    cli = shutil.which("STM32_Programmer_CLI") or str(DEFAULT_CLI)
    if not Path(cli).is_file():
        raise SystemExit(f"找不到 STM32_Programmer_CLI：{cli}")

    # 默认只需按回车启动；输入任意非空字符取消
    confirm = input("\n确认 AT8236 驱动板已关闭、不按 B1，回车开始烧录（Ctrl+C 取消）> ")
    if confirm.strip():
        raise SystemExit("已取消烧录。")

    # STM32_Programmer_CLI 不支持命令行中的中文路径，统一经 /tmp 纯英文路径中转
    with tempfile.TemporaryDirectory(prefix="stm32_flash_ver_", dir="/tmp") as stage_dir:
        tmp_bin = Path(stage_dir) / "firmware.bin"
        shutil.copyfile(bin_path, tmp_bin)
        cmd = [
            cli,
            "-c",
            "port=SWD",
            f"sn={STLINK_SN}",
            "-w",
            str(tmp_bin),
            "0x08000000",
            "-v",
            "-rst",
        ]
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        log = proc.stdout.decode(errors="replace")

    if (
        proc.returncode != 0
        or "Download verified successfully" not in log
        or "reset is performed" not in log
    ):
        print(log)
        raise SystemExit("烧录或校验失败，请保持驱动板关闭并检查连接！")

    print(f"\n{selected} 烧录、校验并软件复位成功！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
