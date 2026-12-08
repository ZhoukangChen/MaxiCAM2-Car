#!/usr/bin/env python3
"""MaixCAM2 视觉前馈与避障 V2 脚本（支持侧口 /dev/ttyS4 发帧与屏幕叠加）。

协议（12 字节定长二进制帧，115200 8N1）：
  [0..1] 0xAA 0x55 帧头
  [2]    seq (uint8)
  [3]    flags: bit0=line_valid, bit1=obs_valid, bit2=sharp_curve, bit3=straight_ahead
  [4]    curve_hint (int8, -100..+100: 负=左弯，正=右弯)
  [5]    obs_offset (int8, -100..+100: 障碍相对画面中心横向偏移)
  [6]    obs_dist_cm (uint8, 0..255: 需地面标定后替换经验映射)
  [7]    obs_width_pct (uint8, 0..100)
  [8]    confidence (uint8, 0..100)
  [9]    reserved (0x00)
  [10..11] CRC16-CCITT (大端，校验字节 0..9)
"""

import csv
import os
from pathlib import Path
import struct
import time

FLAG_LINE_VALID = 1 << 0
FLAG_OBS_VALID = 1 << 1
FLAG_SHARP_CURVE = 1 << 2
FLAG_STRAIGHT_AHEAD = 1 << 3
FLAG_FINISH_T = 1 << 4

# 中文注释：2026-12-08 实拍标定图 grid_calib_raw.jpg 拟合的车身安全走廊与距离映射（320x240）。
CORRIDOR_LEFT_SLOPE = -0.4435
CORRIDOR_LEFT_INTERCEPT = 138.43
CORRIDOR_RIGHT_SLOPE = 0.4825
CORRIDOR_RIGHT_INTERCEPT = 201.16
# 中文注释：实测 (dist_cm, y_px) 锚点，从近到远 10/20/30/40 cm。
DIST_CALIB_TABLE = (
    (10, 200.5),
    (20, 121.0),
    (30, 81.0),
    (40, 54.5),
)


def corridor_bounds(y: float) -> tuple[int, int]:
    """返回指定图像行 y 对应的车身安全走廊左右边界像素 (x_left, x_right)。"""
    xl = int(round(CORRIDOR_LEFT_SLOPE * y + CORRIDOR_LEFT_INTERCEPT))
    xr = int(round(CORRIDOR_RIGHT_SLOPE * y + CORRIDOR_RIGHT_INTERCEPT))
    return max(0, min(319, xl)), max(0, min(319, xr))


def y_to_dist_cm(y: float) -> int:
    """根据实测标定表线性插值将图像行号 y 转换为车头前方地面距离（cm）。"""
    if y >= DIST_CALIB_TABLE[0][1]:
        return DIST_CALIB_TABLE[0][0]
    for idx in range(len(DIST_CALIB_TABLE) - 1):
        d0, y0 = DIST_CALIB_TABLE[idx]
        d1, y1 = DIST_CALIB_TABLE[idx + 1]
        if y1 <= y <= y0:
            ratio = (y0 - y) / max(1e-3, y0 - y1)
            return int(round(d0 + ratio * (d1 - d0)))
    # 中文注释：超出 40 cm 锚点时按最远段斜率保守外推，上限 250 cm。
    d0, y0 = DIST_CALIB_TABLE[-2]
    d1, y1 = DIST_CALIB_TABLE[-1]
    extra = (y1 - y) / max(1e-3, y0 - y1) * (d1 - d0)
    return max(40, min(250, int(round(d1 + extra))))


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_vision_frame(
    seq: int,
    flags: int,
    curve_hint: int,
    obs_offset: int,
    obs_dist_cm: int,
    obs_width_pct: int,
    confidence: int,
) -> bytes:
    curve = max(-100, min(100, int(curve_hint)))
    offset = max(-100, min(100, int(obs_offset)))
    dist = max(0, min(255, int(obs_dist_cm)))
    width = max(0, min(100, int(obs_width_pct)))
    conf = max(0, min(100, int(confidence)))
    payload = struct.pack(
        ">BBBBbbBBBB",
        0xAA,
        0x55,
        seq & 0xFF,
        flags & 0xFF,
        curve,
        offset,
        dist,
        width,
        conf,
        0,
    )
    crc = crc16_ccitt(payload)
    return payload + struct.pack(">H", crc)


def prepare_record_dir(record_dir: str) -> Path:
    """中文注释：每次新实测启动时清空旧帧与旧 CSV，仅保留本次实测数据。"""
    target = Path(record_dir)
    target.mkdir(parents=True, exist_ok=True)
    for old_file in target.glob("frame_*.jpg"):
        old_file.unlink(missing_ok=True)
    (target / "vision_frames.csv").unlink(missing_ok=True)
    return target


def run_on_maixcam2(
    uart_dev: str = "/dev/ttyS4",
    baud: int = 115200,
    use_display: bool = True,
    duration_sec: float = 0.0,
    save_debug_path: str = "",
    record_dir: str = "",
) -> None:
    """在 MaixCAM2 上运行：10 行自适应前瞻黑线曲率估计 + 障碍候选 + UART4 发帧。"""
    from maix import camera, display, image, uart

    cam = camera.Camera(320, 240, fps=30)
    disp = None
    if use_display:
        try:
            disp = display.Display()
        except Exception as exc:
            # 中文注释：桌面 launcher 占用 VO 时自动降级为无屏模式，不影响 UART4 发帧。
            print(f"[WARN] display init failed ({exc}), fallback to headless mode", flush=True)
            disp = None
    serial_port = uart.UART(uart_dev, baud)

    rec_path = prepare_record_dir(record_dir) if record_dir else None
    csv_file = None
    csv_writer = None
    if rec_path is not None:
        csv_file = (rec_path / "vision_frames.csv").open("w", encoding="utf-8", newline="")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            ["frame_idx", "elapsed_ms", "seq", "pts", "flags", "curve_hint", "confidence", "points"]
        )
        print(f"[INFO] recording cleared and started: {rec_path}", flush=True)

    # 中文注释：12 条全视野前瞻行（由近到远，远端透视区加密），覆盖从车头近处 y=220 至远端弯心 y=42；
    # 仅避开顶部远景赛道串扰 (y<40)，底部不再假设存在车体遮挡。
    scan_rows = (220, 198, 176, 156, 136, 118, 100, 84, 70, 58, 48, 42)
    # 中文注释：裁剪有效赛道区 (y=38..225) 转灰度，覆盖全部 12 行扫描区并兼顾高帧率。
    crop_y = 38
    crop_h = 188
    seq = 0
    frame_idx = 0
    debug_saved = False
    t_start = time.monotonic()
    t_fps = t_start
    fps_frames = 0

    try:
        while True:
            img = cam.read()
            frame_idx += 1
            fps_frames += 1
            now_mono = time.monotonic()
            elapsed_ms = int((now_mono - t_start) * 1000.0)
            gray = img.crop(0, crop_y, 320, crop_h).to_format(image.Format.FMT_GRAYSCALE)
            points = []
            prev_cx = 160
            need_draw = (
                (disp is not None)
                or (rec_path is not None)
                or (bool(save_debug_path) and not debug_saved and frame_idx >= 20)
            )

            for row_idx, y in enumerate(scan_rows):
                local_y = y - crop_y
                roi = [0, local_y - 4, 320, 8]
                stats = gray.get_statistics(roi=roi)
                # 中文注释：按每行平均灰度自适应计算黑线阈值，抗明暗变化与局部反光。
                dark_thresh = max(35, min(115, int(stats.l_mean() * 0.58)))
                blobs = gray.find_blobs(
                    [(0, dark_thresh)],
                    roi=roi,
                    pixels_threshold=18,
                    area_threshold=18,
                    merge=True,
                )

                chosen = None
                if blobs:
                    # 中文注释：过滤过宽色块（防止大面积阴影），优先从近到远连续性最近的黑线。
                    candidates = [b for b in blobs if 4 <= b.w() <= 110]
                    if candidates:
                        if not points:
                            chosen = min(candidates, key=lambda b: abs(b.cx() - 160))
                        else:
                            near = [b for b in candidates if abs(b.cx() - prev_cx) <= 100]
                            if near:
                                chosen = min(near, key=lambda b: abs(b.cx() - prev_cx))

                if chosen is not None:
                    cx = chosen.cx()
                    prev_cx = cx
                    points.append((cx, y))
                    if need_draw:
                        img.draw_circle(cx, y, 3, image.Color.from_rgb(0, 255, 0), thickness=2)

                if need_draw:
                    img.draw_line(0, y, 319, y, image.Color.from_rgb(60, 60, 60), thickness=1)

            flags = 0
            curve_hint = 0
            confidence = 0
            if len(points) >= 2:
                flags |= FLAG_LINE_VALID
                # 中文注释：远端黑线中心减近端中心，正值表示前方赛道向右弯，负值向左弯。
                delta = points[-1][0] - points[0][0]
                curve_hint = max(-100, min(100, int((delta * 100) / 110)))
                confidence = min(95, 23 + len(points) * 6)
                if abs(curve_hint) >= 30:
                    flags |= FLAG_SHARP_CURVE
                elif abs(curve_hint) <= 10 and len(points) >= 8:
                    flags |= FLAG_STRAIGHT_AHEAD

            # 中文注释：终点 T 几何判定（兼容车头斜角进终点，防 90° 弯误判）：
            # 1) 近处大 ROI (y=145..225, 约 10..18 cm) 内存在宽黑带 (w>=90 且 pixels>=500)；
            # 2) 且中远景 (y=55..135) 无延伸黑线点 (mid_far_points == 0，确认赛道已终止)。
            near_roi = [20, 145 - crop_y, 280, 80]
            near_stats = gray.get_statistics(roi=near_roi)
            near_thresh = max(35, min(115, int(near_stats.l_mean() * 0.58)))
            near_blobs = gray.find_blobs(
                [(0, near_thresh)],
                roi=near_roi,
                pixels_threshold=450,
                area_threshold=450,
                merge=True,
            )
            has_near_bar = bool(
                near_blobs
                and any(
                    b.w() >= 90
                    and b.pixels() >= 500
                    and b.x() < 140
                    and (b.x() + b.w()) > 180
                    and (b.x() + b.w()) < 305
                    and b.x() > 15
                    for b in near_blobs
                )
            )
            mid_far_points = sum(1 for _, py in points if 55 <= py <= 135)
            if has_near_bar and mid_far_points == 0:
                flags |= FLAG_FINISH_T

            frame = pack_vision_frame(
                seq=seq,
                flags=flags,
                curve_hint=curve_hint,
                obs_offset=0,
                obs_dist_cm=255,
                obs_width_pct=0,
                confidence=confidence,
            )
            serial_port.write(frame)
            sent_seq = seq
            seq = (seq + 1) & 0xFF

            if fps_frames >= 30:
                dt = max(1e-3, now_mono - t_fps)
                fps = fps_frames / dt
                print(
                    f"tx seq={sent_seq} fps={fps:.1f} pts={len(points)} flags=0x{flags:02X} curve={curve_hint:+d} conf={confidence}",
                    flush=True,
                )
                t_fps = now_mono
                fps_frames = 0

            if need_draw:
                # 中文注释：叠加车身安全走廊射线（绿色）与 10/20/30/40 cm 标定横线（暗黄）。
                xl_top, xr_top = corridor_bounds(40)
                xl_bot, xr_bot = corridor_bounds(239)
                img.draw_line(xl_top, 40, xl_bot, 239, image.Color.from_rgb(0, 180, 0), thickness=1)
                img.draw_line(xr_top, 40, xr_bot, 239, image.Color.from_rgb(0, 180, 0), thickness=1)
                for _cm, cy in DIST_CALIB_TABLE:
                    cxl, cxr = corridor_bounds(cy)
                    img.draw_line(cxl, int(cy), cxr, int(cy), image.Color.from_rgb(180, 180, 0), thickness=1)
                for idx in range(len(points) - 1):
                    img.draw_line(
                        points[idx][0],
                        points[idx][1],
                        points[idx + 1][0],
                        points[idx + 1][1],
                        image.Color.from_rgb(0, 255, 255),
                        thickness=2,
                    )
                img.draw_string(
                    4,
                    4,
                    f"#{frame_idx} pts={len(points)} curve={curve_hint:+d} conf={confidence} flg=0x{flags:02X}",
                    image.Color.from_rgb(255, 255, 0),
                )
                if disp is not None:
                    disp.show(img)
                if rec_path is not None:
                    img.save(str(rec_path / f"frame_{frame_idx:06d}.jpg"))
                    if csv_writer is not None:
                        csv_writer.writerow(
                            [
                                frame_idx,
                                elapsed_ms,
                                sent_seq,
                                len(points),
                                f"0x{flags:02X}",
                                curve_hint,
                                confidence,
                                ";".join(f"{x}:{y}" for x, y in points),
                            ]
                        )
                        if frame_idx % 10 == 0 and csv_file is not None:
                            csv_file.flush()
                if save_debug_path and not debug_saved and frame_idx >= 20:
                    img.save(save_debug_path)
                    debug_saved = True
                    print(f"debug_saved={save_debug_path}", flush=True)

            if duration_sec > 0.0 and (time.monotonic() - t_start) >= duration_sec:
                total_dt = max(1e-3, time.monotonic() - t_start)
                print(
                    f"done duration={duration_sec:.1f}s total_tx={frame_idx} avg_fps={frame_idx / total_dt:.1f}",
                    flush=True,
                )
                break
    finally:
        if csv_file is not None:
            csv_file.flush()
            csv_file.close()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="MaixCAM2 UART4 Vision V2")
    parser.add_argument("--uart", default="/dev/ttyS4")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--save-debug", default="")
    parser.add_argument(
        "--record-dir",
        default="",
        help="若指定目录（如 /tmp/last_run_frames），启动时清空旧帧并保存本次所有标注帧与 CSV",
    )
    args = parser.parse_args()
    run_on_maixcam2(
        uart_dev=args.uart,
        baud=args.baud,
        use_display=not args.no_display,
        duration_sec=args.duration,
        save_debug_path=args.save_debug,
        record_dir=args.record_dir,
    )
