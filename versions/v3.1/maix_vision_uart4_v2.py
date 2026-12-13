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

# 中文注释：2026-12-08 调低俯角后实拍标定图 grid_calib_low_raw.jpg 拟合的安全走廊与距离映射（320x240）。
CORRIDOR_LEFT_SLOPE = -0.3279
CORRIDOR_LEFT_INTERCEPT = 101.07
CORRIDOR_RIGHT_SLOPE = 0.2955
CORRIDOR_RIGHT_INTERCEPT = 248.61
# 中文注释：实测 (dist_cm, y_px) 锚点，从近到远 5/10/20/30/40 cm。
DIST_CALIB_TABLE = (
    (5, 231.5),
    (10, 167.0),
    (20, 86.0),
    (30, 44.5),
    (40, 16.5),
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


class VisionTemporalFilter:
    """空间 Z 字折返 + 跨帧时间连续性双重置信度滤波器。"""

    def __init__(self, zigzag_thresh: int = 45, jump_thresh: int = 45, confirm_frames: int = 3):
        self.zigzag_thresh = zigzag_thresh
        self.jump_thresh = jump_thresh
        self.confirm_frames = confirm_frames
        self.has_prev = False
        self.prev_curve = 0
        self.prev_x0 = 160
        self.jump_streak = 0

    def filter(self, points: list[tuple[int, int]], curve_hint: int, base_conf: int) -> tuple[int, int, bool]:
        """返回 (adjusted_conf, zigzag_count, temporal_jump_flagged)。"""
        if len(points) < 2 or base_conf <= 0:
            self.jump_streak = 0
            return 0, 0, False

        # 中文注释：1) 单帧空间自检：检测相邻两段斜率剧烈反向折返（如 #46 的 Z 字跳线）。
        zigzag_count = 0
        if len(points) >= 3:
            dxs = [points[i + 1][0] - points[i][0] for i in range(len(points) - 1)]
            for i in range(len(dxs) - 1):
                if abs(dxs[i + 1] - dxs[i]) > self.zigzag_thresh and (dxs[i] * dxs[i + 1] < 0):
                    zigzag_count += 1

        conf = max(0, base_conf - zigzag_count * 25)
        x0 = points[0][0]
        temporal_jump = False

        # 中文注释：2) 跨帧时序对比：33ms 内曲率或近端中心剧烈跳变先扣分；孤立小黑块叠加跳变直接压低置信度。
        if self.has_prev:
            if abs(curve_hint - self.prev_curve) > self.jump_thresh or abs(x0 - self.prev_x0) > self.jump_thresh:
                self.jump_streak += 1
                if self.jump_streak < self.confirm_frames:
                    temporal_jump = True
                    conf = max(0, conf - 35)
                    if len(points) <= 4:
                        conf = min(conf, 30)
                else:
                    self.prev_curve = curve_hint
                    self.prev_x0 = x0
                    self.jump_streak = 0
            else:
                self.jump_streak = 0
                if conf >= 60:
                    self.prev_curve = curve_hint
                    self.prev_x0 = x0
        elif conf >= 60:
            self.has_prev = True
            self.prev_curve = curve_hint
            self.prev_x0 = x0

        if len(points) <= 3:
            conf = min(conf, 45)

        return conf, zigzag_count, temporal_jump


def detect_corridor_obstacle(img, need_draw: bool, ref_line_x: int = 160) -> tuple[bool, int, int, int, object]:
    """基于黑线动态跟随走廊与立面过滤的通用立体障碍物检测。

    1) 降低亮度上限 (L<=72) 过滤赛道白垫上的暖色阳光反光；
    2) 过滤极度扁平的地面印刷条纹 (h/w < 0.40)；
    3) 仅在当前黑线左右动态走廊 (±105 px) 内搜索，排除弯外远处装饰图案，同时不漏检紧邻黑线的侧前方真障碍。
    """
    from maix import image

    obs_roi = [0, 15, 320, 215]
    color_thresholds = [
        (15, 72, 26, 127, -128, 127),   # 偏红/橙/粉障碍物（L<=72 过滤高光反光）
        (15, 72, -128, -26, -128, 127), # 偏绿障碍物
        (15, 72, -128, 127, 26, 127),   # 偏黄/棕/纸箱障碍物
        (15, 70, -128, 127, -128, -32), # 深蓝/紫障碍物（避开淡蓝阴影）
    ]
    blobs = img.find_blobs(
        color_thresholds,
        roi=obs_roi,
        pixels_threshold=550,
        area_threshold=650,
        merge=True,
    )

    best = None
    best_y_bot = -1
    for b in blobs:
        if b.w() < 24 or b.h() < 30:
            continue
        # 过滤极度扁平的地面条纹/印刷字块（立体障碍物具有明显垂直高度）
        if b.h() * 100 < b.w() * 40:
            continue
        # 动态黑线跟随走廊：只关注紧邻黑线两侧 ±105px 内的障碍，屏蔽弯外远处印刷花纹
        if abs(b.cx() - ref_line_x) > 105:
            continue
        y_bot = b.y() + b.h()
        xl, xr = corridor_bounds(y_bot)
        corridor_w = max(1, xr - xl)
        if y_bot > best_y_bot:
            best_y_bot = y_bot
            dist_cm = y_to_dist_cm(y_bot)
            width_pct = min(100, int((b.w() * 100) / corridor_w))
            corridor_cx = (xl + xr) * 0.5
            offset = max(-100, min(100, int(((b.cx() - corridor_cx) * 100.0) / max(1.0, corridor_w * 0.5))))
            best = (b, offset, dist_cm, width_pct)

    if best is None:
        return False, 0, 255, 0, None

    b, offset, dist_cm, width_pct = best
    obs_rect = (b.x(), b.y(), b.w(), b.h())
    if need_draw:
        img.draw_rect(b.x(), b.y(), b.w(), b.h(), image.Color.from_rgb(255, 0, 0), thickness=2)
        img.draw_string(
            b.x(),
            max(16, b.y() - 12),
            f"OBS {dist_cm}cm {offset:+d}",
            image.Color.from_rgb(255, 60, 60),
        )
    return True, offset, dist_cm, width_pct, obs_rect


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

    # 中文注释：适配调低俯角后的 12 条前瞻行（覆盖车前 5–40 cm 全程，远端透视区加密）。
    scan_rows = (220, 198, 176, 154, 132, 112, 92, 74, 58, 44, 32, 22)
    # 中文注释：裁剪有效赛道区 (y=16..227) 转灰度，覆盖全部 12 行扫描区。
    crop_y = 16
    crop_h = 212
    seq = 0
    frame_idx = 0
    obs_confirm_cnt = 0
    last_line_x = 160
    temporal_filter = VisionTemporalFilter()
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

            # 中文注释：先检测走廊内彩色障碍物红框，黑线扫描时屏蔽红框内部暗纹，防将盒子竖边/纹路误认成赛道。
            obs_found, obs_offset, obs_dist_cm, obs_width_pct, obs_rect = detect_corridor_obstacle(
                img, need_draw, last_line_x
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
                    # 中文注释：过滤过宽色块与落在障碍物红框内的暗纹（左右外扩 6px 防边沿阴影），优先连续性最近的黑线。
                    candidates = []
                    for b in blobs:
                        if not (4 <= b.w() <= 110):
                            continue
                        if obs_rect is not None:
                            ox, oy, ow, oh = obs_rect
                            if (ox - 6) <= b.cx() <= (ox + ow + 6) and (oy - 4) <= y <= (oy + oh + 4):
                                continue
                        candidates.append(b)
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

            flags = 0
            curve_hint = 0
            confidence = 0
            if obs_found and obs_rect is not None:
                # 障碍物只在线一侧：优先取同高度最近黑线点，若被障碍遮挡则沿用上一帧 last_line_x，绝不退回画面中心
                obs_cx = obs_rect[0] + obs_rect[2] * 0.5
                obs_y_bot = obs_rect[1] + obs_rect[3]
                if len(points) >= 1:
                    ref_x = min(points, key=lambda pt: abs(pt[1] - obs_y_bot))[0]
                    last_line_x = ref_x
                else:
                    ref_x = last_line_x
                xl_ref, xr_ref = corridor_bounds(obs_y_bot)
                obs_offset = max(
                    -100,
                    min(100, int(((obs_cx - ref_x) * 100.0) / max(1.0, (xr_ref - xl_ref) * 0.5))),
                )
            elif len(points) >= 2:
                last_line_x = points[len(points) // 2][0]
            if len(points) >= 2:
                flags |= FLAG_LINE_VALID
                # 中文注释：远端黑线中心减近端中心，正值表示前方赛道向右弯，负值向左弯。
                delta = points[-1][0] - points[0][0]
                curve_hint = max(-100, min(100, int((delta * 100) / 110)))
                base_conf = min(95, 23 + len(points) * 6)
                confidence, _zigzags, _tjump = temporal_filter.filter(points, curve_hint, base_conf)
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

            # 中文注释：仅当安全走廊内连续 3 帧检测到障碍物才置位 FLAG_OBS_VALID，防单帧误报。
            if obs_found:
                obs_confirm_cnt = min(10, obs_confirm_cnt + 1)
            else:
                obs_confirm_cnt = 0
            if obs_confirm_cnt >= 3:
                flags |= FLAG_OBS_VALID
            else:
                obs_offset, obs_dist_cm, obs_width_pct = 0, 255, 0

            frame = pack_vision_frame(
                seq=seq,
                flags=flags,
                curve_hint=curve_hint,
                obs_offset=obs_offset,
                obs_dist_cm=obs_dist_cm,
                obs_width_pct=obs_width_pct,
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
                # 中文注释：加粗叠加车身安全走廊射线（亮绿）与 5/10/20/30/40 cm 标定横线（亮黄），方便回看。
                xl_top, xr_top = corridor_bounds(12)
                xl_bot, xr_bot = corridor_bounds(239)
                img.draw_line(xl_top, 12, xl_bot, 239, image.Color.from_rgb(0, 255, 0), thickness=2)
                img.draw_line(xr_top, 12, xr_bot, 239, image.Color.from_rgb(0, 255, 0), thickness=2)
                for cm, cy in DIST_CALIB_TABLE:
                    cxl, cxr = corridor_bounds(cy)
                    img.draw_line(cxl, int(cy), cxr, int(cy), image.Color.from_rgb(255, 255, 0), thickness=2)
                    img.draw_string(min(295, cxr + 3), max(2, int(cy) - 6), f"{cm}", image.Color.from_rgb(255, 255, 0))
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
