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

import struct
import time

FLAG_LINE_VALID = 1 << 0
FLAG_OBS_VALID = 1 << 1
FLAG_SHARP_CURVE = 1 << 2
FLAG_STRAIGHT_AHEAD = 1 << 3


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


def run_on_maixcam2(
    uart_dev: str = "/dev/ttyS4",
    baud: int = 115200,
    use_display: bool = True,
    duration_sec: float = 0.0,
    save_debug_path: str = "",
) -> None:
    """在 MaixCAM2 上运行：5 行自适应前瞻黑线曲率估计 + 障碍候选 + UART4 发帧。"""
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

    # 中文注释：基于实拍图 track_sample_2.jpg 标定的 10 条前瞻行（由近到远，远端透视区加密），
    # 避开右下角蓝色车体遮挡 (y>175) 与顶部远景赛道串扰 (y<40)，完整刻画急弯弧度。
    scan_rows = (170, 152, 134, 116, 98, 82, 70, 60, 50, 42)
    seq = 0
    frame_idx = 0
    debug_saved = False
    t_start = time.monotonic()

    while True:
        img = cam.read()
        frame_idx += 1
        gray = img.to_format(image.Format.FMT_GRAYSCALE)
        points = []
        prev_cx = 160
        need_draw = (disp is not None) or (bool(save_debug_path) and not debug_saved and frame_idx >= 20)

        for row_idx, y in enumerate(scan_rows):
            roi = [0, y - 4, 320, 8]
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
                    if row_idx == 0:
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
                    img.draw_circle(cx, y, 4, image.Color.from_rgb(0, 255, 0), thickness=2)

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
            confidence = min(95, 25 + len(points) * 7)
            if abs(curve_hint) >= 30:
                flags |= FLAG_SHARP_CURVE
            elif abs(curve_hint) <= 10 and len(points) >= 7:
                flags |= FLAG_STRAIGHT_AHEAD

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
        seq = (seq + 1) & 0xFF

        if seq % 15 == 1:
            print(
                f"tx seq={seq} pts={len(points)} flags=0x{flags:02X} curve={curve_hint:+d} conf={confidence}",
                flush=True,
            )

        if need_draw:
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
                f"pts={len(points)} curve={curve_hint:+d} conf={confidence} flg=0x{flags:02X}",
                image.Color.from_rgb(255, 255, 0),
            )
            if disp is not None:
                disp.show(img)
            if save_debug_path and not debug_saved and frame_idx >= 20:
                img.save(save_debug_path)
                debug_saved = True
                print(f"debug_saved={save_debug_path}", flush=True)

        if duration_sec > 0.0 and (time.monotonic() - t_start) >= duration_sec:
            print(f"done duration={duration_sec:.1f}s total_tx={seq}", flush=True)
            break
        time.sleep(0.01)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="MaixCAM2 UART4 Vision V2")
    parser.add_argument("--uart", default="/dev/ttyS4")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--save-debug", default="")
    args = parser.parse_args()
    run_on_maixcam2(
        uart_dev=args.uart,
        baud=args.baud,
        use_display=not args.no_display,
        duration_sec=args.duration,
        save_debug_path=args.save_debug,
    )
