#!/usr/bin/env python3
"""MaixCAM2 视觉前馈与避障 v3.5 脚本（支持侧口 /dev/ttyS4 发帧与屏幕叠加）。

协议（12 字节定长二进制帧，115200 8N1）：
  [0..1] 0xAA 0x55 帧头
  [2]    seq (uint8)
  [3]    flags: bit0=line_valid, bit1=obs_valid, bit2=sharp_curve, bit3=straight_ahead
          bit4=finish_t, bit5=warn, bit6=uncertain, bit7=v3.2
  [4]    curve_hint (int8, -100..+100: 负=左弯，正=右弯)
  [5]    obs_offset (int8, -100..+100: 障碍相对同高度路径横向偏移)
  [6]    obs_dist_cm (uint8, 0..255: 5..40 标定估计，41 远界外，255 无目标)
  [7]    obs_width_pct (uint8, 0..100)
  [8]    confidence (uint8, 0..100)
  [9]    track_id (1..255，0 无目标)
  [10..11] CRC16-CCITT (大端，校验字节 0..9)
"""

import csv
import json
import re
import os
from pathlib import Path
import struct
import time

FLAG_LINE_VALID = 1 << 0
FLAG_OBS_VALID = 1 << 1
FLAG_SHARP_CURVE = 1 << 2
FLAG_STRAIGHT_AHEAD = 1 << 3
FLAG_FINISH_T = 1 << 4
FLAG_WARN = 1 << 5
FLAG_UNCERTAIN = 1 << 6
FLAG_V32 = 1 << 7
VERSION = "3.5"
from gold_v34 import score
MODEL = json.loads(Path(__file__).with_name("model_v34.json").read_text())
if MODEL["version"] != "3.4" or len(MODEL["weights"]) != 14:
    raise ValueError("模型版本或维度错误")
# 分类器打分与线置信度分开，低分过滤，中间区间只预警。
REJECT_BELOW = 25
CONFIRM_FROM = 65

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
    track_id: int = 0,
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
        track_id,
    )
    crc = crc16_ccitt(payload)
    return payload + struct.pack(">H", crc)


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


# 320×240 试验初值。颜色只生成候选，形状和填充率不能单独证明高度。
COLORS = [(15, 72, 26, 127, -128, 127), (15, 72, -128, -26, -128, 127),
          (15, 76, -128, 127, 26, 127), (15, 70, -128, 127, -128, -32)]
REF_TTL_MS = 130
TRACK_TTL_MS = 160
MIN_SOLID_FILL = 62
MIN_SOLID_HEIGHT_PCT = 38
PATH_MARGIN_PCT = 5


def extract_candidates(img):
    from maix import image
    rgb = None
    result = []
    for b in img.find_blobs(COLORS, roi=[0, 0, 320, 240], pixels_threshold=60,
                            area_threshold=72, merge=False):
        # 保留独立的黄色连通域，避免相邻底座被合并。
        if not (b.code() & 4):
            continue
        x, y, w, h = b.x(), b.y(), b.w(), b.h()
        bottom = y + h - 1
        top, side = y <= 1, x <= 1 or x + w >= 319
        fill = min(100, 100 * b.pixels() // max(1, w * h))
        far = bottom < 45
        reason = "candidate"
        if (w < (8 if side else 12) or h < (5 if top else 9) or
                b.pixels() < (70 if far else 160 if bottom < 90 else 260)):
            reason = "small"
        confidence = -1
        solid = False
        if reason == "candidate":
            if rgb is None:
                rgb = image.image2cv(img, ensure_bgr=False, copy=False)
            confidence = score(rgb[y:y+h,x:x+w], MODEL)
            if confidence < REJECT_BELOW:
                reason = "model_background"
            elif not (top or side or bottom >= 231) and 100*h < 20*w:
                reason = "flat"
            else:
                solid = (confidence >= CONFIRM_FROM and fill >= 32 and h >= 12
                         and (h*100 >= 30*w or top or side))
        result.append(dict(x=x, y=y, w=w, h=h, bottom=bottom, top=top, side=side,
                           code=b.code(), score=confidence, fill=fill, solid=solid, reason=reason,
                           dist=41 if bottom < 16.5 else y_to_dist_cm(bottom)))
    return result


def reference(points, y):
    # 仅允许邻近行或短距离插值，避免把看见的另一段弯道直接搬到框底。
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        if y1 >= y >= y2 and y1 - y2 <= 46 and abs(x1 - x2) <= 60:
            return x1 + (x2 - x1) * (y1 - y) // (y1 - y2)
    if points:
        x, row = min(points, key=lambda pt: abs(pt[1] - y))
        if abs(row - y) <= 20:
            return x
    return None


class ObstacleTracker:
    def __init__(self):
        self.tracks = {}
        self.serial = 0
        self.last_path = []
        self.path_ms = -1000

    def select(self, items, points, confidence, ms, frame):
        self.tracks = {i: t for i, t in self.tracks.items() if ms - t["ms"] <= TRACK_TTL_MS}
        if confidence >= 60:
            self.last_path, self.path_ms = points, ms
        available = set(self.tracks)
        threats = []
        for c in sorted(items, key=lambda a: -a["w"] * a["h"]):
            if c["reason"] != "candidate":
                continue
            x, w, bottom = c["x"], c["w"], c["bottom"]
            cx = x + w // 2
            # 颜色、框底、横向重叠和宽度必须连续。一个旧目标最多关联一次。
            matches = []
            for i in available:
                t = self.tracks[i]
                dx, dy = abs(t["cx"] - cx), bottom - t["bottom"]
                if (c["code"] & t["code"] and dx <= (w + t["w"]) * 0.35
                        and -18 <= dy <= 18 + bottom // 6
                        and max(w, t["w"]) <= min(w, t["w"]) * 2):
                    matches.append((dx + 2 * abs(dy), i))
            if matches:
                _, i = min(matches)
                available.remove(i)
            else:
                for _ in range(255):
                    self.serial = self.serial % 255 + 1
                    if self.serial not in self.tracks:
                        break
                else:
                    c["reason"] = "capacity"
                    continue
                i = self.serial
            prev = self.tracks.get(i)
            xl, xr = corridor_bounds(bottom)
            span, center = xr - xl, (xl + xr) // 2
            age = ms - self.path_ms
            ref = reference(self.last_path, bottom) if age <= REF_TTL_MS else None
            trusted = ref is not None
            if ref is None and confidence >= 40:
                ref = reference(points, bottom)
                age = 0
            # 预测路径与当前车身范围的并集，负 gap 表示已侵入。以整条框底保守估计。
            path_x = center if ref is None else ref
            margin = span * PATH_MARGIN_PCT // 100
            lo = min(xl, path_x - span // 2) - margin
            hi = max(xr, path_x + span // 2) + margin
            gap = max(lo - (x + w - 1), x - hi)
            offset = max(-100, min(100, (cx - path_x) * 200 // span))
            c.update(id=i, frame=frame, ms=ms, cx=cx, ref=ref, age=age if ref is not None else -1,
                     gap=gap, offset=offset, width=min(100, w * 100 // span), streak=0)
            if gap > 0:
                c["reason"] = "outside"
            else:
                if bottom >= 231 or bottom < 17:
                    c["reason"] = "range"
                elif not c["solid"] or c["width"] < 5:
                    c["reason"] = "partial" if c["top"] or c["side"] else "weak_shape"
                elif not trusted or abs(offset) < 4:
                    c["reason"] = "path_unknown"
                else:
                    same = (prev and prev["frame"] == frame - 1 and prev["offset"] * offset > 0
                            and abs(prev["offset"] - offset) <= 40)
                    c["streak"] = (prev["streak"] if same else 0) + 1
                    c["reason"] = "confirmed" if c["streak"] >= 2 else "first"
                threats.append(c)
            self.tracks[i] = c
        if not threats:
            return None
        # 优先近处侵入者，同距离优先可靠目标。互相冲突时只允许刹车。
        best = min(threats, key=lambda c: (c["dist"] // 3, -min(2, c["streak"]), c["gap"]))
        best["selected"] = True
        if any(t["offset"] * best["offset"] < 0 and t["dist"] <= best["dist"] + 5
               and t["solid"] for t in threats):
            best["reason"] = "both_sides"
            best["streak"] = 0
        return best


class RunRecorder:
    """按 Mac 请求录制，保留每次目录。90 秒和剩余空间双重限制。"""
    def __init__(self, root):
        self.root = Path(root) if root else None
        self.path = self.file = None
        if self.root:
            self.root.mkdir(exist_ok=True, parents=True)

    def close(self, reason):
        path, stream = self.path, self.file
        self.path = self.file = None
        try:
            if stream:
                stream.close()
            if path:
                (path / "done").write_text(reason)
        except OSError as exc:
            print("record close", exc, flush=True)

    def poll(self, ms):
        if not self.root:
            return
        try:
            if self.path and ((self.path / "stop").exists() or ms - self.start >= 90000):
                self.close("stop" if ms - self.start < 90000 else "timeout")
            request = self.root / "request"
            if not self.path and request.exists():
                name = request.read_text().strip()
                request.unlink()
                if not re.fullmatch(r"run_[0-9_]{8,40}", name):
                    return
                path = self.root / name
                path.mkdir()
                self.path, self.start = path, ms
                self.file = (path / "vision_frames.csv").open("x", newline="")
                self.writer = csv.writer(self.file)
                self.writer.writerow(["fw","frame_idx","elapsed_ms","seq","flags","curve","line_conf",
                                      "id","offset","dist","width","reason","tx_ms","points","candidates"])
                self.file.flush()
            if self.path:
                stat = os.statvfs(self.root)
                if stat.f_bavail * stat.f_frsize < 64 * 1024**2:
                    self.close("low_space")
        except OSError as exc:
            print("record", exc, flush=True)
            self.close("error")

    def save(self, img, idx, kind, row=None):
        if not self.path:
            return
        try:
            img.save(str(self.path / f"{kind}_{idx:06d}.jpg"))
            if row:
                self.writer.writerow(row)
                if idx % 10 == 0:
                    self.file.flush()
        except Exception as exc:
            print("record frame", exc, flush=True)
            self.close("error")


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
            print("LCD initialized", flush=True)
        except Exception as exc:
            # 中文注释：桌面 launcher 占用 VO 时自动降级为无屏模式，不影响 UART4 发帧。
            print(f"[WARN] display init failed ({exc}), fallback to headless mode", flush=True)
            disp = None
    if uart_dev == "/dev/ttyS4":
        # 侧口第 5 脚连 PC11，显式映射，避免依赖桌面应用留下的复用状态。
        from maix import pinmap
        result = pinmap.set_pin_function("A21", "UART4_TX")
        print(f"A21 UART4_TX result={result}", flush=True)
    serial_port = uart.UART(uart_dev, baud)

    recorder = RunRecorder(record_dir)
    tracker = ObstacleTracker()
    print(f"MaixCAM2 v{VERSION} UART4 320x240", flush=True)

    # 中文注释：适配调低俯角后的 12 条前瞻行（覆盖车前 5–40 cm 全程，远端透视区加密）。
    scan_rows = (220, 198, 176, 154, 132, 112, 92, 74, 58, 44, 32, 22)
    # 中文注释：裁剪有效赛道区 (y=16..227) 转灰度，覆盖全部 12 行扫描区。
    crop_y = 16
    crop_h = 212
    seq = 0
    frame_idx = 0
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
            recorder.poll(elapsed_ms)
            need_draw = (
                (disp is not None)
                or (recorder.path is not None)
                or (bool(save_debug_path) and not debug_saved and frame_idx >= 20)
            )

            items = extract_candidates(img)
            masks = [c for c in items if c["solid"] and c["reason"] == "candidate"]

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
                        if any(c["x"]-4 <= b.cx() <= c["x"]+c["w"]+4 and
                               c["y"]-3 <= y <= c["bottom"]+3 for c in masks):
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

            flags = FLAG_V32
            curve_hint = confidence = 0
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

            best = tracker.select(items, points, confidence, elapsed_ms, frame_idx)
            obs_offset, obs_dist_cm, obs_width_pct, track_id = 0, 255, 0, 0
            if best:
                flags |= FLAG_WARN
                obs_offset, obs_dist_cm = best["offset"], best["dist"]
                obs_width_pct, track_id = best["width"], best["id"]
                if best["reason"] == "confirmed":
                    flags |= FLAG_OBS_VALID
                elif best["reason"] != "first":
                    flags |= FLAG_UNCERTAIN

            frame = pack_vision_frame(
                seq=seq,
                flags=flags,
                curve_hint=curve_hint,
                obs_offset=obs_offset,
                obs_dist_cm=obs_dist_cm,
                obs_width_pct=obs_width_pct,
                confidence=confidence,
                track_id=track_id,
            )
            written = serial_port.write(frame)
            if written != len(frame) and frame_idx % 30 == 1:
                print(f"UART write {written}/{len(frame)}", flush=True)
            tx_ms = int((time.monotonic() - t_start) * 1000)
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
                for x, y in points:
                    img.draw_circle(x, y, 3, image.Color.from_rgb(255, 60, 210), thickness=2)
                for c in items:
                    if c["score"] >= REJECT_BELOW and not c.get("selected"):
                        img.draw_rect(c["x"], c["y"], c["w"], c["h"], image.Color.from_rgb(255,145,0), thickness=1)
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
                    f"v3.5 #{frame_idx} L{len(points)} C{curve_hint:+d} Q{confidence}",
                    image.Color.from_rgb(255, 255, 0),
                )
                if best:
                    color = image.Color.from_rgb(255, 0 if flags & FLAG_OBS_VALID else 150, 0)
                    img.draw_rect(best["x"], best["y"], best["w"], best["h"], color, thickness=2)
                    img.draw_string(4, 20, f"ID{track_id} S{best['score']} {obs_dist_cm}cm {obs_offset:+d} {best['reason']}", color)
                if disp is not None:
                    disp.show(img)
                    if frame_idx == 10: print("LCD frames shown", flush=True)
                if recorder.path:
                    recorder.save(img, frame_idx, "frame", [
                        VERSION, frame_idx, elapsed_ms, sent_seq, flags, curve_hint, confidence,
                        track_id, obs_offset, obs_dist_cm, obs_width_pct,
                        best["reason"] if best else "clear", tx_ms, json.dumps(points),
                        json.dumps(items, separators=(",", ":"))])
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
        recorder.close("exit")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="MaixCAM2 UART4 Vision v3.2")
    parser.add_argument("--uart", default="/dev/ttyS4")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--save-debug", default="")
    parser.add_argument(
        "--record-dir",
        default="",
        help="若指定目录（如 /tmp/last_run_frames），按监控端请求分次录制原图、标注帧和 CSV",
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
