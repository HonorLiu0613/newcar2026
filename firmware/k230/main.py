"""CanMV K230: 红色/橙色色块识别，通过 UART2 驱动本工程 STM32 追踪。

将这一个文件保存到 CanMV K230 的 /sdcard/main.py。摄像头随 1、3 号舵机运动。
上电预览，收到 STM32 的双色追踪命令后上报坐标。接线见 docs/K230_色块追踪.md。
"""

import time

DETECT_WIDTH = 640
DETECT_HEIGHT = 480
TRACK_CENTER_Y = DETECT_HEIGHT // 2  # STM32 追踪中心为第 240 行
# 庐山派 40 针排针的物理 11 脚是 GPIO5（TX），13 脚是 GPIO6（RX）。
# 改接 USR 和 RST 按键间的白色 2 号座时，将下一行改为 11, 12。
UART_TX_PIN, UART_RX_PIN = 5, 6
UART_BAUDRATE = 115200
SEND_INTERVAL_MS = 50
PRINT_INTERVAL_MS = 500
COMMAND_TIMEOUT_MS = 1200    # 底板在追踪模式每 400 ms 重发一次启动命令
HMIRROR = False
VFLIP = False

# LAB: (L最小, L最大, A最小, A最大, B最小, B最大)。必须按实物和光照校准。
# A 通道暂用不重叠区间，避免同一像素同时归为红色和橙色。
COLORS = (
    (1, "RED", (15, 85, 45, 100, 5, 80), (255, 0, 0)),
    (2, "ORANGE", (25, 95, 10, 44, 35, 100), (255, 128, 0)),
)
MIN_PIXELS = 800
MIN_AREA = 1000
MIN_DENSITY = 0.35
CONFIRM_FRAMES = 3
MATCH_RADIUS_PX = 100
LOST_HOLD_MS = 400           # 丢失时保留目标身份，期间发送无目标，不发送旧坐标
SMOOTH_ALPHA = 0.45


def make_color_frame(targets, session):
    """同一张图的红、橙中心放在同一帧。mask 位 0 为红，位 1 为橙。"""
    frame = bytearray(14)
    frame[0], frame[1], frame[2], frame[13] = 0xAF, 0x08, session, 0xFA
    for index, target in enumerate(targets):
        if target is not None:
            _, cx, cy, _ = target
            cx = max(0, min(DETECT_WIDTH - 1, int(cx)))
            cy = max(0, min(DETECT_HEIGHT - 1, int(cy)))
            # 按机械臂的安装方向反转串口纵向偏差。第 0 行映射到有效上限 479。
            wire_y = min(DETECT_HEIGHT - 1, 2 * TRACK_CENTER_Y - cy)
            offset = 4 + index * 4
            frame[3] |= 1 << index
            frame[offset], frame[offset + 1] = cx >> 8, cx & 255
            frame[offset + 2], frame[offset + 3] = wire_y >> 8, wire_y & 255
    frame[12] = sum(frame[1:12]) & 255
    return frame


class CameraControl:
    """接收 AA 55 04 会话号（启动/续期）和 AA 55 01 xx（停止）。"""

    def __init__(self, tracker):
        self.tracker = tracker
        self.session = 0
        self.last_start = 0
        self.command = 0
        self.index = 0

    def set_session(self, session):
        if session != self.session:
            self.tracker.reset()
            self.session = session

    def update(self, data, now):
        if self.session and time.ticks_diff(now, self.last_start) >= COMMAND_TIMEOUT_MS:
            self.set_session(0)
        for byte in data or b"":
            if self.index == 0:
                self.index = 1 if byte == 0xAA else 0
            elif self.index == 1:
                self.index = 2 if byte == 0x55 else int(byte == 0xAA)
            elif self.index == 2:
                if byte in (0x01, 0x04):
                    self.command = byte
                    self.index = 3
                else:
                    self.index = int(byte == 0xAA)
            else:
                self.index = 0
                if self.command == 0x01:
                    self.set_session(0)
                elif byte:
                    self.set_session(byte)
                    self.last_start = now


class TargetTracker:
    """同色、邻近位置关联；连续确认；丢失后重新确认；指数平滑。"""

    def __init__(self, color):
        self.color = color
        self.reset()

    def reset(self):
        self.target_id = 0
        self.raw_x = self.raw_y = 0
        self.smooth_x = self.smooth_y = 0.0
        self.last_seen = None
        self.hits = 0

    def update(self, candidates, now):
        if self.last_seen is not None and time.ticks_diff(now, self.last_seen) >= LOST_HOLD_MS:
            self.reset()
        candidates = [c for c in candidates if c[0] == self.color]
        selected = None
        if self.target_id:
            best_distance = MATCH_RADIUS_PX * MATCH_RADIUS_PX + 1
            for candidate in candidates:
                color_id, blob = candidate
                distance = (blob.cx() - self.raw_x) ** 2 + (blob.cy() - self.raw_y) ** 2
                if color_id == self.target_id and distance < best_distance:
                    selected = candidate
                    best_distance = distance
        elif candidates:
            selected = max(candidates, key=lambda c: c[1].pixels())

        if selected is None:
            self.hits = 0
            return None

        self.target_id, blob = selected
        self.raw_x, self.raw_y = blob.cx(), blob.cy()
        if self.hits == 0:
            self.smooth_x, self.smooth_y = float(self.raw_x), float(self.raw_y)
        else:
            self.smooth_x += SMOOTH_ALPHA * (self.raw_x - self.smooth_x)
            self.smooth_y += SMOOTH_ALPHA * (self.raw_y - self.smooth_y)
        self.last_seen = now
        self.hits = min(CONFIRM_FRAMES, self.hits + 1)
        if self.hits < CONFIRM_FRAMES:
            return None
        return (self.target_id, int(self.smooth_x + 0.5),
                int(self.smooth_y + 0.5), blob.pixels())


class ColorPairTracker:
    """两种颜色从同一张原图独立关联、消抖和重获。"""

    def __init__(self):
        self.red = TargetTracker(1)
        self.orange = TargetTracker(2)

    def reset(self):
        self.red.reset()
        self.orange.reset()

    def update(self, candidates, now):
        return self.red.update(candidates, now), self.orange.update(candidates, now)


def detect_candidates(img):
    candidates = []
    for color_id, name, threshold, draw_color in COLORS:
        # 分别找两种颜色，不合并相邻的红/橙色块。绘图放在全部检测之后。
        for blob in img.find_blobs([threshold], x_stride=2, y_stride=2,
                                   pixels_threshold=MIN_PIXELS,
                                   area_threshold=MIN_AREA, merge=False):
            if blob.w() >= 8 and blob.h() >= 8 and blob.density() >= MIN_DENSITY:
                candidates.append((color_id, blob))
    return candidates


def draw_status(img, candidates, targets, enabled):
    for color_id, blob in candidates:
        _, name, _, color = COLORS[color_id - 1]
        img.draw_rectangle(blob.rect(), color=color, thickness=2)
        img.draw_cross(blob.cx(), blob.cy(), color=color, size=10)
        img.draw_string_advanced(blob.x(), max(0, blob.y() - 24), 20, name, color=color)
    img.draw_cross(DETECT_WIDTH // 2, TRACK_CENTER_Y,
                   color=(255, 255, 255), size=20, thickness=2)
    names = []
    for target in targets:
        if target is not None:
            color_id, cx, cy, _ = target
            names.append(COLORS[color_id - 1][1])
            img.draw_cross(cx, cy, color=(0, 255, 0), size=25, thickness=3)
    status = "TRACK " + "+".join(names) if names else ("SEARCH" if enabled else "STANDBY")
    img.draw_string_advanced(0, 0, 24, status, color=(255, 255, 255))


def main():
    import os
    import gc
    from machine import UART, FPIOA
    from media.sensor import Sensor
    from media.display import Display
    from media.media import MediaManager

    sensor = uart = None
    display_ready = media_ready = sensor_running = False
    tracker = ColorPairTracker()
    control = CameraControl(tracker)
    try:
        fpioa = FPIOA()
        fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
        fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
        uart = UART(UART.UART2, baudrate=UART_BAUDRATE, bits=UART.EIGHTBITS,
                    parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE, timeout=0)
        sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
        sensor.reset()
        sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
        sensor.set_pixformat(Sensor.RGB565)
        sensor.set_hmirror(HMIRROR)
        sensor.set_vflip(VFLIP)
        Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT,
                     fps=30, to_ide=True)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()
        sensor_running = True
        # 等待曝光和白平衡初步稳定；实际阈值仍需在现场光照下校准。
        for _ in range(30):
            os.exitpoint()
            sensor.snapshot()
        last_send = last_print = time.ticks_ms()
        frame_count = 0
        previous_mask = 0
        print("RED/ORANGE tracking ready. UART2 %d 8N1, TX=GPIO%d RX=GPIO%d" %
              (UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN))
        while True:
            os.exitpoint()
            img = sensor.snapshot()
            candidates = detect_candidates(img) if img is not None else []
            # 即使在等待相机时收到了 STOP，也先处理它再发送当前结果。
            now = time.ticks_ms()
            control.update(uart.read(64), now)
            enabled = control.session != 0
            targets = tracker.update(candidates, now) if enabled else (None, None)
            mask = int(targets[0] is not None) | (int(targets[1] is not None) << 1)
            # 每次可见颜色变化立即上报；稳定时约每 50 ms 发一份双目标快照。
            if enabled and (time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS or mask != previous_mask):
                # 短写则丢弃本帧；底板按帧头、校验和与帧尾在后续数据中重新同步。
                uart.write(make_color_frame(targets, control.session))
                last_send = now
            previous_mask = mask
            if img is not None:
                draw_status(img, candidates, targets, enabled)
                Display.show_image(img)
            if time.ticks_diff(now, last_print) >= PRINT_INTERVAL_MS:
                print("RED", targets[0], "ORANGE", targets[1], "enabled=", enabled)
                last_print = now
            frame_count += 1
            if frame_count % 30 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("Tracking stopped by user")
    finally:
        # 独立清理：某个驱动释放失败时，仍继续释放其他资源。
        if uart is not None and control.session:
            try:
                uart.write(make_color_frame((None, None), control.session))
            except Exception as error:
                print("UART stop:", error)
        for resource, ready, method in ((sensor, sensor_running, "stop"),
                                         (Display, display_ready, "deinit")):
            if ready:
                try:
                    getattr(resource, method)()
                except Exception as error:
                    print("Camera/display cleanup:", error)
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        if media_ready:
            try:
                MediaManager.deinit()
            except Exception as error:
                print("Media cleanup:", error)
        if uart is not None:
            uart.deinit()


if __name__ == "__main__":
    main()
