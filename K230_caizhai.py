import time
import os
import gc
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA
import image


# UART2: K230 <-> STM32 vision port
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(
    UART.UART2,
    baudrate=115200,
    bits=UART.EIGHTBITS,
    parity=UART.PARITY_NONE,
    stop=UART.STOPBITS_ONE,
)


DETECT_WIDTH = 640
DETECT_HEIGHT = 480

FRAME_HEAD = 0xAF
FRAME_TAIL = 0xFA
FRAME_TARGET = 0x07

CMD_STOP = 0x01
CMD_QR = 0x02
CMD_MODEL = 0x03
CMD_COLOR = 0x04

MODE_QR = "QR"
MODE_COLOR = "color"

# STM32 keeps the original parser: AF 07 id xH xL yH yL area 00 00 FA.
# The area byte is still pixels / 1200, which is the distance proxy used by
# the existing servo tracking logic.
AREA_SCALE = 1200.0

# LAB thresholds. Tune in field lighting if needed.
TARGETS = [
    {
        "id": 1,
        "name": "apple",
        "thresholds": [
            (15, 65, 25, 85, 0, 75),
            (0, 35, 40, 95, 10, 90),
        ],
        "draw": (255, 0, 0),
        "min_pixels": 2500,
    },
    {
        "id": 2,
        "name": "orange",
        "thresholds": [
            (25, 85, 10, 75, 20, 90),
            (35, 95, 0, 65, 35, 95),
        ],
        "draw": (255, 128, 0),
        "min_pixels": 2500,
    },
    {
        "id": 3,
        "name": "banana",
        "thresholds": [
            (45, 100, -25, 25, 35, 100),
            (55, 100, -15, 15, 45, 100),
        ],
        "draw": (255, 255, 0),
        "min_pixels": 2200,
    },
]

current_mode = None
present_area = None
debug_mode = False
sensor = None


def clamp_u8(value):
    if value < 0:
        return 0
    if value > 255:
        return 255
    return int(value)


def send_target(target_id, cx, cy, area):
    frame = bytearray(
        [
            FRAME_HEAD,
            FRAME_TARGET,
            target_id & 0xFF,
            (cx >> 8) & 0xFF,
            cx & 0xFF,
            (cy >> 8) & 0xFF,
            cy & 0xFF,
            clamp_u8(area),
            0x00,
            0x00,
            FRAME_TAIL,
        ]
    )
    uart.write(frame)
    print("target:", target_id, "x:", cx, "y:", cy, "area:", clamp_u8(area))


def find_best_target(img):
    best = None

    for target in TARGETS:
        blobs = img.find_blobs(
            target["thresholds"],
            False,
            x_stride=5,
            y_stride=5,
            pixels_threshold=target["min_pixels"],
            margin=True,
        )
        if not blobs:
            continue

        blob = max(blobs, key=lambda b: b.pixels())
        if best is None or blob.pixels() > best[1].pixels():
            best = (target, blob)

    return best


def detect_color_target(img):
    best = find_best_target(img)
    if best is None:
        return

    target, blob = best
    x = blob.cx() - blob.w() // 2
    y = blob.cy() - blob.h() // 2
    area = int(blob.pixels() / AREA_SCALE)

    img.draw_rectangle(x, y, blob.w(), blob.h(), color=target["draw"], thickness=6, fill=False)
    img.draw_cross(blob.cx(), blob.cy(), color=target["draw"], size=18, thickness=3)
    img.draw_string_advanced(x, max(0, y - 34), 28, target["name"], color=target["draw"])

    send_target(target["id"], blob.cx(), blob.cy(), area)
    time.sleep_ms(50)


def check_uart_command():
    while uart.any() >= 1:
        b = uart.read(1)
        if not b or b[0] != 0xAA:
            continue
        if uart.any() < 3:
            return None
        if uart.read(1)[0] != 0x55:
            continue

        cmd = uart.read(1)[0]
        data_area = uart.read(1)[0]
        area_map = {0x0A: "a", 0x0B: "b", 0x0C: "c", 0x0D: "d"}
        area = area_map.get(data_area, "a")

        if cmd == CMD_STOP:
            return "stop", area
        if cmd == CMD_QR:
            return MODE_QR, area
        if cmd == CMD_MODEL or cmd == CMD_COLOR:
            return MODE_COLOR, area

    return None


def handle_uart_command(result):
    global current_mode, present_area

    if not result:
        return

    cmd, area = result
    if cmd == "stop":
        current_mode = None
        present_area = None
        print("vision stopped")
        return

    current_mode = cmd
    present_area = area
    print("mode:", current_mode, "area:", present_area)


def detect_and_draw_qrcodes(img):
    img_gray = img.to_grayscale(copy=True)
    code_list = img_gray.find_qrcodes()
    if not code_list:
        return

    code = code_list[0]
    rect = code.rect()
    img.draw_rectangle(rect, color=(255, 0, 0), thickness=5)
    img.draw_string_advanced(rect[0], rect[1], 32, code.payload(), color=(255, 255, 255))
    print("QR:", code.payload())


try:
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)

    Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT, fps=100)
    MediaManager.init()
    sensor.run()
    fps = time.clock()

    if debug_mode:
        current_mode = MODE_COLOR

    while True:
        if not debug_mode:
            handle_uart_command(check_uart_command())

        fps.tick()
        img = sensor.snapshot()

        if current_mode == MODE_QR:
            detect_and_draw_qrcodes(img)
        elif current_mode == MODE_COLOR:
            detect_color_target(img)

        Display.show_image(img)
        gc.collect()

except Exception as e:
    print("program error:", e)
finally:
    if sensor is not None and isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    MediaManager.deinit()
    uart.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
