import time, os, gc, ujson
from media.sensor import *
from media.display import *
from media.media import *
from libs.Utils import *
import ulab.numpy as np
from machine import UART, FPIOA
import image
import nncase_runtime as nn
from libs.PipeLine import ScopedTiming
import aicube
# ---------------- UART2 初始化 ----------------
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

# ---------------- 图像与模式配置 ----------------
DETECT_WIDTH, DETECT_HEIGHT = 640, 480
OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGHT = 1280, 720
present_area = None
current_mode = None
# ---------------- 调试模式配置 ----------------
debug_mode = 1 #1 表示开启调试模式，0 为正常运行模式
debug_current_mode = "model"
debug_mode = 0
debug_present_area = None
debug_present_area = "b"
debug_present_area = None
# ---------------- 颜色识别函数 ----------------
fruit_ids = [0, 1, 4, 5,12]  # 苹果、梨子（成熟/未成熟）
vegetable_ids = [2, 3, 6, 7, 8, 9, 10, 11,12]  # 洋葱、彩椒、南瓜、西红柿
track_buffer = []
UNRIPE_IDS = [0, 2, 4, 6, 8, 11, 12]
model_id = None
ALL_MODEL_IDS = list(range(13))
fruit_ids = ALL_MODEL_IDS
vegetable_ids = ALL_MODEL_IDS
COLOR_THRESHOLDS = {
    0: [(0, 20, 80, 255, 80, 255)],     # 未成熟苹果
    1: [(15, 51, 27, 64, 4, 42)],    # 成熟苹果
    2: [(37, 98, -34, -12, 20, 58)],  # 未成熟洋葱
    3: [(8, 49, 13, 47, -45, -1)],  # 成熟洋葱
    4: [(60, 92, -53, -30, 41, 65)],     # 未成熟梨子
    5: [(55, 94, -10, 1, 50, 72)],    # 成熟梨子
    6: [(20, 40, 100, 255, 100, 255)],  # 未成熟南瓜
    7: [(16, 39, 1, 54, 2, 67),(22, 56, 13, 127, -14, 61)],  # 成熟彩椒
    8: [(0, 20, 80, 255, 80, 255)],     # 未成熟彩椒
    9: [(26, 71, 21, 68, 28, 67)],    # 成熟南瓜
    10: [(21, 64, 11, 59, -20, 52)],  # 成熟西红柿
    11: [(20, 40, 100, 255, 100, 255)],  # 未成熟西红柿
    12: [(20, 40, 100, 255, 100, 255)],  # 未成熟西红柿
}
def detect_color(img, model_id):
    MD = 7
    threshold_list = COLOR_THRESHOLDS.get(model_id, None)
    if threshold_list is None:
        return None

    # 未成熟物体，只发ID，其他字段填0
    if model_id in UNRIPE_IDS:
        data_frame = bytearray([
            0xAF, MD, model_id,
            0x00, 0x00,  # cx
            0x00, 0x00,  # cy
            0x00,        # tec_s
            0x00, 0x00,
            0xFA
        ])
        uart.write(data_frame)
        time.sleep(0.05)
        print("Unripe ID sent:", [hex(b) for b in data_frame])
        return

    # 成熟：执行颜色识别和坐标提取
    blobs = img.find_blobs(threshold_list, False, x_stride=5, y_stride=5, pixels_threshold=3000, margin=True)
    if not blobs:
        return None

    max_blob = max(blobs, key=lambda b: b.pixels())
    img.draw_rectangle(max_blob.cx() - max_blob.w() // 2, max_blob.cy() - max_blob.h() // 2, max_blob.w(), max_blob.h(), color=(0, 255, 0), thickness=6, fill=False)
    img.draw_cross(max_blob.cx(), max_blob.cy())

    tec_cx = max_blob.cx()
    tec_cy = max_blob.cy()
    tec_s = int(max_blob.pixels() / 1200.0)

    if tec_s > 255:
        tec_s = 255

    cx_high = (tec_cx >> 8) & 0xFF
    cx_low = tec_cx & 0xFF
    cy_high = (tec_cy >> 8) & 0xFF
    cy_low = tec_cy & 0xFF

    data_frame = bytearray([
        0xAF, MD, model_id,
        cx_high, cx_low,
        cy_high, cy_low,
        tec_s,
        0x00, 0x00,
        0xFA
    ])
    uart.write(data_frame)
    time.sleep(0.05)
    print("Ripe data sent:", [hex(b) for b in data_frame])
    print("L:", tec_s)


# ---------------- 模型初始化 ----------------
def two_side_pad_param(input_size, output_size):
    ratio_w = output_size[0] / input_size[0]  # 宽度缩放比例
    ratio_h = output_size[1] / input_size[1]  # 高度缩放比例
    ratio = min(ratio_w, ratio_h)  # 取较小的缩放比例
    new_w = int(ratio * input_size[0])  # 新宽度
    new_h = int(ratio * input_size[1])  # 新高度
    dw = (output_size[0] - new_w) / 2  # 宽度差
    dh = (output_size[1] - new_h) / 2  # 高度差
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw - 0.1))
    return top, bottom, left, right, ratio


def read_deploy_config(config_path):
    # 打开JSON文件以进行读取deploy_config
    with open(config_path, "r") as json_file:
        try:
            # 从文件中加载JSON数据
            config = ujson.load(json_file)
        except ValueError as e:
            print("JSON 解析错误:", e)
    return config

root_path = "/sdcard/mp_deployment_source/"
config_path = root_path + "deploy_config.json"
deploy_conf = {}
deploy_conf = read_deploy_config(config_path)
kmodel_name = deploy_conf["kmodel_path"]
labels = deploy_conf["categories"]
confidence_threshold = deploy_conf["confidence_threshold"]
nms_threshold = deploy_conf["nms_threshold"]
img_size = deploy_conf["img_size"]
num_classes = deploy_conf["num_classes"]
ALL_MODEL_IDS = list(range(num_classes))
fruit_ids = ALL_MODEL_IDS
vegetable_ids = ALL_MODEL_IDS
color_four = get_colors(num_classes)
nms_option = deploy_conf["nms_option"]
model_type = deploy_conf["model_type"]
if model_type == "AnchorBaseDet":
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]
kmodel_frame_size = img_size
frame_size = [OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGHT]
strides = [8, 16, 32]

# 计算padding值
top, bottom, left, right, ratio = two_side_pad_param(frame_size, kmodel_frame_size)

kpu_inst = nn.kpu()
ai2d_inst = nn.ai2d()
kpu_inst.load_kmodel(root_path + kmodel_name)
ai2d_inst.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
ai2d_inst.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
ai2d_builder = ai2d_inst.build([1,3,OUT_RGB888P_HEIGHT,OUT_RGB888P_WIDTH], [1,3,img_size[0],img_size[1]])
ai2d_output_tensor = nn.from_numpy(np.ones((1,3,img_size[0],img_size[1]), dtype=np.uint8))

def get_most_common_id(buffer):
    count_dict = {}
    for item in buffer:
        count_dict[item] = count_dict.get(item, 0) + 1
    max_count = 0
    most_common = None
    for k, v in count_dict.items():
        if v > max_count:
            max_count = v
            most_common = k
    return most_common

def detection(sensor,present_area):
    global current_mode
    most_common_id = None
    next_mode = None

    rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2)
    if rgb888p_img.format() == image.RGBP888:
        ai2d_input = rgb888p_img.to_numpy_ref()
        ai2d_input_tensor = nn.from_numpy(ai2d_input)
        # 使用ai2d进行预处理
        ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)
        # 设置模型输入
        kpu_inst.set_input_tensor(0, ai2d_output_tensor)
        # 模型推理
        kpu_inst.run()
        # 获取模型输出
        results = []
        for i in range(kpu_inst.outputs_size()):
            out_data = kpu_inst.get_output_tensor(i)
            result = out_data.to_numpy()
            result = result.reshape((result.shape[0] * result.shape[1] * result.shape[2] * result.shape[3]))
            del out_data
            results.append(result)
        # 使用aicube模块封装的接口进行后处理
        det_boxes = aicube.anchorbasedet_post_process(
            results[0],
            results[1],
            results[2],
            kmodel_frame_size,
            frame_size,
            strides,
            num_classes,
            confidence_threshold,
            nms_threshold,
            anchors,
            nms_option,
        )
        min_area = 60000  # 根据实际情况设置这个阈值

        valid_boxes = sorted(
            [
                box for box in det_boxes
                if box[1] >= 0.65  # 置信度大于等于0.65

                and (box[4] - box[2]) * (box[5] - box[3]) >= min_area  # 面积大于等于min_area
            ],
            key=lambda x: x[1],  # 按照置信度排序
            reverse=True  # 降序排列
        )

        if len(valid_boxes) > 0:
            box = valid_boxes[0]
            class_id = box[0]
            score = box[1]
            x1, y1, x2, y2 = box[2], box[3], box[4], box[5]

            x1_disp = int(x1 * DETECT_WIDTH // OUT_RGB888P_WIDTH)
            y1_disp = int(y1 * DETECT_HEIGHT // OUT_RGB888P_HEIGHT)
            x2_disp = int(x2 * DETECT_WIDTH // OUT_RGB888P_WIDTH)
            y2_disp = int(y2 * DETECT_HEIGHT // OUT_RGB888P_HEIGHT)
            x_center = int((x1_disp + x2_disp) / 2)
            y_center = int((y1_disp + y2_disp) / 2)

            track_buffer.append(class_id)
            if len(track_buffer) > 20:
                track_buffer.pop(0)
                if track_buffer.count(12)>=5:
                    most_common_id = 12
                else:
                    most_common_id = get_most_common_id(track_buffer)
                print(most_common_id)
                if present_area in ("a", "c") and most_common_id in vegetable_ids:
                    next_mode = "color"
                elif present_area in ("b", "d") and most_common_id in fruit_ids:
                    next_mode = "color"
                else:
                    print("检测类别不符合该区域要求，忽略切换")
                    most_common_id = None  # 避免后续颜色识别出错

               # print((box[4] - box[2]) * (box[5] - box[3]))
                print("切换模式:", next_mode, "检测类别ID:", most_common_id)
                track_buffer.clear()

        return valid_boxes, most_common_id, next_mode

# ---------------- 串口指令与封装 ----------------
def check_uart_command():
    while uart.any() >= 1:
        b = uart.read(1)
        if b[0] != 0xAA:
            continue
        if uart.any() < 3:
            return None
        if uart.read(1)[0] != 0x55:
            continue
        cmd = uart.read(1)[0]
        data_area = uart.read(1)[0]
        area_map = {0x0A: "a", 0x0B: "b", 0x0C: "c"}
        area = area_map.get(data_area, None)
        if area is None:
            area = "a"
        if cmd == 0x01: return "stop", area
        elif cmd == 0x02: return "QR", area
        elif cmd == 0x03: return "model", area
        elif cmd == 0x04: return "color", area
        else: return None
    return None

def handle_uart_command(result):
    global current_mode, present_area, model_id
    if not result:
        return

    cmd, area = result
    if cmd == "stop":
        current_mode = None
        present_area = None
        model_id = None
        track_buffer.clear()
        print("vision stopped")
    else:
        # 通用识别：area 只作为旧协议兼容字段保留，不再决定允许识别的类别。
        current_mode = cmd
        current_mode = cmd
        present_area = area
        model_id = None
        track_buffer.clear()
        print("mode:", current_mode, "area ignored:", present_area)

def transform_order(list_informer):
    MD = 2
    while len(list_informer) < 8:
        list_informer.append(0x00)
    return [0xAF, MD] + list_informer[:8] + [0xFA]

def transform_kind(list_informer):
    MD = 3
    mapping = {
        "苹果": 0x01,
        "洋葱": 0x03,
        "梨子": 0x05,
        "辣椒": 0x07,
        "南瓜": 0x09,
        "西红柿": 0x0A
    }

    transformed = [mapping.get(item, 0x00) for item in list_informer]
    while len(transformed) < 8:
        transformed.append(0x00)
    return [0xAF, MD] + transformed[:8] + [0xFA]


# ---------------- QR识别 ----------------
def detect_and_draw_qrcodes(img, area):
    img_gray = img.to_grayscale(copy=True)
    code_list = img_gray.find_qrcodes()
    if not code_list:
        return

    code = code_list[0]
    rect = code.rect()
    payload = code.payload().strip().split('\n')
    img.draw_rectangle(rect, color=(255, 0, 0), thickness=5)
    img.draw_string_advanced(rect[0], rect[1], 32, code.payload(), color=(255, 255, 255))

    try:
        print("识别内容：", payload)

        kind_list = payload[:8]  # 默认前8行是种类
        order_list = []

        # 如果有第9行，并且是用逗号分隔的数字序列（如4,3,1,10,...）
        if len(payload) >= 9 and ',' in payload[8]:
            try:
                order_list = [int(x.strip()) for x in payload[8].split(',') if x.strip().isdigit()]
                while len(order_list) < 8:
                    order_list.append(0x00)
                print("动作顺序：", transform_order(order_list))
                uart.write(bytes(transform_order(order_list)))
                time.sleep(0.1)
            except Exception as e:
                print("动作顺序解析失败:", e)

        # 种类处理（补足8项）
        cleaned_kinds = [item.strip() for item in kind_list if item.strip() != '']
        uart.write(bytes(transform_kind(cleaned_kinds)))
        print("种类数据:", transform_kind(cleaned_kinds))

    except Exception as e:
        print("二维码处理异常:", e)



# ---------------- 主程序 ----------------
try:
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    sensor.set_framesize(width=OUT_RGB888P_WIDTH, height=OUT_RGB888P_HEIGHT, chn=CAM_CHN_ID_2)
    sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)

    Display.init(Display.VIRT, width=DETECT_WIDTH, height=DETECT_HEIGHT, fps=100)
    MediaManager.init()
    sensor.run()
    fps = time.clock()
    if debug_mode == True:
        current_mode = debug_current_mode
        present_area = debug_present_area

    while True:

        if debug_mode == False:
            result = check_uart_command()
            handle_uart_command(result)
            result = None
            if result:
                cmd, area = result
                if cmd == "stop":
                    current_mode = None
                    present_area = None
                    model_id = None
                    track_buffer.clear()
                    print("已停止，所有状态已清零")
                else:
                    current_mode, present_area = cmd, area
                    print("模式:", current_mode, "区域:", present_area)

        img = sensor.snapshot()
        if current_mode == "QR":
            detect_and_draw_qrcodes(img, present_area)
        elif current_mode == "model":
            det_boxes, model_id, next_mode = detection(sensor, present_area)
            if next_mode:  # 如果检测到目标，并判断可切换为 color 模式
                current_mode = next_mode
            # 绘制结果
            if det_boxes:
                for det_boxe in det_boxes:
                    x1, y1, x2, y2 = det_boxe[2], det_boxe[3], det_boxe[4], det_boxe[5]
                    x = int(x1 * DETECT_WIDTH // OUT_RGB888P_WIDTH)
                    y = int(y1 * DETECT_HEIGHT // OUT_RGB888P_HEIGHT)
                    w = int((x2 - x1) * DETECT_WIDTH // OUT_RGB888P_WIDTH)
                    h = int((y2 - y1) * DETECT_HEIGHT // OUT_RGB888P_HEIGHT)
                    img.draw_rectangle(x, y, w, h, color=color_four[det_boxe[0]][1:],thickness=3)
                    text = labels[det_boxe[0]] + " " + str(round(det_boxe[1], 2))
                    img.draw_string_advanced(x, y - 50, 36, text, color=color_four[det_boxe[0]][1:])

        elif current_mode == "color" and model_id is not None:
            detect_color(img,model_id)



        img.draw_string_advanced(10, 10, 32, str(fps.fps()), color=(255, 0, 0))
        Display.show_image(img)
        gc.collect()

except Exception as e:
    print("程序异常:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    MediaManager.deinit()
    uart.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
