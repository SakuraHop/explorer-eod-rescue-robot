import gc
import time
import os

import aicube
import image
import nncase_runtime as nn
import ujson
import ulab.numpy as np
from libs.PipeLine import ScopedTiming
from libs.Utils import *
from media.display import *
from media.media import *
from media.sensor import *
from machine import UART
from machine import FPIOA
import struct

fpioa = FPIOA()

# 协议格式定义
HEADER1 = 0xA3
HEADER2 = 0xB3
FOOTER  = 0xC3

fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)

serial = UART(UART.UART2, 115200)

display_mode = "hdmi"
if display_mode == "lcd":
    DISPLAY_WIDTH = ALIGN_UP(800, 16)
    DISPLAY_HEIGHT = 480
else:
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080

OUT_RGB888P_WIDTH = ALIGN_UP(640, 16)
OUT_RGB888P_HEIGH = 360

root_path = "/sdcard/mp_deployment_source/"
config_path = root_path + "deploy_config.json"
deploy_conf = {}
debug_mode = 1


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
    right = int(round(dw + 0.1))
    return top, bottom, left, right, ratio


def read_deploy_config(config_path):
    with open(config_path, "r") as json_file:
        return ujson.load(json_file)


def valid_box(box, labels):
    return (box is not None and len(box) >= 6 and isinstance(box[0], int)
            and 0 <= box[0] < len(labels) and 0.0 <= box[1] <= 1.0
            and box[4] > box[2] and box[5] > box[3])


def rescue_packet(detections, labels, frame_width):
    """Use the fixed 1920-wide calibration even when displaying on the LCD."""
    order = ("cylinder", "cone", "waist drum")
    centers = [0, 0, 0]
    scores = [-1.0, -1.0, -1.0]
    for box in detections or ():
        if not valid_box(box, labels) or box[4] <= 0 or box[2] >= frame_width:
            continue
        label = labels[box[0]]
        if label not in order:
            continue
        idx = order.index(label)
        if box[1] > scores[idx]:
            left = int(box[2] * 1920 // frame_width)
            width = int((box[4] - box[2]) * 1920 // frame_width)
            centers[idx] = max(1, min(1919, left + width // 2))
            scores[idx] = box[1]
    return struct.pack("<2B3H1B", HEADER1, HEADER2, centers[0], centers[1], centers[2], FOOTER)


def detection():
    print("det_infer start")
    # 使用json读取内容初始化部署变量
    deploy_conf = read_deploy_config(config_path)
    kmodel_name = deploy_conf["kmodel_path"]
    labels = deploy_conf["categories"]
    confidence_threshold = deploy_conf["confidence_threshold"]
    nms_threshold = deploy_conf["nms_threshold"]
    img_size = deploy_conf["img_size"]
    num_classes = deploy_conf["num_classes"]
    color_four = get_colors(num_classes)
    nms_option = deploy_conf["nms_option"]
    model_type = deploy_conf["model_type"]
    if model_type != "AnchorBaseDet":
        raise ValueError("Expected an AnchorBaseDet model")
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]
    if any(name not in labels for name in ("cylinder", "cone", "waist drum")):
        raise ValueError("Missing rescue model classes")
    kmodel_frame_size = img_size
    frame_size = [OUT_RGB888P_WIDTH, OUT_RGB888P_HEIGH]
    strides = [8, 16, 32]

    # 计算padding值
    top, bottom, left, right, ratio = two_side_pad_param(frame_size, kmodel_frame_size)

    # 初始化kpu
    kpu = nn.kpu()
    kpu.load_kmodel(root_path + kmodel_name)
    # 初始化ai2d
    ai2d = nn.ai2d()
    ai2d.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)
    ai2d.set_pad_param(True, [0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
    ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
    ai2d_builder = ai2d.build(
        [1, 3, OUT_RGB888P_HEIGH, OUT_RGB888P_WIDTH], [1, 3, kmodel_frame_size[1], kmodel_frame_size[0]]
    )
    # 初始化并配置sensor
    sensor = Sensor()
    sensor.reset()
    # 设置镜像
    sensor.set_hmirror(False)
    # 设置翻转
    sensor.set_vflip(False)
    # 通道0直接给到显示VO，格式为YUV420
    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
    # 通道2给到AI做算法处理，格式为RGB888
    sensor.set_framesize(width=OUT_RGB888P_WIDTH, height=OUT_RGB888P_HEIGH, chn=CAM_CHN_ID_2)
    sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
    # 绑定通道0的输出到vo
    sensor_bind_info = sensor.bind_info(x=0, y=0, chn=CAM_CHN_ID_0)
    Display.bind_layer(**sensor_bind_info, layer=Display.LAYER_VIDEO1)
    if display_mode == "lcd":
        # 设置为ST7701显示，默认800x480
        Display.init(Display.ST7701, to_ide=True)
    else:
        # 设置为LT9611显示，默认1920x1080
        Display.init(Display.LT9611, to_ide=True)
    # 创建OSD图像
    osd_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)
    # media初始化
    MediaManager.init()
    # 启动sensor
    sensor.run()
    rgb888p_img = None
    ai2d_input_tensor = None
    data = np.ones((1, 3, kmodel_frame_size[1], kmodel_frame_size[0]), dtype=np.uint8)
    ai2d_output_tensor = nn.from_numpy(data)
    try:
        while True:
            with ScopedTiming("total", debug_mode > 0):
                rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2)
                if rgb888p_img.format() == image.RGBP888:
                    ai2d_input = rgb888p_img.to_numpy_ref()
                    ai2d_input_tensor = nn.from_numpy(ai2d_input)
                    # 使用ai2d进行预处理
                    ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)
                    # 设置模型输入
                    kpu.set_input_tensor(0, ai2d_output_tensor)
                    # 模型推理
                    kpu.run()
                    # 获取模型输出
                    results = []
                    for i in range(kpu.outputs_size()):
                        out_data = kpu.get_output_tensor(i)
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
                    # An empty result is a fresh observation, not a silent link.
                    serial.write(rescue_packet(det_boxes, labels, OUT_RGB888P_WIDTH))
                    osd_img.clear()
                    for box in det_boxes or ():
                        if not valid_box(box, labels) or box[0] >= len(color_four):
                            continue
                        x1, y1, x2, y2 = box[2], box[3], box[4], box[5]
                        x = max(0, int(x1 * DISPLAY_WIDTH // OUT_RGB888P_WIDTH))
                        y = max(0, int(y1 * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH))
                        w = min(DISPLAY_WIDTH, int(x2 * DISPLAY_WIDTH // OUT_RGB888P_WIDTH)) - x
                        h = min(DISPLAY_HEIGHT, int(y2 * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH)) - y
                        if w <= 0 or h <= 0:
                            continue
                        color = color_four[box[0]][1:]
                        text = labels[box[0]] + " " + str(round(box[1], 2))
                        osd_img.draw_rectangle(x, y, w, h, color=color)
                        osd_img.draw_string_advanced(x, max(0, y - 40), 32, text, color=color)

                    Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
                    gc.collect()
                rgb888p_img = None
    finally:
        sensor.stop()
        Display.deinit()
        MediaManager.deinit()
        gc.collect()
        time.sleep(1)
        nn.shrink_memory_pool()


if __name__ == "__main__":
    detection()
