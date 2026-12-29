import sensor, image, time, pyb, struct

# 初始化摄像头
sensor.reset()
sensor.set_pixformat(sensor.RGB565)  # 彩色
sensor.set_framesize(sensor.QVGA)    # 320x240
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)          # 关闭自动增益
sensor.set_auto_whitebal(False)      # 关闭自动白平衡
sensor.set_vflip(True)
sensor.set_hmirror(True)

clock = time.clock()

center_list = []

# ROI：图像上方 320x180 识别区域
roi_w, roi_h, roi_x, roi_y = 320, 180, 0, 0
roi = (roi_x, roi_y, roi_w, roi_h)

# 串口
uart = pyb.UART(3, 115200, timeout_char=1000)   # TX=Pin(P4), RX=Pin(P5) (OpenMV H7)

# 协议格式
HEADER1 = 0xA3
HEADER2 = 0xB3
FOOTER  = 0xC3

# 阈值（OpenMV LAB 格式：L, A, B）
red_threshold   = (15, 65, 20, 70, -20, 47)
green_threshold = (20, 80, -60, -15, -10, 55)
blue_threshold  = (35, 70, -25, 0, -40, -20)

#red_threshold   = (37, 65, 60, 85, 40, 65)
#green_threshold = (30, 85, -65, -15, 20, 66)
#blue_threshold  = (35, 65, 0, 39, -85, -50)

while True:
    clock.tick()
    img = sensor.snapshot()

    # 初始化
    red_x = red_y = red_r = 0
    green_x = green_y = green_r = 0
    blue_x = blue_y = blue_r = 0
    # --- 红色 ---
    red_blobs = img.find_blobs([red_threshold], roi = roi, area_threshold=5000, pixels_threshold=5000)
    if red_blobs:
        red_blob = max(red_blobs, key=lambda b: b.pixels())
        red_x, red_y = red_blob.cx(), red_blob.cy()

    # --- 绿色 ---
    green_blobs = img.find_blobs([green_threshold], roi = roi, area_threshold=5000, pixels_threshold=5000)
    if green_blobs:
        green_blob = max(green_blobs, key=lambda b: b.pixels())
        green_x, green_y = green_blob.cx(), green_blob.cy()


    # --- 蓝色 ---
    blue_blobs = img.find_blobs([blue_threshold], roi = roi, area_threshold=5000, pixels_threshold=5000)
    if blue_blobs:
        blue_blob = max(blue_blobs, key=lambda b: b.pixels())
        blue_x, blue_y = blue_blob.cx(), blue_blob.cy()

    # 打包数据（限制在 0~255）。
    # STM32 USART1 接收格式：
    # A3 B3 RED_X GREEN_X BLUE_X RED_Y GREEN_Y BLUE_Y C3
    packet = struct.pack(
        "9B",
        HEADER1, HEADER2,
        max(0, min(red_x, 255)),
        max(0, min(green_x, 255)),
        max(0, min(blue_x, 255)),
        max(0, min(red_y, 255)),
        max(0, min(green_y, 255)),
        max(0, min(blue_y, 255)),
        FOOTER
    )

    uart.write(packet)

    # Draw overlays only after all colour measurements.
    img.draw_rectangle(roi_x, roi_y, roi_w, roi_h, color=(255,0,0), thickness=1)
    if red_blobs:
        img.draw_cross(red_x, red_y, color=(255,0,0), size=8)
    if green_blobs:
        img.draw_cross(green_x, green_y, color=(0,255,0), size=8)
    if blue_blobs:
        img.draw_cross(blue_x, blue_y, color=(0,0,255), size=8)
