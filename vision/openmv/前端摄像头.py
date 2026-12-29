import sensor, image, pyb, struct, time

# 初始化串口
uart = pyb.UART(3, 115200, timeout_char=1000)

# 协议格式
HEADER1 = 0xA3
HEADER2 = 0xB3
FOOTER  = 0xC3

# 阈值
#red_threshold   = (15, 45, 20, 61, 7, 47)
#green_threshold = (30, 60, -60, -15, 5, 55)
#blue_threshold  = (35, 70, -25, 0, -40, -20)
red_threshold   = (15, 50, 20, 70, 0, 47)      #根据自身阈值情况进行调整，可使用自带阈值编译器
green_threshold = (30, 60, -60, -15, -10, 55)
blue_threshold  = (35, 70, -25, 0, -40, -20)

# 模式：0=二维码模式，1=颜色检测模式
mode = 0

def task_packet(payload):
    """Only the 27 competition codes may enter the fixed-size UART stream."""
    if not isinstance(payload, str) or len(payload) != 3:
        return None
    for ch in payload:
        if ch not in "123":
            return None
    return struct.pack("6B", HEADER1, HEADER2, int(payload[0]), int(payload[1]), int(payload[2]), FOOTER)


# 摄像头初始化函数
def init_sensor():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_vflip(True)
    sensor.set_hmirror(True)
    sensor.skip_frames(30)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)

init_sensor()
clock = time.clock()

while True:
    clock.tick()
    img = sensor.snapshot()

    # --- 串口命令切换 ---
    if uart.any():
        cmd = uart.read(1)
        if cmd and cmd[0] in (0, 1):
            mode = cmd[0]

    # --- 模式0：二维码识别 ---
    if mode == 0:
        for code in img.find_qrcodes():
            packet = task_packet(code.payload())
            if packet is not None:
                uart.write(packet)
                break

    # --- 模式1：小球检测 ---
    elif mode == 1:

        red_x = red_y = red_r = 0
        green_x = green_y = green_r = 0
        blue_x = blue_y = blue_r = 0

        # 红色
        red_blobs = img.find_blobs([red_threshold], area_threshold=2000, pixels_threshold=2000)
        if red_blobs:
            red_blob = max(red_blobs, key=lambda b: b.pixels())
            red_x, red_y = red_blob.cx(), red_blob.cy()

        # 绿色
        green_blobs = img.find_blobs([green_threshold], area_threshold=2000, pixels_threshold=2000)
        if green_blobs:
            green_blob = max(green_blobs, key=lambda b: b.pixels())
            green_x, green_y = green_blob.cx(), green_blob.cy()

        # 蓝色
        blue_blobs = img.find_blobs([blue_threshold], area_threshold=2000, pixels_threshold=2000)
        if blue_blobs:
            blue_blob = max(blue_blobs, key=lambda b: b.pixels())
            blue_x, blue_y = blue_blob.cx(), blue_blob.cy()

        # 打包数据
        packet = struct.pack(
            "6B",
            HEADER1, HEADER2,
            max(0, min(red_x, 255)),
            max(0, min(green_x, 255)),
            max(0, min(blue_x, 255)),
            FOOTER
        )
        uart.write(packet)

        # Draw overlays only after all colour measurements.
        if red_blobs:
            img.draw_cross(red_x, red_y, color=(255,0,0), size=8)
        if green_blobs:
            img.draw_cross(green_x, green_y, color=(0,255,0), size=8)
        if blue_blobs:
            img.draw_cross(blue_x, blue_y, color=(0,0,255), size=8)
