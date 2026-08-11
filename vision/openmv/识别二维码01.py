import sensor, image, pyb, struct

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_vflip(True)
sensor.set_hmirror(True)
sensor.skip_frames(30)
sensor.set_auto_gain(False)

uart = pyb.UART(3, 115200, timeout_char=1000)

HEADER1 = 0xA3
HEADER2 = 0xB3
FOOTER  = 0xC3

while True:
    img = sensor.snapshot()
    for code in img.find_qrcodes():
        payload_str = code.payload()   # 比如 "111"
        print("QR Code Payload:", payload_str)

        # 把 "111" 的每个字符转成数值
        payload_bytes = [int(ch) for ch in payload_str]

        # 拼包
        packet = bytearray([HEADER1, HEADER2] + payload_bytes + [FOOTER])

        uart.write(packet)
        print("Send:", [hex(b) for b in packet])
