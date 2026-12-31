#!/usr/bin/env python3
"""
MC02 智能搬运车上位机视觉程序（C100 相机 + OpenCV + STM32 USART1 921600 8N1）

协议严格对应 MC02/User_File/Vision/:
  主控 -> 上位机 (4B): [0x66, cmd, target, (cmd + target) & 0xFF]
    cmd=0x00: IDLE 空闲
    cmd=0x01: QR_CODE 扫码 -> 回 0x01(9B 顺序) + 20ms + 0x08(9B 颜色)
    cmd=0x02: MATERIAL_TRAY 物料盘中心 -> 回 0x02(7B 大端 X,Y)
    cmd=0x03: MATERIAL 单色物料(target=0..5) -> 回 0x03(8B color + 大端 X,Y)
    cmd=0x04: COLOR_RING 色环校准 -> 回 0x05(7B 大端 X,Y)

依赖安装:
  pip install opencv-python numpy pyserial
"""

import re
import struct
import time
import cv2
import numpy as np
import serial

# ==================== 硬件与运行配置 ====================

SERIAL_PORT      = "COM3"   # Windows: "COMx"; Linux: "/dev/ttyUSB0" 或 "/dev/ttyAMA0"
BAUD_RATE        = 921600
CAM_MAIN_INDEX   = 0        # C100 相机索引（识别物料 / 物料盘 / 色环）
CAM_QR_INDEX     = 1        # 花雀相机索引（专门识别二维码）
FRAME_W          = 800
FRAME_H          = 600
QR_FRAME_W       = 640
QR_FRAME_H       = 480
TARGET_X         = 400      # 与 Main_task.c 视觉目标中心一致
TARGET_Y         = 300
TX_HZ            = 30.0     # 坐标回传频率 (Hz)
SHOW_WINDOW      = True     # 无桌面环境(SSH)时改为 False

# ==================== 颜色枚举（与 visual_unpack.h 一致） ====================

COLOR_RED        = 0
COLOR_YELLOW     = 1
COLOR_BLUE       = 2
COLOR_GREEN      = 3
COLOR_BLACK      = 4
COLOR_LIGHT_BLUE = 5

COLOR_NAMES = {
    COLOR_RED:        "RED",
    COLOR_YELLOW:     "YELLOW",
    COLOR_BLUE:       "BLUE",
    COLOR_GREEN:      "GREEN",
    COLOR_BLACK:      "BLACK",
    COLOR_LIGHT_BLUE: "LIGHT_BLUE",
}

# HSV 阈值表（OpenCV: H 0-179, S 0-255, V 0-255），每个颜色支持多段区间（如红色跨 0°）
# 黄色已填入 C100 实测阈值，其余颜色按现场光照微调即可
HSV_THRESHOLDS = {
    COLOR_RED:        [([0, 80, 80], [10, 255, 255]), ([170, 80, 80], [179, 255, 255])],
    COLOR_YELLOW:     [([16, 31, 153], [31, 255, 255])],
    COLOR_BLUE:       [([100, 80, 60], [124, 255, 255])],
    COLOR_GREEN:      [([35, 60, 60], [85, 255, 255])],
    COLOR_BLACK:      [([0, 0, 0], [179, 255, 50])],
    COLOR_LIGHT_BLUE: [([86, 60, 100], [99, 255, 255])],
}

MIN_BLOCK_AREA = 600        # 物料最小轮廓面积 (px^2)
MIN_RING_AREA  = 1200       # 色环最小轮廓面积 (px^2)

# ==================== 协议命令码 ====================

CMD_IDLE          = 0x00
CMD_QR_CODE       = 0x01
CMD_MATERIAL_TRAY = 0x02
CMD_MATERIAL      = 0x03
CMD_COLOR_RING    = 0x04

KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


# ==================== 串口协议收发 ====================

class VisionLink:
    def __init__(self, port: str, baud: int):
        self.ser = serial.Serial(port, baud, timeout=0.002)
        self.rx_buf = bytearray()

    def close(self):
        self.ser.close()

    def poll_requests(self):
        """解析主控发来的 4 字节请求帧，返回所有合法 (cmd, target) 列表"""
        events = []
        n = self.ser.in_waiting
        if n > 0:
            self.rx_buf.extend(self.ser.read(n))

        while len(self.rx_buf) >= 4:
            if self.rx_buf[0] != 0x66:
                self.rx_buf.pop(0)
                continue
            cmd, target, chk = self.rx_buf[1], self.rx_buf[2], self.rx_buf[3]
            if ((cmd + target) & 0xFF) == chk:
                del self.rx_buf[:4]
                events.append((cmd, target))
            else:
                self.rx_buf.pop(0)
        return events

    def send_qr(self, order6, color6):
        """分两帧发送 12 位任务码，间隔 20 ms 防止 STM32 USART1 DMA 粘包"""
        f_order = bytes([0x66, 0x01, *order6, 0x77])
        f_color = bytes([0x66, 0x08, *color6, 0x77])
        self.ser.write(f_order)
        self.ser.flush()
        time.sleep(0.02)
        self.ser.write(f_color)
        self.ser.flush()

    def send_tray_center(self, x: int, y: int):
        """0x02 物料盘中心 (7B 大端 int16)"""
        self.ser.write(struct.pack(">BBhhB", 0x66, 0x02, int(x), int(y), 0x77))

    def send_block_pos(self, color: int, x: int, y: int):
        """0x03 指定颜色物料坐标 (8B color + 大端 int16)"""
        self.ser.write(struct.pack(">BBBhhB", 0x66, 0x03, int(color), int(x), int(y), 0x77))

    def send_ring_center(self, x: int, y: int):
        """0x05 色环校准坐标 (7B 大端 int16)"""
        self.ser.write(struct.pack(">BBhhB", 0x66, 0x05, int(x), int(y), 0x77))


# ==================== 视觉识别算法 ====================

def build_color_mask(hsv, color: int):
    ranges = HSV_THRESHOLDS.get(color, [])
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in ranges:
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    return mask


def detect_color_block(frame, color: int):
    """识别指定颜色的最大物料块，返回 (cx, cy, contour) 或 None"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = build_color_mask(hsv, color)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    best = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(best) < MIN_BLOCK_AREA:
        return None
    m = cv2.moments(best)
    if m["m00"] <= 0:
        return None
    return int(m["m10"] / m["m00"]), int(m["m01"] / m["m00"]), best


def detect_color_ring(frame):
    """识别红/绿/蓝色环组合中的主色环（或绿色中环）中心，返回 (cx, cy, contour) 或 None"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # 优先以绿色中环为对准基准（若视野无绿环则退化为红/绿/蓝最大色环）
    for color_list in ([COLOR_GREEN], [COLOR_RED, COLOR_GREEN, COLOR_BLUE]):
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for c in color_list:
            mask = cv2.bitwise_or(mask, build_color_mask(hsv, c))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            continue
        best = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(best) >= MIN_RING_AREA:
            (cx, cy), _ = cv2.minEnclosingCircle(best)
            return int(round(cx)), int(round(cy)), best
    return None


def detect_material_tray(frame):
    """识别物料盘圆心（霍夫圆检测），返回 (cx, cy, radius) 或 None"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (9, 9), 2)
    circles = cv2.HoughCircles(
        blur, cv2.HOUGH_GRADIENT, dp=1.2, minDist=120,
        param1=100, param2=45, minRadius=80, maxRadius=260
    )
    if circles is None:
        return None
    cx, cy, r = circles[0][0]
    return int(round(cx)), int(round(cy)), int(round(r))


def parse_qr_12digits(text: str):
    """解析 12 位任务码字符串，返回 (order[6], color[6]) 或 None
    支持格式示例: '123+123+456+321' -> order=[1,2,3,4,5,6], color=[1,2,3,3,2,1]
    """
    digits = [int(ch) for ch in re.findall(r"\d", text)]
    if len(digits) == 12:
        order6 = digits[0:3] + digits[6:9]
        color6 = digits[3:6] + digits[9:12]
        return order6, color6
    if len(digits) == 6:
        return digits, digits
    return None


# ==================== 主循环 ====================

def main():
    link = VisionLink(SERIAL_PORT, BAUD_RATE)

    # 1. C100 主相机（物料 / 物料盘 / 色环）
    cap_main = cv2.VideoCapture(CAM_MAIN_INDEX)
    cap_main.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap_main.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)

    # 2. 花雀二维码相机（未接入时自动回退到主相机，防止崩溃）
    cap_qr = cv2.VideoCapture(CAM_QR_INDEX)
    if cap_qr.isOpened():
        cap_qr.set(cv2.CAP_PROP_FRAME_WIDTH, QR_FRAME_W)
        cap_qr.set(cv2.CAP_PROP_FRAME_HEIGHT, QR_FRAME_H)
    else:
        print(f"[WARN] 花雀相机(index={CAM_QR_INDEX})未打开，扫码模式将临时回退到 C100")
        cap_qr.release()
        cap_qr = None

    qr_detector = cv2.QRCodeDetector()
    mode = CMD_IDLE
    req_color = COLOR_YELLOW
    tx_interval = 1.0 / TX_HZ
    last_tx = 0.0
    qr_sent = False

    print(f"[HOST] Started on {SERIAL_PORT} @ {BAUD_RATE}, C100={CAM_MAIN_INDEX}, QR={CAM_QR_INDEX}")
    print("[HOST] Hotkeys: 0=IDLE  1=QR  2=TRAY  3=YELLOW  4=RING  ESC=QUIT")

    try:
        while True:
            # 1. 处理 STM32 请求
            for cmd, target in link.poll_requests():
                mode = cmd
                if cmd == CMD_MATERIAL and target in HSV_THRESHOLDS:
                    req_color = target
                if cmd == CMD_QR_CODE:
                    qr_sent = False
                print(f"[STM32] cmd=0x{cmd:02X}, target={target}")

            # 2. 按模式选相机取流：扫码用花雀，其余用 C100
            active_cap = cap_qr if (mode == CMD_QR_CODE and cap_qr is not None) else cap_main
            ret, frame = active_cap.read()
            if not ret:
                time.sleep(0.005)
                continue

            now = time.monotonic()
            can_tx = (now - last_tx) >= tx_interval
            status_text = f"MODE: 0x{mode:02X}"

            # 3. 按当前模式执行识别并回传
            if mode == CMD_QR_CODE and not qr_sent:
                text, pts, _ = qr_detector.detectAndDecode(frame)
                status_text = "MODE: QR"
                if text:
                    parsed = parse_qr_12digits(text)
                    if parsed is not None:
                        order6, color6 = parsed
                        link.send_qr(order6, color6)
                        qr_sent = True
                        print(f"[TX QR] text='{text}' -> order={order6}, color={color6}")

            elif mode == CMD_MATERIAL:
                status_text = f"MODE: BLOCK({COLOR_NAMES.get(req_color, req_color)})"
                res = detect_color_block(frame, req_color)
                if res is not None:
                    cx, cy, cnt = res
                    if can_tx:
                        link.send_block_pos(req_color, cx, cy)
                        last_tx = now
                    cv2.drawContours(frame, [cnt], -1, (0, 255, 255), 2)
                    cv2.circle(frame, (cx, cy), 6, (0, 255, 0), -1)
                    cv2.putText(frame, f"({cx},{cy}) d=({cx-TARGET_X},{cy-TARGET_Y})",
                                (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

            elif mode == CMD_MATERIAL_TRAY:
                status_text = "MODE: TRAY"
                res = detect_material_tray(frame)
                if res is not None:
                    cx, cy, r = res
                    if can_tx:
                        link.send_tray_center(cx, cy)
                        last_tx = now
                    cv2.circle(frame, (cx, cy), r, (255, 200, 0), 2)
                    cv2.circle(frame, (cx, cy), 6, (0, 255, 0), -1)
                    cv2.putText(frame, f"({cx},{cy})", (cx + 8, cy - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

            elif mode == CMD_COLOR_RING:
                status_text = "MODE: RING"
                res = detect_color_ring(frame)
                if res is not None:
                    cx, cy, cnt = res
                    if can_tx:
                        link.send_ring_center(cx, cy)
                        last_tx = now
                    cv2.drawContours(frame, [cnt], -1, (255, 0, 255), 2)
                    cv2.circle(frame, (cx, cy), 6, (0, 255, 0), -1)
                    cv2.putText(frame, f"({cx},{cy})", (cx + 8, cy - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

            # 4. 可视化预览与本地调试快捷键
            if SHOW_WINDOW:
                cv2.drawMarker(frame, (TARGET_X, TARGET_Y), (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
                cv2.putText(frame, status_text, (12, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2)
                cv2.imshow("MC02 Vision Host", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == 27:
                    break
                elif key == ord("0"):
                    mode = CMD_IDLE
                elif key == ord("1"):
                    mode, qr_sent = CMD_QR_CODE, False
                elif key == ord("2"):
                    mode = CMD_MATERIAL_TRAY
                elif key == ord("3"):
                    mode, req_color = CMD_MATERIAL, COLOR_YELLOW
                elif key == ord("4"):
                    mode = CMD_COLOR_RING
    finally:
        cap_main.release()
        if cap_qr is not None:
            cap_qr.release()
        link.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
