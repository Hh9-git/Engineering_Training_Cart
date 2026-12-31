# QR 二维码任务模块使用说明

本模块位于 `User_File/Vision/QR.c` / `QR.h`，用于与视觉板通过串口完成 12 位任务码（6 位顺序 + 6 位颜色）的请求、解包与串口屏同步显示。

---

## 1. 硬件与串口参数
- **串口外设**：`USART1`（`PA9` TX / `PA10` RX）
- **波特率与格式**：`921600` bps，8 位数据位，无校验，1 位停止位（8N1）
- **接收方式**：`DMA1_Stream3` (`HAL_UARTEx_ReceiveToIdle_DMA`)

---

## 2. 通信协议

### 2.1 主控 → 视觉板（4 字节）
帧格式：`[0x66, cmd, target, cmd + target]`

| 功能 | 十六进制帧 | 说明 |
| :--- | :--- | :--- |
| 请求扫码 | `66 01 00 01` | `QR_WaitTaskCode()` 期间每 200 ms 发送一次 |
| 切回空闲 | `66 00 00 00` | 收齐两帧或超时后发送，通知视觉板停止回传 |

### 2.2 视觉板 → 主控（每帧 9 字节）
帧格式：`[0x66, 功能码, d0, d1, d2, d3, d4, d5, 0x77]`

| 功能码 | 含义 | 存储位置 | 有效标志 |
| :--- | :--- | :--- | :--- |
| `0x01` | 6 位颜色数据（1~6） | `QR_Task.color[0..5]` | `QR_Task.color_valid = 1` |
| `0x08` | 6 位放置顺序（1~3） | `QR_Task.order[0..5]` | `QR_Task.order_valid = 1` |

> **注意事项**：
> 1. 两帧（`0x01` 与 `0x08`）之间**至少间隔 10~20 ms** 发送，避免 `USART1` DMA 空闲中断一次收到 18 字节导致粘包被拒收；
> 2. 使用串口助手调试时务必**关闭“发送新行 / 自动加换行符”**，避免末尾多出 `0x0A` 导致帧尾校验（`0x77`）失败。

---

## 3. 代码接口与调用示例

### 数据结构（`QR.h`）
```c
typedef struct
{
    uint8_t color[6];       // 0x01：6 位颜色（1~6）
    uint8_t order[6];       // 0x08：6 位放置顺序（1~3）
    uint8_t color_valid;    // 颜色帧有效标志
    uint8_t order_valid;    // 顺序帧有效标志
} QR_Task_t;

extern QR_Task_t QR_Task;
```

### 常用接口
- `void QR_Init(void);`：清零 `QR_Task` 缓存与有效标志。
- `uint8_t QR_WaitTaskCode(uint32_t timeout_ms);`：清空旧缓存并每 200 ms 发送扫码请求，直到 `order_valid` 与 `color_valid` **两帧均就绪**或超时，结束后自动发送空闲指令 `66 00 00 00`。

### 任务中调用示例
```c
if (QR_WaitTaskCode(5000U))
{
    // 12 位任务码已存放在 QR_Task.order[0..5] 与 QR_Task.color[0..5]
}
```

---

## 4. 串口屏（Clean.HMI 比赛页）显示映射

收齐 12 位后，`hmi_console.c` 会自动将任务码刷新到串口屏 **比赛显示页** 的 `t0 ~ t3`（每格 3 位）：

| 控件 | 对应数据 | 说明 |
| :--- | :--- | :--- |
| `t0` | `QR_Task.color[0..2]` | 第 1 轮颜色（1~6） |
| `t1` | `QR_Task.order[0..2]` | 第 1 轮放置顺序（1~3） |
| `t2` | `QR_Task.color[3..5]` | 第 2 轮颜色（1~6） |
| `t3` | `QR_Task.order[3..5]` | 第 2 轮放置顺序（1~3） |

---

## 5. 上位机测试示例

### 串口助手（HEX 模式，无换行尾）
1. 发送第 1 帧（顺序 `123` / `456`）：
   ```text
   66 01 01 02 03 04 05 06 77
   ```
2. 间隔 20 ms 后发送第 2 帧（颜色 `123` / `321`）：
   ```text
   66 08 01 02 03 03 02 01 77
   ```
- 预期结果：主控回 `66 00 00 00` 停止请求，串口屏比赛页显示 `t0=123`、`t1=123`、`t2=456`、`t3=321`。

### Python（`pyserial`）
```python
import time
import serial

ser = serial.Serial("COMx", 921600, timeout=0.1)

order = [1, 2, 3, 4, 5, 6]
color = [1, 2, 3, 3, 2, 1]

ser.write(bytes([0x66, 0x01, *order, 0x77]))
time.sleep(0.02)
ser.write(bytes([0x66, 0x08, *color, 0x77]))
```
