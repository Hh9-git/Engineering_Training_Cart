# MC02

2027 工训赛智能物流搬运机器人的下位机固件：**STM32H723VGTx + FreeRTOS**，负责四麦轮底盘的运动控制与定位、两轴塔吊机构、视觉 / 串口屏 / 遥控通信。

## 硬件

| 部件 | 接口 | 说明 |
| --- | --- | --- |
| 主控 | STM32H723VGTx | 480 MHz，FreeRTOS + CMSIS-RTOS2 |
| 底盘 | FDCAN1 @ 1 Mbps | 4× Emm_V5 闭环步进，麦轮布局 |
| 塔吊 | FDCAN1 | Emm_V5（地址 5、6） |
| 舵机 | TIM1_CH1 / TIM2_CH1 / TIM2_CH3 | PWM 角度控制 |
| IMU | UART10 @ 921600 | YIS320，VQF 融合输出 yaw |
| 视觉板 | USART1 @ 921600 | 4 字节请求帧轮询发送；回传帧 DMA + IDLE 接收 |
| 串口屏 | UART7 @ 921600 | TJC，单字节中断接收 |
| 遥控 | UART5 @ 100000 | SBUS |
| LCD | SPI2 @ 3.75 MHz | 状态显示 |
| 指示 | GPIO | WS2812 灯珠 + 蜂鸣器 |

## 目录结构

```
User_File/
├── BSP/            板级支持：WS2812、蜂鸣器、按键、CAN、DWT、BMI088
├── Device/         外设驱动：步进电机、YIS320、串口屏、LCD、舵机、遥控、VOFA
├── Middleware/     Driver(CAN/UART/PWM) + Algorithm(PID、VQF、Mahony、fastmath)
├── Task/           Chassis / Tower / Main / Debug
│   └── Chassis/    control(运动学+PID) / Odometry(里程计) / visual(视觉闭环) / path(路径)
└── Vision/         视觉协议：请求发送、帧解析、指令分发、二维码
Core/               CubeMX 生成代码
cmake/              交叉编译工具链与 CubeMX 子工程
```

## 任务划分

| 任务 | 优先级 | 周期 | 职责 |
| --- | --- | --- | --- |
| Chassis | Normal | 10 ms | 编码器轮询、里程计、视觉状态机、底盘控制输出 |
| Tower | Low | 10 ms | 塔吊电机与舵机的底层控制、动作状态机 |
| Main | Low | — | 主流程（比赛流程编排） |
| Debug | Low | 10 ms | 串口屏刷新、遥控回调、通信看门狗 |
| Key | Low | 10 ms | 按键扫描 |

## 坐标系约定（重要）

- `Px/Py`、`setPx/setPy`、`setVx/setVy`、`nowVx/nowVy` 默认都是**场地坐标系**。
- `Chassis_Control_Update()` 负责 field→body 旋转：位置模式在自身分支内旋转，其余模式在通用路径旋转。
- **例外**：视觉闭环给出的误差在车体坐标系，`CHASSIS_VISUAL_MODE` 分支会跳过旋转。调用 `Chassis_Control_SetVisualVel()` 时务必传车体坐标系速度，否则在非零航向上会重复转换。

## 视觉协议

完整定义见 `2027通讯协议.xlsx`。

- 请求帧（MCU→PC）：`0x66 | 任务码 | 数据 | 校验`，4 字节。
- 回传帧（PC→MCU）：`0x66 | 标识码 | 数据… | 0x77`。
- 解析入口 `Visual_Data_Unpack()`，按标识码分发；各类帧的合法长度硬编码在 `visual_unpack.c`。
- 状态机 `Chassis_Visual_Update()`：IDLE → WAIT_DATA → ADJUSTING，超时自动重发请求。

## 构建

```bash
cmake --preset Debug
cmake --build build/Debug
```

产物：`build/Debug/MC02.elf`。`User_File/` 下的源文件由 `file(GLOB_RECURSE CONFIGURE_DEPENDS)` 自动收集，新增 `.c` 不需要改 `CMakeLists.txt`。

## 烧录

```bash
# ST-Link
openocd -f stlink.cfg -c "program build/Debug/MC02.elf verify reset exit"

# DAP-Link / CMSIS-DAP
openocd -f daplink.cfg -c "program build/Debug/MC02.elf verify reset exit"
```

## 开发注意事项

- **DMA 访问不到 DTCM**：串口 DMA 缓冲区必须显式放到 `.dma_buf` 段（见 `visual_unpack.c`）。默认的 `.data/.bss` 都在 DTCM，DMA 会静默收不到数据。
- **改时钟树会静默改坏 CAN 波特率**：位时间寄存器不跟着更新，改完用 `.ioc` 的 `CalculateBaudRateNominal` 核对。
- **FDCAN 冷启动可能 bus-off 不自愈**，表现为"重新上电不动、重新烧录才动"。
- **MHz 级 SPI 的 GPIO Speed 必须设成 Very High**，默认 LOW 时外设完全收不到数据。
- **调试手段有限**：现场主要靠 WS2812 灯色、蜂鸣器和串口屏输出定位问题。