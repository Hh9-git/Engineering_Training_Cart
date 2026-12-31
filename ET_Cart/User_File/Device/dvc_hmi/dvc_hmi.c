#include "dvc_hmi.h"
#include "drv_usart.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ==================== 协议与定时参数 ==================== */

#define HMI_RX_BUFFER_SIZE      512U
#define HMI_FRAME_SIZE          6U
#define HMI_HEAD_0              0xA5U
#define HMI_HEAD_1              0x5AU
#define HMI_TAIL_0              0x0DU
#define HMI_TAIL_1              0x0AU

/* 点动超时上限（ms）：超过该时间未续帧自动发 STOP */
#define HMI_JOG_TIMEOUT_MS      150U
/* 屏幕页面定时刷新间隔（ms） */
#define HMI_DRIVE_REFRESH_MS    100U
#define HMI_RACE_REFRESH_MS     200U
#define HMI_MAP_REFRESH_MS      100U
#define HMI_MAP_DEG2RAD         0.01745329252f

/* ==================== 环形缓冲区 ==================== */

typedef struct
{
    volatile uint16_t Head;
    volatile uint16_t Tail;
    volatile uint16_t Length;
    uint8_t Ring_data[HMI_RX_BUFFER_SIZE];
} RingBuffer_t;

static RingBuffer_t ringBuffer;
static uint8_t hmi_rx_byte;

/* ==================== 调试统计变量 ==================== */

volatile uint32_t hmi_rx_callback_cnt   = 0U;
volatile uint32_t hmi_rx_byte_cnt       = 0U;
volatile uint32_t hmi_rx_error_cnt      = 0U;
volatile uint32_t hmi_frame_ok_cnt      = 0U;
volatile uint32_t hmi_frame_error_cnt   = 0U;
volatile uint32_t hmi_ring_overflow_cnt = 0U;
volatile uint8_t  hmi_current_page      = (uint8_t)HMI_PAGE_START;
volatile uint8_t  hmi_last_cmd          = (uint8_t)HMI_CMD_NONE;

/* ==================== 内部状态 ==================== */

static HMI_ActionCallback_t s_action_cb = NULL;

static bool     s_debug_allowed  = false;   /* 默认锁定，防止误触发 */
static bool     s_in_race        = false;
static volatile bool s_fault_locked = false;

static bool     s_jog_active     = false;
static uint32_t s_jog_last_tick  = 0U;

static uint32_t s_last_drive_tx  = 0U;
static uint32_t s_last_race_tx   = 0U;
static uint32_t s_last_map_tx    = 0U;
static bool     s_page_dirty     = true;
static int8_t   s_last_ready_tx  = -1;      /* 上次发送给 action 页的 state0 状态 */

/* 实时地图光标缓存（用于 picq 局部恢复背景） */
static int      s_map_cur_x      = 0;
static int      s_map_cur_y      = 0;
static bool     s_map_cur_valid  = false;

/* 比赛页缓存（扫码后保持任务码常显） */
static char     s_qr_cache[32]   = {0};
static int      s_last_grabbed   = -1;
static int      s_last_placed    = -1;

/* ==================== 内部辅助函数 ==================== */

static bool HMI_IsChassisJogCmd(HMI_Cmd_e cmd)
{
    return (cmd >= HMI_CMD_FWD && cmd <= HMI_CMD_ROT_R);
}

static bool HMI_IsMotionCmd(HMI_Cmd_e cmd)
{
    return ((cmd >= HMI_CMD_FWD && cmd <= HMI_CMD_ROT_R) ||
            (cmd >= HMI_CMD_CLAW_OPEN && cmd <= HMI_CMD_LIFT_DOWN));
}

static void HMI_ApplyStop(void)
{
    s_jog_active = false;
    if (s_action_cb != NULL)
    {
        s_action_cb(HMI_CMD_STOP);
    }
}

/* ==================== 环形缓冲区接口 ==================== */

void initRingBuffer(void)
{
    ringBuffer.Head   = 0U;
    ringBuffer.Tail   = 0U;
    ringBuffer.Length = 0U;
}

void write1ByteToRingBuffer(uint8_t data)
{
    if (ringBuffer.Length >= HMI_RX_BUFFER_SIZE)
    {
        hmi_ring_overflow_cnt++;
        /* 规范要求：接收溢出立即锁定，等待检查并恢复 */
        s_fault_locked = true;
        return;
    }

    ringBuffer.Ring_data[ringBuffer.Tail] = data;
    ringBuffer.Tail = (uint16_t)((ringBuffer.Tail + 1U) % HMI_RX_BUFFER_SIZE);
    ringBuffer.Length++;
}

void deleteRingBuffer(uint16_t size)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (size >= ringBuffer.Length)
    {
        ringBuffer.Head   = 0U;
        ringBuffer.Tail   = 0U;
        ringBuffer.Length = 0U;
    }
    else
    {
        ringBuffer.Head = (uint16_t)((ringBuffer.Head + size) % HMI_RX_BUFFER_SIZE);
        ringBuffer.Length = (uint16_t)(ringBuffer.Length - size);
    }
    __set_PRIMASK(mask);
}

uint8_t read1ByteFromRingBuffer(uint16_t position)
{
    if (position >= ringBuffer.Length)
    {
        return 0U;
    }

    uint16_t index = (uint16_t)((ringBuffer.Head + position) % HMI_RX_BUFFER_SIZE);
    return ringBuffer.Ring_data[index];
}

uint16_t getRingBufferLength(void)
{
    return ringBuffer.Length;
}

uint8_t isRingBufferOverflow(void)
{
    return (uint8_t)(ringBuffer.Length < HMI_RX_BUFFER_SIZE);
}

/* ==================== 初始化与回调注册 ==================== */

void HMI_Init(void)
{
    initRingBuffer();

    hmi_current_page = (uint8_t)HMI_PAGE_START;
    hmi_last_cmd     = (uint8_t)HMI_CMD_NONE;
    s_debug_allowed  = false;
    s_in_race        = false;
    s_fault_locked   = false;
    s_jog_active     = false;
    s_page_dirty     = true;
    s_last_ready_tx  = -1;
    s_qr_cache[0]    = '\0';
    s_last_grabbed   = -1;
    s_last_placed    = -1;
    s_map_cur_valid  = false;

    /* 开启 STM32H7 UART7 硬件 16 字节 FIFO 并提高中断优先级，
     * 防止 921600 波特率下 10.8 us/字节 被高优先级中断/临界区挡住导致 ORE 丢字节。 */
    HAL_UARTEx_EnableFifoMode(&TJC_UART);
    HAL_NVIC_SetPriority(UART7_IRQn, 5, 0);
    __HAL_UART_CLEAR_FLAG(&TJC_UART,
                          UART_CLEAR_OREF | UART_CLEAR_FEF |
                          UART_CLEAR_NEF  | UART_CLEAR_PEF);

    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
        s_fault_locked = true;
    }
}

void HMI_SetActionCallback(HMI_ActionCallback_t cb)
{
    s_action_cb = cb;
}

/* ==================== UART 中断与错误处理 ==================== */

void HMI_OnRxComplete(void)
{
    hmi_rx_callback_cnt++;
    hmi_rx_byte_cnt++;

    write1ByteToRingBuffer(hmi_rx_byte);

    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
        s_fault_locked = true;
    }
}

void HMI_OnUartError(uint32_t error_code)
{
    (void)error_code;

    hmi_rx_error_cnt++;

    HAL_UART_AbortReceive(&TJC_UART);

    /* 仅在重启接收失败时才触发故障锁定（避免上电毛刺或偶发单字节错误永久锁死） */
    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
        s_fault_locked = true;
    }
}

void HMI_RxWatchdog(void)
{
    if (TJC_UART.RxState == HAL_UART_STATE_READY)
    {
        if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
        {
            hmi_rx_error_cnt++;
            s_fault_locked = true;
        }
    }
}

/* ==================== 安全状态与比赛页接口 ==================== */

void HMI_SetDebugAllowed(bool allowed)
{
    s_debug_allowed = allowed;
    if (!allowed)
    {
        HMI_ApplyStop();
    }
}

void HMI_SetRaceMode(bool in_race)
{
    s_in_race = in_race;
    if (in_race)
    {
        HMI_ApplyStop();
    }
}

void HMI_ClearFaultLock(void)
{
    initRingBuffer();
    s_fault_locked = false;
    s_last_ready_tx = -1;
    HMI_RxWatchdog();
}

HMI_Page_e HMI_GetPage(void)
{
    return (HMI_Page_e)hmi_current_page;
}

bool HMI_IsDebugReady(void)
{
    return (s_debug_allowed && !s_in_race && !s_fault_locked);
}

bool HMI_IsFaultLocked(void)
{
    return s_fault_locked;
}

void HMI_Race_LockBack(bool lock)
{
    HMI_Send_Raw(lock ? "tsw m0,0" : "tsw m0,1");
}

void HMI_Race_Reset(void)
{
    s_qr_cache[0]  = '\0';
    s_last_grabbed = -1;
    s_last_placed  = -1;

    HMI_Send_String("t0.txt", "");
    HMI_Send_String("t1.txt", "");
    HMI_Send_String("t2.txt", "");
    HMI_Send_String("t3.txt", "");
#if HMI_RACE_CNT_TXT
    HMI_Send_String("t4.txt", "0");
    HMI_Send_String("t5.txt", "0");
#else
    HMI_Send_Number("t4.val", 0);
    HMI_Send_Number("t5.val", 0);
#endif
}

/* ==================== 接收帧分发（6 字节协议） ==================== */

static void HMI_HandleFrameId(uint8_t id)
{
    /* 1. 页面切换帧：0x00 ~ 0x04（含实时地图页 MAP27） */
    if (id <= (uint8_t)HMI_PAGE_MAP)
    {
        if (hmi_current_page != id)
        {
            /* 离开动作页时强制停止 */
            if (hmi_current_page == (uint8_t)HMI_PAGE_ACTION)
            {
                HMI_ApplyStop();
            }
            hmi_current_page = id;
            s_page_dirty     = true;
            s_last_ready_tx  = -1;
            if (id == (uint8_t)HMI_PAGE_MAP)
            {
                s_map_cur_valid = false;
            }
        }
        return;
    }

    /* 2. 停止指令：任意页面都立即执行 */
    if (id == (uint8_t)HMI_CMD_STOP)
    {
        hmi_last_cmd = id;
        HMI_ApplyStop();
        return;
    }

    /* 3. 运动/机构调试指令：仅在动作页 + 允许调试 + 非比赛 + 无故障 时执行 */
    HMI_Cmd_e cmd = (HMI_Cmd_e)id;
    if (!HMI_IsMotionCmd(cmd))
    {
        return;
    }

    hmi_last_cmd = id;

    if ((hmi_current_page != (uint8_t)HMI_PAGE_ACTION) || !HMI_IsDebugReady())
    {
        HMI_ApplyStop();
        return;
    }

    if (HMI_IsChassisJogCmd(cmd))
    {
        s_jog_active    = true;
        s_jog_last_tick = HAL_GetTick();
    }

    if (s_action_cb != NULL)
    {
        s_action_cb(cmd);
    }
}

void HMI_Process(void)
{
    /* 解析 6 字节帧：A5 5A ID (0xFF ^ ID) 0D 0A */
    while (getRingBufferLength() >= HMI_FRAME_SIZE)
    {
        uint8_t b0 = read1ByteFromRingBuffer(0U);
        uint8_t b1 = read1ByteFromRingBuffer(1U);

        if (b0 != HMI_HEAD_0 || b1 != HMI_HEAD_1)
        {
            deleteRingBuffer(1U);
            hmi_frame_error_cnt++;
            continue;
        }

        uint8_t id  = read1ByteFromRingBuffer(2U);
        uint8_t inv = read1ByteFromRingBuffer(3U);
        uint8_t t0  = read1ByteFromRingBuffer(4U);
        uint8_t t1  = read1ByteFromRingBuffer(5U);

        if ((inv == (uint8_t)(0xFFU ^ id)) &&
            (t0 == HMI_TAIL_0) &&
            (t1 == HMI_TAIL_1))
        {
            hmi_frame_ok_cnt++;
            deleteRingBuffer(HMI_FRAME_SIZE);
            HMI_HandleFrameId(id);
        }
        else
        {
            deleteRingBuffer(1U);
            hmi_frame_error_cnt++;
        }
    }

    /* 故障锁定或底盘点动超时（150 ms）自动停机 */
    if (s_fault_locked && s_jog_active)
    {
        HMI_ApplyStop();
    }
    else if (s_jog_active &&
             ((HAL_GetTick() - s_jog_last_tick) >= HMI_JOG_TIMEOUT_MS))
    {
        HMI_ApplyStop();
    }
}

/* ==================== 页面刷新逻辑 ==================== */

static void HMI_RefreshRacePage(const char *qr, int grabbed, int placed)
{
    bool qr_changed = false;

    if ((qr != NULL) && (qr[0] != '\0'))
    {
        if (strncmp(s_qr_cache, qr, sizeof(s_qr_cache) - 1U) != 0)
        {
            strncpy(s_qr_cache, qr, sizeof(s_qr_cache) - 1U);
            s_qr_cache[sizeof(s_qr_cache) - 1U] = '\0';
            qr_changed = true;
        }
    }

    if (s_page_dirty || qr_changed)
    {
        /* t0~t3 为四组码：支持 "A/B/C/D"、"A+B" 或单串，按分隔符拆填 */
        char groups[4][12] = {{0}};
        uint8_t g = 0U;
        uint8_t pos = 0U;

        for (const char *p = s_qr_cache; (*p != '\0') && (g < 4U); p++)
        {
            if (*p == '+' || *p == ' ' || *p == ',' || *p == '/' || *p == '-')
            {
                if (pos > 0U)
                {
                    g++;
                    pos = 0U;
                }
            }
            else if (pos < sizeof(groups[0]) - 1U)
            {
                groups[g][pos++] = *p;
            }
        }

        HMI_Send_String("t0.txt", groups[0]);
        HMI_Send_String("t1.txt", groups[1]);
        HMI_Send_String("t2.txt", groups[2]);
        HMI_Send_String("t3.txt", groups[3]);
    }

    if (s_page_dirty || grabbed != s_last_grabbed)
    {
        s_last_grabbed = grabbed;
#if HMI_RACE_CNT_TXT
        char buf[12];
        snprintf(buf, sizeof(buf), "%d", grabbed);
        HMI_Send_String("t4.txt", buf);
#else
        HMI_Send_Number("t4.val", grabbed);
#endif
    }

    if (s_page_dirty || placed != s_last_placed)
    {
        s_last_placed = placed;
#if HMI_RACE_CNT_TXT
        char buf[12];
        snprintf(buf, sizeof(buf), "%d", placed);
        HMI_Send_String("t5.txt", buf);
#else
        HMI_Send_Number("t5.val", placed);
#endif
    }

    s_page_dirty = false;
}

static void HMI_RefreshDrivePage(const int measured[10])
{
    if (measured == NULL)
    {
        return;
    }

    static const char *const k_names[10] = {
#if HMI_DRIVE_USE_TXT
        "d0.txt", "d1.txt", "d2.txt", "d3.txt", "d4.txt",
        "d5.txt", "d6.txt", "d7.txt", "d8.txt", "d9.txt"
#else
        "d0.val", "d1.val", "d2.val", "d3.val", "d4.val",
        "d5.val", "d6.val", "d7.val", "d8.val", "d9.val"
#endif
    };

    for (uint8_t i = 0U; i < 10U; i++)
    {
#if HMI_DRIVE_USE_TXT
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", measured[i]);
        HMI_Send_String(k_names[i], buf);
#else
        HMI_Send_Number(k_names[i], measured[i]);
#endif
    }

    s_page_dirty = false;
}

static void HMI_RefreshActionPage(void)
{
    int8_t ready = HMI_IsDebugReady() ? 1 : 0;
    if (s_page_dirty || ready != s_last_ready_tx)
    {
        s_last_ready_tx = ready;
        HMI_Send_String("state0.txt", (ready != 0) ? "READY" : "LOCK");
        s_page_dirty = false;
    }
}

static void HMI_RefreshMapPage(const int measured[10])
{
    char cmd[64];

    /* 1. 先用 picq 恢复上一帧光标覆盖的 29x29 地图底图（资源 ID = 4） */
    if (s_map_cur_valid)
    {
        snprintf(cmd, sizeof(cmd), "picq %d,%d,29,29,4",
                 s_map_cur_x - 14, s_map_cur_y - 14);
        HMI_Send_Raw(cmd);
        s_map_cur_valid = false;
    }

    /* 2. 定位无效或超时：显示 LOST */
    if (measured == NULL)
    {
        HMI_Send_String("mx.txt", "--");
        HMI_Send_String("my.txt", "--");
        HMI_Send_String("ma.txt", "--");
        HMI_Send_String("ms.txt", "LOST");
        s_page_dirty = false;
        return;
    }

    /* 3. 里程计坐标 -> 场地坐标 (0..2400 mm) 与地图航向（朝右 0°，逆时针为正） */
    float a = (float)HMI_MAP_ROTATE_DEG * HMI_MAP_DEG2RAD;
    long x = lroundf((float)HMI_MAP_ORIGIN_X +
                     (float)measured[0] * cosf(a) - (float)measured[1] * sinf(a));
    long y = lroundf((float)HMI_MAP_ORIGIN_Y +
                     (float)measured[0] * sinf(a) + (float)measured[1] * cosf(a));

    int yaw = (measured[2] % 360 + HMI_MAP_ROTATE_DEG + HMI_MAP_YAW_OFFSET) % 360;
    if (yaw > 180)  yaw -= 360;
    if (yaw < -180) yaw += 360;

    snprintf(cmd, sizeof(cmd), "%ld", x);
    HMI_Send_String("mx.txt", cmd);
    snprintf(cmd, sizeof(cmd), "%ld", y);
    HMI_Send_String("my.txt", cmd);
    snprintf(cmd, sizeof(cmd), "%d", yaw);
    HMI_Send_String("ma.txt", cmd);

    /* 4. 越界保护 */
    if (x < 0 || x > 2400 || y < 0 || y > 2400)
    {
        HMI_Send_String("ms.txt", "OUT");
        s_page_dirty = false;
        return;
    }

    /* 5. 像素映射 u = 16 + round(x/10), w = 256 - round(y/10) 并绘制车体与朝向线 */
    int u  = 16 + (int)((x + 5) / 10);
    int w  = 256 - (int)((y + 5) / 10);
    int dx = (int)lroundf(12.0f * cosf((float)yaw * HMI_MAP_DEG2RAD));
    int dy = -(int)lroundf(12.0f * sinf((float)yaw * HMI_MAP_DEG2RAD));

    s_map_cur_x     = u;
    s_map_cur_y     = w;
    s_map_cur_valid = true;

    snprintf(cmd, sizeof(cmd), "cirs %d,%d,8,2245", u, w);
    HMI_Send_Raw(cmd);
    snprintf(cmd, sizeof(cmd), "cirs %d,%d,6,64135", u, w);
    HMI_Send_Raw(cmd);
    snprintf(cmd, sizeof(cmd), "line %d,%d,%d,%d,65535", u, w, u + dx, w + dy);
    HMI_Send_Raw(cmd);
    snprintf(cmd, sizeof(cmd), "line %d,%d,%d,%d,65535", u + 1, w + 1, u + dx + 1, w + dy + 1);
    HMI_Send_Raw(cmd);
    HMI_Send_String("ms.txt", "LIVE");

    s_page_dirty = false;
}

void HMI_Poll(const int measured[10], const char *qr, int grabbed, int placed)
{
    /* 1. 每次 5 ms 轮询都先解包 + 处理 150 ms 点动超时 */
    HMI_Process();

    /* 2. 按当前所在页面定时刷新显示（禁止在中断中调用本函数） */
    uint32_t now = HAL_GetTick();

    switch ((HMI_Page_e)hmi_current_page)
    {
        case HMI_PAGE_RACE:
            if (s_page_dirty || ((now - s_last_race_tx) >= HMI_RACE_REFRESH_MS))
            {
                s_last_race_tx = now;
                HMI_RefreshRacePage(qr, grabbed, placed);
            }
            break;

        case HMI_PAGE_DRIVE:
            if (s_page_dirty || ((now - s_last_drive_tx) >= HMI_DRIVE_REFRESH_MS))
            {
                s_last_drive_tx = now;
                HMI_RefreshDrivePage(measured);
            }
            break;

        case HMI_PAGE_ACTION:
            HMI_RefreshActionPage();
            break;

        case HMI_PAGE_MAP:
            if (s_page_dirty || ((now - s_last_map_tx) >= HMI_MAP_REFRESH_MS))
            {
                s_last_map_tx = now;
                HMI_RefreshMapPage(measured);
            }
            break;

        case HMI_PAGE_START:
        default:
            s_page_dirty = false;
            break;
    }
}

/* ==================== 底层发送函数 ==================== */

static HAL_StatusTypeDef HMI_Send_Format(const char *fmt, ...)
{
    char buf[64];

    va_list ap;
    va_start(ap, fmt);
    int len = vsnprintf(buf, sizeof(buf) - 3U, fmt, ap);
    va_end(ap);

    if ((len <= 0) || (len > (int)sizeof(buf) - 4))
    {
        return HAL_ERROR;
    }

    buf[len++] = (char)0xFF;
    buf[len++] = (char)0xFF;
    buf[len++] = (char)0xFF;

    return HAL_UART_Transmit(&TJC_UART, (uint8_t *)buf, (uint16_t)len, 100U);
}

HAL_StatusTypeDef HMI_Send_Raw(const char *cmd)
{
    if (cmd == NULL)
    {
        return HAL_ERROR;
    }
    return HMI_Send_Format("%s", cmd);
}

HAL_StatusTypeDef HMI_Send_String(const char *name, const char *data)
{
    if ((name == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }
    return HMI_Send_Format("%s=\"%s\"", name, data);
}

HAL_StatusTypeDef HMI_Send_Number(const char *name, int num)
{
    if (name == NULL)
    {
        return HAL_ERROR;
    }
    return HMI_Send_Format("%s=%d", name, num);
}

HAL_StatusTypeDef HMI_Send_Float(const char *name, float num)
{
    if (name == NULL)
    {
        return HAL_ERROR;
    }
    return HMI_Send_Format("%s=%d", name, (int)(num * 100.0f));
}
