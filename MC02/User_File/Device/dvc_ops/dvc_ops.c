#include "dvc_ops.h"
#include "drv_usart.h"
#include "cmsis_os2.h"

#include <math.h>
#include <string.h>
#include <stddef.h>

#define BSP_ODOM_RX_BUFFER_LEN          (256U)
#define BSP_ODOM_COMMAND_PAYLOAD_LEN    (7U)
#define BSP_ODOM_ODOM_PAYLOAD_LEN       (30U)
#define BSP_ODOM_ACK_PAYLOAD_LEN        (8U)
#define BSP_ODOM_STATUS_PAYLOAD_LEN     (53U)

bsp_odom_data_t g_odom;
static uint8_t g_rx_buffer[BSP_ODOM_RX_BUFFER_LEN];
static uint16_t g_rx_length;
static uint16_t g_command_sequence;

static uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    for (i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t get_i32_le(const uint8_t *p)
{
    return (int32_t)get_u32_le(p);
}

static void put_u16_le(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void put_u32_le(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
    p[2] = (uint8_t)((value >> 16) & 0xFFU);
    p[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void remove_rx_prefix(uint16_t count)
{
    if (count >= g_rx_length)
    {
        g_rx_length = 0U;
        return;
    }
    (void)memmove(g_rx_buffer, &g_rx_buffer[count], g_rx_length - count);
    g_rx_length = (uint16_t)(g_rx_length - count);
}

static void parse_odometry(const uint8_t *frame)
{
    g_odom.sequence = get_u16_le(&frame[5]);
    g_odom.global_x_q01mm = get_i32_le(&frame[7]);
    g_odom.global_y_q01mm = get_i32_le(&frame[11]);
    g_odom.yaw_mdeg = get_i32_le(&frame[15]);
    g_odom.body_vx_q001mms = get_i32_le(&frame[19]);
    g_odom.body_vy_q001mms = get_i32_le(&frame[23]);
    g_odom.body_ax_q001mms2 = get_i32_le(&frame[27]);
    g_odom.body_ay_q001mms2 = get_i32_le(&frame[31]);

    g_odom.global_x_mm = (float)g_odom.global_x_q01mm / 100.0f;
    g_odom.global_y_mm = (float)g_odom.global_y_q01mm / 100.0f;
    g_odom.yaw_deg = (float)g_odom.yaw_mdeg / 1000.0f;
    g_odom.body_vx_mms = (float)g_odom.body_vx_q001mms / 1000.0f;
    g_odom.body_vy_mms = (float)g_odom.body_vy_q001mms / 1000.0f;
    g_odom.body_ax_mms2 = (float)g_odom.body_ax_q001mms2 / 1000.0f;
    g_odom.body_ay_mms2 = (float)g_odom.body_ay_q001mms2 / 1000.0f;
}

static void parse_ack(const uint8_t *frame)
{
    g_odom.ack_valid = 1U;
    g_odom.ack_sequence = get_u16_le(&frame[5]);
    g_odom.ack_cmd = frame[7];
    g_odom.ack_status = frame[8];
    g_odom.ack_value = get_u32_le(&frame[9]);
}

static void parse_status(const uint8_t *frame)
{
    g_odom.status_valid = 1U;
    g_odom.status_sequence = get_u16_le(&frame[5]);
    g_odom.comm_enable = frame[7];
    g_odom.mode_run = frame[8];
    g_odom.mode_boot = frame[9];
    g_odom.send_current_ms = get_u32_le(&frame[10]);
    g_odom.send_boot_ms = get_u32_le(&frame[14]);
    if (g_odom.send_current_ms != 0U)
    {
        g_odom.send_frequency_hz = 1000.0f / (float)g_odom.send_current_ms;
    }
    else
    {
        g_odom.send_frequency_hz = 0.0f;
    }
    g_odom.imu_temp_enable = frame[18];
    g_odom.imu_temp_target_cdeg = get_u16_le(&frame[19]);
    g_odom.uart1_force_tx = frame[21];
    g_odom.pose_test = frame[22];
    g_odom.record_tx = frame[23];
    g_odom.debug_tx = frame[24];
    g_odom.plane_detect = frame[25];
    g_odom.plane_ignore = frame[26];
    g_odom.enc_diameter_mm = get_u16_le(&frame[27]);
    g_odom.tof_max_height_mm = get_u16_le(&frame[29]);
    g_odom.enc_cal_use = frame[31];
    g_odom.enc_cal_valid_mask = frame[32];
    g_odom.cfg_sequence = get_u32_le(&frame[33]);
    g_odom.cfg_writable = frame[37];
    g_odom.cfg_save_fail = get_u32_le(&frame[38]);
    g_odom.flash_last_status = get_u32_le(&frame[42]);
    g_odom.flash_statr = get_u32_le(&frame[46]);
    g_odom.flash_addr = get_u32_le(&frame[50]);
    g_odom.flash_readback = get_u32_le(&frame[54]);
}

static uint8_t parse_frame(const uint8_t *frame, uint16_t frame_length)
{
    uint8_t payload_length;
    uint16_t expected_crc;
    uint16_t actual_crc;

    if ((frame == NULL) || (frame_length < 8U))
    {
        return 0U;
    }

    payload_length = frame[4];
    if ((uint16_t)payload_length + 8U != frame_length)
    {
        return 0U;
    }

    expected_crc = get_u16_le(&frame[frame_length - 3U]);
    actual_crc = crc16_ccitt_false(&frame[2], (uint16_t)(frame_length - 5U));

    if ((frame[0] != 0xAAU) ||
        (frame[1] != 0x55U) ||
        (frame[2] != BSP_ODOM_PROTOCOL_VERSION) ||
        (frame[frame_length - 1U] != BSP_ODOM_TAIL) ||
        (expected_crc != actual_crc))
    {
        return 0U;
    }

    g_odom.last_frame_type = frame[3];
    g_odom.last_payload_length = payload_length;

    if ((frame[3] == BSP_ODOM_TYPE_ODOMETRY) &&
        (payload_length == BSP_ODOM_ODOM_PAYLOAD_LEN))
    {
        parse_odometry(frame);
        g_odom.odometry_frame_count++;
    }
    else if ((frame[3] == BSP_ODOM_TYPE_ACK) &&
             (payload_length == BSP_ODOM_ACK_PAYLOAD_LEN))
    {
        parse_ack(frame);
        g_odom.ack_frame_count++;
    }
    else if ((frame[3] == BSP_ODOM_TYPE_STATUS) &&
             (payload_length == BSP_ODOM_STATUS_PAYLOAD_LEN))
    {
        parse_status(frame);
        g_odom.status_frame_count++;
    }
    else
    {
        return 0U;
    }

    g_odom.valid_frame_count++;
    return 1U;
}
uint16_t BSP_Odom_Receive(const uint8_t *data, uint16_t length)
{
    uint16_t decoded = 0U;
    uint16_t copy_length;
    uint16_t i;
    uint16_t frame_length;
    uint8_t payload_length;

    if ((data == NULL) || (length == 0U))
    {
        return 0U;
    }

    copy_length = length;
    if (copy_length > (uint16_t)(BSP_ODOM_RX_BUFFER_LEN - g_rx_length))
    {
        uint16_t discard = (uint16_t)(copy_length -
                                      (BSP_ODOM_RX_BUFFER_LEN - g_rx_length));
        g_odom.sync_error_count += discard;
        copy_length = (uint16_t)(BSP_ODOM_RX_BUFFER_LEN - g_rx_length);
    }
    (void)memcpy(&g_rx_buffer[g_rx_length], data, copy_length);
    g_rx_length = (uint16_t)(g_rx_length + copy_length);

    for (;;)
    {
        if (g_rx_length < 5U)
        {
            break;
        }

        for (i = 0U; i + 1U < g_rx_length; i++)
        {
            if ((g_rx_buffer[i] == 0xAAU) &&
                (g_rx_buffer[i + 1U] == 0x55U))
            {
                break;
            }
        }
        if (i + 1U >= g_rx_length)
        {
            if (g_rx_buffer[g_rx_length - 1U] == 0xAAU)
            {
                g_rx_buffer[0] = 0xAAU;
                g_rx_length = 1U;
            }
            else
            {
                g_rx_length = 0U;
            }
            g_odom.sync_error_count++;
            break;
        }
        if (i != 0U)
        {
            g_odom.sync_error_count += i;
            remove_rx_prefix(i);
        }
        if (g_rx_length < 5U)
        {
            break;
        }

        payload_length = g_rx_buffer[4];
        frame_length = (uint16_t)payload_length + 8U;
        if ((frame_length < 8U) || (frame_length > BSP_ODOM_MAX_FRAME_LEN))
        {
            g_odom.sync_error_count++;
            remove_rx_prefix(1U);
            continue;
        }
        if (g_rx_length < frame_length)
        {
            break;
        }

        if (parse_frame(g_rx_buffer, frame_length) != 0U)
        {
            decoded++;
            remove_rx_prefix(frame_length);
        }
        else
        {
            g_odom.crc_error_count++;
            remove_rx_prefix(1U);
        }
    }
    return decoded;
}

uint8_t BSP_Odom_Config(uint8_t cmd, uint32_t value)
{
    uint8_t frame[BSP_ODOM_COMMAND_FRAME_LEN];
    uint16_t crc;

    if ((cmd != BSP_ODOM_CMD_SEND_TIME) &&
        (cmd != BSP_ODOM_CMD_MCU_REBOOT) &&
        (cmd != BSP_ODOM_CMD_POS_CLEAR) &&
        (cmd != BSP_ODOM_CMD_ENC_DIAMETER) &&
        (cmd != BSP_ODOM_CMD_SET_POS_X) &&
        (cmd != BSP_ODOM_CMD_SET_POS_Y) &&
        (cmd != BSP_ODOM_CMD_SET_YAW))
    {
        return 0U;
    }

    frame[0] = 0xAAU;
    frame[1] = 0x55U;
    frame[2] = BSP_ODOM_PROTOCOL_VERSION;
    frame[3] = BSP_ODOM_TYPE_COMMAND;
    frame[4] = BSP_ODOM_COMMAND_PAYLOAD_LEN;
    put_u16_le(&frame[5], g_command_sequence++);
    frame[7] = cmd;
    put_u32_le(&frame[8], value);
    crc = crc16_ccitt_false(&frame[2], 10U);
    put_u16_le(&frame[12], crc);
    frame[14] = BSP_ODOM_TAIL;

    return BSP_ODOM_UART_WRITE(frame, BSP_ODOM_COMMAND_FRAME_LEN) == HAL_OK;
}

const bsp_odom_data_t *BSP_Odom_GetData(void)
{
    return &g_odom;
}


/* ==================== DMA 接收配置 ==================== */

#define OPS_RX_DMA_SIZE 128U
#define OPS_TIMEOUT_MS 150U
#define OPS_REBOOT_DELAY_MS 500U

typedef enum
{
    OPS_WAIT_FRAMES,
    OPS_COMMAND_SENT,
    OPS_RESTART_SEEN,
    OPS_TX_FAILED,
    OPS_UNCONFIRMED
} OPS_RebootState;

static volatile OPS_RebootState ops_reboot_state;
static uint32_t startup_tick;

static uint8_t ops_rx_dma_buf[OPS_RX_DMA_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));

static volatile uint32_t last_pose_tick;
static volatile bool received;


/* ==================== DMA 接收回调 ==================== */

static void OPS_DMA_Callback(uint8_t *buffer, uint16_t size)
{
    uint32_t last_count = g_odom.odometry_frame_count;
    uint16_t last_sequence = g_odom.sequence;

    /* 调用厂家协议解析函数 */
    BSP_Odom_Receive(buffer, size);

    /* 判断是否收到新的有效定位帧 */
    if (g_odom.odometry_frame_count != last_count)
    {
        uint32_t now = HAL_GetTick();
        /* 重启的可观测迹象：定位中断后从低序号恢复，排除正常计数回绕。 */
        if (ops_reboot_state == OPS_COMMAND_SENT &&
            now - last_pose_tick >= OPS_TIMEOUT_MS &&
            g_odom.sequence < last_sequence && g_odom.sequence <= 5U &&
            last_sequence < 65530U)
        {
            ops_reboot_state = OPS_RESTART_SEEN;
        }
        last_pose_tick = now;
        received = true;
    }
}

/* ==================== OPS 初始化 ==================== */

void OPS_Init(void)
{
    startup_tick = HAL_GetTick();
    AttachInterrupt_UART_DMA(
        &OPS_UART,
        ops_rx_dma_buf,
        OPS_RX_DMA_SIZE,
        OPS_DMA_Callback
    );
}

/* 底盘任务周期调用。先建立帧序号基准，串口恢复时不重复发命令。 */
void OPS_StartupUpdate(void)
{
    uint32_t elapsed = HAL_GetTick() - startup_tick;
    if (ops_reboot_state == OPS_WAIT_FRAMES && elapsed >= OPS_REBOOT_DELAY_MS)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        bool streaming = received && HAL_GetTick() - last_pose_tick < OPS_TIMEOUT_MS &&
                         g_odom.odometry_frame_count >= 6U && g_odom.sequence >= 5U;
        __set_PRIMASK(mask);
        if (!streaming)
            return;

        bool sent = BSP_Odom_Config(BSP_ODOM_CMD_MCU_REBOOT, 0U);
        startup_tick = HAL_GetTick();
        received = false;
        ops_reboot_state = sent ? OPS_COMMAND_SENT : OPS_TX_FAILED;
    }
    else if (ops_reboot_state == OPS_COMMAND_SENT && elapsed >= 10000U)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (ops_reboot_state == OPS_COMMAND_SENT)
            ops_reboot_state = OPS_UNCONFIRMED;
        __set_PRIMASK(mask);
    }
}


/* ==================== 重新启动 DMA ==================== */

void OPS_RxWatchdog(void)
{
    if (OPS_UART.RxState == HAL_UART_STATE_READY)
        HAL_UARTEx_ReceiveToIdle_DMA(&OPS_UART, ops_rx_dma_buf, OPS_RX_DMA_SIZE);
}

/* ==================== 串口错误处理 ==================== */

void OPS_OnUartError(void)
{
    g_rx_length = 0;
    OPS_RxWatchdog();
}

bool OPS_ReadPose(OPS_Pose *pose)
{
    /* 忽略发命令前和重启过渡期的帧。 */
    if (ops_reboot_state == OPS_WAIT_FRAMES)
        return false;

    /* 确保位置、航向和时间戳来自同一帧。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_GetTick() - last_pose_tick >= OPS_TIMEOUT_MS)
        received = false;
    bool valid = received && (ops_reboot_state != OPS_COMMAND_SENT ||
                              (int32_t)(last_pose_tick - startup_tick) >= (int32_t)OPS_TIMEOUT_MS);
    if (valid)
    {
        pose->x_mm = g_odom.global_x_mm;
        pose->y_mm = g_odom.global_y_mm;
        pose->yaw_deg = g_odom.yaw_deg;
        pose->tick = last_pose_tick;
    }
    __set_PRIMASK(mask);
    return valid;
}

/* 向 OPS 写入新的原始坐标与航向（单位 mm、度）。
 * 按厂家 ops_readme 要求，相邻命令间隔 15 ms 避免粘包。 */
bool OPS_SetRawPose(float x_mm, float y_mm, float yaw_deg)
{
    int32_t raw_x   = (int32_t)lroundf(x_mm * 100.0f);
    int32_t raw_y   = (int32_t)lroundf(y_mm * 100.0f);
    int32_t raw_yaw = (int32_t)lroundf(yaw_deg * 1000.0f);

    bool ok = true;
    ok &= (BSP_Odom_Config(BSP_ODOM_CMD_SET_POS_X, (uint32_t)raw_x) != 0U);
    osDelay(15U);
    ok &= (BSP_Odom_Config(BSP_ODOM_CMD_SET_POS_Y, (uint32_t)raw_y) != 0U);
    osDelay(15U);
    ok &= (BSP_Odom_Config(BSP_ODOM_CMD_SET_YAW,   (uint32_t)raw_yaw) != 0U);
    osDelay(15U);

    return ok;
}
