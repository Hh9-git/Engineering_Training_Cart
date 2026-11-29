
#include "dvc_yis320.h"
#include "drv_usart.h"
#include <string.h>

#include <stdio.h>
volatile uint32_t imu_tx_status = 0xFFFFFFFF;
volatile char imu_debug_str[160] = {0};
/* =========================================================
 * 1. DMA 接收配置
 * ========================================================= */

#define IMU_RX_DMA_SIZE 128

static uint8_t imu_rx_dma_buf[IMU_RX_DMA_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));

static void IMU_DMA_Callback(uint8_t *buffer, uint16_t size);
static void IMU_UARTReceive(uint8_t byte);
static void IMU_RxArm(void);

/* =========================================================
 * 2. 传感器数据与解析状态
 * ========================================================= */

static YIS_packet_t yis_packet;
static YIS_Data_t yis_data;

static float inital_deg = 0.0f;
static float raw_yaw = 0.0f;
static uint8_t yaw_ready = 0;

/* =========================================================
 * 3. 调试变量
 * ========================================================= */

volatile uint32_t imu_byte_cnt = 0;
volatile uint32_t imu_pkt_cnt = 0;
volatile uint32_t imu_cs_err = 0;
volatile uint32_t imu_err_cnt = 0;
volatile uint32_t imu_last_err = 0;

volatile uint8_t imu_last_raw[64];
volatile uint8_t imu_last_raw_len = 0;

volatile uint32_t imu_acc_update_cnt = 0;
volatile uint32_t imu_gyro_update_cnt = 0;
volatile uint32_t imu_euler_update_cnt = 0;
volatile uint32_t imu_frame_error_cnt = 0;

volatile uint8_t imu_last_data_id = 0;
volatile uint8_t imu_last_data_len = 0;

/* DATA ID 出现次数统计 */
volatile uint32_t imu_id_10_cnt = 0;  // 加速度
volatile uint32_t imu_id_20_cnt = 0;  // 角速度
volatile uint32_t imu_id_40_cnt = 0;  // 欧拉角
volatile uint32_t imu_id_41_cnt = 0;  // 四元数



volatile uint8_t imu_data_debug[46];
volatile uint8_t imu_data_debug_len = 0;
/* =========================================================
 * 4. YIS320 校准指令
 * ========================================================= */

static const uint8_t yis_bias_calib_cmd[9] =
{
    0x59, 0x53, 0x4D, 0x12, 0x00,
    0x50, 0x01, 0xB0, 0x6A
};

/* =========================================================
 * 5. 协议辅助函数
 * ========================================================= */

#define YIS_DATA_OFFSET \
    (YIS_HEADER_SIZE + YIS_TID_SIZE + YIS_LEN_SIZE)

static void YIS_resetPacket(void)
{
    yis_packet.index = 0;
    yis_packet.tid = 0;
    yis_packet.data_len = 0;
    yis_packet.ck1 = 0;
    yis_packet.ck2 = 0;
    yis_packet.state = YIS_PARSE_HEADER_1;
}

static void YIS_calculateChecksum(
    const uint8_t *data,
    uint16_t len,
    uint8_t *ck1,
    uint8_t *ck2)
{
    *ck1 = 0;
    *ck2 = 0;

    for (uint16_t i = 0; i < len; i++)
    {
        *ck1 = (uint8_t)(*ck1 + data[i]);
        *ck2 = (uint8_t)(*ck2 + *ck1);
    }
}

static int32_t YIS_readInt32LE(const uint8_t *p)
{
    uint32_t value =
          (uint32_t)p[0]
        | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16)
        | ((uint32_t)p[3] << 24);

    return (int32_t)value;
}

/* =========================================================
 * 6. DATA ID 解析
 * ========================================================= */

static void YIS_ParseAccel(const uint8_t *data, uint8_t len)
{
    if (len != 12)
        return;

    yis_data.accel[0] =
        YIS_readInt32LE(&data[0]) * 0.000001f;

    yis_data.accel[1] =
        YIS_readInt32LE(&data[4]) * 0.000001f;

    yis_data.accel[2] =
        YIS_readInt32LE(&data[8]) * 0.000001f;

    imu_acc_update_cnt++;
}

static void YIS_ParseGyro(const uint8_t *data, uint8_t len)
{
    if (len != 12)
        return;

    /* 当前暂不保存角速度数据 */
    (void)data;

    imu_gyro_update_cnt++;
}

static void YIS_ParseEuler(const uint8_t *data, uint8_t len)
{
    if (len != 12)
        return;

    yis_data.euler[0] =
        YIS_readInt32LE(&data[0]) * 0.000001f;

    yis_data.euler[1] =
        YIS_readInt32LE(&data[4]) * 0.000001f;

    raw_yaw =
        YIS_readInt32LE(&data[8]) * 0.000001f;

    if (!yaw_ready)
    {
        inital_deg = raw_yaw;
        yaw_ready = 1;
    }

    yis_data.euler[2] = raw_yaw - inital_deg;

    if (yis_data.euler[2] < -180.0f)
        yis_data.euler[2] += 360.0f;

    if (yis_data.euler[2] > 180.0f)
        yis_data.euler[2] -= 360.0f;

    imu_euler_update_cnt++;
}

/* =========================================================
 * 7. DATA 区域分发
 * ========================================================= */

static void YIS_ProcessData(
    const uint8_t *data,
    uint8_t data_len)
{
    uint16_t index = 0;

    while (index + 2U <= data_len)
    {
        uint8_t data_id = data[index++];
        uint8_t packet_len = data[index++];

        imu_last_data_id = data_id;
        imu_last_data_len = packet_len;

        if ((uint16_t)(data_len - index) < packet_len)
        {
            imu_frame_error_cnt++;
            return;
        }

       switch (data_id)
        {
            case 0x10:
                imu_id_10_cnt++;
                YIS_ParseAccel(&data[index], packet_len);
                break;

            case 0x20:
                imu_id_20_cnt++;
                YIS_ParseGyro(&data[index], packet_len);
                break;

            case 0x40:
                imu_id_40_cnt++;
                YIS_ParseEuler(&data[index], packet_len);
                break;

            case 0x41:
                imu_id_41_cnt++;
                break;

            default:
                break;
        }

        index += packet_len;
    }

    if (index != data_len)
        imu_frame_error_cnt++;
}

/* =========================================================
 * 8. 完整数据帧处理
 * ========================================================= */

static void YIS_processPacket(void)
{
    const uint8_t *data =
        &yis_packet.buffer[YIS_DATA_OFFSET];




            imu_data_debug_len = yis_packet.data_len;

    for (uint16_t i = 0; i < yis_packet.data_len; i++)
    {
        imu_data_debug[i] = data[i];
    }

/* 将 DATA 区域转换为十六进制字符串 */
uint16_t pos = 0;

for (uint16_t i = 0;
     i < imu_data_debug_len && pos < sizeof(imu_debug_str) - 4;
     i++)
{
    int n = snprintf(
        &imu_debug_str[pos],
        sizeof(imu_debug_str) - pos,
        "%02X ",
        imu_data_debug[i]
    );

    if (n <= 0)
        break;

    pos += (uint16_t)n;
}

imu_debug_str[pos] = '\0';

    yis_packet.tid =
          (uint16_t)yis_packet.buffer[2]
        | ((uint16_t)yis_packet.buffer[3] << 8);

    yis_data.tid = yis_packet.tid;
    yis_data.data_len = yis_packet.data_len;

    YIS_ProcessData(data, yis_packet.data_len);
}

/* =========================================================
 * 9. 字节级协议状态机
 * ========================================================= */

static void IMU_UARTReceive(uint8_t byte)
{
    imu_byte_cnt++;

    switch (yis_packet.state)
    {
        case YIS_PARSE_HEADER_1:

            if (byte == YIS_HEADER_1)
            {
                yis_packet.buffer[0] = byte;
                yis_packet.index = 1;
                yis_packet.state = YIS_PARSE_HEADER_2;
            }
            break;

        case YIS_PARSE_HEADER_2:

            if (byte == YIS_HEADER_2)
            {
                yis_packet.buffer[yis_packet.index++] = byte;
                yis_packet.state = YIS_PARSE_TID;
            }
            else if (byte == YIS_HEADER_1)
            {
                yis_packet.buffer[0] = byte;
                yis_packet.index = 1;
                yis_packet.state = YIS_PARSE_HEADER_2;
            }
            else
            {
                YIS_resetPacket();
            }
            break;

        case YIS_PARSE_TID:

            yis_packet.buffer[yis_packet.index++] = byte;

            if (yis_packet.index == 4)
                yis_packet.state = YIS_PARSE_LEN;

            break;

        case YIS_PARSE_LEN:

            yis_packet.data_len = byte;
            yis_packet.buffer[yis_packet.index++] = byte;

            if (yis_packet.data_len == 0)
                yis_packet.state = YIS_PARSE_CHECKSUM_1;
            else
                yis_packet.state = YIS_PARSE_DATA;

            break;

        case YIS_PARSE_DATA:

            if (yis_packet.index >= YIS_PACKET_MAX_LEN)
            {
                imu_frame_error_cnt++;
                YIS_resetPacket();
                break;
            }

            yis_packet.buffer[yis_packet.index++] = byte;

            if (yis_packet.index ==
                YIS_DATA_OFFSET + yis_packet.data_len)
            {
                yis_packet.state = YIS_PARSE_CHECKSUM_1;
            }

            break;

        case YIS_PARSE_CHECKSUM_1:

            yis_packet.ck1 = byte;
            yis_packet.buffer[yis_packet.index++] = byte;
            yis_packet.state = YIS_PARSE_CHECKSUM_2;

            break;

        case YIS_PARSE_CHECKSUM_2:
        {
            yis_packet.ck2 = byte;
            yis_packet.buffer[yis_packet.index++] = byte;

            uint8_t calc_ck1;
            uint8_t calc_ck2;

            YIS_calculateChecksum(
                &yis_packet.buffer[YIS_HEADER_SIZE],
                YIS_TID_SIZE + YIS_LEN_SIZE + yis_packet.data_len,
                &calc_ck1,
                &calc_ck2);

            if (calc_ck1 == yis_packet.ck1 &&
                calc_ck2 == yis_packet.ck2)
            {
                imu_pkt_cnt++;

                /* 保存最近一次完整帧 */
                uint16_t copy_len = yis_packet.index;

                if (copy_len > sizeof(imu_last_raw))
                    copy_len = sizeof(imu_last_raw);

                imu_last_raw_len = (uint8_t)copy_len;

                for (uint16_t i = 0; i < copy_len; i++)
                    imu_last_raw[i] = yis_packet.buffer[i];

                YIS_processPacket();
            }
            else
            {
                imu_cs_err++;
            }

            YIS_resetPacket();
            break;
        }

        default:

            YIS_resetPacket();
            break;
    }
}

/* =========================================================
 * 10. DMA 接收回调
 * ========================================================= */

static void IMU_DMA_Callback(uint8_t *buffer, uint16_t size)
{
    if (buffer == NULL || size == 0)
        return;

    for (uint16_t i = 0; i < size; i++)
    {
        IMU_UARTReceive(buffer[i]);
    }
}

/* =========================================================
 * 11. 初始化与 DMA 启动
 * ========================================================= */
void IMU_init(void)
{
    // 1. 初始化解析状态
    YIS_resetPacket();

    // 2. 启动 USART10 DMA 接收
    IMU_RxStart();

    // 3. 配置 IMU 输出：加速度、角速度、四元数、欧拉角
    uint8_t cmd[9] = {
        0x59, 0x53, 0x04, 0x12, 0x00,
        0xD8, 0x00, 0xEE, 0x0C
    };
imu_tx_status = HAL_UART_Transmit(
    &huart10, cmd, sizeof(cmd), 100
);
}
void IMU_RxStart(void)
{
    AttachInterrupt_UART_DMA(
        &huart10,
        imu_rx_dma_buf,
        IMU_RX_DMA_SIZE,
        IMU_DMA_Callback
    );
}

/* 不通过 AttachInterrupt_UART_DMA 重复注册 */
static void IMU_RxArm(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(
        &huart10,
        imu_rx_dma_buf,
        IMU_RX_DMA_SIZE
    );
}

/* =========================================================
 * 12. UART 错误恢复
 * ========================================================= */

void IMU_OnUartError(uint32_t error_code)
{
    imu_last_err = error_code;
    imu_err_cnt++;

    if (huart10.RxState == HAL_UART_STATE_READY)
    {
        YIS_resetPacket();
        IMU_RxArm();
    }
}

void IMU_RxWatchdog(void)
{
    if (huart10.RxState == HAL_UART_STATE_READY)
    {
        YIS_resetPacket();
        IMU_RxArm();
    }
}

/* =========================================================
 * 13. 对外数据接口
 * ========================================================= */

float IMU_getYaw(void)
{
    return yis_data.euler[2];
}

void IMU_getAcc(float returnData[3])
{
    if (returnData == NULL)
        return;

    returnData[0] = yis_data.accel[0];
    returnData[1] = yis_data.accel[1];
    returnData[2] = yis_data.accel[2];
}

void IMU_resetYaw(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    inital_deg = raw_yaw;
    yaw_ready = 1;
    yis_data.euler[2] = 0.0f;

    __set_PRIMASK(primask);
}

void IMU_prob(void)
{
    volatile uint8_t temp;

    for (uint16_t i = 0; i < imu_last_raw_len; i++)
        temp = imu_last_raw[i];

    (void)temp;
}
