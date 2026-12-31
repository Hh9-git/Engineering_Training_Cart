
#ifndef __DVC_YIS320_H__
#define __DVC_YIS320_H__

#include "main.h"

/* ==================== YIS320 协议参数 ==================== */

#define YIS_HEADER_1        0x59
#define YIS_HEADER_2        0x53

#define YIS_HEADER_SIZE     2
#define YIS_TID_SIZE        2
#define YIS_LEN_SIZE        1
#define YIS_CHECKSUM_SIZE   2

#define YIS_DATA_MAX_LEN    255

#define YIS_PACKET_MAX_LEN  (YIS_HEADER_SIZE + YIS_TID_SIZE + \
                             YIS_LEN_SIZE + YIS_DATA_MAX_LEN + \
                             YIS_CHECKSUM_SIZE)

/* ==================== 协议解析状态 ==================== */

typedef enum
{
    YIS_PARSE_HEADER_1 = 0,
    YIS_PARSE_HEADER_2,
    YIS_PARSE_TID,
    YIS_PARSE_LEN,
    YIS_PARSE_DATA,
    YIS_PARSE_CHECKSUM_1,
    YIS_PARSE_CHECKSUM_2

} YIS_ParseState_t;

/* ==================== 接收数据包结构 ==================== */

typedef struct
{
    uint8_t buffer[YIS_PACKET_MAX_LEN];

    uint16_t index;
    uint16_t tid;

    uint8_t data_len;
    uint8_t ck1;
    uint8_t ck2;

    YIS_ParseState_t state;

} YIS_packet_t;

/* ==================== 传感器解析数据 ==================== */

typedef struct
{
    float accel[3];       // 三轴加速度，单位 m/s²
    float euler[3];       // Pitch、Roll、Yaw，单位 °
    uint16_t tid;         // 数据帧序号
    uint8_t data_len;     // DATA 数据域长度

} YIS_Data_t;

/* ==================== 初始化与接收接口 ==================== */

void IMU_init(void);
void IMU_RxStart(void);

void IMU_OnUartError(uint32_t error_code);
void IMU_RxWatchdog(void);

/* ==================== 数据读取接口 ==================== */

float IMU_getYaw(void);

void IMU_getAcc(float returnData[3]);

/* 将当前航向设为零度 */
void IMU_resetYaw(void);

/* 调试接口 */
void IMU_prob(void);

/* ==================== 调试统计变量 ==================== */

extern volatile uint32_t imu_byte_cnt;
extern volatile uint32_t imu_pkt_cnt;
extern volatile uint32_t imu_cs_err;
extern volatile uint32_t imu_err_cnt;
extern volatile uint32_t imu_last_err;

/* 最近一次完整接收帧 */
extern volatile uint8_t imu_last_raw[64];
extern volatile uint8_t imu_last_raw_len;

#endif /* __DVC_YIS320_H__ */
