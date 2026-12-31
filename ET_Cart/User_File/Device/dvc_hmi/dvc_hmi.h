#ifndef DVC_HMI_H
#define DVC_HMI_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ==================== UART 配置 ==================== */

#define TJC_UART       huart7
#define TJC_UART_INS   UART7

extern UART_HandleTypeDef huart7;

/* ==================== Console27 控件属性配置 ==================== */
/* 若底盘页 d0~d9 为数字控件(.val)，将此宏改为 0；若为文本控件(.txt)，保持 1 */
#define HMI_DRIVE_USE_TXT   1U
/* 若比赛页 t4/t5 为数字控件(.val)，将此宏改为 0；若为文本控件(.txt)，保持 1 */
#define HMI_RACE_CNT_TXT    1U

/* ==================== 实时地图坐标映射（Clean.HMI / field27） ==================== */
/* 场地左下角为 (0,0)，向右 X+，向上 Y+，车头朝右为 0° 逆时针为正。
 * 默认按右下启停区 2 中心 (2250, 150)、开机车头朝上(+90°) 配置；
 * 若改在右上启停区 1 启动，把 HMI_MAP_ORIGIN_Y 改为 2250 即可。 */
#define HMI_MAP_ORIGIN_X    2250
#define HMI_MAP_ORIGIN_Y    150
#define HMI_MAP_ROTATE_DEG  0
#define HMI_MAP_YAW_OFFSET  90

/* ==================== 页面与命令 ID 定义 ==================== */

typedef enum
{
    HMI_PAGE_START  = 0x00U,  /* 首页 */
    HMI_PAGE_RACE   = 0x01U,  /* 比赛显示 */
    HMI_PAGE_DRIVE  = 0x02U,  /* 底盘观测 */
    HMI_PAGE_ACTION = 0x03U,  /* 整车动作 */
    HMI_PAGE_MAP    = 0x04U   /* 实时地图（Clean.HMI） */
} HMI_Page_e;

typedef enum
{
    HMI_CMD_NONE       = 0x00U,
    HMI_CMD_STOP       = 0x10U,  /* 停止 */
    HMI_CMD_FWD        = 0x11U,  /* 前进 */
    HMI_CMD_BACK       = 0x12U,  /* 后退 */
    HMI_CMD_LEFT       = 0x13U,  /* 左移 */
    HMI_CMD_RIGHT      = 0x14U,  /* 右移 */
    HMI_CMD_ROT_L      = 0x15U,  /* 左旋 */
    HMI_CMD_ROT_R      = 0x16U,  /* 右旋 */
    HMI_CMD_CLAW_OPEN  = 0x21U,  /* 夹爪打开 */
    HMI_CMD_CLAW_CLOSE = 0x22U,  /* 夹爪闭合 */
    HMI_CMD_LIFT_UP    = 0x23U,  /* 上升 */
    HMI_CMD_LIFT_DOWN  = 0x24U   /* 下降 */
} HMI_Cmd_e;

/* 动作回调类型（在任务上下文调用，切勿在其中使用阻塞延时） */
typedef void (*HMI_ActionCallback_t)(HMI_Cmd_e cmd);

/* ==================== 环形缓冲区配置 ==================== */

#define RINGBUFFER_LEN 512U

void initRingBuffer(void);
void write1ByteToRingBuffer(uint8_t data);
void deleteRingBuffer(uint16_t size);
uint16_t getRingBufferLength(void);
uint8_t read1ByteFromRingBuffer(uint16_t position);
uint8_t isRingBufferOverflow(void);

/* ==================== HMI 初始化与周期轮询 ==================== */

void HMI_Init(void);
void HMI_SetActionCallback(HMI_ActionCallback_t cb);

/* 仅解析接收帧并处理安全超时（无刷新参数时可用） */
void HMI_Process(void);

/**
 * @brief 周期轮询入口（建议每 5 ms 在任务上下文调用，禁止在中断中调用）
 * @param measured 长度 10 的实测整数数组：
 *                 [0]X(mm), [1]Y(mm), [2]航向(度),
 *                 [3]Vx(mm/s), [4]Vy(mm/s), [5]角速度(度/s),
 *                 [6]左前(rpm), [7]右前(rpm), [8]左后(rpm), [9]右后(rpm)
 * @param qr       以 '\0' 结尾的任务码字符串（如 "123+321"，传 NULL 保持原值）
 * @param grabbed  正确抓取数量
 * @param placed   正确放置数量
 */
void HMI_Poll(const int measured[10], const char *qr, int grabbed, int placed);

/* 中断与看门狗接口（供 drv_usart.c / Debug_task.c 调用） */
void HMI_RxWatchdog(void);
void HMI_OnRxComplete(void);
void HMI_OnUartError(uint32_t error_code);

/* ==================== 安全授权与比赛页控制 ==================== */

/* 设置调试授权（默认 false 锁定；需先验证限位、超时与急停后再开启） */
void HMI_SetDebugAllowed(bool allowed);
/* 设置比赛状态（true 时强制拒绝调试并锁定动作） */
void HMI_SetRaceMode(bool in_race);
/* 清除因接收溢出/串口故障触发的安全锁定并重启接收 */
void HMI_ClearFaultLock(void);

/* 比赛页返回热区开关：lock=true 发 tsw m0,0；lock=false 发 tsw m0,1 */
void HMI_Race_LockBack(bool lock);
/* 新一轮任务前重置比赛页显示（清空 t0~t5 与缓存任务码） */
void HMI_Race_Reset(void);

/* 状态查询 */
HMI_Page_e HMI_GetPage(void);
bool HMI_IsDebugReady(void);
bool HMI_IsFaultLocked(void);

/* ==================== 调试统计变量 ==================== */

extern volatile uint32_t hmi_rx_callback_cnt;
extern volatile uint32_t hmi_rx_byte_cnt;
extern volatile uint32_t hmi_rx_error_cnt;
extern volatile uint32_t hmi_frame_ok_cnt;
extern volatile uint32_t hmi_frame_error_cnt;
extern volatile uint32_t hmi_ring_overflow_cnt;
extern volatile uint8_t  hmi_current_page;
extern volatile uint8_t  hmi_last_cmd;

/* ==================== 底层发送接口 ==================== */

HAL_StatusTypeDef HMI_Send_Raw(const char *cmd);
HAL_StatusTypeDef HMI_Send_String(const char *name, const char *data);
HAL_StatusTypeDef HMI_Send_Number(const char *name, int num);
HAL_StatusTypeDef HMI_Send_Float(const char *name, float num);

#endif /* DVC_HMI_H */
