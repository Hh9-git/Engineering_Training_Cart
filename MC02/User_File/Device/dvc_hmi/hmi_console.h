#ifndef HMI_CONSOLE_H
#define HMI_CONSOLE_H

#include "dvc_hmi.h"

/* 比赛页抓取/放置计数（由主任务按实际结果更新） */
extern volatile int hmi_grabbed_cnt;
extern volatile int hmi_placed_cnt;

/**
 * @brief 初始化 Console27 控制台（串口接收 + 动作回调 + 默认安全锁定）
 */
void HMI_Console_Init(void);

/**
 * @brief 周期轮询 Console27（建议每 5 ms 在任务上下文调用）
 *        内部自动采集底盘 d0~d9、二维码任务码并驱动 HMI_Poll
 */
void HMI_Console_Poll(void);

#endif /* HMI_CONSOLE_H */
