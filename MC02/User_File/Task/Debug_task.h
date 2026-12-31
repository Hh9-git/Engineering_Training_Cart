#ifndef DEBUG_TASK_H
#define DEBUG_TASK_H

#include "main.h"



/* UART7 复用模式切换：0 = 比赛串口屏 (921600)，1 = 蓝牙调试模块 (HC-04) */
#define DEBUG_USE_BLUETOOTH   1
#define DEBUG_BT_BAUDRATE     9600U   /* HC-04 出厂默认 9600，若已 AT 改过可改为 115200U */

void Debug_Init(void);
void Debug_Task(void *argument);
void Remote_Callback(void);

#endif