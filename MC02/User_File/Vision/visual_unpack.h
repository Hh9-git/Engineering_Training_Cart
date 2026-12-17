#ifndef VISUAL_UNPACK_H
#define VISUAL_UNPACK_H

#include "main.h"

/* ==================== 数据配置 ==================== */

#define COLOR_NUM       6U
#define TASK_COLOR_NUM  3U


/* ==================== 颜色定义 ==================== */

typedef enum
{
    COLOR_RED = 0,
    COLOR_YELLOW,
    COLOR_BLUE,
    COLOR_GREEN,
    COLOR_BLACK,
    COLOR_LIGHT_BLUE

} Visual_Color;


/* ==================== 视觉数据结构 ==================== */
typedef struct
{
    /* 六种颜色物料坐标 */
    int16_t block_x[COLOR_NUM];
    int16_t block_y[COLOR_NUM];

    /* 色环校准坐标 */
    int16_t rgb_circle_x;
    int16_t rgb_circle_y;
    int16_t rgb_circle_z;

    /* 物料盘中心坐标 */
    int16_t tray_center_x;
    int16_t tray_center_y;

    /* 物料抓取状态及顺序 */
    uint8_t block_grab;
    uint8_t block_order;

    /* 抓取及放置位置代号 */
    uint8_t grab_position;
    uint8_t put_ring_position;
    uint8_t put_stack_position;

} VISUAL_DATA;
/* ==================== 全局变量 ==================== */

/* 视觉数据 */
extern VISUAL_DATA VIS_RX;

/* 比赛颜色任务 */
extern uint8_t color_task[TASK_COLOR_NUM];

extern volatile uint32_t visual_tray_seq;
extern volatile uint32_t visual_ring_seq;
extern volatile uint32_t visual_block_seq;
/* ==================== 接口函数 ==================== */

/* 视觉模块初始化 */
void Visual_Data_Init(void);

/* USART1 DMA 接收回调 */
void Visual_UART_RxCallback(uint8_t *pData, uint16_t size);

/* 视觉数据解包 */
void Visual_Data_Unpack(uint8_t *pData, uint16_t size);

#endif /* VISUAL_UNPACK_H */