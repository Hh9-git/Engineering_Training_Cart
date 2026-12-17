#include "visual_unpack.h"
#include "visual_instruction.h"
#include "drv_usart.h"
#include "QR.h"

/* USART1 DMA 接收配置 */
#define VISUAL_RX_BUF_SIZE  32U

static uint8_t visual_rx_buf[VISUAL_RX_BUF_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));

/* 全局视觉数据 */
VISUAL_DATA VIS_RX;
uint8_t color_task[TASK_COLOR_NUM];

/* 接收调试统计 */
volatile uint32_t visual_rx_cnt = 0U;
volatile uint32_t visual_rx_callback_cnt = 0U;
volatile uint16_t visual_rx_last_size = 0U;
volatile uint8_t visual_rx_last_data[32];


volatile uint32_t visual_tray_seq = 0U;
volatile uint32_t visual_ring_seq = 0U;
volatile uint32_t visual_block_seq = 0U;

/**
 * @brief 视觉模块初始化
 */
void Visual_Data_Init(void)
{
    /* 初始化视觉数据结构 */
    VIS_RX = (VISUAL_DATA){0};

    /* 初始化颜色任务 */
    for (uint8_t i = 0U; i < TASK_COLOR_NUM; i++)
        color_task[i] = 0U;

    /* 初始化二维码模块 */
    QR_Init();

    /* 启动 USART1 DMA 接收 */
    AttachInterrupt_UART_DMA(
        &huart1,
        visual_rx_buf,
        VISUAL_RX_BUF_SIZE,
        Visual_UART_RxCallback
    );
}

/**
 * @brief USART1 DMA 接收回调
 */
void Visual_UART_RxCallback(uint8_t *pData, uint16_t size)
{
    if (pData == NULL || size == 0U)
        return;

    visual_rx_callback_cnt++;
    visual_rx_last_size = size;
    visual_rx_cnt += size;

    /* 保存最近一次接收数据 */
    uint16_t copy_size = size;

    if (copy_size > sizeof(visual_rx_last_data))
        copy_size = sizeof(visual_rx_last_data);

    for (uint16_t i = 0U; i < copy_size; i++)
        visual_rx_last_data[i] = pData[i];

    /* 数据解包 */
    Visual_Data_Unpack(pData, size);
}


/**
 * @brief 视觉数据解包
 */
void Visual_Data_Unpack(uint8_t *pData, uint16_t size)
{
    if (pData == NULL || size < 4U)
        return;

    /* 校验帧头和帧尾 */
    if (pData[0] != 0x66U || pData[size - 1U] != 0x77U)
        return;

    /* 根据功能码分发 */
    switch (pData[1])
    {
        case 0x01U:     // 二维码颜色（1~6）
            if (size == 9U)
                QR_Color_Unpack(pData, size);
            break;

    case 0x02U:     // 物料盘中心坐标
    if (size == 7U)
    {
        Visual_TrayCenter_Instruction(pData, size);
        visual_tray_seq++;
    }
    break;

        case 0x03U:     // 物料坐标
            if (size == 8U)
            {
                Visual_BlockPosition_Instruction(pData, size);
                visual_block_seq++;
            }
            break;

        case 0x04U:     // 抓取位置
            if (size == 4U)
                Visual_Grab_Instruction(pData, size);
            break;

       case 0x05U:     // 色环校准坐标
    if (size == 7U)
    {
        Visual_RingCalibration_Instruction(pData, size);
        visual_ring_seq++;
    }
    break;
        case 0x06U:     // 放置色环物料
            if (size == 4U)
                Visual_PutRing_Instruction(pData, size);
            break;

        case 0x07U:     // 放置码垛物料
            if (size == 4U)
                Visual_PutStack_Instruction(pData, size);
            break;

        case 0x08U:     // 二维码放置顺序（1~3）
            if (size == 9U)
                QR_Order_Unpack(pData, size);
            break;

        default:
            break;
    }
}