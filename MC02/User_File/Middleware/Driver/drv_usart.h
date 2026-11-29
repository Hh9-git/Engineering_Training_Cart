
#ifndef DRV_USART_H
#define DRV_USART_H

#include "main.h"

/* ==================== 串口配置 ==================== */

#define PRINT_UART       huart7
#define WAIT_DELAY       100U


/* ==================== UART 驱动接口 ==================== */

#ifdef HAL_UART_MODULE_ENABLED

#include "usart.h"

/**
 * @brief UART DMA 接收回调函数类型
 * @param pData 接收数据缓冲区
 * @param size  本次接收数据长度
 */
typedef void (*UART_DMA_Callback_t)(uint8_t *pData, uint16_t size);


/**
 * @brief UART DMA 中断注册信息
 */
typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t *UART_RxBuf;
    uint16_t UART_RxBuf_Size;
    UART_DMA_Callback_t UART_Callback;

} UART_DMA_Interrupt_t;


/**
 * @brief 注册并启动 UART DMA 接收
 */
void AttachInterrupt_UART_DMA(
    UART_HandleTypeDef *huart,
    uint8_t *pData,
    uint16_t RxBuf_Size,
    UART_DMA_Callback_t UART_Callback
);


/**
 * @brief UART 格式化打印
 */
int UART_Print(char *fmt, ...);


/**
 * @brief 恢复发生接收错误的 UART DMA
 *
 * 发生 UART 错误后，HAL 可能停止 DMA 接收。
 * 需要由任务周期性调用此函数进行恢复。
 */
void UART_DMA_Recover_Error(void);

#endif /* HAL_UART_MODULE_ENABLED */

#endif /* DRV_USART_H */
