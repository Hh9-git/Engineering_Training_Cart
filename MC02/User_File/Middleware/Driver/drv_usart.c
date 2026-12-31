
#include "drv_usart.h"
#include "dvc_ops.h"
#include "dvc_hmi.h"
#include "dvc_hc04.h"
#include "Debug_task.h"



/* =========================================================
 * UART 打印
 * ========================================================= */

#ifdef HAL_UART_MODULE_ENABLED

char UART_TxBuf[128] = {0};

int UART_Print(char *fmt, ...)
{
    int ret;

    va_list ap;
    va_start(ap, fmt);
    ret = vsnprintf(UART_TxBuf, sizeof(UART_TxBuf), fmt, ap);
    va_end(ap);

    if (ret > 0)
    {
        if (ret >= (int)sizeof(UART_TxBuf))
        {
            ret = sizeof(UART_TxBuf) - 1;
        }

        HAL_UART_Transmit(&PRINT_UART,
                          (uint8_t *)UART_TxBuf,
                          (uint16_t)ret,
                          HAL_MAX_DELAY);
    }

    return ret;
}

/* =========================================================
 * UART DMA 注册管理
 * ========================================================= */

#define UART_DMA_MAX_SOURCE  6U

static uint8_t UART_DMA_Function_Count = 0U;

static UART_DMA_Interrupt_t UART_DMA_ItSource_Array[UART_DMA_MAX_SOURCE];

/**
 * @brief 注册 UART DMA 接收源并启动 ReceiveToIdle DMA
 */
void AttachInterrupt_UART_DMA(
    UART_HandleTypeDef *huart,
    uint8_t *pData,
    uint16_t RxBuf_Size,
    void (*UART_Callback)(uint8_t *pData, uint16_t size))
{
    if ((huart == NULL) ||
        (pData == NULL) ||
        (RxBuf_Size == 0U) ||
        (UART_Callback == NULL))
    {
        return;
    }

    if (UART_DMA_Function_Count >= UART_DMA_MAX_SOURCE)
    {
        return;
    }

    UART_DMA_Interrupt_t *slot =
        &UART_DMA_ItSource_Array[UART_DMA_Function_Count];

    slot->huart = huart;
    slot->UART_RxBuf = pData;
    slot->UART_RxBuf_Size = RxBuf_Size;
    slot->UART_Callback = UART_Callback;

    /* 先登记，再启动接收 */
    UART_DMA_Function_Count++;

    HAL_UARTEx_ReceiveToIdle_DMA(
        huart,
        slot->UART_RxBuf,
        slot->UART_RxBuf_Size);
}
/* =========================================================
 * UART DMA 接收事件分发
 * ========================================================= */

void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    /* OPS：忽略 USART10 DMA 半传输中断 */
    if (huart->Instance == USART10 &&
        HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
    {
        return;
    }

    for (uint8_t i = 0U; i < UART_DMA_Function_Count; i++)
    {
        UART_DMA_Interrupt_t *slot = &UART_DMA_ItSource_Array[i];

        if (slot->huart == huart)
        {
            /* 先处理接收数据 */
            slot->UART_Callback(slot->UART_RxBuf, Size);

            /* 再重新启动 DMA 接收 */
            HAL_UARTEx_ReceiveToIdle_DMA(
                huart,
                slot->UART_RxBuf,
                slot->UART_RxBuf_Size);

            break;
        }
    }
}


/* =========================================================
 * UART 中断接收完成统一分发
 * ========================================================= */

/**
 * @brief HAL UART 单字节中断接收完成回调
 *
 * 注意：全工程只保留这一份 HAL_UART_RxCpltCallback。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return;
    }

    /* UART7 单字节中断接收：蓝牙手柄 / HMI 串口屏二选一 */
    if (huart->Instance == UART7)
    {
#if DEBUG_USE_BLUETOOTH
        HC04_OnRxComplete();
#else
        HMI_OnRxComplete();
#endif
        return;
    }

    /* 其他使用 HAL_UART_Receive_IT 的串口在这里继续分发 */
}

/* =========================================================
 * UART 接收错误统一分发
 * ========================================================= */

static UART_HandleTypeDef *UART_RxError_Source = NULL;

/**
 * @brief HAL UART 错误回调
 *
 * 注意：全工程只保留这一份 HAL_UART_ErrorCallback。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return;
    }

    /* OPS：USART10 */
    if (huart->Instance == USART10)
    {
        OPS_OnUartError();
        return;
    }
    /* UART7：蓝牙手柄 / HMI 串口屏 */
    if (huart->Instance == UART7)
    {
#if DEBUG_USE_BLUETOOTH
        HC04_OnUartError();
#else
        HMI_OnUartError(huart->ErrorCode);
#endif
        return;
    }

    /* 其他 DMA 串口：记录错误源，交给任务恢复 */
    UART_RxError_Source = huart;
}

/* =========================================================
 * UART DMA 错误恢复
 * ========================================================= */

void UART_DMA_Recover_Error(void)
{
    if (UART_RxError_Source == NULL)
    {
        return;
    }

    UART_HandleTypeDef *huart = UART_RxError_Source;

    UART_RxError_Source = NULL;

    for (uint8_t i = 0U; i < UART_DMA_Function_Count; i++)
    {
        UART_DMA_Interrupt_t *slot = &UART_DMA_ItSource_Array[i];

        if (slot->huart == huart)
        {
            HAL_UARTEx_ReceiveToIdle_DMA(
                huart,
                slot->UART_RxBuf,
                slot->UART_RxBuf_Size);

            break;
        }
    }
}

#endif /* HAL_UART_MODULE_ENABLED */
