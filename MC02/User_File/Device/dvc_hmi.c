
#include "dvc_hmi.h"
#include "drv_usart.h"

/* ==================== 配置 ==================== */

#define HMI_RX_BUFFER_SIZE  512U
#define HMI_FRAME_SIZE      7U
#define HMI_FRAME_HEADER    0x55U
#define HMI_FRAME_END       0xFFU

/* ==================== 环形缓冲区 ==================== */

typedef struct
{
    uint16_t Head;
    uint16_t Tail;
    uint16_t Length;
    uint8_t Ring_data[HMI_RX_BUFFER_SIZE];
} RingBuffer_t;

static RingBuffer_t ringBuffer;
static uint8_t hmi_rx_byte;

/* ==================== HMI 数据与调试变量 ==================== */

volatile uint8_t h0_value = 0;
volatile uint8_t h1_value = 0;

/* LED 状态，数组下标就是 LED 编号 */
volatile uint8_t led_state[5] = {0};
extern volatile uint8_t led_state[5];

volatile uint32_t hmi_rx_callback_cnt = 0;
volatile uint32_t hmi_rx_byte_cnt = 0;
volatile uint32_t hmi_rx_error_cnt = 0;
volatile uint32_t hmi_frame_ok_cnt = 0;
volatile uint32_t hmi_frame_error_cnt = 0;
volatile uint32_t hmi_ring_overflow_cnt = 0;

/* ==================== 环形缓冲区接口 ==================== */

void initRingBuffer(void)
{
    ringBuffer.Head = 0;
    ringBuffer.Tail = 0;
    ringBuffer.Length = 0;
}

void write1ByteToRingBuffer(uint8_t data)
{
    if (ringBuffer.Length >= HMI_RX_BUFFER_SIZE)
    {
        hmi_ring_overflow_cnt++;
        return;
    }

    ringBuffer.Ring_data[ringBuffer.Tail] = data;
    ringBuffer.Tail = (ringBuffer.Tail + 1U) % HMI_RX_BUFFER_SIZE;
    ringBuffer.Length++;
}

void deleteRingBuffer(uint16_t size)
{
    if (size >= ringBuffer.Length)
    {
        initRingBuffer();
        return;
    }

    ringBuffer.Head = (ringBuffer.Head + size) % HMI_RX_BUFFER_SIZE;
    ringBuffer.Length -= size;
}

uint8_t read1ByteFromRingBuffer(uint16_t position)
{
    if (position >= ringBuffer.Length)
    {
        return 0;
    }

    uint16_t index = (ringBuffer.Head + position) % HMI_RX_BUFFER_SIZE;
    return ringBuffer.Ring_data[index];
}

uint16_t getRingBufferLength(void)
{
    return ringBuffer.Length;
}

uint8_t isRingBufferOverflow(void)
{
    return ringBuffer.Length < HMI_RX_BUFFER_SIZE;
}

/* ==================== HMI 初始化 ==================== */

void HMI_Init(void)
{
    initRingBuffer();

    h0_value = 0;
    h1_value = 0;

    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
    }
}

/* ==================== UART 错误处理 ==================== */

void HMI_OnRxComplete(void)
{
    hmi_rx_callback_cnt++;
    hmi_rx_byte_cnt++;

    write1ByteToRingBuffer(hmi_rx_byte);

    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
    }
}

void HMI_OnUartError(uint32_t error_code)
{
    (void)error_code;

    hmi_rx_error_cnt++;

    /* 终止异常接收并重新启动单字节中断接收 */
    HAL_UART_AbortReceive(&TJC_UART);

    if (HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U) != HAL_OK)
    {
        hmi_rx_error_cnt++;
    }
}

/* ==================== UART 接收看门狗 ==================== */

void HMI_RxWatchdog(void)
{
    if (TJC_UART.RxState == HAL_UART_STATE_READY)
    {
        HAL_UART_Receive_IT(&TJC_UART, &hmi_rx_byte, 1U);
    }
}

/* ==================== HMI 数据解析 ==================== */

void HMI_Process(void)
{
    while (getRingBufferLength() >= HMI_FRAME_SIZE)
    {
        /* 检查帧头和帧尾 */
        if ((read1ByteFromRingBuffer(0) == HMI_FRAME_HEADER) &&
            (read1ByteFromRingBuffer(4) == HMI_FRAME_END) &&
            (read1ByteFromRingBuffer(5) == HMI_FRAME_END) &&
            (read1ByteFromRingBuffer(6) == HMI_FRAME_END))
        {
            uint8_t type  = read1ByteFromRingBuffer(1);
            uint8_t data1 = read1ByteFromRingBuffer(2);
            uint8_t data2 = read1ByteFromRingBuffer(3);

            if (type == 0x01U)
            {
                /* LED 控制帧 */
                if ((data1 < 5U) && (data2 <= 1U))
                {
                    led_state[data1] = data2;
                    hmi_frame_ok_cnt++;
                }
                else
                {
                    hmi_frame_error_cnt++;
                }
            }
            else if (type == 0x02U || type == 0x03U)
            {
                /* 滑块控制帧 */
                if (data1 <= 100U && data2 == 0U)
                {
                    if (type == 0x02U)
                    {
                        h0_value = data1;
                    }
                    else
                    {
                        h1_value = data1;
                    }

                    hmi_frame_ok_cnt++;
                }
                else
                {
                    hmi_frame_error_cnt++;
                }
            }
            else
            {
                hmi_frame_error_cnt++;
            }

            deleteRingBuffer(HMI_FRAME_SIZE);
        }
        else
        {
            /* 帧格式不匹配，丢弃一个字节重新同步 */
            deleteRingBuffer(1U);
            hmi_frame_error_cnt++;
        }
    }
}
/* ==================== HMI 发送函数 ==================== */

/* 发送完整指令：ASCII 正文 + FF FF FF */
static HAL_StatusTypeDef HMI_Send_Format(const char *fmt, ...)
{
    char buf[64];

    va_list ap;
    va_start(ap, fmt);
    int len = vsnprintf(buf, sizeof(buf) - 3U, fmt, ap);
    va_end(ap);

    if (len <= 0)
    {
        return HAL_ERROR;
    }

    if (len > (int)sizeof(buf) - 4)
    {
        return HAL_ERROR;
    }

    buf[len++] = (char)0xFF;
    buf[len++] = (char)0xFF;
    buf[len++] = (char)0xFF;

    return HAL_UART_Transmit(&TJC_UART, (uint8_t *)buf, (uint16_t)len, 100U);
}

HAL_StatusTypeDef HMI_Send_String(char *name, char *data)
{
    return HMI_Send_Format("%s=\"%s\"", name, data);
}

HAL_StatusTypeDef HMI_Send_Number(char *name, int num)
{
    return HMI_Send_Format("%s=%d", name, num);
}

/* 发送两位小数格式的浮点数 */
HAL_StatusTypeDef HMI_Send_Float(char *name, float num)
{
    return HMI_Send_Format("%s=%d", name, (int)(num * 100.0f));
}

/* ==================== 兼容旧接口 ==================== */

void intToStr(int num, char *str)
{
    sprintf(str, "%d", num);
}

void uart_send_char(char ch)
{
    uint8_t data = (uint8_t)ch;
    HAL_UART_Transmit(&TJC_UART, &data, 1U, 100U);
}

void uart_send_string(char *str)
{
    if (str == NULL) return;

    while (*str != '\0')
    {
        uart_send_char(*str++);
    }
}

void tjc_send_string(char *str)
{
    if (str == NULL) return;

    uart_send_string(str);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
}

void tjc_send_txt(char *objname, char *attribute, char *txt)
{
    uart_send_string(objname);
    uart_send_char('.');
    uart_send_string(attribute);
    uart_send_string("=\"");
    uart_send_string(txt);
    uart_send_char('"');
    uart_send_char(0xFF);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
}

void tjc_send_val(char *objname, char *attribute, int val)
{
    char txt[16];

    intToStr(val, txt);

    uart_send_string(objname);
    uart_send_char('.');
    uart_send_string(attribute);
    uart_send_char('=');
    uart_send_string(txt);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
}

void tjc_send_nstring(char *str, unsigned char str_length)
{
    if (str == NULL) return;

    for (uint16_t i = 0; i < str_length; i++)
    {
        uart_send_char(str[i]);
    }

    uart_send_char(0xFF);
    uart_send_char(0xFF);
    uart_send_char(0xFF);
}
