
#ifndef DVC_HMI_H
#define DVC_HMI_H

#include "main.h"

/* ==================== UART 配置 ==================== */

#define TJC_UART       huart7
#define TJC_UART_INS   UART7

extern UART_HandleTypeDef huart7;

/* ==================== 环形缓冲区配置 ==================== */

#define RINGBUFFER_LEN 512U

void initRingBuffer(void);
void write1ByteToRingBuffer(uint8_t data);
void deleteRingBuffer(uint16_t size);
uint16_t getRingBufferLength(void);
uint8_t read1ByteFromRingBuffer(uint16_t position);
uint8_t isRingBufferOverflow(void);

/* ==================== HMI 初始化与接收 ==================== */

void HMI_Init(void);
void HMI_Process(void);
void HMI_RxWatchdog(void);
void HMI_OnRxComplete(void);
void HMI_OnUartError(uint32_t error_code);

/* ==================== HMI 控件数据 ==================== */

extern volatile uint8_t h0_value;
extern volatile uint8_t h1_value;

/* ==================== HMI 调试变量 ==================== */

extern volatile uint32_t hmi_rx_callback_cnt;
extern volatile uint32_t hmi_rx_byte_cnt;
extern volatile uint32_t hmi_rx_error_cnt;
extern volatile uint32_t hmi_frame_ok_cnt;
extern volatile uint32_t hmi_frame_error_cnt;
extern volatile uint32_t hmi_ring_overflow_cnt;

/* ==================== HMI 发送接口 ==================== */

void tjc_send_string(char *str);
void tjc_send_txt(char *objname, char *attribute, char *txt);
void tjc_send_val(char *objname, char *attribute, int val);
void tjc_send_nstring(char *str, unsigned char str_length);

HAL_StatusTypeDef HMI_Send_String(char *name, char *data);
HAL_StatusTypeDef HMI_Send_Number(char *name, int num);
HAL_StatusTypeDef HMI_Send_Float(char *name, float num);

/* ==================== 兼容旧接口 ==================== */

void intToStr(int num, char *str);
void uart_send_char(char ch);
void uart_send_string(char *str);

/* ==================== 旧环形缓冲区宏接口 ==================== */

#define usize       getRingBufferLength()
#define code_c()    initRingBuffer()
#define udelete(x)  deleteRingBuffer(x)
#define u(x)        read1ByteFromRingBuffer(x)

extern uint32_t msTicks;

#endif /* DVC_HMI_H */
