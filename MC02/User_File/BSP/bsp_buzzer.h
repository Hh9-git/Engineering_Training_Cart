#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include "main.h"

void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);

/* 设置音调并立即发声。freq_hz 传 0 等同于 Buzzer_Off()。
 * 无源蜂鸣器：音调由 PWM 频率决定，可听范围大约 20Hz ~ 20kHz。 */
void Buzzer_SetTone(uint16_t freq_hz);

/* 启动提示音：上行四音琶音 C5-E5-G5-C6，听感是"就绪"。
 * 阻塞约 0.72s（内部用 osDelay），必须在任务里调用；
 * 调用前要先 Buzzer_Init()。 */
void Buzzer_StartupSound(void);

/* IMU 陀螺零偏标定完成提示音：两声短促的 E6，听感是"完成"。
 * 音区/节奏/时长都和启动音刻意错开，不会听混。
 * 阻塞约 0.33s（内部用 osDelay），必须在任务里调用；
 * 调用前要先 Buzzer_Init()。 */
void Buzzer_CalibrationDoneSound(void);

/* 通用短提示音：按指定频率响 times 声，每声 duration_ms（必须在任务上下文调用） */
void Buzzer_Beep(uint16_t freq_hz, uint16_t duration_ms, uint8_t times);

#endif /* BSP_BUZZER_H */