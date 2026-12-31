#ifndef DVC_HC04_H
#define DVC_HC04_H

#include "main.h"

void HC04_Init(uint32_t baudrate);
void HC04_Poll(void);
void HC04_RxWatchdog(void);
void HC04_OnRxComplete(void);
void HC04_OnUartError(void);

#endif
