#ifndef VISUAL_REQUEST_H
#define VISUAL_REQUEST_H

#include "main.h"

typedef enum
{
    VISUAL_CMD_IDLE             = 0x00U,
    VISUAL_CMD_QR_CODE          = 0x01U,
    VISUAL_CMD_MATERIAL_TRAY    = 0x02U,
    VISUAL_CMD_MATERIAL         = 0x03U,
    VISUAL_CMD_COLOR_RING       = 0x04U,
    VISUAL_CMD_PLACE_MATERIAL   = 0x05U,
    VISUAL_CMD_GRAB_MATERIAL    = 0x06U,
    VISUAL_CMD_STACKING_RING    = 0x07U
} Visual_RequestCmd_e;

void Visual_Request_Send(Visual_RequestCmd_e cmd, uint8_t target);

void Visual_Request_Idle(void);
void Visual_Request_QR(void);
void Visual_Request_MaterialTray(void);
void Visual_Request_Material(uint8_t color);
void Visual_Request_ColorRing(void);
void Visual_Request_PlaceMaterial(void);
void Visual_Request_GrabMaterial(uint8_t num);
void Visual_Request_StackingRing(void);

#endif