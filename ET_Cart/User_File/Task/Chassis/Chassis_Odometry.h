#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include <stdbool.h>

void Chassis_Odometry_Init(void);
void Chassis_Odometry_Reset(void);
void Chassis_Odometry_Update(void);
bool Chassis_Odometry_IsReady(void);
void Chassis_Odometry_WaitReady(void);
bool Chassis_Odometry_SetPose(float x_mm, float y_mm, float yaw_deg);
float Chassis_Odometry_GetX(void);
float Chassis_Odometry_GetY(void);
float Chassis_Odometry_GetYaw(void);

#endif
