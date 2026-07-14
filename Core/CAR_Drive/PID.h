/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    PID.h
  * @brief   并行正交PD控制器 (简化版, 无积分)
  *          #if 1 / #if 0 可独立开关直立环和导向环
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __PID_H__
#define __PID_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usual.h"

/* ---- PD 参数 (全局变量, 直接修改即可调参) ---- */
extern float g_balance_kp;   /* 直立环 Kp */
extern float g_balance_kd;   /* 直立环 Kd */
extern float g_balance_ki;   /* 直立环 Ki */
extern float g_turn_kp;      /* 导向环 Kp */
extern float g_turn_kd;      /* 导向环 Kd */

/* ---- 速度环参数 ---- */
extern float g_speed_kp;     /* 速度环 Kp */
extern float g_angle_add;    /* 陀螺仪补偿 */

/* ---- API ---- */
void PID_Balance_Init(void);

/* 速度环 (外环): 编码器 → PI → 目标角度 */
float PID_Speed_Update(void);

/* 直立环+导向环 (内环): 目标角度 → PD → PWM */
void PID_Balance_Update(float balance_target, float turn_target);

void PID_Enable(uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H__ */
