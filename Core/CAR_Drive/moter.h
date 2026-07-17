/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tb6612.h
  * @brief   TB6612 双路电机驱动模块头文件
  *          两电机各自独立的 SetSpeed + 编码器读取接口
  ******************************************************************************
  * @attention
  *
  * 硬件连接:
  *   电机A: AIN1-PA2, AIN2-PA3, PWMA-PB6(TIM4_CH1), Encoder-TIM2(PA0/PA1)
  *   电机B: BIN1-PA4, BIN2-PA5, PWMB-PB7(TIM4_CH2), Encoder-TIM3(PA6/PA7)
  * 电气参数：
  *   采用72Mhz主频，则使用10K载波，6预分频，余1200count作为CCR调节范围
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __TB6612_H__
#define __TB6612_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"

/* ---- 电机A 引脚 ---- */
#define MOTOR_A_IN1_PORT        GPIOA
#define MOTOR_A_IN1_PIN         GPIO_PIN_2
#define MOTOR_A_IN2_PORT        GPIOA
#define MOTOR_A_IN2_PIN         GPIO_PIN_3
#define MOTOR_A_PWM_TIM         htim4
#define MOTOR_A_PWM_CHANNEL     TIM_CHANNEL_1

/* ---- 电机B 引脚 ---- */
#define MOTOR_B_IN1_PORT        GPIOA
#define MOTOR_B_IN1_PIN         GPIO_PIN_4
#define MOTOR_B_IN2_PORT        GPIOA
#define MOTOR_B_IN2_PIN         GPIO_PIN_5
#define MOTOR_B_PWM_TIM         htim4
#define MOTOR_B_PWM_CHANNEL     TIM_CHANNEL_2

/* PWM 参数 ----------------------------------------------------------------*/
#define TB6612_PWM_MAX          1199    /* 最大占空比(CCR), ARR=1199, 1200count调节范围 */

/* 编码器参数 --------------------------------------------------------------*/
#define ENCODER_CNT_MID         32767U  /* 中位值 = 65535/2 */

/* 导出函数 ----------------------------------------------------------------*/
void TB6612_Init(void);

/* 电机A */
void    MotorA_SetSpeed(int16_t speed);
int16_t EncoderA_GetDelta(void);

/* 电机B */
void    MotorB_SetSpeed(int16_t speed);
int16_t EncoderB_GetDelta(void);

/* DMA发送编码器数据 */
void Encoder_SendDMA(void);

/* 串口DMA空闲中断接收 ------------------------------------------------------*/
#define UART_RX_BUF_SIZE        256U

void UART_RxIdle_Init(void);
void UART_RxIdleCallback(void);   /* 由USART1_IRQHandler调用 */

/* 解析后的浮点数据 (跳过2字节帧头, 逗号分隔) */
extern float rx_float[3];

/* 帧接收标志: >0 表示收到新数据, PID 消费后清零 */
extern uint16_t rx_frame_len;
extern volatile uint8_t uart_rx_buf[UART_RX_BUF_SIZE];
extern volatile uint16_t last_ndtr; /* 记录上一次NDTR, 用于计算增量 */


/* 主循环调用: 处理累积的完整帧 */
void UART_ProcessFrame(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TB6612_H__ */
