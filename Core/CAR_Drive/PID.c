/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    PID.c
  * @brief   并行正交PD控制器实现 (简化版)
  *          直立环: rx_float[1](pitch角速度) → PD → 平均PWM
  *          导向环: rx_float[0](yaw角) → PD → 差分PWM
  *          电机A = 平均PWM + 差分PWM
  *          电机B = 平均PWM - 差分PWM
  *
  *  物理建模:
  *     控制环路:
  *         内环(816Hz) 直立环 + 导向环
  *         外环(50Hz)  速度环 (暂未实现)
  *       
  *       
  *     直立环&导向环:  
  *            电机输出PWM: 载波10Khz, CCR范围 0~1199
  *            陀螺仪输入:  816Hz, 0延迟, %.2f精度
  *                         |yaw|>60° 时 pitch 数据严重干扰
  *     速度环:  
  *            目标角度:输入范围-2度-2度(避免过大加速度导致的回程继续加速度)
  *            编码器平均编码值瞬态输入:(编码值A+B)/20ms获取,预计+-(160)  
  *                         
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "PID.h"
#include "moter.h"
#include "headerAll.h"

/* -------------------------------------------------------------------------- */
/*                      PD 参数 (全局, 直接改)                                 */
/* -------------------------------------------------------------------------- */
float g_balance_kp     = 50.0f;   /* 直立环比例 */
float g_balance_kd     = 200.0f;  /* 直立环微分 */
float g_turn_kp        = 50.0f;   /* 导向环比例 */
float g_turn_kd        = 200.0f;  /* 导向环微分 */

float g_speed_kp       = 0.3f;    /* 速度环比例 */
float g_speed_ki       = 0.02f;   /* 速度环积分 */

/* -------------------------------------------------------------------------- */
/*                      PD 内部状态                                           */
/* -------------------------------------------------------------------------- */
static float   s_balance_prev_err;  /* 直立环: 上一次误差 (微分用) */
static float   s_turn_prev_err;     /* 导向环: 上一次误差 (微分用) */
static uint8_t s_enabled;           /* 使能标志 */
static uint8_t s_debug_toggle;      /* 调试输出分频 (隔次发送) */

/* -------------------------------------------------------------------------- */
/*                      速度环内部状态                                        */
/* -------------------------------------------------------------------------- */
static float   s_speed_integral;    /* 速度积分累积 */
static int32_t s_encoder_accum;     /* 编码器累加值 (两次PI更新之间) */
static uint16_t s_speed_decim;      /* 降频计数器 */
static float   s_balance_target;    /* 速度环输出: 目标角度 */

/* -------------------------------------------------------------------------- */
/*                      API                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief  初始化PD (清零历史误差)
  */
void PID_Balance_Init(void)
{
    s_balance_prev_err = 0.0f;
    s_turn_prev_err    = 0.0f;
    s_debug_toggle     = 0;
    s_enabled = 0;

    s_speed_integral   = 0.0f;
    s_encoder_accum    = 0;
    s_speed_decim      = 0;
    s_balance_target   = 0.0f;
}

/**
  * @brief  并行PD更新, 每控制周期调用一次
  *
  *         ##### 直立环 (平衡) #####
  *         误差 = target - rx_float[1]  (pitch角速度)
  *         out  = -(Kp*err + Kd*Δerr)
  *
  *         ##### 导向环 (转向) #####
  *         误差 = target - rx_float[0]  (yaw角)
  *         out  = Kp*err + Kd*Δerr
  *
  *         电机A = 直立out + 导向out
  *         电机B = 直立out - 导向out
  */
void PID_Balance_Update(float balance_target, float turn_target)
{
    float error_balance, error_turn;
    float out_balance, out_turn;
    float balance_p_term, balance_d_term;  /* Kp/Kd 分量, 调试用 */
    float pwm_a, pwm_b;
    int16_t speed_a, speed_b;

    if (!s_enabled) return;

    /* 无新数据, 跳过 */
    if (rx_frame_len == 0) return;

    /* ================================================================ */
    /*  直立环: pitch角速度 → 平均PWM                                   */
    /* ================================================================ */
#if 1
    error_balance   = balance_target - rx_float[1];
    balance_p_term  = g_balance_kp * error_balance;
    balance_d_term  = g_balance_kd * (error_balance - s_balance_prev_err);
    out_balance     = -(balance_p_term + balance_d_term);
    s_balance_prev_err = error_balance;
#else
    out_balance = 0.0f;
#endif

    /* ================================================================ */
    /*  导向环: yaw角 → 差分PWM                                         */
    /* ================================================================ */
#if 0
    error_turn = turn_target - rx_float[0];
    out_turn   = g_turn_kp * error_turn
               + g_turn_kd * (error_turn - s_turn_prev_err);
    s_turn_prev_err = error_turn;
#else
    out_turn = 0.0f;
#endif

    /* ---- 正交合成 ---- */
    pwm_a = out_balance + out_turn;
    pwm_b = out_balance - out_turn;

    /* ---- 限幅 ---- */
    if (pwm_a > TB6612_PWM_MAX)  pwm_a = TB6612_PWM_MAX;
    if (pwm_a < -TB6612_PWM_MAX) pwm_a = -TB6612_PWM_MAX;
    if (pwm_b > TB6612_PWM_MAX)  pwm_b = TB6612_PWM_MAX;
    if (pwm_b < -TB6612_PWM_MAX) pwm_b = -TB6612_PWM_MAX;

    speed_a = (int16_t)pwm_a;
    speed_b = (int16_t)pwm_b;

    /* ---- 输出 ---- */
    MotorA_SetSpeed(speed_a);
    MotorB_SetSpeed(speed_b);

    /* 消费完毕, 清零帧标志 */
    rx_frame_len = 0;

    /* 调试输出: 每两次PID更新发送一次, 减少数据量 */
#if 1   // 后续可能会用, 不要删除
    s_debug_toggle = !s_debug_toggle;
    if (s_debug_toggle)
    {
        uint8_t a[64];
        int len = sprintf((char *)a, "%.2f,%.2f,%d,%d,%.2f,%.2f\r\n",
                          rx_float[0], rx_float[1],
                          speed_a, speed_b,
                          balance_p_term, balance_d_term);
        HAL_UART_Transmit_DMA(&huart1, a, (uint16_t)len);
    }
#endif
}

/* -------------------------------------------------------------------------- */
/*                      速度环 (外环, ~51Hz)                                   */
/* -------------------------------------------------------------------------- */

#define SPEED_LOOP_DECIM  16    /* 816Hz / 16 ≈ 51Hz */

/**
  * @brief  速度PI控制: 编码器平均值 → 目标角度
  *         编码器在 816Hz 下逐帧累加, 每 16 帧 (~51Hz) 执行一次 PI 更新
  * @retval 目标角度 (deg), 供直立环使用
  */
float PID_Speed_Update(void)
{
#if 1  /* 速度环使能 */
    int16_t encA, encB;
    float speed_avg, error, p_term;

    if (!s_enabled)      return s_balance_target;
    if (rx_frame_len == 0) return s_balance_target;

    /* 读取两轮编码器增量并取平均 */
    encA = EncoderA_GetDelta();
    encB = EncoderB_GetDelta();
    s_encoder_accum += (encA + encB) / 2;

    s_speed_decim++;
    if (s_speed_decim >= SPEED_LOOP_DECIM)
    {
        /* 平均每帧编码增量 ≈ 轮速 */
        speed_avg = (float)s_encoder_accum / (float)SPEED_LOOP_DECIM;
        s_encoder_accum = 0;
        s_speed_decim   = 0;

        /* PI: 目标速度 = 0 */
        error  = 0.0f - speed_avg;
        p_term = g_speed_kp * error;
        s_speed_integral += g_speed_ki * error;

        /* 积分限幅 (抗饱和) */
        if (s_speed_integral >  3.0f) s_speed_integral =  3.0f;
        if (s_speed_integral < -3.0f) s_speed_integral = -3.0f;

        s_balance_target = p_term + s_speed_integral;

        /* 目标角度限幅 ±5°, 避免过大倾角导致失控 */
        if (s_balance_target >  5.0f) s_balance_target =  5.0f;
        if (s_balance_target < -5.0f) s_balance_target = -5.0f;
    }
#else
    s_balance_target = 0.0f;
#endif
    return s_balance_target;
}

/**
  * @brief  使能/失能
  */
void PID_Enable(uint8_t enable)
{
    if (enable)
    {
        s_balance_prev_err = 0.0f;
        s_turn_prev_err    = 0.0f;
        s_speed_integral   = 0.0f;
        s_encoder_accum    = 0;
        s_speed_decim      = 0;
        s_balance_target   = 0.0f;
        s_enabled = 1;
    }
    else
    {
        s_enabled = 0;
        MotorA_SetSpeed(0);
        MotorB_SetSpeed(0);
    }
}
