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
  *         外环(~20Hz) 速度环: 每 N 次直立环触发一次速度PI
  *
  *
  *     直立环&导向环:
  *            电机输出PWM: 载波10Khz, CCR范围 0~1199
  *            陀螺仪输入:  816Hz, 0延迟, %.2f精度
  *                         |yaw|>60° 时 pitch 数据严重干扰
  *            陀螺仪补偿：当前重心和陀螺仪 = 0不匹配，大概在设置直立环补偿 = 7-5之间比较合适
  *
  *    速度环:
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
float g_balance_kp     = 70.0f;   /* 直立环比例 */
float g_balance_kd     = 800.0f;  /* 直立环微分 */
float g_turn_kp        = 60.0f;   /* 导向环比例 */
float g_turn_kd        = 300.0f;  /* 导向环微分 */

float g_speed_kp       = 0.03f;    /* 速度环比例 */
float g_angle_add      = 9.0f;      /* 陀螺仪补偿 */

/* -------------------------------------------------------------------------- */
/*                      内部状态                                              */
/* -------------------------------------------------------------------------- */
static float   s_balance_prev_err;  /* 直立环: 上一次误差 (微分用) */
static float   s_turn_prev_err;     /* 导向环: 上一次误差 (微分用) */
static uint8_t s_enabled;           /* 使能标志 */
static uint8_t s_debug_toggle;      /* 调试输出分频 (隔次发送) */

/* 速度环状态 */
#define SPEED_LOOP_INTERVAL  40    /* 每 N 次调用 → 1 次 PI (816/N ≈ Hz) */
#define SPEED_OUTPUT_MAX     2.0f  /* 目标角度输出限幅 ±deg */
#define BALANCE_DEADZONE_DEG 0.0f  /* 直立环死区 ±deg, 0=关闭 */
#define PWM_KICK              50   /* 输出偏移, 克服静摩擦快速出死区 */

static int32_t s_encoder_accum;     /* 编码器累加值 */
static uint16_t s_speed_divider;    /* 调用次数计数 */
static float   s_balance_target;    /* 速度环输出: 目标角度 */

/* -------------------------------------------------------------------------- */
/*                      API                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief  初始化 (清零所有历史误差)
  */
void PID_Balance_Init(void)
{
    s_balance_prev_err = 0.0f;
    s_turn_prev_err    = 0.0f;
    s_debug_toggle     = 0;
    s_enabled = 0;

    s_encoder_accum    = 0;
    s_speed_divider    = 0;
    s_balance_target   = 0.0f;
}

/* ======================================================================== */
/*                      速度环 (外环, ~20Hz)                                  */
/* ======================================================================== */

/**
  * @brief  速度PI: 编码器平均值 → 目标角度
  *         与 PID_Balance_Update 同步调用 (同频, 同 rx_frame_len 门控),
  *         每 SPEED_LOOP_INTERVAL 次调用执行一次 PI, 等效于
  *         "N次直立环 → 1次速度环".
  * @retval 目标角度 (deg), 传给直立环
  */
float PID_Speed_Update(void)
{
#if 1  /* 速度环使能 (调通直立环后再开) */
    int16_t encA, encB;

    if (!s_enabled)           return s_balance_target;
    if (rx_frame_len == 0)    return s_balance_target;

    /* 读取两轮编码器增量, 取平均后累加 */
    encA = EncoderA_GetDelta();
    encB = EncoderB_GetDelta();
    s_encoder_accum += (encA + encB) / 2;

    s_speed_divider++;
    if (s_speed_divider >= SPEED_LOOP_INTERVAL)
    {
        float speed_avg = (float)s_encoder_accum / (float)SPEED_LOOP_INTERVAL;
        s_encoder_accum = 0;
        s_speed_divider = 0;

        /* P: 目标速度 = 0 */
        float error  = 0.0f - speed_avg;
        s_balance_target = g_speed_kp * error;

        /* 输出限幅 */
        if (s_balance_target >  SPEED_OUTPUT_MAX) s_balance_target =  SPEED_OUTPUT_MAX;
        if (s_balance_target < -SPEED_OUTPUT_MAX) s_balance_target = -SPEED_OUTPUT_MAX;
    }
#else
    s_balance_target = 0.0f;
#endif
    return s_balance_target;
}

/* ======================================================================== */
/*                      直立环 + 导向环 (内环, 816Hz)                         */
/* ======================================================================== */

/**
  * @brief  并行PD更新, 每控制周期调用一次
  *
  *         ##### 直立环 (平衡) #####
  *         误差 = balance_target - rx_float[1]  (pitch角速度)
  *         out  = -(Kp*err + Kd*Δerr)
  *
  *         ##### 导向环 (转向) #####
  *         误差 = turn_target - rx_float[0]  (yaw角)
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

    /* 无新IMU数据, 跳过 */
    if (rx_frame_len == 0) return;

    balance_target = balance_target + g_angle_add;//陀螺仪补偿
    /* ================================================================ */
    /*  直立环: pitch角速度 → 平均PWM                                   */
    /* ================================================================ */
#if 1
    error_balance   = balance_target - rx_float[1];
    balance_p_term  = g_balance_kp * error_balance;
    balance_d_term  = g_balance_kd * (error_balance - s_balance_prev_err);
    out_balance     = -(balance_p_term + balance_d_term);
    s_balance_prev_err = error_balance;

    /* 死区: |误差| < 0.2° 不输出, prev_err 已更新防止出死区 D 项跳变 */
    if (error_balance <  BALANCE_DEADZONE_DEG &&
        error_balance > -BALANCE_DEADZONE_DEG) {
        out_balance = 0.0f;
    }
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

    /* 摩擦补偿: 输出方向加偏置, 快速摆脱死区 */
    if (pwm_a > 0)      pwm_a += PWM_KICK;
    else if (pwm_a < 0) pwm_a -= PWM_KICK;
    if (pwm_b > 0)      pwm_b += PWM_KICK;
    else if (pwm_b < 0) pwm_b -= PWM_KICK;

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

    /* 调试输出 */
#if 1
    s_debug_toggle++;
    if (s_debug_toggle >= 8)
    {
        s_debug_toggle = 0;
        static uint8_t a[64];
        int len = sprintf((char *)a, "%.2f,%.2f,%d,%d,%.2f,%.2f\r\n",
                          rx_float[0], rx_float[1]-g_angle_add,
                          speed_a, speed_b,
                          balance_p_term, balance_d_term
                          );
        HAL_UART_Transmit_DMA(&huart1, a, (uint16_t)len);
    }
#endif
}

/* ======================================================================== */
/*                      使能/失能                                           */
/* ======================================================================== */

/**
  * @brief  使能/失能
  */
void PID_Enable(uint8_t enable)
{
    if (enable)
    {
        s_balance_prev_err = 0.0f;
        s_turn_prev_err    = 0.0f;
        s_encoder_accum    = 0;
        s_speed_divider    = 0;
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
