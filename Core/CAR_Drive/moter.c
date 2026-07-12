/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tb6612.c
  * @brief   TB6612 双路电机驱动 + 磁编码器读取
  *          电机A: TIM4_CH1(PWM) + TIM2(Encoder, PA0/PA1)
  *          电机B: TIM4_CH2(PWM) + TIM3(Encoder, PA6/PA7)
  ******************************************************************************
  * @attention
  *
  * TB6612 真值表 (单路):
  *   IN1=0, IN2=0  →  停止
  *   IN1=1, IN2=0  →  正转
  *   IN1=0, IN2=1  →  反转
  *
  * 编码器策略:
  *   计数器初始化为中位值 32767，每次读取 = CNT - 32767，
  *   然后重置回 32767，得到的差值即带符号的有效增量。
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "moter.h"
#include "usart.h"
#include "headerAll.h"



/* Private defines ------------------------------------------------------------*/
#define ABS(x)  ((x) > 0 ? (x) : (-(x)))

/* UART DMA 接收缓冲区 (CIRCULAR模式) */
static uint8_t uart_rx_buf[UART_RX_BUF_SIZE];
static uint8_t echo_buf[UART_RX_BUF_SIZE];    /* 回显缓冲区, 与RX独立 */
static uint16_t last_ndtr = UART_RX_BUF_SIZE; /* 记录上一次NDTR, 用于计算增量 */

/* 解析后的浮点数据 */
float rx_float[3];

/* 帧接收标志: 收到完整帧后置为帧数据长度, PID 消费后清零 */
uint16_t rx_frame_len = 0;

/* 帧累积缓冲区: 跨多次IDLE回调拼合被截断的帧 */
static uint8_t acc_buf[512];
static uint16_t acc_len = 0;

/* 判断是否为帧头: [不可打印字节][0x5A='Z'] */
static inline uint8_t is_hdr(const uint8_t *p)
{
    return ((p[0] < 0x20 || p[0] > 0x7E) && p[1] == 'Z');
}

/* -------------------------------------------------------------------------- */
/*                              初始化                                        */
/* -------------------------------------------------------------------------- */

/**
  * @brief  TB6612 初始化
  *         启动PWM、编码器定时器，计数器置中位
  * @retval None
  */
void TB6612_Init(void)
{
    /* 启动PWM */
    HAL_TIM_PWM_Start(&MOTOR_A_PWM_TIM, MOTOR_A_PWM_CHANNEL);
    HAL_TIM_PWM_Start(&MOTOR_B_PWM_TIM, MOTOR_B_PWM_CHANNEL);

    /* PWM 占空比初始为0 */
    __HAL_TIM_SET_COMPARE(&MOTOR_A_PWM_TIM, MOTOR_A_PWM_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(&MOTOR_B_PWM_TIM, MOTOR_B_PWM_CHANNEL, 0);

    /* IN1=0, IN2=0 (停止) */
    HAL_GPIO_WritePin(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN, GPIO_PIN_RESET);

    /* 启动编码器定时器，计数器中位置位 */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

    __HAL_TIM_SET_COUNTER(&htim2, ENCODER_CNT_MID);
    __HAL_TIM_SET_COUNTER(&htim3, ENCODER_CNT_MID);
}

/* -------------------------------------------------------------------------- */
/*                        电机A 速度控制                                       */
/* -------------------------------------------------------------------------- */

/**
  * @brief  设置电机A速度
  * @param  speed : [-TB6612_PWM_MAX, +TB6612_PWM_MAX], 正=正转, 负=反转, 0=停止
  * @retval None
  */
void MotorA_SetSpeed(int16_t speed)
{
    uint16_t pwm_val;

    /* 限幅 */
    if (speed > TB6612_PWM_MAX)  { speed = TB6612_PWM_MAX; }
    if (speed < -TB6612_PWM_MAX) { speed = -TB6612_PWM_MAX; }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN, GPIO_PIN_RESET);
        pwm_val = (uint16_t)speed;
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN, GPIO_PIN_SET);
        pwm_val = (uint16_t)(-speed);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN, GPIO_PIN_RESET);
        pwm_val = 0;
    }

    __HAL_TIM_SET_COMPARE(&MOTOR_A_PWM_TIM, MOTOR_A_PWM_CHANNEL, pwm_val);
}

/* -------------------------------------------------------------------------- */
/*                        电机B 速度控制                                       */
/* -------------------------------------------------------------------------- */

/**
  * @brief  设置电机B速度
  * @param  speed : [-TB6612_PWM_MAX, +TB6612_PWM_MAX], 正=正转, 负=反转, 0=停止
  * @retval None
  */
void MotorB_SetSpeed(int16_t speed)
{
		speed = -speed;
    uint16_t pwm_val;

    /* 限幅 */
    if (speed > TB6612_PWM_MAX)  { speed = TB6612_PWM_MAX; }
    if (speed < -TB6612_PWM_MAX) { speed = -TB6612_PWM_MAX; }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN, GPIO_PIN_RESET);
        pwm_val = (uint16_t)speed;
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN, GPIO_PIN_SET);
        pwm_val = (uint16_t)(-speed);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN, GPIO_PIN_RESET);
        pwm_val = 0;
    }

    __HAL_TIM_SET_COMPARE(&MOTOR_B_PWM_TIM, MOTOR_B_PWM_CHANNEL, pwm_val);
}

/* -------------------------------------------------------------------------- */
/*                        编码器读取                                          */
/* -------------------------------------------------------------------------- */

/**
  * @brief  读取电机A编码器增量 (TIM2)
  * @retval 有符号增量值 (= 当前CNT - 中位值), 读完后计数器复位到中位
  */
int16_t EncoderA_GetDelta(void)
{
    uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim2);
    int16_t  delta = (int16_t)(cnt - ENCODER_CNT_MID);

    __HAL_TIM_SET_COUNTER(&htim2, ENCODER_CNT_MID);

    return -delta;
}

/**
  * @brief  读取电机B编码器增量 (TIM3)
  * @retval 有符号增量值 (= 当前CNT - 中位值), 读完后计数器复位到中位
  */
int16_t EncoderB_GetDelta(void)
{
    uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim3);
    int16_t  delta = (int16_t)(cnt - ENCODER_CNT_MID);

    __HAL_TIM_SET_COUNTER(&htim3, ENCODER_CNT_MID);

    return -delta;
}

/* -------------------------------------------------------------------------- */
/*                        DMA 编码器数据发送                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief  读取两路编码器增量，通过 USART1 DMA 发送文本格式
  *         格式: "L:-32767,R:32767\r\n"
  * @retval None
  */
void Encoder_SendDMA(void)
{
    static char tx_buf[32];
    int16_t encA;
    int16_t encB;
    int len;

    /* 读取两路编码增量 */
    encA = EncoderA_GetDelta();
    encB = EncoderB_GetDelta();

    /* 格式化 */
    len = sprintf(tx_buf, "L:%d,R:%d\r\n", encA, encB);

    /* DMA发送 */
    HAL_UART_Transmit_DMA(&huart1, (uint8_t *)tx_buf, len);
}


/* -------------------------------------------------------------------------- */
/*                    串口 DMA+空闲中断 接收回显                                */
/* -------------------------------------------------------------------------- */

/**
  * @brief  启动 USART1 DMA 空闲中断接收
  *         将RX-DMA切换为CIRCULAR模式, 永不停止, 避免干扰TX-DMA
  * @retval None
  */
void UART_RxIdle_Init(void)
{
    /* 将RX-DMA切换为循环模式 (CubeMX默认NORMAL, 此处手动改) */
    huart1.hdmarx->Init.Mode = DMA_CIRCULAR;
    HAL_DMA_Init(huart1.hdmarx);

    /* 启动循环DMA接收 + 空闲中断 */
    HAL_UART_Receive_DMA(&huart1, uart_rx_buf, UART_RX_BUF_SIZE);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    last_ndtr = UART_RX_BUF_SIZE;
}

/**
  * @brief  空闲中断回调: 从循环缓冲区取出数据 → 独立buffer回显
  *         不停止RX-DMA, 不回写, TX-DMA完全不受影响
  * @retval None
  */
void UART_RxIdleCallback(void)
{
    uint16_t cur_ndtr = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
    uint16_t rx_cnt;
    uint16_t start;
    uint16_t i;

    /* 计算本次收到的字节数 (NDTR递减, 到0后跳回BUF_SIZE) */
    if (cur_ndtr > last_ndtr)
    {
        rx_cnt = UART_RX_BUF_SIZE - cur_ndtr + last_ndtr;
        start  = last_ndtr;
    }
    else
    {
        rx_cnt = last_ndtr - cur_ndtr;
        start  = cur_ndtr;
    }
    last_ndtr = cur_ndtr;

    if (rx_cnt == 0 || rx_cnt > UART_RX_BUF_SIZE)
        return;

    /* ISR 轻量化: 仅追加到累积缓冲区, 主循环负责解析 */
    if (acc_len + rx_cnt > sizeof(acc_buf))
    {
        acc_len = 0;          /* 溢出, 丢弃重新同步 */
        return;
    }
    for (i = 0; i < rx_cnt; i++)
    {
        acc_buf[acc_len + i] = uart_rx_buf[(start + i) % UART_RX_BUF_SIZE];
    }
    acc_len += rx_cnt;

    /* 累积超 256 字节无帧头, 清空防错位 */
    if (acc_len > 256)
        acc_len = 0;
}

/**
  * @brief  主循环调用: 从累积缓冲区取出完整帧, 解析并回发
  *         以帧头 [不可打印][Z] 为帧边界, 不依赖 IDLE
  * @retval None
  */
void UART_ProcessFrame(void)
{
    uint16_t i;

    if (acc_len < 2)
        return;

    /* 跳过前导非帧头数据 (同步) */
    while (acc_len >= 2 && !is_hdr(acc_buf))
    {
        /* 左移一个字节 */
        for (i = 0; i < acc_len - 1; i++)
            acc_buf[i] = acc_buf[i + 1];
        acc_len--;
    }

    if (acc_len < 2 || !is_hdr(acc_buf))
        return;

    /* 向后搜索下一个帧头 */
    uint16_t next_hdr = 0;
    for (i = 2; i < acc_len - 1; i++)
    {
        if (is_hdr(&acc_buf[i]))
        {
            next_hdr = i;
            break;
        }
    }

    if (next_hdr == 0)
        return;   /* 未收完, 继续等 */

    /* 完整帧: acc_buf[2 .. next_hdr-1] */
    uint16_t data_len = next_hdr - 2;
    if (data_len > 0 && data_len < 64)
    {
        uint8_t frame[64];
        for (i = 0; i < data_len; i++)
            frame[i] = acc_buf[2 + i];
        frame[data_len] = '\0';

        /* 解析 "%.2f,%.2f,%.2f" 格式 */
        sscanf((char *)frame, "%f,%f,%f",
               &rx_float[0], &rx_float[1], &rx_float[2]);

        /* 标记有新数据到达, PID 消费后清零 */
        rx_frame_len = data_len;

				#if 0	//后续可能会用，不要删除	
					/* TX 就绪检查: DMA 空闲时才发送, 防止冲突 */
					if (huart1.gState == HAL_UART_STATE_READY)
					{
							int len = sprintf((char *)echo_buf, "%.2f,%.2f,%.2f\r\n",
																rx_float[0], rx_float[1], rx_float[2]);
							HAL_UART_Transmit_DMA(&huart1, echo_buf, (uint16_t)len);
					}
				#endif
		}

    /* 移除已处理帧, 保留下一帧头及之后的数据 */
    acc_len -= next_hdr;
    for (i = 0; i < acc_len; i++)
        acc_buf[i] = acc_buf[next_hdr + i];
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
