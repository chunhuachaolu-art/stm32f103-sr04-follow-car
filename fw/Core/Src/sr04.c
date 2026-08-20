/**
  * @file    sr04.c
  * @brief   HC-SR04 超声波测距驱动实现（TIM 输入捕获方式）
  *          适配 STM32F103C8T6，72MHz 主频，TIM3 Prescaler=71 -> 1MHz（1us/tick）
  */

#include "sr04.h"

void SR04_Init(SR04_t *dev,
               TIM_HandleTypeDef *htim, uint32_t channel,
               GPIO_TypeDef *trig_port, uint16_t trig_pin)
{
    dev->htim        = htim;
    dev->channel     = channel;
    dev->trig_port   = trig_port;
    dev->trig_pin    = trig_pin;
    dev->state       = SR04_STATE_IDLE;
    dev->capture_rise = 0;
    dev->distance_cm = SR04_ERROR_DISTANCE;
    dev->data_ready  = 0;
    HAL_TIM_IC_Start_IT(htim, channel);
}

void SR04_Trigger(SR04_t *dev)
{
    if (dev->state != SR04_STATE_IDLE)
        return;
    dev->state = SR04_STATE_WAIT_ECHO;
    dev->data_ready = 0;

    /* 临界区：防止 TIM3 IC ISR 抢占导致 CCER RMW 竞态 */
    __disable_irq();
    TIM_RESET_CAPTUREPOLARITY(dev->htim, dev->channel);
    TIM_SET_CAPTUREPOLARITY(dev->htim, dev->channel, TIM_INPUTCHANNELPOLARITY_RISING);
    __enable_irq();

    HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_SET);
    for (volatile uint32_t i = 0; i < 720; i++) __NOP();
    HAL_GPIO_WritePin(dev->trig_port, dev->trig_pin, GPIO_PIN_RESET);
}

void SR04_IC_IRQHandler(SR04_t *dev)
{
    uint32_t val = HAL_TIM_ReadCapturedValue(dev->htim, dev->channel);
    if (dev->state == SR04_STATE_WAIT_ECHO)
    {
        dev->capture_rise = val;
        dev->state = SR04_STATE_CAPTURING;

        /* 临界区：防止 TIM4 触发 ISR 操作另一通道 CCER 时产生 RMW 竞态 */
        __disable_irq();
        TIM_RESET_CAPTUREPOLARITY(dev->htim, dev->channel);
        TIM_SET_CAPTUREPOLARITY(dev->htim, dev->channel, TIM_INPUTCHANNELPOLARITY_FALLING);
        __enable_irq();
    }
    else if (dev->state == SR04_STATE_CAPTURING)
    {
        uint32_t delta;
        if (val >= dev->capture_rise)
            delta = val - dev->capture_rise;
        else
            delta = (dev->htim->Init.Period + 1 - dev->capture_rise) + val;
        float dist = (float)delta / 58.0f;
        if (dist >= SR04_MIN_DISTANCE_CM && dist <= SR04_MAX_DISTANCE_CM)
            dev->distance_cm = dist;
        else
            dev->distance_cm = SR04_ERROR_DISTANCE;
        dev->data_ready = 1;
        dev->state = SR04_STATE_IDLE;

        /* 临界区：同上 */
        __disable_irq();
        TIM_RESET_CAPTUREPOLARITY(dev->htim, dev->channel);
        TIM_SET_CAPTUREPOLARITY(dev->htim, dev->channel, TIM_INPUTCHANNELPOLARITY_RISING);
        __enable_irq();
    }
}

uint8_t SR04_IsDataReady(SR04_t *dev)
{
    return dev->data_ready;
}

float SR04_GetDistance(SR04_t *dev)
{
    if (dev->data_ready)
    {
        dev->data_ready = 0;
        return dev->distance_cm;
    }
    return SR04_ERROR_DISTANCE;
}
