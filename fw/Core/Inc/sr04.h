/**
  * @file    sr04.h
  * @brief   HC-SR04 超声波测距驱动头文件（TIM 输入捕获方式）
  *          适配 STM32F103C8T6，72MHz 主频
  */

#ifndef SR04_H
#define SR04_H

#include "stm32f1xx_hal.h"

/* 状态枚举 */
typedef enum {
    SR04_STATE_IDLE      = 0,
    SR04_STATE_WAIT_ECHO = 1,
    SR04_STATE_CAPTURING = 2
} SR04_State_t;

/* 设备结构体 */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    GPIO_TypeDef      *trig_port;
    uint16_t           trig_pin;
    volatile SR04_State_t state;
    volatile uint32_t    capture_rise;
    volatile float       distance_cm;
    volatile uint8_t     data_ready;
} SR04_t;

/* 常量 */
#define SR04_TRIG_PULSE_US   20
#define SR04_MIN_DISTANCE_CM 2.0f
#define SR04_MAX_DISTANCE_CM 400.0f
#define SR04_ERROR_DISTANCE  (-1.0f)

/* API */
void SR04_Init(SR04_t *dev,
               TIM_HandleTypeDef *htim, uint32_t channel,
               GPIO_TypeDef *trig_port, uint16_t trig_pin);
void SR04_Trigger(SR04_t *dev);
void SR04_IC_IRQHandler(SR04_t *dev);
uint8_t SR04_IsDataReady(SR04_t *dev);
float SR04_GetDistance(SR04_t *dev);

#endif /* SR04_H */