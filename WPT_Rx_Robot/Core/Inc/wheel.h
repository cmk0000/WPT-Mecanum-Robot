#ifndef WHEEL_H
#define WHEEL_H

#include "stm32g4xx_hal.h"

typedef struct
{
  TIM_HandleTypeDef *pwm;
  uint32_t channel_a;
  uint32_t channel_b;
  TIM_HandleTypeDef *encoder;
} WheelConfig;

typedef struct
{
  const WheelConfig *config;
  uint32_t raw_count;
  int32_t delta_count;
  int8_t output_direction;
} Wheel;

HAL_StatusTypeDef Wheel_Start(Wheel *wheel);
void Wheel_ReadEncoder(Wheel *wheel);
void Wheel_SetDuty(Wheel *wheel, int16_t duty_permille);

#endif /* WHEEL_H */
