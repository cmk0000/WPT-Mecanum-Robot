#ifndef WHEEL_H
#define WHEEL_H

#define ENCODER_COUNTS_PER_REV 3840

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
  uint32_t last_sample_ms;  // 직전 엔코더 측정 시각 [ms]
  float measured_rpm;       // 측정한 출력축 속도 [rev/min]
  float target_rpm;         // 목표 출력축 속도 [rev/min]
  float integral_duty;      // I 항이 보태는 듀티 [‰]
  float sample_dt_s;        // 최근 엔코더 측정 간격 [초]
} Wheel;

HAL_StatusTypeDef Wheel_Start(Wheel *wheel);
void Wheel_ReadEncoder(Wheel *wheel);
void Wheel_SetDuty(Wheel *wheel, int16_t duty_permille);
void Wheel_ControlSpeed(Wheel *wheel, float kp, float ki);

#endif /* WHEEL_H */
