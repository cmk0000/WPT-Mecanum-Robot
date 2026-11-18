#include "wheel.h"

HAL_StatusTypeDef Wheel_Start(Wheel *wheel)
{
  const WheelConfig *cfg = wheel->config;

  __HAL_TIM_SET_COMPARE(cfg->pwm, cfg->channel_a, 0U);
  __HAL_TIM_SET_COMPARE(cfg->pwm, cfg->channel_b, 0U);
  wheel->output_direction = 0;
  wheel->delta_count = 0;

  if (HAL_TIM_Encoder_Start(cfg->encoder, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  wheel->raw_count = __HAL_TIM_GET_COUNTER(cfg->encoder);

  if ((HAL_TIM_PWM_Start(cfg->pwm, cfg->channel_a) != HAL_OK) ||
      (HAL_TIM_PWM_Start(cfg->pwm, cfg->channel_b) != HAL_OK))
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

void Wheel_ReadEncoder(Wheel *wheel)
{
  TIM_HandleTypeDef *encoder = wheel->config->encoder;
  uint32_t now = __HAL_TIM_GET_COUNTER(encoder);

  /* ARR + 1 is the counter range for both 16-bit and 32-bit timers. */
  int64_t range = (int64_t)__HAL_TIM_GET_AUTORELOAD(encoder) + 1;
  int64_t delta = (int64_t)now - (int64_t)wheel->raw_count;

  if (delta > (range / 2))
  {
    delta -= range;
  }
  else if (delta < -(range / 2))
  {
    delta += range;
  }

  wheel->raw_count = now;
  wheel->delta_count = (int32_t)delta;
}

void Wheel_SetDuty(Wheel *wheel, int16_t duty_permille)
{
  const WheelConfig *cfg = wheel->config;

  if (duty_permille > 1000)
  {
    duty_permille = 1000;
  }
  else if (duty_permille < -1000)
  {
    duty_permille = -1000;
  }

  int8_t direction = 0;
  if (duty_permille > 0)
  {
    direction = 1;
  }
  else if (duty_permille < 0)
  {
    direction = -1;
  }

  /* Insert one zero-output update before reversing direction. */
  if ((wheel->output_direction * direction) < 0)
  {
    duty_permille = 0;
    direction = 0;
  }

  uint32_t magnitude = (uint32_t)((direction < 0) ? -duty_permille
                                                  : duty_permille);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(cfg->pwm) + 1U;
  uint32_t compare = (magnitude * period + 500U) / 1000U;

  __HAL_TIM_SET_COMPARE(cfg->pwm, cfg->channel_a,
                        (direction > 0) ? compare : 0U);
  __HAL_TIM_SET_COMPARE(cfg->pwm, cfg->channel_b,
                        (direction < 0) ? compare : 0U);

  wheel->output_direction = direction;
}
