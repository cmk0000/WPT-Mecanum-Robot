#ifndef BQ25798_H
#define BQ25798_H

#include "stm32g4xx_hal.h"

typedef struct
{
  uint16_t vbus_mv;
  int16_t ibus_ma;
  uint16_t vbat_mv;
} Bq25798InputSample;

/* HAL_OK means started. HAL_BUSY means a sample is in progress or a result is unread. */
HAL_StatusTypeDef Bq25798_StartInputSample(I2C_HandleTypeDef *i2c);

/* HAL_BUSY means pending. Consumes a finished result and writes output only on HAL_OK. */
HAL_StatusTypeDef Bq25798_TakeInputSample(Bq25798InputSample *sample);

/* Run in the same main loop as the sample API to poll conversion and service debugger requests. */
void Bq25798_HandleReadRequest(I2C_HandleTypeDef *i2c);

#endif
