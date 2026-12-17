#include "bq25798.h"
#include <stdbool.h>

#define BQ25798_I2C_ADDRESS (0x6BU << 1)
#define BQ25798_REG_PART_INFO 0x48U
#define BQ25798_REG_CHARGER_STATUS_3 0x1EU
#define BQ25798_REG_ADC_CONTROL 0x2EU
#define BQ25798_REG_ADC_DISABLE_0 0x2FU
#define BQ25798_REG_IBUS_ADC 0x31U
#define BQ25798_REG_VBUS_ADC 0x35U
#define BQ25798_REG_VBAT_ADC 0x3BU
#define BQ25798_I2C_TIMEOUT_MS 5U

#define BQ25798_ADC_ENABLE (1U << 7)
#define BQ25798_ADC_ONE_SHOT (1U << 6)
#define BQ25798_ADC_SAMPLE_6_MS (2U << 4)
#define BQ25798_ADC_SETTINGS (BQ25798_ADC_ONE_SHOT | BQ25798_ADC_SAMPLE_6_MS)
#define BQ25798_ADC_INPUT_SAMPLE_DISABLE_MASK ((1U << 7) | (1U << 5) | (1U << 4))
#define BQ25798_ADC_POLL_MS 10U
#define BQ25798_ADC_TIMEOUT_MS 250U

/* Debugger: set to 1 to read the part information, or 2 for VBUS, IBUS, and VBAT. */
static volatile uint8_t bq_i2c_read_request = 0U;
static volatile uint8_t bq_i2c_hal_status = 0xFFU;
static volatile uint8_t bq_part_info = 0xFFU;
static volatile uint8_t bq_adc_hal_status = 0xFFU;
static volatile uint8_t bq_adc_control = 0xFFU;
static volatile uint8_t bq_adc_status_3 = 0xFFU;
static volatile uint16_t bq_vbus_mv;
static volatile int16_t bq_ibus_ma;
static volatile uint16_t bq_vbat_mv;

static bool adc_pending;
static bool adc_result_reserved;
static uint32_t adc_started_ms;
static uint32_t adc_last_poll_ms;

static HAL_StatusTypeDef ReadRegister(I2C_HandleTypeDef *i2c, uint8_t reg,
                                     uint8_t *data, uint16_t size)
{
  return HAL_I2C_Mem_Read(i2c, BQ25798_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                         data, size, BQ25798_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef WriteRegister(I2C_HandleTypeDef *i2c, uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(i2c, BQ25798_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                          &value, 1U, BQ25798_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef StartAdcRead(I2C_HandleTypeDef *i2c)
{
  uint8_t disabled;
  HAL_StatusTypeDef status = ReadRegister(i2c, BQ25798_REG_ADC_DISABLE_0, &disabled, 1U);
  if (status != HAL_OK)
  {
    return status;
  }

  if ((disabled & BQ25798_ADC_INPUT_SAMPLE_DISABLE_MASK) != 0U)
  {
    disabled = (uint8_t)(disabled & ~BQ25798_ADC_INPUT_SAMPLE_DISABLE_MASK);
    status = WriteRegister(i2c, BQ25798_REG_ADC_DISABLE_0, disabled);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  return WriteRegister(i2c, BQ25798_REG_ADC_CONTROL,
                       BQ25798_ADC_ENABLE | BQ25798_ADC_SETTINGS);
}

static void PollAdcRead(I2C_HandleTypeDef *i2c)
{
  uint32_t now_ms = HAL_GetTick();
  if (now_ms - adc_started_ms >= BQ25798_ADC_TIMEOUT_MS)
  {
    bq_adc_hal_status = HAL_TIMEOUT;
    adc_pending = false;
    return;
  }
  if (now_ms - adc_last_poll_ms < BQ25798_ADC_POLL_MS)
  {
    return;
  }
  adc_last_poll_ms = now_ms;

  uint8_t adc_control;
  HAL_StatusTypeDef status = ReadRegister(i2c, BQ25798_REG_ADC_CONTROL, &adc_control, 1U);
  if (status == HAL_OK)
  {
    bq_adc_control = adc_control;
    /* The BQ25798 clears ADC_EN when the one-shot completes. */
    if ((adc_control & BQ25798_ADC_ENABLE) != 0U)
    {
      return;
    }

    if (adc_control != BQ25798_ADC_SETTINGS)
    {
      status = HAL_ERROR;
    }
    else
    {
      /* Keep ADC_DONE_STAT visible for diagnosis even if it was missed. */
      uint8_t charger_status;
      status = ReadRegister(i2c, BQ25798_REG_CHARGER_STATUS_3, &charger_status, 1U);
      if (status == HAL_OK)
      {
        bq_adc_status_3 = charger_status;
      }
    }
  }

  if (status == HAL_OK)
  {
    /* Read IBUS, VBUS, and VBAT from the same completed conversion. */
    enum
    {
      VBUS_OFFSET = BQ25798_REG_VBUS_ADC - BQ25798_REG_IBUS_ADC,
      VBAT_OFFSET = BQ25798_REG_VBAT_ADC - BQ25798_REG_IBUS_ADC,
    };
    uint8_t data[VBAT_OFFSET + 2U];
    status = ReadRegister(i2c, BQ25798_REG_IBUS_ADC, data, sizeof(data));
    if (status == HAL_OK)
    {
      uint16_t ibus_raw = ((uint16_t)data[0] << 8) | data[1];
      bq_ibus_ma = (int16_t)ibus_raw;
      bq_vbus_mv = ((uint16_t)data[VBUS_OFFSET] << 8) | data[VBUS_OFFSET + 1U];
      bq_vbat_mv = ((uint16_t)data[VBAT_OFFSET] << 8) | data[VBAT_OFFSET + 1U];
    }
  }

  bq_adc_hal_status = (uint8_t)status;
  adc_pending = false;
}

static HAL_StatusTypeDef StartInputSample(I2C_HandleTypeDef *i2c, bool reserve_result)
{
  if (i2c == NULL)
  {
    return HAL_ERROR;
  }
  if (adc_pending || adc_result_reserved)
  {
    return HAL_BUSY;
  }

  bq_adc_hal_status = 0xFFU;
  bq_adc_control = 0xFFU;
  bq_adc_status_3 = 0xFFU;
  bq_vbus_mv = 0U;
  bq_ibus_ma = 0;
  bq_vbat_mv = 0U;

  HAL_StatusTypeDef status = StartAdcRead(i2c);
  if (status == HAL_OK)
  {
    adc_started_ms = HAL_GetTick();
    adc_last_poll_ms = adc_started_ms;
    adc_pending = true;
    adc_result_reserved = reserve_result;
  }
  else
  {
    bq_adc_hal_status = (uint8_t)status;
  }
  return status;
}

HAL_StatusTypeDef Bq25798_StartInputSample(I2C_HandleTypeDef *i2c)
{
  return StartInputSample(i2c, true);
}

HAL_StatusTypeDef Bq25798_TakeInputSample(Bq25798InputSample *sample)
{
  if (sample == NULL || !adc_result_reserved)
  {
    return HAL_ERROR;
  }
  if (adc_pending)
  {
    return HAL_BUSY;
  }

  adc_result_reserved = false;
  const HAL_StatusTypeDef status = (HAL_StatusTypeDef)bq_adc_hal_status;
  if (status == HAL_OK)
  {
    sample->vbus_mv = bq_vbus_mv;
    sample->ibus_ma = bq_ibus_ma;
    sample->vbat_mv = bq_vbat_mv;
  }

  /* Reserve HAL_BUSY in this API for conversions that are still in progress. */
  return (status == HAL_BUSY) ? HAL_ERROR : status;
}

void Bq25798_HandleReadRequest(I2C_HandleTypeDef *i2c)
{
  if (adc_pending)
  {
    PollAdcRead(i2c);
    return;
  }

  uint8_t request = bq_i2c_read_request;
  if (request == 0U)
  {
    return;
  }

  if (request == 2U)
  {
    if (!adc_result_reserved)
    {
      (void)StartInputSample(i2c, false);
      bq_i2c_read_request = 0U;
    }
    return;
  }

  uint8_t part_info;
  HAL_StatusTypeDef status = ReadRegister(i2c, BQ25798_REG_PART_INFO, &part_info, 1U);

  bq_part_info = (status == HAL_OK) ? part_info : 0xFFU;
  bq_i2c_hal_status = (uint8_t)status;
  bq_i2c_read_request = 0U;
}
