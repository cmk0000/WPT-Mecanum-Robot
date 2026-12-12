#include "nrf24_rx_test.h"

#include "main.h"
#include "nrf24_link.h"

/* Debugger: 1 reads SETUP_AW, 3 starts the receive test. */
static volatile uint8_t nrf_spi_read_request = 0U;
static volatile uint8_t nrf_spi_hal_status = 0xFFU;
static volatile uint8_t nrf_spi_status = 0xFFU;
static volatile uint8_t nrf_setup_aw = 0xFFU;
static volatile uint8_t nrf_rx_init_result = 0xFFU;
static volatile uint8_t nrf_rx_result = 0xFFU;
static volatile uint32_t nrf_rx_packet_count = 0U;
static volatile Nrf24PowerSample nrf_rx_sample;
static Nrf24Link nrf_link;

static HAL_StatusTypeDef NRF_Transfer(SPI_HandleTypeDef *spi, uint8_t *tx,
                                     uint8_t *rx, uint16_t size)
{
  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(spi, tx, rx, size, 5U);
  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET);
  return status;
}

static bool NRF_BusTransfer(void *context, uint8_t *tx, uint8_t *rx, size_t size)
{
  return NRF_Transfer(context, tx, rx, (uint16_t)size) == HAL_OK;
}

static void NRF_SetCe(void *context, bool high)
{
  (void)context;
  HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin,
                    high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void NRF_DelayUs(void *context, uint32_t us)
{
  (void)context;
  uint32_t cycles = (SystemCoreClock / 1000000U) * us;
  uint32_t start = DWT->CYCCNT;
  while ((DWT->CYCCNT - start) < cycles)
  {
  }
}

static Nrf24Bus nrf_bus = {
    .transfer = NRF_BusTransfer,
    .set_ce = NRF_SetCe,
    .delay_us = NRF_DelayUs,
};

static void NRF_TestReadSetupAw(void)
{
  uint8_t tx[2] = { 0x03U, 0xFFU };  /* R_REGISTER for SETUP_AW, then dummy byte. */
  uint8_t rx[2];
  HAL_StatusTypeDef status = NRF_Transfer(nrf_bus.context, tx, rx, sizeof(tx));

  nrf_spi_status = (status == HAL_OK) ? rx[0] : 0xFFU;
  nrf_setup_aw = (status == HAL_OK) ? rx[1] : 0xFFU;
  nrf_spi_hal_status = (uint8_t)status;
}

static void NRF_TestStartReceive(void)
{
  nrf_rx_packet_count = 0U;
  nrf_rx_sample = (Nrf24PowerSample){0};
  Nrf24Result result = Nrf24_Init(&nrf_link, &nrf_bus, NRF24_PRX);
  nrf_rx_result = (uint8_t)((result == NRF24_OK) ? NRF24_EMPTY : result);
  nrf_rx_init_result = (uint8_t)result;
}

void Nrf24RxTest_Init(SPI_HandleTypeDef *spi)
{
  nrf_bus.context = spi;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void Nrf24RxTest_HandleRequest(void)
{
  const uint8_t request = nrf_spi_read_request;
  if (request == 0U)
  {
    return;
  }
  if (request == 3U)
  {
    NRF_TestStartReceive();
  }
  else
  {
    NRF_TestReadSetupAw();
  }
  nrf_spi_read_request = 0U;
}

void Nrf24RxTest_Poll(void)
{
  if (!nrf_link.ready)
  {
    return;
  }

  uint8_t payload[NRF24_PAYLOAD_SIZE];
  Nrf24Result result = Nrf24_TryReceive(&nrf_link, payload);
  if (result == NRF24_EMPTY)
  {
    return;
  }
  if (result == NRF24_OK)
  {
    Nrf24PowerSample sample;
    Nrf24_DecodePower(&sample, payload);
    nrf_rx_sample = sample;
    nrf_rx_packet_count++;
  }
  nrf_rx_result = (uint8_t)result;
}
