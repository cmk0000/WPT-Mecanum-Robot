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
static volatile uint32_t align_start_session_id;
static volatile uint8_t align_start_result = 0xFFU;
static volatile uint8_t nrf_align_report_tx_result = 0xFFU;
static uint32_t align_report_sequence;
static volatile uint8_t nrf_charge_tx_result = 0xFFU;
static Nrf24ChargeMessage charge_reply;
static bool charge_reply_pending;

static volatile uint8_t align_sample_result = 0xFFU;
static volatile uint32_t align_sample_request_id;
static volatile uint32_t align_sample_received_id;
static uint32_t sample_wait_ms;
static uint32_t last_query_ms;
enum { SAMPLE_RETRY_MS = 25U, SAMPLE_TIMEOUT_MS = 500U };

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

static uint32_t NRF_NowMs(void *context)
{
  (void)context;
  return HAL_GetTick();
}

static Nrf24Bus nrf_bus = {
    .transfer = NRF_BusTransfer,
    .set_ce = NRF_SetCe,
    .delay_us = NRF_DelayUs,
    .now_ms = NRF_NowMs,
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
  if (nrf_link.tx_pending)
  {
    Nrf24Result result = Nrf24_PollTx(&nrf_link);
    if (result == NRF24_PENDING)
      return;
    if (nrf_charge_tx_result == NRF24_PENDING)
    {
      if (result == NRF24_OK)
      {
        uint8_t payload[NRF24_PAYLOAD_SIZE];
        result = Nrf24_ReadAckPayload(&nrf_link, payload);
        Nrf24ChargeMessage reply;
        if (result == NRF24_OK && Nrf24_DecodeCharge(payload, &reply) &&
            reply.sequence == align_report_sequence &&
            (reply.state == NRF24_CHARGE_ALLOW || reply.state == NRF24_CHARGE_STOP))
        {
          charge_reply = reply;
          charge_reply_pending = true;
        }
      }
      nrf_charge_tx_result = (uint8_t)result;
    }
    else if (nrf_align_report_tx_result == NRF24_PENDING)
    {
      nrf_align_report_tx_result = (uint8_t)result;
      if (result == NRF24_OK)
      {
        /* A payload received with the report belongs to an earlier request. */
        uint8_t discarded[NRF24_PAYLOAD_SIZE];
        (void)Nrf24_ReadAckPayload(&nrf_link, discarded);
      }
    }
    else if (align_start_result == NRF24_PENDING)
    {
      align_start_result = (uint8_t)result;
      if (result == NRF24_OK)
      {
        /* Discard any ACK queued for an earlier START. */
        uint8_t discarded[NRF24_PAYLOAD_SIZE];
        result = Nrf24_ReadAckPayload(&nrf_link, discarded);
        if (result != NRF24_OK && result != NRF24_EMPTY)
          align_start_result = (uint8_t)result;
      }
    }
    else if (result == NRF24_OK)
    {
      uint8_t payload[NRF24_PAYLOAD_SIZE];
      result = Nrf24_ReadAckPayload(&nrf_link, payload);
      if (result == NRF24_OK)
      {
        Nrf24SessionSample sample;
        Nrf24_DecodeSessionSample(&sample, payload);
        if (sample.session_id == align_start_session_id &&
            sample.measurement_id == align_sample_request_id)
        {
          nrf_rx_sample = (Nrf24PowerSample){
            .sequence = sample.session_id,
            .vin_mv = sample.vin_mv,
            .iin_ma = sample.iin_ma,
            .pin_mw = (uint32_t)sample.vin_mv * sample.iin_ma / 1000U,
          };
          align_sample_received_id = sample.measurement_id;
          ++nrf_rx_packet_count;
          align_sample_result = NRF24_OK;
        }
      }
      else if (result != NRF24_EMPTY)
        align_sample_result = (uint8_t)result;
    }
    else if (result != NRF24_RETRY_LIMIT)
      align_sample_result = (uint8_t)result;
    return;
  }
  if (align_sample_result == NRF24_PENDING)
  {
    uint32_t now = HAL_GetTick();
    if (now - sample_wait_ms >= SAMPLE_TIMEOUT_MS)
      align_sample_result = NRF24_TIMEOUT;
    else if (now - last_query_ms >= SAMPLE_RETRY_MS)
    {
      /* A later ACK can contain the response prepared for this same request. */
      uint8_t query[NRF24_PAYLOAD_SIZE];
      Nrf24_EncodeSampleRequest(query, align_start_session_id, align_sample_request_id);
      Nrf24Result result = Nrf24_StartTx(&nrf_link, query);
      if (result != NRF24_OK)
        align_sample_result = (uint8_t)result;
      last_query_ms = now;
    }
    return;
  }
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
  if (!nrf_link.ready || nrf_link.role != NRF24_PRX)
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

void Nrf24Rx_SendStart(void)
{
  if (nrf_align_report_tx_result == NRF24_PENDING)
  {
    align_start_result = NRF24_BAD_STATE;
    return;
  }
  align_sample_result = 0xFFU;
  nrf_charge_tx_result = 0xFFU;
  charge_reply_pending = false;
  align_sample_request_id = 0U;
  align_sample_received_id = 0U;
  nrf_rx_sample = (Nrf24PowerSample){0};
  if (++align_start_session_id == 0U)
    align_start_session_id = 1U;

  Nrf24Result result = Nrf24_InitStartPipe(&nrf_link, &nrf_bus, NRF24_PTX);
  if (result == NRF24_OK)
  {
    uint8_t payload[NRF24_PAYLOAD_SIZE];
    Nrf24_EncodeStart(payload, align_start_session_id);
    result = Nrf24_StartTx(&nrf_link, payload);
  }
  align_start_result = (result == NRF24_OK) ? NRF24_PENDING : (uint8_t)result;
}

void Nrf24Rx_SendAlignmentReport(Nrf24AlignmentOutcome outcome, uint16_t vbus_mv, bool vbus_valid)
{
  if (nrf_align_report_tx_result == NRF24_PENDING)
    return;
  if (nrf_link.tx_pending || align_sample_result == NRF24_PENDING)
  {
    nrf_align_report_tx_result = NRF24_BAD_STATE;
    return;
  }
  if (++align_report_sequence == 0U)
    align_report_sequence = 1U;
  nrf_charge_tx_result = 0xFFU;
  charge_reply_pending = false;

  Nrf24Result result = Nrf24_InitStartPipe(&nrf_link, &nrf_bus, NRF24_PTX);
  if (result == NRF24_OK)
  {
    const Nrf24AlignmentReport report = {
      .sequence = align_report_sequence, .vbus_mv = vbus_mv,
      .outcome = outcome, .vbus_valid = vbus_valid,
    };
    uint8_t payload[NRF24_PAYLOAD_SIZE];
    Nrf24_EncodeAlignmentReport(payload, &report);
    result = Nrf24_StartTx(&nrf_link, payload);
  }
  nrf_align_report_tx_result = (result == NRF24_OK) ? NRF24_PENDING : (uint8_t)result;
}

void Nrf24Rx_SendChargeRequest(Nrf24ChargeState state, uint16_t token)
{
  if (nrf_align_report_tx_result != NRF24_OK || nrf_link.tx_pending || !nrf_link.ready)
    return;

  const Nrf24ChargeMessage request = {
    .sequence = align_report_sequence, .token = token, .state = state,
  };
  uint8_t payload[NRF24_PAYLOAD_SIZE];
  Nrf24_EncodeCharge(&request, payload);
  const Nrf24Result result = Nrf24_StartTx(&nrf_link, payload);
  nrf_charge_tx_result = (result == NRF24_OK) ? NRF24_PENDING : (uint8_t)result;
}

bool Nrf24Rx_TakeChargeReply(Nrf24ChargeMessage *reply)
{
  if (!charge_reply_pending)
    return false;
  *reply = charge_reply;
  charge_reply_pending = false;
  return true;
}

bool Nrf24Rx_StartFailed(void)
{
  return (align_start_result != NRF24_PENDING && align_start_result != NRF24_OK) ||
         (align_sample_result != 0xFFU && align_sample_result != NRF24_PENDING &&
          align_sample_result != NRF24_OK);
}

bool Nrf24Rx_StartReady(void)
{
  return align_start_result == NRF24_OK;
}

void Nrf24Rx_RequestSample(void)
{
  if (align_sample_result == NRF24_PENDING)
    return;
  if (!Nrf24Rx_StartReady() || !nrf_link.ready || nrf_link.role != NRF24_PTX ||
      align_sample_request_id == UINT32_MAX)
  {
    align_sample_result = NRF24_BAD_STATE;
    return;
  }

  ++align_sample_request_id;
  sample_wait_ms = last_query_ms = HAL_GetTick();
  align_sample_result = NRF24_PENDING;
}

bool Nrf24Rx_GetSessionSample(Nrf24PowerSample *sample)
{
  if (align_sample_result != NRF24_OK)
    return false;
  *sample = nrf_rx_sample;
  return true;
}
