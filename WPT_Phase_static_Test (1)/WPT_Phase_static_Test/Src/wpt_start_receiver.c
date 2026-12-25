#include "wpt_start_receiver.h"

#define WPT_TX_INPUT_VOLTAGE_MV 12000U

static volatile uint8_t tx_start_listen_result = 0xFFU;
static volatile uint32_t tx_start_session_id;
static volatile uint32_t tx_start_count;
static volatile uint32_t tx_measurement_id;
static volatile uint32_t tx_measurement_count;
static Nrf24SessionSample tx_sample;
static WptTxReadCurrent tx_read_current;
static volatile Nrf24AlignmentReport tx_alignment_report;
static volatile uint32_t tx_alignment_report_count;
static bool tx_alignment_report_pending;
static Nrf24ChargeMessage tx_charge_request;
static bool tx_charge_request_pending;

typedef enum
{
  WPT_TX_INPUT_IDLE = 0,
  WPT_TX_INPUT_OK = 1,
  WPT_TX_INPUT_UNAVAILABLE = 2,
  WPT_TX_INPUT_READ_FAILED = 3,
} WptTxInputResult;

static volatile WptTxInputResult tx_input_result;

static Nrf24Result ReplyWithInputSample(Nrf24Link *link, uint32_t session, uint32_t measurement)
{
  if (measurement > tx_measurement_id)
  {
    if (tx_read_current == NULL)
    {
      tx_input_result = WPT_TX_INPUT_UNAVAILABLE;
      return Nrf24_SetAckPayload(link, NULL);
    }

    Nrf24SessionSample sample = {
      .session_id = session, .measurement_id = measurement, .vin_mv = WPT_TX_INPUT_VOLTAGE_MV,
    };
    if (!tx_read_current(measurement, &sample.iin_ma))
    {
      tx_input_result = WPT_TX_INPUT_READ_FAILED;
      return Nrf24_SetAckPayload(link, NULL);
    }

    tx_sample = sample;
    tx_measurement_id = measurement;
    ++tx_measurement_count;
    tx_input_result = WPT_TX_INPUT_OK;
  }

  /* Repeated requests return the same successful sample. */
  uint8_t payload[NRF24_PAYLOAD_SIZE];
  Nrf24_EncodeSessionSample(payload, &tx_sample);
  return Nrf24_SetAckPayload(link, payload);
}

void WptStartReceiver_Poll(Nrf24Link *link, const Nrf24Bus *bus, WptTxReadCurrent read_current)
{
  static uint32_t last_poll_ms;
  if (link->tx_pending)
    return;

  uint32_t now = bus->now_ms(bus->context);
  bool listening = link->ready && link->role == NRF24_PRX;
  /* Allow radio power-up at boot and space out retries if the module is absent. */
  uint32_t interval_ms = listening ? 5U : 150U;
  if (now - last_poll_ms < interval_ms)
    return;
  last_poll_ms = now;

  if (!listening)
  {
    tx_start_listen_result = (uint8_t)Nrf24_InitStartPipe(link, bus, NRF24_PRX);
    return;
  }

  uint8_t payload[NRF24_PAYLOAD_SIZE];
  Nrf24Result result = Nrf24_TryReceive(link, payload);
  if (result == NRF24_EMPTY)
    return;
  if (result != NRF24_OK)
  {
    tx_start_listen_result = (uint8_t)result;
    link->ready = false;
    return;
  }

  uint32_t session, measurement;
  Nrf24AlignmentReport report;
  Nrf24ChargeMessage request;
  if (Nrf24_DecodeAlignmentReport(payload, &report))
  {
    tx_alignment_report = report;
    ++tx_alignment_report_count;
    tx_alignment_report_pending = true;
    result = Nrf24_SetAckPayload(link, NULL);
  }
  else if (Nrf24_DecodeCharge(payload, &request) &&
           (request.state == NRF24_CHARGE_QUERY || request.state == NRF24_CHARGE_RELAY_READY))
  {
    tx_charge_request = request;
    tx_charge_request_pending = true;
  }
  else if (Nrf24_DecodeStart(payload, &session))
  {
    tx_start_session_id = session;
    ++tx_start_count;
    tx_measurement_id = 0U;
    tx_measurement_count = 0U;
    tx_sample = (Nrf24SessionSample){0};
    tx_read_current = read_current;
    tx_input_result = WPT_TX_INPUT_IDLE;
    result = Nrf24_SetAckPayload(link, NULL);
  }
  else if (Nrf24_DecodeSampleRequest(payload, &session, &measurement) &&
           session == tx_start_session_id && measurement >= tx_measurement_id)
  {
    result = ReplyWithInputSample(link, session, measurement);
  }

  tx_start_listen_result = (uint8_t)result;
  if (result != NRF24_OK)
    link->ready = false;
}

bool WptStartReceiver_TakeAlignmentReport(Nrf24AlignmentReport *report)
{
  if (!tx_alignment_report_pending)
    return false;
  *report = tx_alignment_report;
  tx_alignment_report_pending = false;
  return true;
}

bool WptStartReceiver_TakeChargeRequest(Nrf24ChargeMessage *request)
{
  if (!tx_charge_request_pending)
    return false;
  *request = tx_charge_request;
  tx_charge_request_pending = false;
  return true;
}
