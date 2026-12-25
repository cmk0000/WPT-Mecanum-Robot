#include "nrf24_link.h"
#include <string.h>

enum
{
    REG_CONFIG = 0x00, REG_EN_AA = 0x01, REG_EN_RXADDR = 0x02,
    REG_SETUP_AW = 0x03, REG_SETUP_RETR = 0x04, REG_RF_CH = 0x05,
    REG_RF_SETUP = 0x06, REG_STATUS = 0x07, REG_RX_ADDR_P0 = 0x0A,
    REG_TX_ADDR = 0x10, REG_RX_PW_P0 = 0x11, REG_FIFO_STATUS = 0x17,
    REG_DYNPD = 0x1C, REG_FEATURE = 0x1D,
    CMD_READ_PAYLOAD = 0x61, CMD_WRITE_PAYLOAD = 0xA0,
    CMD_FLUSH_TX = 0xE1, CMD_FLUSH_RX = 0xE2, CMD_NOP = 0xFF,
    STATUS_MAX_RT = 0x10, STATUS_TX_DS = 0x20, STATUS_RX_DR = 0x40,
    FIFO_RX_EMPTY = 0x01, CONFIG_CRC_2_BYTES = 0x0C,
    CONFIG_POWER_UP = 0x02, CONFIG_PRX = 0x01,
    MAX_PAYLOAD_SIZE = 32, TEST_CHANNEL = 76, TX_TIMEOUT_MS = 20
};

static const uint8_t pipe_address[] = {0xC7, 0x8D, 0x23, 0xB4, 0x5A};
static const uint8_t start_address[] = {0x98, 0x62, 0xD3, 0xA7, 0x4C};

static bool TransferCommand(const Nrf24Bus *bus, uint8_t cmd, const uint8_t *out,
                            uint8_t *in, size_t count, uint8_t *status)
{
    uint8_t tx[MAX_PAYLOAD_SIZE + 1U] = {cmd};
    uint8_t rx[MAX_PAYLOAD_SIZE + 1U];
    for (size_t i = 0; i < count; ++i)
        tx[i + 1U] = out ? out[i] : CMD_NOP;

    /* STATUS bit 7 is reserved and reads zero, so reject a floating-high MISO. */
    if (!bus->transfer(bus->context, tx, rx, count + 1U) || (rx[0] & 0x80U))
        return false;
    if (status)
        *status = rx[0];
    if (in)
        for (size_t i = 0; i < count; ++i)
            in[i] = rx[i + 1U];
    return true;
}

static bool ReadRegister(const Nrf24Bus *bus, uint8_t reg, uint8_t *value)
{
    return TransferCommand(bus, reg, NULL, value, 1U, NULL);
}

static bool WriteRegister(const Nrf24Bus *bus, uint8_t reg, uint8_t value)
{
    return TransferCommand(bus, 0x20U | reg, &value, NULL, 1U, NULL);
}

static bool Command(const Nrf24Bus *bus, uint8_t cmd)
{
    return TransferCommand(bus, cmd, NULL, NULL, 0U, NULL);
}

Nrf24Result Nrf24_Probe(const Nrf24Bus *bus)
{
    uint8_t original;
    uint8_t readback;
    bus->set_ce(bus->context, false);
    if (!ReadRegister(bus, REG_RF_CH, &original) || original > 125U)
        return NRF24_IO_ERROR;

    const uint8_t temporary = (original == TEST_CHANNEL) ? 75U : TEST_CHANNEL;
    const bool matched = WriteRegister(bus, REG_RF_CH, temporary) &&
                         ReadRegister(bus, REG_RF_CH, &readback) && readback == temporary;
    const bool restored = WriteRegister(bus, REG_RF_CH, original) &&
                          ReadRegister(bus, REG_RF_CH, &readback) && readback == original;
    return (matched && restored) ? NRF24_OK : NRF24_IO_ERROR;
}

static Nrf24Result InitOnPipe(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role,
                              const uint8_t address[5])
{
    link->bus = *bus;
    link->role = role;
    link->ready = false;
    link->tx_pending = false;
    bus->set_ce(bus->context, false);

    link->dynamic_payload = address == start_address;
    uint8_t feature = link->dynamic_payload ? 0x06U : 0U;
    uint8_t readback;
    if (!WriteRegister(bus, REG_FEATURE, feature) || !ReadRegister(bus, REG_FEATURE, &readback))
        return NRF24_IO_ERROR;
    if (readback != feature)
    {
        const uint8_t activate = 0x73U;
        if (!TransferCommand(bus, 0x50U, &activate, NULL, 1U, NULL) ||
            !WriteRegister(bus, REG_FEATURE, feature) || !ReadRegister(bus, REG_FEATURE, &readback) ||
            readback != feature)
            return NRF24_IO_ERROR;
    }
    if (!WriteRegister(bus, REG_CONFIG, CONFIG_CRC_2_BYTES) ||
        Nrf24_Probe(bus) != NRF24_OK ||
        !WriteRegister(bus, REG_SETUP_AW, 0x03U) ||
        !WriteRegister(bus, REG_EN_AA, 0x01U) ||
        !WriteRegister(bus, REG_EN_RXADDR, 0x01U) ||
        !WriteRegister(bus, REG_SETUP_RETR, 0x23U) ||
        !WriteRegister(bus, REG_RF_CH, TEST_CHANNEL) ||
        !WriteRegister(bus, REG_RF_SETUP, 0x02U) ||  /* 1 Mbps, -12 dBm. */
        !WriteRegister(bus, REG_DYNPD, feature ? 1U : 0U) ||
        !TransferCommand(bus, 0x20U | REG_RX_ADDR_P0, address, NULL, sizeof(pipe_address), NULL) ||
        !TransferCommand(bus, 0x20U | REG_TX_ADDR, address, NULL, sizeof(pipe_address), NULL) ||
        !WriteRegister(bus, REG_RX_PW_P0, NRF24_PAYLOAD_SIZE) ||
        !Command(bus, CMD_FLUSH_TX) || !Command(bus, CMD_FLUSH_RX) ||
        !WriteRegister(bus, REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT))
        return NRF24_IO_ERROR;

    const uint8_t config = CONFIG_CRC_2_BYTES | CONFIG_POWER_UP |
                           ((role == NRF24_PRX) ? CONFIG_PRX : 0U);
    if (!WriteRegister(bus, REG_CONFIG, config))
        return NRF24_IO_ERROR;

    bus->delay_us(bus->context, 2000U);
    if (role == NRF24_PRX)
        bus->set_ce(bus->context, true);
    link->ready = true;
    return NRF24_OK;
}

Nrf24Result Nrf24_Init(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role)
{
    return InitOnPipe(link, bus, role, pipe_address);
}

Nrf24Result Nrf24_InitStartPipe(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role)
{
    return InitOnPipe(link, bus, role, start_address);
}

Nrf24Result Nrf24_StartTx(Nrf24Link *link, const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    if (!link->ready || link->role != NRF24_PTX || link->tx_pending)
        return NRF24_BAD_STATE;

    const Nrf24Bus *bus = &link->bus;
    if (!WriteRegister(bus, REG_STATUS, STATUS_TX_DS | STATUS_MAX_RT) ||
        !Command(bus, CMD_FLUSH_TX) ||
        !TransferCommand(bus, CMD_WRITE_PAYLOAD, payload, NULL, NRF24_PAYLOAD_SIZE, NULL))
        return NRF24_IO_ERROR;

    link->tx_started_ms = bus->now_ms(bus->context);
    link->tx_pending = true;
    bus->set_ce(bus->context, true);
    bus->delay_us(bus->context, 15U);
    bus->set_ce(bus->context, false);
    return NRF24_OK;
}

Nrf24Result Nrf24_PollTx(Nrf24Link *link)
{
    if (!link->ready || link->role != NRF24_PTX || !link->tx_pending)
        return NRF24_BAD_STATE;

    const Nrf24Bus *bus = &link->bus;
    uint8_t status;
    if (!TransferCommand(bus, CMD_NOP, NULL, NULL, 0U, &status))
    {
        /* A later poll can recover, or the time budget ends the transaction. */
        if (bus->now_ms(bus->context) - link->tx_started_ms >= TX_TIMEOUT_MS)
        {
            link->tx_pending = false;
            link->ready = false;
            return NRF24_IO_ERROR;
        }
        return NRF24_PENDING;
    }
    const uint8_t flags = status & (STATUS_TX_DS | STATUS_MAX_RT);
    const bool timed_out = bus->now_ms(bus->context) - link->tx_started_ms >= TX_TIMEOUT_MS;
    if (!flags && !timed_out)
        return NRF24_PENDING;

    link->tx_pending = false;
    if ((flags && !WriteRegister(bus, REG_STATUS, flags)) ||
        (!(flags & STATUS_TX_DS) && !Command(bus, CMD_FLUSH_TX)))
    {
        link->ready = false;
        return NRF24_IO_ERROR;
    }
    if (flags & STATUS_MAX_RT)
        return NRF24_RETRY_LIMIT;
    return (flags & STATUS_TX_DS) ? NRF24_OK : NRF24_TIMEOUT;
}

static Nrf24Result ReadPayload(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    const Nrf24Bus *bus = &link->bus;
    uint8_t fifo_status;
    if (!ReadRegister(bus, REG_FIFO_STATUS, &fifo_status))
        return NRF24_IO_ERROR;
    if (fifo_status & FIFO_RX_EMPTY)
        return NRF24_EMPTY;

    if (link->dynamic_payload)
    {
        uint8_t width;
        if (!TransferCommand(bus, 0x60U, NULL, &width, 1U, NULL))
            return NRF24_IO_ERROR;
        if (width > MAX_PAYLOAD_SIZE)
        {
            /* In PRX, allow an ACK already in flight to finish before FLUSH_RX. */
            if (link->role == NRF24_PRX)
            {
                bus->set_ce(bus->context, false);
                bus->delay_us(bus->context, 600U);
            }
            bool flushed = Command(bus, CMD_FLUSH_RX);
            if (link->role == NRF24_PRX)
                bus->set_ce(bus->context, true);
            if (!flushed || !WriteRegister(bus, REG_STATUS, STATUS_RX_DR))
                return NRF24_IO_ERROR;
            return NRF24_EMPTY;
        }
        if (width != NRF24_PAYLOAD_SIZE)
        {
            /* Discard only this frame and preserve any later valid response. */
            if (!TransferCommand(bus, CMD_READ_PAYLOAD, NULL, NULL, width, NULL) ||
                !WriteRegister(bus, REG_STATUS, STATUS_RX_DR))
                return NRF24_IO_ERROR;
            return NRF24_EMPTY;
        }
    }

    if (!TransferCommand(bus, CMD_READ_PAYLOAD, NULL, payload, NRF24_PAYLOAD_SIZE, NULL) ||
        !WriteRegister(bus, REG_STATUS, STATUS_RX_DR))
        return NRF24_IO_ERROR;
    return NRF24_OK;
}

Nrf24Result Nrf24_TryReceive(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    if (!link->ready || link->role != NRF24_PRX)
        return NRF24_BAD_STATE;
    return ReadPayload(link, payload);
}

Nrf24Result Nrf24_SetAckPayload(Nrf24Link *link, const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    if (!link->ready || link->role != NRF24_PRX || !link->dynamic_payload)
        return NRF24_BAD_STATE;

    const Nrf24Bus *bus = &link->bus;
    /* Stop listening and allow the current 1 Mbps ACK to finish before replacing the FIFO. */
    bus->set_ce(bus->context, false);
    bus->delay_us(bus->context, 600U);
    bool updated = Command(bus, CMD_FLUSH_TX) &&
                   (payload == NULL ||
                    TransferCommand(bus, 0xA8U, payload, NULL, NRF24_PAYLOAD_SIZE, NULL));
    bus->set_ce(bus->context, true);
    return updated ? NRF24_OK : NRF24_IO_ERROR;
}

Nrf24Result Nrf24_ReadAckPayload(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    if (!link->ready || link->role != NRF24_PTX || !link->dynamic_payload || link->tx_pending)
        return NRF24_BAD_STATE;
    return ReadPayload(link, payload);
}

static void PutLE(uint8_t *out, uint32_t value, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        out[i] = (uint8_t)value;
        value >>= 8;
    }
}

static uint32_t GetLE(const uint8_t *in, size_t count)
{
    uint32_t value = 0;
    while (count > 0U)
        value = (value << 8) | in[--count];
    return value;
}

void Nrf24_EncodePower(uint8_t payload[NRF24_PAYLOAD_SIZE], const Nrf24PowerSample *sample)
{
    PutLE(payload, sample->sequence, 4U);
    PutLE(payload + 4U, sample->vin_mv, 2U);
    PutLE(payload + 6U, sample->iin_ma, 2U);
    PutLE(payload + 8U, sample->pin_mw, 4U);
}

/* Eight-byte command tag followed by a nonzero little-endian session number. */
static const uint8_t start_tag[8] = {'W', 'P', 'T', 'S', 'T', 'A', 'R', 'T'};

void Nrf24_EncodeStart(uint8_t payload[NRF24_PAYLOAD_SIZE], uint32_t session)
{
    memcpy(payload, start_tag, sizeof(start_tag));
    PutLE(payload + sizeof(start_tag), session, 4U);
}

bool Nrf24_DecodeStart(const uint8_t payload[NRF24_PAYLOAD_SIZE], uint32_t *session)
{
    if (memcmp(payload, start_tag, sizeof(start_tag)) != 0)
        return false;
    uint32_t id = GetLE(payload + sizeof(start_tag), 4U);
    if (id == 0U)
        return false;
    *session = id;
    return true;
}

static const uint8_t sample_request_tag[4] = {'W', 'P', 'T', 'Q'};

static const uint8_t alignment_report_tag[] = { 'W', 'P', 'T', 'R' };

void Nrf24_EncodeAlignmentReport(uint8_t payload[NRF24_PAYLOAD_SIZE],
                                const Nrf24AlignmentReport *report)
{
    memcpy(payload, alignment_report_tag, sizeof(alignment_report_tag));
    PutLE(payload + 4U, report->sequence, 4U);
    PutLE(payload + 8U, report->vbus_valid ? report->vbus_mv : 0U, 2U);
    payload[10] = (uint8_t)report->outcome;
    payload[11] = report->vbus_valid ? 1U : 0U;
}

bool Nrf24_DecodeAlignmentReport(const uint8_t payload[NRF24_PAYLOAD_SIZE],
                                Nrf24AlignmentReport *report)
{
    if (memcmp(payload, alignment_report_tag, sizeof(alignment_report_tag)) != 0)
        return false;

    uint32_t sequence = GetLE(payload + 4U, 4U);
    uint16_t vbus_mv = (uint16_t)GetLE(payload + 8U, 2U);
    uint8_t outcome = payload[10];
    uint8_t vbus_valid = payload[11];
    if (sequence == 0U || outcome < NRF24_ALIGNMENT_TARGET_REACHED ||
        outcome > NRF24_ALIGNMENT_TARGET_DISABLED || vbus_valid > 1U ||
        (vbus_valid == 0U && vbus_mv != 0U))
        return false;

    *report = (Nrf24AlignmentReport){
        .sequence = sequence, .vbus_mv = vbus_mv,
        .outcome = (Nrf24AlignmentOutcome)outcome, .vbus_valid = vbus_valid != 0U,
    };
    return true;
}

static const uint8_t charge_tag[] = { 'W', 'P', 'T', 'C' };

void Nrf24_EncodeCharge(const Nrf24ChargeMessage *message, uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    memcpy(payload, charge_tag, sizeof(charge_tag));
    PutLE(payload + 4U, message->sequence, 4U);
    PutLE(payload + 8U, message->token, 2U);
    payload[10] = (uint8_t)message->state;
    payload[11] = 0U;
}

bool Nrf24_DecodeCharge(const uint8_t payload[NRF24_PAYLOAD_SIZE], Nrf24ChargeMessage *message)
{
    if (memcmp(payload, charge_tag, sizeof(charge_tag)) != 0 || payload[11] != 0U)
        return false;

    const uint32_t sequence = GetLE(payload + 4U, 4U);
    const uint16_t token = (uint16_t)GetLE(payload + 8U, 2U);
    const uint8_t state = payload[10];
    if (sequence == 0U || state < NRF24_CHARGE_QUERY || state > NRF24_CHARGE_STOP ||
        ((state == NRF24_CHARGE_RELAY_READY || state == NRF24_CHARGE_ALLOW) != (token != 0U)))
        return false;

    *message = (Nrf24ChargeMessage){ .sequence = sequence, .token = token, .state = (Nrf24ChargeState)state };
    return true;
}

void Nrf24_EncodeSampleRequest(uint8_t payload[NRF24_PAYLOAD_SIZE],
                               uint32_t session_id, uint32_t measurement_id)
{
    memcpy(payload, sample_request_tag, sizeof(sample_request_tag));
    PutLE(payload + 4U, session_id, 4U);
    PutLE(payload + 8U, measurement_id, 4U);
}

bool Nrf24_DecodeSampleRequest(const uint8_t payload[NRF24_PAYLOAD_SIZE],
                               uint32_t *session_id, uint32_t *measurement_id)
{
    if (memcmp(payload, sample_request_tag, sizeof(sample_request_tag)) != 0)
        return false;
    uint32_t session = GetLE(payload + 4U, 4U);
    uint32_t measurement = GetLE(payload + 8U, 4U);
    if (session == 0U || measurement == 0U)
        return false;
    *session_id = session;
    *measurement_id = measurement;
    return true;
}

void Nrf24_EncodeSessionSample(uint8_t payload[NRF24_PAYLOAD_SIZE],
                               const Nrf24SessionSample *sample)
{
    PutLE(payload, sample->session_id, 4U);
    PutLE(payload + 4U, sample->measurement_id, 4U);
    PutLE(payload + 8U, sample->vin_mv, 2U);
    PutLE(payload + 10U, sample->iin_ma, 2U);
}

void Nrf24_DecodeSessionSample(Nrf24SessionSample *sample,
                               const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    sample->session_id = GetLE(payload, 4U);
    sample->measurement_id = GetLE(payload + 4U, 4U);
    sample->vin_mv = (uint16_t)GetLE(payload + 8U, 2U);
    sample->iin_ma = (uint16_t)GetLE(payload + 10U, 2U);
}

void Nrf24_DecodePower(Nrf24PowerSample *sample, const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    sample->sequence = GetLE(payload, 4U);
    sample->vin_mv = (uint16_t)GetLE(payload + 4U, 2U);
    sample->iin_ma = (uint16_t)GetLE(payload + 6U, 2U);
    sample->pin_mw = GetLE(payload + 8U, 4U);
}
