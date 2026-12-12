#include "nrf24_link.h"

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
    TEST_CHANNEL = 76, TX_TIMEOUT_MS = 20
};

static const uint8_t pipe_address[] = {0xC7, 0x8D, 0x23, 0xB4, 0x5A};

static bool TransferCommand(const Nrf24Bus *bus, uint8_t cmd, const uint8_t *out,
                            uint8_t *in, size_t count, uint8_t *status)
{
    uint8_t tx[NRF24_PAYLOAD_SIZE + 1U] = {cmd};
    uint8_t rx[NRF24_PAYLOAD_SIZE + 1U];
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

Nrf24Result Nrf24_Init(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role)
{
    link->bus = *bus;
    link->role = role;
    link->ready = false;
    link->tx_pending = false;
    bus->set_ce(bus->context, false);

    if (!WriteRegister(bus, REG_CONFIG, CONFIG_CRC_2_BYTES) ||
        Nrf24_Probe(bus) != NRF24_OK ||
        !WriteRegister(bus, REG_SETUP_AW, 0x03U) ||
        !WriteRegister(bus, REG_EN_AA, 0x01U) ||
        !WriteRegister(bus, REG_EN_RXADDR, 0x01U) ||
        !WriteRegister(bus, REG_SETUP_RETR, 0x23U) ||
        !WriteRegister(bus, REG_RF_CH, TEST_CHANNEL) ||
        !WriteRegister(bus, REG_RF_SETUP, 0x02U) ||  /* 1 Mbps, -12 dBm. */
        !WriteRegister(bus, REG_DYNPD, 0U) ||
        !WriteRegister(bus, REG_FEATURE, 0U) ||
        !TransferCommand(bus, 0x20U | REG_RX_ADDR_P0, pipe_address, NULL, sizeof(pipe_address), NULL) ||
        !TransferCommand(bus, 0x20U | REG_TX_ADDR, pipe_address, NULL, sizeof(pipe_address), NULL) ||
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

Nrf24Result Nrf24_TryReceive(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    if (!link->ready || link->role != NRF24_PRX)
        return NRF24_BAD_STATE;

    const Nrf24Bus *bus = &link->bus;
    uint8_t fifo_status;
    if (!ReadRegister(bus, REG_FIFO_STATUS, &fifo_status))
        return NRF24_IO_ERROR;
    if (fifo_status & FIFO_RX_EMPTY)
        return NRF24_EMPTY;
    if (!TransferCommand(bus, CMD_READ_PAYLOAD, NULL, payload, NRF24_PAYLOAD_SIZE, NULL) ||
        !WriteRegister(bus, REG_STATUS, STATUS_RX_DR))
        return NRF24_IO_ERROR;
    return NRF24_OK;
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

void Nrf24_DecodePower(Nrf24PowerSample *sample, const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    sample->sequence = GetLE(payload, 4U);
    sample->vin_mv = (uint16_t)GetLE(payload + 4U, 2U);
    sample->iin_ma = (uint16_t)GetLE(payload + 6U, 2U);
    sample->pin_mw = GetLE(payload + 8U, 4U);
}
