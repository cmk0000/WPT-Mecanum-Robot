#ifndef NRF24_LINK_H
#define NRF24_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NRF24_PAYLOAD_SIZE 12U

typedef struct
{
    void *context;
    /* Assert CSN for the entire full-duplex transfer, then release it. */
    bool (*transfer)(void *context, uint8_t *tx, uint8_t *rx, size_t size);
    void (*set_ce)(void *context, bool high);
    void (*delay_us)(void *context, uint32_t us);
    uint32_t (*now_ms)(void *context);
} Nrf24Bus;

typedef enum { NRF24_PTX, NRF24_PRX } Nrf24Role;

typedef enum
{
    NRF24_OK,
    NRF24_PENDING,
    NRF24_EMPTY,
    NRF24_RETRY_LIMIT,
    NRF24_TIMEOUT,
    NRF24_IO_ERROR,
    NRF24_BAD_STATE
} Nrf24Result;

typedef struct
{
    Nrf24Bus bus;
    Nrf24Role role;
    bool ready;
    bool tx_pending;
    uint32_t tx_started_ms;
} Nrf24Link;

typedef struct
{
    uint32_t sequence;
    uint16_t vin_mv;
    uint16_t iin_ma;
    uint32_t pin_mw;
} Nrf24PowerSample;

/* Run after power-on, before init. CE is held low and the channel is restored. */
Nrf24Result Nrf24_Probe(const Nrf24Bus *bus);
Nrf24Result Nrf24_Init(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role);
Nrf24Result Nrf24_StartTx(Nrf24Link *link, const uint8_t payload[NRF24_PAYLOAD_SIZE]);
Nrf24Result Nrf24_PollTx(Nrf24Link *link);
Nrf24Result Nrf24_TryReceive(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE]);

void Nrf24_EncodePower(uint8_t payload[NRF24_PAYLOAD_SIZE], const Nrf24PowerSample *sample);
void Nrf24_DecodePower(Nrf24PowerSample *sample, const uint8_t payload[NRF24_PAYLOAD_SIZE]);

#endif
