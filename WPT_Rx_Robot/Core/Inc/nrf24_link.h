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
    bool dynamic_payload;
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

typedef struct
{
    uint32_t session_id;
    uint32_t measurement_id;
    uint16_t vin_mv;
    uint16_t iin_ma;
} Nrf24SessionSample;

typedef enum
{
    NRF24_ALIGNMENT_TARGET_REACHED = 1,
    NRF24_ALIGNMENT_TARGET_NOT_REACHED = 2,
    NRF24_ALIGNMENT_TARGET_DISABLED = 3
} Nrf24AlignmentOutcome;

typedef struct
{
    uint32_t sequence;
    uint16_t vbus_mv;
    Nrf24AlignmentOutcome outcome;
    bool vbus_valid;
} Nrf24AlignmentReport;

typedef enum
{
    NRF24_CHARGE_QUERY = 1,
    NRF24_CHARGE_RELAY_READY,
    NRF24_CHARGE_ALLOW,
    NRF24_CHARGE_STOP
} Nrf24ChargeState;

typedef struct
{
    uint32_t sequence;
    uint16_t token;
    Nrf24ChargeState state;
} Nrf24ChargeMessage;

/* Run after power-on, before init. CE is held low and the channel is restored. */
Nrf24Result Nrf24_Probe(const Nrf24Bus *bus);
Nrf24Result Nrf24_Init(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role);
Nrf24Result Nrf24_InitStartPipe(Nrf24Link *link, const Nrf24Bus *bus, Nrf24Role role);
/* A NULL payload discards any ACK left over from the previous session. */
Nrf24Result Nrf24_SetAckPayload(Nrf24Link *link, const uint8_t payload[NRF24_PAYLOAD_SIZE]);
Nrf24Result Nrf24_ReadAckPayload(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE]);
void Nrf24_EncodeSampleRequest(uint8_t payload[NRF24_PAYLOAD_SIZE],
                               uint32_t session_id, uint32_t measurement_id);
bool Nrf24_DecodeSampleRequest(const uint8_t payload[NRF24_PAYLOAD_SIZE],
                               uint32_t *session_id, uint32_t *measurement_id);
void Nrf24_EncodeSessionSample(uint8_t payload[NRF24_PAYLOAD_SIZE],
                               const Nrf24SessionSample *sample);
void Nrf24_DecodeSessionSample(Nrf24SessionSample *sample,
                               const uint8_t payload[NRF24_PAYLOAD_SIZE]);
void Nrf24_EncodeStart(uint8_t payload[NRF24_PAYLOAD_SIZE], uint32_t session);
bool Nrf24_DecodeStart(const uint8_t payload[NRF24_PAYLOAD_SIZE], uint32_t *session);
void Nrf24_EncodeAlignmentReport(uint8_t payload[NRF24_PAYLOAD_SIZE],
                                const Nrf24AlignmentReport *report);
bool Nrf24_DecodeAlignmentReport(const uint8_t payload[NRF24_PAYLOAD_SIZE],
                                Nrf24AlignmentReport *report);
void Nrf24_EncodeCharge(const Nrf24ChargeMessage *message, uint8_t payload[NRF24_PAYLOAD_SIZE]);
bool Nrf24_DecodeCharge(const uint8_t payload[NRF24_PAYLOAD_SIZE], Nrf24ChargeMessage *message);
Nrf24Result Nrf24_StartTx(Nrf24Link *link, const uint8_t payload[NRF24_PAYLOAD_SIZE]);
Nrf24Result Nrf24_PollTx(Nrf24Link *link);
Nrf24Result Nrf24_TryReceive(Nrf24Link *link, uint8_t payload[NRF24_PAYLOAD_SIZE]);

void Nrf24_EncodePower(uint8_t payload[NRF24_PAYLOAD_SIZE], const Nrf24PowerSample *sample);
void Nrf24_DecodePower(Nrf24PowerSample *sample, const uint8_t payload[NRF24_PAYLOAD_SIZE]);

#endif
