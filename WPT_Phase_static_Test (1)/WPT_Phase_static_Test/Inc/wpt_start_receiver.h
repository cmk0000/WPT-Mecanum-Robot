#ifndef WPT_START_RECEIVER_H
#define WPT_START_RECEIVER_H

#include "nrf24_link.h"

/* Return true after supplying a DC input current reading in mA. */
typedef bool (*WptTxReadCurrent)(uint32_t measurement_id, uint16_t *iin_ma);

/* The reader is selected at START. Pass NULL when the input sensor is unavailable. */
void WptStartReceiver_Poll(Nrf24Link *link, const Nrf24Bus *bus, WptTxReadCurrent read_current);

/* Call from the polling loop to read the latest unconsumed report, if any. */
bool WptStartReceiver_TakeAlignmentReport(Nrf24AlignmentReport *report);
bool WptStartReceiver_TakeChargeRequest(Nrf24ChargeMessage *request);

#endif
