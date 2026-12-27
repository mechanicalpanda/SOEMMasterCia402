#ifndef MASTER_SDO_H
#define MASTER_SDO_H
#include <stdint.h>

/* Foreground only. One expedited, single-subindex transfer at a time.
 * Bits are little-endian scalar data, never numerically cast a REAL32. */
enum { SDO_OK, SDO_TIMEOUT, SDO_WKC, SDO_ABORT, SDO_FORMAT, SDO_CANCELLED, SDO_LINK };
enum { SDO_IDLE, SDO_SM0, SDO_DRAIN, SDO_DROP, SDO_SEND, SDO_WAIT, SDO_FETCH, SDO_DONE };
enum { SDO_LOCAL, SDO_SERIAL, SDO_FAULT };
typedef struct {
    uint16_t index;
    uint8_t sub, size, write, source;
    uint32_t bits;
} SdoRequest;
typedef struct {
    uint8_t state, result, submitted, slave;
    SdoRequest req;
    uint32_t started, elapsed, bits, abort_code;
} SdoJob;
extern SdoJob sdo_job;
typedef struct {
    uint32_t completed, errors, deferred, peak_us, late, last_abort;
    uint8_t last_result;
} SdoStats;
extern volatile SdoStats sdo_stats;
typedef struct {
    uint16_t wo, ro, wl, rl;
    uint8_t *counter;
} SdoMailbox;
typedef int (*SdoExchange)(int write, uint16_t reg, uint16_t size, uint8_t *data);
int Sdo_Start(const SdoRequest *r, uint32_t now);
int Sdo_Busy(void);
void Sdo_Step(uint32_t now, int link_ok, int allow_write, int budget,
              const SdoMailbox *box, SdoExchange exchange);
void Sdo_Release(void);
#endif
