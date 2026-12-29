#ifndef HOST_MONITOR_H
#define HOST_MONITOR_H
#include "servo_protocol.h"
#define SERVO_AXIS_COUNT 2U
/* Host monitor slots are zero based. Serial and SOEM addresses start at 1. */

typedef enum {
    DISABLE_NONE = 0,
    DISABLE_HOST_COMMAND = 1,
    DISABLE_HEARTBEAT_TIMEOUT = 2,
    DISABLE_PDO_INVALID = 3,
    DISABLE_DRIVE_FAULT = 4,
    DISABLE_FOLLOW_ERROR = 5,
    DISABLE_MOVE_TIMEOUT = 6,
    DISABLE_REMOTE_CONFLICT = 7,
    DISABLE_WRONG_MODE = 8,
    DISABLE_ENABLE_TIMEOUT = 9,
    DISABLE_BAD_STATE = 10,
    DISABLE_LOCAL = 11
} ServoDisableReason;

typedef struct {
    ServoDisableReason reason; /* Result of the most recent Take only. */
    uint32_t last_beat_ms, max_gap_ms, beats;
    uint16_t lease_id;
} HostDiagnostics;

extern volatile HostDiagnostics host_diag[SERVO_AXIS_COUNT];

/* Consume one accepted request before preparing the next PDO. */
uint8_t HostMonitor_Take(unsigned slot, uint32_t now, int enabled, int busy);
uint16_t HostMonitor_GetPlan(unsigned slot, SpPlan *plan);
int HostMonitor_SdoWriteAllowed(void);
void HostMonitor_SdoFinish(void);
void HostMonitor_Init(void);
void HostMonitor_Poll(uint32_t now_ms);
/* One slot holds all subscribed axes from ONE PDO cycle. */
#define HOST_SCOPE_DEPTH 16U
typedef struct {
    uint32_t head, tail, peak, overflows, overflow_frames;
    uint32_t tx_drops, cancelled, submitted;
} HostScopeDiagnostics;
extern volatile HostScopeDiagnostics host_scope_diag;
unsigned HostMonitor_Queued(void);
/* TIM3: publish each axis and commit once after both latest values are ready. */
void HostMonitor_Commit(void);
/* Foreground: send at most one snapshot. Must be outside the PDO guard. */
void HostMonitor_Drain(void);
void HostMonitor_Publish(unsigned slot, const SpStatus *sample);
extern volatile uint32_t host_frames_rx, host_frames_tx, host_tx_dropped;
extern volatile uint32_t host_parse_errors;
#endif
