//############################################################
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//版权所有，盗版必究
//EtherCAT从站学习板
//Author：廷华电子设计
//淘宝店铺: https://shop461235811.taobao.com/
//我的博客：https://blog.csdn.net/zhandouhu/article/category/9455918
//############################################################

#include "stm32f4xx_tim.h"
#include "stm32f4xx.h"
#include "./Bsp/led/bsp_led.h" 
#include "./Bsp/usart/bsp_debug_usart.h"
#include "./Bsp/systick/bsp_SysTick.h"
#include "./Bsp/key/bsp_key.h"
#include "netconf.h"
#include "LAN8742A.h"



#include "osal.h"
#include "servo_control.h"
#include "host_monitor.h"
#include "master_sdo.h"
#include "rt_stats.h"
#include "Bsp/usart/host_uart.h"
#include <string.h>
#include "ethercattype.h"
#include "nicdrv.h"
#include "ethercatbase.h"
#include "ethercatmain.h"
#include "ethercatdc.h"
#include "ethercatcoe.h"
#include "ethercatfoe.h"
#include "ethercatconfig.h"
#include "ethercatprint.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
extern __IO uint8_t EthLinkStatus;
__IO uint32_t LocalTime = 0; /* this variable is used to create a time reference incremented by the PDO period */

__IO uint32_t pdoTimeFlag = 0;
/* OP: only TIM3 runs PDO. Startup continues to use pdoTimeFlag.
 * A foreground slot serializes the shared UART, mailbox and snapshot state.
 * Never spin in TIM3 waiting for the interrupted foreground to finish. */
static volatile uint8_t cyclic_irq, foreground_slot;
static volatile uint32_t cycles_done, pdo_deferred, pdo_deferred_slot;
static volatile uint32_t host_peak_us, tx_prepare_peak_us;
enum { SLOT_HOST=1, SLOT_SDO, SLOT_REPORT };
#define HOST_GUARD_US 250U

static volatile uint8_t planning_active;
static volatile uint32_t plan_us, plan_max_us, plan_pdos, plan_pdos_total;
static volatile uint32_t pdo_us, pdo_max_us, pdo_overruns;
static volatile int print_count, bad_wkc_count;

/* Private function prototypes -----------------------------------------------*/
static void TIM3_Config(uint16_t period,uint16_t prescaler);
/* Private functions ---------------------------------------------------------*/

#define EC_TIMEOUTMON 500
/* Local ec_dcsync0 wrapper accepts microseconds and a nanosecond shift. */
#define SYNC0TIME SERVO_PERIOD_US
#define PDO_RX_WAIT_US ((SERVO_PERIOD_US / 2U < EC_TIMEOUTRET) ? \
                        SERVO_PERIOD_US / 2U : EC_TIMEOUTRET)
static volatile uint32_t tx_gap_us, tx_gap_max_us, rx_max_us;
static volatile uint32_t pdo_late_count;
static uint32_t last_tx_cycles;
static uint8_t tx_seen;

//#define TRUE                1
//#define FALSE               0

extern int ec_slavecount;

//char IOmap[4096];
#include "ethercat_master.h"

int dorun = 0;
int DCdiff;


int expectedWKC;
boolean needlf;
volatile int wkc;
boolean inOP;
uint8 currentgroup = 0;

uint64_t sss = 1000000000000000000L;
uint64_t dc_ref = 0;
//long long app_time_base = 0;
uint64_t app_time = 0;
uint32 app_time_last = 0;
int32 pll_limit = SYNC0TIME / 1000;;
float pll_p = 0.005;
float pll_i = 0.01;
double pll_isum = 0.0;
double periodfp = (double) SYNC0TIME * 0.000000001;

uint64 app_time_base = 0;
uint64 ref_time_base = 0;
uint64 sync_start_time = 0;
int64 app_time_offset = 0;

uint64_t ref, now;
int32 dc_time_valid = 1;
uint32 dc_time = 0;
uint32 dc_time_last = 0;
int32 pll_err = 0;
int32 pll_out = 0;

extern int8_t ethernetif_init(void);
int oloop, iloop;

/* RAM trace. Only the cyclic IRQ writes records. */
#define TRACE_N 512U

typedef struct
{
    uint32_t ms;
    int32_t tp, ap, diff, vel, goal;
    int32_t plan_mrpm;
    int wkc_rx;
    uint16_t cw, sw, next_cw;
    uint8_t valid, mode, step_before, step_after;
    uint8_t busy_before, busy_after, done, axis_err, move_err;
} TraceRow;

typedef struct {
    ServoDisableReason reason;
    uint32_t count, time_ms, last_beat_ms, beat_age_ms, max_gap_ms, beats;
    uint16_t lease_id, prev_cw, prev_sw, sent_cw, rx_sw;
    int32_t rx_wkc, expected_wkc, target, actual, error_counts;
    uint8_t prev_step, axis_error, move_error, rx_valid;
} DisableSnapshot;

/* Fault reset state machine */
typedef enum
{
    RESET_IDLE,
    RESET_LOW,
    RESET_HIGH,
    RESET_VERIFY

} ResetPhase;


typedef struct {
    unsigned slot;
    PDO_Output *outputs;
    PDO_Input *inputs;
    ServoAxis axis;
    ServoMove move;
    volatile uint8 motor_enable, motor_fault_read, motor_fault_reset;
    volatile uint16 last_fault_code;
    volatile uint8 fault_code_valid;
    ResetPhase reset_phase;
    uint32 reset_started_ms;
    SpStatus host_sample;
    uint16_t serial_move_seq, prev_cw;
    uint8_t prev_step, requested;
    volatile uint32_t move_peak_error;
    volatile DisableSnapshot disable_diag;
    TraceRow trace_buf[TRACE_N];
    volatile TraceRow trace_last;
    volatile unsigned trace_count, trace_wr;
    volatile uint8_t trace_frozen, trace_dump, trace_clear;
    unsigned trace_rd, trace_left, trace_div;
} ServoDevice;

static ServoDevice axes[SERVO_AXIS_COUNT];

/* Single producer (TIM3), single consumer (foreground). No printf in PDO. */
enum { LOG_REJECT, LOG_RESET, LOG_TIMEOUT, LOG_CANCEL, LOG_OK, LOG_HEADER, LOG_ROW };
typedef struct {
    unsigned kind, slot, sw;
    TraceRow row;
} PdoLog;
static PdoLog logs[8];
static volatile unsigned log_in, log_out, log_dropped;
static int QueueLog(unsigned kind, unsigned slot, unsigned sw, const TraceRow *row)
{
    PdoLog *entry;
    if (log_in-log_out >= 8U) { ++log_dropped; return 0; }
    entry=&logs[log_in%8U];
    entry->kind=kind;
    entry->slot=slot;
    entry->sw=sw;
    if(row) entry->row=*row;
    __DMB();
    ++log_in;
    return 1;
}
static ServoPair pair;
static PairQueue pair_queue;
/* DWT cycles, lifetime peaks. SEG_CMD still reports total command work. */
static volatile uint32_t cmd_pre_peak_cycles, cmd_post_peak_cycles;
static int PairActive(void)
{
    return pair.state>=PLAN_REQUESTED && pair.state<=PLAN_RUNNING;
}
static void StopBoth(void)
{
    unsigned i;
    Pair_Abort(&pair,6);
    for(i=0;i<2;i++) {
        ServoDevice *d=&axes[i];
        d->motor_enable=0;
        d->outputs->ControlWord=0;
        d->outputs->TargetVelocity=0;
        d->outputs->AccelerationMrpmS=0;
    }
}
static uint32_t last_pdo_ms;
volatile uint32_t pdo_max_gap_ms, pdo_skipped;
volatile int64 dc_period_ns;
volatile uint32_t dc_bad_periods;
static void Trace_Begin(ServoDevice *dvc)
{
    TraceRow *r;

    /* Clear only when idle. No RAM wipe or blocking UART transfer. */
    if (dvc->trace_clear)
    {
        dvc->trace_clear = 0;
        if (!dvc->move.busy && !dvc->move.request)
        {
            dvc->trace_frozen = 0;
            dvc->trace_count = dvc->trace_wr = 0;
            dvc->trace_left = dvc->trace_dump = 0;
        }
    }
    if (dvc->trace_frozen)
        return;

    r = &dvc->trace_buf[dvc->trace_wr];
    r->ms = LocalTime;
    r->tp = dvc->outputs->TargetPos;
    r->plan_mrpm = dvc->outputs->TargetVelocity; /* Actual CSP command sent this cycle. */
    r->cw = dvc->outputs->ControlWord;
    r->step_before = (uint8_t)dvc->axis.step;
    r->busy_before = dvc->move.busy;
}

/* Call after ecat_app. One CSV row every three idle PDO cycles. */
static void Trace_End(ServoDevice *dvc, int rx)
{
    TraceRow *r;
    int64_t d;

    if (!dvc->trace_frozen)
    {
        dvc->trace_dump = 0;
        r = &dvc->trace_buf[dvc->trace_wr];
        r->wkc_rx = rx;
        r->valid = (rx == expectedWKC);
        r->ap = r->valid ? dvc->inputs->CurrentPosition : 0;
        r->vel = r->valid ? dvc->inputs->CurrentVelocity : 0;
        r->sw = r->valid ? dvc->inputs->StatusWord : 0;
        r->mode = r->valid ? dvc->inputs->CurrentMode : 0;
        d = r->valid ? (int64_t)r->tp - r->ap : 0;
        r->diff = d > INT32_MAX ? INT32_MAX :
                  d < INT32_MIN ? INT32_MIN : (int32_t)d;
        r->goal = dvc->move.goal;
        r->next_cw = dvc->outputs->ControlWord;
        r->step_after = (uint8_t)dvc->axis.step;
        r->busy_after = dvc->move.busy;
        r->done = dvc->move.done;
        r->axis_err = (uint8_t)dvc->axis.error;
        r->move_err = dvc->move.error;

        dvc->trace_wr = (dvc->trace_wr + 1U) % TRACE_N;
        if (dvc->trace_count < TRACE_N)
            ++dvc->trace_count;

        /* End of an accepted move: fault, cancellation or success. */
        if (r->busy_before && !r->busy_after)
        {
            dvc->trace_last = *r;
            dvc->trace_frozen = 1;
        }
        return;
    }

    if (planning_active || dvc->move.busy || dvc->move.request)
        return;
    if (dvc->trace_dump)
    {
        dvc->trace_dump = 0;
        dvc->trace_left = dvc->trace_count;
        dvc->trace_rd = (dvc->trace_wr + TRACE_N - dvc->trace_count) % TRACE_N;
        dvc->trace_div = 0;
        if(!QueueLog(LOG_HEADER,dvc->slot,0,NULL)) dvc->trace_dump=1;
        return;
    }
    if (!dvc->trace_left || ++dvc->trace_div < 3U)
        return;
    dvc->trace_div = 0;
    r = &dvc->trace_buf[dvc->trace_rd];
    if(!QueueLog(LOG_ROW,dvc->slot,0,r)) return;
    dvc->trace_rd = (dvc->trace_rd + 1U) % TRACE_N;
    --dvc->trace_left;
}

static void DrainLog(void)
{
    const PdoLog *entry;
    const TraceRow *r;
    if(log_out==log_in) return;
    __DMB();
    entry=&logs[log_out%8U];
    r=&entry->row;
    switch(entry->kind) {
    case LOG_REJECT: printf("Request rejected: need Fault, CW=0, enable=0, one request\r\n"); break;
    case LOG_RESET: printf("Reset requested\r\n"); break;
    case LOG_TIMEOUT: printf("Reset timeout SW=%04X\r\n",entry->sw); break;
    case LOG_CANCEL: printf("Reset cancelled SW=%04X\r\n",entry->sw); break;
    case LOG_OK: printf("Reset OK SW=%04X, enable=0\r\n",entry->sw); break;
    case LOG_HEADER: printf("TR,axis,ms,tp,ap,diff,vel,goal,wkc,valid,sw,cw,nextCW,mode,step0,step1,busy0,busy1,done,axisErr,moveErr,plan_mrpm\r\n");
        break;
    case LOG_ROW:
        printf("TR,%u,%lu,%ld,%ld,%ld,%ld,%ld,%d,%u,%04X,%04X,%04X,%u,%u,%u,%u,%u,%u,%u,%u,%ld\r\n",
               entry->slot+1U, (unsigned long)r->ms, (long)r->tp, (long)r->ap,
               (long)r->diff, (long)r->vel, (long)r->goal,
               r->wkc_rx, (unsigned)r->valid, (unsigned)r->sw,
               (unsigned)r->cw, (unsigned)r->next_cw, (unsigned)r->mode,
               (unsigned)r->step_before, (unsigned)r->step_after,
               (unsigned)r->busy_before, (unsigned)r->busy_after,
               (unsigned)r->done, (unsigned)r->axis_err, (unsigned)r->move_err,
               (long)r->plan_mrpm);
        break;
    }
    __DMB();
    ++log_out;
}

static void CycleTimeUpdate(void)
{
    uint32_t now = LocalTime;
    uint32_t gap = now - last_pdo_ms;
    if (last_pdo_ms) {
        if (gap > pdo_max_gap_ms) pdo_max_gap_ms = gap;
        if (gap > SERVO_PERIOD_US / 1000U)
            pdo_skipped += gap / (SERVO_PERIOD_US / 1000U) - 1U;
    }
    last_pdo_ms = now;
}

static void HostSample_Begin(ServoDevice *dvc)
{
    dvc->host_sample.time_ms = LocalTime;
    dvc->host_sample.target = dvc->outputs->TargetPos;
    dvc->host_sample.target_mrpm = dvc->outputs->TargetVelocity; /* CSP milli-RPM */
    dvc->host_sample.control = dvc->outputs->ControlWord;
}

static int32_t HostSaturate(int64_t value)
{
    return value > INT32_MAX ? INT32_MAX :
           value < INT32_MIN ? INT32_MIN : (int32_t)value;
}

static void HostSample_End(ServoDevice *dvc, int rx)
{
    SpStatus *s = &dvc->host_sample;
    int valid = (rx == expectedWKC && expectedWKC > 0);
    s->wkc = rx;
    s->expected_wkc = (uint16_t)expectedWKC;
    s->actual = valid ? dvc->inputs->CurrentPosition : 0;
    s->error_counts = valid ? HostSaturate((int64_t)s->target - s->actual) : 0;
    if (valid && dvc->serial_move_seq) {
        uint32_t e = (uint32_t)(s->error_counts < 0 ? -(int64_t)s->error_counts : s->error_counts);
        if (e > dvc->move_peak_error) dvc->move_peak_error = e;
    }
    s->actual_mrpm = valid ? HostSaturate((int64_t)dvc->inputs->CurrentVelocity * 1000) : 0;
    s->status = valid ? dvc->inputs->StatusWord : 0;
    s->mode = valid ? dvc->inputs->CurrentMode : 0;
    s->goal = dvc->move.goal;
    s->step = (uint8_t)dvc->axis.step;
    s->axis_error = (uint8_t)dvc->axis.error;
    s->move_error = dvc->move.error;
    s->limit_flags = (uint8_t)dvc->move.limit_flags;
    s->fault_code = dvc->fault_code_valid ? dvc->last_fault_code : 0;
    s->flags = valid ? SP_VALID : 0;
    if ((s->status & 0x006FU) == 0x0027U) s->flags |= SP_ENABLED;
    if (dvc->move.armed) s->flags |= SP_ARMED;
    if (dvc->move.busy) s->flags |= SP_MOVING;
    if (dvc->move.done) s->flags |= SP_DONE;
    if (dvc->fault_code_valid) s->flags |= SP_FAULT_CODE_VALID;
    s->move_seq = dvc->serial_move_seq;
    HostMonitor_Publish(dvc->slot,s);
}

/* Keil Watch: latch one snapshot per falling edge. RAM only.
 * No printing, SDO or serial traffic in the control path. */
static ServoDisableReason DisableCause(ServoDevice *dvc, int rx, uint8_t requested)
{
    if (host_diag[dvc->slot].reason != DISABLE_NONE) return host_diag[dvc->slot].reason;
    if (!requested) return DISABLE_LOCAL;
    if (rx != expectedWKC) return DISABLE_PDO_INVALID;
    switch (dvc->axis.error) {
    case SERVO_BAD_WKC:     return DISABLE_PDO_INVALID;
    case SERVO_DRIVE_FAULT: return DISABLE_DRIVE_FAULT;
    case SERVO_WRONG_MODE:  return DISABLE_WRONG_MODE;
    case SERVO_TIMEOUT:     return DISABLE_ENABLE_TIMEOUT;
    case SERVO_BAD_STATE:   return DISABLE_BAD_STATE;
    default: break;
    }
    if (dvc->move.error == 3) return DISABLE_FOLLOW_ERROR;
    if (dvc->move.error == 4) return DISABLE_MOVE_TIMEOUT;
    return DISABLE_LOCAL;
}

static void RecordDisable(ServoDevice *dvc, ServoDisableReason cause, uint16_t prev_cw,
                          uint8_t prev_step, int rx)
{
    volatile DisableSnapshot *d = &dvc->disable_diag;
    d->time_ms = dvc->host_sample.time_ms;
    d->reason = cause;
    d->lease_id = host_diag[dvc->slot].lease_id;
    d->beats = host_diag[dvc->slot].beats;
    d->last_beat_ms = host_diag[dvc->slot].last_beat_ms;
    d->beat_age_ms = d->beats ? d->time_ms - d->last_beat_ms : 0;
    d->max_gap_ms = host_diag[dvc->slot].max_gap_ms;
    d->prev_step = prev_step;
    d->prev_cw = prev_cw;
    d->prev_sw = dvc->host_sample.status;
    d->sent_cw = dvc->host_sample.control;
    d->rx_wkc = rx;
    d->expected_wkc = expectedWKC;
    d->rx_valid = rx == expectedWKC && expectedWKC > 0;
    d->rx_sw = d->rx_valid ? dvc->inputs->StatusWord : 0;
    d->target = dvc->host_sample.target;
    d->actual = d->rx_valid ? dvc->inputs->CurrentPosition : 0;
    d->error_counts = d->rx_valid ? HostSaturate((int64_t)d->target - d->actual) : 0;
    d->axis_error = dvc->axis.error;
    d->move_error = dvc->move.error;
    ++d->count;
}

/* Only one raw datagram per idle window. SOEM ec_SDOread/write and
 * ec_mbx* have internal retry loops; none of them runs here. */
#define SDO_FRAME_US  160U
#define SDO_RESERVE_US  450U
extern ETH_DMADESCTypeDef *DMATxDescToSet;

static int SdoDatagram(int write, uint16_t reg, uint16_t size, uint8_t *data)
{
    uint32_t start = DWT->CYCCNT;
    const uint32_t ticks = (SystemCoreClock / 1000000U) * SDO_FRAME_US;
    int idx, rc;
    if (pdoTimeFlag || TIM3->CNT >= SYNC0TIME - SDO_RESERVE_US ||
        (DMATxDescToSet->Status & ETH_DMATxDesc_OWN)) return -1;

    idx = ec_getindex();
    ec_setupdatagram(&ecx_port.txbuf[idx], write ? EC_CMD_FPWR : EC_CMD_FPRD,
                     (uint8)idx, ec_slave[sdo_job.slave].configadr, reg, size, data);
    if (pdoTimeFlag || TIM3->CNT >= SYNC0TIME - SDO_RESERVE_US ||
        DWT->CYCCNT - start >= ticks) {
        ec_setbufstat(idx, EC_BUF_EMPTY);
        return -1;
    }
    ec_outframe(idx, 0);
    do {
        rc = ec_inframe(idx, 0); /* one non-blocking RX descriptor */
    } while (rc < 0 && !pdoTimeFlag && DWT->CYCCNT - start < ticks);
    if (rc == 1 && !write)
        memcpy(data, &ecx_port.rxbuf[idx][EC_HEADERSIZE], size);
    ec_setbufstat(idx, EC_BUF_EMPTY);
    return rc;
}

/* Foreground only, after RunPdoCycle, before periodic logging. The cyclic
 * ISR never enters this function. The next TIM3 release always wins. */
static void ServiceSdo(void)
{
    SdoMailbox box;
    uint32_t start, us, now;
    int budget, permit;
    ServoDevice *dvc;
    if (!Sdo_Busy()) return;
    if (!sdo_job.slave || sdo_job.slave>SERVO_AXIS_COUNT) return;
    dvc=&axes[sdo_job.slave-1];
    start = DWT->CYCCNT;
    now = LocalTime;
    box.wo = ec_slave[sdo_job.slave].mbx_wo;
    box.ro = ec_slave[sdo_job.slave].mbx_ro;
    box.wl = ec_slave[sdo_job.slave].mbx_l;
    box.rl = ec_slave[sdo_job.slave].mbx_rl;
    box.counter = &ec_slave[sdo_job.slave].mbx_cnt;
    budget = !pdoTimeFlag && TIM3->CNT < SYNC0TIME - SDO_RESERVE_US - 30U &&
             !(DMATxDescToSet->Status & ETH_DMATxDesc_OWN);
    permit = !dvc->move.busy && !dvc->move.request && dvc->reset_phase == RESET_IDLE &&
             !dvc->motor_fault_reset && !dvc->motor_fault_read &&
             (sdo_job.req.source == SDO_SERIAL ? HostMonitor_SdoWriteAllowed() :
              (!dvc->motor_enable && dvc->axis.step == SERVO_OFF));
    Sdo_Step(now, wkc == expectedWKC && expectedWKC > 0, permit,
             budget, &box, SdoDatagram);
    if (sdo_job.state == SDO_DONE) {
        if (sdo_job.req.source == SDO_SERIAL)
            HostMonitor_SdoFinish();
        else if (sdo_job.req.source == SDO_FAULT && sdo_job.result == SDO_OK &&
                 wkc == expectedWKC && (dvc->inputs->StatusWord & 0x4fU) == 8U) {
            dvc->last_fault_code = (uint16)sdo_job.bits;
            dvc->fault_code_valid = 1;
        }
        if (sdo_job.req.source != SDO_LOCAL) Sdo_Release();
    }
    us = (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
    if (us > sdo_stats.peak_us) sdo_stats.peak_us = us;
    if (budget && (LocalTime != now || pdoTimeFlag)) ++sdo_stats.late;
}

static void ReadDriveFault(ServoDevice *dvc, uint16 slave)
{
    const SdoRequest r = {0x603F, 0, 2, 0, SDO_FAULT, 0};
    dvc->fault_code_valid = 0;
    if (Sdo_Start(&r, LocalTime)) sdo_job.slave=(uint8)slave;
}
/**
 * @brief Process manual fault read and reset requests.
 *
 * @param slave   EtherCAT slave index.
 * @param valid   PDO communication valid.
 * @param sent_cw Control word sent in current cycle.
 */
static void FaultService(ServoDevice *dvc, uint16 slave,
                         int valid,
                         uint16 sent_cw)
{
    uint8 read_req = dvc->motor_fault_read;

    uint8 reset_req = dvc->motor_fault_reset;

    uint16 sw;
    uint16 state;

    int fault;

    /* Leave manual requests pending during planning. */
    if (!planning_active)
    {
        dvc->motor_fault_read = 0;
        dvc->motor_fault_reset = 0;
    }

    /* Check PDO communication */

    if (!valid)
    {
        dvc->reset_phase = RESET_IDLE;

        dvc->fault_code_valid = 0;

        dvc->motor_enable = 0;

        return;
    }

    /* Read CiA402 status */

    sw = dvc->inputs->StatusWord;

    state = sw & 0x006FU;

    fault = ((sw & 0x004FU) == 0x0008U);

    if (!fault)
        dvc->fault_code_valid = 0;

    /* Defer manual service while the planner owns its buffer. */
    if (planning_active)
        return;

    /*---------------------------------------
      Waiting for manual request
    ---------------------------------------*/

    if (dvc->reset_phase == RESET_IDLE)
    {
        if (!read_req && !reset_req)
            return;

        /* Only allow service while disabled
           and in the Fault state */

        if (!fault ||
            dvc->motor_enable ||
            sent_cw != 0 ||
            (read_req && reset_req))
        {
            QueueLog(LOG_REJECT,dvc->slot,sw,NULL);

            return;
        }

        /* Read fault code */

        if (read_req)
        {
            /* A simultaneous request on the other axis may own the mailbox. */
            if (Sdo_Busy()) { dvc->motor_fault_read=1; return; }
            ReadDriveFault(dvc,slave);

            return;
        }

        /* Start manual fault reset */

        dvc->reset_started_ms = LocalTime;

        dvc->reset_phase = RESET_LOW;

        QueueLog(LOG_RESET,dvc->slot,sw,NULL);

        return;
    }

    /* Keep motor disabled during reset */

    dvc->motor_enable = 0;

    /* Reset timeout: 1000 ms */

    if ((uint32)(LocalTime - dvc->reset_started_ms)
        >= 1000U)
    {
        dvc->reset_phase = RESET_IDLE;

        QueueLog(LOG_TIMEOUT,dvc->slot,sw,NULL);

        return;
    }

    /*---------------------------------------
      Reset state machine
    ---------------------------------------*/

    if (dvc->reset_phase == RESET_LOW)
    {
        if (!fault || sent_cw != 0)
        {
            dvc->reset_phase = RESET_IDLE;

            QueueLog(LOG_CANCEL,dvc->slot,sw,NULL);

            return;
        }

        dvc->reset_phase = RESET_HIGH;
    }

    else if (dvc->reset_phase == RESET_HIGH)
    {
        /* Clear bit 7 in the next PDO cycle */

        dvc->reset_phase = RESET_VERIFY;
    }

    else if (sent_cw == 0 &&
             (state == 0x21U ||
              state == 0x20U ||
              (sw & 0x004FU) == 0x40U))
    {
        /* Reset successful */

        dvc->reset_phase = RESET_IDLE;

        if (dvc->axis.error == SERVO_DRIVE_FAULT)
            dvc->axis.error = SERVO_OK;

        QueueLog(LOG_OK,dvc->slot,sw,NULL);
    }
}


static void ecat_app(ServoDevice *dvc, int valid)
{
    /* Update CiA402 state machine */

    if (!Servo_Update(&dvc->axis,
                      dvc->motor_enable == 1U,
                      valid,
                      valid ? dvc->inputs->StatusWord : 0U,
                      valid ? dvc->inputs->CurrentMode : 0U,
                      valid ? dvc->inputs->CurrentPosition : 0,
                      LocalTime))
    {
        dvc->motor_enable = 0;
    }

    /* Update position command */

    if(!PairActive()) Servo_MoveUpdate(&dvc->axis,
                     &dvc->move,
                     valid ? dvc->inputs->CurrentPosition : 0,
                     LocalTime);

}

static void WriteNext(ServoDevice *dvc)
{
    /* Check motion error */

    if (dvc->axis.step == SERVO_OFF)
    {
        dvc->motor_enable = 0;
    }

    /* Update control word */

    dvc->outputs->ControlWord = dvc->axis.control;

    /* Update target position */

    dvc->outputs->TargetPos = dvc->axis.target;

    /* Select CSP mode */

    dvc->outputs->TargetMode = SERVO_CSP;

    /* Combined PDO: 0x60FF is signed milli-RPM only in CSP. */
    dvc->outputs->TargetVelocity = Servo_CspFeedforwardMrpm(&dvc->axis, &dvc->move);
    dvc->outputs->AccelerationMrpmS = Servo_CspAccelerationMrpmS(&dvc->axis, &dvc->move);
}

static uint8_t BeforeExchange(ServoDevice *dvc)
{
    uint8_t requested,cmd;
    dvc->prev_cw=dvc->host_sample.control;
    dvc->prev_step=dvc->axis.step;
    /* Serial requests run in the PDO loop, never in the UART ISR. */
    cmd=HostMonitor_Take(dvc->slot,LocalTime, dvc->motor_enable,
              dvc->reset_phase != RESET_IDLE || dvc->motor_fault_read || dvc->motor_fault_reset ||
              dvc->move.request);
    switch(cmd) {
    case SP_DISABLE:
        dvc->motor_enable = dvc->motor_fault_reset = dvc->motor_fault_read = 0;
        dvc->reset_phase = RESET_IDLE;
        dvc->move.request = 0;
        break;
    case SP_READ_FAULT: dvc->motor_fault_read = 1; break;
    case SP_RESET_FAULT: dvc->motor_fault_reset = 1; break;
    case SP_ENABLE: dvc->serial_move_seq = 0; dvc->motor_enable = 1; break;
    default: break;
    }

    if (dvc->reset_phase != RESET_IDLE)
        dvc->motor_enable = 0;
    requested = dvc->motor_enable == 1U;
    if (dvc->motor_enable != 1U)
    {
        dvc->outputs->ControlWord = 0;
        dvc->outputs->TargetVelocity = 0;
        dvc->outputs->AccelerationMrpmS = 0;
    }
    if (dvc->reset_phase == RESET_HIGH &&
        (uint32)(LocalTime - dvc->reset_started_ms) < 1000U)
        dvc->outputs->ControlWord = 0x0080U;

    dvc->requested=requested;
    return cmd;
}

/* Only action bytes cross the send boundary. HostMonitor_Poll cannot
 * replace the plan while TIM3 owns this cycle. Never defer a stop. */
static void TakeActions(uint8_t cmd[2])
{
    unsigned i;
    for(i=0;i<2;i++) cmd[i]=BeforeExchange(&axes[i]);
    if((cmd[0]==SP_SYNC_PLAN)!=(cmd[1]==SP_SYNC_PLAN) ||
       ((PairActive() || cmd[0]==SP_SYNC_PLAN) &&
        (axes[0].motor_enable!=1U || axes[1].motor_enable!=1U))) {
        StopBoth();
        cmd[0]=cmd[1]=0;
    }
}

static int MotionReady(const ServoDevice *d,const SpPlan *p)
{
    return d->motor_enable==1U && d->axis.step==SERVO_HOLD &&
           d->axis.control==15U && d->move.armed && !d->move.busy &&
           !d->move.request && d->axis.target==p->start &&
           (d->inputs->StatusWord & 0x006FU)==0x0027U &&
           d->inputs->CurrentMode==SERVO_CSP;
}

static void LatchPlan(ServoDevice *d,const SpPlan *p,uint16_t id)
{
    d->serial_move_seq=id;
    d->move_peak_error=0;
    d->move.max_velocity=p->limits[0]/1000.0f;
    d->move.acceleration=p->limits[1]/1000.0f;
    d->move.jerk=p->limits[2]/1000.0f;
    d->move.snap=p->limits[3]/1000.0f;
    d->move.value=p->value;
}

/* Called once after RX, before Servo_Update. No command survives a bad
 * exchange. Validate both legs before changing either motion request. */
static void ApplyMotion(const uint8_t cmd[2])
{
    unsigned i;
    SpPlan p[2];
    uint16_t id[2];
    if(wkc!=expectedWKC || expectedWKC<=0) return;
    if(cmd[0]==SP_SYNC_PLAN) {
        for(i=0;i<2;i++) {
            id[i]=HostMonitor_GetPlan(i,&p[i]);
            if(!MotionReady(&axes[i],&p[i])) { StopBoth(); return; }
        }
        if(p[0].kind!=p[1].kind || p[0].kind<1 || p[0].kind>3) {
            StopBoth(); return;
        }
        pair.direction=(uint8_t)(p[0].kind-1U);
        for(i=0;i<2;i++) LatchPlan(&axes[i],&p[i],id[i]);
        if(!Pair_Start(&pair,LocalTime) && pair.state!=PLAN_ERROR) StopBoth();
        return;
    }
    for(i=0;i<2;i++) {
        if(cmd[i]!=SP_PLAN) continue;
        id[i]=HostMonitor_GetPlan(i,&p[i]);
        if(MotionReady(&axes[i],&p[i])) {
            LatchPlan(&axes[i],&p[i],id[i]);
            axes[i].move.request=p[i].kind;
        }
    }
}

static void AfterExchange(ServoDevice *dvc)
{
    FaultService(dvc,dvc->slot+1U,wkc==expectedWKC,dvc->outputs->ControlWord);
    ecat_app(dvc,wkc==expectedWKC);
}

static void FinishExchange(ServoDevice *dvc,uint32_t *segments)
{
    uint32_t start=DWT->CYCCNT, mark;
    WriteNext(dvc);
    if ((dvc->prev_step!=SERVO_OFF || dvc->requested) && !dvc->motor_enable)
        RecordDisable(dvc,DisableCause(dvc,wkc,dvc->requested),dvc->prev_cw,dvc->prev_step,wkc);
    mark=DWT->CYCCNT;
    segments[SEG_AXIS]+=mark-start;
    HostSample_End(dvc,wkc);
    if (dvc->slot+1U==SERVO_AXIS_COUNT) HostMonitor_Commit();
    start=DWT->CYCCNT;
    segments[SEG_HOST]+=start-mark;
    Trace_End(dvc,wkc);
    segments[SEG_TRACE]+=DWT->CYCCNT-start;
}

static void RunPdoCycle(void)
{
    uint32_t begin = DWT->CYCCNT;
    uint32_t tx, rx_us, phase, rx_cycles, elapsed, mark, pairStart;
    uint32_t segments[SEG_COUNT], post;
    uint8_t cmd[SERVO_AXIS_COUNT];
    unsigned i;
    static int64 last_dc;
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    /* TIM3 counts microseconds. Count cycles crossing the next release
       even if the task itself took less than a whole period. */
    phase = TIM3->CNT;
    CycleTimeUpdate();
    TakeActions(cmd);
    mark=DWT->CYCCNT;
    segments[SEG_CMD]=mark-begin;
    /* Snapshot the final pair-wide interlock decision, not the earlier candidate. */
    for(i=0;i<SERVO_AXIS_COUNT;i++) {
        HostSample_Begin(&axes[i]);
        Trace_Begin(&axes[i]);
    }
    ec_send_processdata();
    /* Timestamp the DMA submission call, not the physical wire edge. */
    tx = DWT->CYCCNT;
    ec_pdo_outframe();
    wkc = ec_receive_processdata(PDO_RX_WAIT_US);
    rx_cycles = DWT->CYCCNT - tx;
    segments[SEG_PREP]=tx-mark;
    segments[SEG_WIRE]=rx_cycles;
    if ((tx-begin)/cycles_per_us > tx_prepare_peak_us)
        tx_prepare_peak_us = (tx-begin)/cycles_per_us;
    rx_us = rx_cycles / cycles_per_us;
    if (rx_us > rx_max_us) rx_max_us = rx_us;
    if (tx_seen) {
        tx_gap_us = (tx - last_tx_cycles) / cycles_per_us;
        if (tx_gap_us > tx_gap_max_us) tx_gap_max_us = tx_gap_us;
    }
    last_tx_cycles = tx;
    tx_seen = 1;
    if (wkc != expectedWKC)
        ++bad_wkc_count;

    if(wkc==expectedWKC) {
        if(last_dc) {
            dc_period_ns=ec_DCtime-last_dc;
            if(dc_period_ns<((int64)SYNC0TIME*900) || dc_period_ns>((int64)SYNC0TIME*1100))
                ++dc_bad_periods;
        }
        last_dc=ec_DCtime;
    } else last_dc=0;
    mark=DWT->CYCCNT;
    ApplyMotion(cmd);
    post=DWT->CYCCNT-mark;
    if(segments[SEG_CMD]>cmd_pre_peak_cycles) cmd_pre_peak_cycles=segments[SEG_CMD];
    if(post>cmd_post_peak_cycles) cmd_post_peak_cycles=post;
    segments[SEG_CMD]+=post;
    mark=DWT->CYCCNT;
    for(i=0;i<SERVO_AXIS_COUNT;i++) AfterExchange(&axes[i]);
    pairStart=DWT->CYCCNT;
    segments[SEG_AXIS]=pairStart-mark;
    if(PairActive()) {
        if(wkc!=expectedWKC || !axes[0].motor_enable || !axes[1].motor_enable)
            StopBoth();
        else Pair_Step(&pair,axes[0].inputs->CurrentPosition,axes[1].inputs->CurrentPosition,LocalTime);
    }
    segments[SEG_PAIR]=DWT->CYCCNT-pairStart;
    segments[SEG_HOST]=segments[SEG_TRACE]=0;
    for(i=0;i<SERVO_AXIS_COUNT;i++) FinishExchange(&axes[i],segments);
    ++print_count;
    Rt_Cycle(tx, rx_cycles, wkc, expectedWKC, (uint64_t)ec_DCtime, phase, planning_active);
    elapsed = DWT->CYCCNT - begin;
    Rt_Finish(elapsed);
    /* Residual includes Rt_Cycle plus loop and timestamp overhead. */
    segments[SEG_STATS]=elapsed;
    for(i=0;i<SEG_STATS;i++) segments[SEG_STATS]-=segments[i];
    Rt_Segments(segments,elapsed);
    pdo_us = elapsed / cycles_per_us;
    if (pdo_us > pdo_max_us) pdo_max_us = pdo_us;
    if (pdo_us >= SYNC0TIME) ++pdo_overruns;
    if (phase + pdo_us >= SYNC0TIME) ++pdo_late_count;
}

/* Host polling, manual SDO, reset and printf stay outside this window.
   While planning, the cyclic path holds position and checks feedback. */
static void PrepareBetweenCycles(ServoDevice *dvc)
{
    uint32_t begin, mask;
    int paired;
    if(dvc->move.plan_state!=PLAN_REQUESTED) return;
    mask = __get_PRIMASK();
    __disable_irq();
    paired=PairActive();
    if ((paired && (dvc->slot || pair.state!=PLAN_REQUESTED)) ||
        dvc->motor_enable != 1U || dvc->move.plan_state != PLAN_REQUESTED ||
        dvc->reset_phase != RESET_IDLE || dvc->motor_fault_read || dvc->motor_fault_reset) {
        __set_PRIMASK(mask);
        return;
    }
    if(!paired) dvc->move.plan_state=PLAN_CALCULATING;
    if(paired) pair.state=PLAN_CALCULATING;
    plan_pdos = 0;
    begin = DWT->CYCCNT;
    __DMB();
    planning_active = 1;
    __set_PRIMASK(mask);

    if(paired) Pair_Calculate(&pair);
    else Servo_PlanBuildClaimed(&dvc->move);

    mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    if(paired) Pair_Publish(&pair); else Servo_PlanPublish(&dvc->move);
    planning_active = 0;
    __set_PRIMASK(mask);
    plan_us = (DWT->CYCCNT - begin) / (SystemCoreClock / 1000000U);
    if (plan_us > plan_max_us) plan_max_us = plan_us;
}


/* Reserve the tail of each period for TIM3. The second check covers an
 * update arriving after the slot claim. The interrupt itself stays enabled. */
static void EndSlot(void)
{
    __DMB();
    foreground_slot=0;
    __DMB();
    if(pdoTimeFlag) NVIC_SetPendingIRQ(TIM3_IRQn);
}
static int BeginSlot(uint8_t kind,uint32_t guard)
{
    if(TIM3->CNT>=SYNC0TIME-guard) return 0;
    foreground_slot=kind;
    __DMB();
    if(pdoTimeFlag || TIM3->CNT>=SYNC0TIME-guard ||
       (TIM3->SR & TIM_SR_UIF)) {
        EndSlot();
        return 0;
    }
    return 1;
}

/* Seed both targets only from fresh feedback. No enables during startup. */
static void SeedTargets(ServoPDO *ports)
{
    unsigned i;
    for(i=0;i<SERVO_AXIS_COUNT;i++)
        ports[i].outputs->TargetPos=ports[i].inputs->CurrentPosition;
}

void simpletest(char *ifname)
{
    ServoPDO ports[SERVO_AXIS_COUNT];
    unsigned i;
    int safeop_count=0, op_retry=0;
    osal_timert timer;
    inOP=(boolean)0;
    printf("\r\n========== SOEM DUAL CSP ==========\r\n");
    if(!ec_init(ifname)) {printf("EtherCAT init failed\r\n"); return;}
    pair.queue=&pair_queue;
    expectedWKC=EC_ConfigureAxes(ports);
    if(!expectedWKC) goto error;
    for(i=0;i<SERVO_AXIS_COUNT;i++) {
        ServoDevice *d=&axes[i];
        d->slot=i;
        pair.axis[i]=&d->axis; pair.move[i]=&d->move;
        d->outputs=ports[i].outputs;
        d->inputs=ports[i].inputs;
        Servo_Init(&d->axis);
        d->move.max_velocity=0.75f;
        d->move.acceleration=3.0f;
        d->move.jerk=30.0f;
        d->move.snap=300.0f;
    }
    printf("Both SAFEOP, outputs disabled\r\n");
    safeop_count = 0;
    pdoTimeFlag = 0;

    osal_timer_start(&timer, 2000000U);

    while (safeop_count < (int)(400000U / SERVO_PERIOD_US))
    {
        if (!pdoTimeFlag) HostMonitor_Poll(LocalTime);
        if (osal_timer_is_expired(&timer))
        {
            printf("SAFEOP PDO timeout\r\n");
            goto error;
        }

        if (pdoTimeFlag == 0)
            continue;

        pdoTimeFlag = 0;

        ec_send_processdata();
        ec_pdo_outframe();

        wkc = ec_receive_processdata(EC_TIMEOUTRET);

        if (wkc == expectedWKC || wkc == ec_group[0].inputsWKC)
        {
            safeop_count++;
            SeedTargets(ports);
        }
    }

    printf("SAFEOP PDO replies = %d\r\n", safeop_count);

    /*--------------------------------------------------
      Step 11: Request OP state
    --------------------------------------------------*/

    printf("Request OP state\r\n");

    ec_slave[0].state=EC_STATE_OPERATIONAL;
    ec_writestate(0);
    op_retry = 0;
    pdoTimeFlag = 0;

    osal_timer_start(&timer, 5000000U);

    while (!osal_timer_is_expired(&timer))
    {
        if (!pdoTimeFlag) HostMonitor_Poll(LocalTime);
        if (pdoTimeFlag == 0)
            continue;

        pdoTimeFlag = 0;

        ec_send_processdata();
        ec_pdo_outframe();

        wkc = ec_receive_processdata(EC_TIMEOUTRET);

        if (wkc == expectedWKC)
        {
            SeedTargets(ports);
        }

        op_retry++;
        if(wkc!=expectedWKC) continue;
        /* Do not accept a stale aggregate state. Confirm each configured address. */
        for(i=0;i<SERVO_AXIS_COUNT;i++)
            if(ec_statecheck(i+1,EC_STATE_OPERATIONAL,EC_TIMEOUTRET)!=EC_STATE_OPERATIONAL ||
               ec_slave[i+1].state!=EC_STATE_OPERATIONAL)
                break;
        if(i==SERVO_AXIS_COUNT) {inOP=(boolean)1;break;}
    }
    if(!inOP) {printf("OP failed after %d attempts\r\n",op_retry);goto error;}
    printf("Both OP, motor enables OFF\r\n");
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    Rt_Init(SystemCoreClock,SERVO_PERIOD_US);
    print_count = 0;
    bad_wkc_count = 0;

    {
        uint32_t mask=__get_PRIMASK();
        __disable_irq();
        pdoTimeFlag = 0;
        __DMB();
        cyclic_irq = 1;
        __set_PRIMASK(mask);
    }
    for (;;) {
        static uint32_t serviced;
        uint32_t completed=cycles_done;
        if(completed!=serviced) {
            if (BeginSlot(SLOT_SDO, HOST_GUARD_US)) {
                /* Recheck generation under ownership. ServiceSdo enforces
                 * its stricter wire budget even when checking timeouts. */
                serviced=cycles_done;
                ServiceSdo();
                EndSlot();
            } else serviced=completed;
            for(i=0;i<SERVO_AXIS_COUNT;i++) PrepareBetweenCycles(&axes[i]);
        }
        if (BeginSlot(SLOT_HOST,HOST_GUARD_US)) {
            uint32_t start=DWT->CYCCNT, us;
            HostMonitor_Poll(LocalTime);
            us=(DWT->CYCCNT-start)/(SystemCoreClock/1000000U);
            if(us>host_peak_us) host_peak_us=us;
            EndSlot();
        }
        /* Only immutable samples here. Never hold a foreground slot across
         * CRC, encoding or USART3 DMA queueing of scope events. */
        /* One point per loop, multiple passes per ms. TIM3 can preempt
         * the entire calculation. Never wait for space or starve host I/O. */
        Pair_FillOne(&pair);
        HostMonitor_Drain();
        DrainLog();
        if(print_count>=1000000U/SYNC0TIME && BeginSlot(SLOT_REPORT,HOST_GUARD_US)) {
            SpStatus samples[SERVO_AXIS_COUNT];
            int wk=wkc,bad=bad_wkc_count;
            uint32_t peak=pdo_max_us,late=pdo_late_count,dc_bad=dc_bad_periods;
            int32_t delta=(int32_t)dc_period_ns;
            for(i=0;i<SERVO_AXIS_COUNT;i++) samples[i]=axes[i].host_sample;
            print_count=0;
            EndSlot();
            printf("WKC=%d/%d bad=%d peak_us=%lu late=%lu DCdt_ns=%ld DCbad=%lu\r\n",
                   wk,expectedWKC,bad,(unsigned long)peak,
                   (unsigned long)late,(long)delta,(unsigned long)dc_bad);
            for(i=0;i<SERVO_AXIS_COUNT;i++) {
                const SpStatus *v=&samples[i];
                printf("Ax%u valid=%u step=%u CW=%04X SW=%04X TP=%ld AP=%ld mode=%u err=%u/%u busy=%u done=%u\r\n",
                    i+1,(unsigned)!!(v->flags&SP_VALID),(unsigned)v->step,(unsigned)v->control,
                    (unsigned)v->status,(long)v->target,(long)v->actual,(unsigned)v->mode,
                    (unsigned)v->axis_error,(unsigned)v->move_error,
                    (unsigned)!!(v->flags&SP_MOVING),(unsigned)!!(v->flags&SP_DONE));
            }
            printf("PDO defer=%lu slot=%lu host_max_us=%lu prep_max_us=%lu log_drop=%u\r\n",
                   (unsigned long)pdo_deferred,(unsigned long)pdo_deferred_slot,
                   (unsigned long)host_peak_us,(unsigned long)tx_prepare_peak_us,log_dropped);
            printf("XY left=%lu min_in=%lu low=%lu faults=%lu fault_tick=%lu\r\n",
                   (unsigned long)pair_queue.available,(unsigned long)pair_queue.minimum,
                   (unsigned long)pair_queue.low_frames,(unsigned long)pair_queue.faults,
                   (unsigned long)pair_queue.fault_tick);
            printf("Scope q=%u/%u peak=%lu full=%lu drop=%lu cancel=%lu queued=%lu dma_err=%lu\r\n",
                   HostMonitor_Queued(),HOST_SCOPE_DEPTH,(unsigned long)host_scope_diag.peak,
                   (unsigned long)host_scope_diag.overflows,
                   (unsigned long)(host_scope_diag.overflow_frames+host_scope_diag.tx_drops),
                   (unsigned long)host_scope_diag.cancelled,
                   (unsigned long)host_scope_diag.submitted,(unsigned long)host_tx_errors);
        }
    }
error:
    inOP=(boolean)0;
    EC_ReportAndStop();
    printf("SOEM stopped\r\n");
}

int main(void)
{
    osal_timert startup;
	
	dorun = 0;
	/* 初始化LED */
	LED_GPIO_Config();
	
	/* 初始化按键 */
	Key_GPIO_Config();
	
	/* 初始化调试串口，一般为串口1 */
	Debug_USART_Config();
    HostMonitor_Init();
	
	/* 初始化系统滴答定时器 */	
	SysTick_Init();
	
	TIM3_Config(999,899);//10ms定时器

	/* Configure ethernet (GPIOs, clocks, MAC, DMA) */
  ETH_BSP_Config();	
  printf("LAN8720A BSP INIT AND COMFIGURE SUCCESS\n \r");
  ethernetif_init();
	osal_timer_start(&startup, 5000000U);
    while (!osal_timer_is_expired(&startup))
        HostMonitor_Poll(LocalTime);
	
  simpletest("eth0");
	
    /* Keep diagnostics available if EtherCAT startup fails. */
    for (;;) HostMonitor_Poll(LocalTime);

}

/**
  * @brief  通用定时器3中断初始化
  * @param  period : 自动重装值。
  * @param  prescaler : 时钟预分频数            1000          900
  * @retval 无                             100000        9
  * @note   定时器溢出时间计算方法:Tout=((period+1)*(prescaler+1))/Ft us.
  *          Ft=定时器工作频率,为SystemCoreClock/2=90,单位:Mhz
  */
static void TIM3_Config(uint16_t period,uint16_t prescaler)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);  ///使能TIM3时钟
	
	TIM_TimeBaseInitStructure.TIM_Prescaler=84 - 1;//prescaler;//9 - 1;  //定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_Period=SYNC0TIME - 1 ;//period;//100000 - 1;   //自动重装载值
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1; 
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseInitStructure);
	
	//NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
	
	NVIC_InitStructure.NVIC_IRQChannel=TIM3_IRQn; //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3; /* SysTick 0 must preempt SOEM. */
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
	
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
	TIM_ITConfig(TIM3,TIM_IT_Update,ENABLE); //允许定时器3更新中断
	TIM_Cmd(TIM3,ENABLE); //使能定时器3
	
	
}

/* A software re-pend drains a deferred release without advancing time twice. */
void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3,TIM_IT_Update)==SET) {
        uint32_t irq_entry=DWT->CYCCNT;
        TIM_ClearITPendingBit(TIM3,TIM_IT_Update);
        Rt_Irq(irq_entry,pdoTimeFlag!=0);
        app_time_base+=SYNC0TIME*1000ULL;
        LocalTime+=SYNC0TIME/1000U;
        pdoTimeFlag=1;
        if(cyclic_irq && foreground_slot) {
            ++pdo_deferred;
            pdo_deferred_slot=foreground_slot;
        }
    }
    if(!cyclic_irq || !pdoTimeFlag || foreground_slot) return;
    pdoTimeFlag=0;
    __DMB();
    RunPdoCycle();
    if(planning_active) {
        ++plan_pdos;
        ++plan_pdos_total;
    }
    __DMB();
    ++cycles_done;
}
