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
/* Only the planner can transfer SOEM ownership to TIM3. */
static volatile uint8_t plan_irq_owner;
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
char IOmap[1024];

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

typedef __packed struct
{
   uint16 ControlWord;
   int32 TargetPos;
	 int32 TargetVelocity;
   uint8 TargetMode;
	 uint8 relese;
   int32 AccelerationMrpmS; /* 0x2007:00 at byte 12 */
}PDO_Output;

typedef __packed struct 
{
   uint16 StatusWord;
   int32 CurrentPosition;
   int32 CurrentVelocity;
   uint8 CurrentMode;
	 uint8 relese;
}PDO_Input;

uint8 flag_time = 0;
PDO_Output *outputs1;
PDO_Input *inputs1;

////motor control 
//uint16 cur_status;
//uint8_t startup_step=0;
//int32 cur_pos = 0;
//uint16 csp_pos_delay;
//int cmdpos_raw;
/* Servo control object */
static ServoAxis axis1;
static ServoMove move1 = {0.75f, 3.0f, 30.0f, 300.0f};
/* RAM trace. Only the main PDO loop writes records. */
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

static TraceRow trace_buf[TRACE_N];
static volatile TraceRow trace_last;
static volatile unsigned trace_count, trace_wr;
static volatile uint8_t trace_frozen, trace_dump, trace_clear;
static unsigned trace_rd, trace_left, trace_div;

static void Trace_Begin(void)
{
    TraceRow *r;

    /* Clear only when idle. No RAM wipe or blocking UART transfer. */
    if (trace_clear)
    {
        trace_clear = 0;
        if (!move1.busy && !move1.request)
        {
            trace_frozen = 0;
            trace_count = trace_wr = 0;
            trace_left = trace_dump = 0;
        }
    }
    if (trace_frozen)
        return;

    r = &trace_buf[trace_wr];
    r->ms = LocalTime;
    r->tp = outputs1->TargetPos;
    r->plan_mrpm = outputs1->TargetVelocity; /* Actual CSP command sent this cycle. */
    r->cw = outputs1->ControlWord;
    r->step_before = (uint8_t)axis1.step;
    r->busy_before = move1.busy;
}

/* Call after ecat_app. One CSV row every three idle PDO cycles. */
static void Trace_End(int rx)
{
    TraceRow *r;
    int64_t d;

    if (!trace_frozen)
    {
        trace_dump = 0;
        r = &trace_buf[trace_wr];
        r->wkc_rx = rx;
        r->valid = (rx == expectedWKC);
        r->ap = r->valid ? inputs1->CurrentPosition : 0;
        r->vel = r->valid ? inputs1->CurrentVelocity : 0;
        r->sw = r->valid ? inputs1->StatusWord : 0;
        r->mode = r->valid ? inputs1->CurrentMode : 0;
        d = r->valid ? (int64_t)r->tp - r->ap : 0;
        r->diff = d > INT32_MAX ? INT32_MAX :
                  d < INT32_MIN ? INT32_MIN : (int32_t)d;
        r->goal = move1.goal;
        r->next_cw = outputs1->ControlWord;
        r->step_after = (uint8_t)axis1.step;
        r->busy_after = move1.busy;
        r->done = move1.done;
        r->axis_err = (uint8_t)axis1.error;
        r->move_err = move1.error;

        trace_wr = (trace_wr + 1U) % TRACE_N;
        if (trace_count < TRACE_N)
            ++trace_count;

        /* End of an accepted move: fault, cancellation or success. */
        if (r->busy_before && !r->busy_after)
        {
            trace_last = *r;
            trace_frozen = 1;
        }
        return;
    }

    if (plan_irq_owner || move1.busy || move1.request)
        return;
    if (trace_dump)
    {
        trace_dump = 0;
        trace_left = trace_count;
        trace_rd = (trace_wr + TRACE_N - trace_count) % TRACE_N;
        trace_div = 0;
        printf("TR,ms,tp,ap,diff,vel,goal,wkc,valid,sw,cw,nextCW,mode,step0,step1,busy0,busy1,done,axisErr,moveErr,plan_mrpm\r\n");
        return;
    }
    if (!trace_left || ++trace_div < 3U)
        return;
    trace_div = 0;
    r = &trace_buf[trace_rd];
    printf("TR,%lu,%ld,%ld,%ld,%ld,%ld,%d,%u,%04X,%04X,%04X,%u,%u,%u,%u,%u,%u,%u,%u,%ld\r\n",
           (unsigned long)r->ms, (long)r->tp, (long)r->ap,
           (long)r->diff, (long)r->vel, (long)r->goal,
           r->wkc_rx, (unsigned)r->valid, (unsigned)r->sw,
           (unsigned)r->cw, (unsigned)r->next_cw, (unsigned)r->mode,
           (unsigned)r->step_before, (unsigned)r->step_after,
           (unsigned)r->busy_before, (unsigned)r->busy_after,
           (unsigned)r->done, (unsigned)r->axis_err, (unsigned)r->move_err,
           (long)r->plan_mrpm);
    trace_rd = (trace_rd + 1U) % TRACE_N;
    --trace_left;
}

/* Motor enable request */
volatile uint8 motor_enable = 0;
/* Manual fault read request */
volatile uint8 motor_fault_read = 0;

/* Manual fault reset request */
volatile uint8 motor_fault_reset = 0;

/* Last drive fault code: 0x603F */
volatile uint16 last_fault_code = 0;

/* Fault code read successfully */
volatile uint8 fault_code_valid = 0;



/* Independent of Trace_End: scope continues after the RAM trace freezes. */
static SpStatus host_sample;
static uint16_t serial_move_seq;
static uint32_t last_pdo_ms;
volatile uint32_t pdo_max_gap_ms, pdo_skipped, move_peak_error;

static void HostSample_Begin(void)
{
    uint32_t now = LocalTime;
    uint32_t gap = now - last_pdo_ms;
    if (last_pdo_ms) {
        if (gap > pdo_max_gap_ms) pdo_max_gap_ms = gap;
        if (gap > SERVO_PERIOD_US / 1000U)
            pdo_skipped += gap / (SERVO_PERIOD_US / 1000U) - 1U;
    }
    last_pdo_ms = now;
    host_sample.time_ms = now;
    host_sample.target = outputs1->TargetPos;
    host_sample.target_mrpm = outputs1->TargetVelocity; /* CSP milli-RPM */
    host_sample.control = outputs1->ControlWord;
}

static int32_t HostSaturate(int64_t value)
{
    return value > INT32_MAX ? INT32_MAX :
           value < INT32_MIN ? INT32_MIN : (int32_t)value;
}

static void HostSample_End(int rx)
{
    SpStatus *s = &host_sample;
    int valid = (rx == expectedWKC && expectedWKC > 0);
    s->wkc = rx;
    s->expected_wkc = (uint16_t)expectedWKC;
    s->actual = valid ? inputs1->CurrentPosition : 0;
    s->error_counts = valid ? HostSaturate((int64_t)s->target - s->actual) : 0;
    if (valid && serial_move_seq) {
        uint32_t e = (uint32_t)(s->error_counts < 0 ? -(int64_t)s->error_counts : s->error_counts);
        if (e > move_peak_error) move_peak_error = e;
    }
    s->actual_mrpm = valid ? HostSaturate((int64_t)inputs1->CurrentVelocity * 1000) : 0;
    s->status = valid ? inputs1->StatusWord : 0;
    s->mode = valid ? inputs1->CurrentMode : 0;
    s->goal = move1.goal;
    s->step = (uint8_t)axis1.step;
    s->axis_error = (uint8_t)axis1.error;
    s->move_error = move1.error;
    s->limit_flags = (uint8_t)move1.limit_flags;
    s->fault_code = fault_code_valid ? last_fault_code : 0;
    s->flags = valid ? SP_VALID : 0;
    if ((s->status & 0x006FU) == 0x0027U) s->flags |= SP_ENABLED;
    if (move1.armed) s->flags |= SP_ARMED;
    if (move1.busy) s->flags |= SP_MOVING;
    if (move1.done) s->flags |= SP_DONE;
    if (fault_code_valid) s->flags |= SP_FAULT_CODE_VALID;
    s->move_seq = serial_move_seq;
    HostMonitor_Publish(s);
}

/* Keil Watch: latch one snapshot per falling edge. RAM only.
 * No printing, SDO or serial traffic in the control path. */
typedef struct {
    ServoDisableReason reason;
    uint32_t count, time_ms, last_beat_ms, beat_age_ms, max_gap_ms, beats;
    uint16_t lease_id, prev_cw, prev_sw, sent_cw, rx_sw;
    int32_t rx_wkc, expected_wkc, target, actual, error_counts;
    uint8_t prev_step, axis_error, move_error, rx_valid;
} DisableSnapshot;

volatile DisableSnapshot disable_diag;

static ServoDisableReason DisableCause(int rx, uint8_t requested)
{
    if (host_diag.reason != DISABLE_NONE) return host_diag.reason;
    if (!requested) return DISABLE_LOCAL;
    if (rx != expectedWKC) return DISABLE_PDO_INVALID;
    switch (axis1.error) {
    case SERVO_BAD_WKC:     return DISABLE_PDO_INVALID;
    case SERVO_DRIVE_FAULT: return DISABLE_DRIVE_FAULT;
    case SERVO_WRONG_MODE:  return DISABLE_WRONG_MODE;
    case SERVO_TIMEOUT:     return DISABLE_ENABLE_TIMEOUT;
    case SERVO_BAD_STATE:   return DISABLE_BAD_STATE;
    default: break;
    }
    if (move1.error == 3) return DISABLE_FOLLOW_ERROR;
    if (move1.error == 4) return DISABLE_MOVE_TIMEOUT;
    return DISABLE_LOCAL;
}

static void RecordDisable(ServoDisableReason cause, uint16_t prev_cw,
                          uint8_t prev_step, int rx)
{
    volatile DisableSnapshot *d = &disable_diag;
    d->time_ms = host_sample.time_ms;
    d->reason = cause;
    d->lease_id = host_diag.lease_id;
    d->beats = host_diag.beats;
    d->last_beat_ms = host_diag.last_beat_ms;
    d->beat_age_ms = d->beats ? d->time_ms - d->last_beat_ms : 0;
    d->max_gap_ms = host_diag.max_gap_ms;
    d->prev_step = prev_step;
    d->prev_cw = prev_cw;
    d->prev_sw = host_sample.status;
    d->sent_cw = host_sample.control;
    d->rx_wkc = rx;
    d->expected_wkc = expectedWKC;
    d->rx_valid = rx == expectedWKC && expectedWKC > 0;
    d->rx_sw = d->rx_valid ? inputs1->StatusWord : 0;
    d->target = host_sample.target;
    d->actual = d->rx_valid ? inputs1->CurrentPosition : 0;
    d->error_counts = d->rx_valid ? HostSaturate((int64_t)d->target - d->actual) : 0;
    d->axis_error = axis1.error;
    d->move_error = move1.error;
    ++d->count;
}

/* Fault reset state machine */
typedef enum
{
    RESET_IDLE,
    RESET_LOW,
    RESET_HIGH,
    RESET_VERIFY

} ResetPhase;

static ResetPhase reset_phase = RESET_IDLE;

static uint32 reset_started_ms;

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
                     (uint8)idx, ec_slave[1].configadr, reg, size, data);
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

/* Foreground only, after RunPdoCycle and periodic logging. The planning
 * ISR never enters this function. The next TIM3 release always wins. */
static void ServiceSdo(void)
{
    SdoMailbox box;
    uint32_t start, us, now;
    int budget, permit;
    if (!Sdo_Busy()) return;
    start = DWT->CYCCNT;
    now = LocalTime;
    box.wo = ec_slave[1].mbx_wo;
    box.ro = ec_slave[1].mbx_ro;
    box.wl = ec_slave[1].mbx_l;
    box.rl = ec_slave[1].mbx_rl;
    box.counter = &ec_slave[1].mbx_cnt;
    budget = !pdoTimeFlag && TIM3->CNT < SYNC0TIME - SDO_RESERVE_US - 30U &&
             !(DMATxDescToSet->Status & ETH_DMATxDesc_OWN);
    permit = !move1.busy && !move1.request && reset_phase == RESET_IDLE &&
             !motor_fault_reset && !motor_fault_read &&
             (sdo_job.req.source == SDO_SERIAL ? HostMonitor_SdoWriteAllowed() :
              (!motor_enable && axis1.step == SERVO_OFF));
    Sdo_Step(now, wkc == expectedWKC && expectedWKC > 0, permit,
             budget, &box, SdoDatagram);
    if (sdo_job.state == SDO_DONE) {
        if (sdo_job.req.source == SDO_SERIAL)
            HostMonitor_SdoFinish();
        else if (sdo_job.req.source == SDO_FAULT && sdo_job.result == SDO_OK &&
                 wkc == expectedWKC && (inputs1->StatusWord & 0x4fU) == 8U) {
            last_fault_code = (uint16)sdo_job.bits;
            fault_code_valid = 1;
        }
        if (sdo_job.req.source != SDO_LOCAL) Sdo_Release();
    }
    us = (DWT->CYCCNT - start) / (SystemCoreClock / 1000000U);
    if (us > sdo_stats.peak_us) sdo_stats.peak_us = us;
    if (budget && (LocalTime != now || pdoTimeFlag)) ++sdo_stats.late;
}

static void ReadDriveFault(uint16 slave)
{
    const SdoRequest r = {0x603F, 0, 2, 0, SDO_FAULT, 0};
    fault_code_valid = 0;
    if (slave == 1) (void)Sdo_Start(&r, LocalTime);
}
/**
 * @brief Process manual fault read and reset requests.
 *
 * @param slave   EtherCAT slave index.
 * @param valid   PDO communication valid.
 * @param sent_cw Control word sent in current cycle.
 */
static void FaultService(uint16 slave,
                         int valid,
                         uint16 sent_cw)
{
    uint8 read_req = motor_fault_read;

    uint8 reset_req = motor_fault_reset;

    uint16 sw;
    uint16 state;

    int fault;

    /* Leave manual requests pending while TIM3 owns the bus. */
    if (!plan_irq_owner)
    {
        motor_fault_read = 0;
        motor_fault_reset = 0;
    }

    /* Check PDO communication */

    if (!valid)
    {
        reset_phase = RESET_IDLE;

        fault_code_valid = 0;

        motor_enable = 0;

        return;
    }

    /* Read CiA402 status */

    sw = inputs1->StatusWord;

    state = sw & 0x006FU;

    fault = ((sw & 0x004FU) == 0x0008U);

    if (!fault)
        fault_code_valid = 0;

    /* SDO and reset logging are foreground-only. */
    if (plan_irq_owner)
        return;

    /*---------------------------------------
      Waiting for manual request
    ---------------------------------------*/

    if (reset_phase == RESET_IDLE)
    {
        if (!read_req && !reset_req)
            return;

        /* Only allow service while disabled
           and in the Fault state */

        if (!fault ||
            motor_enable ||
            sent_cw != 0 ||
            (read_req && reset_req))
        {
            printf("Request rejected: need Fault, "
                   "CW=0, enable=0, one request\r\n");

            return;
        }

        /* Read fault code */

        if (read_req)
        {
            ReadDriveFault(slave);

            return;
        }

        /* Start manual fault reset */

        reset_started_ms = LocalTime;

        reset_phase = RESET_LOW;

        printf("Reset requested\r\n");

        return;
    }

    /* Keep motor disabled during reset */

    motor_enable = 0;

    /* Reset timeout: 1000 ms */

    if ((uint32)(LocalTime - reset_started_ms)
        >= 1000U)
    {
        reset_phase = RESET_IDLE;

        printf("Reset timeout SW=%04X\r\n",
               (unsigned)sw);

        return;
    }

    /*---------------------------------------
      Reset state machine
    ---------------------------------------*/

    if (reset_phase == RESET_LOW)
    {
        if (!fault || sent_cw != 0)
        {
            reset_phase = RESET_IDLE;

            printf("Reset cancelled SW=%04X\r\n",
                   (unsigned)sw);

            return;
        }

        reset_phase = RESET_HIGH;
    }

    else if (reset_phase == RESET_HIGH)
    {
        /* Clear bit 7 in the next PDO cycle */

        reset_phase = RESET_VERIFY;
    }

    else if (sent_cw == 0 &&
             (state == 0x21U ||
              state == 0x20U ||
              (sw & 0x004FU) == 0x40U))
    {
        /* Reset successful */

        reset_phase = RESET_IDLE;

        if (axis1.error == SERVO_DRIVE_FAULT)
            axis1.error = SERVO_OK;

        printf("Reset OK SW=%04X, enable=0\r\n",
               (unsigned)sw);
    }
}


/* CSP + CSV combined PDO module */
#define SERVO_COMBINED_MODULE_ID    0x00119800UL

/**
 * @brief  Select and verify the combined CSP/CSV PDO module.
 * @param  slave: SOEM slave index, starting from 1.
 * @return 1: Success.
 *         0: Failed.
 */
int Servosetup(uint16 slave)
{
    int retval;
    int size;

    uint32 module_id;
    uint16 rxpdo;
    uint16 txpdo;
    static const uint32 expected_rx[] = {
        0x60400010U, 0x607A0020U, 0x60FF0020U, 0x60600008U, 0x00000008U, 0x20070020U
    };
    uint8 sub, count = 0;
    uint32 entry;

    printf("Servo setup start, slave = %u\r\n", (unsigned)slave);

    /* Step 1: Select CSP + CSV combined PDO module */
    module_id = htoel(SERVO_COMBINED_MODULE_ID);

    retval = ec_SDOwrite(slave,
                         0xF030,
                         0x01,
                         FALSE,
                         sizeof(module_id),
                         &module_id,
                         EC_TIMEOUTRXM);

    if (retval <= 0)
    {
        printf("Write 0xF030:01 failed\r\n");
        return 0;
    }

    /* Step 2: Read back the configured module ID */
    module_id = 0;
    size = sizeof(module_id);

    retval = ec_SDOread(slave,
                        0xF030,
                        0x01,
                        FALSE,
                        &size,
                        &module_id,
                        EC_TIMEOUTRXM);

    if (retval <= 0 || size != sizeof(module_id))
    {
        printf("Read 0xF030:01 failed\r\n");
        return 0;
    }

    module_id = etohl(module_id);

    printf("Module ID = 0x%08lX\r\n",
           (unsigned long)module_id);

    if (module_id != SERVO_COMBINED_MODULE_ID)
    {
        printf("Module ID mismatch\r\n");
        return 0;
    }

    /* Step 3: Verify RxPDO assignment */
    rxpdo = 0;
    size = sizeof(rxpdo);

    retval = ec_SDOread(slave,
                        0x1C12,
                        0x01,
                        FALSE,
                        &size,
                        &rxpdo,
                        EC_TIMEOUTRXM);

    if (retval <= 0 || size != sizeof(rxpdo))
    {
        printf("Read 0x1C12:01 failed\r\n");
        return 0;
    }

    rxpdo = etohs(rxpdo);

    printf("RxPDO = 0x%04X\r\n", (unsigned)rxpdo);

    if (rxpdo != 0x1600)
    {
        printf("RxPDO mapping error\r\n");
        return 0;
    }

    /* PREOP only: reject legacy or reordered mappings before any cyclic output. */
    size = sizeof(count);
    if (ec_SDOread(slave, 0x1600, 0, (boolean)0, &size, &count, EC_TIMEOUTRXM) <= 0 ||
        size != sizeof(count) || count != sizeof(expected_rx)/sizeof(expected_rx[0]))
    {
        printf("Expected six RxPDO entries including 0x2007:00\r\n");
        return 0;
    }
    for (sub = 1; sub <= count; ++sub)
    {
        size = sizeof(entry);
        if (ec_SDOread(slave, 0x1600, sub, (boolean)0, &size, &entry, EC_TIMEOUTRXM) <= 0 ||
            size != sizeof(entry) || etohl(entry) != expected_rx[sub-1])
        {
            printf("RxPDO mismatch at 0x1600:%u\r\n", (unsigned)sub);
            return 0;
        }
    }

    /* Step 4: Verify TxPDO assignment */
    txpdo = 0;
    size = sizeof(txpdo);

    retval = ec_SDOread(slave,
                        0x1C13,
                        0x01,
                        FALSE,
                        &size,
                        &txpdo,
                        EC_TIMEOUTRXM);

    if (retval <= 0 || size != sizeof(txpdo))
    {
        printf("Read 0x1C13:01 failed\r\n");
        return 0;
    }

    txpdo = etohs(txpdo);

    printf("TxPDO = 0x%04X\r\n", (unsigned)txpdo);

    if (txpdo != 0x1A00)
    {
        printf("TxPDO mapping error\r\n");
        return 0;
    }

    printf("Servo PDO configuration successful\r\n");

    return 1;
}

/**
 * @brief Update servo commands for next PDO cycle.
 *
 * @param valid: PDO communication status.
 *               1 = Valid
 *               0 = Invalid
 */
static void ecat_app(int valid)
{
    /* Update CiA402 state machine */

    if (!Servo_Update(&axis1,
                      motor_enable == 1U,
                      valid,
                      valid ? inputs1->StatusWord : 0U,
                      valid ? inputs1->CurrentMode : 0U,
                      valid ? inputs1->CurrentPosition : 0,
                      LocalTime))
    {
        motor_enable = 0;
    }

    /* Update position command */

    Servo_MoveUpdate(&axis1,
                     &move1,
                     valid ? inputs1->CurrentPosition : 0,
                     LocalTime);

    /* Check motion error */

    if (axis1.step == SERVO_OFF)
    {
        motor_enable = 0;
    }

    /* Update control word */

    outputs1->ControlWord = axis1.control;

    /* Update target position */

    outputs1->TargetPos = axis1.target;

    /* Select CSP mode */

    outputs1->TargetMode = SERVO_CSP;

    /* Combined PDO: 0x60FF is signed milli-RPM only in CSP. */
    outputs1->TargetVelocity = Servo_CspFeedforwardMrpm(&axis1, &move1);
    outputs1->AccelerationMrpmS = Servo_CspAccelerationMrpmS(&axis1, &move1);
}
//simpletest()
//    │
//    ├── ec_init()
//    │   初始化网卡
//    │
//    ├── ec_config_init(FALSE)
//    │   扫描从站
//    │
//    ├── ec_statecheck()
//    │   确认进入 PREOP
//    │
//    ├── Servosetup(1)
//    │   选择 CSP + CSV 组合映射
//    │
//    ├── ec_configdc()
//    │   配置分布式时钟
//    │
//    ├── ec_dcsync0()
//    │   配置 SYNC0 周期为 8ms
//    │
//    ├── ec_config_map()
//    │   建立 PDO 内存映射
//    │
//    ├── 检查 PDO 长度
//    │   输出16字节，输入12字节
//    │
//    ├── ec_statecheck()
//    │   确认进入 SAFEOP
//    │
//    ├── 周期发送零控制字
//    │
//    ├── ec_writestate()
//    │   请求进入 OP
//    │
//    └── 每8ms交换一次PDO
//        每秒打印一次反馈信息
   
/* OP only, one slave. Never called concurrently from main and TIM3. */
static void RunPdoCycle(void)
{
    uint32_t begin = DWT->CYCCNT;
    uint32_t tx, rx_us, phase;
    const uint16_t prev_cw = host_sample.control;
    const uint8_t prev_step = axis1.step;
    uint8_t requested;
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    /* TIM3 counts microseconds. Count cycles crossing the next release
       even if the task itself took less than a whole period. */
    phase = TIM3->CNT;
    /* Serial requests run in the PDO loop, never in the UART ISR. */
    switch (HostMonitor_Take(LocalTime, motor_enable,
              reset_phase != RESET_IDLE || motor_fault_read || motor_fault_reset ||
              move1.request)) {
    case SP_PLAN: {
        SpPlan p;
        uint16_t id = HostMonitor_GetPlan(&p);
        if (axis1.step == SERVO_HOLD && move1.armed && !move1.busy &&
            axis1.target == p.start && !move1.request) {
            serial_move_seq = id;
            move_peak_error = 0;
            move1.max_velocity = p.limits[0] / 1000.0f;
            move1.acceleration = p.limits[1] / 1000.0f;
            move1.jerk = p.limits[2] / 1000.0f;
            move1.snap = p.limits[3] / 1000.0f;
            move1.value = p.value;
            move1.request = p.kind;
        }
        break;
    }
    case SP_DISABLE:
        motor_enable = motor_fault_reset = motor_fault_read = 0;
        reset_phase = RESET_IDLE;
        move1.request = 0;
        break;
    case SP_READ_FAULT: motor_fault_read = 1; break;
    case SP_RESET_FAULT: motor_fault_reset = 1; break;
    case SP_ENABLE: serial_move_seq = 0; motor_enable = 1; break;
    default: break;
    }

    if (reset_phase != RESET_IDLE)
        motor_enable = 0;
    requested = motor_enable == 1U;
    if (motor_enable != 1U)
    {
        outputs1->ControlWord = 0;
        outputs1->TargetVelocity = 0;
        outputs1->AccelerationMrpmS = 0;
    }
    if (reset_phase == RESET_HIGH &&
        (uint32)(LocalTime - reset_started_ms) < 1000U)
        outputs1->ControlWord = 0x0080U;

    HostSample_Begin();
    Trace_Begin();
    ec_send_processdata();
    /* Timestamp the DMA submission call, not the physical wire edge. */
    tx = DWT->CYCCNT;
    ec_pdo_outframe();
    wkc = ec_receive_processdata(PDO_RX_WAIT_US);
    rx_us = (DWT->CYCCNT - tx) / cycles_per_us;
    if (rx_us > rx_max_us) rx_max_us = rx_us;
    if (tx_seen) {
        tx_gap_us = (tx - last_tx_cycles) / cycles_per_us;
        if (tx_gap_us > tx_gap_max_us) tx_gap_max_us = tx_gap_us;
    }
    last_tx_cycles = tx;
    tx_seen = 1;
    if (wkc != expectedWKC)
        ++bad_wkc_count;

    FaultService(1, wkc == expectedWKC, outputs1->ControlWord);
    ecat_app(wkc == expectedWKC);
    /* Capture before HostSample_End replaces the previous status word. */
    if ((prev_step != SERVO_OFF || requested) && !motor_enable)
        RecordDisable(DisableCause(wkc, requested), prev_cw, prev_step, wkc);
    HostSample_End(wkc);
    Trace_End(wkc);
    ++print_count;
    pdo_us = (DWT->CYCCNT - begin) / cycles_per_us;
    if (pdo_us > pdo_max_us) pdo_max_us = pdo_us;
    if (pdo_us >= SYNC0TIME) ++pdo_overruns;
    if (phase + pdo_us >= SYNC0TIME) ++pdo_late_count;
}

/* Host polling, manual SDO, reset and printf stay outside this window.
   While planning, the cyclic path holds position and checks feedback. */
static void PrepareBetweenCycles(void)
{
    uint32_t begin, mask;
    if (motor_enable != 1U || move1.plan_state != PLAN_REQUESTED ||
        reset_phase != RESET_IDLE || motor_fault_read || motor_fault_reset)
        return;

    mask = __get_PRIMASK();
    __disable_irq();
    if (pdoTimeFlag) {
        __set_PRIMASK(mask);
        return;
    }
    plan_pdos = 0;
    begin = DWT->CYCCNT;
    __DMB();
    plan_irq_owner = 1;
    __set_PRIMASK(mask);

    Servo_PlanCalculate(&move1);

    plan_irq_owner = 0;
    __DMB();
    Servo_PlanPublish(&move1);
    plan_us = (DWT->CYCCNT - begin) / (SystemCoreClock / 1000000U);
    if (plan_us > plan_max_us) plan_max_us = plan_us;
}

/**
 * @brief  Initialize SOEM and test cyclic CSP PDO communication.
 * @param  ifname: Ethernet interface name.
 * @return None.
 */
void simpletest(char *ifname)
{
    int map_size;
    int slave_count;
    int op_retry;
    int safeop_count;
    uint16 slave = 1;
    osal_timert timer;

    dorun = 0;
    inOP = FALSE;
    needlf = FALSE;

    outputs1 = NULL;
    inputs1 = NULL;

    printf("\r\n========== SOEM CSP TEST ==========\r\n");

    /*--------------------------------------------------
      Step 1: Initialize Ethernet interface
    --------------------------------------------------*/

    if (!ec_init(ifname))
    {
        printf("EtherCAT initialization failed\r\n");
        return;
    }

    printf("EtherCAT initialization successful\r\n");

    /*--------------------------------------------------
      Step 2: Scan and initialize EtherCAT slaves
    --------------------------------------------------*/

    slave_count = ec_config_init(FALSE);

    printf("Detected slaves: %d\r\n", slave_count);

    if (slave_count != 1)
    {
        printf("This test requires exactly one slave\r\n");
        goto error;
    }

    printf("Slave name: %s\r\n", ec_slave[slave].name);
    printf("Vendor ID : 0x%08lX\r\n",(unsigned long)ec_slave[slave].eep_man);
    printf("Product ID: 0x%08lX\r\n",(unsigned long)ec_slave[slave].eep_id);

    /*--------------------------------------------------
      Step 3: Check PREOP state
    --------------------------------------------------*/

    ec_statecheck(slave, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);

    if (ec_slave[slave].state != EC_STATE_PRE_OP)
    {
        printf("PREOP failed\r\n");
        goto error;
    }

    printf("PREOP successful\r\n");

    /*--------------------------------------------------
      Step 4: Select combined CSP/CSV PDO module
    --------------------------------------------------*/

    if (Servosetup(slave) == 0)
    {
        printf("Servo setup failed\r\n");
        goto error;
    }

    /*--------------------------------------------------
      Step 5: Configure Distributed Clocks
    --------------------------------------------------*/

    if (!ec_configdc() || !ec_slave[slave].hasdc)
    {
        printf("DC configuration failed\r\n");
        goto error;
    }

    printf("DC configuration successful\r\n");
    /* Local SOEM wrapper takes microseconds, shift is in ns. */

    ec_dcsync0(slave,TRUE,SYNC0TIME,250000U);
    printf("SYNC0 period = %lu us\r\n",(unsigned long)SYNC0TIME);

    /*--------------------------------------------------
      Step 6: Configure PDO memory mapping
    --------------------------------------------------*/

    map_size = ec_config_map(IOmap);
    printf("IOmap size = %d bytes\r\n", map_size);
    printf("Output size = %lu bytes\r\n",(unsigned long)ec_slave[slave].Obytes);
    printf("Input size = %lu bytes\r\n",(unsigned long)ec_slave[slave].Ibytes);

    /* Verify PDO structure and mapping size */

    if (sizeof(PDO_Output) != 16 ||
        sizeof(PDO_Input) != 12 ||
        map_size != 28 ||
        ec_slave[slave].Obytes != sizeof(PDO_Output) ||
        ec_slave[slave].Ibytes != sizeof(PDO_Input) ||
        ec_slave[slave].outputs == NULL ||
        ec_slave[slave].inputs == NULL)
    {
        printf("PDO mapping size error\r\n");
        goto error;
    }

    /* Configure STM32 PDO transmit queue */

    ec_set_pdo_queue(map_size, 3);

    /* Bind PDO memory to application structures */

    outputs1 = (PDO_Output *)ec_slave[slave].outputs;
    inputs1  = (PDO_Input *)ec_slave[slave].inputs;

    /*--------------------------------------------------
      Step 7: Calculate expected working counter
    --------------------------------------------------*/

    expectedWKC = ec_group[0].outputsWKC * 2 + ec_group[0].inputsWKC;
    printf("Expected WKC = %d\r\n", expectedWKC);

    if (expectedWKC != 3)
    {
        printf("Unexpected working counter\r\n");
        goto error;
    }

    /*--------------------------------------------------
      Step 8: Check SAFEOP state
    --------------------------------------------------*/

    ec_statecheck(slave,EC_STATE_SAFE_OP,EC_TIMEOUTSTATE * 4);
    if (ec_slave[slave].state != EC_STATE_SAFE_OP)
    {
        printf("SAFEOP failed\r\n");
        goto error;
    }

    printf("SAFEOP successful\r\n");

    /*--------------------------------------------------
      Step 9: Initialize CSP output data
    --------------------------------------------------*/

    outputs1->ControlWord    = 0x0000;
    outputs1->TargetPos      = 0;
    outputs1->TargetVelocity = 0;
    outputs1->AccelerationMrpmS = 0;
    outputs1->TargetMode     = 8;
    outputs1->relese         = 0;

    /*--------------------------------------------------
      Step 10: Exchange PDO in SAFEOP
    --------------------------------------------------*/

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

        if (wkc > 0)
        {
            safeop_count++;
            outputs1->TargetPos = inputs1->CurrentPosition;
        }
    }

    printf("SAFEOP PDO replies = %d\r\n", safeop_count);

    /*--------------------------------------------------
      Step 11: Request OP state
    --------------------------------------------------*/

    printf("Request OP state\r\n");

    ec_slave[slave].state = EC_STATE_OPERATIONAL;

    ec_writestate(slave);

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

        if (wkc > 0)
        {
            outputs1->TargetPos = inputs1->CurrentPosition;
        }

        op_retry++;
        ec_statecheck(slave,EC_STATE_OPERATIONAL,1000);

        if ((ec_slave[slave].state == EC_STATE_OPERATIONAL) && (wkc == expectedWKC))
        {
            inOP = TRUE;
            break;
        }

        if (ec_slave[slave].state & EC_STATE_ERROR)
        {
            break;
        }
    }

    if (!inOP)
    {
        printf("OP failed, retries = %d\r\n", op_retry);
        goto error;
    }

    printf("OP successful\r\n");
    printf("========== PDO RUNNING ==========\r\n");


/*--------------------------------------------------
  Step 12: Cyclic PDO communication
--------------------------------------------------*/

    /* Initialize servo control */

    Servo_Init(&axis1);

		/* Initialize fault service */

		reset_phase = RESET_IDLE;

		motor_fault_read = 0;

		motor_fault_reset = 0;

		fault_code_valid = 0;

		motor_enable = 0;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    print_count = 0;
    bad_wkc_count = 0;

    pdoTimeFlag = 0;

    while (1)
    {
        /* Wait for TIM3 cycle */

        if (pdoTimeFlag == 0)
        {
            HostMonitor_Poll(LocalTime);
            PrepareBetweenCycles();
            continue;
        }

        pdoTimeFlag = 0;

        RunPdoCycle();
        /* Print feedback once per second */

        if (print_count >= (1000000U / SYNC0TIME))
        {
            print_count = 0;

            if (wkc == expectedWKC)
            {
                printf("WKC=%d/%d "
                       "Step=%u "
                       "NextCW=%04X "
                       "SW=%04X "
                       "TP=%ld "
                       "AP=%ld "
                       "Vel=%ld "
                       "Mode=%u "
                       "Err=%u "
                       "Bad=%d Goal=%ld Busy=%u Done=%u MoveErr=%u Lim=0x%02X PeakStep=%lu TimeoutMs=%lu GapMs=%lu Skipped=%lu PeakErr=%lu PlanUs=%lu PlanPDO=%lu PdoMaxUs=%lu Over=%lu TxGapMaxUs=%lu RxMaxUs=%lu Late=%lu\r\n",

                       wkc,
                       expectedWKC,

                       (unsigned)axis1.step,

                      (unsigned)((reset_phase == RESET_HIGH)? 0x0080U : axis1.control),

                       (unsigned)inputs1->StatusWord,

                       (long)axis1.target,

                       (long)inputs1->CurrentPosition,

                       (long)inputs1->CurrentVelocity,

                       (unsigned)inputs1->CurrentMode,

                       (unsigned)axis1.error,

                      bad_wkc_count,

											(long)move1.goal,

											(unsigned)move1.busy,

											(unsigned)move1.done,

											(unsigned)move1.error,
                       (unsigned)move1.limit_flags,
                       (unsigned long)(move1.peak_step_counts + 0.5f),
                       (unsigned long)move1.timeout_ms,
                       (unsigned long)pdo_max_gap_ms,
                       (unsigned long)pdo_skipped,
                       (unsigned long)move_peak_error,
                       (unsigned long)plan_us, (unsigned long)plan_pdos,
                       (unsigned long)pdo_max_us, (unsigned long)pdo_overruns,
                       (unsigned long)tx_gap_max_us, (unsigned long)rx_max_us,
                       (unsigned long)pdo_late_count);
            }
            else
            {
                printf("WKC=%d/%d Err=%u Bad=%d\r\n",
                       wkc,
                       expectedWKC,
                       (unsigned)axis1.error,
                       bad_wkc_count);
            }
        }
        ServiceSdo();
    }
    /*--------------------------------------------------
      Error handling
    --------------------------------------------------*/

error:

    inOP = FALSE;
    dorun = 0;

    if (ec_slavecount == 1)
    {
        ec_readstate();

        printf("Slave state = 0x%04X\r\n",(unsigned)ec_slave[slave].state);
        printf("AL status = 0x%04X\r\n",(unsigned)ec_slave[slave].ALstatuscode);
        printf("AL message = %s\r\n",ec_ALstatuscode2string(ec_slave[slave].ALstatuscode));

        ec_slave[slave].state = EC_STATE_INIT;
        ec_writestate(slave);
    }

    ec_close();

    printf("SOEM test stopped\r\n");
}
//main()
//  │
//  └── simpletest()
//        │
//        ├── EtherCAT初始化
//        ├── PDO映射
//        ├── DC配置
//        ├── SAFEOP
//        ├── OP
//        ├── Servo_Init()
//        │
//        └── while(1)
//              │
//              ├── 等待TIM3中断标志
//              ├── 发送PDO
//              ├── 接收PDO
//              ├── 检查WKC
//              │
//              └── ecat_app()
//                    │
//                    └── Servo_Update()
//                          │
//                          ├── 使能状态机
//                          ├── 故障检测
//                          ├── 电角度对齐等待
//                          └── 位置保持
/**
  * @brief  主函数
  * @param  无
  * @retval 无
  */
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

/**
  * @brief  定时器3中断服务函数
  * @param  无
  * @retval 无
  */
//void TIM3_IRQHandler(void)
//{
//	if(TIM_GetITStatus(TIM3,TIM_IT_Update)==SET) //溢出中断
//	{
//		app_time_base += SYNC0TIME*1000;
//		pdoTimeFlag = 1;
//		if (dorun==0)
//		{	
//		  ec_send_processdata();//主站数据发送
//		  ec_pdo_outframe();
//		}
//		else 
//		{
//			ecat_app();
//		}
//		//LED2=!LED2;
//		LocalTime+=10;//10ms增量
//	}
//	TIM_ClearITPendingBit(TIM3,TIM_IT_Update);  //清除中断标志位
//}

//TIM3每8ms触发
//       │
//       ▼
//检查故障复位状态
//       │
//       ▼
//设置本周期控制字
//       │
//       ▼
//ec_send_processdata()
//       │
//       ▼
//ec_pdo_outframe()
//       │
//       ▼
//ec_receive_processdata()
//       │
//       ▼
//检查WKC
//       │
//       ▼
//FaultService()
//       │
//       ├── 读取0x603F
//       ├── 处理复位请求
//       └── 检查复位结果
//       │
//       ▼
//ecat_app()
//       │
//       ▼
//Servo_Update()
//       │
//       ▼
//准备下一周期PDO
void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);

        /* Update application time in nanoseconds */
        app_time_base += SYNC0TIME * 1000ULL;

        LocalTime += SYNC0TIME / 1000U;
        if (plan_irq_owner) {
            RunPdoCycle();
            ++plan_pdos;
            ++plan_pdos_total;
        } else {
            pdoTimeFlag = 1;
        }
    }
}
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
