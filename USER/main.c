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
__IO uint32_t LocalTime = 0; /* this variable is used to create a time reference incremented by 10ms */

__IO uint32_t pdoTimeFlag = 0;

/* Private function prototypes -----------------------------------------------*/
static void TIM3_Config(uint16_t period,uint16_t prescaler);
/* Private functions ---------------------------------------------------------*/

#define EC_TIMEOUTMON 500
#define SYNC0TIME SERVO_PERIOD_US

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

    if (move1.busy || move1.request)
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

/**
 * @brief Read CiA402 error code object 0x603F.
 * @param slave: EtherCAT slave index.
 * @return None.
 */
static void ReadDriveFault(uint16 slave)
{
    uint16 raw = 0;

    int size = sizeof(raw);

    int rc;

    fault_code_valid = 0;

    rc = ec_SDOread(slave,
                    0x603F,
                    0x00,
                    (boolean)FALSE,
                    &size,
                    &raw,
                    3000);

    if (rc > 0 && size == sizeof(raw))
    {
        last_fault_code = etohs(raw);

        fault_code_valid = 1;

        printf("SDO 603F:00 = 0x%04X\r\n",
               (unsigned)last_fault_code);
    }
    else
    {
        printf("603F read failed: rc=%d size=%d\r\n",
               rc, size);
    }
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

    /* Consume manual requests */

    motor_fault_read = 0;
    motor_fault_reset = 0;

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
//    │   输出12字节，输入12字节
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
    int print_count;
    int bad_wkc_count;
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
    /* SYNC0 period: 8 ms, shift: 250 us */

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

    if (sizeof(PDO_Output) != 12 ||
        sizeof(PDO_Input) != 12 ||
        map_size != 24 ||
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
    outputs1->TargetMode     = 8;
    outputs1->relese         = 0;

    /*--------------------------------------------------
      Step 10: Exchange PDO in SAFEOP
    --------------------------------------------------*/

    safeop_count = 0;
    pdoTimeFlag = 0;

    osal_timer_start(&timer, 2000000U);

    while (safeop_count < 50)
    {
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

    print_count = 0;
    bad_wkc_count = 0;

    pdoTimeFlag = 0;

    while (1)
    {
        /* Wait for TIM3 cycle */

        if (pdoTimeFlag == 0)
            continue;

        pdoTimeFlag = 0;

        /* Apply disable request immediately */

      /* Keep motor disabled during fault reset */

			if (reset_phase != RESET_IDLE)
					motor_enable = 0;

			/* Disable motor */

			if (motor_enable != 1U)
            {
                outputs1->ControlWord = 0;
                outputs1->TargetVelocity = 0;
            }

			/* Send fault reset pulse */

			if (reset_phase == RESET_HIGH &&
					(uint32)(LocalTime - reset_started_ms) < 1000U)
			{
					outputs1->ControlWord = 0x0080U;
			}

        /* Send PDO */
        Trace_Begin();
			
        ec_send_processdata();

        ec_pdo_outframe();

        /* Receive PDO */

        wkc = ec_receive_processdata(EC_TIMEOUTRET);

        /* Check working counter */

        if (wkc != expectedWKC)
        {
            bad_wkc_count++;
        }

       /* Process drive fault */

				FaultService(slave,wkc == expectedWKC,outputs1->ControlWord);

				/* Update servo state machine */

				ecat_app(wkc == expectedWKC);
				
        Trace_End(wkc);
        /* Print feedback once per second */

        print_count++;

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
                       "Bad=%d Goal=%ld Busy=%u Done=%u MoveErr=%u Lim=0x%02X PeakStep=%lu TimeoutMs=%lu\r\n",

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
                       (unsigned long)move1.timeout_ms);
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
	uint8_t flag=0;
	int64 toff, gl_delta;
	
	dorun = 0;
	/* 初始化LED */
	LED_GPIO_Config();
	
	/* 初始化按键 */
	Key_GPIO_Config();
	
	/* 初始化调试串口，一般为串口1 */
	Debug_USART_Config();
	External_USART3_Config();
	External_USART3_Write("USART3 TX test OK (P3 PD8/PD9, 2000000 baud, 8N1)\r\n");
	
	/* 初始化系统滴答定时器 */	
	SysTick_Init();
	
	TIM3_Config(999,899);//10ms定时器

	/* Configure ethernet (GPIOs, clocks, MAC, DMA) */
  ETH_BSP_Config();	
  printf("LAN8720A BSP INIT AND COMFIGURE SUCCESS\n \r");
  ethernetif_init();
	osal_usleep(5000000);
	
  simpletest("eth0");
	
	while(1);
	return 0;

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
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);
	
	NVIC_InitStructure.NVIC_IRQChannel=TIM3_IRQn; //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x0; //抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x03; //子优先级3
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

        /* Set PDO cycle flag */
        pdoTimeFlag = 1;

        /* Update local time in milliseconds */
        LocalTime += SYNC0TIME / 1000U;
    }
}
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
