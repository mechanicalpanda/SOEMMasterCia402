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
#define SYNC0TIME 8000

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

//int Servosetup(uint16 slave)
//{	
//	  int retval;
//    uint16 u16val;
//    uint8  u8val;
//    uint32 u32val;
//    retval = 0;

//    u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//    u16val = 0x1600;	
//    retval += ec_SDOwrite(slave, 0x1c12, 0x01, FALSE, sizeof(u16val), &u16val, EC_TIMEOUTRXM);
//    u8val = 1;
//    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);

//	
//	  u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//	  u32val = 0x60400010;	///ControlWord
//    retval += ec_SDOwrite(slave, 0x1600, 0x01, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x607A0020;	///TargetPos
//    retval += ec_SDOwrite(slave, 0x1600, 0x02, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x60FF0020;	///TargetVelocity
//    retval += ec_SDOwrite(slave, 0x1600, 0x03, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x60600008;	///ModeOfOperation
//    retval += ec_SDOwrite(slave, 0x1600, 0x04, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x00000008;	
//    retval += ec_SDOwrite(slave, 0x1600, 0x05, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);	
//		u8val = 5;
//    retval += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//		
//		
//    u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//    u16val = 0x1a00;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x01, FALSE, sizeof(u16val), &u16val, EC_TIMEOUTRXM);
//    u8val = 1;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//	  
//		u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1a00, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//	  u32val = 0x60410010;	////Status Word
//    retval += ec_SDOwrite(slave, 0x1a00, 0x01, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x60640020;	///ActualPosition
//    retval += ec_SDOwrite(slave, 0x1a00, 0x02, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x606C0020;	///ActualVelocity
//    retval += ec_SDOwrite(slave, 0x1a00, 0x03, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//	 	u32val = 0x60610008;	//ModeOfOperationDisplay
//    retval += ec_SDOwrite(slave, 0x1a00, 0x04, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);
//		u32val = 0x00000008;	///
//    retval += ec_SDOwrite(slave, 0x1a00, 0x05, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);		
////		u32val = 0x00000008;	
////    retval += ec_SDOwrite(slave, 0x1a00, 0x06, FALSE, sizeof(u32val), &u32val, EC_TIMEOUTRXM);		
//		u8val = 5;
//    retval += ec_SDOwrite(slave, 0x1a00, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//		
//    return 1;
//}

//int Servosetup(uint16 slave)
//{	
//	  int retval;
//    uint16 u16val;
//    uint8  u8val;

//    retval = 0;

//    u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//    u16val = 0x1601;
//    retval += ec_SDOwrite(slave, 0x1c12, 0x01, FALSE, sizeof(u16val), &u16val, EC_TIMEOUTRXM);
//    u8val = 1;
//    retval += ec_SDOwrite(slave, 0x1c12, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);

//    u8val = 0;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);
//    u16val = 0x1a01;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x01, FALSE, sizeof(u16val), &u16val, EC_TIMEOUTRXM);
//    u8val = 1;
//    retval += ec_SDOwrite(slave, 0x1c13, 0x00, FALSE, sizeof(u8val), &u8val, EC_TIMEOUTRXM);

//    return 1;
//}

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

//void ecat_app(void){

//	static s16 i = 0;
//	static u8 flag=0;
//	u8 wkc;
//	
//			wkc=ec_receive_processdata(EC_TIMEOUTRET);
//			//printf("%d ",wkc);
//			cur_status = inputs1->StatusWord;//0x6041
//			
//			switch(startup_step)
//			{
//				case 1:
//				  outputs1->ControlWord = 0x06;//0x6040
//				  if((cur_status==0x0631)||(cur_status==0x0231)||(cur_status==0x0221)||(cur_status==0x1221))
//						 startup_step=2;
//				  //printf("0x06\n");
//				break;
//			  case 2:
//					outputs1->ControlWord = 0x07;
//					if((cur_status==0x633)||(cur_status==0x0233)||(cur_status==0x0223)||(cur_status==0x1223))
//						 startup_step=3;
//////					printf("0x07\n");
//				case 3:
//					outputs1->ControlWord = 0x0f;
//					if((cur_status==0x1637)||(cur_status==0x1633)||(cur_status==0x1237))
//				 	//if((cur_status==0x1637)||(cur_status==0x1633))
//						 startup_step=4;
//				case 4:
//					 outputs1->ControlWord = 0x1f;	
//					 if(flag==0){
//						 i++;	
//						 outputs1->TargetVelocity=3600;
//						 outputs1->TargetPos = i*10;//* outputs1->TargetVelocity * SYNC0TIME /1000000;
//						 if(outputs1->TargetPos>36000){
//								outputs1->TargetPos=36000;
//								flag=1;
//							}
//						}
//						else {
//						 i--;	
//						 if(i==0){
//								i=0;
//								flag=0;
//						 }
//						 outputs1->TargetVelocity=3600;
//						 outputs1->TargetPos = i*10;//* outputs1->TargetVelocity * SYNC0TIME /1000000;
//					 }						 
//				   //outputs1->TargetPos = cur_pos;//0x607A	
//				break;
//				default :
//					startup_step=1;
//				  outputs1->ControlWord = 0x03;//0x6040
//				break;
//			}
//		
////	 outputs1->TargetPos = 36000;
////	 outputs1->TargetVelocity = 3600;
//		
//	 outputs1->TargetMode = 0x8;
////		if(i>=500) i = 0;
//	 ec_send_processdata();	
//		ec_pdo_outframe();
//	
//}
/**
 * @brief Update servo commands for next PDO cycle.
 *
 * @param valid: PDO communication status.
 *               1 = Valid
 *               0 = Invalid
 */
static void ecat_app(int valid)
{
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

    /* Update control word */
    outputs1->ControlWord = axis1.control;

    /* Update target position */
    outputs1->TargetPos = axis1.target;

    /* Select CSP mode */
    outputs1->TargetMode = SERVO_CSP;

    /* Clear velocity command */
    outputs1->TargetVelocity = 0;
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

///* 本例程先建立 EtherCAT 过程数据通信，再通过 TIM3 周期收发 PDO。ifname 传给 SOEM 网口初始化函数。 */
//void simpletest(char *ifname)
//{
//	/* i 用于遍历或计数，slc 是从站序号。j、wkc_count 和 chk 保留自例程，其中循环条件未使用 chk。 */
//	int i, j, wkc_count, chk, slc;
//	/* cnt 用于遍历实际从站。从站序号从 1 开始，ec_slave[0] 保存汇总信息。 */
//	int cnt = 1;
//	/* 复位例程的输出格式标志和 OP 运行标志。 */
//	needlf = FALSE;
//	inOP = FALSE;
//	/* 保存由 SYNC0TIME 换算出的周期值，本函数后续没有使用这个局部变量。 */
//	int64 cycletime;
//	
//	/* 打印启动信息。dorun 清零后，TIM3 中断走初始化阶段的 PDO 发送分支。 */
//	printf("Starting simple test\n \r");
//  dorun = 0;
//	/* 调用 ec_init() 初始化 SOEM 的底层收发接口。成功后继续扫描。 */
//	/* initialise SOEM, bind socket to ifname */
//	if (ec_init(ifname))
//	{   
//		printf("ec_init on %s succeeded.\n \r",ifname);		 
//		
//		/* 扫描从站并初始化站地址、邮箱等。TRUE 允许 SOEM 尝试使用其静态配置表。 */
//		/* find and auto-config slaves */
//		if ( ec_config_init(TRUE) > 0 )
//		{
//			/* ec_slavecount 是本次扫描发现的实际从站数量。 */
//			printf("%d slaves found and configured.\n \r",ec_slavecount);
//			
//			/* 对发现的每个从站注册 PREOP 到 SAFEOP 的配置回调。 */
//			if((ec_slavecount >= 1))
//			{
//					for(slc = 1; slc <= ec_slavecount; slc++)
//					{									
//							/* 打印从站名称和序号。ec_config_map() 在建表前通过该回调写入伺服 PDO 配置。 */
//							printf("Found %s at position %d\n", ec_slave[slc].name, slc);
//							ec_slave[slc].PO2SOconfig = &Servosetup;
//					}
//			}

//			 /* 建立过程数据 IOmap、配置从站 PDO 通道，再按映射总长度创建 3 项发送队列。 */
//			 ec_set_pdo_queue(ec_config_map(&IOmap),3);
//			 /* 配置分布式时钟 DC，建立参考时钟及链路延时信息。 */
//			 ec_configdc(); //DC时钟配置
//			 /* 仅为从站 1 启用 SYNC0。周期和相移参数都以 ns 传入，250000 ns 等于 250 us。 */
//			 //ec_dcsync0(1, TRUE, SYNC0TIME, 250000); // SYNC0 on slave 1
//			 ec_dcsync0(1, TRUE, SYNC0TIME*1000U, 250000); // SYNC0 on slave 1
///* 以下调用是给从站 2 至 4 启用 SYNC0 的预留示例，当前均为注释。 */
////				 ec_dcsync0(2, TRUE, SYNC0TIME, 250000); // SYNC0 on slave 1 
////				 ec_dcsync0(3, TRUE, SYNC0TIME, 250000); // SYNC0 on slave 1
////				 ec_dcsync0(4, TRUE, SYNC0TIME, 250000); // SYNC0 on slave 1 	
// 
//			/* 映射过程已请求 SAFEOP。检查全组状态，等待时间为 EC_TIMEOUTSTATE 的 4 倍。 */
//			printf("Slaves mapped, state to SAFE_OP.\n \r");
//			/* wait for all slaves to reach SAFE_OP state */
//			/* 此处忽略 ec_statecheck() 的返回值，随后再读取各站状态供诊断。 */
//			ec_statecheck(0, EC_STATE_SAFE_OP,  EC_TIMEOUTSTATE * 4);
//			
//			/* 更新 ec_slave[] 的状态记录，分别打印全组和第一个从站的状态。 */
//			/* read indevidual slave state and store in ec_slave[] */
//			ec_readstate();
//						
//			printf("Slave 0 State=0x%04x\r\n",ec_slave[0].state);
//		  printf("Slave 1 State=0x%04x\r\n",ec_slave[1].state);			
//						
//			/* 逐个打印从站名称、PDO 输入输出位数、AL 状态、传播延时和 DC 能力。 */
//			for(cnt = 1; cnt <= ec_slavecount ; cnt++)
//			{
//				printf("Slave:%d Name:%s Output size:%3dbits Input size:%3dbits State:%2d delay:%d.%d\n \r",cnt, ec_slave[cnt].name, ec_slave[cnt].Obits, ec_slave[cnt].Ibits, ec_slave[cnt].state, (int)ec_slave[cnt].pdelay, ec_slave[cnt].hasdc);
//			}
//			
//			/* 取得主站输出的汇总字节数。若只有不足一字节的位数据，则按 1 字节显示，上限取 30。 */
//			oloop = ec_slave[0].Obytes;//主站传给从站的字节数，对于SSC-IO：2
//			if ((oloop == 0) && (ec_slave[0].Obits > 0)) 
//				oloop = 1;
//			if (oloop > 30) 
//				oloop = 30;
//			
//			/* 对主站输入做同样的长度处理。oloop 和 iloop 供日志查看，不改变实际 PDO 映射长度。 */
//			iloop = ec_slave[0].Ibytes;//从站传给主站的字节数，对于SSC-IO：6		
//			if ((iloop == 0) && (ec_slave[0].Ibits > 0)) 
//				iloop = 1;
//			if (iloop > 30) 
//				iloop = 30;
//			
//			/* 打印 PDO 输入输出长度和 SOEM 生成的逻辑数据分段信息。 */
//			printf("oloop:%d iloop:%d\n\r",oloop,iloop);			
//			printf("segments : %d : %d %d %d %d\n \r",ec_group[0].nsegments ,ec_group[0].IOsegment[0],ec_group[0].IOsegment[1],ec_group[0].IOsegment[2],ec_group[0].IOsegment[3]);
//			printf("Request operational state for all slaves\n \r");
//			
//			/* 计算正常周期帧的预期工作计数器。输出贡献乘 2，输入贡献乘 1。 */
//			expectedWKC = (ec_group[0].outputsWKC * 2) + ec_group[0].inputsWKC;
//			
//			printf("Calculated workcounter %d\n \r", expectedWKC);
//			
//			/* 将全组的目标状态设为 OP。下面先提交一轮过程数据收发，再发送 OP 状态请求。 */
//			ec_slave[0].state = EC_STATE_OPERATIONAL;
//			/* send one valid process data to make outputs in slaves happy*/
//			/* 此移植版由 TIM3 发送路径负责刷出排队的 PDO 帧。 */
//			ec_send_processdata();
//			ec_receive_processdata(EC_TIMEOUTRET);
//			/* 把 ec_slave[0].state 中的 OP 请求写到总线。参数 0 表示作用于全组。 */
//			/* request OP state for all slaves */
//			ec_writestate(0);
//			/* chk 在这里赋值，但实际等待循环没有用它限制次数。 */
//			chk = 40;
//			/* 反复接收 PDO，检查全组和从站 1。每次状态检查使用 50000 us 超时，外层没有总超时。 */
//			/* wait for all slaves to reach OP state */
//			do{
//				ec_receive_processdata(EC_TIMEOUTRET);
//				ec_statecheck(0, EC_STATE_OPERATIONAL, 50000);
//				ec_statecheck(1, EC_STATE_OPERATIONAL, 50000);
//				printf("-%d %d-",ec_slave[0].state,ec_slave[1].state);
//			/* 只有全组和从站 1 都进入 OP 才离开循环。 */
//			}while ( (ec_slave[0].state != EC_STATE_OPERATIONAL)||(ec_slave[1].state != EC_STATE_OPERATIONAL));
//			
//			/* 打印等待结束后的全组和从站 1 状态。 */
//			printf("\r\n%d %d\r\n",ec_slave[0].state,ec_slave[1].state);
//			
//			/* 进入 OP 后设置 inOP 和 dorun，使 TIM3 转到电机应用的周期处理分支。 */
//			if (ec_slave[0].state == EC_STATE_OPERATIONAL )
//			{
//				/* pos 和 len 是预留变量，本函数未使用。 */
//				int pos = 0;
//				int len = 0;
//				printf("Operational state reached for all slaves.\n \r");
//				wkc_count = 0;
//				inOP = TRUE;
//				 dorun = 1;
//				
//				/* 把第一个从站的 PDO 内存解释为应用结构体，供周期程序读取反馈和写入指令。 */
//				outputs1 = (PDO_Output *)ec_slave[1].outputs;
//        inputs1  = (PDO_Input *)ec_slave[1].inputs;
//				
//				/* 正常运行的循环位于本函数下方。电机控制及 PDO 收发由 TIM3 中断调用 ecat_app()。 */
//				/* cyclic loop */
//			}
//			/* 此分支设计为处理未进入 OP 的情况。上面的等待循环退出时已要求进入 OP，因此通常走不到这里。 */
//			else
//			{
//				printf("Not all slaves reached operational state.\n \r");
//				/* 刷新各站状态，逐个打印未进入 OP 的从站和对应 AL 错误码。 */
//				ec_readstate();
//				for(i = 1; i<=ec_slavecount ; i++)
//				{
//					if(ec_slave[i].state != EC_STATE_OPERATIONAL)
//					{
//						printf("Slave %d State=0x%2.2x StatusCode=0x%4.4x : %s\n \r",i, ec_slave[i].state, ec_slave[i].ALstatuscode, ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
//					}
//				}
//				/* 请求全组回到 INIT，再关闭 SOEM 网口接口。 */
//				printf("\nRequest init state for all slaves\n \r");
//				ec_slave[0].state = EC_STATE_INIT;
//				/* request INIT state for all slaves */
//				ec_writestate(0);
//				printf("End simple test, close socket\n \r");
//        /* stop SOEM, close socket */
//        ec_close();
//			}           
//		}
//		/* 扫描失败或没有发现从站时打印提示，之后仍会进入下方的主循环。 */
//		else
//		{
//			printf("No slaves found!\n \r");
//		}
//	}
//	/* 底层收发接口初始化失败时打印提示，之后仍会进入下方的主循环。 */
//	else
//	{
//		printf("No socket connection on %s\nExcecute as root\n \r",ifname);
//	}  
//	
//	 /* 将周期乘以 1000 保存到局部变量，并清零循环计数。 */
//	 cycletime = SYNC0TIME * 1000;
//	 i=0;
//			
//	/* 前台循环消费 TIM3 设置的节拍标志，用于串口观察。 */
//	while(1)
//	{	
//		//void *ptr ;
//		/* dorun 大于 0 时，只在检测到一个 PDO 节拍后打印一次反馈。 */
//		if (dorun>0)
//		{
//			if(pdoTimeFlag == 1)
//			{
//				/* 清掉已处理的标志并累加日志周期计数。这个标志只记录是否有待处理的节拍。 */
//				pdoTimeFlag = 0;
//				i++;
//				/* 打印从站 1 的状态字、实际位置、实际速度、模式显示，以及全局 wkc 变量。 */
//				printf("state:%d; StatusWord:%x, CurrentPosition:%x,CurrentVelocity:%x,CurrentMode:%x\r\n",ec_slave[1].state,inputs1->StatusWord,inputs1->CurrentPosition,inputs1->CurrentVelocity,inputs1->CurrentMode);
//				printf("%d %d\r\n",wkc,ec_slave[1].state);
//			}
//		}
//		/* dorun 为 0 时，请求全组回到 INIT，再调用 ec_close()。 */
//		else
//		{
//			printf("\nRequest init state for all slaves\n \r");
//			ec_slave[0].state = EC_STATE_INIT;
//			/* request INIT state for all slaves */
//			ec_writestate(0);
//			printf("End simple test, close socket\n \r");
//			/* stop SOEM, close socket */
//			ec_close();
//		/* 循环继续运行。dorun 如果一直为 0，下一轮会再次执行这个分支。 */
//		}
//	}	
//	
//}   
   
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

//    print_count = 0;
//    bad_wkc_count = 0;

//    pdoTimeFlag = 0;

//    while (1)
//    {
//        if (pdoTimeFlag == 0)
//            continue;

//        pdoTimeFlag = 0;

//        /* Keep motor disabled during communication test */

//        outputs1->ControlWord    = 0x0000;
//        outputs1->TargetMode     = 8;
//        outputs1->TargetVelocity = 0;

//        /* Send PDO */

//        ec_send_processdata();
//        ec_pdo_outframe();

//        /* Receive PDO */

//        wkc = ec_receive_processdata(EC_TIMEOUTRET);

//        if (wkc == expectedWKC)
//        {
//            /* Follow actual position before enabling CSP */
//            outputs1->TargetPos = inputs1->CurrentPosition;
//        }
//        else
//        {
//            bad_wkc_count++;
//        }
//        /* Print feedback once per second */

//        print_count++;

//        if (print_count >= (1000000U / SYNC0TIME))
//        {
//            print_count = 0;

//            if (wkc == expectedWKC)
//            {
//                printf("WKC=%d/%d SW=0x%04X "
//                       "Pos=%ld Vel=%ld Mode=%u Err=%d\r\n",
//                       wkc,
//                       expectedWKC,
//                       (unsigned)inputs1->StatusWord,
//                       (long)inputs1->CurrentPosition,
//                       (long)inputs1->CurrentVelocity,
//                       (unsigned)inputs1->CurrentMode,
//                       bad_wkc_count);
//            }
//            else
//            {
//                printf("PDO error: WKC=%d/%d Err=%d\r\n", wkc, expectedWKC, bad_wkc_count);
//            }
//        }
//    }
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

        if (motor_enable != 1U)
            outputs1->ControlWord = 0;

        /* Send PDO */

        ec_send_processdata();

        ec_pdo_outframe();

        /* Receive PDO */

        wkc = ec_receive_processdata(EC_TIMEOUTRET);

        /* Check working counter */

        if (wkc != expectedWKC)
        {
            bad_wkc_count++;
        }

        /* Update servo state machine */

        ecat_app(wkc == expectedWKC);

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
                       "Bad=%d\r\n",

                       wkc,
                       expectedWKC,

                       (unsigned)axis1.step,

                       (unsigned)axis1.control,

                       (unsigned)inputs1->StatusWord,

                       (long)axis1.target,

                       (long)inputs1->CurrentPosition,

                       (long)inputs1->CurrentVelocity,

                       (unsigned)inputs1->CurrentMode,

                       (unsigned)axis1.error,

                       bad_wkc_count);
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
	External_USART3_Write("USART3 TX test OK (P3 PD8/PD9, 115200 baud, 8N1)\r\n");
	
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
