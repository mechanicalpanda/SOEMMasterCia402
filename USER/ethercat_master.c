#include <stdio.h>
#include <string.h>
#include "stm32f4xx.h"
#include "osal.h"
#include "ethercat_master.h"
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

static char IOmap[1024];

static int readValue(uint16 slave, uint16 index, uint8 sub, uint32 expected, int bytes)
{
    int size=bytes;
    uint32 data=0;
    int rc=ec_SDOread(slave,index,sub,(boolean)0,&size,&data,EC_TIMEOUTRXM);
    if (rc<=0 || size!=bytes || etohl(data)!=expected) {
        printf("Axis %u SDO %04X:%u got %08lX expected %08lX WKC=%d\r\n",
            (unsigned)slave,(unsigned)index,(unsigned)sub,(unsigned long)etohl(data),
            (unsigned long)expected,rc);
        return 0;
    }
    return 1;
}

static int Servosetup(uint16 slave)
{
    static const uint32 rx[]={0x60400010,0x607A0020,0x60FF0020,0x60600008,8,0x20070020};
    static const uint32 tx[]={0x60410010,0x60640020,0x606C0020,0x60610008,8};
    uint32 module=htoel(0x00119800UL);
    uint8 i;
    if (ec_SDOwrite(slave,0xF030,1,(boolean)0,sizeof(module),&module,EC_TIMEOUTRXM)<=0 ||
        !readValue(slave,0xF030,1,0x00119800UL,4) ||
        !readValue(slave,0x1C12,0,1,1) || !readValue(slave,0x1C12,1,0x1600,2) ||
        !readValue(slave,0x1C13,0,1,1) || !readValue(slave,0x1C13,1,0x1A00,2) ||
        !readValue(slave,0x1600,0,6,1) || !readValue(slave,0x1A00,0,5,1)) return 0;
    for(i=0;i<6;i++) if(!readValue(slave,0x1600,i+1,rx[i],4)) return 0;
    for(i=0;i<5;i++) if(!readValue(slave,0x1A00,i+1,tx[i],4)) return 0;
    return 1;
}

/* Check every byte range, including overlaps between different axes. */
static int claim(uint8 *used, int total, uint8 *ptr, unsigned bytes)
{
    uintptr_t offset=(uintptr_t)ptr-(uintptr_t)IOmap;
    unsigned i;
    if(!ptr || offset>(unsigned)total-bytes) return 0;
    for(i=0;i<bytes;i++) if(used[offset+i]++) return 0;
    return 1;
}

int EC_ConfigureAxes(ServoPDO *ports)
{
    uint8 used[28*SERVO_AXIS_COUNT]={0};
    int size, expected;
    uint16 n;
    int count=ec_config_init((boolean)0);
    printf("Detected slaves: %d (need %u)\r\n",count,SERVO_AXIS_COUNT);
    if(count!=SERVO_AXIS_COUNT) return 0;
    for(n=1;n<=count;n++) {
        ec_slavet *s=&ec_slave[n];
        printf("Axis %u adr=%04X ID=%08lX:%08lX rev=%08lX DC=%d\r\n",
            (unsigned)n,(unsigned)s->configadr,(unsigned long)s->eep_man,
            (unsigned long)s->eep_id,(unsigned long)s->eep_rev,(int)s->hasdc);
        if(ec_statecheck(n,EC_STATE_PRE_OP,EC_TIMEOUTSTATE)!=EC_STATE_PRE_OP ||
           s->state!=EC_STATE_PRE_OP || s->eep_man!=0xE0000002UL || s->eep_id!=0x26483052UL ||
           !s->hasdc || !Servosetup(n)) {
            printf("PREOP/identity/PDO failed on axis %u\r\n",(unsigned)n);
            return 0;
        }
    }
    if(!ec_configdc()) return 0;
    for(n=1;n<=count;n++) {
        uint32 period=0;
        uint8 active=0;
        uint16 adr=ec_slave[n].configadr;
        /* Local SOEM wrapper takes microseconds for period, ns for shift. */
        ec_dcsync0(n,(boolean)1,SERVO_PERIOD_US,SERVO_SYNC_SHIFT_NS);
        if(ec_FPRD(adr,ECT_REG_DCCYCLE0,sizeof(period),&period,EC_TIMEOUTRET)!=1 ||
           ec_FPRD(adr,ECT_REG_DCSYNCACT,sizeof(active),&active,EC_TIMEOUTRET)!=1 ||
           etohl(period)!=SERVO_PERIOD_US*1000U || (active&3U)!=3U) {
            printf("SYNC0 readback failed on axis %u\r\n",(unsigned)n);
            return 0;
        }
        printf("Axis %u SYNC0=%lu ns shift=%lu ns\r\n",(unsigned)n,
               (unsigned long)etohl(period),(unsigned long)SERVO_SYNC_SHIFT_NS);
    }
    size=ec_config_map(IOmap);
    expected=2*ec_group[0].outputsWKC+ec_group[0].inputsWKC;
    printf("IOmap=%d expected WKC=%d\r\n",size,expected);
    if(sizeof(PDO_Output)!=16 || sizeof(PDO_Input)!=12 || size!=(int)sizeof(used) ||
       expected!=3*count || !ec_group[0].hasdc || ec_group[0].blockLRW) return 0;
    for(n=1;n<=count;n++) {
        ec_slavet *s=&ec_slave[n];
        ServoPDO *p=&ports[n-1];
        printf("Axis %u output=%lu input=%lu\r\n",(unsigned)n,
               (unsigned long)s->Obytes,(unsigned long)s->Ibytes);
        if(s->Obytes!=16 || s->Ibytes!=12 || s->Ostartbit || s->Istartbit ||
           !claim(used,size,s->outputs,16) || !claim(used,size,s->inputs,12) ||
           ec_statecheck(n,EC_STATE_SAFE_OP,EC_TIMEOUTSTATE*4)!=EC_STATE_SAFE_OP ||
           s->state!=EC_STATE_SAFE_OP) return 0;
        p->outputs=(PDO_Output*)s->outputs;
        p->inputs=(PDO_Input*)s->inputs;
        memset(p->outputs,0,sizeof(*p->outputs));
        p->outputs->TargetMode=SERVO_CSP;
    }
    ec_set_pdo_queue(size,3);
    return expected;
}

void EC_ReportAndStop(void)
{
    int n;
    if(ec_slavecount>0 && ec_slavecount<EC_MAXSLAVE) {
        ec_readstate();
        for(n=1;n<=ec_slavecount;n++) {
            printf("Slave %d state=%04X AL=%04X %s\r\n",n,(unsigned)ec_slave[n].state,
                   (unsigned)ec_slave[n].ALstatuscode,ec_ALstatuscode2string(ec_slave[n].ALstatuscode));
        }
        ec_slave[0].state=EC_STATE_INIT;
        ec_writestate(0);
    }
    ec_close();
}
