#include "master_sdo.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>

static unsigned calls, sends, scenario;
static uint8_t counter;
static SdoMailbox mb={0x1000,0x1080,128,128,&counter};
static int transfer(int wr,uint16_t reg,uint16_t n,uint8_t *p)
{
    const SdoRequest *r=&sdo_job.req;
    ++calls;
    if(scenario==1) return 0;
    if(wr) {
        assert(n==128 && reg==0x1000 && p[0]==10 && p[5]==(3|(counter<<4)));
        assert(p[7]==0x20 && p[8]==(r->write?(0x23|((4-r->size)<<2)):0x40));
        assert(p[9]==0x01 && p[10]==0x20 && p[11]==2);
        if(r->write) assert(!memcmp(p+12,&r->bits,r->size));
        sends++;
    } else if(reg==0x805) {assert(n==1);p[0]=scenario==2?8:0;}
    else if(reg==0x80d) {assert(n==1);p[0]=(sends && scenario!=3)?8:0;}
    else {
        assert(reg==0x1080 && n==128);
        p[0]=10;p[5]=0x53;p[7]=0x30;p[9]=1;p[10]=0x20;p[11]=2;
        p[8]=r->write?0x60:(0x43|((4-r->size)<<2));
        p[12]=0x11;p[13]=0x22;p[14]=0x33;p[15]=0x44;
        if(scenario==4){p[7]=0x20;p[8]=0x80;}
        if(scenario==5)p[11]=3;
        if(scenario==6)p[8]=0x41;
    }
    return 1;
}
int main(void)
{
    SdoRequest r={0x2001,2,4,0,SDO_LOCAL,0x11223344};
    unsigned k,i;
    const int expected[]={SDO_OK,SDO_WKC,SDO_TIMEOUT,SDO_TIMEOUT,SDO_ABORT,SDO_FORMAT,
                          SDO_FORMAT,SDO_CANCELLED,SDO_LINK,SDO_TIMEOUT};
    for(k=0;k<17;k++){
        scenario=k<8?0:k-7;
        r.size=k<8?1+k%4:4;r.write=k<8?k/4:scenario==7 || scenario==3;
        calls=sends=0;
        assert(Sdo_Start(&r,0xfffffff0u) && !Sdo_Start(&r,0));
        for(i=0;i<=100 && sdo_job.state!=SDO_DONE;i++){
            unsigned before=calls;
            Sdo_Step(0xfffffff0u+i,scenario!=8,scenario!=7 || i<3,
                     i>0 && scenario!=9,&mb,transfer);
            assert(calls-before<=1);
        }
        assert(sdo_job.state==SDO_DONE && sdo_job.result==expected[scenario]);
        assert(sends<=1 && (scenario!=7 || sends==0));
        if(scenario==4)assert(sdo_job.abort_code==0x44332211);
        if(!scenario) {
            uint32_t mask=0xffffffffu>>(32-r.size*8);
            assert(sdo_job.bits==((r.write?r.bits:0x44332211)&mask));
        }
        Sdo_Release();
    }
    puts("PASS: sizes 1-4, single transfer/cycle, deferred, time wrap, WKC, busy SM, abort, malformed, cancellation, no repeated writes");
}
