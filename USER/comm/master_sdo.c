#include "master_sdo.h"
#include <string.h>

#define SDO_TIMEOUT_MS 100U
#define SM0_STATUS 0x805U
#define SM1_STATUS 0x80dU
static uint8_t mailbox[512];
SdoJob sdo_job;
volatile SdoStats sdo_stats;

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) |
           ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}

int Sdo_Busy(void) { return sdo_job.state != SDO_IDLE; }
void Sdo_Release(void) { if (sdo_job.state == SDO_DONE) sdo_job.state = SDO_IDLE; }

int Sdo_Start(const SdoRequest *r, uint32_t now)
{
    if (!r || Sdo_Busy() || !r->index || !r->size || r->size>4 || r->write>1)
        return 0;
    memset(&sdo_job,0,sizeof(sdo_job));
    sdo_job.req = *r;
    sdo_job.started = now;
    sdo_job.state = SDO_SM0;
    return 1;
}

static void finish(uint8_t result)
{
    sdo_job.result = result;
    sdo_stats.last_result = result;
    sdo_stats.last_abort = sdo_job.abort_code;
    ++sdo_stats.completed;
    if (result) ++sdo_stats.errors;
    sdo_job.state = SDO_DONE;
}

static void parse_reply(void)
{
    const SdoRequest *r = &sdo_job.req;
    unsigned service = mailbox[7]>>4;
    uint8_t cmd = mailbox[8];
    uint32_t bits;
    /* SSC generates its own Tx mailbox counter. Match service and object. */
    if ((mailbox[5]&15)!=3 || mailbox[0]!=10 || mailbox[1] ||
        mailbox[9]!=(uint8_t)r->index || mailbox[10]!=(r->index>>8) ||
        mailbox[11]!=r->sub) {
        finish(SDO_FORMAT);
        return;
    }
    bits=le32(mailbox+12);
    if (cmd==0x80 && (service==2 || service==3)) {
        sdo_job.abort_code=bits;
        finish(SDO_ABORT);
        return;
    }
    if (service!=3 || (r->write ? cmd!=0x60 : cmd!=(0x43 | ((4-r->size)<<2)))) {
        finish(SDO_FORMAT);
        return;
    }
    if (r->write) bits=r->bits; /* acknowledged payload, not a readback */
    if (r->size<4) bits &= (1UL<<(8*r->size))-1UL;
    sdo_job.bits=bits;
    finish(SDO_OK);
}

/* Called once after a completed PDO. One register transfer at most.
 * No mailbox polling loop, recursive SOEM call or automatic write retry. */
void Sdo_Step(uint32_t now, int link_ok, int allow_write, int budget,
              const SdoMailbox *b, SdoExchange exchange)
{
    const SdoRequest *r=&sdo_job.req;
    uint8_t state=sdo_job.state;
    uint16_t reg, n;
    unsigned i;
    if (state==SDO_IDLE || state==SDO_DONE) return;
    sdo_job.elapsed=now-sdo_job.started;
    if (!link_ok) { finish(SDO_LINK); return; }
    if (sdo_job.elapsed>=SDO_TIMEOUT_MS) { finish(SDO_TIMEOUT); return; }
    if (r->write && !sdo_job.submitted && !allow_write) { finish(SDO_CANCELLED); return; }
    if (!budget) { ++sdo_stats.deferred; return; }
    if (!b->wo || !b->ro || b->wl<16 || b->rl<16 ||
        b->wl>sizeof(mailbox) || b->rl>sizeof(mailbox)) { finish(SDO_FORMAT); return; }
    if (state==SDO_SEND) {
        reg=b->wo; n=b->wl;
        memset(mailbox,0,n);
        *b->counter=(uint8_t)(*b->counter%7U+1U);
        mailbox[0]=10; mailbox[5]=(uint8_t)(3U | (*b->counter<<4));
        mailbox[7]=0x20;
        mailbox[8]=(uint8_t)(r->write ? 0x23 | ((4-r->size)<<2) : 0x40);
        mailbox[9]=(uint8_t)r->index; mailbox[10]=(uint8_t)(r->index>>8);
        mailbox[11]=r->sub;
        if (r->write)
            for(i=0;i<r->size;i++) mailbox[12+i]=(uint8_t)(r->bits>>(8*i));
        sdo_job.submitted=1;
    } else {
        int read_box=state==SDO_FETCH || state==SDO_DROP;
        reg=read_box ? b->ro : state==SDO_SM0 ? SM0_STATUS : SM1_STATUS;
        n=read_box ? b->rl : 1U;
        memset(mailbox,0,n);
    }
    if (exchange(state==SDO_SEND,reg,n,mailbox)!=1) { finish(SDO_WKC); return; }
    switch(state) {
    case SDO_SM0: if (!(mailbox[0]&8)) sdo_job.state=SDO_DRAIN; break;
    case SDO_DRAIN: sdo_job.state=(mailbox[0]&8)?SDO_DROP:SDO_SEND; break;
    case SDO_DROP: sdo_job.state=SDO_SM0; break;
    case SDO_SEND: sdo_job.state=SDO_WAIT; break;
    case SDO_WAIT: if (mailbox[0]&8) sdo_job.state=SDO_FETCH; break;
    case SDO_FETCH: parse_reply(); break;
    default: finish(SDO_FORMAT); break;
    }
}
