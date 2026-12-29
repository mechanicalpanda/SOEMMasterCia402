#include "rt_stats.h"
#include "servo_protocol.h"
#include <string.h>

/* Single PDO owner, except for the independent TIM3 interrupt sample.
 * Only the foreground HostMonitor_Poll can latch or reset a snapshot.
 * OP PDO runs in TIM3 outside the serialized foreground slots. */
typedef struct {
    uint64_t sum, squares;
    uint32_t n, last, min, max, previous, seen, saturated;
} Period;
static volatile Period irq;
static volatile uint32_t irqVersion, epoch, irqEpoch, nominal;
static Period txp,dcp;
static uint32_t counters[RT_TOTAL], frozen[RT_TOTAL], cpuUs;
static uint32_t txInterval;
#define TASK_LIMIT_US 400U
#define TX_LIMIT_US 5U
static uint16_t token;
static uint64_t lastDc;
static uint32_t haveDc,phaseCycles;
static volatile uint32_t merges;
static uint32_t baseMerges;

static uint32_t add(volatile Period *p,uint32_t dt,uint32_t target)
{
    uint32_t mag=dt>target?dt-target:target-dt;
    uint64_t sq=(uint64_t)mag*mag;
    if(p->n==UINT32_MAX) {p->saturated=1;return mag;}
    if(!p->n || dt<p->min) p->min=dt;
    if(!p->n || dt>p->max) p->max=dt;
    p->last=dt;
    ++p->n;
    p->sum+=(uint64_t)dt-target; /* signed deviations, modulo 2^64 */
    if(UINT64_MAX-p->squares<sq) p->saturated=1;
    else p->squares+=sq;
    return mag;
}

static void reset(void)
{
    uint32_t us=counters[RT_US],hz=counters[RT_HZ];
    memset(counters,0,sizeof counters);
    memset(&txp,0,sizeof txp);
    memset(&dcp,0,sizeof dcp);
    haveDc=token=0; baseMerges=merges;
    counters[RT_US]=us;
    counters[RT_HZ]=hz;
    txInterval=0;
    counters[SEG_LIMIT_US]=TASK_LIMIT_US;
    counters[SEG_JITTER_US]=TX_LIMIT_US;
    ++epoch;
    counters[RT_EPOCH]=epoch;
}
void Rt_Init(uint32_t hz,uint32_t period_us)
{
    cpuUs=hz/1000000U;
    counters[RT_HZ]=hz;
    counters[RT_US]=period_us;
    reset();
    nominal=cpuUs*period_us;
}
void Rt_Irq(uint32_t stamp,int merged)
{
    if(!nominal) return;
    ++irqVersion;
    if(merged) ++merges;
    if(irqEpoch!=epoch) {
        Period empty={0};
        irq=empty;
        irqEpoch=epoch;
    } else if(irq.seen) add(&irq,stamp-irq.previous,nominal);
    irq.previous=stamp;
    irq.seen=1;
    ++irqVersion;
}
void Rt_Cycle(uint32_t tx,uint32_t rx,int wkc,int expected,uint64_t dc,uint32_t phase,int planned)
{
    static const uint8_t limits[]={1,5,10,20,50};
    unsigned i;
    if(counters[RT_CYCLES]==UINT32_MAX) { counters[RT_FLAGS]|=8;return; }
    {
        counters[RT_SKIPPED]=merges-baseMerges;
        phaseCycles=phase*cpuUs;
    }
    ++counters[RT_CYCLES];
    if(planned) ++counters[RT_PLAN_CYCLES];
    counters[RT_WKC]=(uint32_t)wkc;
    counters[RT_EXPECTED]=(uint32_t)expected;
    counters[RT_RX_LAST]=rx;
    if(rx>counters[RT_RX_MAX]) counters[RT_RX_MAX]=rx;
    if(phase>counters[RT_PHASE_MAX]) counters[RT_PHASE_MAX]=phase;
    if(txp.seen) {
        uint32_t dt=tx-txp.previous;
        int peak=(!txp.n || dt>txp.max || dt<txp.min);
        uint32_t mag=add(&txp,dt,nominal);
        txInterval=dt;
        if(peak && ((uint64_t)mag+nominal>=txp.max && (uint64_t)mag+txp.min>=nominal))
            counters[RT_TX_PEAK_AT]=counters[RT_CYCLES];
        for(i=0;i<5;i++) if(mag>limits[i]*cpuUs) ++counters[RT_GT1+i];
    }
    txp.seen=1;
    txp.previous=tx;
    if(wkc!=expected || expected<=0) {
        ++counters[RT_BAD];haveDc=0;
    } else {
        if(haveDc) {
            uint64_t delta=dc-lastDc;
            uint32_t ns=counters[RT_US]*1000U;
            if(delta==0 || delta>UINT32_MAX) {
                counters[RT_FLAGS]|=16; ++counters[RT_DC_BAD];
            } else if(add(&dcp,(uint32_t)delta,ns)>ns/10U) ++counters[RT_DC_BAD];
        }
        lastDc=dc;haveDc=1;
    }
}
void Rt_Finish(uint32_t elapsed)
{
    if(counters[RT_FLAGS]&8) return;
    counters[RT_PDO_LAST]=elapsed;
    if(elapsed>counters[RT_PDO_MAX]) counters[RT_PDO_MAX]=elapsed;
    if(elapsed>=nominal) ++counters[RT_OVER];
    if(elapsed>=nominal-phaseCycles) ++counters[RT_LATE];
}

static void capture(unsigned base,const uint32_t *d,uint32_t elapsed)
{
    uint32_t *o=counters+base;
    o[0]=counters[RT_CYCLES];o[1]=elapsed;o[2]=txInterval;o[3]=counters[RT_WKC];
    memcpy(o+4,d,SEG_COUNT*sizeof(*d));
}

/* Called after the common timing endpoint. All work is bounded, no division,
 * allocation, serial output or floating point on this path. */
void Rt_Segments(const uint32_t *d,uint32_t elapsed)
{
    unsigned i;
    uint32_t cycle=counters[RT_CYCLES];
    uint32_t jitter=txInterval>nominal?txInterval-nominal:nominal-txInterval;
    int slow=elapsed>TASK_LIMIT_US*cpuUs;
    if(!cycle || (counters[RT_FLAGS]&8U)) return;
    ++counters[SEG_N];
    for(i=0;i<SEG_COUNT;i++) {
        uint32_t *o=counters+SEG_BASE+i*SEG_STRIDE;
        o[0]=d[i];
        if(!o[2] || d[i]>o[1]) {o[1]=d[i];o[2]=cycle;}
        o[3]+=d[i];
        if(o[3]<d[i]) ++o[4];
    }
    if(!counters[SEG_WORST] || elapsed>counters[SEG_WORST+1])
        capture(SEG_WORST,d,elapsed);
    if(counters[RT_TX_PEAK_AT]==cycle) capture(SEG_TX,d,elapsed);
    if(slow) ++counters[SEG_SLOW_COUNT];
    if(slow || (txp.n && jitter>TX_LIMIT_US*cpuUs)) {
        ++counters[SEG_HITS];
        capture(SEG_HIT,d,elapsed);
    }
}

static void pack(unsigned index,const Period *p)
{
    uint32_t *o=frozen+index;
    o[RT_N]=p->n;o[RT_LAST]=p->last;o[RT_MIN]=p->min;o[RT_MAX]=p->max;
    o[RT_SUM_LO]=(uint32_t)p->sum;o[RT_SUM_HI]=(uint32_t)(p->sum>>32);
    o[RT_SQ_LO]=(uint32_t)p->squares;o[RT_SQ_HI]=(uint32_t)(p->squares>>32);
    if(p->saturated) frozen[RT_FLAGS]|=1U<<(index/8);
}
int Rt_Read(uint8_t cmd,uint16_t seq,uint32_t page[12])
{
    if(!nominal || !seq) return 0;
    if(cmd==SP_RT_CLEAR) {reset();return 1;}
    if(cmd==SP_RT_BEGIN) {
        Period copy;
        uint32_t version;
        /* No IRQ masking. TIM3 is the sole writer and cannot be preempted by foreground. */
        do {
            version=irqVersion;
            copy=irq;
        } while(version!=irqVersion);
        if(irqEpoch!=epoch) memset(&copy,0,sizeof copy);
        memcpy(frozen,counters,sizeof frozen);
        pack(RT_IRQ,&copy);pack(RT_TX,&txp);pack(RT_DC,&dcp);
        frozen[RT_FLAGS]|=RT_HAS_SEGMENTS;
        token=seq;
    }
    if(seq!=token || cmd<SP_RT_BEGIN || cmd>SP_RT_SEG7) return 0;
    memcpy(page,frozen+12*(cmd-SP_RT_BEGIN-(cmd>SP_RT_CLEAR)),12*sizeof(uint32_t));
    return 1;
}
