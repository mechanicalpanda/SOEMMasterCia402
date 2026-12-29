#ifndef IOEXT_RT_STATS_H
#define IOEXT_RT_STATS_H
#include <stdint.h>
void Rt_Init(uint32_t hz,uint32_t period_us);
void Rt_Irq(uint32_t stamp,int merged);
void Rt_Cycle(uint32_t tx,uint32_t rx,int wkc,int expected,uint64_t dc,uint32_t phase,int planned);
void Rt_Segments(const uint32_t *durations,uint32_t elapsed);
void Rt_Finish(uint32_t elapsed);
int Rt_Read(uint8_t cmd,uint16_t seq,uint32_t page[12]);
#endif
