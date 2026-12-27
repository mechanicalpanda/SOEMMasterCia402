#ifndef IOEXT_ETHERCAT_MASTER_H
#define IOEXT_ETHERCAT_MASTER_H
#include "host_monitor.h"
#include <stdint.h>
#define SERVO_SYNC_SHIFT_NS 250000U
#pragma pack(push,1)
typedef struct
{
   uint16_t ControlWord;
   int32_t TargetPos;
	 int32_t TargetVelocity;
   uint8_t TargetMode;
	 uint8_t relese;
   int32_t AccelerationMrpmS; /* 0x2007:00 at byte 12 */
}PDO_Output;

typedef struct 
{
   uint16_t StatusWord;
   int32_t CurrentPosition;
   int32_t CurrentVelocity;
   uint8_t CurrentMode;
	 uint8_t relese;
}PDO_Input;

#pragma pack(pop)
typedef struct {
    PDO_Output *outputs;
    PDO_Input *inputs;
} ServoPDO;
/* Caller opens SOEM first. Returns expected working counter or zero. */
int EC_ConfigureAxes(ServoPDO *ports);
void EC_ReportAndStop(void);
#endif
