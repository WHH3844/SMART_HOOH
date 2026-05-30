#ifndef __CONTROL_SERVICE_H
#define __CONTROL_SERVICE_H

#include "message_def.h"

#define CONTROL_SERVICE_PERIOD_MS      50

void Control_Service_Init(void);
void Control_Service_ProcessEvent(const SystemEvent_t *event);
void Control_Service_ProcessPeriodic(void);

#endif
