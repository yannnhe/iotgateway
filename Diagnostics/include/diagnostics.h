#ifndef IOTGATEWAY_DIAGNOSTICS_H
#define IOTGATEWAY_DIAGNOSTICS_H

/* LED diagnostics are observational and must not alter uplink behaviour. */
void Diagnostics_Init(void);
void Diagnostics_LatchCriticalFault(void);
void Diagnostics_Task(void *argument);

#endif /* IOTGATEWAY_DIAGNOSTICS_H */
