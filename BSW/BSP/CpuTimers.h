/*
 * Sensorless_CpuTimers.h
 *
 *  Created on: 2020Äê8ÔÂ20ÈÕ
 *      Author: ZGY
 */

#ifndef BSW_DRIVER_SENSORLESS_CPUTIMERS_H_
#define BSW_DRIVER_SENSORLESS_CPUTIMERS_H_

#include "DSP281x_Device.h"
//#include "Platform_Types.h"

void InitCpuTimers(void);
void ConfigCpuTimer(struct CPUTIMER_VARS *Timer, float Freq, float Period);

#endif /* BSW_DRIVER_SENSORLESS_CPUTIMERS_H_ */
