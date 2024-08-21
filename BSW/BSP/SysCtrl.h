/*
 * Sensorless_SysCtrl.h
 *
 *  Created on: 2020Äê8ÔÂ20ÈÕ
 *      Author: ZGY
 */

#ifndef BSW_DRIVER_SENSORLESS_SYSCTRL_H_
#define BSW_DRIVER_SENSORLESS_SYSCTRL_H_

#include "DSP281x_Device.h"
//#include "Platform_Types.h"

void InitSysCtrl(void);
void InitFlash(void);
void KickDog(void);
void DisableDog(void);
void EnableDog(void);
void InitPll(uint16 val);
void InitPeripheralClocks(void);
Uint16 CsmUnlock();

#endif /* BSW_DRIVER_SENSORLESS_SYSCTRL_H_ */
