//***************************************************************************
// 林泉电机版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Protect.h

// 文件版本: 1.0

// 文件描述: 保护相关功能逻辑

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--2024  08  28
//***************************************************************************

#ifndef PROTECT_H_
#define PROTECT_H_

#include "Platform_Types.h"

#define G2_STALL_CNT   (3000)   // 持续故障次数

typedef struct FAULT_PROTECT_DEF {

  sint16 G2_Stall_VS;         // 堵转//失步故障反电势力特征值
  uint16 G2_Stall_TimeCnt;    // 保护持续时间
  boolean G2_Stall_ERR;    // 保护持续时间

} Fault_Protect_Typedef;

Fault_Protect_Typedef Fault_Protect;

void ProtectInit(Fault_Protect_Typedef *p);
void ProtectGet(Fault_Protect_Typedef *p);
void ProtectDone(Fault_Protect_Typedef *p);
void ProtectClear(Fault_Protect_Typedef *p);


#endif /* */
