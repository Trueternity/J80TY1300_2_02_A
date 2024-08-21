//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: MotorPara.h

// 文件版本: 1.0

// 文件描述: 本文包含电机参数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.09.19--初始发布
//***************************************************************************

#ifndef ASW_MOTORPARA_H_
#define ASW_MOTORPARA_H_

#include "Platform_Types.h"

typedef struct MotorParam_DEF {
uint16 MT_MotorSN;         // 电机型号

uint16 MT_RateVolt;        // 电机额定电压0.1V
uint16 MT_RateCurrent;     // 电机额定电流0.01A
uint16 MT_RatePower;       // 电机额定功率1W
uint16 MT_MaxCurrent;      // 电机最大电流0.01A
uint16 MT_MaxPower;        // 电机最大功率1W
uint16 MT_RateSpd;         // 电机额定转速1rpm
uint16 MT_MaxSpd;          // 电机最大转速1rpm

uint16 MT_PolePairs;       // 电机极对数
uint16 RV_PolePairs;       // 旋变变压器极对数

uint16 MT_ResistRadixPoint;//  0 1 2 3:  默认=1
uint16 MT_StatResist;      // 电机电阻 默认0.1mΩ
uint16 MT_InductRadixPoint;// 0 1 2 3:  默认=1
uint16 MT_StatInductD;     // 电机直轴电感 默认0.1mH
uint16 MT_StatInductQ;     // 电机交轴电感 默认0.1mH
uint16 MT_Inertia;         // 电机转动惯量
uint16 MT_Posif;           // 电机转子磁链 默认 1mWb

uint16 MT_InitTheta;       // 电机初始角度 -32768~32767 对应-180°~180°

uint16 MT_CurrKp;          // 电机电流比例增益
uint16 MT_CurrTi;          // 电机电流积分
} MotorPara;

boolean InitMotorParam(uint16 MotorSN);

#endif /* ASW_MOTORPARA_H_ */
