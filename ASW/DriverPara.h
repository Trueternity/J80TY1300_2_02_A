/*
 * DriverPara.h
 *
 *  Created on: 2020年9月19日
 *      Author: ZGY
 */
//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: DriverPara.h

// 文件版本: 1.0

// 文件描述: 本文包含电机参数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.09.19--初始发布
//***************************************************************************
#ifndef ASW_DRIVERPARA_H_
#define ASW_DRIVERPARA_H_

#include "Platform_Types.h"


#define  I_BASE_I_BASE_3  (7500)/////电流基值：50A 7500==50*50*3

typedef struct DriverParam_DEF {
uint16 OEM_DriverSN;          // 驱动器型号

uint16 OEM_RateHighVolt;      // 驱动额定高压电压0.1V
uint16 OEM_RHVAdcVolt;        // 驱动额定高压电压对应ADC输入电压0.001V
                              // 矫正值

uint16 OEM_RateLowVolt;       // 驱动额定低压电压 0.1V
uint16 OEM_RLVAdcVolt;        // 驱动额定低压电压对应ADC输入电压0.001V
                              // 矫正值

uint16 OEM_RateCurrent;       // 驱动器额定电流 0.01A
uint16 OEM_RCAdcVolt;         // 驱动器额定电流对应电压(除去中心点) 0.001V
                              // 矫正值

uint16 OEM_MaxCurrent;        // 驱动器最大电流 0.01A

uint16 OEM_DriverTempSnrType; // 驱动器温度传感器选型
uint16 OEM_MotorTempSnrType;  // 电机温度传感器选型

uint16 OEM_CarrWareFreq;      // 驱动器默认载波频率 Hz

uint16 OEM_PwmDeadTime;       // 死区时间: 0.01us

uint16 OEM_OverVoltPoint;     // 驱动器过压点 0.1V
uint16 OEM_LowVoltPoint;      // 驱动器欠压点  0.1V

uint16 OEM_OverCurrentPoint;  // 驱动器过电流点
uint16 OEM_DefaultMotorSN;    // 默认电机型号
} DriverPara;

typedef struct DriverPURatio_DEF {
    uint16 k_Curr;            // 电压转换系数: IQ10
    uint16 k_Volt;            // 电流转换系数： IQ10
}DriverPerUintRatio;

boolean InitDriverParam(uint16 DriverSN);


#endif /* ASW_DRIVERPARA_H_ */
