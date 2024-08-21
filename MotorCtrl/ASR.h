//**********************************************************************
//*                       基本信息
//* 重庆大学电气工程学院 版权所有（C）All rights reserved.
//*
//* 文件名称: ASR.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 当前版本: V0.2
//* 摘    要: DSP2812 速度环PI计算数据相关宏定义(速度环中数据结构体)
//**********************************************************************
//**********************************************************************
//*                       版本管理
//* V0.1--ZXF-2020.10.16--创建文件
//* V0.2--LYF-2020.10.30--增加速度斜坡函数SpeedRamp()
//**********************************************************************
//**********************************************************************
//                         注释
//*
//**********************************************************************

#ifndef MOTORCTRL_ASR_H_
#define MOTORCTRL_ASR_H_

#include "Platform_types.h"
#include "DriverPara.h"
#include "MotorPara.h"
#include "ADC.h"
#include "GlobalVarible.h"



typedef struct ASR_PI_DEF {

    sint16 Speed_Ref;     //速度参考  标幺（IQ0） 范围-32768 to +32767
    sint16 Speed_Ramp;    //速度斜坡给定  标幺（IQ0） 范围-32768 to +32767
    sint16 Speed_Fdb;     //速度反馈  标幺（IQ0） 范围-32768 to +32767

    //PID 参数
    sint16 ASR_Kp;  //特别注意Kp为IQ13  范围-4 t0 +4
    sint16 ASR_Ki;  //特别注意Ki为IQ13  范围-4 t0 +4

    //PID内部变量
    sint16 ASR_Err;        //速度给定和参考之差 IQ0
    sint32 ASR_Ip;         //速度环输出PID比例项 IQ15
    sint32 ASR_Ii;         //速度环输出PID积分项 IQ15
    sint32 ASR_IntgErr;    //速度环误差累积 IQ0
    sint32 ASR_IntgMax;    //速度环误差积分上限值 IQ0
    sint32 ASR_IntgMin;    //速度环误差积分下限值 IQ0

    sint32 ASR_I1;         // 速度环PID没有饱和限幅的输出 IQ15
    // 速度环输出上限值(IQ13):
    sint32 ASR_OutMax;
    // 速度环输出下限值(IQ13):
    sint32 ASR_OutMin;

    sint16 ASR_PidOut;   // 速度环PID输出  IQ13

}ASR_PI_STRUCT;

#define ASRPI_CONST_DEFAULTS {0,0,0,\
                              0,0,\
                              0,0,0,0,0,0,\
                              0,0,0,0,\
                               } //输出化参数


void CalcASR_PI(ASR_PI_STRUCT *p, uint16 Intg_Flg);

void InitASR_Param(ASR_PI_STRUCT *p);

void StartASR(sint16 speed, uint16 flg);

void ClearASR_Param(ASR_PI_STRUCT *p);

void SpeedRamp(sint16 speed_ref, sint16 *spd_ramp);


#endif /* MOTORCTRL_ASR_H_ */
