//**********************************************************************
//*                       基本信息
//* 重庆大学电气工程学院 版权所有（C）All rights reserved.
//*
//* 文件名称: SMO.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 当前版本: V0.1
//* 摘    要: DSP2812 计算数据相关宏定义(速度环中数据结构体)
//**********************************************************************
//**********************************************************************
//*                       版本管理
//* V0.1--ZXF--2020.10.16--创建文件
//**********************************************************************
//**********************************************************************
//                         注释
//*
//**********************************************************************

#ifndef MOTORCTRL_SMO_H_
#define MOTORCTRL_SMO_H_


#include "GlobalVarible.h"
#include "GPIO.h"


typedef struct SMO_STRUCT_DEF{
    //输入参数
    sint16 SmoIalpha;           // alpha轴电流值 (IQ13)
    sint16 SmoIbeta;            // beta轴电流值(IQ13)
    sint16 SmoUalpha;           // alpha轴电压值(IQ14)
    sint16 SmoUbeta;            // beta 轴电压值(IQ14)

    //输出参数
    sint16 SmoEUalpha;         //滑模面估算的(滤波后)alpha轴电压值(IQ14)
    sint16 SmoEUbeta;          //滑模面估算的(滤波后)beta轴电压值(IQ14)

    //滑模内部变量
    sint16 SmoEIalpha;         //滑模观测的alpha轴电流值 (IQ13)
    sint16 SmoEIbeta;          //滑模观测的beta轴电流值 (IQ13)
    sint16 SmoEZalpha;         //滑模面产生的校正因子(未滤波)alpha轴电压值(IQ14)
    sint16 SmoEZbeta;          //滑模面产生的校正因子(未滤波)beta轴电压值(IQ14)

    sint16 Smo_G;              //SMO增益G(IQ13)  1/R(1-e^(-R/Lm*Ts))
    sint16 Smo_F;              //SMO增益F(IQ13)  e^(-R/Lm*Ts)
    sint16 Smo_Ksw;            //SMO增益  (IQ14)  符号函数的增益

    sint16 SmoVol_a;           //参数  反电动势滤波器参数(Q15)
    sint16 SmoVol_fc;          //参数  反电动势滤波器截止频率(Q0)

}SMO_STRUCT;

#define SMO_CONST_DEFAULTS {0,0,0,0,\
                            0,0,\
                            0,0,0,0,\
                            0,0,0,\
                            0,0,\
                            } //输出化参数

typedef struct PLL_STRUCT_DEF{
    //输入参数
    sint16 SmoEUalpha;         //滑模面估算的(滤波后)alpha轴电压值(IQ14)
    sint16 SmoEUbeta;          //滑模面估算的(滤波后)beta轴电压值(IQ14)

    //输出参数
    sint16 PllTheta;          //锁相环估算的电角度(IQ15)
    sint16 PllEThetaOut;      //锁相环估算的补偿后的电角度(IQ15)
    sint16 PllESpeed;         //锁相环估算的电角速度(IQ0)
    sint16 PllESpeed_M;       //锁相环估算的机械转速(rpm)(IQ0)

    //内部变量
    sint16 PLL_Kp;           //SMO锁相环(IQ5) 锁相环中的KP
    sint16 PLL_Ki;           //SMO锁相环(IQ5) 锁相环中的KI
    sint32 PLL_SpeedP;       //速度输出比例项(IQ14)
    sint32 PLL_SpeedI;       //速度输出积分项(IQ14)
    sint32 PLL_IntgErr;      //误差累积(IQ14)
    sint32 PLL_IntgMax;      //误差积分上限值(IQ14)
    sint32 PLL_IntgMin;      //误差积分下限值(IQ14)
    sint32 PLL_Speed1;       //未经饱和限制的速度输出
    sint16 PLL_SpeedPidOut;
    sint32 PLL_SpeedOutMax;  //速度输出上限值(IQ14)
    sint32 PLL_SpeedOutMin;  //速度输出下限制(IQ14)



    sint16 PllSpd_a;         //参数  速度滤波器参数(Q15)

}PLL_STRUCT;

#define PLL_CONST_DEFAULTS {0,0,\
                            0,0,0,0,\
                            0,0,0,0,0,\
                            0,0,0,0,0,\
                            0,\
                            } //输出化参数

sint16 SignFcn(sint16 data);
sint16 SlopeFcn(sint16 data, sint16 error_set);

void SmoCalc(SMO_STRUCT *p);
void InitSMO_Param(SMO_STRUCT *p);
void InitPLL_Param(PLL_STRUCT *p);
void ClearPLL_Param(PLL_STRUCT *p);
void PllCalc(PLL_STRUCT *p);
#endif /* MOTORCTRL_SMO_H_ */
