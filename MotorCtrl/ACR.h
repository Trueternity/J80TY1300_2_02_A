//**********************************************************************
//*                       基本信息
//* 重庆大学电气工程学院 版权所有（C）All rights reserved.
//*
//* 文件名称: ACR.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 当前版本: V0.3
//* 摘    要: DSP2812 电流环PI计算数据相关宏定义(电流环中数据结构体)
//**********************************************************************
//**********************************************************************
//*                       版本管理
//* V0.1--2020.09.11--创建文件
//* V0.2--2020.09.11--增加InitACR_Param,初始化ACR的PI参数
//* V0.3--2020.10.14--修改Ki为IQ13格式
//*                   重写电流环结构体，采用d轴和q轴共用一个结构体，更新注释
//* V0.4--2020.11.03--增加初始角度定位函数
//* V0.5--2020.11.05--增加无传感器函数
//**********************************************************************
//**********************************************************************
//                         注释
//*
//**********************************************************************
#ifndef MOTORCTRL_ACR_H_
#define MOTORCTRL_ACR_H_

#include "Platform_types.h"
#include "DriverPara.h"
#include "MotorPara.h"
#include "ADC.h"
#include "PWM.h"
#include "CalcSpeed.h"


typedef struct ACR_PI_DEF {

    sint16 I_Ref;     //d轴或q轴电流参考（IQ13）
    sint16 I_Fdb;     //d轴或q轴电流反馈（ IQ13）

    //PID 参数
    sint16 ACR_Kp;  //特别注意Kp为IQ5  范围-1024 t0 +1024
    sint16 ACR_Ki;  //特别注意Ki为IQ5  范围-1024 to +1024

    //PID内部变量
    sint16 ACR_Err;        //d轴或q轴给定和参考之差 IQ13
    sint32 ACR_Up;         //d轴或q轴PID比例项 IQ14
    sint32 ACR_Ui;         //d轴或q轴PID积分项 IQ14
    sint32 ACR_IntgErr;    //d轴或q轴误差累积 IQ13
    sint32 ACR_IntgMax;    //d轴或q轴误差积分上限值 IQ13
    sint32 ACR_IntgMin;    //d轴或q轴误差积分下限值 IQ13

    sint32 ACR_U1;         // d轴或q轴PID没有饱和限幅的输出 IQ14
    // d轴输出上限值(IQ14): 0.1*Udmax = 0.1*We*iq*Lq
    sint32 ACR_OutMax;
    // d轴输出下限值(IQ14): -0.1*Udmax = -0.1*We*iq*Lq
    sint32 ACR_OutMin;

    sint16 ACR_PidOut;   // d轴或q轴PID输出  IQ14

    uint16 ACR_Satu_Flg;  //电流环输出饱和标志位，饱和时为0，不饱和时为1
}ACR_PI_STRUCT;

#define ACRPI_CONST_DEFAULTS {0,0,\
                              0,0,\
                              0,0,0,0,0,0,\
                              0,0,0,0,\
                              1\
                               } //输出化参数

typedef struct WD_PI_DEF {

    sint16 WD_Ref;     //d轴或q轴电流参考（IQ13）
    sint16 WD_Fdb;     //d轴或q轴电流反馈（ IQ13）

    //PID 参数
    sint16 WD_Kp;  //特别注意Kp为IQ5  范围-1024 t0 +1024
    sint16 WD_Ki;  //特别注意Ki为IQ5  范围-1024 to +1024

    //PID内部变量
    sint16 WD_Err;        //d轴或q轴给定和参考之差 IQ13
    sint32 WD_Up;         //d轴或q轴PID比例项 IQ14
    sint32 WD_Ui;         //d轴或q轴PID积分项 IQ14
    sint32 WD_IntgErr;    //d轴或q轴误差累积 IQ13
    sint32 WD_IntgMax;    //d轴或q轴误差积分上限值 IQ13
    sint32 WD_IntgMin;    //d轴或q轴误差积分下限值 IQ13

    sint32 WD_U1;         // d轴或q轴PID没有饱和限幅的输出 IQ14
    // d轴输出上限值(IQ14): 0.1*Udmax = 0.1*We*iq*Lq
    sint32 WD_OutMax;
    // d轴输出下限值(IQ14): -0.1*Udmax = -0.1*We*iq*Lq
    sint32 WD_OutMin;

    sint16 WD_PidOut;   // d轴或q轴PID输出  IQ14

    uint16 WD_Satu_Flg;  //电流环输出饱和标志位，饱和时为0，不饱和时为1
}WD_PI_STRUCT;

#define WDPI_CONST_DEFAULTS {0,0,\
                              0,0,\
                              0,0,0,0,0,0,\
                              0,0,0,0,\
                              1\
                               } //输出化参数


/***********************************************************************
* 函 数 名   : Calc_ACR_PI()
*
* 功能描述 : 电流环PI计算
*
* 输入参数1: ACR_PI_STRUCT *p     电流环结构体变量地址
*
* 返回        ：   无
*
* 函数说明 ：注意PI中IQ格式，Kp为IQ10，Ki为IQ15，输入参数为IQ13，输出为IQ14；
*          注意输入参数为Sint16，输出为Sint16，中间计算变量为Sint32；
*          公式：比例项
*                        Up = Err*Kp； Up限幅为 (Outmin,Outmax);
*               积分项
*                        误差累加 IntgErr = IntgErr +Err;
*                        IntgErr积分限幅 (IntgErrMin,IntgErrMax);
*                        积分项 Ui = IntgErr*Ki;
*               计算结果    U1 = Up + Ui;
*                        U1限幅 Uout (Outmin,Outmax);
***********************************************************************/
void CalcACR_PI(ACR_PI_STRUCT *p);

void CalcWD_PI(WD_PI_STRUCT *p);
/***********************************************************************
* 函数名:InitACR_Param_D
*
* 功能描述:完成电流环D轴参数的初始化
*
* 输入参数1: ACR_PI_STRUCT *p      电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: IdOutMax = 10% * UdMax
*        IqOutmax = UqMax
*        UdMax    = We*Iq*Lq
*        UqMax    = Udc/sqrt(3)
***********************************************************************/
void InitACR_Param_D(ACR_PI_STRUCT *p);

/***********************************************************************
* 函数名:InitACR_Param_Q
*
* 功能描述:完成电流环Q轴参数的初始化
*
* 输入参数1: ACR_PI_STRUCT *p      电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: IdOutMax = 10% * UdMax
*        IqOutmax = UqMax
*        UdMax    = We*Iq*Lq
*        UqMax    = Udc/sqrt(3)
***********************************************************************/
void InitACR_Param_Q(ACR_PI_STRUCT *p);
void InitWD_Param(WD_PI_STRUCT *p);

/***********************************************************************
* 函数名:StartACR
*
* 功能描述:完成电流环计算
*
* 输入参数1: ADCSAMPLE_STRUCT *p     电流采样结构体变量地址
*
* 返回值: 无
*
* 函数说明: 待检测函数功能
*        待检测函数耗时
***********************************************************************/
void StartACR(ADCSAMPLE_STRUCT *p);

/***********************************************************************
* 函数名:ClearACR_Param
*
* 功能描述:完成电流环参数的赋值
*
* 输入参数1: CURRENT_STRUCT *p     电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: 在开始电流环之前对参数的清零（重复启动时需要）
*          对PI参数赋值
***********************************************************************/
void ClearACR_Param(ACR_PI_STRUCT *p);
void ClearWD_Param(WD_PI_STRUCT *p);

/***********************************************************************
* 函数名:FeedforwardACR
*
* 功能描述:电流前馈计算
*
* 输入参数1: ACR_PI_STRUCT *pD     D轴ACR结构体变量地址
* 输入参数2: ACR_PI_STRUCT *pQ     Q轴ACR结构体变量地址
*
* 返回值: 无
*
* 函数说明: Ud = Ud0 - We * Lq * iq
*        Uq = Uq0 + (We * Ld + ψf) * id
***********************************************************************/
void FeedforwardACR(ACR_PI_STRUCT *pD, ACR_PI_STRUCT *pQ, sint16 Udc10);
/***********************************************************************
* 函数名:StartVF
*
* 功能描述:启动VF控制计算
*
* 输入参数1: 无
*
* 返回值: 无
*
* 函数说明: 待检测函数功能
*        待检测函数耗时
***********************************************************************/
void StartVF(void);

/***********************************************************************
* 函数名:StartIF
*
* 功能描述:启动IF控制计算
*
* 输入参数1: ADCSAMPLE_STRUCT *p     电流采样结构体变量地址
*
* 返回值: 无
*
* 函数说明: 待检测函数功能
*        待检测函数耗时
***********************************************************************/
void StartIF(ADCSAMPLE_STRUCT *p);


void StartSensorless(void);

/***********************************************************************
* 函数名:ThetaLocation
*
* 功能描述:初始角度定位
*
* 输入参数1: Udref 定位给定的d轴电压
*
* 返回值: 无
*
* 函数说明: 使用六步换向定位
*        每次扇区定位停留500ms
*        定位完成后Udref将会 清零
***********************************************************************/
void ThetaLocation(sint16 Udref);

extern sint16 g_Posif;
extern sint16 g_StatInductQ;
extern sint16 g_StatInductD;
extern sint16 g_Ud;
extern sint16 g_Uq;


/***********************************************************************
* 函数名:RecordAcrControl
*
* 功能描述:记录控制过程参数
*
* 输入参数1: ParNum过程参数编号
* 停止记录：              0x00
* 开始记录Q轴电流反馈：  0x01
* 开始记录D轴电流反馈：  0x02
* 静止坐标系Q轴电压反馈：0x03
* 静止坐标系D轴电压反馈：0x04
* 旋转坐标系Q轴电压反馈：0x05
* 旋转坐标系D轴电压反馈：0x06
* 开始记录角度补偿：      0x07
* 返回值: 完成标识
*
* 函数说明:
***********************************************************************/
#if DEBUG_EN
void RecordAcrControl(uint16 ParNum);
#endif
#endif /* MOTORCTRL_ACR_H_ */

//--------------------------end of file -------------------
