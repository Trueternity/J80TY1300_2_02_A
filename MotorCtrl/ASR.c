//**********************************************************************
//*                       基本信息
//* 重庆大学电气工程学院 版权所有（C）All rights reserved.
//*
//* 文件名称: ASR.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 当前版本: V0.2
//* 摘    要: DSP2812 速度环PI计算
//**********************************************************************

//**********************************************************************
//----------------------------------版本记录-----------------------------
//* V0.1--ZXF-2020.10.16--创建文件
//* V0.2--LYF-2020.10.30--增加速度斜坡函数SpeedRamp()
//* V0.3--LYF-2020.11.14--增加积分项清除条件，在设置Ki之前不进行误差积分
//**********************************************************************
//**********************************************************************
//*                        注释
//*
//**********************************************************************
#include "GlobalVarible.h"
#include "GPIO.h"
#include "ASR.h"

#pragma CODE_SECTION(StartASR, "ramfuncs");
#pragma CODE_SECTION(CalcASR_PI, "ramfuncs");
// 在DriverPara.c中定义
extern sint16 g_AsrKp_Sensor;  //有感kp，特别注意Kp为IQ13  范围-4 t0 +4
extern sint16 g_AsrKi_Sensor;  //有感ki，特别注意Ki为IQ13  范围-4 to +4
//extern sint16 g_AsrKp_Sensorless;  //无感kp，特别注意Kp为IQ13  范围-4 t0 +4
//extern sint16 g_AsrKi_Sensorless;  //无感ki，特别注意Ki为IQ13  范围-4 to +4
//sint16 g_AsrKp_Sensorless;  //无感kp，特别注意Kp为IQ13  范围-4 t0 +4
//sint16 g_AsrKi_Sensorless;  //无感ki，特别注意Ki为IQ13  范围-4 to +4

extern sint16 g_AsrOutMax;  //速度环输出电流最大值（IQ13）
extern sint16 g_AsrOutMin;  //速度环输出电流最小值（IQ13）
extern sint32 g_AsrIntgMax;  //速度环误差积分上限值（IQ14）
extern sint32 g_AsrIntgMin;  //速度环误差积分下限值（IQ14）


/***********************************************************************
* 函 数 名   : CalcASR_PI()
*
* 功能描述 : 速度环PI计算
* 输入        : 速度结构体
* 返回        ：   无
*
* 函数说明 ：注意PI中IQ格式，Kp为IQ10，Ki为IQ15，输入参数（速度）为IQ14，输出（电流）为IQ13；
*          注意输入参数为Sint16，输出为Sint16，中间计算变量为Sint32；
*          公式：比例项
*                        Ip = Err*Kp； Ip限幅为 (Outmin,Outmax);
*               积分项
*                        误差累加 IntgErr = IntgErr +Err;
*                        IntgErr积分限幅 (IntgErrMin,IntgErrMax);
*                        积分项 Ii = IntgErr*Ki;
*               计算结果    I1 = Ip + Ii;
*                        I1限幅 Uout (Outmin,Outmax);
***********************************************************************/

void CalcASR_PI(ASR_PI_STRUCT *p, uint16 Intg_Flg)
{
//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    // 计算误差=参考-反馈(IQ0)
    p->ASR_Err = p->Speed_Ramp - p->Speed_Fdb;
    //误差积分（IQ0）= 误差累加
//    if(0 == Intg_Flg)
//    {
//        p->ASR_IntgErr = p->ASR_IntgErr - p->ASR_Err;
//    }
//    else
//    {
        p->ASR_IntgErr = p->ASR_IntgErr + p->ASR_Err;
//    }

    // 误差积分限幅(Intgmin,Intgmax) (IQ15)
    if (p->ASR_IntgErr > p->ASR_IntgMax)
        {
           p->ASR_IntgErr = p->ASR_IntgMax;
        }
    else if(p->ASR_IntgErr < p->ASR_IntgMin)
        {
            p->ASR_IntgErr = p->ASR_IntgMin;
        }
    //在Ki设置前清除积分项
    if(p->ASR_Ki == 0)
    {
        p->ASR_IntgErr = 0;
    }
    //计算d轴积分项Ii IQ(IQ13) = IntgErr(IQ0) * Ki(IQ13) * Ts
    //                        = IntgErr(IQ0) * Ki(IQ19) >> 10 >> 2
    p->ASR_Ii = ( (sint32)p->ASR_Ki * (sint32)p->ASR_IntgErr ) >> 16;

//---------------------------------------------------------------------
//------PID计算比例项输出------------------------------------------------
//---------------------------------------------------------------------
    //计算比例项Up  Ip(IQ13) = Err(IQ0) * Kp(IQ19);
    p->ASR_Ip = ( ((sint32)p->ASR_Err) * ((sint32)p->ASR_Kp) ) >> 6;

    // 比例项限幅为(Outmax,Outmin) (IQ15)
    if (p->ASR_Ip >= p->ASR_OutMax)
        {
             p->ASR_Ip = p->ASR_OutMax;
             p->ASR_IntgErr = 0;
        }
    if (p->ASR_Ip <= p->ASR_OutMin)
        {
            p->ASR_Ip = p->ASR_OutMin;
            p->ASR_IntgErr = 0;
        }

//---------------------------------------------------------------------
//------PID计算输出------------------------------------------------
//---------------------------------------------------------------------
    //输出（IQ13） = 积分项（IQ13）+ 比例项（IQ13）
    p->ASR_I1 = (p->ASR_Ii + p->ASR_Ip) ;

    //输出限幅为(Outmax,Outmin) (IQ15)
    if(p->ASR_I1 > p->ASR_OutMax)
        {
//            p->ASR_I1 = p->ASR_OutMax;
//            p->ASR_IntgErr = (sint32)(((sint64)(p->ASR_I1 - p->ASR_Ip) << 10)/p->ASR_Ki);
            p->ASR_PidOut = (sint16)p->ASR_OutMax;
        }
    else if(p->ASR_I1 < p->ASR_OutMin)
        {
//            p->ASR_I1 = p->ASR_OutMin;
//            p->ASR_IntgErr = (sint32)(((sint64)(p->ASR_I1 - p->ASR_Ip) << 10)/p->ASR_Ki);
            p->ASR_PidOut =(sint16)p->ASR_OutMin;
        }
    else
        {
           p->ASR_PidOut = ((sint16)p->ASR_I1) ;
        }
}


/***********************************************************************
* 函数名:InitASR_Param
*
* 功能描述:完成电流环参数的初始化
*
* 输入参数1: ASR_PI_STRUCT *p     速度环结构体
*
* 返回值: 无
*
* 函数说明:
*
***********************************************************************/
void InitASR_Param(ASR_PI_STRUCT *p)
{
    switch(LEVEL)
    {
    case SENSORFOC:
        // 有传感器参数
        p->ASR_Kp = g_AsrKp_Sensor;
        p->ASR_Ki = g_AsrKi_Sensor;
        break;
    case SENSORLESSFOC:
    //     无传感器参数
        p->ASR_Kp = g_AsrKp_Sensorless;
        p->ASR_Ki = g_AsrKi_Sensorless;
        break;
    default:
        p->ASR_Kp = 0;
        p->ASR_Ki = 0;
        break;
    }

    // 限制PI输出最大值为电机额定电流
    p->ASR_OutMax = g_AsrOutMax;
    // 限制PI输出最小值
    p->ASR_OutMin = g_AsrOutMin;

    //根据PI输出计算积分项限幅
    if(p->ASR_Ki)
    {
        p->ASR_IntgMax = (sint64)(((p->ASR_OutMax << 10) / p->ASR_Ki) << 6) ;
    }
    else
    {
      p->ASR_IntgMax = 0;
    }
    p->ASR_IntgMin = -p->ASR_IntgMax;

}



/***********************************************************************
* 函数名:ClearACR_Param
*
* 功能描述:完成速度环参数的赋值
*
* 输入参数1: ASR_PI_STRUCT *p     速度环结构体
*
* 返回值: 无
*
* 函数说明: 在开始电流环之前对参数的清零（重复启动时需要）
*          对PI参数赋值
***********************************************************************/
void ClearASR_Param(ASR_PI_STRUCT *p)
{

    AcrPI_Q.I_Ref = 0;
    AcrPI_D.I_Ref = 0;

    // 计算误差清零
    p->ASR_Err = 0;
    // 误差累积清零
    p->ASR_IntgErr = 0;
    // 速度斜坡清零
    p->Speed_Ramp = 0;
    // 速度给定清零
    p->Speed_Ref = 0;
    //速度反馈清零
    p->Speed_Fdb = 0;

}

/***********************************************************************
* 函数名:StartASR
*
* 功能描述:完成电流环计算
*
* 输入参数1: sint16 *speed     速度
*
* 返回值: 无
*
* 函数说明: 输入参数暂时定为输入速度，ASR仅包含速度反馈至电流给定
*          待检测函数功能
*          待检测函数耗时
***********************************************************************/
void StartASR(sint16 speed, uint16 flg)
{
    AsrPI.Speed_Fdb = speed;

    CalcASR_PI(&AsrPI, flg);

}

/***********************************************************************
* 函数名:SpeedRamp()
*
* 功能描述:速度给定斜坡函数
*
* 输入参数1: sint16 *speed     速度
*
* 返回值: 无
*
* 函数说明: 输入参数暂时定为输入速度，ASR仅包含速度反馈至电流给定
*          待检测函数功能
*          待检测函数耗时
***********************************************************************/
void SpeedRamp(sint16 speed_ref, sint16 *spd_ramp)
{
    sint16 spd_step = 1;
    if((speed_ref - (*spd_ramp)) >= spd_step)
    {
        *spd_ramp = (*spd_ramp) + spd_step;
    }
    else if(((*spd_ramp) - speed_ref) > spd_step)
    {
        *spd_ramp = (*spd_ramp) - spd_step;
    }
    else
    {
        *spd_ramp = speed_ref;
    }
}


//--------------------------end of file -------------------

