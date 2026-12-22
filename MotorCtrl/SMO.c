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

#include "GlobalVarible.h"
#include "GPIO.h"
#include "SMO.h"
#include "Math_func.h"
#pragma CODE_SECTION(SmoCalc, "ramfuncs");
#pragma CODE_SECTION(PllCalc, "ramfuncs");
//uint16 SmoVS_temp = 0;
//extern uint16 LowVolFlag;
//sint16 test0003 = 0;
//sint16 test0004 = 0;

//符号函数sign，输出Q14
sint16 SignFcn(sint16 data)
{
    if (data >= 0)
    {
        return 16384;
    } 
    else
    {
        return -16384;
    }
}
//符号函数（斜坡）sign，输出Q14
sint16 SlopeFcn(sint16 data, sint16 error_set)
{
    if(Abs(data) < error_set)
    {
        return (sint16)(((sint32)data << 14) / error_set);
    }
    else
    {
        if (data >= 0)
        {
            return 16384;
        }
        else
        {
            return -16384;
        }
    }
}

void SmoCalc(SMO_STRUCT *p)
{

    p->SmoEIalpha = (sint16) ( (((sint32)p->Smo_F * (sint32)p->SmoEIalpha)>>13)
                             + (((sint32)p->Smo_G * (sint32)(p->SmoUalpha - p->SmoEZalpha - p->SmoEUalpha))>>14));
    p->SmoEIbeta = (sint16)( (((sint32)p->Smo_F * (sint32)p->SmoEIbeta)>>13)
                           + (((sint32)p->Smo_G * (sint32)(p->SmoUbeta - p->SmoEZbeta - p->SmoEUbeta))>>14));

    //    //符号函数（无斜坡）
//    p->SmoEZalpha = (sint16)(((sint32)SignFcn(p->SmoEIalpha - p->SmoIalpha) * p->Smo_Ksw) >> 14);
//    p->SmoEZbeta  = (sint16)(((sint32)SignFcn(p->SmoEIbeta - p->SmoIbeta) * p->Smo_Ksw) >> 14);
    //符号函数（有斜坡）*****************偏移值为Q13格式，偏移范围为0-8192，按照偏移超过0.1进入饱和，选取819参数
    p->SmoEZalpha = (sint16)(((sint32)SlopeFcn((p->SmoEIalpha - p->SmoIalpha),IQ13(0.01)) * p->Smo_Ksw) >> 14);
    p->SmoEZbeta  = (sint16)(((sint32)SlopeFcn((p->SmoEIbeta - p->SmoIbeta),IQ13(0.01)) * p->Smo_Ksw) >> 14);
 //   if(LowVolFlag)
 //   {
 //       p->SmoEUalpha = RCFilter(p->SmoEZalpha, p->SmoEUalpha, tempSmoVol_a);   //参数20
 //       p->SmoEUbeta  = RCFilter(p->SmoEZbeta, p->SmoEUbeta, tempSmoVol_a);
 //   }
 //   else
 //   {
        p->SmoEUalpha = RCFilter(p->SmoEZalpha, p->SmoEUalpha, p->SmoVol_a);     //参数10
        p->SmoEUbeta  = RCFilter(p->SmoEZbeta, p->SmoEUbeta, p->SmoVol_a);
  //  }
}

void InitSMO_Param(SMO_STRUCT *p)
{
     p->Smo_F = g_SMO_F;     //e^(-R/Lm*Ts) (IQ13)
     p->Smo_G = g_SMO_G;     //(1/R)*(1-e^(-R/Lm*Ts)) (IQ14)
     p->Smo_Ksw = g_SMO_Ksw;   //SMO中符号函数增益 (IQ14)，暂定0.5
     p->SmoVol_fc = 100;  //反电动势滤波器截止频率 (IQ0)  30
     p->SmoVol_a = CalcFilterCoef(p->SmoVol_fc, (sint16)pDRVParam->OEM_CarrWareFreq);  //计算RC滤波器迭代系数
  //   tempSmoVol_a = CalcFilterCoef(25, (sint16)pDRVParam->OEM_CarrWareFreq);
}

void InitPLL_Param(PLL_STRUCT *p)
{
    p->PLL_Kp = g_PllKp;              //SMO锁相环(IQ5) 锁相环中的KP
    p->PLL_Ki = g_PllKi;                //SMO锁相环(IQ5) 锁相环中的KI
    p->PllTheta = 0;               //锁相环估算的电角度(IQ14)
    // TODO
    p->PLL_SpeedOutMax = 15000;    //速度输出上限值(IQ14)
    p->PLL_SpeedOutMin = -15000;   //速度输出下限值(IQ14)
    //根据输出限幅设置积分限幅
    if(0 < p->PLL_Ki)
    {
        p->PLL_IntgMax = (sint32)(((sint64)p->PLL_SpeedOutMax << 19) / p->PLL_Ki);
    }
    else
    {
        p->PLL_IntgMax = 0;
    }
    p->PLL_IntgMin = -p->PLL_IntgMax;
    p->PllSpd_a = CalcFilterCoef(100, 20000);    //计算速度滤波器参数(IQ15)
}

void ClearPLL_Param(PLL_STRUCT *p)
{
    p->PllTheta = 0;           //锁相环估算的电角度(IQ14)
    p->PLL_IntgErr = 0;        //SMO锁相环(IQ14) 锁相环中的积分项
    p->PLL_SpeedI = 0;
    p->PLL_Speed1 = 0;
    p->PLL_SpeedPidOut = 0;
    p->PllESpeed = 0;
    p->PllESpeed_M = 0;
}

void PllCalc(PLL_STRUCT *p)
{
    sint16 PLL_Uab = 0;      //锁相环PID之前，归一化的参数(IQ14)
    sint16 temperary = 0;
    //锁相环计算角度
    PLL_Uab = (sint16)(  (- (sint32)p->SmoEUalpha * (sint32)Cos(p->PllTheta)
                          - (sint32)p->SmoEUbeta  * (sint32)Sin(p->PllTheta))
                          / Norm(p->SmoEUalpha,p->SmoEUbeta) );

//TODO
//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    //误差积分（IQ14）= 误差累加
    p->PLL_IntgErr = p->PLL_IntgErr + PLL_Uab;

    // 误差积分限幅(Intgmin,Intgmax) (IQ14)
    if (p->PLL_IntgErr > p->PLL_IntgMax)
        {
           p->PLL_IntgErr = p->PLL_IntgMax;
        }
    else if(p->PLL_IntgErr < p->PLL_IntgMin)
        {
            p->PLL_IntgErr = p->PLL_IntgMin;
        }
    //计算d轴积分项Ui IQ(IQ0) = IntgErr(IQ14) * Ki(IQ5) >> 19
    p->PLL_SpeedI = ( (sint64)p->PLL_Ki * (sint64)p->PLL_IntgErr ) >> 19 ;

//---------------------------------------------------------------------
//------PID计算比例项输出------------------------------------------------
//---------------------------------------------------------------------
    //计算比例项Speedp(IQ0) = input(IQ14) * Kp(IQ5) >> 19;
    p->PLL_SpeedP = ( ((sint32)PLL_Uab) * ((sint32)p->PLL_Kp) ) >> 19;

    // 比例项限幅为(Outmax,Outmin) (IQ0)
    if (p->PLL_SpeedP >= p->PLL_SpeedOutMax)
        {
         p->PLL_SpeedP = p->PLL_SpeedOutMax;
         p->PLL_IntgErr = 0;
        }
    if (p->PLL_SpeedP <= p->PLL_SpeedOutMin)
        {
        p->PLL_SpeedP = p->PLL_SpeedOutMin;
        p->PLL_IntgErr = 0;
        }

//---------------------------------------------------------------------
//------PID计算输出------------------------------------------------
//---------------------------------------------------------------------
    //输出（IQ0） = 积分项（IQ0）+ 比例项（IQ0）
    p->PLL_Speed1 = (p->PLL_SpeedP + p->PLL_SpeedI);

    temperary = p->PLL_SpeedPidOut; //保留上一次的计算结果
    //输出限幅为(Outmax,Outmin) (IQ0)
    if(p->PLL_Speed1 > p->PLL_SpeedOutMax)
        {
            p->PLL_SpeedPidOut = (sint16)p->PLL_SpeedOutMax;
        }
    else if(p->PLL_Speed1 < p->PLL_SpeedOutMin)
        {
            p->PLL_SpeedPidOut =(sint16)p->PLL_SpeedOutMin;
        }
    else
        {
           p->PLL_SpeedPidOut = (sint16)p->PLL_Speed1;
        }
//TODO
//    p->PllTheta = p->PllTheta + ((p->PLL_SpeedPidOut + temperary)/20000)<<15;
    p->PllTheta = p->PllTheta + (sint16)( ((sint32)(p->PLL_SpeedPidOut + temperary)*267)>>10 );//转速的单位是弧度每秒，534==（转速平均值*（1/10000）/2Π）*65536*1024
    //速度滤波
    p->PllESpeed = RCFilter(p->PLL_SpeedPidOut, p->PllESpeed, p->PllSpd_a);
    p->PllESpeed_M = (sint16)((((sint32)p->PllESpeed * 19557) >> 11) / pMTParam->MT_PolePairs);

}

