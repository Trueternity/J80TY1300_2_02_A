//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: SVPWM.h

// 文件版本: 1.0

// 文件描述: 本文件包含SVPWM

// 函数列表: CalcSVPWM(SvpwmStr *p)
//        InitSVPWM(SvpwmStr *p, sint16 PriodValue)

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明--2020.09.01--初始发布
// 1.1--张冠亚--2020.09.10--完成函数功能测试并修复SVPWM的1扇区的比较值分配问题
// 1.2--王益明--2020.09.19--增加窄脉冲处理部分，但有待完善
//                      --完成SVPWM测试，过调制功能有完善
//***************************************************************************

#include "SVPWM.h"

#define PERIODTIME        (100.0f)
#define NARROWPLUSTIME    (3.0f)
#pragma CODE_SECTION(CalcSVPWM, "ramfuncs");

#if 0
typedef struct SvpwmStr_DEF {
    sint16 Ualpha;      /* 输入的Alpha轴电压（已经过Udc电压矫正） */
    sint16 Ubeta;       /* 输入的Beta轴电压（已经过Udc电压矫正） */

    sint16 UPhsA;      /* A相电压  */
    sint16 UPhsB;      /* B相电压  */
    sint16 UPhsC;      /* C相电压 */

    sint16 Sector;       /* 计算的Sector值: = 1   0~60度°；
                                                            = 2  60~120；
                                                            = 3  120~180；
                                                            = 4  180~240；
                                                            = 5  240~300；
                                                            = 6  300~0；               */

    sint16 T0;
    sint16 T1;
    sint16 T2;

    uint16 CompValue1;
    uint16 CompValue2;
    uint16 CompValue3;
} SvpwmStr;
#endif

/*****************************************************************************
函 数 名: static void SwapValue(uint16 *px, uint16 *py)

函数描述: 完成数值调换

输入变量:
    变 量 名: uint16 *px, uint16 *py
    变量描述: 两个需要调换的变量
    变量类型: *p

返 回 值:
    无

函数耗时:

修改记录:
    1.0 王益明 2020.09.19  初始发布
****************************************************************************/
void SwapValue(uint16 *px, uint16 *py)
{
    uint16 temp = *py;
    *py = *px;
    *px = temp;
}

/*****************************************************************************
函 数 名: void InitSVPWM(SvpwmStr *p, sint16 PriodValue)

函数描述: 完成SVPWM的初始化

输入变量:
    变 量 名: SvpwmStr
    变量描述: SVPWM结构体
    变量类型: struct
输入变量:
    变 量 名: PriodValue
    变量描述: 周期值
    变量类型: sint16

返 回 值:
    无

函数耗时:

修改记录:
    1.0 王益明 2020.09.19  初始发布
****************************************************************************/
void InitSVPWM(SvpwmStr *p,
               sint16 PriodValue)
{

    p->PriodValue = PriodValue;
    p->NarrowPlusWidth = (uint16)(NARROWPLUSTIME * PriodValue * 2 / PERIODTIME);
}

/*****************************************************************************
函 数 名: void CalcSVPWM(SvpwmStr *p)

函数描述: 完成SVPWM算法

备    注:
    1 SVPWM在过调制后，3、4扇区压缩回来还存在问题
    2 窄脉冲处理在波形顶部和底部存在波形畸变，需进一步完善

输入变量:
    变 量 名: SvpwmStr
    变量描述: SVPWM相关结构体
    变量类型: struct

返 回 值:
    无

函数耗时:

修改记录:
    1.0 王益明 2020.09.01  初始发布
    1.1 张冠亚 2020.09.10  修改扇区1处的调换campare1和campare3的赋值顺序
    1.2 王益明 2020.09.19  增加窄脉冲处理
****************************************************************************/
void CalcSVPWM(SvpwmStr *p)
{
    sint16 Ualpha = p->Ualpha;
    sint16 Ubeta  = p->Ubeta;
	sint16 PriodValue = p->PriodValue; /* PWM周期寄存器数值 */
    uint16 Sector  = 0;
    sint32 time0, time1, time2, timeSum;

	sint16 CompValue1, CompValue2, CompValue3; /* 三相比较值  */

	
	sint32 UalphaMSqrt3    = ((sint32)Ualpha * 1774) >> 10;
	sint32 UalphaMSqrt3Abs = (UalphaMSqrt3 < 0) ? -UalphaMSqrt3 : UalphaMSqrt3;
	sint32 UbetaAbs        = (Ubeta < 0) ? -Ubeta : Ubeta;
    sint16 priodSubMaxplus = 0;
    sint16 minCompare, maxCompare, midCompare;

    /* 判断扇区 */
     if (UalphaMSqrt3Abs < UbetaAbs) // 2,5
     {
         if (Ubeta > 0)
         {
             Sector = 2;
         }

         else
         {
             Sector = 5;
         }
     }
     else
     {
         if (Ualpha > 0)  // 1,6
         {
             if (Ubeta >=0)
             {
                 Sector = 1;
             }
             else
             {
                 Sector = 6;
             }
         }
         else if (Ualpha < 0) // 3,4
         {
             if (Ubeta >=0)
             {
                 Sector = 3;
             }
             else
             {
                 Sector = 4;
             }
         }
         else // 0
         {
             Sector = 0;
         }
     }

    /* 根据扇区计算主矢量作用时间Time1、辅矢量作用时间Time2 */
	switch (Sector)
	{
	case 1:
		time1 = (UalphaMSqrt3 - (sint32)Ubeta)  >> 1;
		time2 = (sint32)Ubeta;
		break;

	case 2:
		time1 = (-UalphaMSqrt3 + (sint32)Ubeta) >> 1;
		time2 = (UalphaMSqrt3 + (sint32)Ubeta)  >> 1;
		break;

	case 3:
		time1 = (sint32)Ubeta;
		time2 = (-UalphaMSqrt3 - (sint32)Ubeta) >> 1;
		break;

	case 4:
		time1 = -(sint32)Ubeta;
		time2 = (-UalphaMSqrt3 + (sint32)Ubeta) >> 1;
		break;

	case 5:
		time1 = (-UalphaMSqrt3 - (sint32)Ubeta) >> 1;
		time2 = (UalphaMSqrt3 - (sint32)Ubeta)  >> 1;
		break;

	case 6:
		time1 = (UalphaMSqrt3 + (sint32)Ubeta)  >> 1;
		time2 = -(sint32)Ubeta;
		break;

	default:
		time1 = 0;
		time2 = 0;
		break;
	}

    /* 防止溢出 */ 
    time1 = (time1 * PriodValue) >> 14;
	time2 = (time2 * PriodValue) >> 14;
	timeSum = time1 + time2;

	if (timeSum > PriodValue)
	{
		time0 = 0;
        time1 = time1 * PriodValue / timeSum;
		time2 = PriodValue - time1;
	}
	else
	{
		time0 = PriodValue - timeSum;
	}

    /* 进行时间分配 */
    /**********************************************************/
    // Start: Deal with Narrow Plus
    minCompare = (uint16)(time0 >> 1);
    midCompare = minCompare + (uint16)time1;
    maxCompare = midCompare + (uint16)time2;
#if 0
    if ((minCompare > 0)
            && (minCompare < p->NarrowPlusWidth))
    {
        midCompare -= minCompare;
        maxCompare -= minCompare;
        minCompare  = 0;
    }

    priodSubMaxplus = PriodValue - maxCompare;


    if ((maxCompare < PriodValue)
            && (maxCompare >= (PriodValue - p->NarrowPlusWidth)))
    {
        if ((priodSubMaxplus < (p->NarrowPlusWidth>>1))
                && (minCompare < (p->NarrowPlusWidth>>1)))
        {
            maxCompare  = PriodValue;
        }
        else
        {
            midCompare += priodSubMaxplus;
            minCompare += priodSubMaxplus;
            maxCompare  = PriodValue;
        }
    }
#endif
    // End: Deal with narrow plus.
    /**********************************************************/

	switch (Sector)
	{
	case 1:
		CompValue1 = minCompare;
        CompValue2 = midCompare;
        CompValue3 = maxCompare;
		break;

	case 2:
		CompValue2 = minCompare;
        CompValue1 = midCompare;
        CompValue3 = maxCompare;
		break;

	case 3:
		CompValue2 = minCompare;
        CompValue3 = midCompare;
        CompValue1 = maxCompare;
		break;

	case 4:
		CompValue3 = minCompare;
        CompValue2 = midCompare;
        CompValue1 = maxCompare;
		break;

	case 5:
		CompValue3 = minCompare;
        CompValue1 = midCompare;
        CompValue2 = maxCompare;
		break;

	case 6:
		CompValue1 = minCompare;
        CompValue3 = midCompare;
        CompValue2 = maxCompare;
		break;

	default:
		CompValue1 = PriodValue >> 1;
        CompValue3 = PriodValue >> 1; 
        CompValue2 = PriodValue >> 1;
		break;
	}

	p->CompValue1 = CompValue1;
	p->CompValue2 = CompValue2;
	p->CompValue3 = CompValue3;
	p->Sector     = Sector;
}


#if 0
typedef struct _str_SVPWMINFO{
    //void (*SvDataUpdate)();
    //void (*SvpwmCal)();

    sint32 g_Udc;                     //母线电压

    sint32 g_EPWMPRD;               //EPWM周期,即对应功能码设定的载频周期的一半 *

    uint16 g_SVPWMDBFED;            //死区设定时间对应的TB计数器值
    uint16 g_SVPWMDBRED;            //
    uint32 g_TIMECONST;             //时间计算常数,Q

    sint32 g_PhsU;                    //SVPWM用到的三相电压,-32767 ~ +32767，以下同
    sint32 g_PhsV;
    sint32 g_PhsW;

    sint32 g_Alfa;                    // Alfa,Beta轴表示的电压矢量
    sint32 g_Beta;

    uint16 g_Sector;                  //扇区号
    sint32 g_OverCoeffQ15;                   //SV方向

    sint32 g_Vect1Time;               //相邻矢量和零矢量分别作用所需要的时间 * ***
    sint32 g_Vect2Time;
    sint32 g_Vect0Time;

    uint16 g_ComValu1;                // 3个EPWM模块各自的作用时间点，亦即更新的比较值
    uint16 g_ComValu2;
    uint16 g_ComValu3;


    //死区补偿用
    sint32 g_IqTheta;
    sint16 g_AlfaCompst;
    sint16 g_BetaCompst;
    sint16 CompstSin30;
    sint16 CompstSin60;
    sint16 Compst;
 }str_SVPWMINFO;

 str_SVPWMINFO gstr_SvpmwInfo;

void CalcSVPWM(SvpwmStr *pSvpwm)
{
    //Uint32 Kover;                                    //超限处理系数
    sint64 TempPhsV = 0;                              //V W 相计算用临时变量
    sint64 TempPhsW = 0;
    uint16 Sector  = 0;
    sint16 CompRatio_q12;
    sint16 AbsIqRef;
    sint16 CompenDir;

    str_SVPWMINFO *p = &gstr_SvpmwInfo;

//---------------------------------------------------------------------------
    //根据计算出的电压矢量，进行SVPWM输出,数据交互
    p->g_Alfa      = pSvpwm->Ualpha << 1;
    p->g_Beta      = pSvpwm->Ubeta << 1;
    p->g_TIMECONST = pSvpwm->PriodValue;
    p->g_EPWMPRD   = pSvpwm->PriodValue;

    // 逆CLARK变换
    p->g_PhsU = p->g_Beta;

    TempPhsV  = ((((sint64)p->g_Alfa) * 1774)>>10) - p->g_Beta;
    p->g_PhsV = (TempPhsV>>1);

    TempPhsW  = (-1) * ((((sint64)p->g_Alfa) * 1774)>>10) - p->g_Beta;
    p->g_PhsW = (TempPhsW>>1);

    // 计算扇区
    if(p->g_PhsU < 0)
    {
      Sector += 1;
      p->g_PhsU   =  (-1)*p->g_PhsU;       //取绝对值运算
    }


    if(p->g_PhsV < 0)
    {
       Sector += 2;
       p->g_PhsV   =  (-1)*p->g_PhsV;      //取绝对值运算
    }

    if(p->g_PhsW < 0)
    {
      Sector += 4;
      p->g_PhsW   =  (-1)*p->g_PhsW;       //取绝对值运算
    }

    p->g_Sector = Sector;


     switch(p->g_Sector)
    {
      case 1:
      case 6:
              p->g_Vect1Time = p->g_PhsW;             //Q15表示的电压比值
              p->g_Vect2Time = p->g_PhsV;
              break;
      case 2:
      case 5:
              p->g_Vect1Time = p->g_PhsU;
              p->g_Vect2Time = p->g_PhsW;   //以TB时钟计时的T2
              break;
      case 3:
      case 4:
              p->g_Vect1Time = p->g_PhsV;               //-1* 省去，取绝对值怂?
              p->g_Vect2Time = p->g_PhsU;    //以TB时钟计时的T2
              break;

      default:break;
     }

     // **************** 以下计算防溢出 ***********************
     p->g_Vect1Time = ((sint64)p->g_TIMECONST * p->g_Vect1Time)>>15;
     p->g_Vect2Time = ((sint64)p->g_TIMECONST * p->g_Vect2Time)>>15;

    //指令电压超限处理  Uref > (2/3)Udc/sqrt(3)
    if((p->g_Vect1Time + p->g_Vect2Time) > p->g_EPWMPRD)
    {
        static sint32 V1to;

        V1to = p->g_Vect1Time;

        p->g_Vect1Time = (p->g_Vect1Time * p->g_EPWMPRD)/(p->g_Vect1Time + p->g_Vect2Time);

        p->g_Vect2Time = (sint32)p->g_EPWMPRD - p->g_Vect1Time;

        p->g_OverCoeffQ15 = 32768L - (p->g_Vect1Time << 15) / V1to;  //  0< x <1
    }
    else
        p->g_OverCoeffQ15 = 0L;


    // **************** 以霞扑惴酪绯?***********************
    p->g_Vect0Time = (sint32)p->g_EPWMPRD - p->g_Vect1Time - p->g_Vect2Time;                           //零矢量作用时间

    //计算三个模块的比较值 ，以下仅基于电机逆时针旋转
    switch(p->g_Sector)
    {
        case 1:
            p->g_ComValu3 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu1 =  p->g_ComValu3 + (uint16)(p->g_Vect1Time);
            p->g_ComValu2 =  p->g_ComValu1 + (uint16)(p->g_Vect2Time);
            break;

        case 2:
            p->g_ComValu2 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu3 =  p->g_ComValu2 + (uint16)(p->g_Vect1Time);
            p->g_ComValu1 =  p->g_ComValu3 + (uint16)(p->g_Vect2Time);
            break;

        case 3:
            p->g_ComValu3 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu2 =  p->g_ComValu3 + (uint16)(p->g_Vect2Time);
            p->g_ComValu1 =  p->g_ComValu2 + (uint16)(p->g_Vect1Time);
            break;

        case 4:
            p->g_ComValu1 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu2 =  p->g_ComValu1 + (uint16)(p->g_Vect1Time);
            p->g_ComValu3 =  p->g_ComValu2 + (uint16)(p->g_Vect2Time);
            break;

        case 5:
            p->g_ComValu1 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu3 =  p->g_ComValu1 + (uint16)(p->g_Vect2Time);
            p->g_ComValu2 =  p->g_ComValu3 + (uint16)(p->g_Vect1Time);
            break;

        case 6:
            p->g_ComValu2 = (uint16)(p->g_Vect0Time>>1);
            p->g_ComValu1 =  p->g_ComValu2 + (uint16)(p->g_Vect2Time);
            p->g_ComValu3 =  p->g_ComValu1 + (uint16)(p->g_Vect1Time);
            break;

        default:break;
     }

    pSvpwm->CompValue1 = p->g_ComValu1;
    pSvpwm->CompValue2 = p->g_ComValu2;
    pSvpwm->CompValue3 = p->g_ComValu3;
    pSvpwm->Sector     = Sector;
}
#endif
