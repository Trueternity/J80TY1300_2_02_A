//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: CalcRamp.c

// 文件版本: 1.1

// 文件描述: 斜坡处理函数（包含16位、32位）

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.11--初始发布
// 1.1--王益明-2020.12.11--增加根据每秒钟变化量来计算输出值的结构体变量定义、初始化函数、计算函数定义
//***************************************************************************

#include "CalcRamp.h"

/***********************************************************************
* 函数名:CalcRamp16
*
* 功能描述:16位数据的斜坡处理函数
*
* 输入参数1: sint16 Input     目标值
* 输入参数2: sint16 Slewrate  斜率（必须为正，如果为零或负值会报错）
* 输入参数3: sint16 *p_Output 输出值地址
*           
* 返回值: boolean 计算返回状态
*         TRUE----计算过程无故障
*         FALSE---输入的变化率≤0
*
* 函数说明: 需要重点关注加法的溢出，目前的方法是16位输入扩展成为32位，
*           后续可以考虑通过对CPU的溢出状态标志检查进行判断，可以避免位
*           数扩展并减少时间开销。
***********************************************************************/
boolean CalcRamp16(sint16 Input, 
                   sint16 Slewrate, 
				   sint16 *p_Output)
{
	sint16  inp  = Input;               
	sint32  outp = (sint32)*p_Output; // 为防止加斜率时溢出，扩展为32位
	boolean b_Status = TRUE;

    // 如果斜率大于零直接计算；如果小于等于零，不进行计算并返回错误状态
	if (Slewrate > 0)
	{
		if (inp > outp)
		{
			outp = outp + (sint32)Slewrate;
			if (outp > inp)
			{
				outp = inp;
			}
		}
		else
		{
			outp = outp - (sint32)Slewrate;
			if (outp < inp)
			{
				outp = inp;
			}
		}

		*p_Output = (sint16)outp;
	}
	// 斜率小于等于零返回错误状态
	else
	{
		b_Status = FALSE;
	}

	return(b_Status);
}

/***********************************************************************
* 函数名:CalcRamp32
*
* 功能描述:32位数据的斜坡处理函数
*
* 输入参数1: sint32 Input     目标值
* 输入参数2: sint32 Slewrate  变化率（必须为正，如果为零或负值会报错）
* 输入参数3: sint32 *p_Output 输出值地址
*           
* 返回值: boolean 计算返回状态
*         TRUE----计算过程无故障
*         FALSE---输入的变化率≤0
*
* 函数说明: 需要重点关注加法的溢出，目前的方法是32位输入扩展成为64位，
*           后续可以考虑通过对CPU的溢出状态标志检查进行判断，可以避免位
*           数扩展并减少时间开销。
***********************************************************************/
boolean CalcRamp32(sint32 Input, 
                   sint32 Slewrate, 
				   sint32* p_Output)
{
	sint32 inp = Input;
	sint64 outp = *p_Output;  // 为防止加斜率时溢出，扩展为64位
	boolean b_Status = TRUE;

    // 如果斜率大于零直接计算；如果小于等于零，不进行计算并返回错误状态
	if (Slewrate > 0)
	{
		if (inp > outp)
		{
			outp = outp + Slewrate;
			if (outp > inp)
			{
				outp = inp;
			}
		}
		else
		{
			outp = outp - Slewrate;
			if (outp < inp)
			{
				outp = inp;
			}
		}

		*p_Output = (sint32)outp;
	}
	// 斜率小于等于零返回错误状态
	else
	{
		b_Status = FALSE;
	}

	return(b_Status);
}

/***********************************************************************
* 函数名:InitSlewPerSeconds
*
* 功能描述:斜坡变量初始化函数
*
* 输入参数1: Slope_Typedef *p_sSlope       斜坡结构体变量指针
* 输入参数2: uint16        runsPerSeconds  每秒钟运算次数
*
* 返回值: 无
*
* 函数说明:
***********************************************************************/
void InitSlewPerSeconds(
        Slope_Typedef *p_sSlope,
        uint16        runsPerSeconds)
{
    p_sSlope->r              = 0;
    p_sSlope->runsPerSeconds = runsPerSeconds;
}

/***********************************************************************
* 函数名:CalcRamp16_Seconds
*
* 功能描述:按照每秒钟增加量16位数据的斜坡处理函数
*
* 输入参数1: sint16 Input            目标值
* 输入参数2: sint16 SlopeValue       每一秒钟增加值（必须为正，如果为零或负值会报错）
* 输入参数3: uint16 Slope_Typedef    斜坡结构体变量指针
* 输入参数4: sint16 *p_Output        输出值地址
*
* 返回值: boolean 计算返回状态
*         TRUE----计算过程无故障
*         FALSE---输入的变化率≤0
*
* 函数说明: 需要重点关注加法的溢出，目前的方法是16位输入扩展成为32位，
*           后续可以考虑通过对CPU的溢出状态标志检查进行判断，可以避免位
*           数扩展并减少时间开销。
***********************************************************************/
boolean CalcRamp16_Seconds(sint16         Input,
                           sint16         SlopeValue,
                           Slope_Typedef *p_sSlope,
                           sint16        *p_Output)
{
    sint16  inp      = Input;
    sint32  outp     = (sint32)*p_Output; // 为防止加斜率时溢出，扩展为32位
    boolean b_Status = TRUE;
    sint16  Inc      = 0;
    sint16  tempS16  = 0;

    // 如果斜率大于零直接计算；如果小于等于零，不进行计算并返回错误状态
    if (SlopeValue > 0)
    {
        tempS16     = p_sSlope->r + SlopeValue;
        Inc         = tempS16 / p_sSlope->runsPerSeconds;
        tempS16     = tempS16 - Inc * p_sSlope->runsPerSeconds;

        if (inp > outp)
        {
            outp = outp + (sint32)Inc;
            if (outp >= inp)
            {
                outp = inp;
                p_sSlope->r = 0;
            }
            else
            {
                p_sSlope->r = tempS16;
            }
        }
        else
        {
            outp = outp - (sint32)Inc;
            if (outp <= inp)
            {
                outp = inp;
                p_sSlope->r = 0;
            }
            else
            {
                p_sSlope->r = tempS16;
            }
        }

        *p_Output = (sint16)outp;
    }
    // 斜率小于等于零返回错误状态
    else
    {
        b_Status = FALSE;
    }

    return(b_Status);
}

