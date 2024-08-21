//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: sqrt.h

// 文件版本: 1.0

// 文件描述: 本文件包含计算SVPWM

// 函数列表: CalcSVPWM()
//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明--2020.09.01--初始发布
// 1.1--张冠亚--2020.09.10--完成函数功能测试并修复错误
//***************************************************************************


#ifndef SVPWM_H
#define SVPWM_H

#include "Platform_Types.h"

typedef struct SvpwmStr_DEF {
    sint16 Ualpha;      /* 输入的Alpha轴电压（已经过Udc电压矫正）IQ14 */
    sint16 Ubeta;       /* 输入的Beta轴电压（已经过Udc电压矫正）   IQ14 */

	sint16 PriodValue;

    sint16 Sector;       /* 计算的Sector值: = 1   0~60度°；
                                                            = 2  60~120；
                                                            = 3  120~180；
                                                            = 4  180~240；
                                                            = 5  240~300；
                                                            = 6  300~0；               */

    uint16 CompValue1;
    uint16 CompValue2;
    uint16 CompValue3;

    uint16 NarrowPlusWidth;
} SvpwmStr;

void InitSVPWM(SvpwmStr *p,
               sint16 PriodValue);

void CalcSVPWM(SvpwmStr *p);
void SwapValue(uint16 *px, uint16 *py);

#endif   /* SVPWM_H*/
