/*
 * EVBTimer.c
 *
 *  Created on: 2020年10月11日
 *      Author: ZGY
 */

#include "EVBTimer.h"
#include "DSP281x_Ev.h"
#include "Platform_Types.h"

/***********************************************************************
* 函数名:Timer10ms
*
* 功能描述:10ms定时器
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 使用EVB的T3CON定时器进行10ms计时
***********************************************************************/
void Init_Timer10ms(void)
{
    EvbRegs.T3PR = 5860;              // 周期为10ms

    EvbRegs.T3CON.bit.TMODE    = 2;   // 增模式
    EvbRegs.T3CON.bit.TPS      = 7;   // 75/128 MHz
    EvbRegs.T3CON.bit.TENABLE  = 0;   // 使能T3CON使能
    EvbRegs.T3CON.bit.TCLKS10  = 0;   // 内部时钟
    EvbRegs.T3CON.bit.TCLD10   = 1;   // 0或PRD时重载
    EvbRegs.T3CON.bit.TECMPR   = 0;   // 禁止比较使能

    EvbRegs.EVBIMRA.bit.T3PINT = 1;   // 使能T3CON周期中断

}

/***********************************************************************
* 函数名:Timer100ms
*
* 功能描述:100ms定时器
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 使用EVB的T4CON定时器进行100ms计时
***********************************************************************/
void Init_Timer100ms(void)
{
    EvbRegs.T4PR = 58594;             // 周期为100ms

    EvbRegs.T4CON.bit.TMODE    = 2;   // 增模式
    EvbRegs.T4CON.bit.TPS      = 7;   // 75/128MHz
    EvbRegs.T4CON.bit.TENABLE  = 0;   // 使能T3CON使能
    EvbRegs.T4CON.bit.TCLKS10  = 0;   // 内部时钟
    EvbRegs.T4CON.bit.TCLD10   = 1;   // 0或PRD时重载
    EvbRegs.T4CON.bit.TECMPR   = 0;   // 禁止比较使能

    EvbRegs.EVBIMRB.bit.T4PINT = 1;   // 使能T4CON周期中断

}
