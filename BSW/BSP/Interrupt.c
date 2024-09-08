//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Interrupt.c

// 文件版本: 1.0

// 文件描述: 三级中断分配

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.10.11--初始发布
//***************************************************************************

#include "Interrupt.h"
#include "DSP281x_Device.h"
#include "PieVect.h"
#include "PieCtrl.h"
#include "SCI.h"
#include "CAN.h"

/***********************************************************************
* 函数名:Assign_ISR
*
* 功能描述:三级中断分配函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 针对DSP平台进行三级中断分配
***********************************************************************/
void Assign_ISR(void)
{
// Disable CPU interrupts
    DINT;

    EALLOW;
    PieVectTable.TINT0   = &Timer1msISR;
    PieVectTable.T3PINT  = &Timer10msISR;
    PieVectTable.T4PINT  = &Timer100msISR;
    PieVectTable.ADCINT  = &MainISR;
    PieVectTable.RXAINT  = &SCIARX_ISR;
    PieVectTable.TXAINT  = &SCIATX_ISR;
    PieVectTable.RXBINT  = &SCIBRX_ISR;
    PieVectTable.TXBINT  = &SCIBTX_ISR;
    PieVectTable.ECAN0INTA = &ISRECan0;
    PieVectTable.ECAN1INTA = &ISRECan1;

    PieVectTable.XINT1 = &FaultISR;//20240428刘伟增加
    EDIS;

// Connect the watchdog to the WAKEINT interrupt of the PIE
// Write to the whole SCSR register to avoid clearing WDOVERRIDE bit
//   EALLOW;
//   SysCtrlRegs.SCSR = 0x0000;//BIT1
//   EDIS;

// Disable CPU interrupts and clear all CPU interrupt flags:
    IER = 0x0000;
    IFR = 0x0000;

    IER |= M_INT1;
    IER |= M_INT4;
    IER |= M_INT5;
    IER |= M_INT9;

/******Enable PIE Interrupts*****************/
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1;    // ADC作为主中断PIE使能
//    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;    // PDPINTA
    PieCtrlRegs.PIEIER1.bit.INTx4 = 1;    // XINT1//20240428刘伟增加
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;    // TINT0
    PieCtrlRegs.PIEIER9.bit.INTx1 = 1;    // SCIRINT
    PieCtrlRegs.PIEIER9.bit.INTx2 = 1;    // SCITINT
    PieCtrlRegs.PIEIER9.bit.INTx3 = 1;    // SCIBRINT
    PieCtrlRegs.PIEIER9.bit.INTx4 = 1;    // SCIBTINT

    PieCtrlRegs.PIEIER4.bit.INTx4 = 1;    // T3PINT
    PieCtrlRegs.PIEIER5.bit.INTx1 = 1;    // T4PINT

    PieCtrlRegs.PIEIER9.bit.INTx5 = 1;   //CAN
    PieCtrlRegs.PIEIER9.bit.INTx6 = 1;

    /* XINT1 */
    PieCtrlRegs.PIEIER1.bit.INTx4 = 1;

    /* XINT2 */
    PieCtrlRegs.PIEIER1.bit.INTx5 = 1;

    /* 启动PIE 1 应答 */
    PieCtrlRegs.PIEACK.bit.ACK1 = 1;

// Enable global Interrupts and higher priority real-time debug events:
    EINT;   // Enable Global interrupt INTM
    ERTM;   // Enable Global realtime interrupt DBGM

// Enable the watchdog
//   EALLOW;
//   SysCtrlRegs.WDCR = 0x002C;
//   EDIS;
}

/***********************************************************************
* 函数名:ClcMainISR_ACK
*
* 功能描述:清理ADC中断标志位
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 清理ADC中断标志位，等待下一次ADC中断
***********************************************************************/
void ClcADCISR_ACK(void)
{
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;            //清除中断标志位
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    EINT;
}

/***********************************************************************
* 函数名:ClcTimerISR_ACK
*
* 功能描述:清理定时器1中断标志位
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 清理Timer1中断标志位，等待下一次Time1中断
***********************************************************************/
void ClcTimer1msISR_ACK(void)
{
    CpuTimer0Regs.TCR.bit.TIF = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP1;
    EINT;
}

/***********************************************************************
* 函数名:ClcTimer10ISR_ACK
*
* 功能描述:清理T3CON中断标志位
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 清理T3CON中断标志位，等待下一次中断
***********************************************************************/
void ClcTimer10msISR_ACK(void)
{
    EvbRegs.EVBIFRA.bit.T3PINT = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP4;
    EINT;
}

/***********************************************************************
* 函数名:ClcTimer100ISR_ACK
*
* 功能描述:清理T4CON中断标志位
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 清理T4CON中断标志位，等待下一次中断
***********************************************************************/
void ClcTimer100msISR_ACK(void)
{
    EvbRegs.EVBIFRB.bit.T4PINT = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP5;
    EINT;
}


