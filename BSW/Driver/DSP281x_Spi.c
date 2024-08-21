// TI File $Revision: /main/2 $
// Checkin $Date: April 29, 2005   11:08:24 $
//###########################################################################
//
// FILE:   DSP281x_Spi.c
//
// TITLE:  DSP281x SPI Initialization & Support Functions.
//
//###########################################################################
// $TI Release: DSP281x C/C++ Header Files V1.20 $
// $Release Date: July 27, 2009 $
//###########################################################################

#include "DSP281x_Device.h"     // DSP281x Headerfile Include File
#include "DSP281x_Examples.h"   // DSP281x Examples Include File


void InitSpi(void)
{
//    SpiaRegs.SPICCR.all = 0x000F;
    SpiaRegs.SPIPRI.bit.FREE = 1;  //

    SpiaRegs.SPICCR.bit.SPISWRESET = 0;
    SpiaRegs.SPICCR.bit.SPICHAR = 15;
    SpiaRegs.SPICCR.bit.CLKPOLARITY = 0;  //时钟极性为0
    SpiaRegs.SPICCR.bit.SPILBK = 0;

    SpiaRegs.SPICTL.bit.MASTER_SLAVE = 1;  //主机设置
    SpiaRegs.SPICTL.bit.TALK = 1;
    SpiaRegs.SPICTL.bit.CLK_PHASE = 1;  //时钟相位为1
    SpiaRegs.SPICTL.bit.OVERRUNINTENA = 0;
    SpiaRegs.SPICTL.bit.SPIINTENA = 0;

    SpiaRegs.SPIBRR = 0x39;

    SpiaRegs.SPICCR.bit.SPISWRESET = 1;
}

unsigned int Spi_TxReady(void)
{
    unsigned int i;
    if(SpiaRegs.SPISTS.bit.BUFFULL_FLAG == 1)
    {
        i = 0;
    }
    else
    {
        i = 1;
    }
    return(i);
}

//===========================================================================
// No more.
//===========================================================================
