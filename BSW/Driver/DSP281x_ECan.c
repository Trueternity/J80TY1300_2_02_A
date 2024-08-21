// TI File $Revision: /main/5 $
// Checkin $Date: May 1, 2007   10:01:41 $
//###########################################################################
//
// FILE:	DSP281x_ECan.c
//
// TITLE:	DSP281x Enhanced CAN Initialization & Support Functions.
//
//###########################################################################
// $TI Release: DSP281x C/C++ Header Files V1.20 $
// $Release Date: July 27, 2009 $
//###########################################################################

#include "DSP281x_Device.h"     // DSP28 Headerfile Include File
#include "DSP281x_Examples.h"   // DSP28 Examples Include File

//---------------------------------------------------------------------------
// InitECan:
//---------------------------------------------------------------------------
// This function initializes the eCAN module to a known state.
//
void InitECan(void)
{

/* Create a shadow register structure for the CAN control registers. This is
 needed, since only 32-bit access is allowed to these registers. 16-bit access
 to these registers could potentially corrupt the register contents or return
 false data. This is especially true while writing to/reading from a bit
 (or group of bits) among bits 16 - 31 */

	struct ECAN_REGS ECanaShadow;

	asm("  EALLOW");


	   EALLOW;
	   ECanaRegs.CANTIOC.bit.TXFUNC=1;    //=1   CANTX引脚用于CAN发送操作
	   ECanaRegs.CANRIOC.bit.RXFUNC=1;    //=1   CANRX引脚用于CAN接收操作
	   ECanaRegs.CANMC.bit.SCB=0;         //没有选择eCAN模式，是否选用eCAN模式呢？
	   ECanaRegs.CANMC.bit.CCR=1;         //改变配置请求位
	   while(ECanaRegs.CANES.bit.CCE!=1)  {}
	   ECanaRegs.CANBTC.bit.BRPREG=39;    //150MHz/(39+1)/(3+7+5)=250kHz
	   ECanaRegs.CANBTC.bit.TSEG2REG=7;
	   ECanaRegs.CANBTC.bit.TSEG1REG=5;  //通讯速率为250kHz  晶振时钟为150MHz
	   ECanaRegs.CANMC.bit.STM=0;        //自测试模式使能位  STM=1：工作在自测试模式
	   ECanaRegs.CANMC.bit.DBO=1;        //DBO=1：首先发送或接收数据的最低有效字节LSB
	   ECanaRegs.CANMC.bit.CCR=0;        //改变配置请求位
	   while(ECanaRegs.CANES.bit.CCE==!0)  {}
	   ECanaRegs.CANME.all=0;            //禁止CAN模式所有邮箱
	   EDIS;

	   ECanaMboxes.MBOX0.MSGCTRL.bit.RTR = 0;   //RTR=0：没有远程帧请求
	   ECanaMboxes.MBOX1.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX2.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX3.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX4.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX5.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX6.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX7.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX8.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX9.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX10.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX11.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX12.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX13.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX14.MSGCTRL.bit.RTR = 0;
	   ECanaMboxes.MBOX15.MSGCTRL.bit.RTR = 0;


	   ECanaMboxes.MBOX1.MSGID.all=0x0800A6A7;   //地址配置MBOX1
	   ECanaMboxes.MBOX1.MSGID.bit.IDE=1;
	   ECanaMboxes.MBOX2.MSGID.all=0x0C08A7A6;   //地址配置MBOX2
	   ECanaMboxes.MBOX2.MSGID.bit.IDE=1;
	   ECanaMboxes.MBOX3.MSGID.all=0x0C09A7A6;   //地址配置MBOX3
	   ECanaMboxes.MBOX3.MSGID.bit.IDE=1;
	   ECanaMboxes.MBOX4.MSGID.all=0x0C0AA7A6;   //地址配置MBOX4
	   ECanaMboxes.MBOX4.MSGID.bit.IDE=1;

	   ECanaMboxes.MBOX1.MDL.byte.BYTE1=0x00;   //写入MBOX1初始化数据
	   ECanaMboxes.MBOX1.MDL.byte.BYTE2=0x00;
	   ECanaMboxes.MBOX1.MDL.byte.BYTE3=0x00;
//	   ECanaMboxes.MBOX1.MDL.byte.BYTE4=0x00;
	   ECanaMboxes.MBOX1.MDH.byte.BYTE5=0x00;
	   ECanaMboxes.MBOX1.MDH.byte.BYTE6=0x00;
	   ECanaMboxes.MBOX1.MDH.byte.BYTE7=0x00;
//	   ECanaMboxes.MBOX1.MDH.byte.BYTE8=0x00;

	   ECanaMboxes.MBOX2.MDL.byte.BYTE1=0x01;   //写入MBOX2初始化数据
	   ECanaMboxes.MBOX2.MDL.byte.BYTE2=0x02;
	   ECanaMboxes.MBOX2.MDL.byte.BYTE3=0x03;
//	   ECanaMboxes.MBOX2.MDL.byte.BYTE4=0x04;
	   ECanaMboxes.MBOX2.MDH.byte.BYTE5=0x05;
	   ECanaMboxes.MBOX2.MDH.byte.BYTE6=0x06;
	   ECanaMboxes.MBOX2.MDH.byte.BYTE7=0x00;
//	   ECanaMboxes.MBOX2.MDH.byte.BYTE8=0x00;

	   ECanaMboxes.MBOX3.MDL.byte.BYTE1=0x00;   //写入MBOX3初始化数据
	   ECanaMboxes.MBOX3.MDL.byte.BYTE2=0x00;
	   ECanaMboxes.MBOX3.MDL.byte.BYTE3=0x00;
//	   ECanaMboxes.MBOX3.MDL.byte.BYTE4=0x00;
	   ECanaMboxes.MBOX3.MDH.byte.BYTE5=0x00;
	   ECanaMboxes.MBOX3.MDH.byte.BYTE6=0x00;
	   ECanaMboxes.MBOX3.MDH.byte.BYTE7=0x00;
//	   ECanaMboxes.MBOX3.MDH.byte.BYTE8=0x00;

	   ECanaMboxes.MBOX4.MDL.byte.BYTE1=0x00;   //写入MBOX4初始化数据
	   ECanaMboxes.MBOX4.MDL.byte.BYTE2=0x00;
	   ECanaMboxes.MBOX4.MDL.byte.BYTE3=0x00;
//	   ECanaMboxes.MBOX4.MDL.byte.BYTE4=0x00;
	   ECanaMboxes.MBOX4.MDH.byte.BYTE5=0x00;
	   ECanaMboxes.MBOX4.MDH.byte.BYTE6=0x00;
	   ECanaMboxes.MBOX4.MDH.byte.BYTE7=0x00;
//	   ECanaMboxes.MBOX4.MDH.byte.BYTE8=0x00;

	   ECanaShadow.CANMD.all=ECanaRegs.CANMD.all;    //设置邮箱1为接收邮箱
	   ECanaShadow.CANMD.bit.MD1=1;
	   ECanaRegs.CANMD.all=ECanaShadow.CANMD.all;
	   ECanaShadow.CANMD.all=ECanaRegs.CANMD.all;    //设置邮箱2为发送邮箱
	   ECanaShadow.CANMD.bit.MD2=0;
	   ECanaRegs.CANMD.all=ECanaShadow.CANMD.all;
	   ECanaShadow.CANMD.all=ECanaRegs.CANMD.all;    //设置邮箱3为发送邮箱
	   ECanaShadow.CANMD.bit.MD3=0;
	   ECanaRegs.CANMD.all=ECanaShadow.CANMD.all;
	   ECanaShadow.CANMD.all=ECanaRegs.CANMD.all;    //设置邮箱4为发送邮箱
	   ECanaShadow.CANMD.bit.MD4=0;
	   ECanaRegs.CANMD.all=ECanaShadow.CANMD.all;

	   ECanaShadow.CANME.all=ECanaRegs.CANME.all;    //邮箱使能Mailbox1
	   ECanaShadow.CANME.bit.ME1=1;
	   ECanaRegs.CANME.all=ECanaShadow.CANME.all;
	   ECanaShadow.CANME.all=ECanaRegs.CANME.all;    //邮箱使能Mailbox2
	   ECanaShadow.CANME.bit.ME2=1;
	   ECanaRegs.CANME.all=ECanaShadow.CANME.all;
	   ECanaShadow.CANME.all=ECanaRegs.CANME.all;    //邮箱使能Mailbox3
	   ECanaShadow.CANME.bit.ME3=1;
	   ECanaRegs.CANME.all=ECanaShadow.CANME.all;
	   ECanaShadow.CANME.all=ECanaRegs.CANME.all;    //邮箱使能Mailbox4
	   ECanaShadow.CANME.bit.ME4=1;
	   ECanaRegs.CANME.all=ECanaShadow.CANME.all;

	   ECanaRegs.CANME.all = 0xFFFFFFFF;                //使能CAN模式所有邮箱
	   ECanaMboxes.MBOX1.MSGCTRL.bit.DLC=8;             //MBOX1数据长度=8
	   ECanaMboxes.MBOX2.MSGCTRL.bit.DLC=8;             //MBOX2数据长度=8
	   ECanaMboxes.MBOX3.MSGCTRL.bit.DLC=8;             //MBOX3数据长度=8
	   ECanaMboxes.MBOX4.MSGCTRL.bit.DLC=8;             //MBOX4数据长度=8


//	// eCAN control registers require 32-bit access.
//    // If you want to write to a single bit, the compiler may break this
//    // access into a 16-bit access.  One solution, that is presented here,
//    // is to use a shadow register to force the 32-bit access.
//
//    // Read the entire register into a shadow register.  This access
//    // will be 32-bits.  Change the desired bit and copy the value back
//    // to the eCAN register with a 32-bit write.
//
///* Configure eCAN RX and TX pins for CAN operation using eCAN regs*/
//
//    ECanaShadow.CANTIOC.all = ECanaRegs.CANTIOC.all;
//    ECanaShadow.CANTIOC.bit.TXFUNC = 1;
//    ECanaRegs.CANTIOC.all = ECanaShadow.CANTIOC.all;
//
//    ECanaShadow.CANRIOC.all = ECanaRegs.CANRIOC.all;
//    ECanaShadow.CANRIOC.bit.RXFUNC = 1;
//    ECanaRegs.CANRIOC.all = ECanaShadow.CANRIOC.all;
//
///* Configure eCAN for HECC mode - (reqd to access mailboxes 16 thru 31) */
//// HECC mode also enables time-stamping feature
//
//	ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
//	ECanaShadow.CANMC.bit.SCB = 1;
//	ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;
//
///* Initialize all bits of 'Master Control Field' to zero */
//// Some bits of MSGCTRL register may come up in an unknown state. For proper operation,
//// all bits (including reserved bits) of MSGCTRL must be initialized to zero
//
//    ECanaMboxes.MBOX0.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX1.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX2.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX3.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX4.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX5.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX6.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX7.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX8.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX9.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX10.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX11.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX12.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX13.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX14.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX15.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX16.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX17.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX18.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX19.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX20.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX21.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX22.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX23.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX24.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX25.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX26.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX27.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX28.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX29.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX30.MSGCTRL.all = 0x00000000;
//    ECanaMboxes.MBOX31.MSGCTRL.all = 0x00000000;

//// TAn, RMPn, GIFn bits are all zero upon reset and are cleared again
//// as a matter of precaution.
//
///* Clear all TAn bits */
//
//	ECanaRegs.CANTA.all	= 0xFFFFFFFF;
//
///* Clear all RMPn bits */
//
//	ECanaRegs.CANRMP.all = 0xFFFFFFFF;
//
///* Clear all interrupt flag bits */
//
//	ECanaRegs.CANGIF0.all = 0xFFFFFFFF;
//	ECanaRegs.CANGIF1.all = 0xFFFFFFFF;
//
///* Configure bit timing parameters */
//
//	ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
//	ECanaShadow.CANMC.bit.CCR = 1 ;            		// Set CCR = 1
//    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;
//
//    ECanaShadow.CANES.all = ECanaRegs.CANES.all;
//
//	// Wait until the CPU has been granted permission to change the configuration registers
//    do
//    {
//      ECanaShadow.CANES.all = ECanaRegs.CANES.all;
//    } while(ECanaShadow.CANES.bit.CCE != 1 );  		// Wait for CCE bit to be set..
//
//    ECanaShadow.CANBTC.all = 0;
//    ECanaShadow.CANBTC.bit.BRPREG = 9;				// 1 Mbps @ 150 MHz SYSCLKOUT
//    ECanaShadow.CANBTC.bit.TSEG2REG = 2;
//    ECanaShadow.CANBTC.bit.TSEG1REG = 10;
//    ECanaShadow.CANBTC.bit.SAM = 1;
//    ECanaRegs.CANBTC.all = ECanaShadow.CANBTC.all;
//
//    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
//	ECanaShadow.CANMC.bit.CCR = 0 ;            		// Set CCR = 0
//    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;
//
//    ECanaShadow.CANES.all = ECanaRegs.CANES.all;
//
//	// Wait until the CPU no longer has permission to change the configuration registers
//    do
//    {
//      ECanaShadow.CANES.all = ECanaRegs.CANES.all;
//    } while(ECanaShadow.CANES.bit.CCE != 0 ); 		// Wait for CCE bit to be  cleared..
//
///* Disable all Mailboxes */
//    // Since this write is to the entire register (instead of a bit
//    // field) a shadow register is not required.
//
// 	ECanaRegs.CANME.all = 0;		// Required before writing the MSGIDs
}

//CRC校验*******************************************************************
unsigned int  CRC_DATA[2]={0x0000,0x0000};
void CRC(void)
{
      int a,c,d,crc,crcresult,k,i,j;

      crcresult=0xffff;
      a=0x0001;
      d=0x7fff;
      c=0;
      crc=0xA001;

      for(i=0;i<15;i++)
      {  //crcresult=crcresult^write_inveter[i];
        for(j=0;j<8;j++)
           {
              k=crcresult&a;
              crcresult=crcresult>>1;
              crcresult=crcresult&d;
              if(k==1)
              { crcresult=crcresult^crc;}
              else k=0;
              c=c+1;
           }
      }

      CRC_DATA[0]=crcresult&0x00FF;
      CRC_DATA[1]=((crcresult&0xFF00)>>8)&0x00FF;
}
////////////////////////////////////
unsigned int     BBOX1A=0;
unsigned int     BBOX1B=0;
unsigned int     BBOX1C=0;
unsigned int     BBOX1D=0;
void CAN_RX_DATA(void)   //CAN总线接收数据
{
       BBOX1A=ECanaMboxes.MBOX1.MDL.word.LOW_WORD;   //邮箱1接收数据赋值
       BBOX1B=ECanaMboxes.MBOX1.MDL.word.HI_WORD;
       BBOX1C=ECanaMboxes.MBOX1.MDH.word.LOW_WORD;
       BBOX1D=ECanaMboxes.MBOX1.MDH.word.HI_WORD;
}

////////////////////////////////////
unsigned int     BBOX2A=0;
unsigned int     BBOX2B=0;
unsigned int     BBOX2C=0;
unsigned int     BBOX2D=0;
unsigned int     BBOX3A=0;
unsigned int     BBOX3B=0;
unsigned int     BBOX3C=0;
unsigned int     BBOX3D=0;
unsigned int     BBOX4A=0;
unsigned int     BBOX4B=0;
unsigned int     BBOX4C=0;
unsigned int     BBOX4D=0;
void CAN_TX_DATA(void)   //CAN总线发送数据
{
      ECanaMboxes.MBOX2.MDL.word.LOW_WORD=BBOX2A;    //邮箱2赋值待发送数据
      ECanaMboxes.MBOX2.MDL.word.HI_WORD=BBOX2B;
      ECanaMboxes.MBOX2.MDH.word.LOW_WORD=BBOX2C;
      ECanaMboxes.MBOX2.MDH.word.HI_WORD=BBOX2D;

      ECanaMboxes.MBOX3.MDL.word.LOW_WORD=BBOX3A;    //邮箱3赋值待发送数据
      ECanaMboxes.MBOX3.MDL.word.HI_WORD=BBOX3B;
      ECanaMboxes.MBOX3.MDH.word.LOW_WORD=BBOX3C;
      ECanaMboxes.MBOX3.MDH.word.HI_WORD=BBOX3D;

      ECanaMboxes.MBOX4.MDL.word.LOW_WORD=BBOX4A;    //邮箱4赋值待发送数据
      ECanaMboxes.MBOX4.MDL.word.HI_WORD=BBOX4B;
      ECanaMboxes.MBOX4.MDH.word.LOW_WORD=BBOX4C;
      ECanaMboxes.MBOX4.MDH.word.HI_WORD=BBOX4D;

//      ECanaShadow.CANTRS.all=0;                     //邮箱2发送数据
//      ECanaShadow.CANTRS.bit.TRS2=1;
//      ECanaRegs.CANTRS.all=ECanaShadow.CANTRS.all;
//      while(ECanaRegs.CANTA.bit.TA2==0) {}
//      ECanaShadow.CANTA.all=0;
//      ECanaShadow.CANTA.bit.TA2=1;
//      ECanaRegs.CANTA.all=ECanaShadow.CANTA.all;
//
//      ECanaShadow.CANTRS.all=0;                     //邮箱3发送数据
//      ECanaShadow.CANTRS.bit.TRS3=1;
//      ECanaRegs.CANTRS.all=ECanaShadow.CANTRS.all;
//      while(ECanaRegs.CANTA.bit.TA3==0) {}
//      ECanaShadow.CANTA.all=0;
//      ECanaShadow.CANTA.bit.TA3=1;
//      ECanaRegs.CANTA.all=ECanaShadow.CANTA.all;
//
//      ECanaShadow.CANTRS.all=0;                     //邮箱4发送数据
//      ECanaShadow.CANTRS.bit.TRS4=1;
//      ECanaRegs.CANTRS.all=ECanaShadow.CANTRS.all;
//      while(ECanaRegs.CANTA.bit.TA4==0) {}
//      ECanaShadow.CANTA.all=0;
//      ECanaShadow.CANTA.bit.TA4=1;
//      ECanaRegs.CANTA.all=ECanaShadow.CANTA.all;
}



/******************************************************/
/* Bit configuration parameters for 150 MHz SYSCLKOUT */
/******************************************************/
/*

The table below shows how BRP(reg) field must be changed to achieve different bit
rates with a BT of 15, for a 80% SP:
--------------------------------------------------------------
BT = 15, TSEG1(reg) = 10, TSEG2(reg) = 2, Sampling Point = 80%
--------------------------------------------------------------
1   Mbps : BRP(reg)+1 = 10 		: CAN clock = 15 MHz
500 kbps : BRP(reg)+1 = 20 		: CAN clock = 7.5 MHz
250 kbps : BRP(reg)+1 = 40 		: CAN clock = 3.75 MHz
125 kbps : BRP(reg)+1 = 80 		: CAN clock = 1.875 MHz
100 kbps : BRP(reg)+1 = 100 	: CAN clock = 1.5 MHz
50  kbps : BRP(reg)+1 = 200 	: CAN clock = 0.75 MHz

The table below shows how BRP(reg) field must be changed to achieve different bit
rates with a BT of 10, for a 80% SP:
-------------------------------------------------------------
BT = 10, TSEG1(reg) = 6, TSEG2(reg) = 1, Sampling Point = 80%
-------------------------------------------------------------
1   Mbps : BRP(reg)+1 = 15 	: CAN clock = 10 MHz
500 kbps : BRP(reg)+1 = 30 	: CAN clock = 5 MHz
250 kbps : BRP(reg)+1 = 60 	: CAN clock = 2.5 MHz
125 kbps : BRP(reg)+1 = 120	: CAN clock = 1.25 MHz
100 kbps : BRP(reg)+1 = 150 : CAN clock = 1 MHz
50  kbps : BRP(reg)+1 = 300 : CAN clock = 0.5 MHz

The table below shows how to achieve different sampling points with a BT of 15:
---------------------------------------------------------------------
Achieving desired SP by changing TSEG1(reg) & TSEG2(reg) with BT = 15
---------------------------------------------------------------------

TSEG1(reg) = 10, TSEG2(reg) = 2, SP = 80%
TSEG1(reg) = 9, TSEG2(reg) = 3, SP = 73%
TSEG1(reg) = 8, TSEG2(reg) = 4, SP = 66%
TSEG1(reg) = 7, TSEG2(reg) = 5, SP = 60%

Note: BRP(reg), TSEG1(reg) & TSEG2(reg) indicate the actual value that is written
 into the bit fields of the CAN control registers. These values are increased by 1
 by the CAN module when these registers are accessed.

*/







