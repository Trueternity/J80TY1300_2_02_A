//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: SCI.c

// 文件版本: 1.4

// 文件描述: 底层SCI模块配置函数源文件，包括初始化函数，初始化FIFO函数，字节发送函数和数组发送函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--lyf-2020.8.19--初始发布
// 1.1--xdx-2020.9.08--更改文件名为SCI.c
// 1.2--xdx-2020.9.10--更改FIFO配置、更改波特率和偶校验
// 1.3--xdx-2020.10.12--更改文档注释规范
// 1.4--xdx-2020.10.26--针对新4kw驱动板进行适配调试和修改
//***************************************************************************

#include <RS422.h>
#include "SCI.h"
#include "DSP281x_Examples.h"

#define SCIA 1
#define SCIB 1

uint16 SendBufferA[60]={};
sint16 lengthA = 0;
uint16 timesA = 0;
uint16 SendBufferB[60]={};
sint16 lengthB = 0;
uint16 timesB = 0;

/***********************************************************************
* 函 数 名: InitSCI()
*
* 功能描述: SCIA和SCIB初始化
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void InitSCIA(void)
{
    //SCIA设置
    SciaRegs.SCICCR.bit.STOPBITS = 0;      //设置SCI结束位个数为1

    SciaRegs.SCICCR.bit.PARITYENA = 1;     //奇偶校验使能
    SciaRegs.SCICCR.bit.PARITY = 0;        //偶校验

    SciaRegs.SCICCR.bit.LOOPBKENA = 0;     //禁止回送测试模式
    SciaRegs.SCICCR.bit.ADDRIDLE_MODE = 0; //选择空闲线模式协议
    SciaRegs.SCICCR.bit.SCICHAR = 0x7;     //设置8位字符长度

    SciaRegs.SCICTL1.bit.RXERRINTENA = 0;    //禁止接收错误中断
    SciaRegs.SCICTL1.bit.SWRESET = 0;    //初始化SCI状态机和操作标志位至复位状态
    SciaRegs.SCICTL1.bit.TXWAKE = 0;     //发送特征不被选择
    SciaRegs.SCICTL1.bit.SLEEP = 0;      //禁止睡眠模式
    SciaRegs.SCICTL1.bit.TXENA = 1;    //使能发送
    SciaRegs.SCICTL1.bit.RXENA = 1;    //使能接收

    SciaRegs.SCICTL2.bit.RXBKINTENA = 1;    //接收中断
    SciaRegs.SCICTL2.bit.TXINTENA = 1;    //发送中断

    SciaRegs.SCIHBAUD    =0x0000;  //设置波特率为9600，LSPCLK = 37.5MHz.    000100E7 9600    00000079 38400    00000028  115200
    SciaRegs.SCILBAUD    =0x0079;  //计算公式：BRR=LSPCLK/(需要设置的波特率*8)-1
                                   //BRR=波特率选择寄存器中的16位值（十进制）
                                   //HBAUD与LBAUD共同组成一个16位BRR

    //115200时发送一帧数据时间需要1.8ms，程序执行时间11us ！！

    InitSCI_FIFO();         //不需要FIFO时直接注释

    SciaRegs.SCICTL1.all =0x0023;  //重启并重新使能SCI
}
void InitSCIB(void)
{
    //SCIB设置
    ScibRegs.SCICCR.bit.STOPBITS = 0;    //设置SCI结束位个数为1

    ScibRegs.SCICCR.bit.PARITYENA = 1;    //奇偶校验使能
    ScibRegs.SCICCR.bit.PARITY = 0;       //偶校验

    ScibRegs.SCICCR.bit.LOOPBKENA = 0;    //禁止回送测试模式
    ScibRegs.SCICCR.bit.ADDRIDLE_MODE = 0;    //选择空闲线模式协议
    ScibRegs.SCICCR.bit.SCICHAR = 0x7;    //设置8位字符长度

    ScibRegs.SCICTL1.bit.RXERRINTENA = 0;    //禁止接收错误中断
    ScibRegs.SCICTL1.bit.SWRESET = 0;    //初始化SCI状态机和操作标志位至复位状态
    ScibRegs.SCICTL1.bit.TXWAKE = 0;    //发送特征不被选择
    ScibRegs.SCICTL1.bit.SLEEP = 0;    //禁止睡眠模式
    ScibRegs.SCICTL1.bit.TXENA = 1;    //使能发送
    ScibRegs.SCICTL1.bit.RXENA = 1;    //使能接收

    ScibRegs.SCICTL2.bit.RXBKINTENA = 1;    //接收中断
    ScibRegs.SCICTL2.bit.TXINTENA = 1;    //发送中断

    ScibRegs.SCIHBAUD    =0x0000;  //设置波特率为9600，LSPCLK = 37.5MHz.    000100E7 9600    00000079 38400    00000028  115200
    ScibRegs.SCILBAUD    =0x0079;  //计算公式：BRR=LSPCLK/(需要设置的波特率*8)-1
                                   //BRR=波特率选择寄存器中的16位值（十进制）
                                   //HBAUD与LBAUD共同组成一个16位BRR

    //115200时发送一帧数据时间需要1.8ms，程序执行时间11us ！！

    InitSCI_FIFO();         //不需要FIFO时直接注释

    ScibRegs.SCICTL1.all =0x0023;  //重启并重新使能SCI
}
/***********************************************************************
* 函 数 名: SCIATX_ISR()
*
* 功能描述: SCIA发送中断，当发送FIFO完成为空时进入
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
interrupt void SCIATX_ISR(void)
{
///**********************************************************///
    volatile uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= MINT9;
    IER &= MINT9;
    PieCtrlRegs.PIEIER9.all &= MG92;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EINT;
    // Enable Global interrupt INTM
///**********************************************************///
    uint16 i = 0;

    if (((lengthA - 1) >> 4) > 0)
    {
        while (i < 16)
        {
            SciaRegs.SCITXBUF = SendBufferA[i
                    + (timesA - ((lengthA - 1) >> 4)) * 16];
            i++;
        }
        lengthA -= 16;
        SciaRegs.SCIFFTX.bit.TXINTCLR = 1;
    }
    else
    {
        while (i < lengthA)
        {
            SciaRegs.SCITXBUF = SendBufferA[i
                    + (timesA - ((lengthA - 1) >> 4)) * 16];
            i++;
        }
        lengthA = 0;
    }

    //    SciaRegs.SCIFFTX.bit.TXINTCLR = 1;  //发送FIFO中断标志位。在此处如果清零会导致发送FIFO中断一直产生，可以清空此为使进入发送中断
    PieCtrlRegs.PIEACK.all = 0x0100;
//    EINT;
///**********************************************************///
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;
///**********************************************************///

}
/***********************************************************************
* 函 数 名: SCIARX_ISR()
*
* 功能描述: SCIA接收中断，当接收FIFO有16个字符时进入
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
interrupt void SCIARX_ISR(void)
{

    ReceiveHostA(SciaRegs.SCIRXBUF.all);

    SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
    SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
    SciaRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = 0x0100;
    EINT;
}
/***********************************************************************
* 函 数 名: SCIBTX_ISR()
*
* 功能描述: SCIB发送中断，当发送FIFO完成为空时进入
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
/***********************************************************************
* 函 数 名: SCIBRX_ISR()
*
* 功能描述: SCIB接收中断，当接收FIFO有16个字符时进入
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
interrupt void SCIBRX_ISR(void)
{
    ReceiveHostB(ScibRegs.SCIRXBUF.all);
    ScibRegs.SCIFFRX.bit.RXFIFORESET = 0;
    ScibRegs.SCIFFRX.bit.RXFIFORESET = 1;
    ScibRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
    ScibRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = 0x0100;
    EINT;
}
interrupt void SCIBTX_ISR(void)
{
///**********************************************************///
    volatile uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= MINT9;
    IER &= MINT9;
    PieCtrlRegs.PIEIER9.all &= MG94;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    EINT;
// Enable Global interrupt INTM
///**********************************************************///
    uint16 i = 0;

    if (((lengthB - 1) >> 4) > 0)
    {
        while (i < 16)
        {
            ScibRegs.SCITXBUF = SendBufferB[i
                    + (timesB - ((lengthB - 1) >> 4)) * 16];
            i++;
        }
        lengthB -= 16;
        ScibRegs.SCIFFTX.bit.TXINTCLR = 1;
    }
    else
    {
        while (i < lengthB)
        {
            ScibRegs.SCITXBUF = SendBufferB[i
                    + (timesB - ((lengthB - 1) >> 4)) * 16];
            i++;
        }
        lengthB = 0;
    }

//    ScibRegs.SCIFFTX.bit.TXINTCLR = 1;  //发送FIFO中断标志位。在此处如果清零会导致发送FIFO中断一直产生，可以清空此为使进入发送中断
    PieCtrlRegs.PIEACK.all = 0x0100;
//    EINT;

///**********************************************************///
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;
///**********************************************************///
}
/***********************************************************************
* 函 数 名: InitSCI_FIFO()
*
* 功能描述: SCIA和SCIB的FIFO初始化
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void InitSCI_FIFO(void)
{
#if SCIA
    //SCIA FIFO设置
    SciaRegs.SCIFFTX.bit.SCIRST = 1;    //SCI FIFO重新开始发送
    SciaRegs.SCIFFTX.bit.SCIFFENA = 1;    //使能SCI FIFO
    SciaRegs.SCIFFTX.bit.TXFIFOXRESET = 1;    //重新使能发送FIFO
    SciaRegs.SCIFFTX.bit.TXFFST = 0;
    SciaRegs.SCIFFTX.bit.TXFFINT = 0;
    SciaRegs.SCIFFTX.bit.TXINTCLR = 1;    //清除发送FIFO中断标志位TXFFINT
    SciaRegs.SCIFFTX.bit.TXFFIENA = 1;    //使能发送FIFO中断
    SciaRegs.SCIFFTX.bit.TXFFILIL = 0x0;

    SciaRegs.SCIFFRX.bit.RXFFOVF = 0;
    SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;    //重新使能接收FIFO
    SciaRegs.SCIFFRX.bit.RXFIFST = 0;
    SciaRegs.SCIFFRX.bit.RXFFINT = 0;
    SciaRegs.SCIFFRX.bit.RXFFINTCLR = 1;    //清除接收FIFO中断标志位RXFFINT
    SciaRegs.SCIFFRX.bit.RXFFIENA = 1;    //接收FIFO中断
    SciaRegs.SCIFFRX.bit.RXFFIL = 1;    //接收FIFO中断级位设置为1

    SciaRegs.SCIFFCT.all=0x0;    //禁止自动波特率检测校准/FIFO发送缓冲器到发送移为寄存器间传送延迟为0
#endif
#if SCIB
    //SCIB FIFO设置
    ScibRegs.SCIFFTX.bit.SCIRST = 1;    //SCI FIFO重新开始发送
    ScibRegs.SCIFFTX.bit.SCIFFENA = 1;    //使能SCI FIFO
    ScibRegs.SCIFFTX.bit.TXFIFOXRESET = 1;    //重新使能发送FIFO
    ScibRegs.SCIFFTX.bit.TXFFST = 0;
    ScibRegs.SCIFFTX.bit.TXFFINT = 0;
    ScibRegs.SCIFFTX.bit.TXINTCLR = 1;    //清除发送FIFO中断标志位TXFFINT
    ScibRegs.SCIFFTX.bit.TXFFIENA = 1;    //使能发送FIFO中断
    ScibRegs.SCIFFTX.bit.TXFFILIL = 0x0;

    ScibRegs.SCIFFRX.bit.RXFFOVF = 0;
    ScibRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
    ScibRegs.SCIFFRX.bit.RXFIFORESET = 1;    //重新使能接收FIFO
    ScibRegs.SCIFFRX.bit.RXFIFST = 0;
    ScibRegs.SCIFFRX.bit.RXFFINT = 0;
    ScibRegs.SCIFFRX.bit.RXFFINTCLR = 1;    //清除接收FIFO中断标志位RXFFINT
    ScibRegs.SCIFFRX.bit.RXFFIENA = 1;    //接收FIFO中断
    ScibRegs.SCIFFRX.bit.RXFFIL = 1;    //接收FIFO中断级位设置为1

    ScibRegs.SCIFFCT.all=0x0;    //禁止自动波特率检测校准/FIFO发送缓冲器到发送移为寄存器间传送延迟为0
#endif
}
/***********************************************************************
* 函 数 名: TransSCIA_Char()
*
* 功能描述: SCIA发送字节的函数
*
* 输入参数1: uint16 character    发送字节，低八位
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void TransSCIA_Char(uint16 character)
{
    while (SciaRegs.SCIFFTX.bit.TXFFST != 0) {}    //等待发送FIFO清空
    SciaRegs.SCITXBUF = character;    //将要发送的单个字节写入发送FIFO
}
/***********************************************************************
* 函 数 名: TransSCIB_Char()
*
* 功能描述: SCIB发送字节的函数
*
* 输入参数1: uint16 character    发送字节，低八位
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void TransSCIB_Char(uint16 character)
{
    while (ScibRegs.SCIFFTX.bit.TXFFST != 0) {}    //等待发送FIFO清空
    ScibRegs.SCITXBUF = character;    //将要发送的单个字节写入发送FIFO
}
/***********************************************************************
* 函 数 名: TranSCIA_Array_FIFO()
*
* 功能描述: SCIA发送数组的函数,16级FIFO
*
* 输入参数1: uint16 *array    需要发送的数组地址
*
* 输入参数2: uint16 L    需要发送的数组长度
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void TranSCIA_Array_FIFO(uint16 *array, uint16 L)
{
    uint16 i;
    i = 0;
    lengthA = L;
    timesA = (lengthA-1) >> 4;
    while(i < L)
    {
        SendBufferA[i] = *(array + i);
        i++;
    }
    SciaRegs.SCIFFTX.bit.TXINTCLR = 1;

}

/***********************************************************************
* 函 数 名: TranSCIB_Array_FIFO()
*
* 功能描述: SCIB发送数组的函数,16级FIFO
*
* 输入参数1: uint16 *array    需要发送的数组地址
*
* 输入参数2: uint16 L    需要发送的数组长度
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void TranSCIB_Array_FIFO(uint16 *array, uint16 L)
{
    uint16 i;
    i = 0;
    lengthB = L;
    timesB = (lengthB-1) >> 4;
    while(i < L)
    {
        SendBufferB[i] = *(array + i);
        i++;
    }
    ScibRegs.SCIFFTX.bit.TXINTCLR = 1;

}

