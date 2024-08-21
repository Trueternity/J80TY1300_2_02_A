//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: CAN.c

// 文件版本: 1.5

// 文件描述: ECan模块操作函数源文件

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.4.22--初始发布
// 1.1--程智浩-2020.4.23--添加应用层函数，修改发送消息底层代码
// 1.2--程智浩-2020.4.26--移动应用层函数至Can_ASW.c
// 1.3--xdx-2020.9.15--内容移植，增添注释，配置优化
// 1.4--xdx-2020.10.12--更改文档注释规范
// 1.5--xdx-2020.10.26--针对新4kw驱动板进行适配调试和修改
//***************************************************************************

#include "CAN.h"

/***********************************************************************
* 函 数 名: CanInit()
*
* 功能描述: CAN配置初始化
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void InitCan(void)
{
    struct ECAN_REGS ECanaShadow;

    EALLOW;
    GpioMuxRegs.GPFMUX.bit.CANRXA_GPIOF7=1;     // CANRXA 配置为CAN接收引脚
    GpioMuxRegs.GPFMUX.bit.CANTXA_GPIOF6=1;     // CANTXA 配置为CAN发送引脚

    ECanaShadow.CANTIOC.all = ECanaRegs.CANTIOC.all;
    ECanaShadow.CANTIOC.bit.TXFUNC = 1;
    ECanaRegs.CANTIOC.all = ECanaShadow.CANTIOC.all;
    ECanaShadow.CANRIOC.all = ECanaRegs.CANRIOC.all;
    ECanaShadow.CANRIOC.bit.RXFUNC = 1;
    ECanaRegs.CANRIOC.all = ECanaShadow.CANRIOC.all;

    // 初始化所有主设备控制区域为0，MCF所有的位都初始化为0
    //SCC(标准)模式只有0~15号邮箱
    ECanaShadow.CANME.all = 0;      //修改邮箱前先禁用
    ECanaMboxes.MBOX0.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX1.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX2.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX3.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX4.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX5.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX6.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX7.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX8.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX9.MSGCTRL.all  = 0x00000000;
    ECanaMboxes.MBOX10.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX11.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX12.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX13.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX14.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX15.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX16.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX17.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX18.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX19.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX20.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX21.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX22.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX23.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX24.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX25.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX26.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX27.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX28.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX29.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX30.MSGCTRL.all = 0x00000000;
    ECanaMboxes.MBOX31.MSGCTRL.all = 0x00000000;

    /* 配置邮箱0为接收邮箱，16为发送邮箱 (0为发送)*/
    ECanaRegs.CANMD.all = 0x00000001;

    /* 设置邮箱的ID */
    //IDE=0为标准帧，ID28~18有效；IDE=1为扩展帧，ID28~0有效。
    ECanaMboxes.MBOX0.MSGID.bit.STDMSGID  = 0x0100;
    ECanaMboxes.MBOX0.MSGID.bit.AME = 1;    //使能接收屏蔽

//    ECanaMboxes.MBOX0.MSGID.bit.IDE = 0;
    ECanaMboxes.MBOX16.MSGID.bit.IDE = 0; // 发送采用标准帧
    ECanaMboxes.MBOX16.MSGID.bit.STDMSGID = 0x100;
    ECanaMboxes.MBOX17.MSGID.bit.IDE = 0; // 发送采用标准帧
    ECanaMboxes.MBOX17.MSGID.bit.STDMSGID = 0x101;
    ECanaMboxes.MBOX18.MSGID.bit.IDE = 0; // 发送采用标准帧
    ECanaMboxes.MBOX18.MSGID.bit.STDMSGID = 0x102;
    ECanaMboxes.MBOX19.MSGID.bit.IDE = 0; // 发送采用标准帧
    ECanaMboxes.MBOX19.MSGID.bit.STDMSGID = 0x103;

    /* 设置发送优先级 */
    ECanaMboxes.MBOX0.MSGCTRL.bit.TPL  = 0;     //优先级只存在于发送邮箱
    ECanaMboxes.MBOX16.MSGCTRL.bit.TPL = 0;
    ECanaMboxes.MBOX17.MSGCTRL.bit.TPL = 0;
    ECanaMboxes.MBOX18.MSGCTRL.bit.TPL = 0;
    ECanaMboxes.MBOX19.MSGCTRL.bit.TPL = 0;

    /* 设置16号邮箱的屏蔽寄存器，可以为扩展帧或是标准帧 */
    // 过滤时忽略所有的ID（全通过）
    ECanaLAMRegs.LAM0.all = 0xFFFFFFFF;

    ECanaLAMRegs.LAM16.all = 0xFFFFFFFF;
    ECanaLAMRegs.LAM17.all = 0xFFFFFFFF;
    ECanaLAMRegs.LAM18.all = 0xFFFFFFFF;
    ECanaLAMRegs.LAM19.all = 0xFFFFFFFF;

    /* 设置邮箱的数据长度 */
    ECanaMboxes.MBOX0.MSGCTRL.bit.DLC = 8;    // 接收邮箱的数据长度为1
    ECanaMboxes.MBOX16.MSGCTRL.bit.DLC = 8;   // 发送邮箱的数据长度为8
    ECanaMboxes.MBOX17.MSGCTRL.bit.DLC = 8;   // 发送邮箱的数据长度为8
    ECanaMboxes.MBOX18.MSGCTRL.bit.DLC = 8;   // 发送邮箱的数据长度为8
    ECanaMboxes.MBOX19.MSGCTRL.bit.DLC = 8;   // 发送邮箱的数据长度为8

    /* 没有远方应答帧被请求 */
    ECanaMboxes.MBOX0.MSGCTRL.bit.RTR = 0;
    ECanaMboxes.MBOX16.MSGCTRL.bit.RTR = 0;
    ECanaMboxes.MBOX17.MSGCTRL.bit.RTR = 0;
    ECanaMboxes.MBOX18.MSGCTRL.bit.RTR = 0;
    ECanaMboxes.MBOX19.MSGCTRL.bit.RTR = 0;

    /* 邮箱使能Mailbox0和Mailbox16 */
    ECanaShadow.CANME.all = ECanaRegs.CANME.all;    //修改后使能
    ECanaShadow.CANME.bit.ME0  = 1;
    ECanaShadow.CANME.bit.ME16 = 1;
    ECanaShadow.CANME.bit.ME17 = 1;
    ECanaShadow.CANME.bit.ME18 = 1;
    ECanaShadow.CANME.bit.ME19 = 1;
    ECanaRegs.CANME.all = ECanaShadow.CANME.all;

    /* 设置邮箱中断屏蔽寄存器 */

    ECanaShadow.CANMIM.all = ECanaRegs.CANMIM.all;
    ECanaShadow.CANMIM.all = 0x000F0001;    //使能0、16号邮箱中断
    ECanaRegs.CANMIM.all   = ECanaShadow.CANMIM.all;


    /* 设置CAN时钟操作 */

    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CCR = 1;
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;


    //CPU请求向CANBTC和CANGAM写配置信息，该位置1后必须等到CANED.CCE为1，才能
    //对CANBTC进行操作。
    do
    {
        ECanaShadow.CANES.all = ECanaRegs.CANES.all;
    }
    while(ECanaShadow.CANES.bit.CCE != 1);


    /*系统主频设置为150MHz*/
    /*设置CAN的预分频系数(BRPREG+1)=20 feeds a 7.5MHz CAN clock*/
    // 250kbps    BRPREG=39 TSEG2REG=7 TSEG1REG=5
    // 500kbps    BRPREG=19 TSEG2REG=4 TSEG1REG=8

    /*7.5MHz/(4+8+3)=500Kbps*/
    //!!!28335为75M，且TSEG1RE >= TSEG2REG;
    // (2812)目前系统主频为150MHz，波特率为150M/((BRPREG+1)*(TSEG2REG+TSEG1REG+3)=150M/(30*10)=500kbps

    ECanaShadow.CANBTC.bit.BRPREG   = 9; // 150e6/( (9+1)*(2+10+3) ) = 1000kbps  !!!28335为75M，且TSEG1REG要大于等于
    ECanaShadow.CANBTC.bit.SAM = 1;
    ECanaShadow.CANBTC.bit.TSEG2REG = 2;
    ECanaShadow.CANBTC.bit.TSEG1REG = 10;
    ECanaRegs.CANBTC.all = ECanaShadow.CANBTC.all;

    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CCR = 0;      //配置完CCR清零
    ECanaShadow.CANMC.bit.ABO = 1;
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;


    //完成配置，恢复普通模式
    do
    {
        ECanaShadow.CANES.all = ECanaRegs.CANES.all;
    }
    while(ECanaShadow.CANES.bit.CCE != 0);      //等待CCE位清零

    // 配置eCAN的模式

    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
//    ECanaShadow.CANMC.bit.SUSP = 1;     //FREE模式
    ECanaShadow.CANMC.bit.STM  = 0;     //工作在正常模式
    ECanaShadow.CANMC.bit.SCB  = 1;     //工作在ecan模式
    ECanaShadow.CANMC.bit.DBO  = 0;     //LSB为1
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;


    /* 清除所有应答标识位 */
    ECanaShadow.CANTA.all = 0xFFFFFFFF;

    /* 清除所有的邮箱信息接收标识位 */
    ECanaShadow.CANRMP.all = ECanaRegs.CANRMP.all;
    ECanaShadow.CANRMP.all = 0xFFFFFFFF;
    ECanaRegs.CANRMP.all   = ECanaShadow.CANRMP.all;    /* Clear all RMPn bits */

    /* 清除所有的邮箱中断标志位 */
    ECanaShadow.CANGIF0.all = ECanaRegs.CANGIF0.all;
    ECanaShadow.CANGIF1.all = ECanaRegs.CANGIF1.all;
    ECanaShadow.CANGIF0.all = 0xFFFFFFFF;   //全局中断标志寄存器0
    ECanaShadow.CANGIF1.all = 0xFFFFFFFF;   //全局中断标志寄存器1
    ECanaRegs.CANGIF0.all   = ECanaShadow.CANGIF0.all;
    ECanaRegs.CANGIF1.all   = ECanaShadow.CANGIF1.all;

    /*设置全局中断屏蔽寄存器*/

    ECanaShadow.CANGIM.all  = ECanaRegs.CANGIM.all;
    //所有其他中断屏蔽，所有全局中断映射至ECAN1INT中断线上
    ECanaShadow.CANGIM.all  = 0xFFFFFFFF;
    ECanaRegs.CANGIM.all    = ECanaShadow.CANGIM.all;


    /* 邮箱使能Mailbox0和Mailbox16 */
    ECanaShadow.CANME.all = ECanaRegs.CANME.all;
    ECanaShadow.CANME.bit.ME0  = 1;
    ECanaShadow.CANME.bit.ME16 = 1;
    ECanaShadow.CANME.bit.ME17 = 1;
    ECanaShadow.CANME.bit.ME18 = 1;
    ECanaShadow.CANME.bit.ME19 = 1;
    ECanaRegs.CANME.all = ECanaShadow.CANME.all;

    /* Mailbox0和Mailbox16中断线设置 */
    ECanaShadow.CANMIL.all = ECanaRegs.CANMIL.all;
    ECanaShadow.CANMIL.bit.MIL0  = 0;
    ECanaShadow.CANMIL.bit.MIL16 = 1;
    ECanaShadow.CANMIL.bit.MIL17 = 1;
    ECanaShadow.CANMIL.bit.MIL18 = 1;
    ECanaShadow.CANMIL.bit.MIL19 = 1;
    ECanaRegs.CANMIL.all = ECanaShadow.CANMIL.all;

    EDIS;
}

int g_MessageReceiveCount = 0;

/***********************************************************************
* 函 数 名: ISRECan0()
*
* 功能描述: eCAN中断0中断服务子程序,邮箱0为接收邮箱
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
interrupt void ISRECan0(void)
{
    unsigned int  MessageRecID = 0;
    unsigned char MessageRecData = 0;

    // 响应中断寄存器清除,写1清0,进而才能接收下一外围中断
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

    // 判断中断的邮箱号是否为0；然后接受邮箱中的数据、存储
    if(0x0 == ECanaRegs.CANGIF0.bit.MIV0)
    {
        MessageRecID   = ECanaMboxes.MBOX0.MSGID.bit.STDMSGID;
        MessageRecData = ECanaMboxes.MBOX0.MDL.byte.BYTE3 + ( ECanaMboxes.MBOX0.MDL.byte.BYTE2 << 8 );
        GetCANCommand(MessageRecID, MessageRecData);
    }

    g_MessageReceiveCount++;
    // 清除CAN信息接收到标识，从而可以接收下一段总线数据
    ECanaRegs.CANRMP.bit.RMP0 = 1;

    EINT;
}
/***********************************************************************
* 函 数 名: ISRECan1()
*
* 功能描述: eCAN中断1中断服务子程序 邮箱16为发送邮箱
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
interrupt void ISRECan1(void)
{
    //响应中断寄存器清除,写1清0,进而才能接收下一外围中断
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

    // 判断是否为错误中断
    /*if((ECanaRegs.CANGIF0.all | 0x03FF00) != 0x0)
    {
        ECanaRegs.CANGIF0.all = 0xFFFFFFFF;
    }
    if((ECanaRegs.CANGIF1.all | 0x03FF00) != 0x0)
    {
        ECanaRegs.CANGIF1.all = 0xFFFFFFFF;
    }*/
    EINT;
}

int g_MessageSendCount= 0;
/***********************************************************************
* 函 数 名: SendMessage()
*
* 功能描述: eCAN中断1中断服务子程序 邮箱16为发送邮箱
*
* 输入参数1: uint16 MailDataL
*
* 输入参数2: uint16 MailDataH
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void SendMessage(uint16 MailID, uint16 MailboxNo, uint16 MailData1H, uint16 MailData1L, uint16 MailData2H, uint16 MailData2L)
{
    struct ECAN_REGS ECanaShadow;
    uint32 Postive_logic = (uint32)1 << MailboxNo;
    uint32 Negtive_logic = !Postive_logic;
    uint32 MailData1 = ((uint32)MailData1H << 16) + (uint32)MailData1L;
    uint32 MailData2 = ((uint32)MailData2H << 16) + (uint32)MailData2L;

    /* 禁止邮箱 */
    ECanaShadow.CANME.all = ECanaRegs.CANME.all;
    ECanaShadow.CANME.all &= Negtive_logic;
    ECanaRegs.CANME.all = ECanaShadow.CANME.all;

    /* 写CANMC请求改变数据区 */
    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CDR = 1;
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

    switch( MailboxNo )
    {
    case 16:
                /* 写消息标识符 */
        ECanaMboxes.MBOX16.MSGID.bit.STDMSGID = MailID;

        /* 在消息控制寄存器中写DLC区 */
        ECanaMboxes.MBOX16.MSGCTRL.bit.DLC = 8;
        ECanaMboxes.MBOX16.MDL.all = MailData1;
        ECanaMboxes.MBOX16.MDH.all = MailData2;
        break;
    case 17:
                /* 写消息标识符 */
        ECanaMboxes.MBOX17.MSGID.bit.STDMSGID = MailID;

        /* 在消息控制寄存器中写DLC区 */
        ECanaMboxes.MBOX17.MSGCTRL.bit.DLC = 8;
        ECanaMboxes.MBOX17.MDL.all = MailData1;
        ECanaMboxes.MBOX17.MDH.all = MailData2;
        break;
    case 18:
                /* 写消息标识符 */
        ECanaMboxes.MBOX18.MSGID.bit.STDMSGID = MailID;

        /* 在消息控制寄存器中写DLC区 */
        ECanaMboxes.MBOX18.MSGCTRL.bit.DLC = 8;
        ECanaMboxes.MBOX18.MDL.all = MailData1;
        ECanaMboxes.MBOX18.MDH.all = MailData2;
        break;
    case 19:
                /* 写消息标识符 */
        ECanaMboxes.MBOX19.MSGID.bit.STDMSGID = MailID;

        /* 在消息控制寄存器中写DLC区 */
        ECanaMboxes.MBOX19.MSGCTRL.bit.DLC = 8;
        ECanaMboxes.MBOX19.MDL.all = MailData1;
        ECanaMboxes.MBOX19.MDH.all = MailData2;
        break;

    default:
        break;

    }

    /* 配置MailBox16作为发送邮箱 */
    ECanaShadow.CANMD.all = ECanaRegs.CANMD.all;
    ECanaRegs.CANMD.all &= Negtive_logic;
    ECanaRegs.CANMD.all = ECanaShadow.CANMD.all;

    /* 恢复CAN的正常操作 */
    ECanaShadow.CANMC.all = ECanaRegs.CANMC.all;
    ECanaShadow.CANMC.bit.CDR = 0;
    ECanaRegs.CANMC.all = ECanaShadow.CANMC.all;

    ECanaShadow.CANME.all = ECanaRegs.CANME.all;
    ECanaShadow.CANME.all |= Postive_logic;
    ECanaRegs.CANME.all = ECanaShadow.CANME.all;

    /* 设置TRS请求发送标志，请求发送消息 */
    EALLOW;
    ECanaShadow.CANTRS.all = ECanaRegs.CANTRS.all;
    ECanaShadow.CANTRS.all |= Postive_logic;
    ECanaRegs.CANTRS.all = ECanaShadow.CANTRS.all;
    EDIS;
//    while( ( (ECanaRegs.CANTA.all & Postive_logic ) ) == 0 ){}
    ECanaShadow.CANTA.all = 0;
    ECanaShadow.CANTA.all |= Postive_logic;
    ECanaRegs.CANTA.all = ECanaShadow.CANTA.all;


    g_MessageSendCount++;
}
/***********************************************************************
* 函 数 名: GetCANCommand()
*
* 功能描述: 获取一次CAN指令
*
* 输入参数1: uint16 MessageRecID    邮箱ID
*
* 输入参数2: uint16 MessageRecData    邮箱内容 低16位
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
    uint16 Rec_1;
    uint16 Rec_2;
void GetCANCommand(uint16 MessageRecID, uint16 MessageRecData)
{
    Rec_1 = MessageRecID;
    Rec_2 = MessageRecData;
}


