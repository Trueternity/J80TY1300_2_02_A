//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Resolver.c

// 文件版本: 1.1

// 文件描述: 计算从旋变读取的位置和速度信号

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--LYF-2020.09.18--初始发布
// 1.1--LYF-2020.10.12--移除读取位置函数，更新函数注释
//***************************************************************************
#include "Resolver.h"
#include "GPIO.h"


/***********************************************************************
* 函 数 名  : InitRslvr()
* 功能描述 : 初始化AD2S1210芯片设置
* 输入       : 无
* 返回       ：函数执行状态标志，无符号字符型变量
*       TRUE(1)：表示函数执行成功
*       FALSE(0)：表示函数执行失败
* 函数说明  : 此函数配置ADC工作在单排序器模式，时钟频率为12.5MHz
*         排序器使用PWM下溢触发转换，转换结束后触发ADC中断
***********************************************************************/
void InitRslvr(void)
{
    GpioDataRegs.GPECLEAR.bit.GPIOE0 = 1;    //片选信号(CS)拉低，使能芯片
    GpioDataRegs.GPESET.bit.GPIOE1 = 1;    //SAMPLE信号，初始化时拉高
    GpioDataRegs.GPFSET.bit.GPIOF10 = 1;    //WR/FSYNC信号，初始时拉高
    GpioDataRegs.GPESET.bit.GPIOE2 = 1;    //RESET信号，初始时拉高
}

/***********************************************************************
* 函 数 名  : ReadRslvr_Angle()
* 功能描述 : 读取AD2S1210计算的旋变角度值
* 输入       : angle：需要读取的角度变量地址，数据类型为16位有符号整型
* 返回       ：函数执行状态标志，无符号整型变量
*       TRUE(1)：表示函数执行成功
*       FALSE(0)：表示函数执行失败
* 函数说明  : 此函数实现AD2S1210普通模式下读取角度值
***********************************************************************/
uint16 ReadRslvr_Angle(sint16 *angle)
{
    uint16 data_temp, status = 1;
    GpioDataRegs.GPECLEAR.bit.GPIOE1 = 1;    //SAMPLE信号拉低，更新寄存器
    DELAY_US(1);
    GpioDataRegs.GPFCLEAR.bit.GPIOF10 = 1;    //同步帧信号(WR/FSYNC)拉低

    //读取位置信息
    status = status & TransSPIA_Char(0x1111);    //发送16位伪数据来启动SPI传输

    DELAY_US(16);
    status = status & RecvSPIA_Char(&data_temp);    //接收高16位角度数据

    //读取故障信息
//    status = status & TransSPIA_Char(0x1111);    //发送16位伪数据来启动SPI传输
//    while(SpiaRegs.SPISTS.bit.INT_FLAG == 0){}    //等待SPI接收数据
//    status = status & RecvSPIA_Char(&fault_temp);    //接收高16位角度数据
//    DELAY_US(1);

    GpioDataRegs.GPFSET.bit.GPIOF10 = 1;    //同步帧信号(WR/FSYNC)拉高，结束传输
    GpioDataRegs.GPESET.bit.GPIOE1 = 1;     //SAMPLE信号拉高，便于下次更新

    SpiaRegs.SPICCR.bit.SPISWRESET = 1;    //SPI准备发送或接收下一字
    *angle = ((sint16)(data_temp >> 2) - 8192) << 2;     //将16位无符号整型（0-65535对应0-360度）角度值读出

//    *angle = (sint16)(data_temp >> 2);     //将16位无符号整型（0-65535对应0-360度）角度值读出
//    *fault = fault_temp;
    return status;
}

/***********************************************************************
* 函 数 名  : GetRslvr_Fault()
* 功能描述 : 读取AD2S1210的故障信号
* 输入       : uint16 *fault：需要读取的故障变量地址
* 返回       ：函数执行状态标志，无符号整型变量
*       TRUE(1)：表示函数执行成功
*       FALSE(0)：表示函数执行失败
* 函数说明  : 此函数实现AD2S1210配置模式下读取并清除故障信号
***********************************************************************/
uint16 GetRslvr_Fault(void)
{
    uint16 i;
    uint16 fault_temp, status = 1;
    SpiaRegs.SPICCR.bit.SPICHAR = 0x7;    //SPI传输字长设置为8
    GpioDataRegs.GPECLEAR.bit.GPIOE1 = 1;    //SAMPLE信号拉低
    for(i = 0; i < 5; i++){}    //延时34ns
    GpioDataRegs.GPESET.bit.GPIOE1 = 1;    //SAMPLE信号拉高
    for(i = 0; i < 5; i++){}    //延时34ns
    GpioDataRegs.GPFCLEAR.bit.GPIOF10 = 1;    //同步帧信号(WR/FSYNC)拉低
    for(i = 0; i < 2; i++){}    //延时13ns
    status = status & TransSPIA_Char(0xFF00);    //发送故障寄存器地址
    while(SpiaRegs.SPISTS.bit.INT_FLAG == 0){}    //等待SPI接收数据
    status = status & RecvSPIA_Char(&fault_temp);    //接收8位故障数据
    for(i = 0; i < 2; i++){}    //延时13ns
    GpioDataRegs.GPFSET.bit.GPIOF10 = 1;    //同步帧信号(WR/FSYNC)拉高，结束传输
    for(i = 0; i < 2; i++){}    //延时13ns


    GpioDataRegs.GPECLEAR.bit.GPIOE1 = 1;    //SAMPLE信号拉低
    for(i = 0; i < 2; i++){}    //延时13ns
    GpioDataRegs.GPESET.bit.GPIOE1 = 1;     //SAMPLE信号拉高，便于下次更新

    SpiaRegs.SPICCR.bit.SPICHAR = 0xF;    //SPI传输字长恢复为16
    SpiaRegs.SPICCR.bit.SPISWRESET = 1;    //SPI准备发送或接收下一字
//    *fault = fault_temp;
    return status;
}



/***********************************************************************
* 函 数 名: Calc_Speed()
*
* 功能描述: 根据位置计算速度函数
*
* 输入参数1: RESOLVER_STRUCT *p    旋变结构体变量地址
*
* 返回值:    无
*
* 函数说明:  此函数通过读取旋变解算位置，使用滑动平均计算旋转速度，速度值为Q5
***********************************************************************/
void Calc_Speed(RESOLVER_STRUCT *p)
{
    sint16 m_ctr;
    sint32 m_speedsum = 0;
    p->speed = (sint16)(p->theta - p->theta_old);
    p->speed = p->speed * 73;    //speed（rpm）= Δtheta/65536/4*10k*60 << 5
    p->speed_filter[p->speed_ctr] = p->speed;
    p->speed_ctr ++;
    if(p->speed_ctr > 127)
    {
        p->speed_ctr = 0;
    }
    for(m_ctr = 0;m_ctr < 128; m_ctr ++)
    {
        m_speedsum += p->speed_filter[m_ctr];
    }
    p->speed = (sint16)(m_speedsum >> 7);
    p->theta_old = p->theta;
}


/***********************************************************************
* 函 数 名: Calc_Angle()
*
* 功能描述: 根据旋变读取位置计算电角度值
*
* 输入参数1: RESOLVER_STRUCT *p    旋变结构体变量地址
*
* 返回值:    无
*
* 函数说明:  此函数通过读取旋变解算位置来与初始位置作差来计算当前相对于零点的位置，
*         由于电机为4对极，左移2位转换为电角度
***********************************************************************/
void Calc_Angle(RESOLVER_STRUCT *p)
{
    p->theta_m = - (p->theta_read + p->theta_init);
    p->theta = p->theta_m << 2;
}


