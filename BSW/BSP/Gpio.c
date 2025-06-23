//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//  文件名: GPIO.c

// 文件版本: 1.3

// 文件描述: DSP2812 底层GPIO模块配置函数源文件

//***************************************************************************
//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--LYF-2020.8.17--初始发布
// 1.1--LYF-2020.8.20--更改文件名为Sensorless_GPIO.c
// 1.2--LYF-2020.9.28--修改内容： 增加EnableGPIO_PWMCPLD函数，使能CPLD输出PWM
//                            增加ForbidGPIO_PWMCPLD函数，禁止CPLD输出PWM
//                            增加void RESETPWM_OUTPUT函数，复位CPLD输出PWM
// 1.3--LYF-2020.10.13--增加ReadGPIO_Resolver函数，通过并口读取旋变位置信号
// 1.4--LYF-2020.11.19--增加PWM硬件保护引脚初始化
//***************************************************************************

#include "GPIO.h"     // DSP281x Headerfile Include File

/***********************************************************************
* 函 数 名   : InitGpio
* 功能描述 : Gpio初始化
* 输入         : 无
* 返回         ：  无
* 函数说明 ：
***********************************************************************/
void InitGPIO(void)
{

//   PWM引脚初始化
     EALLOW;
     GpioMuxRegs.GPAMUX.bit.PWM1_GPIOA0 = 1;    //PWM1
     GpioMuxRegs.GPAMUX.bit.PWM2_GPIOA1 = 1;    //PWM2
     GpioMuxRegs.GPAMUX.bit.PWM3_GPIOA2 = 1;    //PWM3
     GpioMuxRegs.GPAMUX.bit.PWM4_GPIOA3 = 1;    //PWM4
     GpioMuxRegs.GPAMUX.bit.PWM5_GPIOA4 = 1;    //PWM5
     GpioMuxRegs.GPAMUX.bit.PWM6_GPIOA5 = 1;    //PWM6
     GpioMuxRegs.GPDMUX.bit.T1CTRIP_PDPA_GPIOD0 = 0;    //PDPINTA

     GpioMuxRegs.GPADIR.bit.GPIOA0 = 1;    //配置PWM1引脚为输出引脚
     GpioMuxRegs.GPADIR.bit.GPIOA1 = 1;    //配置PWM2引脚为输出引脚
     GpioMuxRegs.GPADIR.bit.GPIOA2 = 1;    //配置PWM3引脚为输出引脚
     GpioMuxRegs.GPADIR.bit.GPIOA3 = 1;    //配置PWM4引脚为输出引脚
     GpioMuxRegs.GPADIR.bit.GPIOA4 = 1;    //配置PWM5引脚为输出引脚
     GpioMuxRegs.GPADIR.bit.GPIOA5 = 1;    //配置PWM6引脚为输出引脚
//// PWM输出芯片引脚初始化
//     GpioMuxRegs.GPBMUX.bit.CAP4Q1_GPIOB8 = 0; //配置GPIOB8为普通IO口  IO_EN
//     GpioMuxRegs.GPBDIR.bit.GPIOB8 = 1;        //配置GPIOB8引脚为输出引脚
//
//     GpioMuxRegs.GPAMUX.bit.TDIRA_GPIOA11 = 0; //配置GPIOA11为普通IO口  V28_S
//     GpioMuxRegs.GPADIR.bit.GPIOA11 = 1;       //配置GPIOB8引脚为输出引脚

//     GpioMuxRegs.GPAMUX.bit.C2TRIP_GPIOA14 = 0; //配置GPIOA11为普通IO口  V28_S
//     GpioMuxRegs.GPADIR.bit.GPIOA14 = 1;       //配置GPIOB8引脚为输出引脚
//
//     GpioMuxRegs.GPAMUX.bit.C1TRIP_GPIOA13 = 0; //配置GPIOA11为普通IO口  V28_S
//     GpioMuxRegs.GPADIR.bit.GPIOA13 = 1;       //配置GPIOB8引脚为输出引脚
//
//     GpioMuxRegs.GPEMUX.bit.XINT2_ADCSOC_GPIOE1 = 0;        //硬线控制信号
//     GpioMuxRegs.GPEDIR.bit.GPIOE1 = 0;

    // PWM输出芯片引脚初始化
    GpioMuxRegs.GPAMUX.bit.TCLKINA_GPIOA12 = 0; //配置GPIOB8为普通IO口  IO_EN
    GpioMuxRegs.GPADIR.bit.GPIOA12 = 1;        //配置GPIOB8引脚为输出引脚

    GpioMuxRegs.GPAMUX.bit.TDIRA_GPIOA11 = 0; //配置GPIOB8为普通IO口  IO_EN
    GpioMuxRegs.GPADIR.bit.GPIOA11 = 1;        //配置GPIOB8引脚为输出引脚

    GpioMuxRegs.GPBMUX.bit.PWM7_GPIOB0 = 0; //配置GPIOB8为普通IO口  IO_EN
    GpioMuxRegs.GPBDIR.bit.GPIOB0 = 1;        //配置GPIOB8引脚为输出引脚



         GpioMuxRegs.GPEMUX.bit.XINT2_ADCSOC_GPIOE1 = 0; //配置GPIOA11为普通IO口  V28_S
         GpioMuxRegs.GPEDIR.bit.GPIOE1 = 0;       //配置GPIOB8引脚为输出引脚


    /* 驱动模块电源控制信号 */
//    GpioMuxRegs.GPAMUX.bit.CAP3QI1_GPIOA10 = 0;
//    GpioMuxRegs.GPADIR.bit.GPIOA10 = 1;

    /* 硬线启停信号  */
    //     GpioMuxRegs.GPEMUX.bit.XINT2_ADCSOC_GPIOE1 = 0;        //硬线控制信号
    //     GpioMuxRegs.GPEDIR.bit.GPIOE1 = 0;
//    GpioMuxRegs.GPAMUX.bit.CAP2Q2_GPIOA9 = 0;
//    GpioMuxRegs.GPADIR.bit.GPIOA9 = 0;

     //   SCI引脚初始化
//     GpioMuxRegs.GPFMUX.bit.SCITXDA_GPIOF4 = 1;    //配置F4引脚为SCIA发送引脚
//     GpioMuxRegs.GPFMUX.bit.SCIRXDA_GPIOF5 = 1;    //配置F5引脚为SCIA接收引脚
     GpioMuxRegs.GPGMUX.bit.SCITXDB_GPIOG4 = 1;    //配置G4引脚为SCIB发送引脚
     GpioMuxRegs.GPGMUX.bit.SCIRXDB_GPIOG5 = 1;    //配置G5引脚为SCIB接收引脚

//   SPI引脚初始化
    GpioMuxRegs.GPFMUX.bit.SPISIMOA_GPIOF0 = 1;    //配置F0引脚为SPI发送引脚
    GpioMuxRegs.GPFMUX.bit.SPISOMIA_GPIOF1 = 1;    //配置F1引脚为SPI接收引脚
    GpioMuxRegs.GPFMUX.bit.SPICLKA_GPIOF2 = 1;    //配置F2引脚为SPI时钟引脚
    GpioMuxRegs.GPFDIR.bit.GPIOF3 = 1;              //F3配置为输出口
     EDIS;

}


/***********************************************************************
* 函 数 名   : EnableGPIO_PWMCPLD
* 功能描述 : 使能CPLD中PWM信号输出
* 输入         : 无
* 返回         ：  无
* 函数说明 ：
***********************************************************************/
void EnableGPIO_PWMCPLD(void)
{
//    GpioDataRegs.GPFSET.bit.GPIOF7 = 1;    //F7高电平使能CPLD中PWM信号输出
}


/***********************************************************************
* 函 数 名   : ForbidGPIO_PWMCPLD
* 功能描述 : 封锁CPLD中PWM信号输出
* 输入         : 无
* 返回         ：  无
* 函数说明 ：
***********************************************************************/
void ForbidGPIO_PWMCPLD(void)
{
//    GpioDataRegs.GPFCLEAR.bit.GPIOF7 = 1;    //F7低电平关闭CPLD中PWM信号输出
}

/***********************************************************************
* 函 数 名   : void RESETPWM_OUTPUT(void)
* 功能描述 : 复位CPLD中PWM信号输出
* 输入         : 无
* 返回         ：  无
* 函数说明 ：
***********************************************************************/
void RESETPWM_OUTPUT(void)   //复位故障信号，重新使能74HC245
{
//    GpioDataRegs.GPBCLEAR.bit.GPIOB11 = 1;     //复位故障信号
////
//    DELAY_US(10);                            //延时10us，若时间过短会重启失败
////
//    GpioDataRegs.GPBCLEAR.bit.GPIOB8 = 1; //复位IO_EN

}

/***********************************************************************
* 函 数 名   : ReadRslvr_Angle
* 功能描述 : 通过并口读取旋变输出位置值
* 输入         : 无
* 返回         ：  无
* 函数说明 ：
***********************************************************************/
//void ReadRslvr_Angle(sint16 *p_Theta)
//{
//    *p_Theta = GpioDataRegs.GPBDAT.all & 0x0FFF;    //通过并口直接读出旋变输出的位置值
//}
