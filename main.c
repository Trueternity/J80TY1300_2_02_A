//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
// 文件名: main.c

// 文件版本: V0.5

// 文件描述: 包括主函数和主中断函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// V0.1--2020.09.10--完成底层软件配置
// V0.2--2020.10.10--完成IF功能，软件框架待整理
// V0.3--2020.10.11--对整个工程进行整理
/*                   新建BSP文件家，存放自己编写的底层函数
 *                   新建Debug.c/.h文件，存放测试函数
 *                   新建Interrupt.c/.h文件，存放中断函数配置函数、中断相应位清除函数
 *                   新增CalcRamp.c/.h文件，实现斜坡函数功能
 *                   修改PWM函数接口，增加PWM更新占空比函数
 *                   新增CalcCurrent.c/.h，将ADC.c中的计算电流零点函数移动到该文件中
 *                   新增CalcTemperature.c/.h，计算温度函数
 * V0.3.1--2020.10.12--新增EVBTimer.c/.h，增加10ms和100ms时间中断
 *                   新增CalcSpeed.c/.h，做速度计算
 * V0.4--2020.10.13--进行GPIO、PWM模块检测与注释更新
 *                 --优化Resolver中速度计算函数
 *                 --增加Math_func中Abs函数
 *                 --进行ADC、CalcCurrent、Math_func模块检测与规范
 *                 --IF标幺系统优化完成，整体IF功能测试完成
 * V0.5--2020.10.13--更新ACR.c/.h与DriverPara.c文件
 *                 --添加SMO.c/.h文件
 * V0.5.1--2020.10.13--更新Resolver.c文件，通过配置模式解决AD2S1210故障问题
 * V0.5.2--2020.10.23--GlobalFlag在应用层调用框架的完善，参数自建在哪个时间段执行？？？？？？
 *                   --修改ACR.c，修改StateMachine.c
 * V0.5.3--2020.10.25--修改MotorPara.c/.h文件，更新电机参数
 *                   --更新ASR.c/.h文件，增加斜坡函数
 * V0.5.4--2020.11.04--增加滑模与锁相环函数
 * V0.5.5--2020.11.05--增加无传感器函数，实现IF切换到无传感器
 * V0.5.6--2020.11.06--增优化有传感器和无传感器的参数
 * V0.6--2021.01.12--将各调试用的参数使用变量进行替代，方便更改控制器和电机后的设置
 * V0.6.1--2021.04.24--将电流环和速度环PI控制器优化，解决电机极限运行情况下的积分饱和问题
*/
//***************************************************************************
#define JM71180_CS GpioDataRegs.GPFDAT.bit.GPIOF3

#define DRIVER_POWER_ENABLE GpioDataRegs.GPASET.bit.GPIOA10 = 1
#define DRIVER_POWER_DISABLE GpioDataRegs.GPACLEAR.bit.GPIOA10 = 1
#define HARD_CONTROL_SIGNAL GpioDataRegs.GPADAT.bit.GPIOA9

#define BIT_SET(var, bitPosition) ((var) |= (1 << (bitPosition)))
#define BIT_CLEAR(var, bitPosition) ((var) &= (1 << (bitPosition)))

void externalInterruptInit();
interrupt void externalInterruptIsr();

#include "GlobalVarible.h"
#include <Platform_Types.h>
#include <RS422.h>
#include "SCI.h"
#include "StateMachine.h"
#include "DSP281x_Device.h"
#include "DSP281x_Examples.h"
#include "PWM.h"
#include "ADC.h"
#include "CalcCurrent.h"
#include "SysCtrl.h"
#include "PieCtrl.h"
#include "PieVect.h"
#include "Gpio.h"
#include "CpuTimers.h"
#include "SVPWM.h"
#include "Resolver.h"
#include "CalcSpeed.h"
#include "Filter.h"

#include "Math_func.h"
#include "IQmath.h"
#include "Debug.h"
#include "Interrupt.h"
#include "EVBTimer.h"
#include "CAN.h"
#include "CanHost.h"
#include "Flash_API.h"
//#include "IQmathLib.h"

interrupt void MainISR(void);
interrupt void Timer1msISR(void);
interrupt void Timer10msISR(void);
interrupt void Timer100msISR(void);
interrupt void FaultISR(void);
void Read_adc(void);
void Run_speed(void);
void speed_set(void);
void run_alarm_1(void);
void run_alarm_2(void);

void run_JE(void);
void run_selfstop(void);
void Adc_Calibration0(void);
uint16 Adc_Calibration(uint16 adc_value);
void write_e2prom(Uint16 start_addr_w);
void read_e2prom(Uint16 start_addr_r);
void send_byte(Uint16 sdata);
void read_byte(void);
void Flash_Write_Flag(void);
extern driveStates_t  g_cntrState;
extern STATEMACHINE_TEST StateTest;
extern GLOBALFLAG_STRUCT GlobleFlag;

extern uint16 g_k_HV_Smp2PU;    //高压采样转化为标幺的系数
extern sint16 g_UqMax;  //q轴输出电压最大值（IQ14）
extern sint16 g_UqMin;  //q轴输出电压最小值（IQ14）
extern sint16 g_UdMax;  //d轴输出电压最大值（IQ14）
extern sint16 g_UdMin;  //d轴输出电压最小值（IQ14）
extern sint16 g_AsrOutMax;  //速度环输出电流最大值（IQ13）
extern sint16 g_AsrOutMin;  //速度环输出电流最小值（IQ13）
extern sint32 g_AsrIntgMax;  //速度环误差积分上限值（IQ14）
extern sint32 g_AsrIntgMin;  //速度环误差积分下限值（IQ14）
extern uint32 g_k_RIbase_Smp2PU;
extern sint16 test0003;
//ADC采样
boolean AdcInitDiag;
sint16 s_count = 0;
sint16 motornumber = 0;
uint16 RS422_FLAG = 0;

uint16 temp_m_flag1 = 0;
uint16 temp_m_flag2 = 0;
uint16 temp_c_flag = 0;
uint16 idc_flag_gj = 0;
uint16 idc_flag_gj001 = 0;//
uint16 idc_flag_gj002 = 0;//
uint16 idc_flag_stop = 0;
uint16 udc_flag1 = 0;
uint16 udc_flag2 = 0;
uint16 udc_flag3 = 0;
uint16 udc_flag4 = 0;
uint16 idc_JE_HF = 0;
uint16 udc_JE_HF = 0;
uint16 temp_m_JE_HF = 0;
uint16 iac_stop_HF = 0;       //相电流过流恢复
uint16 idc_stop_HF = 0;
uint16 temp_stop_HF = 0;      //电机过温停机恢复
uint16 udc_stop_HF = 0;       //电压恢复
uint16 run_stop_cnt = 0;      //保护停机延迟；
uint16 idc_zero = 0;
uint16 AFlag = 0;
/***********20210802新增变量*********/
sint16 ACPower_Temp = 0;
sint16 ACPower = 0;
sint16 ACPowerLim = 0;
sint16 SpeedRef_Temp = 0;
uint16 POWER_LIM_FLAG = 0;//限功率运行标志
int16 UDC_Temp = 0;
sint16 Vdc_Over_Sqrt_Three = 0;
sint16 Vdc_Over_Sqrt_ThreeLim = 0;
uint16 in_1 = 0,in_2 = 0,in_3 = 0,in_4 = 0;
sint16 IabcProLim = 175;//相电流保护初始值为35A
sint16 Is_Lim = 3145;

/********************************/

extern sint16 m_UdFeed;//D轴前馈量
extern sint16 m_UqFeed;//Q轴前馈量
extern sint16 g_AngleDiff;

uint16 LowVolFlag=0;
uint16 LowVolFlagDelay=0;
//#pragma CODE_SECTION(cpu_timer0_isr, "ramfuncs");
//#pragma CODE_SECTION(MaiISR, "ramfuncs");
//#pragma CODE_SECTION(cap2_isr, "ramfuncs");
//
//extern void MemCopy(Uint16 *SourceAddr, Uint16* SourceEndAddr, Uint16* DestAddr);
//extern Uint16 RamfuncsLoadStart;
//extern Uint16 RamfuncsLoadEnd;1200
//extern Uint16 RamfuncsRunStart;

void main(void)
 {

// Initialize System Control
    InitSysCtrl();

// FLASH

    MemCopy(&RamfuncsLoadStart,&RamfuncsLoadEnd,&RamfuncsRunStart);
    MemCopy(&Flash28_API_LoadStart,&Flash28_API_LoadEnd,&Flash28_API_RunStart);
    InitFlash();

// Initialize the PIE control registers to their default state.
    InitPieCtrl();

// Initialize the PIE vector table with pointers to the shell Interrupt
    InitPieVectTable();

/******Initialize GPIO**********/
    InitGPIO();

/******Initialize ADC**********/
    InitADC3();

/******Initialize SCI**********/
    InitSCIA();
    InitSCIB();
/******Initialize SPI**********/
    InitSPI();

/******Initialize PWM**********/
    // 100us周期，3us死区， PWMgao有效
    Initpwm(1000,210,TRUE);
    DisablePWM();
//驱动器参数初始化20240821增加
//    InitDriverParam(1);    //

//    EvaRegs.EVAIMRA.bit.PDPINTA = 1;    //使能功率驱动保护中断
//    EvaRegs.EVAIFRA.bit.PDPINTA = 1;    //复位功率驱动保护标志位

    GpioDataRegs.GPBCLEAR.bit.GPIOB8 = 1; //使能IO_EN
//    GpioDataRegs.GPASET.bit.GPIOA11 = 1;  //使能V28_S

/******Initialize Timer0*******/
    InitCpuTimers();
    ConfigCpuTimer(&CpuTimer0, 150, 1000);

/******Initialize EVB_Timer*******/
    Init_Timer10ms();
    Init_Timer100ms();
    //FLASE相关参数定义
    EALLOW;
    Flash_CPUScaleFactor = SCALE_FACTOR;
    Flash_CallbackPtr = 0;                  //关闭FLASH回调函数
    EDIS;
    //GlobleFlag.b_PWMDisEn=0;
    externalInterruptInit();
    Assign_ISR();

    Defult_State();

    EvbRegs.T3CON.bit.TENABLE  = 1;   // 使能T3CON使能
    EvbRegs.T4CON.bit.TENABLE  = 1;   // 使能T4CON使能

//    EvaRegs.EVAIFRA.bit.PDPINTA= 1;
    EALLOW;
    GpioMuxRegs.GPDMUX.bit.T1CTRIP_PDPA_GPIOD0 = 0;    //PDPINTA
    EDIS;
    EALLOW;
    PieVectTable.XINT1 = &FaultISR;
    EDIS;

//    EvaRegs.EVAIMRA.bit.PDPINTA = 1;    //使能功率驱动保护中断
//    EvaRegs.EVAIFRA.bit.PDPINTA = 1;    //复位功率驱动保护标志位  liuwei20220727增加
//    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;    // PDPINTA

    //20240428刘伟增加
    PieCtrlRegs.PIEIER1.bit.INTx4=1;
    XIntruptRegs.XINT1CR.bit.ENABLE = 1;//允许XINT1中断
    XIntruptRegs.XINT1CR.bit.POLARITY = 0;//下降沿触发ERTM
    EALLOW;
    GpioMuxRegs.GPEMUX.bit.XINT1_XBIO_GPIOE0 = 0;
    PieVectTable.XINT1 = &FaultISR;
    EDIS;
    EALLOW;

    //模拟量采集校正；
    Adc_Calibration0();



   while(1)
   {
       // Standby状态 进行应用层故障检测  何时关闭呢？？？？需要一直判断 故障处理部分考虑？？
       if(TRUE == GlobleFlag.b_DiagASWFaultEn)
       {
           // 在standby状态电流初始化采样中出现零点故障
           if(FALSE == AdcInitDiag)
           {
               StateTest.FaultState = 2;  // 零点故障等级位LV2
           }
       }
       if(Flash_Flag == 1)                               //仅执行一次，不允许在看门狗复位周期到之前，多次写FLASHB，
         {
           //关PWM及驱动电源；
           command = 0;
           DisablePWM();

              if(AFlag == 0)
              {
//                   GpioDataRegs.GPASET.bit.GPIOA11 = 0;
                  DRIVER_POWER_DISABLE;
                   AFlag = 1;
                   //写入后，读取，若不成功，则连续操作3次
                   Flash_Write_Flag();
              }
           }
       if(Oms_int_flag == 1)
       {
           Oms_int_flag = 0;

           if((motor_flag == 1)&&(Write_eprom_flag==0))
           {
                 Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
                 write_e2prom(0xFFF0);
                 Write_eprom_flag = 1;
           }

           run_alarm_2();
       }
   }
}


void Flash_Write_Flag()
{
    uint16 j = 0 ;
    //若写入不成功，最大允许擦写3次，确保成功。
    uint16 i = 0xAA55;
    FLASH_ST FlashStatus;
    FLASH_ST EraseStatus;
    uint16 *Flash_OFP_ptr;               //OFP加载标记字指针；
    uint16 OFP_Flag_Word= 0;             //加载标记字
    for(j=0;j<3;j++)
    {
        DINT;
        Flash_Erase((SECTORB),&EraseStatus);             //B扇区
        Flash_Program((uint16*)0x3F5000,&i,1,&FlashStatus);
        Flash_OFP_ptr = (uint16 *)0x3F5000;
        OFP_Flag_Word = *Flash_OFP_ptr;
        EINT;
        if(OFP_Flag_Word == 0xAA55)                      //写入成功
        {
            //开启看门狗，复位，保持接收两包，以保证双口RAM数据能够发送完成
            EnableDog();
            j = 3;
        }
    }
}

void externalInterruptInit() {
    EALLOW;
//    GpioMuxRegs.GPEMUX.bit.XINT2_ADCSOC_GPIOE1 = 1;
//    PieVectTable.XINT2 = &externalInterruptIsr;

    GpioMuxRegs.GPEMUX.bit.XINT1_XBIO_GPIOE0 = 1;
    PieVectTable.XINT1 = &FaultISR;
    EDIS;

    XIntruptRegs.XINT1CR.bit.ENABLE = 1;
    XIntruptRegs.XINT1CR.bit.POLARITY = 0;

//    XIntruptRegs.XINT2CR.bit.ENABLE = 1;
//    XIntruptRegs.XINT2CR.bit.POLARITY = 0;
}

interrupt void externalInterruptIsr() {
//    EvaRegs.COMCONA.bit.FCOMPOE = 0;

    run_selfstop();

    errors1 |= 0x0002;     //周期BIT故障
    errors1 |= 0x0040;     //严重故障
    errors2 |= 0x0001;     //母线过流停机

//    BIT_SET(errors2, 0); /* 璁剧疆姣嶇嚎杩囨祦鏁呴殰 */
//    BIT_SET(errors1, 1); /* 璁剧疆鍛ㄦ湡 BIT 鏁呴殰  */
//    BIT_SET(errors1, 6); /* 璁剧疆涓ラ噸鏁呴殰 */

    PieCtrlRegs.PIEIER1.bit.INTx5 = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP1;

}


/********************************************************************************************
* 函数名:MainISR
*
* 功能描述:0.1msADC中断服务函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 进行电流补偿值采样、电流环
********************************************************************************************/

interrupt void MainISR(void)
{

    static uint32 dz_speed_cnt = 0;
    GetADC_IsSampVal(&AdcSampVal);                                     //ADC读取电流值
    AdcSampVal.VdcMeas = (sint16)((((sint32)(AdcSampVal.ADC_270vRead)) * g_k_HV_Smp2PU) >> 10);  //已标幺，,电压标幺值标定为IQ14格式
//    AdcSampVal.VdcMeas = 16383;
    Vdc_Over_Sqrt_Three = (sint16)(((sint32)AdcSampVal.VdcMeas * 9459)>>14);//((1/squrt(3)))*16384 = 9459;
    Vdc_Over_Sqrt_ThreeLim = (sint16)(((sint32)Vdc_Over_Sqrt_Three*14746)>>14);//0.9

    // 判断是否进行电流零漂处理
    if((TRUE == GlobleFlag.b_InitADCSampValEn)&&
       (FALSE == GlobleFlag.b_PWMEn))                                  //检测初始化电流采样标志位
    {
        AdcInitDiag = CalcADC_IsInitVal(&AdcSampVal);                  //电流零点检测
    }

#if DEBUG_EN
    if ((Protocal_Swich.b_ProtocalSwichEn == 1) && (Protocal_Swich.b_ParameterSetEn == 1))
    {
        AcrPI_Q.ACR_Kp = ProtocalParRev422.AcrP;
        AcrPI_Q.ACR_Ki = ProtocalParRev422.AcrI;
        AcrPI_D.ACR_Kp = ProtocalParRev422.AcrP;
        AcrPI_D.ACR_Ki = ProtocalParRev422.AcrI;
        AsrPI.ASR_Kp = ProtocalParRev422.AsrP;
        AsrPI.ASR_Ki = ProtocalParRev422.AsrI;
        PLL.PLL_Kp = ProtocalParRev422.PLLP;
        PLL.PLL_Ki = ProtocalParRev422.PLLI;
        SMO.Smo_F = ProtocalParRev422.SMOF;
        SMO.Smo_G = ProtocalParRev422.SMOG;
        SMO.Smo_Ksw = ProtocalParRev422.SMOKSW;
//        SMO.SmoVol_fc = ProtocalParRev422.Volfc;
        g_AngleDiff = ProtocalParRev422.Volfc;
        IF_CURRENT = ProtocalParRev422.StartIF;
 //       g_AngleDiff = ProtocalParRev422.StartIF;

        Protocal_Swich.b_ParameterSetEn = 0;
    }
#endif

    if(TRUE == GlobleFlag.b_RunFOC)                    //检测ACR计算标志位
    {
        StartSensorless();               //无传感器运行函数
#if !DEBUG_EN
        if(PLL.PllESpeed_M < 1600)
        {
            if(dz_speed_cnt<120000)       //12S
            {
                dz_speed_cnt++;
            }
            else
            {
                dz_speed_cnt = 0;
                errors1 |= 0x0002;      //周期BIT故障
                errors1 |= 0x0020;      //堵转故障
                run_selfstop();
            }
        }else
        {
            dz_speed_cnt = 0;
        }
#endif
    }
    else
    {
        ResetSpeedCalc(1);
    }
    //程序保护及故障停机 ；
    run_alarm_1();
    ClcADCISR_ACK();
}

/********************************************************************************************
* 函数名:Timer1ms10usISR
*
* 功能描述:1ms中断服务函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: g_Timer10us每10us累加一次，累加够100次，代表经过了1ms，执行一次此函数
*        函数包含母线电压采样、状态机的运行、应用层故障检测
********************************************************************************************/
interrupt void Timer1msISR(void)
{
    static uint16 RS422_cnt = 0;
    ClcTimer1msISR_ACK();
    StateTable[g_cntrState.event][g_cntrState.state]();
    Read_adc();
    Oms_int_flag = 1;
    //上电后8S计时，8S内不判断串口故障；
    if(RS422_cnt<8000)
    {
        RS422_cnt++;
    }else
    {
        RS422_cnt = 8000;
        //允许上传通讯故障；
        RS422_FLAG =  1;
    }
// 判断PWM何时使能，配合状态机修改
    if(1 == GlobleFlag.b_PWMDisEn)
    {
        DisablePWM();                 //关闭PWM模块输出
        GlobleFlag.b_PWMDisEn = 0;    //完成相应的操作后将事件标志位清零,LYF,ZXY,XDX
    }

    if (1 == GlobleFlag.b_PWMEn)
    {
        //使能前先复位默认占空比50%,LYF,ZXY,XDX
        UpdatePWM_Duty(937, 937, 937);
        EnablePWM();             //使能PWM模块输出
        GlobleFlag.b_PWMEn = 0;
    }

    // Init状态进行初始化
    if(TRUE == GlobleFlag.b_InitParamEn)                             //检测ACR初始化标志位
    {
        /*ACR参数初始化*/
        InitACR_Param_D(&AcrPI_D);                                     //初始化ACR参数
        InitACR_Param_Q(&AcrPI_Q);

        InitWD_Param(&PID_fw);

        /*ASR参数初始化*/
        InitASR_Param(&AsrPI);
        InitSlewPerSeconds(&Speed_Ramp, 1000);
        g_SpeedSlope_open = 1000;           //速度斜坡
 //       g_SpeedSlope_close = 9000;         //速度斜坡  20240426  魏旭来4500更改为9000，为解决280V电源电压下启动失败问题
        /*滤波器参数初始化*/
        g_Filter_a = 1147;    //0.07,IQ14
        InitRC16Filter(&Speed_Filter, g_Filter_a);

        InitSMO_Param(&SMO);
        InitPLL_Param(&PLL);

        ResetSpeedCalc(pMTParam->RV_PolePairs);                      // 初始化速度队列
        GlobleFlag.b_InitParamEn = 0;                                //清除ACR初始化标志位

    }
    // 在Ready状态中清理PI参数
    if(TRUE == GlobleFlag.b_ClrParamEn)
    {
        ClearACR_Param(&AcrPI_D);//清除ACR积分项
        ClearACR_Param(&AcrPI_Q);

        ClearWD_Param(&PID_fw);

        ClearASR_Param(&AsrPI);
        ClearPLL_Param(&PLL);
        Rslvr.speed = 0;
        ResetSpeedCalc(pMTParam->RV_PolePairs);

//        清除上位机收到的数据，测试用
        AsrPI.Speed_Ref = 0;
        IFtoSMO_Switch = 0;
        GlobleFlag.b_ClrParamEn = 0;
  //      g_AngleDiff = 0;   //刘伟20240419增加   为解决故障停机后会启动失败
        idc_flag_gj001 = 0;
        POWER_LIM_FLAG = 0;//刘伟20240419增加   当故障停机前处于限功率时，故障停机后启动加速度会变成1000
    }

}

/********************************************************************************************
* 函数名:Timer10msSR
*
* 功能描述:10ms服务函数
*
* 输入参数: 无
*
*
* 返回值:  无
*
* 函数说明: g_Timer10us每10us累加一次，累加够100次，代表经过了1ms，执行一次此函数
*        函数包含温度计算、SCI、CAN通信
********************************************************************************************/
interrupt void Timer10msISR(void)
{
    //TODO
    if(LowVolFlagDelay==0)
        LowVolFlagDelay = 0;
    else
        LowVolFlagDelay--;

    ClcTimer10msISR_ACK();
}

/********************************************************************************************
* 函数名:Timer100msSR
*
* 功能描述:100ms服务函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: g_Timer10us每10us累加一次，累加够100次，代表经过了1ms，执行一次此函数
********************************************************************************************/
interrupt void Timer100msISR(void)
{
    if(1 == GlobleFlag.b_ThetaLocationEn)
    {
        //刘伟20240419增加   定位阶段相电流采集
        iau0 = (sint16)(((sint32)(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)*154)>>10);
        ibu0 = 0-(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)-(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset);
        ibu0 = (sint16)(((sint32)(ibu0)*154)>>10);
        icu0 = (sint16)(((sint32)(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset)*154)>>10);
       // 进行初始角度定位
//#if DEBUG_EN
//        if(Protocal_Swich.b_LRloadEn == 0)
//        {
//#endif
//           if(V28_cnt==0)
//           {
//               V28_cnt++;
//               GpioDataRegs.GPASET.bit.GPIOA11 = 1;  //使能V28_S
//           }
//           else
//           {
//               s_count ++;
//               if(1 <= s_count)
//               {
//                   EnablePWM();
//                   ThetaLocation(LOC_VOLTAGE);      // 给定参数为定位Ud 定位完将清零
//                   s_count = 0;
//               }
//            }
//#if DEBUG_EN
//        }
//        else
//        {
//            GpioDataRegs.GPASET.bit.GPIOA11 = 1;  //使能V28_S
            DRIVER_POWER_ENABLE;
            GlobleFlag.b_ThetaLocationEn = 0;
//        }
//#endif
    }
    ClcTimer100msISR_ACK();
    RS422Work();
}

interrupt void FaultISR(void)
{
//    run_selfstop();
//    errors1 |= 0x0002;       //周期BIT故障位
//    errors1 |= 0x0040;       //严重故障位
//    errors2 |= 0x0008;       //相电流过流故障位
    PieCtrlRegs.PIEIER1.bit.INTx4 = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP1;
}

void run_alarm_1(void)//100us
{
    static uint16 V28_cnt_O = 0;
    static uint16 V28_cnt_S = 0;
    static uint16 iac_stop_cnt = 0;
    if(HARD_CONTROL_SIGNAL==0)       //硬线控制
    {
        if(V28_cnt_O<1000)
        {
            V28_cnt_O++;
        }else
        {
            V28_cnt_O = 0;
            V28_ST = 1;                         //28V接通有效
        }
    }
    else
    {
        if(V28_cnt_S<1000)
        {
            V28_cnt_S++;
        }else
        {
            V28_cnt_S = 0;
            V28_ST = 0;
        }
    }
    //相电流过流
    if((Abs(iau0)>IabcProLim)||(Abs(ibu0)>IabcProLim)||(Abs(icu0)>IabcProLim))       //46A //25A//30//35
    {

        if(iac_stop_cnt<2)
        {
            iac_stop_cnt++;
        }
        else
        {
            run_selfstop();
            iac_stop_cnt = 0;
            errors1 |= 0x0002;       //周期BIT故障位
            errors1 |= 0x0040;       //严重故障位
            errors2 |= 0x0008;       //相电流过流故障位

        }
    }else
    {
        iac_stop_cnt = 0;
    }
    if(RS422_FLAG==1)
    {
#if !DEBUG_EN
        //增加欠压停机保护；
        if((AdcSampVal.ADC_270vRead < 1005))    //变量不能滤波140V
        {
           run_selfstop();
           errors1 |= 0x0002;        //周期BIT故障位
           errors2 |= 0x0004;        //欠压故障位


        }
        else if((AdcSampVal.ADC_270vRead < 1364))    //变量不能滤波190V
        {
//           run_selfstop();
           errors1 |= 0x0002;        //周期BIT故障位
           errors2 |= 0x0004;        //欠压故障位
           run_JE();

        }
        else if((AdcSampVal.ADC_270vRead > 2441))     //340V
        {
   //         errors1 |= 0x0002;   //周期BIT故障
   //         errors2 |= 0x0002;   //过压告警
   //         run_JE();            //降额运行;
        }
        else
        {

        }
#endif
    }

}
void run_alarm_2(void)  //1ms
{
//串口控制
    if(RS422_FLAG==1)
    {
        //判断串口故障；
       if(erRcv_A==300)
       {
           InitSCIA();
           EALLOW;
           PieVectTable.RXAINT  = &SCIARX_ISR;
           PieVectTable.TXAINT  = &SCIATX_ISR;
           EDIS;
           PieCtrlRegs.PIEIER9.bit.INTx1 = 1;    // SCIRINT
           PieCtrlRegs.PIEIER9.bit.INTx2 = 1;    // SCITINT
           IER |= M_INT9;
           EINT;
       }
       if(erRcv_A<2000)              //A串口故障
       {
           erRcv_A++;
       }else if(erRcv_A==2000)
       {
           errors1 |= 0x0004;
           erRcv_A = 300;
       }else
       {
       }
       if(erRcv_B==300)
       {
          InitSCIB();
          EALLOW;
          PieVectTable.RXBINT  = &SCIBRX_ISR;
          PieVectTable.TXBINT  = &SCIBTX_ISR;
          EDIS;
          PieCtrlRegs.PIEIER9.bit.INTx3 = 1;    // SCIBRINT
          PieCtrlRegs.PIEIER9.bit.INTx4 = 1;    // SCIBTINT
          IER |= M_INT9;
          EINT;
       }
       if(erRcv_B<2000)              //B串口故障
       {
           erRcv_B++;
       }else if(erRcv_B==2000)
       {
           errors1 |= 0x0080;
           erRcv_B = 300;
        }
        else
        {
        }
    }
    if(((errors1&0x0004) == 0x0004)&&((errors1&0x0080) == 0x0080))    //双串口故障，
    {
        if(V28_ST==1)
        {
            errors1 |= 0x0008;          //硬线控制有效
        }
    }else
    {
         errors1 &= 0xFFF7;             //硬线控制无效
    }

   //A串口故障，按B串口接收的数据运行电机、A串口恢复后，切换回A串口；
   if((errors1&0x0004) == 0x0004)
   {
       if((errors1&0x0080) == 0x0080)           //B故障
       {
           //双指令故障，切换到硬件启停控制；
           //切换到硬线控制，低有效
           if(Read_eprom_flag==0)
           {
               Read_eprom_flag = 1;
               read_e2prom(0xFFF0);                 //仅读取一次，在串口恢复后清除，不再进入；
               Motor_Number = SpiaRegs.SPIRXBUF;    //读取存储器中的电机编码
           }

           if(V28_ST == 1)
           {
               Model = 1;//202109增加，硬线启停软件修改
			   //根据电机编号设定转速,固定中档,其中7,8高档
               if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3)||(Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
               {
                   command = 5;      //3.2和4kw中档
               }
               if((Motor_Number==7)||(Motor_Number==8))
               {
                   command = 6;      //2kw,高档
               }
           }
           else
           {
               command = 0;             //停机
           }
       }
       else
       {
           Model = Model_B;
           Motor_Number = Motor_Number_B;
           command = command_B;
           Read_eprom_flag = 0;
       }
   }
   else
   {
#if DEBUG_EN
       if(Protocal_Swich.b_ProtocalSwichEn == 0)
       {
#endif
           Model = Model_A;
           Motor_Number = Motor_Number_A;
           command = command_A;
           Read_eprom_flag = 0;
#if DEBUG_EN
       }
       else
       {
           Model = 1;
           Motor_Number = Motor_Number_A;
           if(Protocal_Swich.b_LRloadEn == 0)
           {
             if(ProtocalParRev422.SpdSet>=3000)
             {
                 command = 0x08;
                 if(ProtocalParRev422.SpdSet>=11000)
                 {
                     ProtocalParRev422.SpdSet = 11000;
                 }
                 else
                 {}
             }
             else
             {
                 command = 0;
             }
           }
           else
           {
               if(ProtocalParRev422.SpdSet>=800)
               {
                   command = 0x08;
                   if(ProtocalParRev422.SpdSet>=11000)
                   {
                       ProtocalParRev422.SpdSet = 11000;
                   }
                   else
                   {}
               }
               else if(ProtocalParRev422.SpdSet==10)
               {
                   command = 0x08;
               }
               else
               {
                   command = 0;
                   //置位停机标志;
                   DisablePWM();
                   StateTest.StartCmd = 0;
                   AsrPI.Speed_Ref = 0;
                   GlobleFlag.b_ClrParamEn = 1;
               }
           }
       }
#endif
   }
/*----------告警-------------*/
     //母线电流保护
     if(Idc_up>160)             //32A
     {
         if(idc_flag_gj<48)
         {
             idc_flag_gj++;
         }else
         {
             idc_flag_gj = 0;
             errors1 |= 0x0002;     //周期BIT故障
             errors2 |= 0x0001;     //母线过流告警
             run_JE();
         }
     }else
     {
         idc_flag_gj = 0;
     }
////***************************堵转//失步保护******************************//

     in_1 = (((uint32)Is.Alpha*Is.Alpha)>>13)+(((uint32)Is.Beta*Is.Beta)>>13);
     in_2 = (((uint32)in_1*g_k_RIbase_Smp2PU*5)>>13);
     in_3 = ((uint32)ACPower*307)>>10;
     in_4 = (((uint32)Is_Lim*Is_Lim)>>13)>>6;//IS达到电流限幅的0.125倍启用失步保护
     test0003 = in_4;
    if ((in_2 >= in_3) && (TRUE == GlobleFlag.b_RunFOC) && (in_1>=in_4))
//    if ((in_2 >= in_3) && (TRUE == GlobleFlag.b_RunFOC))
    {
        if (idc_flag_gj001 < 5000)
        {
            idc_flag_gj001++;
        }
        else
        {
            idc_flag_gj001 = 0;
            errors1 |= 0x0002;      //周期BIT故障
            errors1 |= 0x0020;      //堵转故障
            run_selfstop();
        }

    }
    else
    {

        if (idc_flag_gj001 > 1)
            idc_flag_gj001--;
        else
            idc_flag_gj001 = 0;
    }
////***********************************************************////
////***************************相电流有效值保护******************************//

    in_4 = (((uint32)Is_Lim*Is_Lim)>>13);//IS达到1.2倍额定电流限幅值

    if ((in_1>=in_4) && (TRUE == GlobleFlag.b_RunFOC))
    {
        if (idc_flag_gj002 < 5000)
        {
            idc_flag_gj002++;
        }
        else
        {
            idc_flag_gj002 = 0;
            errors1 |= 0x0002;       //周期BIT故障位
            errors2 |= 0x0008;       //相电流过流故障位
            run_selfstop();
        }

    }
    else
    {
        if (idc_flag_gj002 > 1)
            idc_flag_gj002--;
        else
            idc_flag_gj002 = 0;
    }
////***********************************************************////


     //电机温度保护
     if(temp_motor_up>150)
     {
         if(temp_m_flag1<5000)
         {
             temp_m_flag1++;
         }else
         {
             temp_m_flag1 = 0;
             errors1 |= 0x0002; //周期BIT故障
             errors2 |= 0x0010;  //过热告警
             run_JE();
         }
     }else
     {
         temp_m_flag1 = 0;
     }
     //控制器过温
     if(temp_control_up>120)
     {
         if(temp_c_flag<5000)
         {
             temp_c_flag++;
         }else
         {
             temp_c_flag = 0;
             errors1 |= 0x0002; //周期BIT故障
             errors2 |= 0x0040;  //过热告警
             run_JE();
         }
     }else
     {
         temp_c_flag = 0;
     }
     //超速故障；
     static uint16 Ospeed_cnt = 0;
     if(AsrPI.Speed_Ref!=0)
     {
         if(PLL.PllESpeed_M >(AsrPI.Speed_Ref+1000))
         {
             if(Ospeed_cnt<6000)            //6s
             {
                 Ospeed_cnt++;
             }else
             {
                 Ospeed_cnt = 0;
                 errors1 |= 0x0002;  //周期BIT故障
                 errors1 |= 0x0010;  //超速故障
             }
         }else
         {
             Ospeed_cnt = 0;
             errors1 &= 0xFFFD;  //清周期BIT故障
             errors1 &= 0xFFEF;  //清超速故障
         }
     }
     //母线欠过压告警
     if((Udc_up>=340)&&(Udc_up<380))
       {
       //    if(udc_flag1<48)
       //    {
       //        udc_flag1++;
       //    }else
       //    {
       //        udc_flag1 = 0;
               errors1 |= 0x0002;   //周期BIT故障
               errors2 |= 0x0002;   //过压告警
               run_JE();            //降额运行;
        //   }
       }
       else
       {
         //  udc_flag1 = 0;
       }
     if(RS422_FLAG==1)              //上电后延时判断；
      {
          if(Udc_up<190)
          {
              //if(udc_flag3<48)
              //{
              //  udc_flag3++;
              //}else
              //{
              //  udc_flag3 = 0;
                  errors1 |= 0x0002; //周期BIT故障
                  errors2 |= 0x0004; //欠压告警
                  run_JE();//降额运行;
             // }
          }
          else
          {
              //udc_flag3 = 0;
          }
      }
/*----------停机保护-------------*/
     if(Idc_up>180)             //32A
      {
          if(idc_flag_stop<48)
          {
              idc_flag_stop++;
          }else
          {
              idc_flag_stop = 0;
              errors1 |= 0x0002;     //周期BIT故障
              errors1 |= 0x0040;     //严重故障
              errors2 |= 0x0001;     //母线过流停机
              run_selfstop();
          }
      }else
      {
          idc_flag_stop = 0;
      }
     if(temp_motor_up>192)
     {
         if(temp_m_flag2<5000)
         {
              temp_m_flag2++;
         }else
         {
               temp_m_flag2 = 0;
               errors1 |= 0x0002; //周期BIT故障
               errors1 |= 0x0040; //严重故障
               errors2 |= 0x0020; //过热停机
               run_selfstop();
         }
     }
     else
     {
         temp_m_flag2 = 0;
     }

     if(Udc_up>=380)
     {
         if(udc_flag2<48)
         {
             udc_flag2++;
         }else
         {
             udc_flag2 = 0;
             errors1 |= 0x0002; //周期BIT故障
             errors2 |= 0x0002; //过压停机
             run_selfstop();
         }
     }else
     {
         udc_flag2 = 0;
     }
//恢复降额
         if(Idc_up<160)
         {
             if(idc_JE_HF<20)           //2ms恢复
             {
                 idc_JE_HF++;
             }else
             {
                 idc_JE_HF = 0;
                 errors2 &= 0xFFFE;     //清过流告警
             }
         }else
         {
             idc_JE_HF = 0;
         }

     if((Udc_up>=190)&&(Udc_up<340))
     {
         if(udc_JE_HF<2000)           //2s恢复
         {
             udc_JE_HF++;
         }else
         {
             udc_JE_HF = 0;
             errors2 &= 0xFFFB;     //清电机欠压告警
             errors2 &= 0xFFFD;     //清过压停机故障
         }


     }else
     {
         udc_JE_HF = 0;
     }

   if(temp_motor_up<140)
      {
          if(temp_m_JE_HF<3000)       //3S恢复
          {
              temp_m_JE_HF++;
          }else
          {
              temp_m_JE_HF = 0;
              errors2 &= 0xFFEF;    //清电机过热告警

          }
      }else
      {
          temp_m_JE_HF = 0;
      }
       static uint16 temp_c_JE_HF = 0;
       if(temp_control_up<100)         //低于100℃
      {
          if(temp_c_JE_HF<3000)       //3S恢复
          {
              temp_c_JE_HF++;
          }else
          {
              temp_c_JE_HF = 0;
              errors2 &= 0xFFBF;            //清控制器过热告警

          }
      }else
      {
          temp_c_JE_HF = 0;
      }

       if(((errors2&0x0001)==0)&&((errors2&0x0002)==0)&&((errors2&0x0004)==0)&&((errors2&0x0010)==0)&&((errors2&0x0040)==0))//202109更改
       {
           run_JE_flag = 0;
       }

   //恢复停机程序
   if(run_stop_flag==1)         //进入停机保护程序
   {
       StateTest.StartCmd = 0;
       AsrPI.Speed_Ref = 0;
       GlobleFlag.b_ClrParamEn = 1;
       DisablePWM();
       //延时10S判断，10S后结合参数检测，清除故障标志，及停机标志
       if(run_stop_cnt<5000)
       {
           run_stop_cnt++;
       }
       else
       {
           //检测参数正常，清除故障及标志，停机保护恢复。
           //母线过流恢复
             if(Idc_up<160)
             {
                 if(idc_stop_HF<20)
                 {
                     idc_stop_HF++;
                 }else
                 {
                     idc_stop_HF = 0;
                     errors2 &= 0xFFFE;       //清母线过流停机故障；
                 }
             }else
             {
                 idc_stop_HF = 0;
             }

           //相电流过流恢复
           if((ia_up<200)&&(ib_up<200)&&(ic_up<200))
           {
               if(iac_stop_HF<20)
               {
                   iac_stop_HF++;
               }else
               {
                   iac_stop_HF = 0;
                   errors2 &= 0xFFF7;       //清相电流过流停机故障；
               }
           }else
           {
               iac_stop_HF  = 0;
           }

           if(temp_motor_up<140)
           {
               if(temp_stop_HF<3000)
               {
                   temp_stop_HF++;
               }else
               {
                   temp_stop_HF = 0;
                   errors2 &= 0xFFDF;       //清过热停机故障；
               }
           }
           else
           {
               temp_stop_HF = 0;
           }

           //母线电压
           if((Udc_up>200)&&(Udc_up<340))
           {
               if(udc_stop_HF<20)
               {
                   udc_stop_HF++;
               }else
               {
                   udc_stop_HF = 0;
                   errors2 &= 0xFFFD;        //清过压停机故障
               }
           }
           else
           {
               udc_stop_HF = 0;
           }
           if(PLL.PllESpeed_M==0)
           {
               errors1 &= 0xFFDF;      //堵转恢复
           }
           //清标志;
           if(((errors2&0x0001)==0)&&((errors2&0x0002)==0)&&((errors2&0x0004)==0)&&((errors2&0x0008)==0)&&((errors2&0x020)==0)&&((errors1&0x0020)==0))
           {
//               EvaRegs.COMCONA.bit.FCOMPOE = 1;    //PWM123456由相应的比较逻辑驱动//20240428刘伟增加
               run_stop_flag = 0;
               run_stop_cnt = 0;           //故障全部清除后，清0，再重新判断10S
           }
       }
   }
   else
   {
       Run_speed();
   }
}
void Read_adc(void)
{
//    static sint16 temp_control = 0;
    static uint32 temp_c_sum = 0;
    static uint16 temp_c_cnt = 0;
    static uint16 Idc_Cnt = 0;
    static uint16 Idc_sum = 0;
    static uint16 idc_zero_flag = 0;
    static uint16 idc_zero_cnt = 0;
    static uint16 idc_zero_sum = 0;
    static uint16 idc_zero = 0;

    udc0 = (sint16)(((sint32)(AdcSampVal.ADC_270vRead)*71)>>9);   //---49----317A原始
    static sint16 Udc1_cnt =0;
    static sint16 Udc1_sum =0;
    if(Udc1_cnt < 16)
    {
        Udc1_cnt++;
        Udc1_sum += udc0;
    }else
    {
        Udc1_cnt = 0;
        Udc_up = Udc1_sum >>4;
        Udc1_sum = 0;
    }
    UDC_Temp = Udc_up;              //上传值

    if(idc_zero_flag==0)
    {
        if(idc_zero_cnt<8)
        {
            idc_zero_cnt++;
            idc_zero_sum += AdcSampVal.ImRead;
        }else
        {
            idc_zero_flag = 1;
            idc_zero = idc_zero_sum>>3;
        }
    }
    if(idc_zero_flag==1)
    {
        if(AdcSampVal.ImRead>idc_zero)
        {
            idc0 = (sint16)(((sint32)(AdcSampVal.ImRead-idc_zero)*154)>>10);
            //Idc_tmp = Idc_tmp + ((idc0-Idc_tmp + 1)>>1);
        }else
        {
            idc0 = 0;
        }
        if(Idc_Cnt<32)
        {
            Idc_Cnt++;
            Idc_sum += idc0;
        }else
        {
            Idc_Cnt = 0;
            Idc_up = Idc_sum>>5;
           Idc_sum = 0;
        }
    }
    //温度求平均
    static uint16 c_tmpr = 0;
    static sint16 c_tmprup = 0;
    //--------------------------控制器温度----------------------------
    c_tmpr = (Adc_Calibration(AdcSampVal.ADC_PTSHRead));
    //    c_tmpr = AdcSampVal.ADC_PTSHRead;
        if(c_tmpr<=1618)             //-25
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1025)>>12)- 431);
        }
        else if(c_tmpr<=1706)//0
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1165)>>12)- 486 );
        }
        else if(c_tmpr<=1785) //20
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1295)>>12)- 539 );
        }
        else if(c_tmpr<=1857)          //50
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1431)>>12) - 599);
        }
        else if(c_tmpr<=1923)          //75
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1598)>>12) - 675);
        }
        else if(c_tmpr <= 1982)        //100
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1725)>>12) - 735);
        }
        else if(c_tmpr<=2036)                  //125℃
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*1882)>>12) - 811);
        }
        else if(c_tmpr <= 2087)               //150℃
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*2046)>>12) - 894);
        }
        else if(c_tmpr <= 2133)               //175℃
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*2211)>>12) - 977);
        }
        else if(c_tmpr <= 2176)            //200℃
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*2393)>>12) - 1072);
        }
        else if(c_tmpr <= 2214)            //225℃
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*2732)>>12) - 1252);
        }
        else
        {
            c_tmprup = (sint16)(((((Uint32)c_tmpr)*2959)>>12) - 1375);
        }

        c_tmprup += 60;

        if(c_tmprup>369)
        {
            c_tmprup = 60;
        }
        if(c_tmprup<=0)
        {
            c_tmprup = 0;
        }

        if(temp_c_cnt<768)
        {
            temp_c_cnt++;
            temp_c_sum += c_tmprup;
            if(temp_c_cnt==255)
            {
                temp_c_sum = temp_c_sum>>8;//直接相加temp_c_sum数据溢出
            }
            if(temp_c_cnt==511)
            {
                temp_c_sum = temp_c_sum>>8;//直接相加temp_c_sum数据溢出
            }
        }else
        {
            temp_c_cnt = 0;
            temp_control_up = temp_c_sum>>8;
            temp_c_sum = 0;
            if(temp_control_up<60)
            {
                temp_control_up = 0x8000+(60-temp_control_up);
            }else
            {
                temp_control_up = temp_control_up-60;
            }
        }

// 电机温度计算，并联电阻2K；
        // 电机温度计算，串联电阻1K, 2.5V；
        static uint16 m_tmpr = 0;
        static sint16 m_tmprup = 0;
        static uint32 m_tmprup_sum = 0;
        static uint16 m_tmprup_cnt = 0;

        m_tmpr = (Adc_Calibration(AdcSampVal.ADC_M_PTSHRead));
    //    m_tmpr = AdcSampVal.ADC_M_PTSHRead;
        if(m_tmpr<=2087)             //-25
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*674)>>12)- 368);
        }
        else if(m_tmpr<=2237)//0
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*683)>>12)- 368 );
        }
        else if(m_tmpr<=2343) //20
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*773)>>12)- 422 );
        }
        else if(m_tmpr<=2503)          //50
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*768)>>12) - 419);
        }
        else if(m_tmpr<=2626)          //75
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*833)>>12) - 459);
        }
        else if(m_tmpr <= 2741)        //100
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*890)>>12) - 496);
        }
        else if(m_tmpr<=2854)                  //125℃
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*906)>>12) - 506);
        }
        else if(m_tmpr <= 2961)               //150℃
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*957)>>12) - 542);
        }
        else if(m_tmpr <= 3062)               //175℃
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*1014)>>12) - 583);
        }
        else if(m_tmpr <= 3161)            //200℃
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*1034)>>12) - 598);
        }
        else if(m_tmpr <= 3253)            //225℃
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*1113)>>12) - 659);
        }
        else
        {
            m_tmprup = (sint16)(((((Uint32)m_tmpr)*1113)>>12) - 659);
        }

        m_tmprup += 60;
        if(m_tmprup>369)
        {
            m_tmprup = 60;
        }
        if(m_tmprup<=0)
        {
            m_tmprup = 0;
        }

        if(m_tmprup_cnt<768)
        {
            m_tmprup_cnt++;
            m_tmprup_sum += m_tmprup;
            if(m_tmprup_cnt==255)
            {
                m_tmprup_sum = m_tmprup_sum>>8;//直接相加 m_tmprup_sum数据溢出
            }
            if(m_tmprup_cnt==511)
            {
                m_tmprup_sum = m_tmprup_sum>>8;//直接相加 m_tmprup_sum数据溢出
            }
        }else
        {
            m_tmprup_cnt = 0;
            temp_motor_up = m_tmprup_sum>>8;
            m_tmprup_sum = 0;

            if(temp_motor_up<60)
            {
                temp_motor_up = 0x8000+(60-temp_motor_up);

            }else
            {
                temp_motor_up = temp_motor_up-60;
            }
        }
}


void Run_speed(void)
{
      if(Model == 1)                    //正常运行
      {
          if(command==0)                //停机
          {
              StopCommond();
          }
          else
          {
              StartCommond();//1-2-3:3.2KW   4-5-6:4KW  7-8:2KW
              speed_set();
          }
      }
}
void run_JE(void)
{
    //置位降额运行标志;
    run_JE_flag = 1;
 }

void speed_set(void)
{
/**************实时功率计算***************/
 //   if(Udc_up>280)
 //   {
        ACPower_Temp = Udc_up*Idc_up;               //运行功率计算
//    ACPower_Temp = 270*Idc_up;               //运行功率计算
 //   }else
 //   {
 //       ACPower_Temp = StateTest.HighVolt270*Idc_up;//运行功率计算
 //   }

    ACPower += ((ACPower_Temp - ACPower)>>3);
    if(ACPower<0)
    {
        ACPower = 0;
    }
/**************实时功率计算***************/
    if(run_JE_flag == 0)
      {
          if(command==0x03)           //低档
          {
              if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
              {
                  //SpeedCommond(6950);//刘伟20220812新乡注释
                  //ACPowerLim = 10530;
                  SpeedCommond(7350);//刘伟20220812新乡增加
                  ACPowerLim = 8600;
              }
              if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))       //低档
              {
                  //SpeedCommond(7400); //刘伟20220812新乡注释
                  //ACPowerLim = 10500;
                  SpeedCommond(7500);//刘伟20220812新乡增加
                  ACPowerLim = 11300;
              }
              if((Motor_Number==7)||(Motor_Number==8))
              {
                 SpeedCommond(10000);
                 ACPowerLim = 9450;
              }
          }
          if(command==0x05)           //中档
          {
              if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
              {
                   //SpeedCommond(8050);//刘伟20220812新乡注释
                   SpeedCommond(8450);
                   ACPowerLim = 12825;
              }
              if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
              {
                  //SpeedCommond(7800);//刘伟20220812新乡注释
                  //ACPowerLim = 12500;
                  SpeedCommond(7900);//刘伟20220812新乡增加
                  ACPowerLim = 13000;//12825用户处对应2.72KW,20220812日调试参数13200，高温下可能会超2.8KW，2022年8月17日更改为13000
              }
              if((Motor_Number==7)||(Motor_Number==8))
              {
                 SpeedCommond(10000);
                 ACPowerLim = 9450;
              }
              else
              {
              }
          }
          if(command == 0x06)        //高档
          {
              if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
              {
                   SpeedCommond(10800);
                   ACPowerLim = 16875;
            //       ACPowerLim = 17100;//

              }
              if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
              {
                   SpeedCommond(9250);//liuwei 20220811新乡修改  8900-9250
  //                 ACPowerLim = 18900;//14
   //                ACPowerLim = 19000;//14.1
    //               ACPowerLim = 19100;//14.2
   //                ACPowerLim = 19200;//14.3
   //                ACPowerLim = 19300;//14.4
   //                ACPowerLim = 19400;//14.5
   //                ACPowerLim = 19500;//14.6
   //                ACPowerLim = 19600;//14.7
   //                ACPowerLim = 19700;//14.8
                     ACPowerLim = 19800;//14.9   liuwei20220811新乡修改
   //                ACPowerLim = 19900;//15
//                   ACPowerLim = 20000;//15.1
  //                 ACPowerLim = 20100;//15.1
    //               ACPowerLim = 20200;//15.1
//                   ACPowerLim = 20300;//15.1   liuwei20220811zhushi
  //                 ACPowerLim = 20400;//15.1
   //                ACPowerLim = 20500;//15.1
   //                ACPowerLim = 20600;//15.1
   //                ACPowerLim = 20700;//15.1
   //                ACPowerLim = 20800;//15.1
              }
              if((Motor_Number==7)||(Motor_Number==8))
              {
                  SpeedCommond(11000);
                  ACPowerLim = 10125;
              }
          }
#if DEBUG_EN
          if(command == 0x08)
          {
              if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
              {
                   SpeedCommond(ProtocalParRev422.SpdSet);
                   ACPowerLim = 16875;

              }
              if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
              {
                  if(ProtocalParRev422.SpdSet==10)
                  {
                     SpeedCommond(0);//
                  }
                  else
                  {
                     SpeedCommond(ProtocalParRev422.SpdSet);//
                     ACPowerLim = 19800;//
                  }
              }
              if((Motor_Number==7)||(Motor_Number==8))
              {
                  SpeedCommond(ProtocalParRev422.SpdSet);
                  ACPowerLim = 10125;
              }

          }
#endif
      }
    else
    {
        if(command==0x03||command==0x05||command == 0x06)           //所有档位转速降为3000
          {
              if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
              {
                  SpeedCommond(3000);
              }
              if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
              {
                  SpeedCommond(3000);
              }
              if((Motor_Number==7)||(Motor_Number==8))
              {
                 SpeedCommond(3000);
              }
          }
    }

/******************实际转速设定****************/
    if(StateTest.StartCmd)
   {
       if((ACPower > ACPowerLim))
       {
           if((ACPower > ACPowerLim))           // ACPower=>
           {
               AsrPI.Speed_Ref -= 1;
               if(AsrPI.Speed_Ref<=4000)
               {
                   AsrPI.Speed_Ref= 4000;
               }
               POWER_LIM_FLAG = 1;
           }
           else
           {}
           if(AsrPI.Speed_Ref > SpeedRef_Temp)
           {
               AsrPI.Speed_Ref = SpeedRef_Temp;
           }
           else
           {}
       }
       else
       {
           if(POWER_LIM_FLAG)
           {
             if(AsrPI.Speed_Ref < SpeedRef_Temp)
             {
                 AsrPI.Speed_Ref += 1;
             }
             else
             {
               AsrPI.Speed_Ref = SpeedRef_Temp;
               POWER_LIM_FLAG = 0;
             }
           }
           else
           {
               AsrPI.Speed_Ref = SpeedRef_Temp;      //
           }
       }

   }
/****************************************/
}
void run_selfstop(void)
{
    //置位停机标志;
    DisablePWM();
    run_stop_flag = 1;
    StateTest.StartCmd = 0;
    AsrPI.Speed_Ref = 0;
    GlobleFlag.b_ClrParamEn = 1;
}

//上电时，连续采样基准源电压，用于AD校正；
void Adc_Calibration0(void)
{

    uint16 i = 0;
    static sint16 zeroA[150]={0};
    static sint16 zeroB[150]={0};
    static uint32 zeroA_Sum = 0;
    static uint32 zeroB_Sum = 0;
    _iq y1,y2=0;
    for(i=0;i<128;i++)
    {
        DELAY_US(500);
        GetADC_IsSampVal(&AdcSampVal);
        zeroA[i] = AdcSampVal.ADC_1VRead;
        zeroB[i] =  AdcSampVal.ADC_2VRead;
    }
    for(i=0;i<128;i++)
    {
        zeroA_Sum += zeroA[i];
        zeroB_Sum += zeroB[i];
    }
    y1 = (_iq)(zeroA_Sum>>7);
    y2 = (_iq)(zeroB_Sum>>7);
    Adc_k = _IQdiv(1, (y2 - y1));
    Adc_c = (uint16)(_IQmpy(Adc_k, y1*1365));

}

//采样参数实时校正；
uint16 Adc_Calibration(uint16 adc_value)
{
    static _iq adc_digital0,cal_value = 0;
    static uint16 real_value = 0;
    adc_digital0 = (_iq)adc_value;
    cal_value = _IQmpy(Adc_k,adc_digital0*1365);
    if((cal_value + 1365) <= Adc_c)   //刘伟20240419   防止采样值接近0时，产生的real_value数据翻转
    {
        cal_value = Adc_c-1365;
    }
    real_value = (uint16)((cal_value + 1365) - Adc_c);
    return real_value;
}


void send_byte(Uint16 sdata)        //写入E2PROM单个数据
{
    SpiaRegs.SPITXBUF = sdata;
    while(SpiaRegs.SPISTS.bit.BUFFULL_FLAG)
    {
    }
//    SpiaRegs.SPIRXBUF = SpiaRegs.SPIRXBUF;
}

void read_byte(void)             //读取E2PROM单个数据
{
    SpiaRegs.SPITXBUF = 0x0000;     //send unused data to generate sck for receive use
    while(!SpiaRegs.SPISTS.bit.INT_FLAG)
    {

    }
//    Number0 = SpiaRegs.SPIRXBUF;
}

void write_e2prom(Uint16 start_addr_w)      //写入E2PROM数据
{
    static uint16 delay_num = 0;
    JM71180_CS = 1;
    DELAY_US(delay_num);
    JM71180_CS = 0;
    DELAY_US(delay_num+1);
    send_byte(0x0600);                      //写使能
    DELAY_US(delay_num+1);
    JM71180_CS = 1;
    DELAY_US(delay_num+1);
    JM71180_CS = 0;
    DELAY_US(delay_num+1);
    send_byte(0x0200);                      //写错做
    DELAY_US(delay_num);
    send_byte(start_addr_w);                //地址低8?
    DELAY_US(delay_num);
    send_byte(start_addr_w<<8);             //地址高8位
    DELAY_US(delay_num);

    if(start_addr_w == 0xFFF0)                 //自检写入地址；
    {
        send_byte(Motor_Number_First<<8);
        DELAY_US(delay_num);
    }
    else
    {

    }
    DELAY_US(delay_num+1);
    JM71180_CS = 1;
    DELAY_US(50000);
}

void read_e2prom(Uint16 start_addr_r)           //读取E2PROM数据
{
    static uint16 delay_num = 0;

    JM71180_CS = 1;
    DELAY_US(delay_num+1);
    JM71180_CS = 0;
    DELAY_US(delay_num+1);
    send_byte(0x0300);
    DELAY_US(delay_num);
    send_byte(start_addr_r);           //high 8bit address
    DELAY_US(delay_num);
    send_byte(start_addr_r<<8);        //low 8bit address
    DELAY_US(delay_num);
    if(start_addr_r == 0xFFF0)         //设备号
    {
        read_byte();                   //读取的设备号
    }

    DELAY_US(delay_num+1);             //
    JM71180_CS = 1;
}


