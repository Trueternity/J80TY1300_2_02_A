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

#define DJ_FAULT_CLR GpioDataRegs.GPACLEAR.bit.GPIOA11 = 1
#define DJ_FAULT_SET GpioDataRegs.GPASET.bit.GPIOA11 = 1
#define SPD_FAULT_CLR GpioDataRegs.GPACLEAR.bit.GPIOA12 = 1
#define SPD_FAULT_SET GpioDataRegs.GPASET.bit.GPIOA12 = 1

#define QD_RST_DISABLE GpioDataRegs.GPBCLEAR.bit.GPIOB1 = 1
#define QD_RST_ENABLE GpioDataRegs.GPBSET.bit.GPIOB1 = 1

#define QD_FAULT  GpioDataRegs.GPEDAT.bit.GPIOE1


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
//int16 DJ_TEMP_CAL(Uint16 TEMP_SZL);
int16 KZQ_TEMP_CAL(Uint16 KZQ_TEMP_SZL);
void write_e2prom(Uint16 start_addr_w,Uint16 INPUT_VALUE);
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

//ADC采样
boolean AdcInitDiag;
uint16 RS422_FLAG = 0;
uint16 EEWLock = 0;
uint16 iac_stop_HF = 0;       //相电流过流恢复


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
uint32 PowerOnInitCnt = 0;
uint16 PowerOnInitDone = 0;
uint16 PowerOnDelayFlag = 0;
uint16 CycleSelfCheckEn = 0;
uint16 CycleSelfCheckCnt = 0;
//uint16 TEST_CNT=0;
/********************************/

extern sint16 m_UdFeed;//D轴前馈量
extern sint16 m_UqFeed;//Q轴前馈量
extern sint16 g_AngleDiff;

uint16 LowVolFlag=0;
uint16 DogEnFirst = 0;
uint16 DogHoldEn = 1;
uint16 SamZeroFin = 0;
//uint16 U28_Low_Flag = 0;

uint16 ts_flag = 0;
uint16 ts_speed = 0;
//uint16 ss_enable_flag = 0;
uint16 Ctemp_JE_flag = 0;
uint16 Ctemp_Stop_flag = 0;
uint16 UDC_High_Flag = 0;
uint16 UDC_Low_Flag = 0;
uint16 IDC_Stop_Flag = 0;
uint16 Phase_Stop_Flag = 0;
uint16 OutStep_Stop_Flag = 0;
sint16 test_temp = 1060;
uint16 TimerCounter = 0;
//uint16 test0001 = 270;
//uint16 SelfCheck_Step_Cnt = 0;
//uint16 m_tmpr = 0;
//uint16 LowVolFlagDelay=0;
//#pragma CODE_SECTION(cpu_timer0_isr, "ramfuncs");
#pragma CODE_SECTION(MainISR, "ramfuncs");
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

    MemCopy(&RamfuncsLoadStart, &RamfuncsLoadEnd, &RamfuncsRunStart);
    MemCopy(&Flash28_API_LoadStart, &Flash28_API_LoadEnd,
            &Flash28_API_RunStart);
    InitFlash();

// Initialize the PIE control registers to their default state.
    InitPieCtrl();

// Initialize the PIE vector table with pointers to the shell Interrupt
    InitPieVectTable();

    /******Initialize GPIO**********/
    InitGPIO();
    DJ_FAULT_CLR;
    SPD_FAULT_CLR;

    QD_RST_ENABLE;////初始化驱动芯片复位脚拉低

    /******Initialize ADC**********/
    InitADC3();

    /******Initialize SCI**********/
    InitSCIA();
//    InitSCIB();
    /******Initialize SPI**********/
    InitSPI();

    /******Initialize PWM**********/
    // 68us周期，2.2us死区， PWMgao有效
    Initpwm(500, 210, TRUE);
    DisablePWM();

    /******Initialize Timer0*******/
    InitCpuTimers();
    ConfigCpuTimer(&CpuTimer0, 150, 1000);

    /******Initialize EVB_Timer*******/
//    Init_Timer10ms();
//    Init_Timer100ms();
    //FLASE相关参数定义
    EALLOW;
    Flash_CPUScaleFactor = SCALE_FACTOR;
    Flash_CallbackPtr = 0;                  //关闭FLASH回调函数
    EDIS;

    externalInterruptInit();
    Assign_ISR();
    Defult_State();
    //模拟量采集校正；
    Adc_Calibration0();


    while (1)
    {
        // Standby状态 进行应用层故障检测  何时关闭呢？？？？需要一直判断 故障处理部分考虑？？
        if (TRUE == GlobleFlag.b_DiagASWFaultEn)
        {
            // 在standby状态电流初始化采样中出现零点故障
            if (FALSE == AdcInitDiag)
            {
                StateTest.FaultState = 2;  // 零点故障等级位LV2
            }
            else
            {
                StateTest.FaultState = 0;
            }
        }
        if (Flash_Flag == 1)                   //仅执行一次，不允许在看门狗复位周期到之前，多次写FLASHB，
        {
            //关PWM及驱动电源；
            command = 0;
            DisablePWM();

            if (AFlag == 0)
            {
//                   GpioDataRegs.GPASET.bit.GPIOA11 = 0;
 //               DRIVER_POWER_DISABLE;
                AFlag = 1;
                //写入后，读取，若不成功，则连续操作3次
                Flash_Write_Flag();
            }
        }

////*****************看门狗使能*********************************////
        if ((DogEnFirst == 0) && (PowerOnInitDone == 1))
        {
            DogEnFirst = 1;
            EALLOW;
            SysCtrlRegs.WDCR = 0x002F;
            EDIS;
        }
//*******************时间片轮循*********************************//
//*******************100us时间周期******************************//
        if (Oms_Timer_Swich.Oms100us_int_flag == 1)
        {
            Oms_Timer_Swich.Oms100us_int_flag = 0;
        }

//*******************1ms时间周期*******************************//
        static uint16 RS422_cnt = 0;
        if (Oms_Timer_Swich.Oms1ms_int_flag == 1)
        {
            Oms_Timer_Swich.Oms1ms_int_flag = 0;

            if((TRUE == GlobleFlag.b_RunFOC))
            {
                EEWLock = 1;
            }
            if((EEPromReadEn==1))
            {
                read_e2prom(0xFF80);
                StoreFault[0] = SpiaRegs.SPIRXBUF;
                read_e2prom(0xFF70);
                StoreFault[1] = SpiaRegs.SPIRXBUF;

                EEPromReadEn = 0;
                EEreadfinish = 1;
            }

            static uint16 j_Crc = 0;
            static uint16 RED_CRC = 0;
            static uint16 RED_CRC0 = 0;
            if ((motor_flag == 1) && (Read_eprom_flag == 0))
            {
                /////////////////读取校准初值//////////////////////////////
                read_e2prom(0xFFE0);
                READ_EEPROM_DATA[0] = SpiaRegs.SPIRXBUF;

                read_e2prom(0xFFD0);
                READ_EEPROM_DATA[1] = SpiaRegs.SPIRXBUF;

                read_e2prom(0xFFC0);
                READ_EEPROM_DATA[2] = SpiaRegs.SPIRXBUF;

                read_e2prom(0xFFB0);
                READ_EEPROM_DATA[3] = SpiaRegs.SPIRXBUF;

                read_e2prom(0xFFA0);
                READ_EEPROM_DATA[4] = SpiaRegs.SPIRXBUF;

                read_e2prom(0xFF90);
                READ_EEPROM_DATA[5] = SpiaRegs.SPIRXBUF;

                Read_eprom_flag = 1;
            }
            else if(Read_eprom_flag == 1)
            {
                for(j_Crc=0;j_Crc<5;j_Crc++)
                {
                    RED_CRC0 += READ_EEPROM_DATA[j_Crc];
                }
                RED_CRC0 =~RED_CRC0;
                RED_CRC0 += 1;
                RED_CRC = RED_CRC0&0x00FF;

                if(RED_CRC == READ_EEPROM_DATA[5])
                {
                    Read_eprom_flag = 2;
                }
                else
                {
                    Read_eprom_flag = 3;
                    READ_FH_BC = 0;
                    READ_TEMP_BC = 0;
                    READ_MOTOR_BC = 0;
                    READ_KFH = 0;
                    READ_VOLT_BC = 0;
                }
            }
            else if(Read_eprom_flag == 2)
            {
                ////符号常量判断
                if( (READ_EEPROM_DATA[0] == 1)||(READ_EEPROM_DATA[0] == 2)||(READ_EEPROM_DATA[0] == 3)||(READ_EEPROM_DATA[0] == 4) )
                {
                    READ_FH_BC = READ_EEPROM_DATA[0];
                }
                else
                {
                    READ_FH_BC = 0;
                }

                ////符号常量判断
                if( (READ_EEPROM_DATA[3] == 1)||(READ_EEPROM_DATA[3] == 2) )
                {
                    READ_KFH = READ_EEPROM_DATA[3];
                }
                else
                {
                    READ_KFH = 0;
                }

                if(READ_FH_BC == 1)
                {
                    READ_TEMP_BC  = READ_EEPROM_DATA[1];
                    READ_MOTOR_BC = READ_EEPROM_DATA[2];
                }
                else if(READ_FH_BC == 2)
                {
                    READ_TEMP_BC  =           READ_EEPROM_DATA[1];
                    READ_MOTOR_BC = -(sint16)(READ_EEPROM_DATA[2]);
                }
                else if(READ_FH_BC == 3)
                {
                    READ_TEMP_BC  = -(sint16)(READ_EEPROM_DATA[1]);
                    READ_MOTOR_BC =           READ_EEPROM_DATA[2];
                }
                else if(READ_FH_BC == 4)
                {
                    READ_TEMP_BC  = -(sint16)(READ_EEPROM_DATA[1]);
                    READ_MOTOR_BC = -(sint16)(READ_EEPROM_DATA[2]);
                }
                else{}

                if(READ_KFH == 1)
                {
                    READ_VOLT_BC  = READ_EEPROM_DATA[4];
                }
                else if(READ_KFH == 2)
                {
                    READ_VOLT_BC  = -(sint16)(READ_EEPROM_DATA[4]);
                }
                else{}

                ////控制器温度的补偿值不大于50 对应数字量50
                if(READ_EEPROM_DATA[1] > 50)
                {
                    READ_TEMP_BC = 0;
                }
                ////电机温度的补偿值不大于50 对应数字量50
                if(READ_EEPROM_DATA[2] > 50)
                {
                    READ_MOTOR_BC = 0;
                }

                if(READ_EEPROM_DATA[4] > 3)
                {
                    READ_VOLT_BC = 0;
                }

                Read_eprom_flag = 3;
            }
            else if(Read_eprom_flag == 3)
            {
                RED_CRC0 = 0;
                RED_CRC = 0;
            }
            else{}

            if (DogHoldEn == 1)
            {
                KickDog();
            }

            if (CycleSelfCheckEn)
            {
                Read_adc();
            }

            if (PowerOnInitDone)
            {
                StateTable[g_cntrState.event][g_cntrState.state]();
                run_alarm_2();
            }

            //上电后8S计时，8S内不判断串口故障；
            if (RS422_cnt < 8000)
            {
                RS422_cnt++;
            }
            else
            {
                RS422_cnt = 8000;
                //允许上传通讯故障；
                RS422_FLAG = 1;
            }
            // 判断PWM何时使能，配合状态机修改
            if (1 == GlobleFlag.b_PWMDisEn)
            {
                DisablePWM();                 //关闭PWM模块输出
                GlobleFlag.b_PWMDisEn = 0;    //完成相应的操作后将事件标志位清零,LYF,ZXY,XDX
            }

            if (1 == GlobleFlag.b_PWMEn)
            {
                //使能前先复位默认占空比50%,LYF,ZXY,XDX
                UpdatePWM_Duty(468, 468, 468);
                EnablePWM();             //使能PWM模块输出
                GlobleFlag.b_PWMEn = 0;
            }

            // Init状态进行初始化
            if (TRUE == GlobleFlag.b_InitParamEn)                  //检测ACR初始化标志位
            {
                /*ACR参数初始化*/
                InitACR_Param_D(&AcrPI_D);                            //初始化ACR参数
                InitACR_Param_Q(&AcrPI_Q);

                InitWD_Param(&PID_fw);

                /*ASR参数初始化*/
                InitASR_Param(&AsrPI);
                InitSlewPerSeconds(&Speed_Ramp, 1000);
                g_SpeedSlope_open = 1000;           //速度斜坡
                /*滤波器参数初始化*/
                g_Filter_a = 1147;    //0.07,IQ14
                InitRC16Filter(&Speed_Filter, g_Filter_a);

                /////一阶低通滤波初始化
                Udc_a = CalcFilterCoef(500,10000); //计算速度滤波器参数（IQ15）

                InitSMO_Param(&SMO);
                InitPLL_Param(&PLL);

                ResetSpeedCalc(pMTParam->RV_PolePairs);               // 初始化速度队列
                GlobleFlag.b_InitParamEn = 0;                      //清除ACR初始化标志位

            }
            // 在Ready状态中清理PI参数
            if (TRUE == GlobleFlag.b_ClrParamEn)
            {
                ClearACR_Param(&AcrPI_D);                             //清除ACR积分项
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
                POWER_LIM_FLAG = 0; //刘伟20240419增加   当故障停机前处于限功率时，故障停机后启动加速度会变成1000
            }

        }
//************************************************************//
//*******************100ms时间周期*******************************//
        if (Oms_Timer_Swich.Oms100ms_int_flag == 1)
        {
            Oms_Timer_Swich.Oms100ms_int_flag = 0;
            if (1 == GlobleFlag.b_ThetaLocationEn)
            {
                // 进行初始角度定位
                GlobleFlag.b_ThetaLocationEn = 0;
            }

            /////////温度值写入EEPROM//////////////////////////////
               static uint16 EEW_En1_Step = 0;
               static uint16 WR_CRC = 0;
               static uint16 WR_CRC0 = 0;
               if((EEW_En1 == 1)&&(Read_eprom_flag == 3)&&(FALSE == GlobleFlag.b_RunFOC))
               {
                   if(EEW_En1_Step==0)////第一步 每一步间隔10ms 留充分的写时间 整理数据
                   {
                       write_e2prom(0xFFE0,FH_BC);
                       WR_CRC += FH_BC;
                       EEW_En1_Step = 1;
                   }
                   else if(EEW_En1_Step == 1)//第二步
                   {
                       write_e2prom(0xFFD0,KW_BC);
                       WR_CRC += KW_BC;
                       EEW_En1_Step = 2;
                   }
                   else if(EEW_En1_Step == 2)//第三步
                   {
                       write_e2prom(0xFFC0,DW_BC);
                       WR_CRC += DW_BC;
                       EEW_En1_Step = 3;
                   }
                   else if(EEW_En1_Step == 3)//第四步
                   {
                       write_e2prom(0xFFB0,K_FH);
                       WR_CRC += K_FH;
                       EEW_En1_Step = 4;
                   }
                   else if(EEW_En1_Step == 4)//第五步
                   {
                       write_e2prom(0xFFA0,K_BC);
                       WR_CRC += K_BC;
                       WR_CRC = ~WR_CRC;
                       WR_CRC += 1;
                       WR_CRC0 = WR_CRC&0x00FF;
                       EEW_En1_Step = 5;
                   }
                   else if(EEW_En1_Step == 5)//第六步
                   {
                       write_e2prom(0xFF90,WR_CRC0);
                       EEW_En1_Step = 6;
                   }
                   else if(EEW_En1_Step == 6)//第七步
                   {
                       WR_CRC = 0;
                       EEW_En1_Step = 0;
                       EEW_En1 = 0;
                       WR_CRC0 = 0;
                       Read_eprom_flag = 0;
                   }
                   else{}

               }

            if(EEreadfinish==1)
            {
                if(EEreadfinishCnt<100)
                {
                    EEreadfinishCnt++;
                }
                else
                {
                    EEreadfinishCnt = 0;
                    EEreadfinish = 0;
                }
            }
            /////////温度值写入EEPROM//////////////////////////////


            if(RS422_ENABLE_FLAG == 1)
            {
                RS422Work();
            }

        }
//************************************************************//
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
            DogHoldEn = 0;
            j = 3;
        }
    }
}

void externalInterruptInit() {
    EALLOW;
      GpioMuxRegs.GPEMUX.bit.XNMI_XINT13_GPIOE2 = 1;
      PieVectTable.XNMI = &externalInterruptIsr;

    GpioMuxRegs.GPEMUX.bit.XINT1_XBIO_GPIOE0 = 1;
    PieVectTable.XINT1 = &FaultISR;
    EDIS;

    XIntruptRegs.XINT1CR.bit.ENABLE = 1;
    XIntruptRegs.XINT1CR.bit.POLARITY = 0;

      XIntruptRegs.XNMICR.bit.ENABLE = 1;
      XIntruptRegs.XNMICR.bit.POLARITY = 0;

}

interrupt void externalInterruptIsr() {
    run_selfstop();
  if(CycleSelfCheckEn==1)
  {
    errors1 |= 0x0002;     //周期BIT故障
    errors1 |= 0x0040;     //严重故障
    errors2 |= 0x0001;     //母线过流停机
  }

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
    ClcADCISR_ACK();
//    static sint16 s_Filter_Udc = 11469;///截止频率260Hz：0.9  Q14：14746 0.7 11469
//    static sint16 s_Filter_Idc = 14746;///截止频率260Hz：0.9  Q14：14746 0.7 11469
//    static sint16 Udc1_cnt =0;
//    static sint32 Udc1_sum =0;
    static sint16 Idc_Cnt = 0;
    static sint32 Idc_sum = 0;
///**********************************************************///
   volatile uint16 TempPIEIER = PieCtrlRegs.PIEIER1.all;
   IER |= MINT1;
   IER &= MINT1;
   PieCtrlRegs.PIEIER1.all &= MG16;
   PieCtrlRegs.PIEACK.all = 0xFFFF;
   EINT;   // Enable Global interrupt INTM
///**********************************************************///
   PowerOnInitCnt++;
   if(PowerOnInitCnt>=60000)
   {
       PowerOnInitCnt = 60000;
       PowerOnInitDone = 1;
   }

   if(CycleSelfCheckEn == 0)
   {
       CycleSelfCheckCnt++;
       if(CycleSelfCheckCnt>=40000)
       {
           CycleSelfCheckCnt = 40000;
           CycleSelfCheckEn = 1;
           QD_RST_DISABLE;////初始化驱动芯片复位脚拉高
       }
   }


    GetADC_IsSampVal(&AdcSampVal);                                    //ADC读取电流值
    AdcSampVal.VdcMeas = (sint16) ((((sint32) (AdcSampVal.ADC_270vRead)) * g_k_HV_Smp2PU) >> 10);  //已标幺，,电压标幺值标定为IQ14格式
//    AdcSampVal.VdcMeas = 16383;
    Vdc_Over_Sqrt_Three = (sint16) (((sint32) AdcSampVal.VdcMeas * 9459) >> 14); //((1/squrt(3)))*16384 = 9459;
    Vdc_Over_Sqrt_ThreeLim = (sint16) (((sint32) Vdc_Over_Sqrt_Three * 14746)
            >> 14);    //0.9

    /////母线电压滤波标定
    if(CycleSelfCheckEn == 1)
    {
        udc0 = (sint16) (((sint32) (AdcSampVal.ADC_270vRead) * (100 + READ_VOLT_BC) ) >> 9);  //标定为标准电压
    }
    else
    {
        udc0 = 0;
    }

    ////一阶低通滤波
    Udc_up = RCFilter(udc0,Udc_up,Udc_a);
    UDC_Temp = Udc_up; //上传值

    ////母线电流滤波标定
    if ((AdcSampVal.ImRead > AdcSampVal.ImMeasOffset)
            && (PowerOnDelayFlag == 1))
    {
        idc0 = (sint16) (((sint32) (AdcSampVal.ImRead - AdcSampVal.ImMeasOffset)* 157) >> 10);  //母线电流传感器为40mV/A  LSB=0.2
    }
    else
    {
        idc0 = 0;
    }

    if (Idc_Cnt < 32)
    {
        Idc_Cnt++;
        Idc_sum += idc0;
    }
    else
    {
        Idc_Cnt = 0;
        Idc_up = (sint16)(Idc_sum >> 5);
        Idc_sum = 0;
    }

    // 判断是否进行电流零漂处理
    // 增加上电自检简易状态机
    if((TRUE == GlobleFlag.b_InitADCSampValEn)&&
       (FALSE == GlobleFlag.b_PWMEn)&&(SelfCheckDelay == 0)&&(PowerOnInitDone==1))                                  //检测初始化电流采样标志位
    {
        ////第一步：判断母线电压是否连续1s达到180V以上390V以下
        static uint16 SelfCheck_Step_Cnt = 0;
        if(SelfCheck_Step == 0)
        {
            if((Udc_up>180) && (Udc_up < 390)) //180
            {
                if(SelfCheck_Step_Cnt < 10000)
                {
                    SelfCheck_Step_Cnt++;
                }
                else
                {
                    SelfCheck_Step_Cnt = 0;
                    SelfCheck_Step = 1;
                }
            }
            else
            {
                SelfCheck_Step_Cnt = 0;
            }

        }
        /////第二步：进行传感器自检
        else if(SelfCheck_Step == 1)
        {
            AdcInitDiag = CalcADC_IsInitVal(&AdcSampVal);                  //电流零点检测
            if(1 == SamZeroFin)
            {
                errors1 &=0xFFFE; //清除上电BIT故障
                PowerOnDelayFlag = 1;
            }
            else
            {
                errors1 |=0x0001; //置位上电BIT故障
            }
        }
        else{}

    }
    //////上电自检延迟计数器
    if(SelfCheckDelay > 0)
    {
        SelfCheckDelay--;
    }
    else
    {
        SelfCheckDelay = 0;
    }
    ///////////////////////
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
        SMO.SmoVol_fc = ProtocalParRev422.Volfc;
//        g_AngleDiff = ProtocalParRev422.Volfc;
        IF_CURRENT = ProtocalParRev422.StartIF;
 //       g_AngleDiff = ProtocalParRev422.StartIF;

        Protocal_Swich.b_ParameterSetEn = 0;
    }
#endif
  if(PowerOnInitDone)
  {
    if(TRUE == GlobleFlag.b_RunFOC)                    //检测ACR计算标志位
    {
        StartSensorless();               //无传感器运行函数

    }
    else
    {
        ResetSpeedCalc(1);
    }
    //程序保护及故障停机 ；
    if(1==CycleSelfCheckEn)
    {
      run_alarm_1();
    }
  }
//    GpioDataRegs.GPACLEAR.bit.GPIOA11 = 1;

//********************时间片时间基准**********************//
    Oms_Timer_Swich.Oms100us_int_flag = 1;

//********************1ms时间片基准**********************//
    Oms_Timer_Swich.Oms1ms_cnt++;
    if(Oms_Timer_Swich.Oms1ms_cnt>20)
    {
      Oms_Timer_Swich.Oms1ms_int_flag = 1;
      Oms_Timer_Swich.Oms1ms_cnt = 0;
    }
//********************100ms时间片基准**********************//
    Oms_Timer_Swich.Oms100ms_cnt++;
    if(Oms_Timer_Swich.Oms100ms_cnt>2000)
    {
      Oms_Timer_Swich.Oms100ms_int_flag = 1;
      Oms_Timer_Swich.Oms100ms_cnt = 0;
    }


//  GpioDataRegs.GPACLEAR.bit.GPIOA14 = 1;


///**********************************************************///
    DINT;
    PieCtrlRegs.PIEIER1.all =  TempPIEIER;
///**********************************************************///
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
 //   GpioDataRegs.GPASET.bit.GPIOA13 = 1;
    ClcTimer1msISR_ACK();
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
    ClcTimer100msISR_ACK();
}

interrupt void FaultISR(void)
{
    run_selfstop();
    if(CycleSelfCheckEn==1)
    {
      errors1 |= 0x0002;       //周期BIT故障位
      errors1 |= 0x0040;       //严重故障位
      errors2 |= 0x0008;       //相电流过流故障位
    }

    PieCtrlRegs.PIEIER1.bit.INTx4 = 1;
    PieCtrlRegs.PIEACK.all |= PIEACK_GROUP1;
}

void run_alarm_1(void)//100us
{
    static uint16 V28_cnt_O = 0;
    static uint16 V28_cnt_S = 0;
    static uint16 iac_stop_cnt = 0;
    if((Udc_up>=180)&&(Udc_up<380) && (PowerOnDelayFlag == 1))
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
    if((Abs(iau0)>IabcProLim)||(Abs(ibu0)>IabcProLim)||(Abs(icu0)>IabcProLim))       //相过流保护值-20A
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
            errors2 |= 0x0008;       //相电流过流故障位
            Phase_Stop_Flag = 1;
            iau0 = 0;
            ibu0 = 0;
            icu0 = 0;
        }
    }else
    {
        iac_stop_cnt = 0;
    }

    if(QD_FAULT)
    {
        temp_motor_up = 222;
    }
    else
    {
        temp_motor_up = 111;

    }

}

static uint16 Eeprom_Cnt = 0;
static uint16 step = 0;
void run_alarm_2(void)  //1ms
{
//串口控制
    if (RS422_FLAG == 1)
    {
        //判断串口故障；
        if (erRcv_A == 300)
        {
            InitSCIA();
            EALLOW;
            PieVectTable.RXAINT = &SCIARX_ISR;
            PieVectTable.TXAINT = &SCIATX_ISR;
            EDIS;
            PieCtrlRegs.PIEIER9.bit.INTx1 = 1;    // SCIRINT
            PieCtrlRegs.PIEIER9.bit.INTx2 = 1;    // SCITINT
            IER |= M_INT9;
            EINT;
        }
        if (erRcv_A < 1000)              //B串口故障
        {
            erRcv_A++;
        }
        else if (erRcv_A == 1000)
        {
            errors1 |= 0x0080;
            erRcv_A = 300;
        }
        else
        {
        }
    }

    //A串口故障，按B串口接收的数据运行电机、A串口恢复后，切换回A串口；
        if ((errors1 & 0x0080) == 0x0080)           //A故障
        {
            //双指令故障，切换到硬件启停控制；
            //切换到硬线控制，低有效

            if (V28_ST == 1)
            {
                Model = 1;           //202109增加，硬线启停软件修改
                command = 6;      //2kw,高档
            }
            else
            {
                command = 0;             //停机
            }
        }
        else
        {
            Model = Model_A;
            command = command_A;
        }
/*    }
    else
    {
#if DEBUG_EN
       if(Protocal_Swich.b_ProtocalSwichEn == 0)
       {
#endif
        Model = Model_A;
//           Motor_Number = Motor_Number_A;
        command = command_A;
        Read_eprom_flag = 0;***/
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
 //   }


       ///降额保护及恢复
//    static uint16 SS_UdcLow_Count = 0;
//    if((errors2 & 0x0004) == 0x0004)   ///母线欠压
//    {
//        if(SS_UdcLow_Count<7000)
//        {
//            SS_UdcLow_Count++;
//        }
//        else
//        {
//            SS_UdcLow_Count = 0;
//            SPD_FAULT_SET;
//        }
//
//    }
//    else
//    {
//        SS_UdcLow_Count = 0;
//        SPD_FAULT_CLR;
//    }
    //////失速告警
    static uint16 ss_speed_cnt = 0;
    if ((PLL.PllESpeed_M <= 9000) && (Ctemp_JE_flag==0) && (Ctemp_Stop_flag == 0) && (PowerOnInitDone == 1))
    {
        if (ss_speed_cnt < 30000)       //zzr修改 30S
        {
            ss_speed_cnt++;
        }
        else
        {
            ss_speed_cnt = 0;
            SPD_FAULT_SET;
        }
    }
    else
    {
        ss_speed_cnt = 0;
        SPD_FAULT_CLR;
    }

    //控制器温度超过118°开始降额
    static uint16 Ctemp_JE_Cnt = 0;
    if ((temp_control_up >= 103)&&(Ctemp_JE_flag==0))/////572：125℃ 无降额要求
    {
        if (Ctemp_JE_Cnt < 3000)
        {
            Ctemp_JE_Cnt++;
        }
        else
        {
            Ctemp_JE_Cnt = 0;
            errors1 |= 0x0002; //周期BIT故障
            errors2 |= 0x0040;  //过热告警
            run_JE();
            Ctemp_JE_flag = 1;///1:降低至16000
        }
    }
    else
    {
        Ctemp_JE_Cnt = 0;
    }
    //控制器温度超过121°开始降额
    static uint16 Ctemp_JE_Cnt1 = 0;
    if ((temp_control_up >= 104)&&(Ctemp_JE_flag==1))/////571：125℃ 无降额要求
    {
        if (Ctemp_JE_Cnt1 < 3000)
        {
            Ctemp_JE_Cnt1++;
        }
        else
        {
            Ctemp_JE_Cnt1 = 0;
            errors1 |= 0x0002; //周期BIT故障
            errors2 |= 0x0040;  //过热告警
            run_JE();
            Ctemp_JE_flag = 2;///2:降低至14200
        }
    }
    else
    {
        Ctemp_JE_Cnt1 = 0;
    }
    //母线欠压降额
//    static uint16 Udc_Low_JE_Cnt = 0;
//    static uint16 Udc_Low_JEHF_Cnt = 0;
//    static uint16 Udc_Low_JE_Flag = 0;
//    if ((Udc_up < 235)&&(Udc_up > 180))
//    {
//        if (Udc_Low_JE_Cnt < 2)
//        {
//            Udc_Low_JE_Cnt++;
//        }
//        else
//        {
//            Udc_Low_JE_Cnt = 0;
//            Udc_Low_JE_Flag = 1;
//            run_JE(); //降额运行;
//            ts_flag = 1;
//        }
//    }
//    else
//    {
//        Udc_Low_JE_Cnt = 0;
//    }

//    //母线电压降额恢复
//    if ((Udc_up >= 235) && (Udc_up < 380))
//    {
//        if (Udc_Low_JEHF_Cnt < 1000)           //2s恢复
//        {
//            Udc_Low_JEHF_Cnt++;
//        }
//        else
//        {
//            Udc_Low_JEHF_Cnt = 0;
//            Udc_Low_JE_Flag = 0;
//            UDC_High_Flag = 0;
//            ts_flag = 0;
//        }
//
//    }
//    else
//    {
//        Udc_Low_JEHF_Cnt = 0;
//    }

    ////控制器温度降额恢复
    static uint16 temp_c_JE_HF = 0;
    if (temp_control_up <= 75)         //低于90℃  1051
    {
        if (temp_c_JE_HF < 3000)       //3S恢复
        {
            temp_c_JE_HF++;
        }
        else
        {
            temp_c_JE_HF = 0;
            errors2 &= 0xFFBF;            //清控制器过热告警
            Ctemp_JE_flag = 0;
            DJ_FAULT_CLR;
        }
    }
    else
    {
        temp_c_JE_HF = 0;
    }
    ////降额标识清除
    if (Ctemp_JE_flag == 0)            //202109更改
    {
        run_JE_flag = 0;
    }
    ////////////////////////
    ////停机保护条件
    /////////////母线电压过压保护////////////////////
    static uint16 Udc_High_Stop_Cnt = 0;
    if (Udc_up >= 390)
    {
        if (Udc_High_Stop_Cnt < 48)
        {
            Udc_High_Stop_Cnt++;
        }
        else
        {
            Udc_High_Stop_Cnt = 0;
            errors1 |= 0x0002; //周期BIT故障
            errors2 |= 0x0002; //过压停机
            run_selfstop();
            UDC_High_Flag = 1;
        }
    }
    else
    {
        Udc_High_Stop_Cnt = 0;
    }
    /////////////母线电压欠压保护////////////////////
    static uint16 Udc_Low_Stop_Cnt = 0;
    if (Udc_up < 170) //170V欠压停机 测试修改为40V
    {
        if (Udc_Low_Stop_Cnt < 3)
        {
            Udc_Low_Stop_Cnt++;
        }
        else
        {
            Udc_Low_Stop_Cnt = 0;
            errors1 |= 0x0002; //周期BIT故障
            errors2 |= 0x0004; //欠压告警
            UDC_Low_Flag = 1;
            run_selfstop();
        }
    }
    else
    {
        Udc_Low_Stop_Cnt = 0;
    }
    ////堵转//失步保护
    static uint16 OutStep_Cnt = 0;
    in_1 = (((uint32) Is.Alpha * Is.Alpha) >> 13)
            + (((uint32) Is.Beta * Is.Beta) >> 13);
    in_2 = (((uint32) in_1 * g_k_RIbase_Smp2PU * 5) >> 13);
    in_3 = ((uint32) ACPower * 307) >> 10;
    in_4 = (((uint32) Is_Lim * Is_Lim) >> 13) >> 6;     //IS达到电流限幅的0.125倍启用失步保护
    if ((in_2 >= in_3) && (TRUE == GlobleFlag.b_RunFOC) && (in_1 >= in_4)&&(IFtoSMO_Switch==1))
    {
        if (OutStep_Cnt < 5000)
        {
            OutStep_Cnt++;
        }
        else
        {
            OutStep_Cnt = 0;
            errors1 |= 0x0002;      //周期BIT故障
            errors1 |= 0x0020;      //堵转故障
            OutStep_Stop_Flag = 1;
            run_selfstop();
        }

    }
    else
    {

        if (OutStep_Cnt > 1)
            OutStep_Cnt--;
        else
            OutStep_Cnt = 0;
    }

    /***********************新增US.Q失步保护***********************/
    static sint16 Oms_SB_Stop_Cnt = 0;
    if( (TRUE == GlobleFlag.b_RunFOC)&&(PLL.PllESpeed_M >= 8000)&&(Us.Q < 2000) )
    {
        if (Oms_SB_Stop_Cnt < 10000)
        {
            Oms_SB_Stop_Cnt++;
        }
        else
        {
            Oms_SB_Stop_Cnt = 0;
            errors1 |= 0x0002;      //周期BIT故障
            errors1 |= 0x0020;      //堵转故障
            run_selfstop();
        }
    }
    else
    {
        if (Oms_SB_Stop_Cnt > 1)
            Oms_SB_Stop_Cnt--;
        else
            Oms_SB_Stop_Cnt = 0;
    }
    /***********************新增US.Q失步保护***********************/

    /***********************新增低速保护***********************/
    static sint16 Oms_DS_Stop_Cnt = 0;
    if( (TRUE == GlobleFlag.b_RunFOC)&&(PLL.PllESpeed_M < 1000)&&( IFtoSMO_Switch == 1 ) )
    {
        if (Oms_DS_Stop_Cnt < 5000)
        {
            Oms_DS_Stop_Cnt++;
        }
        else
        {
            Oms_DS_Stop_Cnt = 0;
            errors1 |= 0x0002;      //周期BIT故障
            errors1 |= 0x0020;      //堵转故障
            run_selfstop();
        }
    }
    else
    {
        if (Oms_DS_Stop_Cnt > 1)
            Oms_DS_Stop_Cnt--;
        else
            Oms_DS_Stop_Cnt = 0;
    }
    /***********************新增低速保护***********************/

    /////////////母线电流过流////////////////////
    static uint16 Idc_Pro_Stop_Cnt = 0;
    if (Idc_up > 45)             //45-大于9A  持续48ms以上过流  50-10A
    {
        if (Idc_Pro_Stop_Cnt < 48)
        {
            Idc_Pro_Stop_Cnt++;
        }
        else
        {
            Idc_Pro_Stop_Cnt = 0;
            errors1 |= 0x0002;     //周期BIT故障
            errors1 |= 0x0040;     //严重故障
            errors2 |= 0x0001;     //母线过流停机
            IDC_Stop_Flag = 1;
            run_selfstop();
        }
    }
    else
    {
        Idc_Pro_Stop_Cnt = 0;
    }
    //控制器温度超过125°停机
    static uint16 Ctemp_JE_Cnt2 = 0;
    if ((temp_control_up >= 105)&&(Ctemp_JE_flag==2))/////570：125℃ 无降额要求
    {
        if (Ctemp_JE_Cnt2 < 3000)
        {
            Ctemp_JE_Cnt2++;
        }
        else
        {
            Ctemp_JE_Cnt2 = 0;
            errors1 |= 0x0002; //周期BIT故障
            errors2 |= 0x0040;  //过热告警
            run_selfstop();
            Ctemp_Stop_flag = 1;///3:降低至0
            DJ_FAULT_SET;
        }
    }
    else
    {
        Ctemp_JE_Cnt2 = 0;
    }

    //恢复停机程序
    static uint16 idc_stop_HF = 0;
    static uint16 udc_stop_HF = 0;       //电压恢复
    if (run_stop_flag == 1)         //进入停机保护程序
    {
        StateTest.StartCmd = 0;
        AsrPI.Speed_Ref = 0;
        GlobleFlag.b_ClrParamEn = 1;
        DisablePWM();
        //延时5S判断，5S后结合参数检测，清除故障标志，及停机标志
        if (run_stop_cnt < 5000)
        {
            /*************************增加故障存储*************************/
                    if( (EEWLock == 1)&&(FAULT_BC_FLAG == 0) )
                    {
                      if(Eeprom_Cnt<10)
                      {
                          Eeprom_Cnt++;
                      }
                      else
                      {
                          Eeprom_Cnt = 0;
                          if(step==0)
                          {
                              write_e2prom(0xFF80,errors1); //errors1
                              step = 1;
                          }
                          else if(step==1)
                          {
                              write_e2prom(0xFF70,errors2); //errors2
                              step = 0;
                              FAULT_BC_FLAG = 1;
                          }
                          else
                          {}
                      }
                    }
            /*************************增加故障存储*************************/
            run_stop_cnt++;

            if((run_stop_cnt <= 1000)&&(run_stop_cnt > 0))
            {
                QD_RST_ENABLE;////初始化驱动芯片复位脚拉低
            }
            else
            {
                QD_RST_DISABLE;
            }
        }
        else
        {
            //检测参数正常，清除故障及标志，停机保护恢复。
            //母线过流恢复
            if (Idc_up < 10) //10-低于2A持续 3S以上清除故障
            {
                if (idc_stop_HF < 3000)
                {
                    idc_stop_HF++;
                }
                else
                {
                    idc_stop_HF = 0;
                    errors2 &= 0xFFFE;       //清母线过流停机故障；
                    IDC_Stop_Flag = 0;
                }
            }
            else
            {
                idc_stop_HF = 0;
            }

            //相电流过流恢复
            if ((ia_up < 50) && (ib_up < 50) && (ic_up < 50))
            {
                if (iac_stop_HF < 3000)
                {
                    iac_stop_HF++;
                }
                else
                {
                    iac_stop_HF = 0;
                    errors2 &= 0xFFF7;       //清相电流过流停机故障；
                    Phase_Stop_Flag = 0;
                }
            }
            else
            {
                iac_stop_HF = 0;
            }
            //母线电压
            if ((Udc_up > 180) && (Udc_up < 380))
            {
                if (udc_stop_HF < 2000)
                {
                    udc_stop_HF++;
                }
                else
                {
                    udc_stop_HF = 0;
                    errors2 &= 0xFFFD;        //清过压停机故障
                    errors2 &= 0xFFFB; //欠压告警
                    UDC_High_Flag = 0;
                    UDC_Low_Flag = 0;
                }
            }
            else
            {
                udc_stop_HF = 0;
            }
            ////控制器温度停机恢复
            static uint16 temp_c_STOP_HF = 0;
            if (temp_control_up <= 75 )         //低于90℃  1051
            {
                if (temp_c_STOP_HF < 3000)       //3S恢复
                {
                    temp_c_STOP_HF++;
                }
                else
                {
                    temp_c_STOP_HF = 0;
                    errors2 &= 0xFFBF;            //清控制器过热告警
                    Ctemp_Stop_flag = 0;
                    DJ_FAULT_CLR;
                }
            }
            else
            {
                temp_c_STOP_HF = 0;
            }
            if (PLL.PllESpeed_M == 0)
            {
                errors1 &= 0xFFDF;      //堵转恢复
                OutStep_Stop_Flag = 0;
            }
            //清标志;
            if (((UDC_High_Flag) == 0) && ((UDC_Low_Flag) == 0)
                    && ((OutStep_Stop_Flag) == 0) && ((Phase_Stop_Flag) == 0)
                    && ((IDC_Stop_Flag) == 0)&&(Ctemp_Stop_flag == 0))
            {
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

//    static uint16 Idc_Cnt = 0;
//    static uint16 Idc_sum = 0;

//    udc0 = (sint16)(((sint32)(AdcSampVal.ADC_270vRead)*60)>>9);   //---49----317A原始
//    udc0 = 270;
//    static sint16 Udc1_cnt =0;
//    static sint16 Udc1_sum =0;
//    if(Udc1_cnt < 16)
//    {
//        Udc1_cnt++;
//        Udc1_sum += udc0;
//    }else
//    {
//        Udc1_cnt = 0;
//        Udc_up = Udc1_sum >>4;
//        Udc1_sum = 0;
//    }


//    u28dc0 = (sint16) (((sint32) (AdcSampVal.ADIN_U28Read) * 21) >> 10); //---49----317A原始
//    static sint16 U28_cnt = 0;
//    static sint16 U28_sum = 0;
//    if (U28_cnt < 16)
//    {
//        U28_cnt++;
//        U28_sum += u28dc0;
//    }
//    else
//    {
//        U28_cnt = 0;
//        U28dc_up = U28_sum >> 4;
//        U28_sum = 0;
//    }

//    if ((AdcSampVal.ImRead > AdcSampVal.ImMeasOffset)
//            && (PowerOnDelayFlag == 1))
//    {
//        idc0 = (sint16) (((sint32) (AdcSampVal.ImRead - AdcSampVal.ImMeasOffset)
//                * 154) >> 10);
//        //Idc_tmp = Idc_tmp + ((idc0-Idc_tmp + 1)>>1);
//    }
//    else
//    {
//        idc0 = 0;
//    }
//    if (Idc_Cnt < 32)
//    {
//        Idc_Cnt++;
//        Idc_sum += idc0;
//    }
//    else
//    {
//        Idc_Cnt = 0;
//        Idc_up = Idc_sum >> 5;
//        Idc_sum = 0;
//    }
    //温度求平均
    static int16 c_tmpr = 0;
    static int32 temp_c_sum = 0;
    static uint16 temp_c_cnt = 0;
    //--------------------------控制器温度----------------------------
    //c_tmpr = (Adc_Calibration(AdcSampVal.ADC_PTSHRead));
     c_tmpr = KZQ_TEMP_CAL(AdcSampVal.ADC_PTSHRead);
//    c_tmpr = AdcSampVal.ADC_PTSHRead;
    if (temp_c_cnt < 1024)
    {
        temp_c_cnt++;
        temp_c_sum += (int32)c_tmpr;
    }
    else
    {
        temp_c_cnt = 0;
//        if(WORK_MODE == 0)
//        {
          temp_control_up = (int16)(temp_c_sum >> 10);
//        }
//        else if(WORK_MODE == 5)
//        {
//          temp_control_up = 115;
//        }
//        else{}
        temp_c_sum = 0;
    }

    // 电机温度计算，并联电阻2K；
    // 电机温度计算，串联电阻1K, 2.5V；
//    static sint16 m_tmprup = 0;
//    static sint32 m_tmprup_sum = 0;
//    static uint16 m_tmprup_cnt = 0;

//    m_tmpr = (Adc_Calibration(AdcSampVal.ADC_M_PTSHRead));
//    m_tmprup = DJ_TEMP_CAL(AdcSampVal.ADC_M_PTSHRead);
//    m_tmprup = AdcSampVal.ADC_M_PTSHRead;
//
//    if(m_tmprup>=2108)
//    {
//        m_tmprup = 1501;
//    }
//
//    if(m_tmprup_cnt < 1024)
//    {
//        m_tmprup_cnt++;
//        m_tmprup_sum += (uint32)m_tmprup;
//    }else
//    {
//        m_tmprup_cnt = 0;
//        temp_motor_up = (sint16)(m_tmprup_sum >> 10);
//        m_tmprup_sum = 0;
//    }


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

    ACPower_Temp = Udc_up*Idc_up;               //运行功率计算
//    ACPower_Temp = Idc_up*270;               //运行功率计算


    ACPower += ((ACPower_Temp - ACPower)>>3);
    if(ACPower<0)
    {
        ACPower = 0;
    }
/**************实时功率计算***************/
    if(WORK_MODE == 0)
    {
       SpeedCommond(11300);  //11300
    }
    else if(WORK_MODE == 5)
    {
       SpeedCommond(8700);   //8700
    }
    else{}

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

void write_e2prom(Uint16 start_addr_w,Uint16 INPUT_VALUE)      //写入E2PROM数据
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
    send_byte(0x0000);
    DELAY_US(delay_num);
    send_byte(start_addr_w & 0xFF00);                //地址低8?
    DELAY_US(delay_num);
    send_byte(start_addr_w<<8);             //地址高8位
    DELAY_US(delay_num);

    if( (start_addr_w == 0xFFF0)||(start_addr_w == 0xFFE0)||(start_addr_w == 0xFFD0)||(start_addr_w == 0xFFC0)||(start_addr_w == 0xFFB0)||(start_addr_w == 0xFFA0)||(start_addr_w == 0xFF90)||(start_addr_w == 0xFF80)||(start_addr_w == 0xFF70) )         //设备号
    {
        send_byte(INPUT_VALUE<<8);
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

    send_byte(0x0000);
    DELAY_US(delay_num);
    send_byte(start_addr_r & 0xFF00);           //high 8bit address
    DELAY_US(delay_num);
    send_byte(start_addr_r<<8);        //low 8bit address
    DELAY_US(delay_num);
    if( (start_addr_r == 0xFFF0)||(start_addr_r == 0xFFE0)||(start_addr_r == 0xFFD0)||(start_addr_r == 0xFFC0)||(start_addr_r == 0xFFB0)||(start_addr_r == 0xFFA0)||(start_addr_r == 0xFF90)||(start_addr_r == 0xFF80)||(start_addr_r == 0xFF70) )         //设备号
    {
        read_byte();                   //读取的设备号
    }

    DELAY_US(delay_num+1);             //
    JM71180_CS = 1;
}

//int16 DJ_TEMP_CAL(Uint16 TEMP_SZL)
//{
//    int16 OUT_TMPR = 0;
//    if(TEMP_SZL < 1160)  //-55摄氏度
//    {
//        OUT_TMPR = -55;
//    }
//    else if(TEMP_SZL < 1220)  //-50摄氏度~-40摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*186>>10)-262);
//    }
//    else if(TEMP_SZL < 1250)  //-40摄氏度~-30摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*640>>10)-802);
//    }
//    else if(TEMP_SZL < 1290)  //-30摄氏度~-20摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*276>>10)-365);
//    }
//    else if(TEMP_SZL < 1320)  //-20摄氏度~-10摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*310>>10)-406);
//    }
//    else if(TEMP_SZL < 1350)  //-10摄氏度~ 0摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*301>>10)-394);
//    }
//    else if(TEMP_SZL < 1390)  // 0摄氏度~ 10摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*331>>10)-433);
//    }
//    else if(TEMP_SZL < 1420)  // 10摄氏度~ 20摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*331>>10)-433);
//    }
//    else if(TEMP_SZL < 1450)  // 20摄氏度~ 30摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*353>>10)-463);
//    }
//    else if(TEMP_SZL < 1480)  // 30摄氏度~ 40摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*353>>10)-463);
//    }
//    else if(TEMP_SZL < 1510)  // 40摄氏度~ 50摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*353>>10)-463);
//    }
//    else if(TEMP_SZL < 1530)  // 50摄氏度~ 60摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*394>>10)-522);
//    }
//    else if(TEMP_SZL < 1560)  // 60摄氏度~ 70摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*379>>10)-500);
//    }
//    else if(TEMP_SZL < 1590)  // 70摄氏度~ 80摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*379>>10)-500);
//    }
//    else if(TEMP_SZL < 1610)  // 80摄氏度~ 90摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*410>>10)-547);
//    }
//    else if(TEMP_SZL < 1630)  // 90摄氏度~ 100摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*445>>10)-602);
//    }
//    else if(TEMP_SZL < 1660)  // 100摄氏度~ 110摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*427>>10)-573);
//    }
//    else if(TEMP_SZL < 1680)  // 110摄氏度~ 120摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*410>>10)-546);
//    }
//    else if(TEMP_SZL < 1700)  // 120摄氏度~ 130摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*512>>10)-712);
//    }
//    else if(TEMP_SZL < 1720)  // 130摄氏度~ 140摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*487>>10)-671);
//    }
//    else if(TEMP_SZL < 1750)  // 140摄氏度~ 150摄氏度
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*466>>10)-635);
//    }
//    else  // 150摄氏度以上
//    {
//        OUT_TMPR = (sint16)((((Uint32)TEMP_SZL)*500>>10)-692);
//    }
//    if(OUT_TMPR > 200)
//    {
//       OUT_TMPR = 0;
//    }
//
//    return OUT_TMPR;
//}

int16 KZQ_TEMP_CAL(Uint16 KZQ_TEMP_SZL)
{
    int16 KZQ_OUT_TMPR = 0;
    if(KZQ_TEMP_SZL > 3931)  //0摄氏度及以下
    {
        KZQ_OUT_TMPR = 0;
    }
    else if( (KZQ_TEMP_SZL > 3685)&&(KZQ_TEMP_SZL <=  3931) )  //10摄氏度~0摄氏度
    {
        KZQ_OUT_TMPR = 160 - (int16)((((int32)KZQ_TEMP_SZL)*42>>10));
    }
    else if( (KZQ_TEMP_SZL > 3385)&&(KZQ_TEMP_SZL <=  3685) )  //20摄氏度~10摄氏度
    {
        KZQ_OUT_TMPR = 133 - (int16)((((int32)KZQ_TEMP_SZL)*34>>10));
    }
    else if( (KZQ_TEMP_SZL > 3042)&&(KZQ_TEMP_SZL <=  3385) )  //30摄氏度~20摄氏度
    {
        KZQ_OUT_TMPR = 119 - (int16)((((int32)KZQ_TEMP_SZL)*30>>10));
    }
    else if( (KZQ_TEMP_SZL > 2672)&&(KZQ_TEMP_SZL <=  3042) )  //40摄氏度~ 30摄氏度
    {
        KZQ_OUT_TMPR = 112 - (int16)((((int32)KZQ_TEMP_SZL)*28>>10));
    }
    else if( (KZQ_TEMP_SZL > 2298)&&(KZQ_TEMP_SZL <=  2672) )  // 50摄氏度~ 40摄氏度
    {
        KZQ_OUT_TMPR = 111 - (int16)((((int32)KZQ_TEMP_SZL)*28>>10));
    }
    else if( (KZQ_TEMP_SZL > 1940)&&(KZQ_TEMP_SZL <=  2298) )  // 60摄氏度~ 50摄氏度
    {
        KZQ_OUT_TMPR = 114 - (int16)((((int32)KZQ_TEMP_SZL)*29>>10));
    }
    else if( (KZQ_TEMP_SZL > 1614)&&(KZQ_TEMP_SZL <=  1940) )  // 70摄氏度~ 60摄氏度
    {
        KZQ_OUT_TMPR = 120 - (int16)((((int32)KZQ_TEMP_SZL)*32>>10));
    }
    else if( (KZQ_TEMP_SZL > 1327)&&(KZQ_TEMP_SZL <=  1614) )  // 80摄氏度~70摄氏度
    {
        KZQ_OUT_TMPR = 126 - (int16)((((int32)KZQ_TEMP_SZL)*36>>10));
    }
    else if( (KZQ_TEMP_SZL > 1087)&&(KZQ_TEMP_SZL <=  1327) )   // 90摄氏度~ 80摄氏度
    {
        KZQ_OUT_TMPR = 135 - (int16)((((int32)KZQ_TEMP_SZL)*43>>10));
    }
    else if( (KZQ_TEMP_SZL > 888)&&(KZQ_TEMP_SZL <=  1327) )  // 100摄氏度~ 90摄氏度
    {
        KZQ_OUT_TMPR = 145 - (int16)((((int32)KZQ_TEMP_SZL)*51>>10));
    }
    else if( (KZQ_TEMP_SZL > 723)&&(KZQ_TEMP_SZL <=  888) )   // 110摄氏度~ 100摄氏度
    {
        KZQ_OUT_TMPR = 154 - (int16)((((int32)KZQ_TEMP_SZL)*62>>10)) ;
    }
    else if( (KZQ_TEMP_SZL > 591)&&(KZQ_TEMP_SZL <=  723) )    //120摄氏度~110摄氏度
    {
        KZQ_OUT_TMPR = 165 - (int16)((((int32)KZQ_TEMP_SZL)*78>>10));
    }
    else if( (KZQ_TEMP_SZL > 484)&&(KZQ_TEMP_SZL <=  591) )    //130摄氏度~120摄氏度
    {
        KZQ_OUT_TMPR = 175 - (int16)((((int32)KZQ_TEMP_SZL)*95>>10));
    }
    else if( (KZQ_TEMP_SZL > 398)&&(KZQ_TEMP_SZL <=  484) )    //140摄氏度~130摄氏度
    {
        KZQ_OUT_TMPR = 186 - (int16)((((int32)KZQ_TEMP_SZL)*119>>10));
    }
    else if( (KZQ_TEMP_SZL > 329)&&(KZQ_TEMP_SZL <=  398) )    //150摄氏度~140摄氏度
    {
        KZQ_OUT_TMPR = 198 - (int16)((((int32)KZQ_TEMP_SZL)*148>>10));
    }
    else  // 150摄氏度以上
    {
        KZQ_OUT_TMPR = 198 - (int16)((((int32)KZQ_TEMP_SZL)*148>>10));
    }

    KZQ_OUT_TMPR = KZQ_OUT_TMPR + READ_TEMP_BC;

    if(KZQ_OUT_TMPR < 0)
    {
        KZQ_OUT_TMPR = 0;
    }

    if(KZQ_OUT_TMPR > 150)
    {
        KZQ_OUT_TMPR = 150;
    }
    return KZQ_OUT_TMPR;
}
