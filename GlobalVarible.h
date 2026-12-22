/*
 * DriverPara.h
 *
 *  Created on: 2020年8月20日
 *      Author: ZGY
 */
//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: GlobalVarible.h

// 文件版本: 1.0

// 文件描述: 本文包含全局变量及结构体

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.08.20--初始发布
// 1.1--张冠亚-2020.09.27--增加全局标志位结构体
// 1.2--张冠亚-2020.09.30--增加结构体声明
//***************************************************************************

#ifndef GLOBALVARIBLE_H_
#define GLOBALVARIBLE_H_

#include "Platform_Types.h"
#include "IQmath.h"
#include "DriverPara.h"
#include "MotorPara.h"
#include "ACR.h"
#include "ASR.h"
#include "ADC.h"
#include "CoordTrans.h"
#include "Resolver.h"
#include "SVPWM.h"
#include "SMO.h"
#include "Filter.h"
#include <StateMachine.h>
#include "CalcRamp.h"

/***********************************************************
*                 宏定义                                                         *
***********************************************************/
#define LEDRUN  GpioDataRegs.GPATOGGLE.bit.GPIOA9
#define LEDSET  GpioDataRegs.GPASET.bit.GPIOA9
#define LEDCLC  GpioDataRegs.GPACLEAR.bit.GPIOA9

#define FAULT   GpioDataRegs.GPBDAT.bit.GPIOB12

#define RECORDLENTH  (160)

//控制相关设置
#define CURRLOOPCNT   (20)   // 电流环运行次数(次)（运行完后执行速度环）
#define LEVEL         3      // 运行模式
                             // 0   VF
                             // 1   IF
                             // 2   有传感器
                             // 3   无传感器
#define SMPTIM        (1024)  // 电流零点采样次数(次)
#define ISOFFSET      (2048) // 电流初始采样判断参考值

#define CUTSPEED      (1000)  // 有感切换无感速度点(rpm)

#define CUT_KEEPTIME  (300)  // 有感切换无感速度点保持时间
                             // 具体保持时间计算公式为：
                             // CUT_KEEPTIME * PWM频率/(CURRLOOPCNT*1000) (ms)
#define LOC_VOLTAGE   (1200)  // 初始定位电压(Q14标幺值)需根据实际电压计算

#define MATH_PI_OVER_TWO_IQ    (16383) ///对应90°

//#define RECORD_LENTH  (1024)
//******************调试时使能1*******************************//
//******************正式产品不使能*****************************//
#define DEBUG_EN       0
/***********************************************************
*                 全局变量声明                                                         *
***********************************************************/
extern uint16 SelfCheck_Step;
extern uint16 SelfCheckDelay;
extern sint16 g_PWMCtrPeriod;   //PWM计数器周期值
extern sint32 g_MachSpeed;   // 机械转速
extern sint16 g_ACRCNT;      // 电流环运行次数
extern sint16 g_FaultCNT;    // 故障计数器
extern sint16 g_Filter_a;
extern sint16 Angle_VF;      // VF中给定角度 -32768 to 32767 为-pi to pi
extern sint16 Angle_Step;    // VF中每次角度变化量
extern sint16 g_SpeedSlope_open;  //转速变化斜率 每秒变化 rpm/s
extern sint16 g_SpeedSlope_close;  //转速变化斜率 每秒变化 rpm/s
extern uint16 g_LEDTimerFlag; //LED状态指示灯变量
extern int16 Udc_a;

// 建议在debug中使用
extern sint16 fc_test;
extern sint16 AngleEst_test;
extern sint16 AngleAdd_test;
extern sint16 FOCtoSMO_Theta_Switch;
extern sint16 FOCtoSMO_Speed_Switch;
extern sint16 IFtoSMO_Switch;
extern sint16 g_We;
//反正切计算角度变量
extern sint16 Theta_atan_test;

extern sint16 g_AngleDiff ;    // 根据速度进行插值计算的补偿角度

// 测试用全局变量
extern sint16 t_ACRIqPIOut ;
extern sint16 t_ACRIdPIOut ;
extern sint16 g_Uamp;  //Ualpha与Ubeta矢量和
extern sint16 g_Inject;


extern sint16 Angle_TEST;
extern sint32 AngleDelta;
extern sint16 IqRef;

//通讯故障定义
extern uint16 erRcv_A;
extern uint16 erRcv_B;
extern uint16 Number0;              //E2PROM中读取的电机编号
extern uint16 Motor_Number;         //电机编号
extern uint16 Motor_Number_First;         //电机编号
extern uint16 Motor_Number_A;         //电机编号
extern uint16 Motor_Number_B;         //电机编号
extern uint16 command;
extern uint16 command_A;
extern uint16 command_B;
extern uint16 EEPromReadEn;
extern uint16 EEreadfinish;
extern uint16 StoreFault[5];
extern uint16 EEreadfinishCnt;
extern uint16 RS422_ENABLE_FLAG;
extern uint16 RS422_ENABLE_CNT;
extern uint16 WORK_MODE;

extern uint16 EEW_En1;
extern uint16 FH_BC;
extern uint16 KW_BC;
extern uint16 DW_BC;

extern uint16 K_FH;
extern uint16 K_BC;

extern sint16 READ_FH_BC;
extern sint16 READ_TEMP_BC;
extern sint16 READ_MOTOR_BC;

extern sint16 READ_KFH;
extern sint16 READ_VOLT_BC;

extern uint16 FAULT_BC_FLAG;
extern uint16 Flash_Flag;
extern uint16 Model;                  //模式指令；
extern uint16 Model_A;                //模式指令；
extern uint16 Model_B;                //模式指令；
extern uint16 motor_flag;
extern uint16 IF_CURRENT;
extern uint16 V28_ST;
extern uint16 Read_eprom_flag;
extern uint16 Write_eprom_flag;
extern sint16 g_AcrKp;       //特别注意Kp为IQ10  范围-32 t0 +32
extern sint16 g_AcrKi;       //特别注意Ki为IQ13  范围-4 to +4

extern sint16 g_WDKp;       //特别注意Kp为IQ10  范围-32 t0 +32
extern sint16 g_WDKi;       //特别注意Ki为IQ13  范围-4 to +4

extern sint16 g_SMO_F;
extern sint16 g_SMO_G;
extern sint16 g_SMO_Ksw;

extern sint16 g_PllKp;       //特别注意Kp为IQ10  范围-32 t0 +32
extern sint16 g_PllKi;       //特别注意Ki为IQ13  范围-4 to +4
extern sint16 g_AsrKp_Sensorless;  //无感kp，特别注意Kp为IQ13  范围-4 t0 +4
extern sint16 g_AsrKi_Sensorless;  //无感ki，特别注意Ki为IQ13  范围-4 to +4
/***********************************************************
*                 结构体定义                                                         *
***********************************************************/

typedef enum MOTOR_CONTROL_TYPE_ENUM_DEF
{
    VF              = 0,
    IF              = 1,
    SENSORFOC       = 2,
    SENSORLESSFOC   = 3

}MOTOR_CONTROL_TYPE_ENUM;


// 状态机测试转换 条件变量
typedef struct STATEMACHINE_TEST_DEF {
    sint16   FaultState;
    sint16   LowVolt28;
    sint16   HighVolt270;
    boolean  SelfCheckCmd;
    boolean  CheckFinish;

    boolean  CheckFault;
    boolean  StartCmd;
    boolean  InitDown;   // 默认值：0
    sint16   MotorSpeed;
    sint16   BootLoader;
    sint16   On;
    sint16   Off;
}STATEMACHINE_TEST;

#define STATEMACHINE_TEST_DEFULT { \
        0,28,270,0,0,\
        0,0,0,0,0,0,0\
                                  }

// 全局变量标志位，用于状态机调用应用层不同程序
typedef struct GLOBALFLAG_STRUCT_DEF{

    boolean b_PWMEn:1;              /*  PWM输出使能标志位
                                      Init、Standby、Ready、BootLoader、ShutDown、Fault状态下为0;
                                      Run状态下为1, ParamCheck 状态下为1;
                                      Run-Ready：切换过程中清0; ParamCheck-Ready：切换过程中清0        */

    boolean b_PWMDisEn:1;           /*  PWM输出失能标志位
                                                                                                                        默认值：1 代表在Init状态中就使能*/

    boolean b_InitParamEn:1;        /*  ACRPI、ASRPI、滤波、全局变量参数初始化使能标志位
                                                                                                                         默认值：1 代表在Init状态中就使能  Init-Standby 切换过程清0         */


    boolean b_InitADCSampValEn:1;     /*  ADC采样值初始化使能标志位
                                      Init状态进入后置1; Init-Standby 切换过程清0                    */

    boolean b_DataCommEn:1;           /*  启动数据通信使能标志位
                                      Standby状态进入后置1; ShutDown状态持续300ms后 切换过程清0          */

    boolean b_CalcHVBusSampEn:1;      /*  高压母线电压采样计算使能标志位
                                      Standby状态进入后置1; ShutDown状态清0                          */

    boolean b_CalcLVBusSampEn:1;      /*  低压母线电压采样计算使能标志位
                                      Standby状态进入后置1; ShutDown状态清0                          */

    boolean b_CalcMTTemptSampEn:1;    /*  电机温度采样计算使能标志位
                                      Standby状态进入后置1; ShutDown状态清0                          */

    boolean b_CalcDRVTemptSampEn:1;   /*  驱动器温度采样计算使能标志位
                                      Standby状态进入后置1; ShutDown状态清0                          */

    boolean b_DiagASWFaultEn:1;       /*  应用层故障检测使能标志位
                                      Standby状态进入后置1; ShutDown状态清0                          */

    boolean b_ClrParamEn:1;           /*  ACRPI、ASRPI、速度队列参数值清除使能标志位
                                      Standby状态进入后置1; Standby-Run 切换过程清0                  */

    boolean b_DiagFOCFaultEn:1;       /*  FOC故障检测使能标志位
                                      Run状态进入后置1; Run-Ready 切换过程清0                        */

    boolean b_ThetaLocationEn:1;     /*   Theta初始角度定位
                                                                                              */

    boolean b_RunFOC:1;               /*  FOC使能标志位
                                      Run状态进入后置1; Run-Ready 切换过程清0                           */

    boolean b_CheckMTParamEn:1;       /*  电机参数检测使能标志位
                                      ParamCheck状态进入后置1                                       */

} GLOBALFLAG_STRUCT;

#define GLOBALFLAG_STRUCT_DEFULT {  \
    0,1,0,0,0,\
    0,0,0,0,0,\
    0,0,0,0,0,\
}
#if DEBUG_EN
//*********************调试模式/正常模式切换状态控制全局变量*********************///
// 全局变量标志位，用于状态机调用应用层不同程序
typedef struct PROTOCALFLAG_STRUCT_DEF{

    boolean b_ParameterSetEn:1;            /*参数设置使能标志位*/

    boolean b_ProtocalSwichEn:1;           /*协议切换使能标志位*/

    boolean b_LRloadEn:1;                  /*LR切换使能标志位*/

    uint16  ParameterSetEnCnt;
    uint16  ParameterUnSetEnCnt;

    uint16  LRloadEnCnt;
    uint16  LRloadUnEnCnt;

    uint16  ProtocalSwichCnt;

} PROTOCALFLAG_STRUCT;

#define PROTOCALFLAG_STRUCT_DEFULT {  \
    0,0,0,0,\
    0,0,0,0,\
}
//*********************调试模式/正常模式切换状态控制全局变量*********************///
// 全局变量标志位，用于状态机调用应用层不同程序
typedef struct PARAMETER_REV_STRUCT_DEF{

    uint16 AcrP;            /*参数设置使能标志位*/
    uint16 AcrI;           /*协议切换使能标志位*/
    uint16 AsrP;                  /*LR切换使能标志位*/
    uint16 AsrI;
    uint16 PLLP;
    uint16 PLLI;
    uint16 ACScaled;
    uint16 SMOF;
    uint16 SMOG;
    uint16 SMOKSW;
    uint16 Volfc;
    uint16 StartIF;
    sint16 SpdSet;
    uint16 RecordFinish;
    uint16 RecordRead;//RecordRead==0初始值 RecordRead==1 开始读 RecordRead==2 开始写
} PARAMETER_REV_STRUCT;

#define PARAMETER_REV_STRUCT_DEFULT {  \
    0,0,0,0,\
    0,0,0,0,\
    0,0,0,0,\
    0,0,0,\
}
#endif

//**********时间片时间基准结构体********************//
typedef struct OMS_TIMER_STRUCT_DEF{

    boolean Oms100us_int_flag:1;          /*100us时间基准使能标志*/
    boolean Oms1ms_int_flag:1;            /*1ms时间基准使能标志位*/
    boolean Oms100ms_int_flag:1;          /*100ms时间基准使能标志*/

    uint16  Oms1ms_cnt;
    uint16  Oms100ms_cnt;

} OMS_TIMER_STRUCT;
#define OMS_TIMER_STRUCT_DEFULT {  \
    0,0,0,0,0,\
}
/***********************************************************
*                 结构体声明                                                         *
***********************************************************/
extern volatile MOTOR_CONTROL_TYPE_ENUM MODE;

extern const DriverPara  *pDRVParam;
extern const MotorPara   *pMTParam;

extern ACR_PI_STRUCT     AcrPI_D;
extern ACR_PI_STRUCT     AcrPI_Q;
extern WD_PI_STRUCT     PID_fw;

extern ASR_PI_STRUCT     AsrPI;
extern Slope_Typedef     Speed_Ramp;
extern sint16 g_AngleDiff_Step;    //自动补偿角度变化值
extern sint16 g_Udref_Max;    //ACR_D输出比较值上限
extern sint16 g_Udref_Min;    //ACR_D输出比较值下限

extern ADCSAMPLE_STRUCT  AdcSampVal;
extern COORDTRANS_STRUCT Is;
extern COORDTRANS_STRUCT  Us;

extern RESOLVER_STRUCT   Rslvr;

extern SvpwmStr          SVPWM;

extern RC16Filter_Typedef Speed_Filter;

extern GLOBALFLAG_STRUCT GlobleFlag;

extern SMO_STRUCT        SMO;
extern PLL_STRUCT        PLL;

#if DEBUG_EN
extern PARAMETER_REV_STRUCT ProtocalParRev422;
extern PROTOCALFLAG_STRUCT Protocal_Swich;
#endif

extern OMS_TIMER_STRUCT Oms_Timer_Swich;

//*******************参数切换全局变量******************//


extern int16 Udc_up;
extern int16 U28dc_up;
extern int16 udc0;
extern int16 u28dc0;

extern sint16 iau0;
extern sint16 ibu0;
extern sint16 icu0;
extern sint16 ia_up;
extern sint16 ib_up;
extern sint16 ic_up;

extern sint16 idc0;
extern sint16 Idc_up;
extern int16 temp_control_up;
extern sint16 temp_motor_up;
extern uint16 errors1;
extern uint16 errors2;

extern uint16 run_JE_flag;
extern uint16 run_stop_flag;
extern _iq Adc_k;
extern uint16 Adc_c;

extern uint16 READ_EEPROM_DATA[6];

//extern uint16 Oms1ms_int_flag;
#endif /* GLOBALVARIBLE_H_ */
