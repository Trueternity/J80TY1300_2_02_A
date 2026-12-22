/*
 * GlobalVarible.c
 *
 *  Created on: 2020年8月20日
 *      Author: ZGY
 */
#include "GlobalVarible.h"

/***********************************************************
*                 全局变量定义                                                         *
***********************************************************/
uint16 SelfCheck_Step = 0;
uint16 SelfCheckDelay = 0;
sint16 g_PWMCtrPeriod = 0;   //PWM计数器周期值
sint16 g_ACRCNT = 0;     // 电流环运算次数
sint32 g_MachSpeed;      // 机械角速度
sint16 g_FaultCNT = 0;    //故障计数器
sint16 g_Filter_a = 0;    //速度滤波器迭代系数
sint16 Angle_VF = 0;    //VF中给定角度 -32768 to 32767 为-pi to pi
sint16 Angle_Step = 0;  //VF中每次角度变化量
sint16 g_SpeedSlope_open = 0;  //转速变化斜率 每秒变化 rpm/s
sint16 g_SpeedSlope_close = 0;  //转速变化斜率 每秒变化 rpm/s

uint16 g_LEDTimerFlag = 0; //LED状态指示灯变量

int16 Udc_a = 8784;

// 测试参数 待确定 可以放在debug中
sint16 g_We = 0;    //Q14
sint16 fc_test = 0;
sint16 AngleEst_test = 0;
sint16 AngleAdd_test = 0;
sint16 FOCtoSMO_Theta_Switch = 0;
sint16 FOCtoSMO_Speed_Switch = 0;
sint16 IFtoSMO_Switch = 0;

sint16 Theta_atan_test = 0;

sint16 g_AngleDiff = 0;

// 测试用全局变量
sint16 t_ACRIqPIOut = 0;
sint16 t_ACRIdPIOut = 0;
sint16 g_AngleDiff_Step = 100;    //自动补偿角度变化值
sint16 g_Udref_Max = 100;    //ACR_D输出比较值上限
sint16 g_Udref_Min = -100;    //ACR_D输出比较值下限
sint16 g_Uamp = 0;  //Ualpha与Ubeta矢量和

sint16 g_Inject = 0;
//测试用变量
sint16 Angle_TEST = 2500;
sint32 AngleDelta = 0;
sint16 IqRef = 100;

uint16 motor_flag = 0;
uint16 Motor_Number = 8;           //电机编号
uint16 Motor_Number_First = 0;     //电机编号
uint16 Number0 = 0;
//uint16 Motor_Number_A = 8;         //电机编号
//uint16 Motor_Number_B = 8;         //电机编号
uint16 Model = 0;            //状态切换,1正常运行，2维护，3集中加载
uint16 Model_A = 0;            //状态切换,1正常运行，2维护，3集中加载
uint16 Model_B = 0;            //状态切换,1正常运行，2维护，3集中加载
sint16 g_AcrKp = 0;       //特别注意Kp为IQ10  范围-32 t0 +32
sint16 g_AcrKi = 0;       //特别注意Ki为IQ13  范围-4 to +4

sint16 g_WDKp = 0;       //特别注意Kp为IQ10  范围-32 t0 +32
sint16 g_WDKi = 0;       //特别注意Ki为IQ13  范围-4 to +4

sint16 g_SMO_F = 0;
sint16 g_SMO_G = 0;
sint16 g_SMO_Ksw = 0;

uint16 Flash_Flag = 0;

//电机上传你参数
int16 Udc_up = 0;
int16 U28dc_up = 0;
int16 udc0 = 0;
int16 u28dc0 = 0;
//20240425增加分参数
sint16 g_PllKp = 0;       //特别注意Kp为IQ10  范围-32 t0 +32
sint16 g_PllKi = 0;       //特别注意Ki为IQ13  范围-4 to +4
sint16 g_AsrKp_Sensorless;  //无感kp，特别注意Kp为IQ13  范围-4 t0 +4
sint16 g_AsrKi_Sensorless;  //无感ki，特别注意Ki为IQ13  范围-4 to +4

sint16 iau0 = 0;
sint16 ibu0 = 0;
sint16 icu0 = 0;
sint16 ia_up = 0;
sint16 ib_up = 0;
sint16 ic_up = 0;

sint16 idc0 = 0;
sint16 Idc_up = 0;
int16 temp_control_up = 0;
sint16 temp_motor_up = 0;
uint16 erRcv_A = 0;             //A串口故障计数
uint16 erRcv_B = 0;             //B串口故障计数

uint16 errors1 = 0;
uint16 errors2 = 0;
uint16 run_JE_flag = 0;
uint16 run_stop_flag = 0;

uint16 command = 0;
uint16 command_A = 0;
uint16 command_B = 0;
uint16 V28_ST = 0;
uint16 Read_eprom_flag = 0;
uint16 Write_eprom_flag = 0;
uint16 WORK_MODE = 0;

uint16 EEW_En1 = 0;
uint16 FH_BC = 0;
uint16 KW_BC = 0;
uint16 DW_BC = 0;

uint16 K_FH = 0;
uint16 K_BC = 0;


sint16 READ_FH_BC = 0;
sint16 READ_TEMP_BC = 0;
sint16 READ_MOTOR_BC = 0;
sint16 READ_KFH = 0;
sint16 READ_VOLT_BC = 0;

uint16 READ_EEPROM_DATA[6] = {0,0,0,0,0,0};

uint16 Adc_c = 0;

//uint16 Oms1ms_int_flag = 0;
_iq Adc_k = 0;

uint16 FAULT_BC_FLAG = 0;
uint16 IF_CURRENT = 0;
uint16 EEPromReadEn = 0;
uint16 EEreadfinish= 0;
uint16 StoreFault[5] = {0,0,0,0,0};

uint16 EEreadfinishCnt = 0;
uint16 RS422_ENABLE_FLAG = 0;
uint16 RS422_ENABLE_CNT = 0;
/***********************************************************
*                 结构体定义                                                         *
***********************************************************/
volatile MOTOR_CONTROL_TYPE_ENUM MODE;

const DriverPara  *pDRVParam;      // 驱动器参数
                                  // 在DriverPara.h中定义

const MotorPara   *pMTParam;       // 电机参数
                                  // 在MotorPara.h中定义

ACR_PI_STRUCT      AcrPI_D = ACRPI_CONST_DEFAULTS;
ACR_PI_STRUCT      AcrPI_Q = ACRPI_CONST_DEFAULTS;
WD_PI_STRUCT      PID_fw = WDPI_CONST_DEFAULTS;
ASR_PI_STRUCT      AsrPI   = ASRPI_CONST_DEFAULTS;
Slope_Typedef      Speed_Ramp;

RC16Filter_Typedef Speed_Filter = RC16Filter_DEFAULTS;

ADCSAMPLE_STRUCT   AdcSampVal;
COORDTRANS_STRUCT  Is = COORDTRANS_STRUCT_DEFAULTS;
COORDTRANS_STRUCT  Us = COORDTRANS_STRUCT_DEFAULTS;

RESOLVER_STRUCT    Rslvr = RESOLVER_DEFAULTS;

SMO_STRUCT         SMO = SMO_CONST_DEFAULTS;
PLL_STRUCT         PLL = PLL_CONST_DEFAULTS;
//*******************参数切换全局变量******************//
#if DEBUG_EN
PROTOCALFLAG_STRUCT Protocal_Swich = PROTOCALFLAG_STRUCT_DEFULT;
PARAMETER_REV_STRUCT ProtocalParRev422 = PARAMETER_REV_STRUCT_DEFULT;
#endif

OMS_TIMER_STRUCT Oms_Timer_Swich = OMS_TIMER_STRUCT_DEFULT;

