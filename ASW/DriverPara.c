//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: DriverPara.c

// 文件版本: 1.5

// 文件描述: 本文包含驱动器参数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// V1.0--张冠亚-2020.09.19--初始发布
// V1.1--张雪锋-2020.09.25--增加三菱驱器参数c_DriverPara2
// V1.2--张冠亚-2020.09.28--增加驱动器DR50A参数c_DriverPara3
// V1.3--张冠亚-2020.10.13--增加UdMax、UqMax、UdcMax对应标幺值
// V1.4--张雪锋-2020.10.16--增加参数初始化中积分限幅和Kp、Ki限幅（D轴和Q轴PI相同）
//                        修改g_k_Curr_SmpToPU格式为sint32，更新g_k_Curr_SmpToPU算法
//                        更新c_DriverPara3参数
// V1.5--张冠亚-2020.10.25--增加驱动器型号4,针对ACS-12电流传感器芯片
// V1.6--张冠亚-2020.10.27--增加驱动器型号5,针对ACS-20电流传感器芯片
//***************************************************************************

#include "DriverPara.h"
#include "GlobalVarible.h"
extern const DriverPara *pDRVParam;

uint16 g_k_HV_Smp2PU    = 0;
uint16 g_k_LV_Smp2PU    = 0;

uint32 g_k_RIbase_Smp2PU    = 0;

// 在ACR.c中引用

sint16 g_UqMax  = 0;      //q轴输出电压最大值（IQ14）
sint16 g_UqMin  = 0;      //q轴输出电压最小值（IQ14）
sint16 g_UdMax  = 0;      //d轴输出电压最大值（IQ14）
sint16 g_UdMin  = 0;      //d轴输出电压最大值（IQ14）
sint16 g_AngleMax = 0;  //电流环误差积分上限值（IQ13）
sint16 g_AngleMin = 0;  //电流环误差积分下限值（IQ13）

//ASR.c中引用
sint16 g_AsrKp_Sensor;  //有感kp，特别注意Kp为IQ13  范围-4 t0 +4
sint16 g_AsrKi_Sensor;  //有感ki，特别注意Ki为IQ13  范围-4 to +4
//sint16 g_AsrKp_Sensorless;  //无感kp，特别注意Kp为IQ13  范围-4 t0 +4
//sint16 g_AsrKi_Sensorless;  //无感ki，特别注意Ki为IQ13  范围-4 to +4

sint16 g_AsrOutMax;  //速度环输出电流最大值（IQ13）
sint16 g_AsrOutMin;  //速度环输出电流最小值（IQ13）
sint32 g_AsrIntgMax;  //速度环误差积分上限值（IQ14）
sint32 g_AsrIntgMin;  //速度环误差积分下限值（IQ14）

sint16 g_UdcMax = 0;
sint16 g_Wen = 0;     // 额定电角速度

sint32 g_k_Curr_SmpToPU = 0;

sint16 m_We_PU          = 0;//速度标幺值
sint16 m_StatResist_PU  = 0;//电阻标幺值
sint16 m_StatInductD_PU = 0;//D轴电感标幺值
sint16 m_StatInductQ_PU = 0;//Q轴电感标幺值
sint16 m_Posif_PU       = 0;//转子磁链标幺值
sint16 m_UdFeed         = 0;//D轴前馈量
sint16 m_UqFeed         = 0;//Q轴前馈量

const DriverPara c_DriverPara1 =
{
    1,           // OEM_DriverSN: 驱动器型号9

    2700,        // OEM_RateHighVolt： 单位0.1V，驱动器最大电压为425V，设置为电压基准值
    1667,        // OEM_RHVAdcVolt:单位0.001驱动器最大电压425V，对应AD采样口电压2.235V 270V对应1.667V

    280,         // OEM_RateLowVolt: 驱动额定低压电压 28.0V
    0,           // OEM_RLVAdcVolt: 驱动额定低压电压对应ADC输入电压0V
                 // 矫正值

    5000,        // OEM_RateCurrent: 驱动器额定电流 50A / 0.01A
    1200,        // OEM_RCAdcVolt: 驱动器额定电流对应电压(除去中心点)1.210V /0.001V   40mv/A * 0.6 *0.5
                 // 矫正值

    10000,       // OEM_MaxCurrent: 驱动器最大电流 100.00A

    0,           // OEM_DriverTempSnrType: 驱动器温度传感器选型
    0,           // OEM_MotorTempSnrType: 电机温度传感器选型

    10000,       // OEM_CarrWareFreq: 驱动器默认载波频率10kHz

    341,         // OEM_PwmDeadTime: 死区时间3.41us

    0,           // OEM_OverVoltPoint: 驱动器过压点  没有采样驱动器电压
    0,           // OEM_LowVoltPoint: 驱动器欠压点    没有采样驱动器电压

    0,           // OEM_OverCurrentPoint: 未采样
    1,           // OEM_DefaultMotorSN: 默认电机型号1
};

const DriverPara c_DriverPara2 =
{
    1,           // OEM_DriverSN: 驱动器型号9

    2700,        // OEM_RateHighVolt： 单位0.1V，驱动器最大电压为425V，设置为电压基准值
    1667,        // OEM_RHVAdcVolt:单位0.001驱动器最大电压425V，对应AD采样口电压2.235V

    280,         // OEM_RateLowVolt: 驱动额定低压电压 28.0V
    0,           // OEM_RLVAdcVolt: 驱动额定低压电压对应ADC输入电压0V
                 // 矫正值

    5000,        // OEM_RateCurrent: 驱动器额定电流 50A / 0.01A
    1200,        // OEM_RCAdcVolt: 驱动器额定电流对应电压(除去中心点)1.210V /0.001V   40mv/A * 0.6 *0.5
                 // 矫正值

    10000,       // OEM_MaxCurrent: 驱动器最大电流 100.00A

    0,           // OEM_DriverTempSnrType: 驱动器温度传感器选型
    0,           // OEM_MotorTempSnrType: 电机温度传感器选型

    10000,       // OEM_CarrWareFreq: 驱动器默认载波频率10kHz

    341,         // OEM_PwmDeadTime: 死区时间3.41us

    0,           // OEM_OverVoltPoint: 驱动器过压点  没有采样驱动器电压
    0,           // OEM_LowVoltPoint: 驱动器欠压点    没有采样驱动器电压

    0,           // OEM_OverCurrentPoint: 未采样
    1,           // OEM_DefaultMotorSN: 默认电机型号1
};
/***********************************************************************
* 函数名:InitDriverParam
*
* 功能描述:初始化驱动器参数
*
* 输入参数1: uint16 DriverSN     驱动器型号
*
* 返回值: boolean 计算返回状态
*         TRUE----初始化成功
*         FALSE---初始化失败
*
* 函数说明: 后续需要注意标幺系统的维护
*        可以不断增加驱动器数据表
*
***********************************************************************/
boolean InitDriverParam(uint16 DriverSN)
{
    uint32 m_UdMaxDisplay = 0;
    const DriverPara *p;
    p = &c_DriverPara1;
    boolean    b_InitState = TRUE;

    switch(DriverSN)
    {
    case 1:
        p = &c_DriverPara1;
        break;
    case 2:
        p = &c_DriverPara2;
        break;
    default:
        b_InitState = FALSE;
        break;
    }

    pDRVParam = p;

    if (TRUE == b_InitState)
    {
        /*电流环PI参数设置*/
        g_UdMax = 8000;//IQ14
        g_UdMin = -g_UdMax;//IQ14
        //g_UqMax = 16000;//IQ14 -----
        g_UqMax = 15000;//IQ14
        g_UqMin = -g_UqMax;//IQ14

        /*弱磁环PI参数设置/         */
        g_AngleMax = 0;//IQ14
        g_AngleMin = -4096;//IQ14 -45°


        /*速度环PI参数设置*/
        //无感参数
  //      g_AsrKp_Sensorless = 12;//IQ19 原28 20211213改为18
  //      g_AsrKi_Sensorless = 20;//IQ19 原52 20211213改为30

        // 限制输出的上下限
        // g_AsrOutMax = 16000;  //IQ13-----
        g_AsrOutMax = 6000;     //IQ13  15000  20210912 6000 36.6A
        g_AsrOutMin = -g_AsrOutMax;//IQ13

        // 高压传感器电压采样值与标幺值换算系数：该系数为IQ10，电压定标为IQ14
        g_k_HV_Smp2PU    = (uint16)(((uint32)3000 << 12) / p->OEM_RHVAdcVolt);    // IQ10
        // 低压传感器电压采样值与标幺值换算系数：该系数为IQ10，电压定标为IQ14
        g_k_LV_Smp2PU    = (uint16)(((uint32)3000 << 12) / p->OEM_RLVAdcVolt);    // IQ10

        g_k_RIbase_Smp2PU = (((uint32)pMTParam->MT_StatResist*I_BASE_I_BASE_3)/20000);//

        // m_UdMaxDisplay表示真实的UdMax=52.9V UdMax = We*Iq*Lq
        m_UdMaxDisplay = (uint32)((pMTParam->MT_RateSpd/1000) *
                ((uint32)pMTParam->MT_StatInductQ * (uint32)p->OEM_RateCurrent))/1000000;

        // 电流传感器电压采样值与标幺值换算系数：该系数为IQ10，电流定标为IQ13
        g_k_Curr_SmpToPU = (sint32)(((sint32)3000 << 11) / p->OEM_RCAdcVolt);  // IQ10

        // 将Udc转换位标幺值
        g_UdcMax = (p->OEM_RHVAdcVolt * (sint32)g_k_HV_Smp2PU) >> 10;

        // ωen=额定转速*极对数*2π/60
        g_Wen = (sint16)(((sint32)pMTParam->MT_RateSpd * pMTParam->MT_PolePairs * 3215 / 60) >> 9);

        /*根据电机参数、转速和电流计算前馈量*/
    //    // 电阻标幺 数据格式为IQ15 MT_StatResist * 10^-5 * 2^15 / (OEM_RateHighVolt / OEM_RateCurrent)
        m_StatResist_PU = (sint16)(((sint32)pMTParam->MT_StatResist << 15) /
                (pDRVParam->OEM_RateHighVolt * 100000 / pDRVParam->OEM_RateCurrent));

        // 电感标幺 数据格式为IQ14 MT_StatInductD * 10^-8 * 2^14 / (OEM_RateHighVolt / (ωen *OEM_RateCurrent))
        m_StatInductD_PU = (sint16)(((((sint64)pMTParam->MT_StatInductD * pDRVParam->OEM_RateCurrent
                           * g_Wen) / ((sint64)pDRVParam->OEM_RateHighVolt)) << 14) / (sint32)100000000);

        m_StatInductQ_PU = (sint16)(((((sint64)pMTParam->MT_StatInductQ * pDRVParam->OEM_RateCurrent
                           * g_Wen) / ((sint64)pDRVParam->OEM_RateHighVolt )) << 14) / (sint32)100000000);

        // 磁链标幺 数据格式为IQ14 MT_Posif *10^-2 * 2^14 /(OEM_RateHighVolt / ωen)
        m_Posif_PU = (sint16)(((((sint64)pMTParam->MT_Posif * g_Wen) /
                      ((sint64)pDRVParam->OEM_RateHighVolt)) << 14) / 100);

        //根据载波频率计算计算PWM计数器周期值，注意pDRVParam->OEM_CarrWareFreq应该与Initpwm函数设置同步变化
        g_PWMCtrPeriod = (sint16)(18750000/pDRVParam->OEM_CarrWareFreq);
    }

    return b_InitState;
}

