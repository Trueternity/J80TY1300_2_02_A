//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: CalcCurrent.c

// 文件版本: 1.2

// 文件描述: 电流零点采样计算函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--ZGY-2020.09.15--初始发布
// 1.1--ZXF-2020.09.25--修改变量为静态变量，解决ADC值无法累加问题；
//                      新增SMPTIM 修改采样次数固定问题；
//                      通过变量i的值判断，解决ADC初始化后依然累加问题。
// 1.2--XDX-2020.10.10--更新函数注释
// 2.3------2020.10.26--更新CalcADC_IsInitVal函数，增加零点故障检测功能
//***************************************************************************
#include <CalcCurrent.h>
extern uint16 SamZeroFin;

/***********************************************************************
* 函 数 名: CalcADC_IsInitVal()
*
* 功能描述: 完成Ia、Ic初始值采样
*
* 输入参数1: ADCSAMPLE_STRUCT *p    ADC采样相关结构体变量地址
*
* 返回值:    boolean
*
* 函数说明:  采样SMPTIM次后求平均值得到电流偏置值
***********************************************************************/
boolean CalcADC_IsInitVal(ADCSAMPLE_STRUCT *p)
{
    boolean IsAdcValDiag = TRUE;
    static sint32 m_IaInitVal = 0;
    static sint32 m_IcInitVal = 0;
    static sint32 m_IdcInitVal = 0;
    static sint16 i = 1;
    static sint16 Udc_Max = 0;
    static sint16 Udc_Min = 450;

    sint16 m_IaADCDev;
    sint16 m_IcADCDev;
    sint16 m_IdcADCDev;
    boolean m_IaState;
    boolean m_IcState;
    boolean m_IdcState;

    m_IaADCDev = p->IaRead - ISOFFSET;
    m_IcADCDev = p->IcRead - ISOFFSET;
    m_IdcADCDev = p->ImRead - ISOFFSET;

    m_IaADCDev = (m_IaADCDev < 0) ? -m_IaADCDev : m_IaADCDev;
    m_IcADCDev = (m_IcADCDev < 0) ? -m_IcADCDev : m_IcADCDev;
    m_IdcADCDev = (m_IdcADCDev < 0) ? -m_IdcADCDev : m_IdcADCDev;

    // 偏离电流零点（ADC1.5V）±0.5V 零点故障检测
    m_IaState = (m_IaADCDev < 681) ? TRUE : FALSE;    // 681/4096*3 = 0.5V
    m_IcState = (m_IcADCDev < 681) ? TRUE : FALSE;
    m_IdcState = (m_IdcADCDev < 681) ? TRUE : FALSE;

    if(m_IaState && m_IcState && m_IdcState)
    {
        IsAdcValDiag = TRUE;   // 零点检测无故障
    }
    else
    {
        IsAdcValDiag = FALSE; // 零点检测存在故障
    }


    if(IsAdcValDiag)  // 每次都是true
    {
        if( i <= SMPTIM)
        {
            m_IaInitVal += (sint32)p->IaRead;
            m_IcInitVal += (sint32)p->IcRead;
            m_IdcInitVal += (sint32)p->ImRead;
            i++;
            /////选取标定滤波后的最大母线电压
            if(Udc_up > Udc_Max)
            {
                Udc_Max = Udc_up;
            }
            /////选取标定滤波后的最小母线电压
            if(Udc_up < Udc_Min)
            {
                Udc_Min = Udc_up;
            }

        }

        if(i >= (SMPTIM+1))
        {
            i = SMPTIM + 2;

            p->IaMeasOffset = (sint16)(m_IaInitVal / SMPTIM);
            p->IcMeasOffset = (sint16)(m_IcInitVal / SMPTIM);
            p->ImMeasOffset = (sint16)(m_IdcInitVal / SMPTIM);

//            p->IaMeasOffset = 2048;
//            p->IcMeasOffset = 2048;
            if((Udc_Max - Udc_Min)<=20)
            {
                GlobleFlag.b_InitADCSampValEn = FALSE;    //清除零点采样标志位
                GlobleFlag.b_PWMDisEn = 1;                //关闭PWM标志位
                SamZeroFin = 1;

                SelfCheckDelay = 0;

            }
            else
            {
                SelfCheckDelay = 10000;
                SelfCheck_Step = 0;
            }
            m_IaInitVal = 0;                          // 零点计算值清零，防止下次计算多累加一次
            m_IcInitVal = 0;                          // 零点计算值清零，防止下次计算多累加一次
            m_IdcInitVal = 0;                          // 零点计算值清零，防止下次计算多累加一次
            i = 1;                                    // 清除采样次数计数器，方便下次计算零点
            Udc_Max = 0;
            Udc_Min = 450;
        }
    }
    else
    {
        SelfCheckDelay = 14700;
        m_IaInitVal = 0;
        m_IcInitVal = 0;
        m_IdcInitVal = 0;
        i = 1;
        Udc_Max = 0;
        Udc_Min = 450;
        SelfCheck_Step = 0;
    }

    return IsAdcValDiag;
}

