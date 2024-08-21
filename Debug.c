//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
// 文件名: Debug.c

// 文件版本: 1.0

// 文件描述: 本文包含不同功能模块的测试函数
//        RS422测试函数：RS422_TEST()
//        SVPWM测试函数：SVPWM_TEST()
//        坐标变化测试函数：IS_TEST()
//        VF测试函数          ：  VF_TEST()
//        IF测试函数          ：IF_TEST()

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.10.11--初始发布
//***************************************************************************
#include "Debug.h"
#include "GlobalVarible.h"
#include "Math_func.h"
#include "PWM.h"
#include "CalcCurrent.h"

// RS422_TEST
uint16 DEBUG_RS422_a,DEBUG_RS422_b;

// SVPWM_TEST
sint16 DEBUG_SVM_theta = 0;
sint16 DEBUG_SVM_sector = 0;
sint16 DEBUG_SVM_Freq = 200;
sint16 DEBUG_SVM_Amp = 16000;          // IQ14
sint16 DEBUG_SVM_sin;
sint16 DEBUG_SVM_cos;
sint32 DEBUG_SVM_alfa;
sint16 DEBUG_SVM_TestPin = 0;
sint16 DEBUG_SVM_PWMPeriod = 0;
sint16 DEBUG_SVM_SectorCount = 0;
sint16 DEBUG_SVM_TimerCount = 0;

//typedef struct SaveSvpwmType
//{
//    sint16 Sector;
//    uint16 CompValue1;
//    uint16 CompValue2;
//    uint16 CompValue3;
//} SaveSvpwm;
//
//SaveSvpwm SaveSvpwmArray[500]; //暂未使用变量


//Is TEST
sint16 DEBUG_IS_theta = 0;
sint16 DEBUG_IS_Ia = 0;
sint16 DEBUG_IS_Ib = 0;
sint16 DEBUG_IS_Ic = 0;
sint16 DEBUG_IS_Alpha = 0;
sint16 DEBUG_IS_Beta = 0;
sint16 DEBUG_IS_D = 0;
sint16 DEBUG_IS_Q = 0;
sint32 DEBUG_IS_sinA = 0;
sint32 DEBUG_IS_sinB = 0;
sint32 DEBUG_IS_sinC = 0;
sint16 DEBUG_IS_sinA_Old = 0;

// VF_TEST
sint16 DEBUG_VF_Ud = 0;
sint16 DEBUG_VF_Uq = 0;
sint16 DEBUG_VF_Angle_VF = 0;
sint16 DEBUG_VF_Angle_Step = 0;

// ADC_TEST
//uint16 DEBUG_ADC_Ia;
//uint16 DEBUG_ADC_Ic;
uint16 DEBUG_ADC_Iaoffset;
uint16 DEBUG_ADC_Icoffset;
uint16 DEBUG_ADC_SmpTim = 128;
sint16 DEBUG_ADC_IsOffset = 2000;
boolean DEBUG_ADC_AdcInitDiag;

// IF_TEST
//CURRENT_STRUCT CURRENT_IFTEST = CURRENT_CONST_DEFAULTS; //IF测试使用电流环结构体



/***********************************************************************
* 函数名:RS422
*
* 功能描述:RS422测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: RS422测试需要好相应的上位机版本，缺少发送数据函数
***********************************************************************/
#ifdef DEBUG_RS422_TEST
void RS422(void)
{
   DisablePWM();

   uint16 i;

   for(i=0; i<100; i++)
   {
       DEBUG_RS422_a=(uint16)(_IQ14sinPU(IQ14(0.01)*i)+IQ14(1));
       DEBUG_RS422_b=(uint16)(_IQ14cosPU(IQ14(0.01)*i)+IQ14(1));

       DELAY_US(10);
   }
}
#endif  // SCI_422
/********************************************************/


/***********************************************************************
* 函数名:SVPWM_TEST
*
* 功能描述:SVPWM测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 对SVPWM进行功能测试，尚未实现死区补偿和窄脉冲处理功能
***********************************************************************/
#ifdef DEBUG_SVPWM_TEST
void SVPWM_TEST(void)
{

    DEBUG_SVM_theta += DEBUG_SVM_Freq;
    DEBUG_SVM_sin = Sin(DEBUG_SVM_theta);
    DEBUG_SVM_cos = Cos(DEBUG_SVM_theta);
    DEBUG_SVM_alfa = DEBUG_SVM_Amp * DEBUG_SVM_sin;

    SVPWM.Ualpha = (sint16)(((sint32)DEBUG_SVM_Amp * DEBUG_SVM_cos) >> 14);    //给定最大幅值是2＾14,乘之后需要右移15位，简化后位sin直接右移1位
    SVPWM.Ubeta  = (sint16)(((sint32)DEBUG_SVM_Amp * DEBUG_SVM_sin) >> 14);
    SVPWM.PriodValue = 1875;

    CalcSVPWM(&SVPWM);

    DEBUG_SVM_sector = SVPWM.Sector;
    if((DEBUG_SVM_sector == 3) && (SVPWM.Ualpha < 0))
    {
        SetTestPin();
    }
    else
    {
        ResetTestPin();
    }

    //if (DEBUG_SVM_TimerCount > 500)
    //{
        /*if (DEBUG_SVM_SectorCount < 500)
        {
            SaveSvpwmArray[SectorCount].Sector = sector;
            SaveSvpwmArray[SectorCount].CompValue1 = SVPWM.CompValue1;
            SaveSvpwmArray[SectorCount].CompValue2 = SVPWM.CompValue2;
            SaveSvpwmArray[SectorCount].CompValue3 = SVPWM.CompValue3;
            DEBUG_SVM_SectorCount++;
        }
        else
        {
            DEBUG_SVM_SectorCount = 0;
        }*/
    //}

    EvaRegs.CMPR1 = SVPWM.CompValue1;
    EvaRegs.CMPR2 = SVPWM.CompValue2;
    EvaRegs.CMPR3 = SVPWM.CompValue3;
}

// 利用GPIOB0进行判断扇区位置
void SetTestPin(void)
{
    GpioDataRegs.GPBSET.bit.GPIOB0 = 1;
}

void ResetTestPin(void)
{
    GpioDataRegs.GPBCLEAR.bit.GPIOB0 = 1;
}
#endif  //SVPWM_TEST
/********************************************************/


/***********************************************************************
* 函数名:IS_TEST
*
* 功能描述:坐标变换测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 对clark、park及其逆变换进行功能测试
***********************************************************************/
#ifdef DEBUG_IS_TEST
void IS_TEST(void)
{
/**********验证CLARK*************/
//       theta += Freq;
    DEBUG_IS_sinA = Sin(DEBUG_IS_theta);
    DEBUG_IS_sinB = Sin(DEBUG_IS_theta + 21844);
    DEBUG_IS_sinC = Sin(DEBUG_IS_theta - 21844);

//    Ia = (sint16) (((sint32) Amp * sinA) >> 15); //Ia为IQ13，sin为IQ14，Amp为IQ14
//    Ib = (sint16) (((sint32) Amp * sinB) >> 15);
//    Ic = (sint16) (((sint32) Amp * sinC) >> 15);

    Is.A = DEBUG_IS_Ia;
    Is.B = DEBUG_IS_Ib;
    Is.C = DEBUG_IS_Ic;
    Calc_Clark(&Is);

/**********验证PARK*************/
    DEBUG_IS_Alpha = Is.Alpha;
    DEBUG_IS_Beta = Is.Beta;
    Is.Theta = DEBUG_IS_theta;
    Calc_Park(&Is);
    DEBUG_IS_D = Is.D;
    DEBUG_IS_Q = Is.D;

/**********验证PARK*************/
    Is.D = DEBUG_IS_D;
    Is.Q = DEBUG_IS_Q;
    Is.Theta = DEBUG_IS_theta;
    Calc_IPark(&Is);
    DEBUG_IS_Alpha = Is.Alpha;
    DEBUG_IS_Beta = Is.Beta;


}
#endif  // IS_TEST
/********************************************************/


/***********************************************************************
* 函数名:VF_TEST
*
* 功能描述:VF测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 对开环VF进行性能测试，角度给自给定，验证硬件平台是否正常
***********************************************************************/
#ifdef DEBUG_VF_TEST
void VF_TEST(void)
{
    DEBUG_VF_Angle_VF = (sint16)(DEBUG_VF_Angle_VF + DEBUG_VF_Angle_Step);

    Is.D = DEBUG_VF_Ud;
    Is.Q = DEBUG_VF_Uq;
    Is.Theta = DEBUG_VF_Angle_VF;
    Calc_IPark(&Is);

    SVPWM.Ualpha = Is.Alpha;
    SVPWM.Ubeta = Is.Beta;
    SVPWM.PriodValue = 1875;
    CalcSVPWM(&SVPWM);

    EvaRegs.CMPR1 = SVPWM.CompValue1;
    EvaRegs.CMPR2 = SVPWM.CompValue2;
    EvaRegs.CMPR3 = SVPWM.CompValue3;
}
#endif  // VF_TEST
/********************************************************/


/***********************************************************************
* 函数名:ADCOFFSET_TEST
*
* 功能描述:电流采样及其零漂值处理测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 对ADC电流采样进行验证，观测采样电流是否与实际值相对应，采样值是否稳定
*        对电流采样零漂处理验证，是否可实现零漂处理
*        需要注意对应的驱动器硬件平台
*        测试函数存在不规范化编写，仅用于测试使用
***********************************************************************/
#ifdef DEBUG_ADC_TEST
void ADCOFFSET_TEST(void)
{
    GetADC_IsSampVal(&AdcSampVal);
//    DEBUG_ADC_Ia = AdcSampVal.IaRead;
//    DEBUG_ADC_Ic = AdcSampVal.IcRead;  没有使用到Ia和Ic 暂时不编译

    DEBUG_ADC_AdcInitDiag = CalcADC_IsInitVal(&AdcSampVal,
                            DEBUG_ADC_SmpTim, DEBUG_ADC_IsOffset); //电流零点检测

//    AdcSampVal.IaMeas = (sint16)((sint32)(AdcSampVal.IaRead
//                          - AdcSampVal.IaMeasOffset)*16213>>10));
    //计算：( 1/(0.10416*9.1/15*4096/3)/6A )*(ADC - ADC_Offset)
    AdcSampVal.IaMeas = (sint16)_IQ17mpy((sint32)(AdcSampVal.IaRead
                        - AdcSampVal.IaMeasOffset), IQ30(0.001925352144)); //已经标幺
    AdcSampVal.IcMeas = (sint16)_IQ17mpy((sint32)(AdcSampVal.IcRead
                        - AdcSampVal.IcMeasOffset), IQ30(0.001925352144));
    AdcSampVal.IbMeas = -AdcSampVal.IcMeas -AdcSampVal.IaMeas;

}
#endif  //ADCOFFSET_TEST
/********************************************************/


/***********************************************************************
* 函数名:IF_TEST
*
* 功能描述:IF测试函数
*
* 输入参数: 无
*
* 返回值:  无
*
* 函数说明: 对电流开环代码进行功能测试
*        存在代码编写不规范问题，该函数只用于测试使用
***********************************************************************/
#ifdef DEBUG_IF_TEST
void IF_TEST(void)
{
    //IF电流环限幅初始化
    CURRENT_IFTEST.ACR_IdOutMax = 3000;        // d轴电流环输出最大值为 0.1*We*iq*Lq
    CURRENT_IFTEST.ACR_IdOutMin = -3000;       // d轴电流环输出最小值
    CURRENT_IFTEST.ACR_IqOutMax = 3000;        // q轴电流环输出最大值
    CURRENT_IFTEST.ACR_IqOutMin = -3000;       // q轴电流环输出最小值
    CURRENT_IFTEST.ACR_IdIntgMax = 100000000;  // d轴电流环误差积分限幅输出最大值
    CURRENT_IFTEST.ACR_IdIntgMin = -100000000; // d轴电流环误差积分限幅输出最小值
    CURRENT_IFTEST.ACR_IqIntgMax = 10000;      //q轴电流环误差积分限幅输出最大值
    CURRENT_IFTEST.ACR_IqIntgMin = -10000;     //q轴电流环误差积分限幅输出最小值

    GetADC_IsSampVal(&AdcSampVal);     //ADC读取电流值
    CalcADC_IsInitVal(&AdcSampVal, DEBUG_ADC_SmpTim, DEBUG_ADC_IsOffset);   //电流零点检测

    //计算：( 1/(0.10416*9.1/15*4096/3) )*(ADC - ADC_Offset)
    AdcSampVal.IaMeas = (sint16)_IQ17mpy((sint32)(AdcSampVal.IaRead
                        - AdcSampVal.IaMeasOffset), IQ30(0.011552112864));//未标幺
    AdcSampVal.IcMeas = (sint16)_IQ17mpy((sint32)(AdcSampVal.IcRead
                        - AdcSampVal.IcMeasOffset), IQ30(0.011552112864));
    AdcSampVal.IbMeas = -AdcSampVal.IcMeas -AdcSampVal.IaMeas;  //计算Ib电流

    Is.A = AdcSampVal.IaMeas;  //坐标变换函数接口赋值
    Is.B = AdcSampVal.IbMeas;
    Is.C = AdcSampVal.IcMeas;


//    theta += Freq;   // 坐标变换测试使用 给定正弦Ia，Ib
//    Is.Ia = Sin(theta);
//    Is.Ib = Sin(theta-21845);
//    Is.Ic = -Is.Ib - Is.Ia;

    DEBUG_VF_Angle_VF =(sint16)(DEBUG_VF_Angle_VF + DEBUG_VF_Angle_Step); //IF开环给定角度
    Is.Theta = DEBUG_VF_Angle_VF;

    Calc_Clark(&Is);   //Clark变换

    Calc_Park(&Is);    //Park变换


    CURRENT_IFTEST.Id = Is.D; //电流环PI函数接口赋值
    CURRENT_IFTEST.Iq = Is.Q;



    CalcACR_PI(&CURRENT_IFTEST); //计算PID



    Is.D = CURRENT_IFTEST.ACR_IdPidOut; //IPark函数接口赋值
    Is.Q = CURRENT_IFTEST.ACR_IqPidOut;

    Calc_IPark(&Is);  //IPark变换

    SVPWM.Ualpha = Is.Alpha;
    SVPWM.Ubeta = Is.Beta;
    SVPWM.PriodValue = 1875;
    CalcSVPWM(&SVPWM);

    DEBUG_SVM_sector = SVPWM.Sector;
    EvaRegs.CMPR1 = SVPWM.CompValue1;
    EvaRegs.CMPR2 = SVPWM.CompValue2;
    EvaRegs.CMPR3 = SVPWM.CompValue3;

}
#endif  //IF_TEST
/********************************************************/

