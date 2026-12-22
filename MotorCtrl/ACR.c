//**********************************************************************
//*                       基本信息
//* 重庆大学电气工程学院 版权所有（C）All rights reserved.
//*
//* 文件名称: ACR.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 当前版本: V0.6
//* 摘    要: DSP2812 电流环PI计算(id和iq)
//**********************************************************************

//**********************************************************************
//----------------------------------版本记录-----------------------------
//* V0.1--2020.09.11--创建文件
//* V0.2--2020.09.30--增加InitACR_Param,初始化ACR的PI参数
//*                   增加StartACR，完成电流环计算
//* V0.3--2020.10.14--将Id和Iq分开，使用一个PI函数即重写电流环PI函数
//*                   修改Ki为IQ13格式,增加注释
//*                   增加电流环参数的赋值函数 ClearACR_PI
//* V0.4--2020.11.03--增加初始角度定位函数
//* V0.5--2020.11.05--增加无传感器函数
//* V0.6--2020.12.11--更新速度斜坡函数，更新滑模和PLL计算顺序
//**********************************************************************
//**********************************************************************
//*                        注释
//*
//**********************************************************************
#include "GlobalVarible.h"
#include "GPIO.h"
#include "ACR.h"
#include "CalcTemperature.h"  // 对角度进行速度插值补偿
#include "Math_func.h"

sint16 flag,a,b,c;
SvpwmStr  SVPWM;  //SVPWM使用的结构体

extern uint16 g_k_HV_Smp2PU;    //高压采样转化为标幺的系数
extern uint16 g_k_Curr_SmpToPU; //电流采样转化为标幺的系数

extern sint16 g_UqMax;  //q轴输出电压最大值（IQ14）
extern sint16 g_UqMin;  //q轴输出电压最小值（IQ14）
extern sint16 g_UdMax;  //d轴输出电压最大值（IQ14）
extern sint16 g_UdMin;  //d轴输出电压最小值（IQ14）
extern sint16 g_AngleMax;  //电流环误差积分上限值（IQ13）
extern sint16 g_AngleMin;  //电流环误差积分下限值（IQ13）

//extern sint32 g_AcrIntgMax;  //电流环误差积分上限值（IQ13）
//extern sint32 g_AcrIntgMin;  //电流环误差积分下限值（IQ13）
extern sint16 g_Wen;

sint16 g_Ud = 0;
sint16 g_Uq = 0;

extern sint16 m_We_PU          ;//速度标幺值
extern sint16 m_StatResist_PU  ;//电阻标幺值
extern sint16 m_StatInductD_PU ;//D轴电感标幺值
extern sint16 m_StatInductQ_PU ;//Q轴电感标幺值
extern sint16 m_Posif_PU       ;//转子磁链标幺值
extern sint16 m_UdFeed         ;//D轴前馈量
extern sint16 m_UqFeed         ;//Q轴前馈量

extern STATEMACHINE_TEST StateTest;
extern sint16 Vdc_Over_Sqrt_Three;
extern sint16 Vdc_Over_Sqrt_ThreeLim;

extern uint16 LowVolFlag;
//sint32 k_Q14 = 16384;
#if DEBUG_EN
extern uint16 RevArray[RECORDLENTH];
extern uint16 RevArray2[RECORDLENTH];
extern uint16 RevArray3[RECORDLENTH];
extern uint16 RevArray4[RECORDLENTH];
extern uint16 RevArray5[RECORDLENTH];
extern uint16 RevArray6[RECORDLENTH];
extern uint16 ReadWriteFlag;
#endif
//extern uint16 SmoVS_temp;
//static uint16 RecordCnt = 0;
//static uint16 RecordNum = 0;

#pragma CODE_SECTION(StartSensorless, "ramfuncs");
#pragma CODE_SECTION(CalcACR_PI, "ramfuncs");
#pragma CODE_SECTION(CalcWD_PI, "ramfuncs");

/***********************************************************************
* 函 数 名   : Calc_ACR_PI()
*
* 功能描述 : 电流环PI计算
*
* 输入参数1: ACR_PI_STRUCT *p     电流环结构体变量地址
*
* 返回        ：   无
*
* 函数说明 ：注意PI中IQ格式，Kp为IQ10，Ki为IQ10，输入参数为IQ13，输出为IQ14；
*          注意输入参数为Sint16，输出为Sint16，中间计算变量为Sint32；
*          公式：比例项
*                        Up = Err*Kp； Up限幅为 (Outmin,Outmax);
*               积分项
*                        误差累加 IntgErr = IntgErr +Err;
*                        IntgErr积分限幅 (IntgErrMin,IntgErrMax);
*                        积分项 Ui = IntgErr*Ki;
*               计算结果    U1 = Up + Ui;
*                        U1限幅 Uout (Outmin,Outmax);
***********************************************************************/
void CalcACR_PI(ACR_PI_STRUCT *p)
{
//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    // 计算误差=参考-反馈(IQ13)
    p->ACR_Err = p->I_Ref - p->I_Fdb;

  //  if(p->ACR_Err>=800)
 //   {
  //      p->ACR_Err = 800;
 //   }
 //   else if(p->ACR_Err<=-800)
 //   {
 //       p->ACR_Err = -800;
//    }
//    else
//    {}

    //误差积分（IQ13）= 误差累加    20240425魏旭来增加
    if(1 == p->ACR_Satu_Flg)
    {
        p->ACR_IntgErr = p->ACR_IntgErr + p->ACR_Err;
    }

    // 误差积分限幅(Intgmin,Intgmax) (IQ13)
    if (p->ACR_IntgErr > p->ACR_IntgMax)
        {
           p->ACR_IntgErr = p->ACR_IntgMax;
        }
    else if(p->ACR_IntgErr < p->ACR_IntgMin)
        {
            p->ACR_IntgErr = p->ACR_IntgMin;
        }

    //计算d轴积分项Ui IQ(IQ14) = IntgErr(IQ13) * Ki(IQ5) >> 4 *Ts
    //                        = IntgErr(IQ13) * Ki(IQ5) >> 4 >> 13
    p->ACR_Ui = (sint32)(( (sint64)p->ACR_Ki * (sint64)p->ACR_IntgErr ) >> 17);


//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    //计算比例项Up  Up(IQ14) = Err(IQ13) * Kp(IQ5) >> 4;
    p->ACR_Up = ( ((sint32)p->ACR_Err) * ((sint32)p->ACR_Kp) ) >> 4;

    // 比例项限幅为(Outmax,Outmin) (IQ14)
    if (p->ACR_Up >= p->ACR_OutMax)
        {
         p->ACR_Up = p->ACR_OutMax;
         p->ACR_IntgErr = 0;
        }
    if (p->ACR_Up <= p->ACR_OutMin)
        {
        p->ACR_Up = p->ACR_OutMin;
        p->ACR_IntgErr = 0;
        }

//---------------------------------------------------------------------
//------PID计算输出------------------------------------------------
//---------------------------------------------------------------------
    //输出（IQ14） = 积分项（IQ14）+ 比例项（IQ14）
    p->ACR_U1 = (p->ACR_Ui + p->ACR_Up);

    //输出限幅为(Outmax,Outmin) (IQ14)
    if(p->ACR_U1 >= p->ACR_OutMax)
    {
        p->ACR_PidOut = (sint16)p->ACR_OutMax;
    }
    else if(p->ACR_U1 <= p->ACR_OutMin)
    {
        p->ACR_PidOut =(sint16)p->ACR_OutMin;
    }
    else
    {
        p->ACR_PidOut = (sint16)p->ACR_U1;
    }
}

void CalcWD_PI(WD_PI_STRUCT *p)
{
//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    // 计算误差=参考-反馈(IQ13)
    p->WD_Err = p->WD_Ref - p->WD_Fdb;

  //  if(p->ACR_Err>=800)
 //   {
  //      p->ACR_Err = 800;
 //   }
 //   else if(p->ACR_Err<=-800)
 //   {
 //       p->ACR_Err = -800;
//    }
//    else
//    {}

    //误差积分（IQ13）= 误差累加    20240425魏旭来增加
    if(1 == p->WD_Satu_Flg)
    {
        p->WD_IntgErr = p->WD_IntgErr + p->WD_Err;
    }

    // 误差积分限幅(Intgmin,Intgmax) (IQ13)
    if (p->WD_IntgErr > p->WD_IntgMax)
        {
           p->WD_IntgErr = p->WD_IntgMax;
        }
    else if(p->WD_IntgErr < p->WD_IntgMin)
        {
            p->WD_IntgErr = p->WD_IntgMin;
        }

    //计算d轴积分项Ui IQ(IQ14) = IntgErr(IQ13) * Ki(IQ5) >> 4 *Ts
    //                        = IntgErr(IQ13) * Ki(IQ5) >> 4 >> 13
    p->WD_Ui = (sint32)(( (sint64)p->WD_Ki * (sint64)p->WD_IntgErr ) >> 17);


//---------------------------------------------------------------------
//------PID计算积分项输出------------------------------------------------
//---------------------------------------------------------------------
    //计算比例项Up  Up(IQ14) = Err(IQ13) * Kp(IQ5) >> 4;
    p->WD_Up = ( ((sint32)p->WD_Err) * ((sint32)p->WD_Kp) ) >> 4;

    // 比例项限幅为(Outmax,Outmin) (IQ14)
    if (p->WD_Up >= p->WD_OutMax)
        {
         p->WD_Up = p->WD_OutMax;
         p->WD_IntgErr = 0;
        }
    if (p->WD_Up <= p->WD_OutMin)
        {
        p->WD_Up = p->WD_OutMin;
        p->WD_IntgErr = 0;
        }

//---------------------------------------------------------------------
//------PID计算输出------------------------------------------------
//---------------------------------------------------------------------
    //输出（IQ14） = 积分项（IQ14）+ 比例项（IQ14）
    p->WD_U1 = (p->WD_Ui + p->WD_Up);

    //输出限幅为(Outmax,Outmin) (IQ14)
    if(p->WD_U1 >= p->WD_OutMax)
    {
        p->WD_PidOut = (sint16)p->WD_OutMax;
    }
    else if(p->WD_U1 <= p->WD_OutMin)
    {
        p->WD_PidOut =(sint16)p->WD_OutMin;
    }
    else
    {
        p->WD_PidOut = (sint16)p->WD_U1;
    }
}


/***********************************************************************
* 函数名:InitACR_Param_D
*
* 功能描述:完成电流环D轴参数的初始化
*
* 输入参数1: ACR_PI_STRUCT *p      电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: IdOutMax = 10% * UdMax
*        IqOutmax = UqMax
*        UdMax    = We*Iq*Lq
*        UqMax    = Udc/sqrt(3)
***********************************************************************/
void InitACR_Param_D(ACR_PI_STRUCT *p)
{
    switch(LEVEL)
    {
    case SENSORFOC:
        // 有传感器参数
        p->ACR_Kp = g_AcrKp;  //给定Kp
        p->ACR_Ki = g_AcrKi;  //给定Ki
        break;
    case SENSORLESSFOC:
        // 无传感器参数
        p->ACR_Kp = g_AcrKp;  //给定Kp
        p->ACR_Ki = g_AcrKi;  //给定Ki
        break;
    case IF:
        // 无传感器参数
        p->ACR_Kp = g_AcrKp;  //给定Kp
        p->ACR_Ki = g_AcrKi;  //给定Ki
        break;
    default:
        p->ACR_Kp = 0;
        p->ACR_Ki = 0;
        break;
    }

    // 限制PI输出最大值
    p->ACR_OutMax = g_UdMax;
    p->ACR_OutMin = g_UdMin;
    p->ACR_Satu_Flg = 1;

    //根据输出限幅设置积分限幅
    if(0 < p->ACR_Ki)
    {
        p->ACR_IntgMax = (p->ACR_OutMax << 17) / p->ACR_Ki;
    }
    else
    {
        p->ACR_IntgMax = 0;
    }
    p->ACR_IntgMin = -p->ACR_IntgMax;

}

/***********************************************************************
* 函数名:InitACR_Param_Q
*
* 功能描述:完成电流环Q轴参数的初始化
*
* 输入参数1: ACR_PI_STRUCT *p      电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: IdOutMax = 10% * UdMax
*        IqOutmax = UqMax
*        UdMax    = We*Iq*Lq
*        UqMax    = Udc/sqrt(3)
***********************************************************************/
void InitACR_Param_Q(ACR_PI_STRUCT *p)
{

    p->ACR_Kp = g_AcrKp;  //给定Kp
    p->ACR_Ki = g_AcrKi;  //给定Ki
    // 限制PI输出最大值
    p->ACR_OutMax = g_UqMax;
    p->ACR_OutMin = g_UqMin;

    //根据输出限幅设置积分限幅
    if(0 < p->ACR_Ki)
    {
        p->ACR_IntgMax = (p->ACR_OutMax << 17) / p->ACR_Ki;
//        p->ACR_IntgMax = ((p->ACR_OutMax << 17) / p->ACR_Ki) << 1 ; //因3.2kw 电机到3kw转速降到 9200怀疑积分限幅了。
    }
    else
    {
        p->ACR_IntgMax = 0;
    }
    p->ACR_IntgMin = -p->ACR_IntgMax;

}

void InitWD_Param(WD_PI_STRUCT *p)
{

    p->WD_Kp = g_WDKp;  //给定Kp
    p->WD_Ki = g_WDKi;  //给定Ki
    // 限制PI输出最大值
    p->WD_OutMax = g_AngleMax;
    p->WD_OutMin = g_AngleMin;

    //根据输出限幅设置积分限幅
    if(0 < p->WD_Ki)
    {
        p->WD_IntgMax = (p->WD_OutMax << 17) / p->WD_Ki;
//        p->ACR_IntgMax = ((p->ACR_OutMax << 17) / p->ACR_Ki) << 1 ; //因3.2kw 电机到3kw转速降到 9200怀疑积分限幅了。
    }
    else
    {
        p->WD_IntgMax = 0;
    }
    p->WD_IntgMin = -p->WD_IntgMax;

}

/***********************************************************************
* 函数名:ClearACR_Param
*
* 功能描述:完成电流环参数的赋值
*
* 输入参数1: CURRENT_STRUCT *p     电流环结构体变量地址
*
* 返回值: 无
*
* 函数说明: 在开始电流环之前对参数的清零（重复启动时需要）
*          对PI参数赋值
***********************************************************************/
void ClearACR_Param(ACR_PI_STRUCT *p)
{

    // 计算误差清零
    p->ACR_Err = 0;
    // 误差累积清零
    p->ACR_IntgErr = 0;

}

void ClearWD_Param(WD_PI_STRUCT *p)
{

    // 计算误差清零
    p->WD_Err = 0;
    // 误差累积清零
    p->WD_IntgErr = 0;

}

/***********************************************************************
* 函数名:StartVF
*
* 功能描述:启动VF控制计算
*
* 输入参数1: 无
*
* 返回值: 无
*
* 函数说明: 待检测函数功能
*        待检测函数耗时
***********************************************************************/
void StartVF(void)
{
    AdcSampVal.IaMeas = (sint16)((((sint32)(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)) * g_k_Curr_SmpToPU) >> 10);  //已标幺，,LYF,ZXY,XDX
    AdcSampVal.IcMeas = (sint16)((((sint32)(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset)) * g_k_Curr_SmpToPU) >> 10);  //已标幺,LYF,ZXY,XDX
    AdcSampVal.IbMeas = - AdcSampVal.IcMeas - AdcSampVal.IaMeas;

    Angle_VF = (sint16)(Angle_VF + Angle_Step);

    Us.D = g_Ud;
    Us.Q = g_Uq;
    Us.Theta = Angle_VF;

    Calc_IPark(&Us);

    SVPWM.Ualpha = Us.Alpha;
    SVPWM.Ubeta = Us.Beta;
    SVPWM.PriodValue = g_PWMCtrPeriod;
    CalcSVPWM(&SVPWM);

    UpdatePWM_Duty(SVPWM.CompValue1 , SVPWM.CompValue2 , SVPWM.CompValue3);
}

/***********************************************************************
* 函数名:StartSensorless
*
* 功能描述:启动无传感器控制计算
*
* 输入参数1: ADCSAMPLE_STRUCT *p     电流采样结构体变量地址
*
* 返回值: 无
*
* 函数说明: 待检测函数功能
*        待检测函数耗时
***********************************************************************/
void StartSensorless(void)
{
    static sint16 s_SwitchDelay = 0;
    static sint16 s_SwitchCaseCnt = 0;
    static uint16 m_sector = 0;
//    static boolean LocationFinish = 0;
    static uint16 m_sector_cnt = 0;
    static sint16 FW_angle_rad = 0;
    static uint16 OpenCloseTimerout = 0;
    sint32 In1_2= 0, In2_2= 0;
    sint16 Id_Ref_Temp = 0;

    g_ACRCNT ++;    // 电流环计算次数

    AdcSampVal.IaMeas = (sint16)((((sint32)(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)) * g_k_Curr_SmpToPU) >> 10);  //已标幺，,LYF,ZXY,XDX 电流基值50A 标幺成Q13格式
    AdcSampVal.IcMeas = (sint16)((((sint32)(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset)) * g_k_Curr_SmpToPU) >> 10);  //已标幺,LYF,ZXY,XDX
    AdcSampVal.IbMeas = 0 - AdcSampVal.IcMeas - AdcSampVal.IaMeas;                                                     //计算Ib电流

    Is.A = AdcSampVal.IaMeas;    //将实际电流标幺值给到坐标变换结构体变量
    Is.B = AdcSampVal.IbMeas;
    Is.C = AdcSampVal.IcMeas;

    //增加电流上传，100us周期上传；
    iau0 = (sint16)(((sint32)(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)*155)>>10); //LSB = 0.2 40mV/A
    if(iau0>ia_up)
    {
        ia_up = ia_up + ((iau0-ia_up+1)>>1);
    }


    ibu0 = 0-(AdcSampVal.IaRead - AdcSampVal.IaMeasOffset)-(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset);
    ibu0 = (sint16)(((sint32)(ibu0)*155)>>10); //LSB = 0.2 40mV/A
    if(ibu0>ib_up)
    {
        ib_up = ib_up + ((ibu0-ib_up+1)>>1);
    }

    icu0 = (sint16)(((sint32)(AdcSampVal.IcRead - AdcSampVal.IcMeasOffset)*155)>>10); //LSB = 0.2 40mV/A
    if(icu0>ic_up)
    {
        ic_up = ic_up + ((icu0-ic_up+1)>>1);
    }


    Calc_Clark(&Is);   //Clark变换

    //滑模计算程序
    SMO.SmoIalpha = Is.Alpha;    //将alpha和beta轴电流给到滑模结构体变量
    SMO.SmoIbeta = Is.Beta;
    SMO.SmoUalpha = Us.Alpha;    //将alpha和beta轴电压给到滑模结构体变量
    SMO.SmoUbeta = Us.Beta;
    SmoCalc(&SMO);
    //锁相环计算角度测试程序
    PLL.SmoEUalpha = SMO.SmoEUalpha;    //将滑模输出的alpha和beta轴观测电压给到锁相环结构体变量
    PLL.SmoEUbeta = SMO.SmoEUbeta;
    //PLL计算角度
    PllCalc(&PLL);
    //电角度补偿，为使用IQ14格式的atan2PU库函数，需要将两个输出参数转换为Q14格式，由于fc为频率，乘以2pi转换为角频率，
    //计算结果为Q14角度标幺值：（±16384对应±2pi）即（±8192对应±pi），左移两位将其转换为（±32768对应±pi）
    AngleAdd_test = (sint16)(_IQ14atan2PU(((sint32)PLL.PllESpeed << 14), (((sint32)SMO.SmoVol_fc * 3217) << 5)) << 2);

    PLL.PllEThetaOut = PLL.PllTheta + AngleAdd_test + g_AngleDiff;
//    PLL.PllEThetaOut = PLL.PllTheta + AngleAdd_test;
    //滑模计算结束

    //若未切换到闭环，使用角度自增，切换后使用观测器角度
    if(IFtoSMO_Switch == 0)
    {
        //IF开环给定角度
        Angle_VF = Angle_VF + Angle_Step;    //角度自增
        Is.Theta = Angle_VF;  //将位置信息给到坐标变换结构体
        Us.Theta = Angle_VF;  //将位置信息给到坐标变换结构体
    }
    else
    {
        //观测器给定角度
        Is.Theta = PLL.PllEThetaOut;    //将观测角度给到坐标变换结构体
        Angle_VF = PLL.PllEThetaOut;    //Angle_VF仍然跟随变化
    }

    AngleDelta = (sint32)((sint32)((sint32)PLL.PllEThetaOut+32768) - (sint32)((sint32)Angle_VF+32768));

    Calc_Park(&Is);    //Park变换

    AcrPI_D.I_Fdb = Is.D;    //电流值给到ACR结构体变量
    AcrPI_Q.I_Fdb = Is.Q;
////*******************2024年8月29日加入DQ轴电压限幅**********************/////////////
    // 限制D轴电压PI输出最大值不超过母线电压标幺值的1/根号3
    AcrPI_D.ACR_OutMax = Vdc_Over_Sqrt_Three;
    AcrPI_D.ACR_OutMin = -Vdc_Over_Sqrt_Three;
    //根据输出限幅设置积分限幅
    if(0 <AcrPI_D.ACR_Ki)
    {
        AcrPI_D.ACR_IntgMax = (AcrPI_D.ACR_OutMax << 17) / AcrPI_D.ACR_Ki;
    }
    else
    {
        AcrPI_D.ACR_IntgMax = 0;
    }
    AcrPI_D.ACR_IntgMin = -AcrPI_D.ACR_IntgMax;
//    // 限制Q轴电压PI输出最大值不超过VS2-UD2
    In1_2 = _IQ14mpy(Vdc_Over_Sqrt_Three, Vdc_Over_Sqrt_Three);
    In2_2 = _IQ14mpy(AcrPI_D.ACR_PidOut,AcrPI_D.ACR_PidOut);
    AcrPI_Q.ACR_OutMax = _IQ14sqrt((In1_2 - In2_2));
    AcrPI_Q.ACR_OutMin = -AcrPI_Q.ACR_OutMax;
    //根据输出限幅设置积分限幅
    if(0 <AcrPI_Q.ACR_Ki)
    {
        AcrPI_Q.ACR_IntgMax = (AcrPI_Q.ACR_OutMax << 17) / AcrPI_Q.ACR_Ki;
    }
    else
    {
        AcrPI_Q.ACR_IntgMax = 0;
    }
    AcrPI_Q.ACR_IntgMin = -AcrPI_Q.ACR_IntgMax;
/////**************************************************************************/////

    //计算PID
    CalcACR_PI(&AcrPI_D);    //计算D轴电流环
    CalcACR_PI(&AcrPI_Q);    //计算Q轴电流环

    t_ACRIdPIOut = AcrPI_D.ACR_PidOut;
    t_ACRIqPIOut = AcrPI_Q.ACR_PidOut;

    //根据Ud_ref补偿角度
//    if(1 == IFtoSMO_Switch)
//    {
//        if(g_Udref_Min > t_ACRIdPIOut)
//        {
//            g_AngleDiff = g_AngleDiff + g_AngleDiff_Step;
//        }
//        else if(g_Udref_Max < t_ACRIdPIOut)
//        {
//            g_AngleDiff = g_AngleDiff - g_AngleDiff_Step;
//        }
//        else
//        {
////            g_AngleDiff = g_AngleDiff;
//        }
//    }

    //切换到无感后计算电流前馈（解耦）
//    if(IFtoSMO_Switch != 0)
//    {
//        FeedforwardACR(&AcrPI_D, &AcrPI_Q, Vdc_Over_Sqrt_Three);
//    }

//    Us.D =  AcrPI_D.ACR_PidOut;    //将ACR输出给到坐标变化结构体变量
//    Us.Q =  AcrPI_Q.ACR_PidOut;
    Us.D =  (sint32)(((sint64)AcrPI_D.ACR_PidOut << 14) / Vdc_Over_Sqrt_Three);    //将ACR输出给到坐标变化结构体变量
    Us.Q =  (sint32)(((sint64)AcrPI_Q.ACR_PidOut << 14) / Vdc_Over_Sqrt_Three);

    //切换到无感后计算角度补偿
    if(IFtoSMO_Switch != 0)
    {
        //Us.Theta = PLL.PllEThetaOut + (sint16)(((sint32)PLL.PllESpeed_M * 671) >> 10);   //4对极
        Us.Theta = PLL.PllEThetaOut + (sint16)(((sint32)PLL.PllESpeed_M * 246) >> 10);   //2对极 （2/60）*65536*（1/10000）*1024*1.5
    }

#if DEBUG_EN
    if((ReadWriteFlag == 2))
    {
       RecordAcrControl(ProtocalParRev422.ACScaled);
       if(ProtocalParRev422.RecordFinish!=0)
       {
           ReadWriteFlag = 0;
       }
    }
#endif

    Calc_IPark(&Us);    //IPark变换

    SVPWM.Ualpha = Us.Alpha;    //将参考UAlpha、UBeta给到SVPWM结构体变量
    SVPWM.Ubeta = Us.Beta;
    SVPWM.PriodValue = g_PWMCtrPeriod;
    CalcSVPWM(&SVPWM);    //计算SVPWM
    //更新PWM占空比
    UpdatePWM_Duty(SVPWM.CompValue1 , SVPWM.CompValue2 , SVPWM.CompValue3);
//    UpdatePWM_Duty(637 , 637 , 637);

    //速度环部分，电流环达到设定运行次数后进入
    if( CURRLOOPCNT <= g_ACRCNT)
    {
        //判断是否切换到闭环和速度给定是否为0
        if((0 == IFtoSMO_Switch) && (0 != AsrPI.Speed_Ref))
        {
            //当未切换到闭环并且给定转速不为0时开环拉到切换速度点
            //速度给定斜坡增加
#if DEBUG_EN
            if(Protocal_Swich.b_LRloadEn == 1)
            {
                CalcRamp16_Seconds(AsrPI.Speed_Ref, g_SpeedSlope_open, &Speed_Ramp, &AsrPI.Speed_Ramp);
            }
            else
            {
#endif
               if(FOCtoSMO_Theta_Switch == 1)
               {
                   CalcRamp16_Seconds(CUTSPEED, g_SpeedSlope_open, &Speed_Ramp, &AsrPI.Speed_Ramp);
               }

#if DEBUG_EN
            }
#endif
            //调试用，给多少转多少
//            CalcRamp16_Seconds(AsrPI.Speed_Ref, g_SpeedSlope, &Speed_Ramp, &AsrPI.Speed_Ramp);
            //当速度斜坡给定增加到速度切换点时延时计数器开始计数，否则清零延时计数器
#if DEBUG_EN
            if((AsrPI.Speed_Ramp == CUTSPEED)&&(Protocal_Swich.b_LRloadEn == 0))
#else
            if(AsrPI.Speed_Ramp == CUTSPEED)
#endif
            {
                s_SwitchDelay++;

            }
            else
            {
                s_SwitchDelay = 0;
            }
        }

        //判断是否切换到闭环
        if(IFtoSMO_Switch == 0)
        {
//**************************开环拖动前六步定位******************************//
#if DEBUG_EN
            if((FOCtoSMO_Theta_Switch == 0)&&(Protocal_Swich.b_LRloadEn == 0))
#else
            if((FOCtoSMO_Theta_Switch == 0))
#endif
            {
                Angle_Step = 0;
                switch(m_sector)
                {
                // 扇区1(0,60°)  电角度
                case 0:
                    Angle_VF = -5463;//90°
                    break;
                // 扇区2(60,120°)
                case 1:
                    Angle_VF = -5463;//150°
                    break;
                // 扇区3(120,180°)
                case 2:
                    Angle_VF = 0;//210°
                    break;
                // 扇区4(180,240°)
                case 3:
                    Angle_VF = 0;//270
                    break;
                // 扇区5(240,300°)
                case 4:
                    Angle_VF = 0;//330°
                    break;
                // 扇区6(300,360°)
                case 5:
                    Angle_VF = 0;
                    break;
                default:
                    break;
                }
//********************按照100ms周期控制切换状态**************//
                m_sector_cnt++;
                if(m_sector_cnt>999)
                {
                    m_sector_cnt = 0;
                    m_sector++;
                }

                if(m_sector>5)
                {
                    FOCtoSMO_Theta_Switch = 1;
                    Angle_VF = 0;
                    m_sector = 0;
                    m_sector_cnt = 0;
                }
            }
//*********************************************************//
            else
            {
                //未切换到闭环时，根据电机极对数和给定转速计算所需角度步长
                Angle_Step = ((sint32)AsrPI.Speed_Ramp * pMTParam->MT_PolePairs * 14) >> 8;
            }
//            //未切换到闭环时，根据电机极对数和给定转速计算所需角度步长
//            Angle_Step = ((sint32)AsrPI.Speed_Ramp * pMTParam->MT_PolePairs * 28) >> 8;
            //DQ轴电流给定为设定值
            AcrPI_D.I_Ref = (sint16)(((sint32)IF_CURRENT * 819200) / pDRVParam->OEM_RateCurrent);
            AcrPI_Q.I_Ref = 0;
//          AcrPI_Q.I_Ref = (sint16)(((sint32)IF_CURRENT * 819200) / pDRVParam->OEM_RateCurrent);
//          AcrPI_D.I_Ref = 0;
        }
        else
        {
            //切换到闭环后限制最低速度为速度切换点
            if(AsrPI.Speed_Ref <= CUTSPEED)
           {
                //若给定速度小于切换点速度，将速度限制在切换速度点
                CalcRamp16_Seconds(CUTSPEED, g_SpeedSlope_open, &Speed_Ramp, &AsrPI.Speed_Ramp);
                //调试用，给多少转多少
//                CalcRamp16_Seconds(AsrPI.Speed_Ref, g_SpeedSlope, &Speed_Ramp, &AsrPI.Speed_Ramp);
           }
           else
           {
               //若给定速度大于切换点速度，速度斜坡 函数由给定速度控制
               CalcRamp16_Seconds(AsrPI.Speed_Ref, g_SpeedSlope_close, &Speed_Ramp, &AsrPI.Speed_Ramp);
           }
            //计算速度环，使用锁相环估算速度进行计算
            StartASR(PLL.PllESpeed_M, AcrPI_Q.ACR_Satu_Flg);

//*****************************2024年8月24日增加弱磁控制算法***************************************//
//            PID_fw.WD_Fdb = Norm(AcrPI_D.ACR_PidOut,AcrPI_Q.ACR_PidOut);
//            PID_fw.WD_Ref = Vdc_Over_Sqrt_ThreeLim;
//
//            CalcWD_PI(&PID_fw);//////需要对弱磁PID进行输出限制，最大限制在0 最小限制在-45°
//
//            FW_angle_rad = MATH_PI_OVER_TWO_IQ - PID_fw.WD_PidOut;//
//
//            if(AsrPI.ASR_PidOut >= 0)
//            {
//                ////速度环输出为Q13格式，Cos计算输出为Q14格式，两者相乘右移14位需要转换为Q13格式                                ;
// //               AcrPI_D.I_Ref = (sint16)(((sint32)Cos((sint16)FW_angle_rad) * AsrPI.ASR_PidOut)>>14);
//                Id_Ref_Temp = (sint16)(((sint32)Cos((sint16)FW_angle_rad) * AsrPI.ASR_PidOut)>>14);
//            }
//            else
//            {
////                AcrPI_D.I_Ref = -(sint16)(((sint32)Cos((sint16)FW_angle_rad) * AsrPI.ASR_PidOut)>>14);
//                Id_Ref_Temp = (sint16)(((sint32)Cos((sint16)FW_angle_rad) * AsrPI.ASR_PidOut)>>14);
//            }
//
//             if(Abs(Id_Ref_Temp)>=1000)
//             {
//                 AcrPI_D.I_Ref  = -1000;//-1000代表-5.9A
//             }
//             else
//             {
//                 AcrPI_D.I_Ref  = Id_Ref_Temp;
//             }
//            AcrPI_Q.I_Ref = (sint16)(((sint32)Sin((sint16)FW_angle_rad) * AsrPI.ASR_PidOut)>>14);
//////////////*********************************************************************************////////////////////////////
              //闭环切回到开环测试程序，暂不使用
//            //根据电机极对数和估算机械转速计算角度步长，使角度步长与电机速度同步，电流给定与闭环同步
//            Angle_Step = ((sint32)PLL.PllESpeed_M * pMTParam->MT_PolePairs * 28) >> 8;


           AcrPI_Q.I_Ref = AsrPI.ASR_PidOut;
           AcrPI_D.I_Ref = 0;
        }
        //自动切换程序
        if ((IFtoSMO_Switch == 0) && (s_SwitchDelay >= CUT_KEEPTIME))
        {
            OpenCloseTimerout++;
        }
        else
        {
            OpenCloseTimerout = 0;
        }
        if (((Abs(AsrPI.Speed_Ramp - PLL.PllESpeed_M) < 50)
                && (IFtoSMO_Switch == 0) && (s_SwitchDelay >= CUT_KEEPTIME))||(OpenCloseTimerout>=200))
        {
            //未切换到闭环且估算电机速度和给定速度之差小于50的情况下，在切换点保持设定时间后，切换计数器开始计数
            s_SwitchCaseCnt++;
            //保持上述情况稳定运行20ms左右后开始切换闭环
            if ((s_SwitchCaseCnt >= 20)||(OpenCloseTimerout>=200))
            {

  //**********************************速度环输出赋给初值***************************************//
                AsrPI.ASR_Err = 0;
                AsrPI.ASR_IntgErr = (((sint64) (AcrPI_D.I_Ref) << 16)/ AsrPI.ASR_Ki);
                AsrPI.ASR_Ii = AcrPI_D.I_Ref;
                AsrPI.ASR_I1 = AcrPI_D.I_Ref;
                AsrPI.ASR_PidOut = AcrPI_D.I_Ref;
  //*************************************************************************************//

                //闭环切换标志位置1
               IFtoSMO_Switch = 1;
               //各计数器清零，方便下次切换
               s_SwitchDelay = 0;
               s_SwitchCaseCnt = 0;
               OpenCloseTimerout = 0;

               m_sector = 0;
               m_sector_cnt = 0;
            }
        }
        else
        {
            //在20ms时间内若有不稳定情况则将计数器清零等待稳定情况
            s_SwitchCaseCnt = 0;
        }
        //运行完速度环后将电流环计数器清零
        g_ACRCNT = 0;
    }
}

/***********************************************************************
* 函数名:FeedforwardACR
*
* 功能描述:电流前馈计算
*
* 输入参数1: ACR_PI_STRUCT *pD     D轴ACR结构体变量地址
* 输入参数2: ACR_PI_STRUCT *pQ     Q轴ACR结构体变量地址
*
* 返回值: 无
*
* 函数说明: Ud = Ud0 - We * Lq * iq
*        Uq = Uq0 + (id * Ld + ψf) * We
***********************************************************************/
void FeedforwardACR(ACR_PI_STRUCT *pD, ACR_PI_STRUCT *pQ,sint16 Udc10)
{
    sint32 m_tempS32          = 0;
//    sint32 k_temps32          = 0;

    // 速度标幺 WePU为IQ14格式
//    m_We_PU = (sint16)(((sint32)Rslvr.speed << 14) / pMTParam->MT_RateSpd);
    m_We_PU = (sint16)(((sint32)PLL.PllESpeed_M << 14) / pMTParam->MT_RateSpd);
    // Ud = - We * Lq * iq IQ14 = IQ14*IQ14*IQ13 >> 27
    m_UdFeed = -(sint16)(((((sint32)m_We_PU * m_StatInductQ_PU) >> 14) * (((sint32)AcrPI_Q.I_Fdb * 1773) >> 10)) >> 13);
    m_UqFeed = (sint16)(((((sint32)m_Posif_PU * m_We_PU) >> 14) * 1773) >> 10);

    m_tempS32 = pD->ACR_PidOut + m_UdFeed;
 //   if(Udc10>17532)//20211213在必控供电测试时注释掉
 //   {
    m_tempS32 = (sint32)(((sint64)m_tempS32 << 14) / Udc10);         //增加过压限幅；魏旭来 20240821重新核对标幺值增加，主要功能为SVPWM函数输入标幺的电压
 //   } 20240425取消魏旭来

//    m_tempS32 = (sint32)(((sint64)m_tempS32*k_Q14)>>14);//20240429增加D轴饱和比例，

    if(m_tempS32 > pD->ACR_OutMax)
    {
        m_tempS32 = pD->ACR_OutMax;
        pD->ACR_Satu_Flg = 0;
    }
    else if(m_tempS32 < pD->ACR_OutMin)
    {
        m_tempS32 = pD->ACR_OutMin;
        pD->ACR_Satu_Flg = 0;
    }
    else
    {
        pD->ACR_Satu_Flg = 1;
    }
    pD->ACR_PidOut = (sint16)m_tempS32;

    m_tempS32 = pQ->ACR_PidOut + m_UqFeed;

////20240429增加Q轴饱和比例计算
//    k_temps32 = (m_tempS32 < 0 ? (-m_tempS32) : m_tempS32);
//
//    if(k_temps32> (pQ->ACR_OutMax))
//    {
//      k_Q14 = (sint32)(((sint64)((pQ->ACR_OutMax)<<14))/k_temps32);
//    }
//    else
//    {
//      k_Q14 = 16384;
//    }

    m_tempS32 = (sint32)(((sint64)m_tempS32 << 14) / Udc10);       //20211213在必空供电测试增加 20240425取消魏旭来 20240821重新核对标幺值增加，主要功能为SVPWM函数输入标幺的电压

    if(m_tempS32 > pQ->ACR_OutMax)
    {
        m_tempS32 = pQ->ACR_OutMax;
        pQ->ACR_Satu_Flg = 0;
    }
    else if(m_tempS32 < pQ->ACR_OutMin)
    {
        m_tempS32 = pQ->ACR_OutMin;
        pQ->ACR_Satu_Flg = 0;
    }
    else
    {
        pQ->ACR_Satu_Flg = 1;
    }
    pQ->ACR_PidOut = (sint16)m_tempS32;
}

/***********************************************************************
* 函数名:FeedforwardACR_IF
*
* 功能描述:IF电流前馈计算
*
* 输入参数1: ACR_PI_STRUCT *pD     D轴ACR结构体变量地址
* 输入参数2: ACR_PI_STRUCT *pQ     Q轴ACR结构体变量地址
*
* 返回值: 无
*
* 函数说明: Ud = Ud0 - We * Lq * iq
*        Uq = Uq0 + (id * Ld + ψf) * We
***********************************************************************/

/***********************************************************************
* 函数名:ThetaLocation
*
* 功能描述:初始角度定位
*
* 输入参数1: Udref 定位给定的d轴电压
*
* 返回值: 无
*
* 函数说明: 使用六步换向定位
*        每次扇区定位停留500ms
*        定位完成后Udref将会 清零
***********************************************************************/
void ThetaLocation(sint16 Udref)
{

    static sint16 m_sector = 1;
    static boolean LocationFinish = 0;
    static sint16 m_position = 0;

    // 电机为4对极 旋变为1对极
    // 角度为-32768-32767 对应-pai~pai
    // 因此 一个扇区对应的位置数位65536/6 = 10922
    switch(m_sector)
    {
    // 扇区1(0,60°)  电角度
    case 1:

        if(1 == LocationFinish)
        {
            GlobleFlag.b_ThetaLocationEn = 0;
            DisablePWM();                 //关闭PWM模块输出
            LocationFinish = 0;
            Udref = 0;
        }
        m_position = 16383;//90°

        break;
    // 扇区2(60,120°)
    case 2:
        m_position = 27305;//150°
        LocationFinish = 1;

        break;
    // 扇区3(120,180°)
    case 3:
        m_position = -27305;//210°

        break;
    // 扇区4(180,240°)
    case 4:
        m_position = -16383;//270

        break;
    // 扇区5(240,300°)
    case 5:
        m_position = -5463;//330°

        break;
    // 扇区6(300,360°)
    case 6:
        m_position = 0;
        break;

    default:
        break;
    }

    Us.D = Udref;
    Us.Q = 0;

    Us.Theta = m_position;

    Calc_IPark(&Us);

    SVPWM.Ualpha = Us.Alpha;
    SVPWM.Ubeta = Us.Beta;
    SVPWM.PriodValue = g_PWMCtrPeriod;
    CalcSVPWM(&SVPWM);

    m_sector = SVPWM.Sector;

    UpdatePWM_Duty(SVPWM.CompValue1 , SVPWM.CompValue2 , SVPWM.CompValue3);
}

/***********************************************************************
* 函数名:RecordAcrControl
*
* 功能描述:记录控制过程参数
*
* 输入参数1: ParNum过程参数编号
* 停止记录：              0x00
* 开始记录Q轴电流反馈：  0x01
* 开始记录D轴电流反馈：  0x02
* 静止坐标系Q轴电压反馈：0x03
* 静止坐标系D轴电压反馈：0x04
* 旋转坐标系Q轴电压反馈：0x05
* 旋转坐标系D轴电压反馈：0x06
* 开始记录角度补偿：      0x07
* 返回值: 完成标识
*
* 函数说明:
***********************************************************************/
#if DEBUG_EN
void RecordAcrControl(uint16 ParNum)
{
    static uint16 RecordCnt = 0;
    static uint16 RecordNum = 0;

    if((RecordCnt == 0)&&(ProtocalParRev422.RecordFinish == 0))
    {
        RecordNum =ParNum;
    }
    else if(RecordCnt == RECORDLENTH)
    {
        ProtocalParRev422.RecordFinish = RecordNum;
        RecordNum = 0;
        RecordCnt = 0;
    }
    else
    {}

    switch(RecordNum)
    {
    case 1:
          RevArray[RecordCnt] = SMO.SmoEIalpha;
          RevArray2[RecordCnt] = SMO.SmoEIbeta;
          RevArray3[RecordCnt] = SMO.SmoIalpha;
          RevArray4[RecordCnt] = SMO.SmoIbeta;
          RevArray5[RecordCnt] = SMO.SmoEUalpha;
          RevArray6[RecordCnt] = SMO.SmoEUbeta;
          RecordCnt++;
        break;
    case 2:
          RevArray[RecordCnt] = g_AngleDiff;
          RecordCnt++;
        break;
    default:
        break;
    }

}
#endif
//--------------------------end of file -------------------

