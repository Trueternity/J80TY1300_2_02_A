//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//  文件名: PWM.c

// 文件版本: 1.0

// 文件描述: DSP2812 PWM初始化、PWM使能、禁止PWM、死区时间设定、计数器周期设定函数、占空比更新函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--zxy-2020.8.12--初始发布
// 1.1--zxy-2020.8.20--添加初始化函数、使能PWM函数，删除死区时间设定函数
// 1.1--zxy-2020.9.10--添加PWM周期设定函数，删除PWM更新函数，修改函数接口
// 1.2--zxy-2020.10.11--修改函数接口，增加PWM占空比更新函数
//***************************************************************************

//**********************************************************************
//*                        注释                                        *
//*
//**********************************************************************

#include <PWM.h>
#pragma CODE_SECTION(UpdatePWM_Duty, "ramfuncs");
/***********************************************************************
* 函 数 名: Initpwm()
*
* 功能描述: PWM初始化配置
*
* 输入参数1：uint16 PeriodTime 周期时间，单位0.1us, 1000对应100us
* 范           围：100.0~250.0us     对应10kHz~4kHz
* 默   认    值：100.0us
*
* 输入参数2：uint16 DeadTime   死区时间，单位0.01us 300对应3us
* 范           围：3.00~5.00us
* 默   认    值：3.00us
*
* 输入参数3：boolean bActivePolarity 有效极性
* 范           围：= TRUE高电平有效；
*         = FALSE低电平有效；
* 默   认    值：TRUE 高有效
*
*
* 输出参数： boolean
*
* 函数说明:
***********************************************************************/
boolean Initpwm(uint16 PeriodTime , uint16 DeadTime , boolean bActivePolarity)
{
    uint16 m_PRD;

    m_PRD =  (uint16)((PeriodTime * 15) >> 3);
    EvaRegs.T1PR = m_PRD;             //0x0753 1875  频率10K
    EvaRegs.T1CNT = 0;
    EvaRegs.T1CON.bit.TMODE = 1;      //连续增减计数
    EvaRegs.T1CON.bit.TPS = 1;        //计数器时钟 75m/2 = 37.5m
    EvaRegs.T1CON.bit.TENABLE = 0;    //暂时关闭T1计数
    EvaRegs.T1CON.bit.TCLKS10 = 0;    //选择内部时钟
    EvaRegs.T1CON.bit.TECMPR = 1;     //使能比较操作
    EvaRegs.GPTCONA.bit.T1CMPOE = 1;

    EvaRegs.GPTCONA.bit.T1TOADC = 1;   //下溢中断启动ADC

    EvaRegs.COMCONA.bit.CENABLE = 1;   //使能比较操作
    EvaRegs.COMCONA.bit.FCOMPOE = 1;   //PWM123456由相应的比较逻辑驱动
//    EvaRegs.COMCONA.bit.FCOMPOE = 0;   //输出高阻态
    EvaRegs.COMCONA.bit.CLD = 0;       //比较寄存器CMPR重装载条件 T1CNT = 0
//    EvaRegs.COMCONA.bit.ACTRLD = 0;    //行为寄存器重载条件：下溢中断
    EvaRegs.COMCONA.bit.ACTRLD = 2;    //行为寄存器重载条件： 立即：10
//    EvaRegs.COMCONA.all = 0xA200;      // Init COMCONA Register

    /*计算方法 死区时间=死区定时器周期（8）*预定标因子（32）*高速时钟周期（1/75M）*/
    EvaRegs.DBTCONA.bit.DBT = DeadTime/42;      //死区定时器周期     4us/0.427 = 400/42 400对应4us
    EvaRegs.DBTCONA.bit.EDBT1 = 1;              //死区定时器1使能位
    EvaRegs.DBTCONA.bit.EDBT2 = 1;              //死区定时器2使能位
    EvaRegs.DBTCONA.bit.EDBT3 = 1;              //死区定时器3使能位
    EvaRegs.DBTCONA.bit.DBTPS = 5;              //死区定时器预定标因子 101:/32 110:/64


    /*对输出电平的配置*/
////    EvaRegs.ACTRA.bit.CMP6ACT = bActivePolarity;        //PWM6低有效
//    EvaRegs.ACTRA.bit.CMP5ACT = (bActivePolarity+1);    //PWM5高有效
////    EvaRegs.ACTRA.bit.CMP4ACT = bActivePolarity;        //PWM4低有效
//    EvaRegs.ACTRA.bit.CMP3ACT = (bActivePolarity+1);    //PWM3高有效
////    EvaRegs.ACTRA.bit.CMP2ACT = bActivePolarity;        //PWM2低有效
////PWM1输出极性 ，默认高有效    高于比较值的电平情况 若高有效，则大于比较值的时候输出高电平
//    EvaRegs.ACTRA.bit.CMP1ACT = (bActivePolarity+1);

    if(TRUE == bActivePolarity)
    {
        EvaRegs.ACTRA.all = 0x0666;            //bActivePolarity = TRUE ，则高电平有效
    }
    else if(FALSE == bActivePolarity)
    {
        EvaRegs.ACTRA.all = 0x0999;            //bActivePolarity = FALSE ，则低电平有效
    }

//    EvaRegs.ACTRA.all = 0x0666;

    EvaRegs.CMPR1 = m_PRD >> 1;           //50%占空比
    EvaRegs.CMPR2 = m_PRD >> 1;           //50%占空比
    EvaRegs.CMPR3 = m_PRD >> 1;           //50%占空比

    // 使能定时器1下溢中断
//    EvaRegs.EVAIMRA.bit.T1UFINT = 1;
//    EvaRegs.EVAIFRA.bit.T1UFINT = 1;

    EvaRegs.T1CON.bit.TENABLE = 1;    //使能计数器T1

    EvaRegs.EVAIMRA.bit.PDPINTA = 0;  //禁止功率驱动保护中断
    EvaRegs.EVAIFRA.bit.PDPINTA = 1;  //复位功率驱动保护中断标志位

   //判断是否成功操作寄存器
    if((EvaRegs.T1PR == m_PRD) &&
       (EvaRegs.ACTRA.bit.CMP1ACT == (bActivePolarity+1)))
    {
        return TRUE;
    }
    else
    {
        return FALSE;
    }

}

/***********************************************************************
* 函 数 名: SetPwm_Period()
*
* 功能描述: 设定PWM周期值
*
* 输入参数1：uint16 PeriodTime 周期时间，单位0.1us, 1000对应100us
* 范           围：100.0~250.0us     对应10kHz~4kHz
*
* 输出参数： boolean
*         = TRUE  修改PWM周期值成功；
*         = FALSE 输入的PWM周期时间不在有效范围
* 函数说明:  此函数用于设定PWM周期值
***********************************************************************/
boolean SetPwm_Period(uint16 PeriodTime)
{
    if(2500 < PeriodTime||1000 > PeriodTime)
    {
        return FALSE;
    }
    else
    {
        EvaRegs.T1PR = (uint16)((PeriodTime * 15) >> 3);
        return TRUE;
    }
}

/***********************************************************************
* 函 数 名: SetPwSetPWM_DeadTimem_Period()
*
* 功能描述: 设定PWM死区时间
* 计算方法: 死区时间  = DT*32*(1/75M)
                      = DT*0.427us

                             死区时间 = (DeadTime/42)*0.427us
*
* 输入参数1：uint16 DeadTime   死区时间，单位0.01us
* 范           围：范  围：3.00~5.00us
*              对应300~500
*
* 输出参数： boolean
*         = TRUE  修改死区时间成功；
*         = FALSE 输入的PWM死区时间不在有效范围
* 函数说明:  此函数用于设定PWM死区时间
***********************************************************************/
boolean SetPWM_DeadTime(uint16 DeadTime)
{
    if(300 > DeadTime || 500 < DeadTime)
    {
        return FALSE;
    }
    else
    {
        EvaRegs.DBTCONA.bit.DBT = DeadTime/43;     //死区定时器周期
        return TRUE;
    }

}


/***********************************************************************
* 函 数 名  : DisablePWM()
* 功能描述 : 禁止PWM输出
* 输入        : void
* 返回        ：  boolean 设定成功 返回1
* 函数说明  : 通过禁止比较输出禁止PWM
***********************************************************************/
boolean DisablePWM(void)
{
    //强制低
    EvaRegs.ACTRA.all = 0x0000;
//    EvaRegs.COMCONA.bit.FCOMPOE = 0;    //PWM123456输出高阻态
    return TRUE;
}


/***********************************************************************
* 函 数 名  : EnablePWM()
* 功能描述 : 使能PWM输出
* 输入        : void
* 返回        ：  boolean 设定成功 返回1
* 函数说明  : 通过使能比较逻辑驱动使能PWM输出
***********************************************************************/

boolean EnablePWM(void)
{
    EvaRegs.ACTRA.all = 0x0666;            //高电平有效
//    EvaRegs.COMCONA.bit.FCOMPOE = 1;    //PWM123456由相应的比较逻辑驱动
    return TRUE;
}


/***********************************************************************
* 函 数 名: UpdatePWM_Duty()
*
* 功能描述: PWM占空比更新函数
*
* 输入参数1：uint16 CompValue1 比较值1
*
* 输入参数2：uint16 CompValue2 比较值2
*
* 输入参数3：uint16 CompValue3 比较值3
*
* 输出参数： boolean 设定成功返回TRUE
*
* 函数说明:
***********************************************************************/
boolean UpdatePWM_Duty(volatile uint16 CompValue1 , volatile uint16 CompValue2 , volatile uint16 CompValue3)
{

    EvaRegs.CMPR1 = CompValue1;
    EvaRegs.CMPR2 = CompValue2;
    EvaRegs.CMPR3 = CompValue3;

    return TRUE;
}


