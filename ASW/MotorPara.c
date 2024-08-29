//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: MotorPara.c

// 文件版本: 1.3

// 文件描述: 本文包含电机参数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.09.19--初始发布
// 1.1--张雪峰
// 1.2--张冠亚-2020.09.28--增加750W电机参数c_MotorParam3
// 1.3--张冠亚-2020.10.25--增加750W电机参数RV_PolePairs参数
//                     --其他电机参数的RV_PloePairs参数待确定
//***************************************************************************

#include "MotorPara.h"

extern const MotorPara *pMTParam;
extern sint16 motornumber;

//2kW 林泉电机
const MotorPara c_MotorParam1 =
{
    1,                         // MT_MotorSN: 电机型号

    2700,                      // MT_RateVolt: 电机额定电压270V
    810,                       // MT_RateCurrent: 电机额定电流17.5A（4kW）8.14(2kW)
    2200,                      // MT_RatePower: 电机额定功率2200W
    0,                         // MT_MaxCurrent:电机最大电流0.01A
    0,                         // MT_MaxPower:电机最大功率1W
    12000,                     // MT_RateSpd: 电机额定转速12000rpm
    15000,                     // MT_MaxSpd: 电机最大转速15000rpm

    2,                         // MT_PolePairs: 电机极对数2对
    1,                         // RV_PolePairs:旋转变压器极对数1对

    1,                         // MT_ResistRadixPoint: 电阻精度小数点后1位(0 1 2 3:  默认=1)
    4580,                       // MT_StatResist: 电机电阻 458mΩ(默认0.1mΩ)
    1,                         // MT_InductRadixPoint: 电感精度小数点后1位(0 1 2 3:  默认=1)
    10000,                      // MT_StatInductD： 电机直轴电感1.18mHuH(默认0.1uH)
    10000,                      // MT_StatInductQ： 电机交轴电感uH(默认0.1uH)
    0,                         // MT_Inertia: 电机转动惯量
    18,                         // MT_Posif: 电机转子磁链: 0.0529Wb (默认 1mWb) (乘0.6为32)

    0,                         // MT_InitTheta: 电机初始角度 0(电机初始角度 -32768~32767 对应-180°~180°)

    0,                         // MT_CurrKp: 电机电流比例增益
    0,                         // MT_CurrTi: 电机电流积分

};

//3.2kW 林泉电机
const MotorPara c_MotorParam2 =
{
    2,                         // MT_MotorSN: 电机型号

    2700,                      // MT_RateVolt: 电机额定电压270V
    1185,                       // MT_RateCurrent: 电机额定电流17.5A（4kW）8.14(2kW) 11(2kW)   母线？
    3200,                      // MT_RatePower: 电机额定功率3200W
    0,                         // MT_MaxCurrent:电机最大电流0.01A
    0,                         // MT_MaxPower:电机最大功率1W
    12000,                     // MT_RateSpd: 电机额定转速12000rpm
    15000,                     // MT_MaxSpd: 电机最大转速15000rpm

    2,                         // MT_PolePairs: 电机极对数2对
    1,                         // RV_PolePairs:旋转变压器极对数1对

    1,                         // MT_ResistRadixPoint: 电阻精度小数点后1位(0 1 2 3:  默认=1)
    4672,                       // MT_StatResist: 电机电阻 412mΩ(默认0.1mΩ)
    1,                         // MT_InductRadixPoint: 电感精度小数点后1位(0 1 2 3:  默认=1)
    8600,                      // MT_StatInductD： 电机直轴电感0.88mHuH(默认0.1uH)
    8600,                      // MT_StatInductQ： 电机交轴电感uH(默认0.1uH)
    0,                         // MT_Inertia: 电机转动惯量
    47,                         // MT_Posif: 电机转子磁链: 0.04702Wb (默认 1mWb)  未定

    0,                         // MT_InitTheta: 电机初始角度 0(电机初始角度 -32768~32767 对应-180°~180°)

    0,                         // MT_CurrKp: 电机电流比例增益
    0,                         // MT_CurrTi: 电机电流积分

};
//4kW 林泉电机
const MotorPara c_MotorParam3 =
{
    3,                         // MT_MotorSN: 电机型号

    2700,                      // MT_RateVolt: 电机额定电压270V
    1750,                       // MT_RateCurrent: 电机额定电流17.5A（4kW）8.14(2kW) 11(2kW)   母线？
    4000,                      // MT_RatePower: 电机额定功率4000W
    0,                         // MT_MaxCurrent:电机最大电流0.01A
    0,                         // MT_MaxPower:电机最大功率1W
    12000,                     // MT_RateSpd: 电机额定转速12000rpm
    15000,                     // MT_MaxSpd: 电机最大转速15000rpm

    2,                         // MT_PolePairs: 电机极对数2对
    1,                         // RV_PolePairs:旋转变压器极对数1对

    1,                         // MT_ResistRadixPoint: 电阻精度小数点后1位(0 1 2 3:  默认=1)
    4275,                       // MT_StatResist: 电机电阻 328mΩ(默认0.1mΩ) 2024年瑞驱实测值：0.4275Ω
    1,                         // MT_InductRadixPoint: 电感精度小数点后1位(0 1 2 3:  默认=1)
    8833,                      // MT_StatInductD： (默认0.1uH) 2024年瑞驱实测值：0.8833mH
    10052,                      // MT_StatInductQ： (默认0.1uH) 2024年瑞驱实测值：1.0052mH
    0,                         // MT_Inertia: 电机转动惯量  2024年瑞驱实测值：80*10-6Kg*M2
    55,                         // MT_Posif: (默认 1mWb)  2024年瑞驱实测值：0.0545Wb
    0,                         // MT_InitTheta: 电机初始角度 0(电机初始角度 -32768~32767 对应-180°~180°)

    0,                         // MT_CurrKp: 电机电流比例增益
    0,                         // MT_CurrTi: 电机电流积分

};


/***********************************************************************
* 函数名:InitMotorParam
*
* 功能描述:初始化带年纪参数
*
* 输入参数1: uint16 MotorSN     驱动器型号
*
* 返回值: boolean 计算返回状态
*         TRUE----初始化成功
*         FALSE---初始化失败
*
* 函数说明: 后续需要注意标幺系统的维护
*        可以不断增加电机数据表
*        对MotorPara中的变量赋值后，在外部调用时存在地址变更导致结构体变量对应数据出错
*        目前解决方法是使用变量将需要使用的数据提取出来，之后在DriverPara中进行计算
*        最好是可以在外部函数也可以调用
*
***********************************************************************/
boolean InitMotorParam(uint16 MotorSN)
{
    const MotorPara *p = &c_MotorParam1;
    boolean b_InitState = TRUE;

    switch(MotorSN)
    {

    case 1:
        p = &c_MotorParam1;
        b_InitState = TRUE;
        motornumber = 1;
        break;
    case 2:
        p = &c_MotorParam2;
        b_InitState = TRUE;
        motornumber = 2;
        break;
    case 3:
        p = &c_MotorParam3;
        b_InitState = TRUE;
        motornumber = 3;
        break;

    default:
        b_InitState = FALSE;

    }

    pMTParam = p;
    return b_InitState;
}


