//**********************************************************************
//*                       基本信息
//* All rights reserved
//*
//* 文件名称: IQmath.h
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 摘    要: DSP2812 IQ数据相关宏定义
//**********************************************************************
//**********************************************************************
//*                       版本管理
//* 当前版本: V1.00
//* 创 建 人: XDX
//* 日    期: 2020年08月12日9:58 V1.00
//* 修 改 人:
//* 日    期:
//* 修改内容：
//**********************************************************************
//**********************************************************************
//                         注释
//* 调用IQmath.lib库函数进行计算
//**********************************************************************
#ifndef __IQTEST_H_
#define __IQTEST_H_

#include "DSP281x_Device.h"
#include "DSP281x_Examples.h"
#include "IQmathLib.h"

#define    IQ_TYPE    24    //IQ格式数据类型
typedef    long    IQ_DATA;
typedef    long    IQ15;
typedef    long    IQ24;
typedef    long    IQ18;
typedef    long    IQ19;
typedef    long    IQ20;

#define   IQ30(A)      (long) ((A) * 1073741824.0L)
#define   IQ29(A)      (long) ((A) * 536870912.0L)
#define   IQ28(A)      (long) ((A) * 268435456.0L)
#define   IQ27(A)      (long) ((A) * 134217728.0L)
#define   IQ26(A)      (long) ((A) * 67108864.0L)
#define   IQ25(A)      (long) ((A) * 33554432.0L)
#define   IQ24(A)      (long) ((A) * 16777216.0L)
#define   IQ23(A)      (long) ((A) * 8388608.0L)
#define   IQ22(A)      (long) ((A) * 4194304.0L)
#define   IQ21(A)      (long) ((A) * 2097152.0L)
#define   IQ20(A)      (long) ((A) * 1048576.0L)
#define   IQ19(A)      (long) ((A) * 524288.0L)
#define   IQ18(A)      (long) ((A) * 262144.0L)
#define   IQ17(A)      (long) ((A) * 131072.0L)
#define   IQ16(A)      (long) ((A) * 65536.0L)
#define   IQ15(A)      (long) ((A) * 32768.0L)
#define   IQ14(A)      (long) ((A) * 16384.0L)
#define   IQ13(A)      (long) ((A) * 8192.0L)
#define   IQ12(A)      (long) ((A) * 4096.0L)
#define   IQ11(A)      (long) ((A) * 2048.0L)
#define   IQ10(A)      (long) ((A) * 1024.0L)
#define   IQ9(A)       (long) ((A) * 512.0L)
#define   IQ8(A)       (long) ((A) * 256.0L)
#define   IQ7(A)       (long) ((A) * 128.0L)
#define   IQ6(A)       (long) ((A) * 64.0L)
#define   IQ5(A)       (long) ((A) * 32.0L)
#define   IQ4(A)       (long) ((A) * 16.0L)
#define   IQ3(A)       (long) ((A) * 8.0L)
#define   IQ2(A)       (long) ((A) * 4.0L)
#define   IQ1(A)       (long) ((A) * 2.0L)

#define    IQExchIQ15(A)     _IQtoIQ15(A)    //将全局IQ格式转换为IQ15格式

#define    IQMpy(A,B)    __IQmpy(A,B,IQ_TYPE)    //IQ24乘法
#define    IQ19Mpy(A,B)    __IQmpy(A,B,19)    //IQ19乘法
#define    IQRmpy(A,B)    _IQ24rmpy(A,B)    //IQ24四舍五入乘法
#define    IQRsmpy(A,B)    _IQ24rsmpy(A,B)    //IQ24四舍五入+饱和乘法
#define    IQDiv(A,B)    _IQ24div(A,B)    //除法
#define    IQ20Div(A,B)    _IQ20div(A,B)    //IQ20除法
#define    IQ19Div(A,B)    _IQ19div(A,B)    //IQ19除法
#define    IQ18Div(A,B)    _IQ18div(A,B)    //IQ18除法

#define    IQSin(A)    _IQ24sin(A)    //弧度制的三角函数sine
#define    IQSinPU(A)    _IQ24sinPU(A)    //标幺值的三角函数sine，你占这个圆周的几分之几为单位如果sin((0.25*PI)/(2*PI))
#define    IQAsin(A)    _IQ24asin(A)
#define    IQCos(A)    _IQ24cos(A)
#define    IQCosPU(A)    _IQ24cosPU(A)
#define    IQAcos(A)    _IQ24acos(A)
#define    IQAtan2(A,B)    _IQ24atan2(A,B)    //四象限反正切函数arctan(y/x)，-pi~pi
#define    IQAtan2PU(A,B)    _IQ24atan2PU(A,B)    //四象限反正切函数，0~1 (0~2pi)
#define    IQAtan(A)    _IQ24atan2(A,_IQ(1.0))    //反正切函数arctan(x)，值域 (-pi/2 ~ pi/2)

#define    IQSqrt(A)    _IQ24sqrt(A)    //平方根
#define    IQIsqrt(A)    _IQ24isqrt(A)    //逆平方根1/sqrt(A)
#define    IQExp(A)    _IQ24exp(A)    //自然指数运算
#define    IQInt(A)    _IQ24int(A)    //取整数部分
#define    IQFrac(A)    _IQ24frac(A)    //取小数部分
#define    IQMag(A, B)    _IQ24mag(A, B)    //取模  避免使用sqrt防止溢出
#define    IQToa(A, B, C)    __IQNtoa(A, B, C, IQ_TYPE)    //转换成字符串
#define    IQLog(A)    _IQ24log(A)    //自然对数
#define    IQAbs(A)    labs(A)    //取绝对值
#define    IQSat(A, Pos, Neg)    __IQsat(A, Pos, Neg)    //饱和函数，对可能溢出的操作饱和处理

#endif
