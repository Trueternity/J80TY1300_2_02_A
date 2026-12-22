//**********************************************************************
//*                       基本信息
//* All rights reserved
//*
//* 文件名称: Math_func.c
//* 文件标识:
//* 处 理 器: TMS320F2812
//* 摘    要: DSP2812 底层算法函数库，包括正余弦函数、反正切函数、开平方函数、求模函数、滤波函数
//*       队列函数、二分法查表函数（含插值）
//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Math_func.c

// 文件版本: 1.1

// 文件描述: DSP2812 底层算法函数库，包括绝对值函数、正余弦函数、反正切函数、开平方函数、求模函数、滤波函数
//*       队列函数、二分法查表函数（含插值）

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--LYF-2020.09.01--初始发布
// 1.1--ZGY-2020.09.18--修改Sin、Cos的返回值为IQ14格式，用于防止数据溢出
// 1.2--LYF-2020.10.13--增加Abs函数，更新Atan函数，更新注释
//***************************************************************************
#include "Platform_Types.h"
#include "Math_func.h"
#include "IQmath.h"
//调试变量
sint32 Watch32;
sint16 Watch16;
#pragma CODE_SECTION(RCFilter, "ramfuncs");
#pragma CODE_SECTION(Cos, "ramfuncs");
#pragma CODE_SECTION(Sin, "ramfuncs");
#pragma CODE_SECTION(Norm, "ramfuncs");
//查表测试数组
//sint16 x_test[8] = {IQ24(0.4), IQ24(0.5), IQ24(0.6), IQ24(0.7),
//                IQ24(0.8), IQ24(0.9), IQ24(1.0), IQ24(1.1)};
//sint16 fx_test[8] = {IQ24(0.41075), IQ24(0.57815), IQ24(0.88811), IQ24(1.02652),
//                IQ24(1.17520), IQ24(1.32564), IQ24(1.59878), IQ24(1.94568)};


/***********************************************************************
* 函 数 名: Abs()
*
* 功能描述: 计算绝对值
*
* 输入参数1: sint16 value    需要计算的数值
*
* 返回值:    sint16         返回绝对值
*
* 函数说明:  小于零则取负
***********************************************************************/
sint16 Abs(sint16 value)
{
    return (sint16)(value < 0 ? (-value) : value);
}


/***********************************************************************
* 函 数 名: Sin()
*
* 功能描述: 正弦函数计算
*
* 输入参数1: sint16 Angle    需要计算的数值，(-32768)~32767对应(-pi)~pi
*
* 返回值:    sint16         正弦计算值，(-16383)~16383对应(-1)~1
*
* 函数说明:  由于TI的IQmath库函数中sin函数的输入为IQ格式的-2pi - 2pi，因此先将输入
*         转换为32位的Q24格式数据，再使用Q24格式的sin函数计算，其输出也为Q24格式的数据，
*         因此右移10位转换为Q14格式数据作为函数输出。
***********************************************************************/
sint16 Sin(sint16 Angle)
{
    sint32 result_32Q24;
    result_32Q24 = _IQ24sin((((sint32)Angle) * 3217) >> 1);
    return (sint16)(result_32Q24 >> 10);
}


/***********************************************************************
* 函 数 名: Cos()
*
* 功能描述: 余弦函数计算
*
* 输入参数1: sint16 Angle    需要计算的数值，(-32768)~32767对应(-pi)~pi
*
* 返回值:    sint16         余弦计算值，(-16383)~16383对应(-1)~1
*
* 函数说明:  由于TI的IQmath库函数中cos函数的输入为IQ格式的-2pi - 2pi，因此先将输入
*         转换为32位的Q24格式数据，再使用Q24格式的cos函数计算，其输出也为Q24格式的数据，
*         因此右移9位转换为Q14格式数据作为函数输出。
***********************************************************************/
sint16 Cos(sint16 Angle)
{
    sint32 result_32Q24;
    result_32Q24 = _IQ24cos((((sint32)Angle) * 3217) >> 1);
    return (sint16)(result_32Q24 >> 10);
}


/***********************************************************************
* 函 数 名: Atan()
*
* 功能描述: 反正切函数计算
*
* 输入参数1: sint16 In_16Q9    需要计算的数值，Q6格式
*
* 返回值:   sint16             反正切计算的角度值，(-32768)~32767对应(-pi)~pi
*
* 函数说明:   输入数据格式暂定为Q6格式，若更改数据格式需要修改相应的数学运算函数
***********************************************************************/
sint16 Atan(sint16 In_16Q9)
{
    sint32 m_Angle;
    m_Angle =  _IQ9atan2PU((sint32)In_16Q9, IQ9(1));
    return (sint16)(m_Angle << 2);
}

/***********************************************************************
* 函 数 名   : Sqrt()
* 功能描述 : 开平方函数计算
* 输入         : value：需要计算的值，数据类型为32位有符号整型，Q15
* 返回         ：  计算后的开平方值，数据类型为32位有符号整型，Q15
* 函数说明 ：  输入输出数据格式暂定为Q15格式，若更改数据格式需要修改相应的数学运算函数
***********************************************************************/
/*使用库函数版本*/
sint32 Sqrt(sint32 value)
{
    return _IQ15sqrt(value);
}

/*****************************************************************************
函 数 名: uint16 Sqrt(uint32 value)
函数描述: 计算给定数据的平方根

备    注:
    1 采用牛顿迭代公式计算开平方，全部使用C语言，便于移植
    2 由于迭代时使用除法，在无硬件除法器的处理器(如CortexM0)上运行时间长
输入变量:
    变 量 名: value
    变量描述: 待求平方根的数据
    变量类型: uint32
返 回 值:
    uint16格式的平方根值
函数耗时:
修改记录:
    1.0 王益明 2020.08.16  初始发布
****************************************************************************/
/*未使用函数版本*/
//uint16 Sqrt(uint32 value)
//{
//    uint32 squareRoot;     /* 平方根，返回时强制转换为uint16 */
//
//    if (value == 0)
//    {
//        return (0);
//    }
//
//    if (value <= 4194304ul)
//    {
//        squareRoot = (value >> 10u) + 63u;
//    }
//    else if (value <= 134217728ul)
//    {
//        squareRoot = (value >> 12u) + 255u;
//    }
//    else
//    {
//        squareRoot = (value >> 14u) + 1023u;
//    }
//
//    squareRoot = (squareRoot + value / squareRoot) >> 1;
//    squareRoot = (squareRoot + value / squareRoot) >> 1;
//    squareRoot = (squareRoot + value / squareRoot) >> 1;
//    squareRoot = (squareRoot + value / squareRoot) >> 1;
//    squareRoot = (squareRoot + value / squareRoot) >> 1;
//
//    return((uint16)squareRoot);
//}


/***********************************************************************
* 函 数 名: Norm()
*
* 功能描述: 求模函数计算
*
* 输入参数1: sint32 In1_32Q14    第一个输入数据
* 输入参数2: sint32 In2_32Q14    第二个输入数据
*
* 返回值:    sint32             两个输入值的平方和再开根号的值
*
* 函数说明:   输入输出数据格式暂定为Q14格式，若更改数据格式需要修改相应的数学运算函数
***********************************************************************/
sint32 Norm(sint32 In1_32Q14, sint32 In2_32Q14)
{
    sint32 In1_2, In2_2;
    In1_2 = _IQ14mpy(In1_32Q14, In1_32Q14);
    In2_2 = _IQ14mpy(In2_32Q14, In2_32Q14);
    return (_IQ14sqrt((In1_2 + In2_2)));
}


/***********************************************************************
* 函 数 名: RCFilter()
*
* 功能描述: 滤波函数计算
*
* 输入参数1: volatile sint16 filt_in         需要进行滤波的数据
* 输入参数2: volatile sint16 filt_lastout    上一次进行滤波计算后的结果
* 输入参数2: volatile sint16 filt_a          数字滤波器迭代系数，Q15
*
* 返回值:    sint16                         滤波器单次迭代后的计算结果
*
* 函数说明:  迭代算法为：Y(k) = a*X(k)+(1-a)*Y(k-1)
*         其中系数a可通过CalcFilterCoef()函数根据截止频率计算得出
***********************************************************************/
/*使用库函数版本*/
sint16 RCFilter(volatile sint16 filt_in, volatile sint16 filt_lastout, volatile sint16 filt_a)
{
    static sint32 s_remain;
    sint32 filt_out, out_temp;
    out_temp = (sint32)filt_a * (sint32)filt_in
             + (IQ15(1) - (sint32)filt_a) * (sint32)filt_lastout + s_remain;
    filt_out = out_temp >> 15;
    s_remain = out_temp - (filt_out << 15);
    return (sint16)filt_out;
}
/*未使用库函数版本*/
//sint16 RCFilter(volatile sint16 filt_in, volatile sint16 filt_lastout, volatile sint16 filt_a)
//{
//    out_temp = (sint32)filt_a * (sint32)filt_in
//             + (IQ15(1) - (sint32)filt_a) * (sint32)filt_lastout + remain_temp;
//    return (sint16)(((sint32)filt_a * (sint32)filt_in
//                  + (IQ15(1) - (sint32)filt_a) * (sint32)filt_lastout) >> 15);
//}

/***********************************************************************
* 函 数 名: CalcFilterCoef()
*
* 功能描述: 数字滤波滤波器迭代系数计算
*
* 输入参数1: volatile sint16 fc   设置的滤波器模拟域截止频率，Q0，单位为Hz，fc<fs
* 输入参数2: volatile sint16 fs   采样频率，Q0，单位为Hz，取值范围1~32767
*
* 返回值:    sint16              根据设置的截止频率计算的滤波器迭代系数a，Q20
*
* 函数说明:  计算公式为：w0_digital = fc * 2pi /128 / (fs / 128)， fs为采样频率，暂定为10000Hz
*                 a = sqrt(3 - cos(w0_digital))*sqrt(1 - cos(w0_digital))
*                     + cos(w0_digital) - 1
*         输入输出数据格式暂定为Q15格式，若更改数据格式需要修改相应的数学运算函数
***********************************************************************/
/*使用库函数版本*/
sint16 CalcFilterCoef(volatile sint16 fc, volatile sint16 fs)
{
    sint32 w0_digital, a_filt;    //均为Q15格式

    //计算w0_digital = fc * 2pi / fs
    w0_digital = _IQ20mpy(IQ20(fc), IQ13(6.283185307));
    w0_digital = _IQ20div(w0_digital, IQ20(fs >> 7));

    //计算cos(w0_digital)
    w0_digital = _IQ20cos(w0_digital);

    //计算a = sqrt(3 - cos(w0_digital))*sqrt(1 - cos(w0_digital))
    //       + cos(w0_digital) - 1
    a_filt = _IQ20mpy((IQ20(3) - w0_digital), (IQ20(1) - w0_digital));
    a_filt = _IQ20sqrt(a_filt);
    a_filt = a_filt + w0_digital - IQ20(1);
    return (sint16)(a_filt >> 5);
}
/*未使用库函数版本*/
//sint16 CalcFilterCoef(volatile sint16 fc, volatile sint16 fs)
//{
//    sint32 w0_digital, a_filt;    //均为Q15格式
//
//    //计算w0_digital = fc * 2pi / fs
//    w0_digital = ((sint32)fc << 15) / fs;
//
//    //计算cos(w0_digital)
//    //由于Cos函数输入32767对应pi，因此上式计算中未乘2pi
//    //由于Cos输出为Q14格式，因此计算出的w0_digital为Q14格式
//    w0_digital = (sint32)Cos(w0_digital);
//
//    //计算a = sqrt(3 - cos(w0_digital))*sqrt(1 - cos(w0_digital))
//    //       + cos(w0_digital) - 1
//    a_filt = ((IQ14(3) - w0_digital) * (IQ14(1) - w0_digital)) >> 13;
//    a_filt = Sqrt(a_filt);
//    a_filt = a_filt + (w0_digital << 1) - IQ15(1);
//    return (sint16)a_filt;
//}


/***********************************************************************
* 函 数 名: Init_Queue()
*
* 功能描述: 队列初始化函数
*
* 输入参数1: Type_queue *Q        队列地址
*
* 返回值:    无
*
* 函数说明:  将队列结构体中的队头和队尾指针清零、队列数据状态变量清零
***********************************************************************/
void Init_Queue(Type_queue *Q)
{
    Q->front = 0;    //队头指针清零
    Q->rear = 0;    //队尾指针清零
    Q->data_status = 0;    //数据状态变量清零
}


/***********************************************************************
* 函 数 名: Write_Queue()
*
* 功能描述: 写入队列数据函数
*
* 输入参数1: Type_queue *Q        队列结构体变量地址
* 输入参数2: sint16 data_write    需要写入的数据，数据类型为16位有符号整型
*
* 返回值:    sint16              如果队列数据已满，则返回1
*                              如果操作成功，则返回0
*
* 函数说明:  先判断队列数据是否已满，再将更新的数据写入队尾
***********************************************************************/
sint16 Write_Queue(Type_queue *Q, sint16 data_write)
{
    if(Q->data_status == QUEUE_SIZE)
    {
        return 1;    //如果队列数据已满，则返回1
    }
    if(Q->data_status == 0)    //若队列中数据为空
    {
        Q->data[Q->rear] = data_write;    //直接将数据写入队尾
    }
    else
    {
        Q->rear = (Q->rear >= (QUEUE_SIZE - 1)) ? 0 : (Q->rear + 1);    //更新队尾指针
        Q->data[Q->rear] = data_write;    //将数据写入队尾
    }
    Q->data_status ++;    //数据状态变量加一
    return 0;    //若无错误，则返回0
}


/***********************************************************************
* 函 数 名: Read_Queue()
*
* 功能描述: 读取队列数据函数
*
* 输入参数1: Type_queue *Q          队列结构体变量地址
* 输入参数2: sint16 *data_update    需要读取的数据，数据类型为16位有符号整型
*
* 返回值:    sint16                如果队列数据已满，则返回1
*                                如果操作成功，则返回0
*
* 函数说明:  先判断队列数据是否为空，再将队头数据读出
***********************************************************************/
sint16 Read_Queue(Type_queue *Q, sint16 *data_update)
{
    if(Q->data_status == 0)
    {
        return 1;    //如果队列数据空，则返回1
    }
    if(Q->data_status == 1)    //若队列中只有一个数据
    {
        *data_update = Q->data[Q->front];    //将队头数据读出
    }
    else
    {
        *data_update = Q->data[Q->front];    //将队头数据读出
        Q->front = (Q->front >= (QUEUE_SIZE - 1)) ? 0 : (Q->front + 1);    //更新队头指针
    }

    Q->data_status --;    //数据状态变量减一

    return 0;    //若无错误，则返回0
}

/***********************************************************************
* 函 数 名: Lookup_Table()
*
* 功能描述: 二分法查表函数计算
*
* 输入参数1: sint16 *fx_Table       需要查询的函数输出值数组地址
* 输入参数2: sint16 *x_Table        需要查询的函数输入值数组地址
* 输入参数3: sint16 length_Table    函数值数组的长度
* 输入参数4: sint16 x_Target        需要查询的函数输入值
*
* 返回值:    sint16                函数查表输出结果
*
* 函数说明:  采用二分法进行查表，再通过线性插值进行结果计算
***********************************************************************/
sint16 Lookup_Table(sint16 *fx_Table, sint16 *x_Table, sint16 length_Table, sint16 x_Target)
{
    sint16 first = 0, last = length_Table - 1, mid;
    sint32 result = 0;
    mid = (first + last) >> 1;
    //若输入值超过查表范围，则直接返回1
    if((x_Target < (*x_Table)) || (x_Target > *(x_Table + length_Table - 1)))
    {
        return 1;
    }
    else
    {
        //通过二分法快速定位到表格中
        while(first < (last - 1))
        {
            if(*(x_Table + mid) > x_Target)
            {
                last = mid;
                mid = (first + last) >> 1;    //确定中间，除以2
            }
            else if(*(x_Table + mid) < x_Target)
            {
                first = mid;
                mid = (first + last) >> 1;
            }
            else
            {
                result = (sint32)(*(fx_Table + mid));
                break;
            }
        }
        //若输入值正好为查表函数输入数组中的值，则直接输出对应函数值
        if(x_Target == *(x_Table + first))
        {
            result = (sint32)(*(fx_Table + first));
        }
        else if(x_Target == *(x_Table + last))
        {
            result = (sint32)(*(fx_Table + last));
        }
        else
        {
            //若输入值处于查表函数输入数组中的两个数之间，则采用线性插值计算结果
            if(!result)
            {
                result = (sint32)(x_Target - *(x_Table + first));
                //使用32位IQ14格式的乘除法，由于使用了一次IQ乘法和一次IQ除法，不影响原有数据格式
                result = _IQ13mpy(result, ((sint32)(*(fx_Table + last) - *(fx_Table + first))));
                result = _IQ13div(result, ((sint32)(*(x_Table + last) - *(x_Table + first))));
                result = result + ((sint32)(*(fx_Table + first)));
            }
        }
    }

    return ((sint16)result);
}

