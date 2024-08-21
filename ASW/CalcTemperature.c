//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: CalcTemperature.c

// 文件版本: 1.0

// 文件描述: 斜坡处理函数（包含16位、32位）

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.11--初始发布
// 1.1--------2020.11.10--增加角度补偿插值
//***************************************************************************

#include "CalcTemperature.h"

#define TEMP_ARRAY (54)
#define RPM_STEP   (14)     // 角度补偿时取的点数
#define RPM_STEP_7kW (15)

static sint16 LookupTableForNTC(
        const sint16 *p_TemperatureTable,
	    const sint16 *p_SampleValueTable,
	    sint16 length_Table,
	    sint16 sampleValue);



const sint16 TemperatureArray[TEMP_ARRAY] = { -5000, -4600, -4200, -3800, -3400, -3000, -2600, -2200, -1800, -1400, -1000, -600, -200, 200, 600, 1000, 1400, 1800, 2200, 2600, 3000, 3400, 3800, 4200, 4600, 5000, 5400, 5800, 6200, 6600, 7000, 7400, 7800, 8200, 8600, 9000, 9400, 9800, 10200, 10600, 11000, 11400, 11800, 12200, 12600, 13000, 13400, 13800, 14200, 14600, 15000, 15400, 15800, 16200 };
const sint16 NTC10K_3960_SampleVaule[TEMP_ARRAY] = { 3405,3403,3399,3394,3388,3380,3370,3357,3342,3323,3300,3273,3240,3202,3157,3105,3047,2980,2905,2823,2733,2636,2532,2423,2309,2192,2072,1952,1832,1713,1598,1486,1378,1275,1178,1086,1000,920,846,777,714,656,602,553,508,467,430,396,364,336,310,286,264,245 };
const sint16 TC255_SampleVaule[TEMP_ARRAY] = { 4070, 4062, 4051, 4038, 4022, 4003, 3979, 3951, 3917, 3878, 3832, 3779, 3719, 3651, 3576, 3493, 3402, 3305, 3202, 3093, 2981, 2865, 2747, 2629, 2512, 2396, 2283, 2174, 2069, 1969, 1874, 1785, 1701, 1622, 1550, 1482, 1420, 1362, 1309, 1260, 1215, 1174, 1137, 1102, 1071, 1042, 1015, 991, 969, 948, 930, 912, 897, 882 };

// 不同速度点对应的角度误差（实际角度-补偿角度）
// 重大实验平台角度补偿
//const sint16 AngleOffset[RPM_STEP] = {1800, 700, -1000, -2500, -3300, -3700, -4200, 4000, 3300, 2600, 1700, 600, -800, -1500};
const sint16 AngleOffset[RPM_STEP] = {1800, 700, -1000, -2500, -3300, -3700, -4200, 4000, 3300, 2600, 1700, 600, -800, -1500};
// 选取的不速度点
//const sint16 SpeedRPM[RPM_STEP] = {3000, 2600, 2200, 1800, 1400, 1000, 600, -600, -1000, -1400, -1800, -2200, -2600, -3000};
const sint16 SpeedRPM[RPM_STEP] = {6000, 5200, 4400, 3600, 2800, 2000, 1200, -600, -1000, -1400, -1800, -2200, -2600, -3000};

// 7kW角度补偿
const sint16 AngleOffset_7kW[RPM_STEP_7kW] = {-1800, -2000, -2000, -2400, -2400, -2400, -2400, -2300, -2100, -2000, -1900, -1800, -1700, -1500, 0};

const sint16 AngleOffset_7kWLoad[RPM_STEP_7kW] = {7500, 7200, 7000, 6500, 6000, 5500, 5000, 4500, 4000, 3500, 3000, 2000, 1000, 0, 0};


const sint16 SpeedRPM_7kW[RPM_STEP_7kW] = {11000, 10500, 10000, 9500, 9000, 8500, 8000, 7500, 7000, 6500, 6000, 5000, 4000, 3000, 2000};


/***********************************************************************
* 函 数 名: CalcTemp_NTC10K_3960()
*
* 功能描述: 通过电压采样值计算温度值（NTC10K_3960）
*
* 输入参数1: sint16 sampleValue    温度传感器ADC采样值
*
* 返回值:   sint16 温度值,单位0.01℃
*
* 函数说明:  温度传感器型号为NTC10K_3960，通过2KΩ电阻上拉至3.3V
***********************************************************************/
sint16 CalcTemp_NTC10K_3960(sint16 sampleValue)
{
	return(LookupTableForNTC(
	    &TemperatureArray[0],
		&NTC10K_3960_SampleVaule[0],
		TEMP_ARRAY,
		sampleValue));
}

/***********************************************************************
* 函 数 名: CalcTemp_TC255
*
* 功能描述: 通过电压采样值计算温度值（TC255）
*
* 输入参数1: sint16 sampleValue    温度传感器ADC采样值
*
* 返回值:   sint16 温度值,单位0.01℃
*
* 函数说明:  1 温度传感器型号为TC255，在驱动板电路上改NTC一端接5V电源另一
*            端通过2KΩ电阻下拉至GND；该信号输入至控制板时，先经过电压跟
*            随器，然后通过两个电阻分压，分压比例为0.5。
*            2 由于采用不常用的电路形式(NTC接电源)，导致温度增加时采样值增
*            加，与常用的NTC查表方向相反，为解决该问题,通过4096-采样值，
*            将增减方向调整为通用的温度采样电路一致。
***********************************************************************/
sint16 CalcTemp_TC255(sint16 sampleValue)
{
	return(LookupTableForNTC(
	    &TemperatureArray[0],
		&TC255_SampleVaule[0],
		TEMP_ARRAY,
		4096-sampleValue));
}

/***********************************************************************
* 函 数 名: CalcAngle_Offset
*
* 功能描述: 通过电压采样值计算温度值（TC255）
*
* 输入参数1: sint16 sampleValue    机械速度
*
* 返回值:   sint16 角度补偿值,
*
* 函数说明:
***********************************************************************/
sint16 CalcAngle_Offset(sint16 sampleValue)
{
    return(LookupTableForNTC(
        &AngleOffset[0],
        &SpeedRPM[0],
        RPM_STEP,
        sampleValue));
}

/***********************************************************************
* 函 数 名: CalcAngle_Offset7kW
*
* 功能描述: 通过电压采样值计算温度值（TC255）
*
* 输入参数1: sint16 sampleValue    机械速度
*
* 返回值:   sint16 角度补偿值,
*
* 函数说明: 针对7kW电机实验平台角度补偿
***********************************************************************/
sint16 CalcAngle_Offset7kW(sint16 sampleValue)
{
    //空载用
//    return(LookupTableForNTC(
//        &AngleOffset_7kW[0],
//        &SpeedRPM_7kW[0],
//        RPM_STEP_7kW,
//        sampleValue));

    //负载用
    return(LookupTableForNTC(
        &AngleOffset_7kWLoad[0],
        &SpeedRPM_7kW[0],
        RPM_STEP_7kW,
        sampleValue));
}

/***********************************************************************
* 函 数 名: LookupTableForNTC()
*
* 功能描述: 根据NTC采样电压查表计算温度
*
* 输入参数1: const sint16 *p_TemperatureTable 温度数组首地址
* 输入参数2: const sint16 *p_SampleValueTable NTC采样电压首地址
* 输入参数3: sint16 length_Table              数组长度
* 输入参数4: sint16 sampleValue               NTC采样电压值
*
* 返回值:    查表输出结果
*
* 函数说明:  采用二分法进行查表，再通过线性插值进行结果计算
***********************************************************************/
static sint16 LookupTableForNTC(
        const sint16 *p_TemperatureTable,
        const sint16 *p_SampleValueTable,
        sint16 length_Table,
        sint16 sampleValue)
{
	sint16 first = 0;
	sint16 last = length_Table - 1;
	sint16 mid;
	sint16 result = 0;

	mid = (first + last) >> 1;

	// 若输入值超过查表范围，返回最大和最小值
	if (sampleValue >= (*p_SampleValueTable))
	{
		result = *p_TemperatureTable;
	}
	else if (sampleValue <= *(p_SampleValueTable + length_Table - 1))
	{
		result = *(p_TemperatureTable + length_Table - 1);
	}
	else
	{
		//通过二分法快速定位到表格中
		while (first < (last - 1))
		{
			if (*(p_SampleValueTable + mid) < sampleValue)
			{
				last = mid;
				mid = (first + last) >> 1;    //确定中间，除以2
			}
			else if (*(p_SampleValueTable + mid) > sampleValue)
			{
				first = mid;
				mid = (first + last) >> 1;
			}
			else
			{
				result = (sint32)(*(p_TemperatureTable + mid));
				break;
			}
		}
		//若输入值正好为查表函数输入数组中的值，则直接输出对应函数值
		if (sampleValue == *(p_SampleValueTable + first))
		{
			result = (sint32)(*(p_TemperatureTable + first));
		}
		else if (sampleValue == *(p_SampleValueTable + last))
		{
			result = (sint32)(*(p_TemperatureTable + last));
		}
		else
		{
			//若输入值处于查表函数输入数组中的两个数之间，则采用线性插值计算结果
			if (!result)
			{
				result = *(p_TemperatureTable + last) + ((sint32)(sampleValue - *(p_SampleValueTable + last))
					* (*(p_TemperatureTable + last) - *(p_TemperatureTable + first))
					/ (*(p_SampleValueTable + last) - *(p_SampleValueTable + first)));
			}
		}
	}

	return ((sint16)result);
}
