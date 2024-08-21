//***************************************************************************
// 重庆轻足迹电子有限公司 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Filter.c

// 文件版本: 1.0

// 文件描述: 滤波处理函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.15--初始发布
//***************************************************************************

#include "Filter.h"

void InitRC16Filter(
		RC16Filter_Typedef *p_sRCFilter,
		sint16 a)                           // IQ14
{
	if ((a > 0) && (a <= 16384))
	{
		p_sRCFilter->a = a;
	}
	else
	{
		p_sRCFilter->a = 16384;
	}

	p_sRCFilter->y = 0;
	p_sRCFilter->r = 0;
}

void RC16Filter(
		RC16Filter_Typedef *p_sRCFilter,
		sint16 input)
{
	sint32 y = p_sRCFilter->y;
	sint16 a = p_sRCFilter->a;

    y = (sint32)input * a + (sint32)y*(16384 - a) + (sint32)p_sRCFilter->r;

    p_sRCFilter->y = (sint16)(y >> 14);
    p_sRCFilter->r = (sint16)(y - ((sint32)p_sRCFilter->y << 14));
    p_sRCFilter->x = input;
}

