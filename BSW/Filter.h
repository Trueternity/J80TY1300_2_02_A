//***************************************************************************
// 重庆轻足迹电子有限公司 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Filter.h

// 文件版本: 1.0

// 文件描述: 滤波处理函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.15--初始发布
//***************************************************************************

#include "Platform_Types.h"

#ifndef FILTER_H_
#define FILTER_H_

typedef struct RCFilter_Typedef {
    sint16 x;
    sint16 y;
    sint16 a;
    sint16 r;
} RC16Filter_Typedef;

#define RC16Filter_DEFAULTS {0,\
                             0,\
                             0,\
                             0,\
                               } //输出化参数

void InitRC16Filter(
		RC16Filter_Typedef *p_sRCFilter,
		sint16 a);                          // IQ14

void RC16Filter(
		RC16Filter_Typedef *p_sRCFilter,
		sint16 input);



#endif /* FILTER_H_ */
