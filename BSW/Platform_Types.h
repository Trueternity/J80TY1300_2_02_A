//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Platform_Types.h

// 文件版本: 1.0

// 文件描述: 本文件用于对数据格式进行封装

// 函数列表: 
//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明--2020.08.16--初始发布
//***************************************************************************


#ifndef PLATFORM_TYPES_H
#define PLATFORM_TYPES_H

/* Symbols:             */
#define CPU_TYPE            CPU_TYPE_16
#define CPU_BIT_ORDER       LSB_FIRST
#define CPU_BYTE_ORDER      LOW_BYTE_FIRST

/* Standard type define. */
typedef unsigned short      uint16;
typedef unsigned long       uint32;
typedef unsigned long long  uint64;

typedef signed short        sint16;
typedef signed long         sint32;
typedef signed long long    sint64;

//typedef float               float32;

typedef unsigned char       boolean;

#ifndef FALSE
#define FALSE 0
#endif

#ifndef TRUE
#define TRUE  1
#endif

#endif /* PLATFORM_TYPES_H */
