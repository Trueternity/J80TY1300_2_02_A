//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: CalcSpeed.c

// 文件版本: 1.0

// 文件描述: 输入位置信息，计算转速

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.11--初始发布
//***************************************************************************

#include "Queue.h"

#define LENGTH_POSARRAY  (11)   // 位置数组长度

static Queue_STRUCT s_PosQueue;
static sint16       s_PosArray[LENGTH_POSARRAY] = {0};
static uint16       s_ResolverPoles = 4;
static uint16       s_PrevPos = 0;

/************************************************************************
 * 函  数  名:  void ResetSpeedCalc
 *
 * 函数说明:  复位转速计算，对内部的队列数据等进行清理；在初始化、停止转速计算
 *            后重新启动时调用
 *
 * 输入参数1: uint16 ResolverPoles  旋变极对数
 *
 * 返回值: 无
 *
 * 函数说明:
***********************************************************************/
void ResetSpeedCalc(uint16 ResolverPoles)
{
	uint16 i = 0;

	for (i = 0; i < LENGTH_POSARRAY; i++)
	{
		s_PosArray[i] = 0;
	}

	s_PrevPos = 0;

	InitQueue(&s_PosQueue, s_PosArray, LENGTH_POSARRAY);

	if (ResolverPoles > 0)
	{
		s_ResolverPoles = ResolverPoles;
	}
}

/***********************************************************************
 * 函  数  名:  void CalcSpeed
 *
 * 函数说明:  根据给定的位置数据进行转速计算，1ms调用一次，中途如暂停计算重新启
 *            动前务必调用ResetSpeedCalc函数一次
 *
 * 输入参数:  sint16 Position 当前位置传感器的电角度值, 16位有效数据
 *
 * 返回值:    sint32  当前转速（单位rpm，未标幺化）
 *
 * 函数说明:  1 输入的位置信息进行存储时直接覆盖最早的一条 信息，因此数组
 *              长度在实际需要的数组长度上加1；
 *            2 短周期间隔时间1ms，最高转速27466rpm，最低转速0.9rpm；
 *            3 长周期间隔时间10ms，最高转速2746.6rpm，最低转速0.09rpm；
 *            4 首先计算短周期时间内的位置变动，小于3000时采用长周期时间
 *              的计算值，反之使用短时间周期的计算值；
 *            5 使用过程中需要关注从+转-的连续性处理。
***********************************************************************/
sint32  CalcSpeed(sint16 Position)
{
	sint16 *pShortTimePosAddr = s_PosQueue.phead;
	sint16 PrevPos_LongTime   = 0;
	sint16 PrevPos_ShortTime  = 0;
	sint32 Speed_Longtime     = 0;
	sint32 Speed_ShortTime    = 0;
	sint32 Speed = 0;
	sint32 DeltaPos = 0;
	sint32 DeltaPosAbs = 0;

	// 当位置数据已经填满数组空间，开始转速计算
	if (PosQueueAddElem(&s_PosQueue, Position) >= s_PosQueue.length)
	{
		// 长时间间隔的位置数据：10ms
		PrevPos_LongTime = *s_PosQueue.phead;
		// 短时间间隔的位置数据：1ms
		PrevPos_ShortTime = s_PrevPos;

		// 计算1ms间隔的位置差值
		DeltaPos = Position - PrevPos_ShortTime;
		// 处理正负跳变，获取真实的位置差值数据
		if (DeltaPos > 32768)
		{
			DeltaPos = (sint32)-65536 + DeltaPos;
		}
		else if (DeltaPos < -32768)
		{
			DeltaPos = (sint32)65536 + DeltaPos;
		}
		// 获取位置差值绝对值，在该值大于3000时采用短时差值计算，反之采用长时差值计算
		DeltaPosAbs = DeltaPos < 0 ? -DeltaPos : DeltaPos;

		if (DeltaPosAbs > 3000)
		{
			// 计算短时转速
			Speed_ShortTime = ((sint32)DeltaPos * 60000) >> 16; // (DeltaPos /65536) *1000 *60
			Speed = Speed_ShortTime / s_ResolverPoles;
		}
		else
		{
			// 处理正负跳变，获取真实的位置差值数据
			DeltaPos = Position - PrevPos_LongTime;

	        // 处理正负跳变，获取真实的位置差值数据
	        if (DeltaPos > 32768)
	        {
	            DeltaPos = (sint32)-65536 + DeltaPos;
	        }
	        else if (DeltaPos < -32768)
	        {
	            DeltaPos = (sint32)65536 + DeltaPos;
	        }

			// 计算长时转速
			Speed_Longtime = ((sint32)DeltaPos * 6000) >> 16;
			Speed = Speed_Longtime / s_ResolverPoles;
		}
	}
	// 当位置数据未填满数组空间，转速为0
	else
	{
		Speed = 0;
	}

	s_PrevPos = Position;
	
	return(Speed);
}
