//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Queue.c

// 文件版本: 1.0

// 文件描述: 队列函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--王益明-2020.10.11--初始发布
//***************************************************************************

#include "Queue.h"

/******************************************************************************
 * 函  数  名:  InitQueue
 *
 * 函数说明:  对输入参数指向的队列进行初始化，队列元素清零，队列尾指针和首指针指向队
 *            列的最后一个数据，设置队列长度，将队列有效元素个数清零
 *
 * 输入参数1:  Queue_STRUCT  *p_Queue 指向待初始化队列的结构体变量指针
 * 输入参数2:  const sint16  *p_data  数据元素队列首指针，该指针将赋值给队列元素指针
 * 输入参数3:  uint16        length   数据元素队列长度，指定元素队列的长度
 *
 * 返回值: 无
 *
 * 函数说明: 
***********************************************************************/
void InitQueue(Queue_STRUCT *p_Queue,
		       const sint16 *p_data,
			   uint16       length)
{
   	uint16 i = 0;

    // 为队列赋首地址
	p_Queue->pQueueData = (sint16 *)p_data;

    // 队列数据清零 
    for (i=0; i<length; i++) {
    	*(p_Queue->pQueueData+i) = 0;
    }

    // 对头、队尾指针均指向首地址 
    p_Queue->prear  = p_Queue->pQueueData;
    p_Queue->phead  = p_Queue->pQueueData;
    p_Queue->length = length;

    // 队列元素数量清零 
    p_Queue->number = 0;
}

/******************************************************************************
 * 函  数  名:  PosQueueAddElem
 *
 * 函数说明:  这是为位置队列专门做的功能，每次添加一个数据覆盖之前最早的数据
 *
 * 输入参数1: Queue_STRUCT  *p_Queue     指向待加入数据的队列的结构体变量指针
 * 输入参数2: sint16        PositionData 待加入的位置数据  (不是队列的位置 是旋变的位置信息)
 *
 * 返回参数:  uint16 队列中元素数量
 *
 * 函数说明: 
***********************************************************************/
uint16 PosQueueAddElem(Queue_STRUCT *p_Queue,
	                   sint16       PositionData)
{
	sint16 headNumb = p_Queue->phead - p_Queue->pQueueData;
	sint16 rearNumb = p_Queue->prear - p_Queue->pQueueData;
	sint16 elemNumb = p_Queue->number;    //有效元素个数
	sint16 length   = p_Queue->length;    //队列长度

	*p_Queue->phead = PositionData;
	headNumb++;
	rearNumb++;
	elemNumb++;

	if (elemNumb >= length)
	{
		elemNumb = length;

		if (headNumb >= length)
		{
			p_Queue->phead = p_Queue->pQueueData + headNumb - length;
		}
		else
		{
			p_Queue->phead = p_Queue->pQueueData + headNumb;
		}

		p_Queue->prear = p_Queue->phead;
	}
	else
	{
		p_Queue->phead = p_Queue->phead + 1;
	}

	p_Queue->number = elemNumb;

	return elemNumb;
}

/******************************************************************************
 * 函  数  名:  AddQueue
 *
 * 函数说明:  将指定的数据长度加入到队列中
 *
 * 输入参数1: Queue_STRUCT  *p_Queue 指向待加入数据的队列的结构体变量指针
 * 输入参数2: sint16        *p_data  待加入的数据队列首地址
 * 输入参数3: uint16        length   待加入的数据元素长度
 *
 * 返回参数:  队列添加数据返回结果
 *            = TRUE： 队列添加数据成功
 *            = FALSE：队列添加数据失败(队列空位数量小于待删除长度)
 *
 * 函数说明: 
***********************************************************************/
boolean AddQueue(Queue_STRUCT *p_Queue,
		         sint16       *p_data,
			     uint16       length)
{
   	boolean b_AddSts = TRUE;
    uint16  i        = 0;
    sint16  headNumb = p_Queue->phead - p_Queue->pQueueData;

	/* 待加入的数据长度小于等于队列空位时，将队列数据加入 */
    if ((p_Queue->length - p_Queue->number) >= length)
    {
        for (i=0; i<length; i++)
        {
        	*(p_Queue->pQueueData + ((headNumb+i)%p_Queue->length)) = *(p_data +i);
        }

        p_Queue->phead  = p_Queue->pQueueData + ((headNumb+length)%p_Queue->length);
        p_Queue->number = p_Queue->number + length;
    }
	/* 待加入的数据长度大于队列空位时，队列数据不能加入，返回错误状态 */
    else
    {
        b_AddSts = FALSE;
    }

    return b_AddSts;
}

/******************************************************************************
 * 函  数  名:  boolean SubQueue
 *
 * 函数说明:  从队列中取出指定的数据长度，并加入到指定数据块中
 *
 * 输入参数1: Queue_STRUCT *p_Queue 指向待取出数据的队列结构体变量指针
 * 输入参数2: sint16       *p_data  待取出存放的数据队列首地址
 * 输入参数3: uint16       length   待取出的数据元素数量
 *
 * 返回参数:  队列删除数据返回结果
 *            = TRUE： 队列删除数据成功
 *            = FALSE：队列删除数据失败(队列元素数量小于待删除长度)
 *
 * 函数说明: 
***********************************************************************/
boolean SubQueue(Queue_STRUCT *p_Queue,
		         sint16       *p_data,
			     uint16       length)
{
	boolean b_SubSts = TRUE;
    uint16  i        = 0;
    sint16  rearNumb = p_Queue->prear - p_Queue->pQueueData;

	/* 待删除的数据长度小于等于队列元素数量时，将队列数据删除 */
    if (p_Queue->number >= length)
    {
        for (i=0; i<length; i++)
        {
        	*(p_data +i) = *(p_Queue->pQueueData + ((rearNumb+i)%p_Queue->length));
        }

        p_Queue->prear  = p_Queue->pQueueData + ((rearNumb+length)%p_Queue->length);
        p_Queue->number = p_Queue->number - length;
    }
	/* 待加入的数据长度大于队列元素数量时，队列数据不能删除，返回错误状态 */
    else
    {
		b_SubSts = FALSE;
    }

    return b_SubSts;
}
