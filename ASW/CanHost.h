/*
 * CanHost.h
 *
 *  Created on: 2020年11月9日
 *      Author: 12437
 */

#ifndef ASW_CANHOST_H_
#define ASW_CANHOST_H_

#include "GlobalVarible.h"
#include "DSP281x_Device.h"
#include "Platform_Types.h"
#include "CAN.h"

typedef struct SEND_CanData{         //发送实时数据

    uint16  Pos_Rslv;               //旋变位置
    uint16  Pos_Est;                //估算位置
    uint16  Curr_Vphase;            //V相电流
    uint16  Curr_Wphase;            //W相电流
    uint16  WorkState;              //工作状态
    uint16  FaultState;             //错误状态
    uint16  Speed_Mot;              //电机速度
    uint16  Id;                     //直轴电流
    uint16  Iq;                     //交轴电流

} Tx_CanData;

void SendHost_CAN(Tx_CanData *Data);
#endif /* ASW_CANHOST_H_ */
