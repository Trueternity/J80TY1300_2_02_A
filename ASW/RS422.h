/*----------------------------------------------------------------------------
 * 文件名：SCI_RS422.h
 * 当前版本: V1.0
 * 创建日期: 2020年09月11日15:00 V1.00
 * 创建人: xdx
 * 修 改 人:
 * 日    期:
 * 修改内容：
 ---------------------------------------------------------------------------*/

#ifndef ASW_RS422_V7_H_
#define ASW_RS422_V7_H_

#include "DSP281x_Device.h"
#include "Platform_Types.h"
#include "SCI.h"
#include "ACR.h"
#include "GlobalVarible.h"
#include "StateMachine.h"


typedef struct SEND_Data{         //发送实时数据

    sint16  Iddata;               //dq电流
    sint16  Iqdata;
    sint16  Real_Speed;           //实时转速
    sint16  Est_Speed;            //估计转速
    sint16  Vdata;                //母线电压
    sint16  Cdata;                //母线电流
    sint16  Tempdata;             //温度

    sint16  Fault_Type;            //错误类型
    sint16  Fault_Data;

    sint16  Rdata;                  //电阻、电感和磁链
    sint16  Ldata;
    sint16  Fluxdata;

} Tx_Data;


void SendHost_Parameter(Tx_Data *Parameter);
void SendHost_Fault(Tx_Data *Fault);
void SendHost_Data(Tx_Data *Data);
void SendHost_DataV8(Tx_Data *Data);

void ReceiveHostA(sint16 DataA);
void ReceiveHostB(sint16 DataB);

void StartCommond(void);
void StopCommond(void);
void SpeedCommond(sint16 DataH);
void IF_Commond(sint16 DataH,sint16 DataL);
void ParaLearnCommond(void);
void IF_SwitchCommond(uint16 Shift);
void DataChange(uint16 cmd, sint16 DataH, sint16 DataL);
void RS422Work(void);
uint16 Cal_CRC(uint16 *ptr, uint16 len);

extern STATEMACHINE_TEST StateTest;
extern sint16 Uq;
extern sint16 Angle_VF;
extern sint16 Angle_Step;
extern sint16 m_UdFeed;//D轴前馈量
extern uint16 iscA;
extern uint16 iscB;
extern uint16 SendArray[60];
//*************************************//
//extern PROTOCALFLAG_STRUCT Protocal_Swich;

#endif /* ASW_RS422_V7_H_ */

