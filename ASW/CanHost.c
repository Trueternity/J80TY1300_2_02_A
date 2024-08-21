/*
 * CanHost.c
 *
 *  Created on: 2020Äê11ÔÂ9ÈÕ
 *      Author: 12437
 */
#include "CanHost.h"

void SendHost_CAN(Tx_CanData *Data)
{
    uint16 SendArray[20];

    SendArray[0] = Data->Pos_Rslv;
    SendArray[1] = Data->Pos_Est;
    SendArray[2] = Data->Curr_Vphase;
    SendArray[3] = Data->Curr_Wphase;
//    SendArray[4] = (Data->FaultState << 4) + Data->WorkState;
//    SendArray[5] = Data->Speed_Mot;
//    SendArray[6] = Data->Id;
//    SendArray[7] = Data->Iq;

    SendMessage(0x103, 16,SendArray[0], SendArray[1],
                SendArray[2], SendArray[3]);


//    SendMessage(0x100, 16,SendArray[0], SendArray[1],
//                SendArray[2], SendArray[3]);

//    SendMessage(0x101, 17,SendArray[4], SendArray[5],
//                SendArray[6],SendArray[7]);


}



