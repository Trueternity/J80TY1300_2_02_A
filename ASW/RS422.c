//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: RS422.c

// 文件版本: 1.4

// 文件描述: 配合上位机的应用层程序，上位机版本V5

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--xdx-2020.9.11--初始发布
// 1.1--xdx-2020.9.15--正式版上位机程序添加
// 1.2--xdx-2020.9.18--接收数据添加状态机判断，添加CRC校验
// 1.3--xdx-2020.9.27--CRC修改为校验和取低八位，添加变量修改函数
// 1.4--xdx-2020.10.12--更改文档注释规范
// 1.5--xdx-2020.11.26--修改对应V8.0版本上位机通信协议，添加一个故障显示
//***************************************************************************
#include <RS422.h>
#include "GlobalVarible.h"
int i= 0;
uint16 iscA = 0;
uint16 iscB = 0;
uint16 SendArray[60] = {0};
#if DEBUG_EN
uint16 RevArray[RECORDLENTH] = {0};
uint16 RevArray2[RECORDLENTH] = {0};
uint16 RevArray3[RECORDLENTH] = {0};
uint16 RevArray4[RECORDLENTH] = {0};
uint16 RevArray5[RECORDLENTH] = {0};
uint16 RevArray6[RECORDLENTH] = {0};
#endif
//uint16 ReceiveArrayA[35] = {0};
uint16 Loop_Cnt = 0;
extern sint16 SpeedRef_Temp;
uint16 FrameError = 0;
uint16 FrameError2 = 0;
uint16 FrameLastA = 0;
uint16 FrameLastB = 0;
extern int16 UDC_Temp;
extern uint16 RS422_FLAG;
extern sint16 g_AsrOutMax;
extern uint16 g_k_Curr_SmpToPU; //电流采样转化为标幺的系数
extern uint16 POWER_LIM_FLAG;
//extern sint16 test0003;
//extern sint16 test0004;
extern uint16 in_1;
extern uint16 in_2;
extern uint16 in_3;
extern uint16 in_4;
//extern uint16 idc_flag_gj001;
//extern uint32 g_k_RIbase_Smp2PU;
//extern sint16 ACPower;
//extern uint16 SmoVS_temp;
//uint16 CRCDataH = 0;
#if DEBUG_EN
uint16 ReadWriteFlag = 0;
#endif
/***********************************************************************
* 函 数 名: Cal_CRC()
*
* 功能描述: CRC校验
*
* 输入参数1: uint16 *ptr 数组地址首地址
*
* 输入参数2: uint16 len  数组长度
*
* 返回值:   uint16 CRC校验字符
*
* 函数说明:  校验和，取低八位
***********************************************************************/
uint16 Cal_CRC(uint16 *ptr, uint16 len)
{
    uint16  crc = 0x00;
    while (len)
    {
        len = len-1;
        crc = crc + *(ptr + len);
    }
    return (crc & 0x00FF);
}

/***********************************************************************
* 函 数 名: SendHost_Data()
*
* 功能描述: SCI发送数据实时信息
*
* 输入参数1: Tx_Data *Data 需要发送的参数结构体地址
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void SendHost_Data(Tx_Data *Data)
{
    uint16 i = 0;
    uint16 CRCData = 0x00;  //CRCData
#if DEBUG_EN
    static uint16 RecordReadCnt = 0;
#endif
#if DEBUG_EN
    if(Protocal_Swich.b_ProtocalSwichEn == 0)
    {
#endif
        iscA = 1;
        iscB = 1;
        SendArray[0] = 0x55;    //0x55  0xAA：报文头，两字节
        SendArray[1] = 0xAA;
        Loop_Cnt++;
        if(Loop_Cnt>255)
        {
            Loop_Cnt = 0;
        }
        SendArray[2] = Loop_Cnt;    //包计数
        SendArray[3] = 0x01;        //包类型
        SendArray[4] = 0x01;        //状态切换字

        SendArray[5] = Motor_Number;                        //设备识别反馈；

        if(EEreadfinish==0)
        {
          SendArray[6] = errors1;                             //故障字1
          SendArray[7] = errors2;                             //故障字2
        }
        else
        {
          SendArray[6] = StoreFault[0];                             //故障字1
          SendArray[7] = StoreFault[1];                             //故障字2
        }
        errors1 &= 0xFFFD;     //清周期BIT故障
        errors1 &= 0xFFBF;       //清严重故障位

        SendArray[8] = Idc_up;                        //母线电流
        SendArray[9] = ia_up;                         //A相电流
        SendArray[10] = ib_up;                        //B相电流
        SendArray[11] = ic_up;                        //C相电流

        if(PLL.PllESpeed_M<0)
        {
            PLL.PllESpeed_M = 0;
        }

        SendArray[12] = ((PLL.PllESpeed_M)>>8) & 0x00FF;        //转速
        SendArray[13] = (PLL.PllESpeed_M) & 0x00FF;

        SendArray[14] = GpioDataRegs.GPBDAT.bit.GPIOB1;
        SendArray[15] = UDC_Temp>>1;                              //母线电压

        SendArray[16] = (temp_control_up & 0xFF00)>>8;             //控制器温度
        SendArray[17] = temp_control_up& 0x00FF;

        SendArray[18] = (AdcSampVal.IaMeasOffset & 0xFF00)>>8;               //电机温度
        SendArray[19] = (AdcSampVal.IaMeasOffset) & 0x00FF;


        SendArray[20] = (AdcSampVal.IcMeasOffset & 0xFF00)>>8;               //电机温度
        SendArray[21] = (AdcSampVal.IcMeasOffset) & 0x00FF;

        SendArray[22] = 0x41;
        SendArray[23] = 0x02;

        SendArray[24] = 26;
        SendArray[25] = 10;
        SendArray[26] = 22;

        for(i=0;i<27;i++)
        {
             CRCData += SendArray[i];
         }
         CRCData = ~CRCData;
         CRCData += 1;
         SendArray[27] = CRCData & 0x00FF;       //CRCData
#if DEBUG_EN
    }
    else
    {
        SendArray[0] = 0x55;    //0x55  0xAA：报文头，两字节
        SendArray[1] = 0xAA;
        Loop_Cnt++;
        if(Loop_Cnt>255)
        {
            Loop_Cnt = 0;
        }
        SendArray[2] = Loop_Cnt;    //包计数
//*************************下发参数使能标识*******************//
        if(Protocal_Swich.b_ParameterSetEn == 1)
        {
            SendArray[3] = 0x02;        //下发参数使能标识
        }
        else
        {
            SendArray[3] = 0x01;        //下发参数使能标识
        }
//**********************************************************//
//*************************RLload有效标识*******************//
        if(Protocal_Swich.b_LRloadEn == 1)
        {
            SendArray[4] = 0x02;        //RLload有效标识
        }
        else
        {
            SendArray[4] = 0x01;        //RLload有效标识
        }
//**********************************************************//
        SendArray[5] = IF_CURRENT;                        //启动电流反馈；
        SendArray[6] = errors1;                             //故障字1
        SendArray[7] = errors2;                             //故障字2
        errors1 &= 0xFFFD;     //清周期BIT故障
        errors1 &= 0xFFBF;       //清严重故障位

        SendArray[8] = Idc_up;                        //母线电流
        SendArray[9] = ia_up;                         //A相电流
        SendArray[10] = ib_up;                        //B相电流
        SendArray[11] = ic_up;                        //C相电流

        if(PLL.PllESpeed_M<0)
        {
            PLL.PllESpeed_M = 0;
        }

        SendArray[12] = ((PLL.PllESpeed_M)>>8) & 0x00FF;        //转速
        SendArray[13] = (PLL.PllESpeed_M) & 0x00FF;

        SendArray[14] = 0;
        SendArray[15] = UDC_Temp>>1;                              //母线电压

        SendArray[16] = (temp_control_up & 0xFF00)>>8;             //控制器温度
        SendArray[17] = temp_control_up& 0x00FF;

        SendArray[18] = (temp_motor_up & 0xFF00)>>8;               //电机温度
        SendArray[19] = (temp_motor_up) & 0x00FF;
//***********************电流环PI参数上传***************************//
        SendArray[20] = ((AcrPI_Q.ACR_Kp)>>8) & 0x00FF;
        SendArray[21] = AcrPI_Q.ACR_Kp & 0x00FF;
        SendArray[22] = ((AcrPI_Q.ACR_Ki)>>8) & 0x00FF;
        SendArray[23] = AcrPI_Q.ACR_Ki & 0x00FF;
//*****************************************************************//
//***********************速度环PI参数上传***************************//
        SendArray[24] = ((AsrPI.ASR_Kp)>>8) & 0x00FF;
        SendArray[25] = AsrPI.ASR_Kp & 0x00FF;
        SendArray[26] = ((AsrPI.ASR_Ki)>>8) & 0x00FF;
        SendArray[27] = AsrPI.ASR_Ki & 0x00FF;
//*****************************************************************//
//***********************锁相环PI参数上传***************************//
        SendArray[28] = ((PLL.PLL_Kp)>>8) & 0x00FF;
        SendArray[29] = PLL.PLL_Kp & 0x00FF;
        SendArray[30] = ((PLL.PLL_Ki)>>8) & 0x00FF;
        SendArray[31] = PLL.PLL_Ki & 0x00FF;
//*****************************************************************//
//***********************电流标定参数上传***************************//
        SendArray[32] = ((ProtocalParRev422.RecordFinish)>>8) & 0x00FF;
        SendArray[33] =  ProtocalParRev422.RecordFinish & 0x00FF;
//*****************************************************************//
//***********************滑模电标定参数上传***************************//
        SendArray[34] = ((SMO.Smo_F)>>8) & 0x00FF;
        SendArray[35] =  SMO.Smo_F & 0x00FF;
        SendArray[36] = ((SMO.Smo_G)>>8) & 0x00FF;
        SendArray[37] =  SMO.Smo_G & 0x00FF;
        SendArray[38] = ((SMO.Smo_Ksw)>>8) & 0x00FF;
        SendArray[39] =  SMO.Smo_Ksw & 0x00FF;
        SendArray[40] = ((SMO.SmoVol_fc)>>8) & 0x00FF;
        SendArray[41] =  SMO.SmoVol_fc & 0x00FF;
//*****************************************************************//
//***********************过程参数上传******************************//
        if((ReadWriteFlag == 1) && (ProtocalParRev422.RecordFinish!=0))
        {
            if(ProtocalParRev422.RecordFinish == 0x01)
            {
                SendArray[42] = (RevArray[RecordReadCnt]>>8) & 0x00FF;
                SendArray[43] = (RevArray[RecordReadCnt]) & 0x00FF;
                SendArray[44] = (RevArray2[RecordReadCnt]>>8) & 0x00FF;
                SendArray[45] = (RevArray2[RecordReadCnt]) & 0x00FF;
                SendArray[46] = (RevArray3[RecordReadCnt]>>8) & 0x00FF;
                SendArray[47] = (RevArray3[RecordReadCnt]) & 0x00FF;
                SendArray[48] = (RevArray4[RecordReadCnt]>>8) & 0x00FF;
                SendArray[49] = (RevArray4[RecordReadCnt]) & 0x00FF;
                SendArray[50] = (RevArray5[RecordReadCnt]>>8) & 0x00FF;
                SendArray[51] = (RevArray5[RecordReadCnt]) & 0x00FF;
                SendArray[52] = (RevArray6[RecordReadCnt]>>8) & 0x00FF;
                SendArray[53] = (RevArray6[RecordReadCnt]) & 0x00FF;
                RecordReadCnt++;
            }
            else if(ProtocalParRev422.RecordFinish == 0x02)
            {
                SendArray[54] = (RevArray[RecordReadCnt]>>8) & 0x00FF;
                SendArray[55] = (RevArray[RecordReadCnt]) & 0x00FF;
                RecordReadCnt++;
            }
            else{}

            if(RecordReadCnt >= RECORDLENTH)
            {
                ProtocalParRev422.RecordFinish = 0;
                RecordReadCnt = 0;
                ReadWriteFlag = 0;
            }
        }
        else
        {
            SendArray[42] = ((AcrPI_D.I_Ref)>>8) & 0x00FF;
            SendArray[43] =   AcrPI_D.I_Ref & 0x00FF;
            SendArray[44] = ((AcrPI_D.I_Fdb)>>8) & 0x00FF;
            SendArray[45] =   AcrPI_D.I_Fdb & 0x00FF;
            SendArray[46] = ((in_1)>>8) & 0x00FF;
            SendArray[47] =   in_1 & 0x00FF;
  //          SendArray[46] = ((AngleAdd_test)>>8) & 0x00FF;
  //          SendArray[47] =   AngleAdd_test & 0x00FF;
            SendArray[48] = ((AcrPI_Q.I_Ref)>>8) & 0x00FF;
            SendArray[49] =   AcrPI_Q.I_Ref & 0x00FF;
//            SendArray[50] = ((AcrPI_Q.I_Ref)>>8) & 0x00FF;
//            SendArray[51] =   AcrPI_Q.I_Ref & 0x00FF;
//            SendArray[52] = ((AcrPI_Q.I_Fdb)>>8) & 0x00FF;
//            SendArray[53] =   AcrPI_Q.I_Fdb & 0x00FF;
              SendArray[50] = ((AdcSampVal.IaRead)>>8) & 0x00FF;
              SendArray[51] =   AdcSampVal.IaRead & 0x00FF;
              SendArray[52] = ((AdcSampVal.IcRead)>>8) & 0x00FF;
              SendArray[53] =   AdcSampVal.IcRead & 0x00FF;
              SendArray[54] = ((g_AngleDiff)>>8) & 0x00FF;
              SendArray[55] =   g_AngleDiff & 0x00FF;
//            SendArray[54] = ((g_k_RIbase_Smp2PU)>>8) & 0x00FF;
//            SendArray[55] =   g_k_RIbase_Smp2PU & 0x00FF;


//                        SendArray[42] = ((AcrPI_Q.ACR_IntgErr)>>8) & 0x00FF;
//                        SendArray[43] =   AcrPI_Q.ACR_IntgErr & 0x00FF;
//                        SendArray[44] = ((AcrPI_D.ACR_IntgErr)>>8) & 0x00FF;
//                        SendArray[45] =   AcrPI_D.ACR_IntgErr & 0x00FF;
//                        SendArray[46] = ((Us.Q)>>8) & 0x00FF;
//                        SendArray[47] =   Us.Q & 0x00FF;
//                        SendArray[48] = ((Us.D)>>8) & 0x00FF;
//                        SendArray[49] =   Us.D & 0x00FF;
//                        SendArray[50] = ((AcrPI_Q.ACR_Ui)>>8) & 0x00FF;
//                        SendArray[51] =   AcrPI_Q.ACR_Ui & 0x00FF;
//                        SendArray[52] = ((AcrPI_D.ACR_Ui)>>8) & 0x00FF;
//                        SendArray[53] =   AcrPI_D.ACR_Ui & 0x00FF;
//                        SendArray[54] = ((g_AngleDiff)>>8) & 0x00FF;
//                        SendArray[55] =   g_AngleDiff & 0x00FF;
        }

        SendArray[56] =   Motor_Number;//设备识别号反馈
        SendArray[57] =   0x02;//修订次数设备识别号反馈


        for(i=0;i<58;i++)
        {
             CRCData += SendArray[i];
         }
         CRCData = ~CRCData;
         CRCData += 1;
         SendArray[58] = (CRCData>>8) & 0x00FF;       //CRCData
         SendArray[59] = CRCData & 0x00FF;       //CRCData
    }
#endif

}
/***********************************************************************
* 函 数 名: ReceiveHost()
*
* 功能描述: SCI从上位机收到的一个字节信息处理
*
* 输入参数1: sint16 Data 从上位机收到的一个字节
*
* 返回值:   无
*
* 函数说明:  收到数据后进行判断，采用简单状态机对每一位判断，符合要求后进行对应接口处理
***********************************************************************/

void ReceiveHostA(sint16 DataA)
{
      static uint16 i = 0;                //全局变量
      static uint16 SciState = 0;
      static uint16 ReceiveArrayA[35] = {0};
      static uint16 EEW_Cnt1 = 0;
      static uint16 ErrRead_cnt_422 = 0;
      uint16 j = 0;
      uint16 CRCData0 = 0;
      uint16 CRCData = 0;
#if DEBUG_EN
      uint16 CRCDataH = 0;
      uint16 CRCDataL = 0;
#endif
      DataA = DataA & 0x00FF;
#if DEBUG_EN
      if(Protocal_Swich.b_ProtocalSwichEn == 0)
      {
#endif
          if(SciState == 0)
          {
              if(DataA == 0x55)            // 接收到帧头第一个数据
              {
                  SciState = 1;
                  ReceiveArrayA[0] = DataA;
              }
              else
              {
                  SciState = 0;           // 状态机复位
              }
          }
          else if(SciState == 1)
          {
              if(DataA == 0xAA)            // 接收到帧头第二个数据
              {
                  SciState = 2;
                  i = 2;
                  ReceiveArrayA[1] = DataA;
              }
              else
              {
                  SciState = 0;           // 状态机复位
              }
          }
          else if(SciState == 2)
          {
              ReceiveArrayA[i] = DataA;
              if(i == 11)    //接收到的数据为 应收长度-1（差一位CRC）
              {
                  SciState = 3;
              }
              i++;
          }
          else if(SciState == 3)
          {
              ReceiveArrayA[12] = DataA;
              for(j=0;j<12;j++)
              {
                  CRCData0 += ReceiveArrayA[j];
              }
              CRCData0 =~CRCData0;
              CRCData0 += 1;
              CRCData = CRCData0&0xFF;
              if(((ReceiveArrayA[3]==0x01)||(ReceiveArrayA[3]==0x02)||(ReceiveArrayA[3]==0x2B))&&
                ((ReceiveArrayA[4]==0x01)||(ReceiveArrayA[4]==0x02)||(ReceiveArrayA[4]==0x03)||(ReceiveArrayA[4]==0x1A))&&
              ((ReceiveArrayA[5]== 0x01)||(ReceiveArrayA[5]== 0x02)||(ReceiveArrayA[5]== 0x03)||(ReceiveArrayA[5]== 0x04)||(ReceiveArrayA[5]== 0x05)||
              (ReceiveArrayA[5]== 0x06)||(ReceiveArrayA[5]== 0x07)||(ReceiveArrayA[5]== 0x08))&&
              ((ReceiveArrayA[8]==0x00)||(ReceiveArrayA[8]==0x03)||(ReceiveArrayA[8]==0x05)||(ReceiveArrayA[8]==0x06)))
              {

                 if((ReceiveArrayA[4] == 0x03)&&(FrameLastA != 0x02))
                 {
                        FrameError = 1;
                 }
                 else if((ReceiveArrayA[5]==0x07)&&(ReceiveArrayA[8]==0x05))
                 {
                        FrameError = 1;
                 }
                 else if((ReceiveArrayA[5]==0x08)&&(ReceiveArrayA[8]==0x05))
                 {
                        FrameError = 1;
                 }
                 else
                 {
                     FrameError = 0;
                 }
              }
              else
              {
                 FrameError = 1;
              }

              if((DataA == CRCData)&&(FrameError == 0))         //校验成功
              {
                  FrameLastA = ReceiveArrayA[4];
                  RS422_FLAG = 1;
                  erRcv_A = 0;
                  errors1 &= 0xFF7F;
                  Model_A = ReceiveArrayA[4];
                  command_A = ReceiveArrayA[8];        //命令字；
                  WORK_MODE = ReceiveArrayA[9];        //命令字；

                  if(RS422_ENABLE_CNT < 5)
                  {
                    RS422_ENABLE_CNT++;
                  }
                  else
                  {
                    RS422_ENABLE_CNT = 5;
                    RS422_ENABLE_FLAG = 1;
                  }

                  if(Model_A == 0x03)
                  {
                      Flash_Flag = 1;
                  }
                  /*****************************读取故障*****************************/
                      if (WORK_MODE == 0x06)
                      {
                          if (ErrRead_cnt_422 >= 20)
                          {
                              ErrRead_cnt_422 = 0;
                              EEPromReadEn = 1;
                          }
                          else
                          {
                              ErrRead_cnt_422++;
                          }

                      }
                      else
                      {
                          ErrRead_cnt_422 = 0;
                      }
                  /*****************************读取故障*****************************/

                      //写温度补偿值
                      if ((ReceiveArrayA[3] == 0x2B) && (ReceiveArrayA[4] == 0x1A))
                      {
                          if (EEW_En1 == 0)
                          {
                              if (EEW_Cnt1 < 20)
                              {
                                  EEW_Cnt1++;
                              }
                              else
                              {
                                  EEW_Cnt1 = 0;
                                  FH_BC = (ReceiveArrayA[2] & 0x00FF);                  ////符号
                                  KW_BC = (ReceiveArrayA[6] & 0x00FF);                  ////控制器温度补偿
                                  DW_BC = (ReceiveArrayA[7] & 0x00FF);                  ////电机温度补偿
                                  K_FH =  (ReceiveArrayA[9] & 0x00FF);                  ////电压K符号
                                  K_BC =  (ReceiveArrayA[10] & 0x00FF);                  ////电压K补偿
                                  EEW_En1 = 1;
                              }
                          }
                          command_A = 0;
                      }
                      else
                      {
                          EEW_Cnt1 = 0;
                      }
                      //写温度补偿值

#if DEBUG_EN
//******************************调试模式与正常模式切换协议************************************//
                  if((ReceiveArrayA[9]==0x1A) && (ReceiveArrayA[10] == 0x2B) && (ReceiveArrayA[11] == 0x3C))
                  {
                      if(Protocal_Swich.ProtocalSwichCnt<10)
                      {
                          Protocal_Swich.ProtocalSwichCnt++;
                      }
                      else
                      {
                          Protocal_Swich.ProtocalSwichCnt = 0;
                          Protocal_Swich.b_ProtocalSwichEn = 1;
                          for(i=0;i<34;i++)
                          {
                              ReceiveArrayA[i] = 0;
                          }
                          Model_A = 0;
                          command_A = 0;
                      }

                  }
                  else
                      Protocal_Swich.ProtocalSwichCnt = 0;
//******************************************************************************************//
#endif
                  i = 0;
                  SciState = 0;
              }
              else                        //校验失败，清零
              {
                  i = 0;
                  SciState = 0;
              }
          }
          else{}
#if DEBUG_EN
      }
      else
      {
          if(SciState == 0)
          {
              if(DataA == 0x55)            // 接收到帧头第一个数据
              {
                  SciState = 1;
                  ReceiveArrayA[0] = DataA;
              }
              else
              {
                  SciState = 0;           // 状态机复位
              }
          }
          else if(SciState == 1)
          {
              if(DataA == 0xAA)            // 接收到帧头第二个数据
              {
                  SciState = 2;
                  i = 2;
                  ReceiveArrayA[1] = DataA;
              }
              else
              {
                  SciState = 0;           // 状态机复位
              }
          }
          else if(SciState == 2)
          {
              ReceiveArrayA[i] = DataA;
              if(i == 32)    //接收到的数据为 应收长度-1（差一位CRC）
              {
                  SciState = 3;
              }
              i++;
          }
          else if(SciState == 3)
          {
              ReceiveArrayA[33] = DataA;
              for(j=0;j<32;j++)
              {
                  CRCData0 += ReceiveArrayA[j];
              }
              CRCData0 =~CRCData0;
              CRCData0 += 1;
              CRCDataH = ((CRCData0>>8) & 0x00FF);
              CRCDataL = (CRCData0 & 0x00FF);
              if(((ReceiveArrayA[3]==0x4D)||(ReceiveArrayA[3]==0x2B))&&
                 ((ReceiveArrayA[4]==0x3C)||(ReceiveArrayA[4]==0x1A))&&
                 ((ReceiveArrayA[29]==0x4D)||(ReceiveArrayA[29]==0x2B))&&
                 ((ReceiveArrayA[30]==0x3C)||(ReceiveArrayA[30]==0x1A)))
              {
                     FrameError = 0;
              }
              else
              {
                 FrameError = 1;
              }

              if((ReceiveArrayA[32] == CRCDataH)&&(ReceiveArrayA[33] == CRCDataL)&&(FrameError == 0))         //校验成功
              {
                  RS422_FLAG = 1;
                  erRcv_A = 0;
                  errors1 &= 0xFFFB;
                  Motor_Number_A = ReceiveArrayA[2];
                  ProtocalParRev422.SpdSet = ((ReceiveArrayA[27] << 8) | (ReceiveArrayA[28])); //
                  ProtocalParRev422.ACScaled = ReceiveArrayA[17]; //

                  if((ReadWriteFlag == 0)&&(ProtocalParRev422.RecordRead!=0x1A)&&(ReceiveArrayA[18]==0x1A))//开始读取指令 如果上一次接收的是停止或者写入指令有效
                  {
                      ReadWriteFlag = 1;
                  }
                  else if((ReadWriteFlag == 0)&&(ProtocalParRev422.RecordRead!=0x1B)&&(ReceiveArrayA[18]==0x1B))//开始写指令 如果上一次接收的是停止或者读取指令有效
                  {
                      ReadWriteFlag = 2;
                  }
                  else if((ReadWriteFlag == 0)&&(ReceiveArrayA[18]==0x1C))
                  {
                      ProtocalParRev422.RecordFinish = 1;
                  }
                  else
                  {}

                  ProtocalParRev422.RecordRead = ReceiveArrayA[18];
//*********************************解包设置参数设定连续3包有效*****************************//
                  if((ReceiveArrayA[3]==0x2B)&&(ReceiveArrayA[4]==0x1A))
                  {
                      Protocal_Swich.ParameterUnSetEnCnt = 0;
                      if(Protocal_Swich.ParameterSetEnCnt<3)
                      {
                          Protocal_Swich.ParameterSetEnCnt++;
                      }
                      else
                      {
                          Protocal_Swich.b_ParameterSetEn = 1;
                          ProtocalParRev422.AcrP = ((ReceiveArrayA[5] << 8) | (ReceiveArrayA[6])); //
                          ProtocalParRev422.AcrI = ((ReceiveArrayA[7] << 8) | (ReceiveArrayA[8])); //
                          ProtocalParRev422.AsrP = ((ReceiveArrayA[9] << 8) | (ReceiveArrayA[10])); //
                          ProtocalParRev422.AsrI = ((ReceiveArrayA[11] << 8) | (ReceiveArrayA[12])); //
                          ProtocalParRev422.PLLP = ((ReceiveArrayA[13] << 8) | (ReceiveArrayA[14])); //
                          ProtocalParRev422.PLLI = ((ReceiveArrayA[15] << 8) | (ReceiveArrayA[16])); //
                          ProtocalParRev422.SMOF = ((ReceiveArrayA[19] << 8) | (ReceiveArrayA[20])); //
                          ProtocalParRev422.SMOG = ((ReceiveArrayA[21] << 8) | (ReceiveArrayA[22])); //
                          ProtocalParRev422.SMOKSW = ((ReceiveArrayA[23] << 8) | (ReceiveArrayA[24])); //
                          ProtocalParRev422.Volfc = ((ReceiveArrayA[25] << 8) | (ReceiveArrayA[26])); //
                          ProtocalParRev422.StartIF = (ReceiveArrayA[31]); //
                      }
                  }
                  else
                      Protocal_Swich.ParameterSetEnCnt = 0;
//*********************************解包设置参数设定连续3包有效*****************************//
//                  if((ReceiveArray[3]==0x4D)&&(ReceiveArray[4]==0x3C))
//                  {
//                      Protocal_Swich.ParameterSetEnCnt = 0;
//                      if(Protocal_Swich.ParameterUnSetEnCnt<3)
//                      {
//                        Protocal_Swich.ParameterUnSetEnCnt++;
//                      }
//                      else
//                      {
//                        Protocal_Swich.b_ParameterSetEn = 0;
//                      }
//                  }
//                  else
//                     Protocal_Swich.ParameterUnSetEnCnt = 0;
//***********************************解包设置RLoad模式***********************************//
                  if((ReceiveArrayA[29]==0x2B)&&(ReceiveArrayA[30]==0x1A)&&(FALSE == GlobleFlag.b_RunFOC))
                  {
                      Protocal_Swich.LRloadUnEnCnt = 0;
                      if(Protocal_Swich.LRloadEnCnt<3)
                      {
                          Protocal_Swich.LRloadEnCnt++;
                      }
                      else
                      {
                          Protocal_Swich.b_LRloadEn = 1;
                      }
                  }
                  else
                      Protocal_Swich.LRloadEnCnt = 0;
//***********************************解包设置RLoad模式***********************************//
                  if((ReceiveArrayA[29]==0x4D)&&(ReceiveArrayA[30]==0x3C)&&(FALSE == GlobleFlag.b_RunFOC))
                  {
                      Protocal_Swich.LRloadEnCnt = 0;
                      if(Protocal_Swich.LRloadUnEnCnt<3)
                      {
                          Protocal_Swich.LRloadUnEnCnt++;
                      }
                      else
                      {
                          Protocal_Swich.b_LRloadEn = 0;
                      }
                  }
                  else
                      Protocal_Swich.LRloadUnEnCnt = 0;

                  i = 0;
                  SciState = 0;
              }
              else                        //校验失败，清零
              {
                  i = 0;
                  SciState = 0;
              }
          }

      }
#endif
}

void ReceiveHostB(sint16 DataB)
{
    static uint16 i = 0;                //全局变量
    static uint16 SciState = 0;
    static uint16 ReceiveArray[13] = {0,0,0,0,0,0,0,0,0,0,0,0,0};
    uint16 j = 0;
    uint16 CRCData0 = 0;
    uint16 CRCData = 0;
    DataB = DataB & 0x00FF;
    if(SciState == 0)
    {
        if(DataB == 0x55)            // 接收到帧头第一个数据
        {
            SciState = 1;
            ReceiveArray[0] = DataB;
        }
        else
        {
            SciState = 0;           // 状态机复位
        }
    }
    else if(SciState == 1)
    {
        if(DataB == 0xAA)            // 接收到帧头第二个数据
        {
            SciState = 2;
            i = 2;
            ReceiveArray[1] = DataB;
        }
        else
        {
            SciState = 0;           // 状态机复位
        }
    }
    else if(SciState == 2)
    {
        ReceiveArray[i] = DataB;
        if(i == 11)    //接收到的数据为 应收长度-1（差一位CRC）
        {
            SciState = 3;
        }
        i++;
    }
    else if(SciState == 3)
    {
        ReceiveArray[12] = DataB;
        for(j=0;j<12;j++)
        {
            CRCData0 += ReceiveArray[j];
        }
        CRCData0 =~CRCData0;
        CRCData0 += 1;
        CRCData = CRCData0&0xFF;
        if(((ReceiveArray[3]==0x01)||(ReceiveArray[3]==0x02))&&
          ((ReceiveArray[4]==0x01)||(ReceiveArray[4]==0x02)||(ReceiveArray[4]==0x03))&&
        ((ReceiveArray[5]== 0x01)||(ReceiveArray[5]== 0x02)||(ReceiveArray[5]== 0x03)||(ReceiveArray[5]== 0x04)||(ReceiveArray[5]== 0x05)||
        (ReceiveArray[5]== 0x06)||(ReceiveArray[5]== 0x07)||(ReceiveArray[5]== 0x08))&&
        ((ReceiveArray[8]==0x00)||(ReceiveArray[8]==0x03)||(ReceiveArray[8]==0x05)||(ReceiveArray[8]==0x06)))
        {

           if((ReceiveArray[4] == 0x03)&&(FrameLastB != 0x02))
           {
                  FrameError2 = 1;
           }
           else if((ReceiveArray[5]==0x07)&&(ReceiveArray[8]==0x05))
           {
                  FrameError2 = 1;
           }
           else if((ReceiveArray[5]==0x08)&&(ReceiveArray[8]==0x05))
           {
                  FrameError2 = 1;
           }
           else
           {
               FrameError2 = 0;
           }
        }
        else
        {
           FrameError2 = 1;
        }

        if((DataB == CRCData)&&(FrameError2 == 0))         //校验成功
        {
//            FrameLastB = ReceiveArray[4];
//            RS422_FLAG = 1;
//            erRcv_B = 0;
//            errors1 &= 0xFF7F;
//            Model_B = ReceiveArray[4];
//            RS422_ENABLE_FLAG = 1;
//            command_B = ReceiveArray[8];        //命令字；
//            if(Model_B == 0x03)
//            {
//                Flash_Flag = 1;
//            }
            /*****************************读取故障*****************************/
//            if ((ReceiveArray[3] == 0x4D) && (ReceiveArray[4] == 0x3C)
//                    && (ReceiveArray[8] == 0x00))
//            {
//                if (ErrRead_cnt_422 >= 20)
//                {
//                    ErrRead_cnt_422 = 0;
//                    EEPromReadEn = 1;
//                }
//                else
//                {
//                    ErrRead_cnt_422++;
//                }
//
//            }
//            else
//            {
//                ErrRead_cnt_422 = 0;
//            }
            /*****************************读取故障*****************************/
            i = 0;
            SciState = 0;
        }
        else                        //校验失败，清零
        {
            i = 0;
            SciState = 0;
        }
    }
}
/***********************************************************************
* 函 数 名: StartCommond()
*
* 功能描述: 启动信号指令处理
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void StartCommond()
{
    StateTest.StartCmd = 1;
}
/***********************************************************************
* 函 数 名: StopCommond()
*
* 功能描述: 停止信号指令处理
*
* 输入参数1: 无
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void StopCommond()
{
    StateTest.StartCmd = 0;
    AsrPI.Speed_Ref = 0;
}
/***********************************************************************
* 函 数 名: SpeedCommond()
*
* 功能描述: 速度给定信号指令处理
*
* 输入参数1: sint16 DataH    收到数据高八位
*
* 输入参数2: sint16 DataL    收到数据低八位
*
* 返回值:   无
*
* 函数说明:  无
***********************************************************************/
void SpeedCommond(sint16 DataH)
{
//    AsrPI.Speed_Ref = DataH;    //输入速度给定值
    SpeedRef_Temp  = DataH;
}

void RS422Work(void)
{
    Tx_Data Tx;
    SendHost_Data(&Tx);
#if DEBUG_EN
    if(Protocal_Swich.b_ProtocalSwichEn == 1)
    {
        TranSCIA_Array_FIFO(SendArray, 60);     //FIFO发送
        ia_up = 0;                              //A相电流
        ib_up = 0;                              //B相电流
        ic_up = 0;                              //C相电流
    }
    else
    {
#endif
        TranSCIA_Array_FIFO(SendArray, 28);     //FIFO发送
//        TranSCIB_Array_FIFO(SendArray, 28);     //FIFO发送
        ia_up = 0;                              //A相电流
        ib_up = 0;                              //B相电流
        ic_up = 0;                              //C相电流
#if DEBUG_EN
    }
#endif
}


//end of file

