//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: Interrupt.h

// 文件版本: 1.0

// 文件描述: 三级中断分配函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚-2020.10.11--初始发布
//***************************************************************************


#ifndef BSW_BSP_INTERRUPT_H_
#define BSW_BSP_INTERRUPT_H_

void Assign_ISR(void);
void ClcADCISR_ACK(void);
void ClcTimer1msISR_ACK(void);
void ClcTimer10msISR_ACK(void);
void ClcTimer100msISR_ACK(void);

extern interrupt void MainISR(void);

extern interrupt void Timer1msISR(void);

extern interrupt void Timer10msISR(void);

extern interrupt void Timer100msISR(void);

extern interrupt void FaultISR(void);

extern interrupt void SCIBRX_ISR(void);

extern interrupt void SCIBTX_ISR(void);


#endif /* BSW_BSP_INTERRUPT_H_ */
