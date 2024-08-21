//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
// 文件名: Debug.h

// 文件版本: 1.0

// 文件描述: 本文件包含各种功能模块的测试函数

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚--2020.10.11--初始发布
//***************************************************************************

#ifndef DEBUG_H_
#define DEBUG_H_


//#define DEBUG_RS422_TEST
//#define DEBUG_VF_TEST
//#define DEBUG_IF_TEST
//#define DEBUG_SVPWM_TEST
//#define DEBUG_IS_TEST
//#define DEBUG_ADC_TEST
//#define DEBUG_IF_TEST


void RS422(void);
void SVPWM_TEST(void);
void SetTestPin(void);
void ResetTestPin(void);
void IS_TEST(void);
void VF_TEST(void);
void ADCOFFSET_TEST(void);
void IF_TEST(void);


#endif /* DEBUG_H_ */
