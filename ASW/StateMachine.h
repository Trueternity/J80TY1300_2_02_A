//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: StateMachine.h

// 文件版本: 2.0

// 文件描述: 包含状态机向向量表，对应不同状态之间的转换关系

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚--2020.09.19--初始发布
// 2.0--张冠亚--2020.09.30--增加State和Event状态量
//***************************************************************************
#ifndef STATEMACHINE_H_
#define STATEMACHINE_H_

#include "Platform_Types.h"

typedef enum {
    init          = 0,
    fault         = 1,
    standby       = 2,
    ready         = 3,
    run           = 4,
    paramcheck    = 5,
    bootloader    = 6,
    shurdown      = 7
}AppStates;         /* Application state identification user type*/

typedef enum {
    e_fault         = 0,
    e_fault_clear   = 1,

    e_init          = 2,
    e_init_done     = 3,

    e_standby       = 4,
    e_standby_done  = 5,

    e_ready         = 6,
    e_app_on        = 7,

    e_run           = 8,
    e_app_off       = 9,

    e_paramcheck    = 10,
    e_check_done    = 11,

    e_bootloader    = 12,
    e_update_done   = 13,

    e_shurdown      = 14,
    e_turn_off      = 15
}AppEvents;         /* Application event identification user type*/

typedef struct
{
    AppStates       state;                  /*! raw value */
    AppEvents       event;                  /*! raw value */
}driveStates_t;


typedef void (*PFCN_VOID_STATES)(); /* pointer to function */

extern PFCN_VOID_STATES StateTable[16][8];

extern void Fault();
extern void Init();
extern void Standby();
extern void Ready();
extern void Run();
extern void ParamCheck();
extern void BootLoader();
extern void ShutDown();


void Defult_State();

extern sint16 turn_on;

#endif
