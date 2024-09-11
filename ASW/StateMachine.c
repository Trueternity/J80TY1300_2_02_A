//***************************************************************************
// 重庆大学电气工程学院 版权所有（C）All rights reserved.
//***************************************************************************
//   文件名: StateMachine.c

// 文件版本: 3.0

// 文件描述: 包含状态机向向量表，对应不同状态之间的转换关系

//***************************************************************************
//----------------------------------版本记录---------------------------------
// 1.0--张冠亚--2020.09.19--初始发布
// 2.0--张冠亚--2020.09.30--修改状态向量表，增加6个状态函数
// 3.0--张冠亚--2020.10.12--进入新状态后，更新event为该状态对应事件
//***************************************************************************

#include <StateMachine.h>
#include "GlobalVarible.h"
#include "GPIO.h"
// 在DriverPara.c中定义
extern sint16 ACPowerLim;
extern sint16 IabcProLim;//相电流保护初始值为35A
extern sint16 Is_Lim;
extern sint16 g_AsrOutMax;  //速度环输出电流最大值（IQ13）
extern sint16 g_AsrOutMin;  //速度环输出电流最小值（IQ13）
extern write_e2prom(Uint16 start_addr_w);
extern read_e2prom(Uint16 start_addr_r);
GLOBALFLAG_STRUCT GlobleFlag = GLOBALFLAG_STRUCT_DEFULT;


PFCN_VOID_STATES StateTable[16][8]={
    /* Actual State ->      'Init'       'Fault'     'Standby'    'Ready'        'Run'   'paramcheck'  'Bootloader'   'Shurdown'*/
    /* e_fault          */ { Fault,       Fault,       Fault,       Fault,       Fault,     Fault,       Fault,       Fault},
    /* e_fault_clear    */ { Fault,       Init,        Fault,       Fault,       Fault,     Fault,       Fault,       Fault},

    /* e_init           */ { Init,        Fault,       Fault,       Fault,       Fault,     Fault,       Fault,       Fault},
    /* e_init_done      */ { Standby,     Fault,       Fault,       Fault,       Fault,     Fault,       Fault,       Fault},

    /* e_standby        */ { Fault,       Fault,       Standby,     Standby,     Fault,     Fault,       Fault,       Fault},
    /* e_standby_done   */ { Fault,       Fault,       Ready,       Fault,       Fault,     Fault,       Fault,       Fault},

    /* e_ready          */ { Fault,       Fault,       Fault,       Ready,       Fault,     Fault,       Fault,       Fault},
    /* e_app_on         */ { Fault,       Fault,       Fault,       Run,         Fault,     Fault,       Fault,       Fault},

    /* e_run            */ { Fault,       Fault,       Fault,       Fault,       Run,       Fault,       Fault,       Fault},
    /* e_app_off        */ { Fault,       Fault,       Fault,       Fault,       Ready,     Fault,       Fault,       Fault},

    /* e_paramcheck     */ { Fault,       Fault,       Fault,       ParamCheck,  Fault,     ParamCheck,  Fault,       Fault},
    /* e_check_done     */ { Fault,       Fault,       Fault,       Fault,       Fault,     Ready,       Fault,       Fault},

    /* e_bootloader     */ { Fault,       Fault,       Fault,       BootLoader,  Fault,     Fault,       BootLoader,  Fault},
    /* e_update_done    */ { Fault,       Fault,       Fault,       Fault,       Fault,     Fault,       Fault,       Fault},

    /* e_shurdown       */ { Fault,       Fault,       ShutDown,    Fault,       Fault,     Fault,       Fault,       ShutDown},
    /* e_turn_off       */ { Fault,       Fault,       Fault,       Fault,       Fault,     Fault,       Fault,       Fault}
};



/* Actual State ->        'Init'      'Fault'        'Standby'       'Ready'       'Run'      'ParanCheck'      'Bootloader'      'Shurdown'*/
//PFCN_VOID_LED StateLED[6] = {StateRGBLedOFF, StateRGBLedRedON, StateRGBLedGreenON, StateRGBLedGreenFlashing, StateRGBLedGreenFlashing, StateRGBLedBlueON};


driveStates_t  g_cntrState;
STATEMACHINE_TEST StateTest = STATEMACHINE_TEST_DEFULT;

void Fault(void)
{
    AppEvents Event = g_cntrState.event;


    g_cntrState.state   = fault;

    if (3 > StateTest.FaultState)
    {
        Event =e_fault_clear;
    }

    g_cntrState.event = Event;
}


void Init(void)
{
    static uint16 swtich_init = 1;

    AppEvents Event = g_cntrState.event;
    g_cntrState.state = init;
    Event = e_init;

    StateTest.InitDown = FALSE;

    ACPowerLim = 20250;
    if(motor_flag==0)
    {
        //1-2-3:3.2KW   4-5-6:4KW  7-8:2KW
        if((Motor_Number==1)||(Motor_Number==2)||(Motor_Number==3))
        {
            motor_flag = 1;
            InitMotorParam(2);     // 使用电机2，3.2kW电机
            InitDriverParam(1);    //
            IF_CURRENT = 4;

            IabcProLim = 188;//3.2Kw电机相电流峰值为25A，按照1.5倍保护，设置为37.5A

            g_AsrOutMax = 4915 + 328;//3.2Kw电机相电流峰值为25A，按照1.2倍过载设置峰值限制为30A+2A
            g_AsrOutMin = -g_AsrOutMax;//IQ13

            Is_Lim = 4915;///有效值保护Is=30A

            g_AcrKp = 25;          //800Hz带宽
            g_AcrKi = 12801;         //

            g_WDKp = 18;            //Q4格式
            g_WDKi = 650 ;          //Q17格式

            g_PllKp = 10053;
            g_PllKi = 100;

            g_SMO_F = 7756;
            g_SMO_G = 1905;
            g_SMO_Ksw = 8800;

            g_AsrKp_Sensorless = 28;        //IQ19 原28 20211213改为18    12  20240407刘伟增加注释  将转速环PI从InitDriverParam函数移动至Init函数
            g_AsrKi_Sensorless = 58;        //IQ19 原52 20211213改为30

            g_SpeedSlope_close = 4500;

            g_AngleDiff = -4000;

//            if(Read_eprom_flag==0)          //硬线模式下，不允许存储电机编码
//            {
//                Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
//                write_e2prom(0xFFF0);
//            }
        }
        else if((Motor_Number==4)||(Motor_Number==5)||(Motor_Number==6))
        {
            motor_flag = 1;
            InitMotorParam(3);     // 使用电机3，4kW电机
            InitDriverParam(1);    //
            IF_CURRENT = 8;

            IabcProLim = 233;//4Kw电机相电流峰值为31A，按照1.5倍保护，设置为46.5A
//            IabcProLim = 100;//4Kw电机相电流峰值为31A，按照1.5倍保护，设置为20A

            g_AsrOutMax = 6094 + 328;//4Kw电机相电流峰值为31A，按照1.2倍过载设置峰值限制为37.2A+2A
            g_AsrOutMin = -g_AsrOutMax;//IQ13

            Is_Lim = 6094;///有效值保护Is=37.2A

//              g_AcrKp = 29;         // 林泉电机P参数
//              g_AcrKi = 7618;       // 林泉电机I参数
                g_AcrKp = 16;         //新航电机P参数
                g_AcrKi = 5167;       //新航电机I参数

            g_WDKp = 18 ;           //Q4格式
            g_WDKi = 650 ;          //Q17格式

            g_PllKp = 10053;//20240426对锁相环参数进行分离并且由原1000 10 改为1200 40 1500 40
            g_PllKi = 100;

//            g_SMO_F = 7901;//林泉电机
//            g_SMO_G = 1261;//林泉电机
                g_SMO_F = 7882;//新航电机
                g_SMO_G = 2187;//新航电机
                g_SMO_Ksw = 8800;


            g_SpeedSlope_close = 4500;

//            g_AsrKp_Sensorless = 36;        //林泉电机
//            g_AsrKi_Sensorless = 59;        //林泉电机
                g_AsrKp_Sensorless = 28;        //新航电机
                g_AsrKi_Sensorless = 45;        //新航电机

            g_AngleDiff = -4000;
//            Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
//            write_e2prom(0xFFF0);
//            if(Read_eprom_flag==0)
//            {
//                Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
//                write_e2prom(0xFFF0);
//            }
        }
        else if((Motor_Number==7)||(Motor_Number==8))
        {
            motor_flag = 1;
            InitMotorParam(1);     // 使用电机1，2kW电
            InitDriverParam(1);    //
            IF_CURRENT = 3;

            IabcProLim = 125;//2Kw电机相电流峰值为16A，按照1.5倍保护，设置为24A

            g_AsrOutMax = 3145 + 328;//2Kw电机相电流峰值为16A，按照1.2倍过载设置峰值限制为19.2A+2A
            g_AsrOutMin = -g_AsrOutMax;//IQ13

            Is_Lim = 3145;///有效值保护Is=19.2A

            g_AcrKp = 32;//新航电机
            g_AcrKi = 12832;//新航电机
//                        g_AcrKp = 33;//林泉电机
//                        g_AcrKi = 10953;//林泉电机

            g_SMO_F = 7798;//新航电机
            g_SMO_G = 1122;//新航电机
            g_SMO_Ksw = 11468;//0.7
//                        g_SMO_F = 7861;//林泉电机
//                        g_SMO_G = 1472;//林泉电机

            g_PllKp = 10053;
            g_PllKi = 100;

            g_WDKp = 18 ;           //Q4格式
            g_WDKi = 650 ;          //Q17格式

            g_AsrKp_Sensorless = 15;        //IQ19 原28 20211213改为18    12  20240407刘伟增加注释  将转速环PI从InitDriverParam函数移动至Init函数
            g_AsrKi_Sensorless = 30;        //IQ19 原52 20211213改为30

            g_SpeedSlope_close = 4500;

            g_AngleDiff = -4000;

//            Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
//            write_e2prom(0xFFF0);
//            if(Read_eprom_flag==0)
//            {
//                Motor_Number_First = Motor_Number;      //上电后收第一次电机编号
//                write_e2prom(0xFFF0);
//            }
        }
        else
        {
        }
    }

    if((swtich_init == 1) && (motor_flag == 1))
    {
        GlobleFlag.b_InitParamEn = 1;         // 初始化ACRPI、ASRPI、滤波、全局变量参数
        swtich_init = 0;
    }
    //判断是否已经完成相应操作
    if((!GlobleFlag.b_PWMDisEn) && (!GlobleFlag.b_InitParamEn)&&(motor_flag == 1))
    {
        StateTest.InitDown = TRUE;
    }
    // 故障等级小于3，且Init初始化完成，切换到Standby状态
    if((3 > StateTest.FaultState) && (TRUE == StateTest.InitDown)&&(motor_flag==1))
    {
        swtich_init = 1;
        Event = e_init_done;
    }
    // 故障等级达到3级时，切换到Fault状态
    if(3 == StateTest.FaultState)
    {
        Event = e_fault;
        swtich_init = 1;
    }
    g_cntrState.event = Event;
}

void Standby(void)
{
    static uint16 swtich_standby = 1;

    AppEvents Event = g_cntrState.event;
    g_cntrState.state   = standby;
    Event   = e_standby;

    GlobleFlag.b_DiagASWFaultEn = 1;    //一直检测

    if(swtich_standby == 1)
    {
        GlobleFlag.b_PWMEn = 1;               // 使能PWM输出，为了电流零点检测更准确
        GlobleFlag.b_InitADCSampValEn = 1;
        swtich_standby = 0;
    }

    if((20 < StateTest.LowVolt28) && (2 > StateTest.FaultState)
                                  && (200 < StateTest.HighVolt270)
                                  && (!GlobleFlag.b_InitADCSampValEn))
    {
        Event   =  e_standby_done;
        swtich_standby = 1;
    }

    if(18 > StateTest.LowVolt28)
    {
        Event    = e_shurdown;
        swtich_standby = 1;
    }

    if(3 == StateTest.FaultState)
    {
        Event = e_fault;
        swtich_standby = 1;
    }

    g_cntrState.event = Event;

}

void Ready()
{
    static uint16 swtich_ready = 1;

    AppEvents Event = g_cntrState.event;
    g_cntrState.state    = ready;
    Event    = e_ready;

    if(1 == swtich_ready)
    {
        GlobleFlag.b_PWMDisEn = 1;               // 禁止PWM输出
        GlobleFlag.b_ClrParamEn = 1;             // 清除ACRPI、ASRPI、速度队列参数
        swtich_ready = 0;
    }

    if(1 == StateTest.BootLoader)
    {
        Event = e_bootloader;
        swtich_ready = 1;
    }

    if(TRUE == StateTest.SelfCheckCmd)
    {
        Event = e_paramcheck;
        swtich_ready = 1;
    }

    if((20 < StateTest.LowVolt28) && (2 > StateTest.FaultState)
                 && (200 < StateTest.HighVolt270) && (1 == StateTest.StartCmd)
                 && (GlobleFlag.b_PWMDisEn == 0))
             {
                 Event    = e_app_on;
                 swtich_ready = 1;
                 GlobleFlag.b_DiagFOCFaultEn = 1;
                   GlobleFlag.b_ThetaLocationEn = 1;        // 初始角度定位
             }
    if(GlobleFlag.b_PWMDisEn ==1)
    {
        if(PLL.PllESpeed_M<2600)
        {
            PLL.PllESpeed_M = 0;
        }
    }

    if((18 > StateTest.LowVolt28) || (2 == StateTest.FaultState)
                                  || (180 > StateTest.HighVolt270))
    {
        Event    = e_standby;
        swtich_ready = 1;
    }

    if(3 == StateTest.FaultState)
    {
        Event = e_fault;
        swtich_ready = 1;
    }

    g_cntrState.event = Event;

}

void Run()
{
    static uint16 swtich_run = 1;

    AppEvents Event = g_cntrState.event;
    g_cntrState.state = run;
    Event = e_run;
    StateTest.MotorSpeed = PLL.PllESpeed_M;

    if(GlobleFlag.b_PWMDisEn ==1)
    {
        if(PLL.PllESpeed_M<2600)
        {
            PLL.PllESpeed_M = 0;
        }
    }

    if((1 == swtich_run)&&(GlobleFlag.b_ThetaLocationEn == 0))
    {
        GlobleFlag.b_PWMEn = 1;               // 使能PWM输出
        GlobleFlag.b_RunFOC = 1;              // 使能ACR计算
        swtich_run = 0;
    }

    if(1 == StateTest.BootLoader)
    {
        Event = e_bootloader;
    }

    if((((18 > StateTest.LowVolt28)       || (2 == StateTest.FaultState)
        || (180 > StateTest.HighVolt270) || (0 == StateTest.StartCmd))
                                         && ((CUTSPEED + 10) >= StateTest.MotorSpeed))||(run_stop_flag==1))

    {
        Event = e_app_off;
        IFtoSMO_Switch = 0;  // 无感切换标志位 0代表未切换状态
        FOCtoSMO_Theta_Switch = 0;//六步定位标识位清零
        GlobleFlag.b_RunFOC = 0;
        swtich_run = 1;
    }

    if(3 == StateTest.FaultState)
    {
        Event = e_fault;

        GlobleFlag.b_RunFOC = 0;
        swtich_run = 1;
    }

    g_cntrState.event = Event;

}

void ParamCheck()
{
    AppEvents Event = g_cntrState.event;

    g_cntrState.state = paramcheck;
    Event = e_paramcheck;

    if(TRUE == StateTest.CheckFinish || TRUE == StateTest.CheckFault)
    {
        Event = e_check_done;
    }

    g_cntrState.event = Event;

}

void BootLoader()
{
    g_cntrState.state = bootloader;
    g_cntrState.event = e_bootloader ;

}

void ShutDown()
{
    g_cntrState.state = shurdown;
    g_cntrState.event = e_shurdown ;

}

void Defult_State()
{
    g_cntrState.state     = init;
    g_cntrState.event     = e_init;
}



