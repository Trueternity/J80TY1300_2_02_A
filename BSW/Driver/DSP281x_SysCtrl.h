// TI File $Revision: /main/3 $
// Checkin $Date: March 16, 2007   13:58:47 $
//###########################################################################
//
// FILE:   DSP281x_SysCtrl.h
//
// TITLE:  DSP281x Device System Control Register Definitions.
//
//###########################################################################
// $TI Release: DSP281x C/C++ Header Files V1.20 $
// $Release Date: July 27, 2009 $
//###########################################################################
#include "Platform_Types.h"

#ifndef DSP281x_SYS_CTRL_H
#define DSP281x_SYS_CTRL_H


#ifdef __cplusplus
extern "C" {
#endif


//---------------------------------------------------------------------------
// System Control Individual Register Bit Definitions:
//
// High speed peripheral clock register bit definitions:
struct HISPCP_BITS  {   // bits  description
   uint16 HSPCLK:3;     // 2:0   Rate relative to SYSCLKOUT
   uint16 rsvd1:13;     // 15:3  reserved
};

union HISPCP_REG {
   uint16              all;
   struct HISPCP_BITS  bit;
};

// Low speed peripheral clock register bit definitions:
struct LOSPCP_BITS  {   // bits  description
   uint16 LSPCLK:3;     // 2:0   Rate relative to SYSCLKOUT
   uint16 rsvd1:13;     // 15:3  reserved
};

union LOSPCP_REG {
   uint16              all;
   struct LOSPCP_BITS  bit;
};

// Peripheral clock control register bit definitions:
struct PCLKCR_BITS  {   // bits  description
   uint16 EVAENCLK:1;   // 0     Enable high speed clk to EV-A
   uint16 EVBENCLK:1;   // 1     Enable high speed clk to EV-B
   uint16 rsvd1:1;      // 2
   uint16 ADCENCLK:1;   // 3     Enable high speed clk to ADC
   uint16 rsvd2:4;      // 7:4   reserved
   uint16 SPIENCLK:1;   // 8     Enable low speed clk to SPI
   uint16 rsvd3:1;      // 9     reserved
   uint16 SCIAENCLK:1;  // 10    Enable low speed clk to SCI-A
   uint16 SCIBENCLK:1;  // 11    Enable low speed clk to SCI-B
   uint16 MCBSPENCLK:1; // 12    Enable low speed clk to McBSP
   uint16 rsvd4:1;      // 13    reserved
   uint16 ECANENCLK:1;  // 14    Enable system clk to eCAN
};

union PCLKCR_REG {
   uint16              all;
   struct PCLKCR_BITS  bit;
};

// PLL control register bit definitions:
struct PLLCR_BITS {      // bits  description
   uint16 DIV:4;         // 3:0   Set clock ratio for the PLL
   uint16 rsvd1:12;      // 15:4  reserved
};

union PLLCR_REG {
   uint16             all;
   struct PLLCR_BITS  bit;
};

// Low Power Mode 0 control register bit definitions:
struct LPMCR0_BITS {     // bits  description
   uint16 LPM:2;         // 1:0   Set the low power mode
   uint16 QUALSTDBY:6;   // 7:2   Qualification
   uint16 rsvd1:8;       // 15:8  reserved
};

union LPMCR0_REG {
   uint16              all;
   struct LPMCR0_BITS  bit;
};

// Low Power Mode 1 control register bit definitions:
struct LPMCR1_BITS {     // bits  description
   uint16 XINT1:1;       // 0     Enable XINT1 to wake the device from standby
   uint16 XNMI:1;        // 1     Enable XMNI to wake the device from standby
   uint16 WDINT:1;       // 2     Enable watchdog interrupt to wake the device from standby
   uint16 T1CTRIP:1;     // 3     Enable T1CTRIP to wake the device from standby
   uint16 T2CTRIP:1;     // 4     Enable T2CTRIP to wake the device from standby
   uint16 T3CTRIP:1;     // 5     Enable T3CTRIP to wake the device from standby
   uint16 T4CTRIP:1;     // 6     Enable T4CTRIP to wake the device from standby
   uint16 C1TRIP:1;      // 7     Enable C1TRIP to wake the device from standby
   uint16 C2TRIP:1;      // 8     Enable C2TRIP to wake the device from standby
   uint16 C3TRIP:1;      // 9     Enable C3TRIP to wake the device from standby
   uint16 C4TRIP:1;      // 10    Enable C4TRIP to wake the device from standby
   uint16 C5TRIP:1;      // 11    Enable C5TRIP to wake the device from standby
   uint16 C6TRIP:1;      // 12    Enable C6TRIP to wake the device from standby
   uint16 SCIRXA:1;      // 13    Enable SCIRXA to wake the device from standby
   uint16 SCIRXB:1;      // 14    Enable SCIRXB to wake the device from standby
   uint16 CANRX:1;       // 15    Enable CANRX to wake the device from standby
};

union LPMCR1_REG {
   uint16              all;
   struct LPMCR1_BITS  bit;
};

//---------------------------------------------------------------------------
// System Control Register File:
//
struct SYS_CTRL_REGS {
   uint16  rsvd1[10];            // 0-9
   union   HISPCP_REG HISPCP;    // 10: High-speed peripheral clock pre-scaler
   union   LOSPCP_REG LOSPCP;    // 11: Low-speed peripheral clock pre-scaler
   union   PCLKCR_REG PCLKCR;    // 12: Peripheral clock control register
   uint16             rsvd2;     // 13: reserved
   union   LPMCR0_REG LPMCR0;    // 14: Low-power mode control register 0
   union   LPMCR1_REG LPMCR1;    // 15: Low-power mode control register 1
   uint16             rsvd3;     // 16: reserved
   union   PLLCR_REG  PLLCR;     // 17: PLL control register
   // No bit definitions are defined for SCSR because
   // a read-modify-write instruction can clear the WDOVERRIDE bit
   uint16             SCSR;      // 18: System control and status register
   uint16             WDCNTR;    // 19: WD counter register
   uint16             rsvd4;     // 20
   uint16             WDKEY;     // 21: WD reset key register
   uint16             rsvd5[3];  // 22-24
   // No bit definitions are defined for WDCR because
   // the proper value must be written to the WDCHK field
   // whenever writing to this register.
   uint16             WDCR;      // 25: WD timer control register
   uint16             rsvd6[6];  // 26-31
};


/* --------------------------------------------------- */
/* CSM Registers                                       */
/*                                                     */
/* ----------------------------------------------------*/

/* CSM Status & Control register bit definitions */
struct  CSMSCR_BITS {      // bit   description
   uint16     SECURE:1;    // 0     Secure flag
   uint16     rsvd1:14;    // 14-1  reserved
   uint16     FORCESEC:1;  // 15    Force Secure control bit

};

/* Allow access to the bit fields or entire register */
union CSMSCR_REG {
   uint16             all;
   struct CSMSCR_BITS bit;
};

/* CSM Register File */
struct  CSM_REGS {
   uint16           KEY0;    // KEY reg bits 15-0
   uint16           KEY1;    // KEY reg bits 31-16
   uint16           KEY2;    // KEY reg bits 47-32
   uint16           KEY3;    // KEY reg bits 63-48
   uint16           KEY4;    // KEY reg bits 79-64
   uint16           KEY5;    // KEY reg bits 95-80
   uint16           KEY6;    // KEY reg bits 111-96
   uint16           KEY7;    // KEY reg bits 127-112
   uint16           rsvd1;   // reserved
   uint16           rsvd2;   // reserved
   uint16           rsvd3;   // reserved
   uint16           rsvd4;   // reserved
   uint16           rsvd5;   // reserved
   uint16           rsvd6;   // reserved
   uint16           rsvd7;   // reserved
   union CSMSCR_REG CSMSCR;  // CSM Status & Control register
};

/* Password locations */
struct  CSM_PWL {
   uint16   PSWD0;  // PSWD bits 15-0
   uint16   PSWD1;  // PSWD bits 31-16
   uint16   PSWD2;  // PSWD bits 47-32
   uint16   PSWD3;  // PSWD bits 63-48
   uint16   PSWD4;  // PSWD bits 79-64
   uint16   PSWD5;  // PSWD bits 95-80
   uint16   PSWD6;  // PSWD bits 111-96
   uint16   PSWD7;  // PSWD bits 127-112
};



/* Flash Registers */

#define FLASH_SLEEP   0x0000;
#define FLASH_STANDBY 0x0001;
#define FLASH_ACTIVE  0x0003;


/* Flash Option Register bit definitions */
struct  FOPT_BITS {       // bit   description
   uint16     ENPIPE:1;   // 0     Enable Pipeline Mode
   uint16     rsvd:15;    // 1-15  reserved
};

/* Allow access to the bit fields or entire register */
union FOPT_REG {
   uint16           all;
   struct FOPT_BITS bit;
};

/* Flash Power Modes Register bit definitions */
struct  FPWR_BITS {       // bit   description
   uint16     PWR:2;      // 0-1   Power Mode bits
   uint16     rsvd:14;    // 2-15  reserved
};

/* Allow access to the bit fields or entire register */
union FPWR_REG {
   uint16           all;
   struct FPWR_BITS bit;
};


/* Flash Status Register bit definitions */
struct  FSTATUS_BITS {       // bit   description
   uint16     PWRS:2;        // 0-1   Power Mode Status bits
   uint16     STDBYWAITS:1;  // 2     Bank/Pump Sleep to Standby Wait Counter Status bits
   uint16     ACTIVEWAITS:1; // 3     Bank/Pump Standby to Active Wait Counter Status bits
   uint16     rsvd1:4;       // 4-7   reserved
   uint16     V3STAT:1;      // 8     VDD3V Status Latch bit
   uint16     rsvd2:7;       // 9-15  reserved
};

/* Allow access to the bit fields or entire register */
union FSTATUS_REG {
   uint16              all;
   struct FSTATUS_BITS bit;
};

/* Flash Sleep to Standby Wait Counter Register bit definitions */
struct  FSTDBYWAIT_BITS {    // bit   description
   uint16     STDBYWAIT:9;   // 0-8   Bank/Pump Sleep to Standby Wait Count bits
   uint16     rsvd:7;        // 9-15  reserved
};

/* Allow access to the bit fields or entire register */
union FSTDBYWAIT_REG {
   uint16                 all;
   struct FSTDBYWAIT_BITS bit;
};

/* Flash Standby to Active Wait Counter Register bit definitions */
struct  FACTIVEWAIT_BITS {   // bit   description
   uint16     ACTIVEWAIT:9;  // 0-8   Bank/Pump Standby to Active Wait Count bits
   uint16     rsvd:7;        // 9-15  reserved
};

/* Allow access to the bit fields or entire register */
union FACTIVEWAIT_REG {
   uint16                  all;
   struct FACTIVEWAIT_BITS bit;
};

/* Bank Read Access Wait State Register bit definitions */
struct  FBANKWAIT_BITS {     // bit   description
   uint16     RANDWAIT:4;    // 0-3   Flash Random Read Wait State bits
   uint16     rsvd1:4;       // 4-7   reserved
   uint16     PAGEWAIT:4;    // 8-11  Flash Paged Read Wait State bits
   uint16     rsvd2:4;       // 12-15 reserved
};

/* Allow access to the bit fields or entire register */
union FBANKWAIT_REG {
   uint16                all;
   struct FBANKWAIT_BITS bit;
};

/* OTP Read Access Wait State Register bit definitions */
struct  FOTPWAIT_BITS {      // bit   description
   uint16     OTPWAIT:5;     // 0-4   OTP Read Wait State bits
   uint16     rsvd:11;       // 5-15  reserved
};

/* Allow access to the bit fields or entire register */
union FOTPWAIT_REG {
   uint16               all;
   struct FOTPWAIT_BITS bit;
};


struct FLASH_REGS {
   union FOPT_REG        FOPT;        // Option Register
   uint16                rsvd1;       // reserved
   union FPWR_REG        FPWR;        // Power Modes Register
   union FSTATUS_REG     FSTATUS;     // Status Register
   union FSTDBYWAIT_REG  FSTDBYWAIT;  // Pump/Bank Sleep to Standby Wait State Register
   union FACTIVEWAIT_REG FACTIVEWAIT; // Pump/Bank Standby to Active Wait State Register
   union FBANKWAIT_REG   FBANKWAIT;   // Bank Read Access Wait State Register
   union FOTPWAIT_REG    FOTPWAIT;    // OTP Read Access Wait State Register
};

//---------------------------------------------------------------------------
// System Control External References & Function Declarations:
//
extern volatile struct SYS_CTRL_REGS SysCtrlRegs;
extern volatile struct CSM_REGS CsmRegs;
extern volatile struct CSM_PWL CsmPwl;
extern volatile struct FLASH_REGS FlashRegs;


#ifdef __cplusplus
}
#endif /* extern "C" */

#endif  // end of DSP281x_SYS_CTRL_H definition

//===========================================================================
// No more.
//===========================================================================
