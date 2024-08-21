#ifndef FLASH_API_H
#define FLASH_API_H

#define STATUS_SUCCESS                        0   
#define STATUS_FAIL_CSM_LOCKED               10
#define STATUS_FAIL_REVID_INVALID            11
#define STATUS_FAIL_ADDR_INVALID             12
#define STATUS_FAIL_INCORRECT_PARTID         13
#define STATUS_FAIL_API_SILICON_MISMATCH     14
#define STATUS_FAIL_NO_SECTOR_SPECIFIED      20
#define STATUS_FAIL_PRECONDITION             21
#define STATUS_FAIL_ERASE                    22
#define STATUS_FAIL_COMPACT                  23
#define STATUS_FAIL_PRECOMPACT               24
#define STATUS_FAIL_PROGRAM                  30
#define STATUS_FAIL_ZERO_BIT_ERROR           31
#define STATUS_FAIL_VERIFY                   40
#define STATUS_BUSY                          999    
#define SECTORA   (uint16)0x0001
#define SECTORB   (uint16)0x0002
#define SECTORC   (uint16)0x0004
#define SECTORD   (uint16)0x0008
#define SECTORE   (uint16)0x0010
#define SECTORF   (uint16)0x0020
#define SECTORG   (uint16)0x0040
#define SECTORH   (uint16)0x0080
#define SECTORI   (uint16)0x0100
#define SECTORJ   (uint16)0x0200

typedef struct 
{
  uint32  FirstFailAddr;
  uint16  ExpectedData;
  uint16  ActualData;
}FLASH_ST;

#define Flash_Erase(a,b)        Flash2812_Erase(a,b)
#define Flash_Program(a,b,c,d)  Flash2812_Program(a,b,c,d)
#define Flash_Verify(a,b,c,d)   Flash2812_Verify(a,b,c,d)
#define Flash_ToggleTest(a,b,c) Flash2812_ToggleTest(a,b,c)
#define Flash_DepRecover()      Flash2812_DepRecover()
#define Flash_APIVersion()      Flash2812_APIVersion()
#define Flash_APIVersionHex()   Flash2812_APIVersionHex()

extern uint16  Flash_Erase(uint16 SectorMask, FLASH_ST *FEraseStat);
extern uint16  Flash_Program(volatile uint16 *FlashAddr, volatile uint16 *BufAddr, uint32 Length, FLASH_ST *FProgStatus);
extern uint16  Flash_Verify(volatile uint16 *StartAddr, volatile uint16 *BufAddr, uint32 Length, FLASH_ST *FVerifyStat);
extern void    Flash_ToggleTest(volatile uint16 *MuxReg, volatile uint16 *ToggleReg, uint16 Mask);
extern uint16  Flash_DepRecover();
extern uint16  Flash_APIVersionHex();
extern float32 Flash_APIVersion();

extern uint32 Flash_CPUScaleFactor;
extern void (*Flash_CallbackPtr) (void);
#define CPU_RATE  6.667L   // for a 120MHz CPU clock speed (SYSCLKOUT)
#define SCALE_FACTOR 1048576.0L*((200L)/CPU_RATE)

extern Uint16 Flash28_API_LoadStart;
extern Uint16 Flash28_API_LoadEnd;
extern Uint16 Flash28_API_RunStart;

#endif



