/*
***基本函数列表及注释***
*/
#ifndef __DEBUG_UI_H__
#define __DEBUG_UI_H__

#include "headfile.h"


#define  PAGENUM        10      //定义DebugUI页数
#define  LINENUM        10      //定义DebugUI行数

typedef enum
{
    MYKEY_L,  //左
    MYKEY_R,  //右
    MYKEY_U,  //上
    MYKEY_D,  //下
    MYKEY_M,  //中
    MYKEY_MAX,
} MYKEY_e;

typedef enum
{
    ALLFREE,
    LPRESS,
    RPRESS,
    UPRESS,
    DPRESS,
    MPRESS,
} MYKEY_STATE_e;

typedef enum
{
    DIAL1,
    DIAL2,
    DIAL3,
    DIAL4,
    DIAL_MAX,
} DIAL_e;

typedef enum
{
    LED1,
    LED2,
    LED3,
    LED_MAX,
} LED_e;
void    MyKeyInit();
void    DialInit();
uint8  GetDial();
void    DebugUI();

void Beep_Init();
void Beep_On();
void Beep_Off();
//void Led_Init();
//void Led_Run();
MYKEY_STATE_e GetMyKey();
void test_key();
extern MYKEY_STATE_e keyrun;
extern int32 iValuable[PAGENUM][LINENUM];
extern float fValuable[PAGENUM][LINENUM];
extern int *iValue[PAGENUM][LINENUM];
extern float *fValue[PAGENUM][LINENUM];

extern PIN_enum MYKEY_PTxn[MYKEY_MAX];

#endif

