#ifndef PROCESS_H_
#define PROCESS_H_

#include "common.h"
#include "headfile.h"

#define animal 1
#define fruit 2
#define transport 3

extern int16 m,aa,bb,cc,dd;
extern float step;
extern int i;
extern unsigned char best_i;
extern int coo_xarray[30];
extern int coo_yarray[30];
extern uint8 stuck_i,rightmove_i,leftmove_i;
void liucheng(float aim_Coordx,float aim_Coordy );
void angleText();
void banyun_ljguihua();
void rukujiaozheng();
void ruku();
void yidian();
void liucheng_withoutpack(int aim_Coordx,int aim_Coordy );
void liucheng_banyun(int aim_Coordx,int aim_Coordy);
#endif