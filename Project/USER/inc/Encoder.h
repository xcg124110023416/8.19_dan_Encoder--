#ifndef __BIANMAQI_H__
#define __BIANMAQI_H__


#include "common.h"

                   







#define  Unit_Range_Pulse  0.0001801820236 //单位距离的脉冲数=实际距离 / 脉冲积分    0.0001688014311
#define  MI                5549.9432186               //  1/Unit_Range_Pulse //一米的脉冲  5924.12
#define  Coord_Unit        MI/5       //单位坐标（20cm）















//#define  Unit_Range_Pulse  0.000178929517     65速度 
//#define  MI                5588.792820583
//#define  Coord_Unit        MI/5           









//四电机编码器读值
extern int g_SpeedGetLeft1;
extern int g_SpeedGetLeft2;
extern int g_SpeedGetRight1;
extern int g_SpeedGetRight2;
extern int status1;

extern int encoder_step;


void SpeedGet1(void);
void SpeedGet2(void);
void Encoder_init();
void Clear_Encoder();
float Route_Count();


extern float real_speed1,real_speed2;
extern double Real_Distance,Average_Pulse;
extern double Distance_Integral;
#endif
