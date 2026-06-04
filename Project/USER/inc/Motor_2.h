#ifndef __MOTOR_H
#define __MOTOR_H

#include "common.h"


//一定要限幅，否则瞬间的正反转对电机冲击很大，很容易发热，一发热电机性能就改变，以前调的参数就没用了
#define MOTOR_MAX     25000
#define MOTOR_MIN    -25000
#define FREQ          13000


extern int motor_step;
extern int leftAA,rightAA,leftBB,rightBB; 

void Motor_PidCorrect2(void);
void MotorInit();
void Motor_Stop();
void Motor_Quickstop();
void Motor_Quickstop2();
void Motor_PidCorrect();
//void Motor_Angle_PidCorrect(void);
void slow_down();
void canshu();
void motor_en();
float Constrain_Float(float amt, float low, float high);
void Motor_Output(int32 leftA, int32 rightA, int32 leftB, int32 rightB);
void Motor_Restrict(float motor1, float motor2, float motor3, float motor4);
void bianmaqitext();
#endif
