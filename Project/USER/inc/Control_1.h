#ifndef __CONTROL_H
#define __CONTROL_H

#include "common.h"



extern int KP,KI,KD,KP2,KI2,KD2,KP3,KI3,KD3,KP4,KI4,KD4;      //增量式参数
extern int QIWANG;  
//extern int xx,yy,zz;
extern float Chasu_KP,Chasu_KD; 
extern float RAngle_KP0,RAngle_KD0;
struct pid_param_t
{
    float                kp;
    float                ki;
    float                kd;
    float                imax;           //积分限幅

    float                out_p;
    float                out_i;
    float                out_d;
    float                out;            //pid输出

    float                integrator;     //< 积分值
    float                last_error;     //< 上次误差
    float                last_derivative;//< 上次误差与上上次误差之差
    uint32_t             last_t;         //< 上次时间
};

float PidIncCtrl1(float error);
float PidIncCtrl2(float error);
float PidIncCtrl3(float error);
float PidIncCtrl4(float error);

float Turn_angle_Control_jiaozheng(float Errorr_Output );
float Turn_angle_Control_jiaozheng2(float Errorr_Output );
float Chasu_Control(float Errorr_Output );
float Chasu_Control2(float Errorr_Output );
float Rate_SControl(float Errorr_Output );


void xyz_pid(int xx,int yy, int zz);
void xyz_pid2(int x,int y,int z);
void jiuzhengangle_now();

//float Turn_angle_Control(float Errorr_Output );
//float Turn_angle_Control2(float Errorr_Output );
//float Turn_angle_Control3(float Errorr_Output );
//float Turn_angle_Control4(float Errorr_Output );

#endif
