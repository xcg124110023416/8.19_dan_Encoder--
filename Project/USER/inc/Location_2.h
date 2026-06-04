#ifndef __LOCATION_H
#define __LOCATION_H

#include "common.h"

#define G       9.80665

extern int location_x,location_y,last_location_x,lastlocation_y;
extern float myCar_yaw_Change,dt_myCar_yaw;

extern float angle_error,angle_error_P,angle_error_D,angle_errorr_Output,last_angle_error;
extern float coord_x_integral,coord_y_integral;


extern float angle_coord;
extern float smoothing_x,smoothing_y;





extern float Angle_P,Angle_I,Angle_D;
extern float RAngle_KP,RAngle_KD;                  
extern float RAngle_Output;


extern float Angle_Error,Last_Angle_Errer;


extern int angle_step,angle_nowcoord;
extern int pose_x,pose_y,pose_a;


extern float angle_distance;

extern float Real_Angle;

extern float yellow_angle_error;



float Angle_Control(float goal_angle);
float Left_Speed_Control(float goal_angle);


//float Angle_Count();
float Angle_Count(float coord_x_target,float coord_y_target);
void Coord_Count(void);


float Angle_Control_x(float pose_error_x);
float Turn_x_Control();
float Angle_Control_y(float pose_error_x); 
float Turn_y_Control();
float Angle_Control_z(float pose_error_x);
float Turn_z_Control();
//float Angle_Control_xy2(float pose_error_x);
void Yellow_Angle2(float return_angle_error);
float Angle_Control_x2(float pose_error_x);
float Turn_x_Control2() ;
float Angle_Control_y2(float pose_error_x) ;
float Turn_y_Control2() ;
void BMX055_Change();
void Angle_run(float Errorr_Output);
float Change_Angle(float goal_angle);
float Angle_Distance_Count();
float Turn_Rate_Control(float Errorr_Output );


#endif
