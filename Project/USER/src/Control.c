#include "Control.h"
#include "headfile.h"	
	
struct pid_param_t PidInc1,PidInc2,PidInc3,PidInc4;
int KI3_step=1,KI4_step=1;


                                                 

int KP;     //0            //增量式电机参数***********************************************************************************
int KI;    //40       35
int KD;	

int KP2;     //0            //增量式电机参数
int KI2;    //40      60
int KD2;	

int KP3;     //1600  1600       //增量式电机参数
int KI3;    //45      60
int KD3;	

int KP4;     //1600        //增量式电机参数
int KI4;    //45     35
int KD4;

int QIWANG; //65     75












float jiaozheng_angle;        //用于串角度纠正


int motor1_out,motor2_out,motor3_out,motor4_out;


void xyz_pid2(int x,int y,int z)    //副摄像头矫正xyz
{
    int MAX=10000,MIN=-10000;
	
    motor1_out=y+x+z;
    motor2_out=y-x-z;
    motor3_out=y-x+z;
    motor4_out=y+x-z;
	
		if(motor1_out>=MAX)motor1_out=MAX;
  	if(motor1_out<=MIN)motor1_out=MIN;
	
		if(motor2_out>=MAX)motor2_out=MAX;
  	if(motor2_out<=MIN)motor2_out=MIN;	
	
		if(motor3_out>=MAX)motor3_out=MAX;
  	if(motor3_out<=MIN)motor3_out=MIN;
	
		if(motor4_out>=MAX)motor4_out=MAX;
  	if(motor4_out<=MIN)motor4_out=MIN;
	
	  Motor_Output(motor1_out, motor2_out, motor3_out, motor4_out);
}	


void jiuzhengangle_now()           //判断纠正旋转角度
{
	if(fabs(myCar_yaw_Change)<=45)
		jiaozheng_angle=0;
	if(myCar_yaw_Change>45&&myCar_yaw_Change<135)
		jiaozheng_angle=90;
	if(fabs(myCar_yaw_Change)>=135&&fabs(myCar_yaw_Change)<=180)
		jiaozheng_angle=180;	
	if(myCar_yaw_Change>-135&&myCar_yaw_Change<-45)  	
		jiaozheng_angle=-90;		
}

	

void xyz_pid(int xx,int yy, int zz)                     //主摄像头矫正xyz,zz实际未用
{
	int MAX=10000,MIN=-10000;

	jiuzhengangle_now();
	motor1_out=Turn_angle_Control_jiaozheng(yy+xx+zz);
	motor2_out=Turn_angle_Control_jiaozheng2(yy-xx-zz);
	motor3_out=Turn_angle_Control_jiaozheng(yy-xx+zz);
	motor4_out=Turn_angle_Control_jiaozheng2(yy+xx-zz);

	if(motor1_out>=MAX)motor1_out=MAX;
	if(motor1_out<=MIN)motor1_out=MIN;

	if(motor2_out>=MAX)motor2_out=MAX;
	if(motor2_out<=MIN)motor2_out=MIN;	

	if(motor3_out>=MAX)motor3_out=MAX;
	if(motor3_out<=MIN)motor3_out=MIN;

	if(motor4_out>=MAX)motor4_out=MAX;
	if(motor4_out<=MIN)motor4_out=MIN;

	Motor_Output(motor1_out, motor2_out, motor3_out, motor4_out);
}	


float Turn_angle_Control_jiaozheng(float Errorr_Output )           //矫正串环左电机
{      
	
	float Rate_Angle_Error2;
	float Rate_Angle_Error22;
	float Rate_Angle_Output2;
	float Rate_Angle_KP2=380;      
	float Rate_Angle_KD2=0;              
	
	if(myCar_yaw_Change>=0)
	{
		  Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2+(jiaozheng_angle-myCar_yaw_Change); 
	}
  else
	{
		if(-180<=myCar_yaw_Change&&myCar_yaw_Change<=-135)
			Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2-(jiaozheng_angle-fabs(myCar_yaw_Change));
		else	
			Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2+(jiaozheng_angle-myCar_yaw_Change);
	}
	Rate_Angle_Output2=Rate_Angle_KP2*Rate_Angle_Error2+Rate_Angle_KD2*(Rate_Angle_Error2-Rate_Angle_Error22);
	Rate_Angle_Error22=Rate_Angle_Error2;
	Rate_Angle_Output2=Rate_Angle_Output2>9000?9000:(Rate_Angle_Output2<(-9000)?(-9000):Rate_Angle_Output2); 
	
	return Rate_Angle_Output2;
}


float Turn_angle_Control_jiaozheng2(float Errorr_Output )         //矫正串环右电机
{      
	
	float Rate_Angle_Error2;
	float Rate_Angle_Error22;
	float Rate_Angle_Output2;
	float Rate_Angle_KP2=380;        
	float Rate_Angle_KD2=0;               
	
	if(myCar_yaw_Change>=0)
	{
	  Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2-(jiaozheng_angle-myCar_yaw_Change);
	}
  else
	{
		if(-180<=myCar_yaw_Change&&myCar_yaw_Change<=-135)
			Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2+(jiaozheng_angle-fabs(myCar_yaw_Change));
		else	
			Rate_Angle_Error2=Errorr_Output/Rate_Angle_KP2-(jiaozheng_angle-myCar_yaw_Change);
	}
	Rate_Angle_Output2=Rate_Angle_KP2*Rate_Angle_Error2+Rate_Angle_KD2*(Rate_Angle_Error2-Rate_Angle_Error22);
	Rate_Angle_Error22=Rate_Angle_Error2;
	Rate_Angle_Output2=Rate_Angle_Output2>9000?9000:(Rate_Angle_Output2<(-9000)?(-9000):Rate_Angle_Output2);
	
	return Rate_Angle_Output2;
}


float PidIncCtrl1(float error)                                    //左前电机增量式
{	
	PidInc1.out_p = KP * (error - PidInc1.last_error);  
	PidInc1.out_i = KI * error;           
//  if(PidInc1.out_i>=10000)	PidInc1.out_i=10000;
	PidInc1.out_d = KD * ((error - PidInc1.last_error) - PidInc1.last_derivative);  

	PidInc1.last_derivative = error - PidInc1.last_error;  
	PidInc1.last_error = error;                        

	PidInc1.out += (int)(PidInc1.out_p + PidInc1.out_i + PidInc1.out_d); 

	if(PidInc1.out > MOTOR_MAX)PidInc1.out=MOTOR_MAX;   
	if(PidInc1.out < MOTOR_MIN)PidInc1.out=MOTOR_MIN;
	return PidInc1.out;
}

float PidIncCtrl2(float error)                                    //右前电机增量式
{
	PidInc2.out_p = KP2 * (error - PidInc2.last_error); 
	PidInc2.out_i = KI2 * error;      

	PidInc2.out_d = KD2 * ((error - PidInc2.last_error) - PidInc2.last_derivative);   

	PidInc2.last_derivative = error - PidInc2.last_error;   
	PidInc2.last_error = error;                        

	PidInc2.out += (int)(PidInc2.out_p + PidInc2.out_i + PidInc2.out_d);

	if(PidInc2.out > MOTOR_MAX)PidInc2.out=MOTOR_MAX;
	if(PidInc2.out < MOTOR_MIN)PidInc2.out=MOTOR_MIN;
	return PidInc2.out;
}

float PidIncCtrl3(float error)                                    //左后电机增量式   
{
	if(KI3_step==1)
	{
	  if(g_SpeedGetLeft2>=60)KI3=3;
		KI3_step=0;
	}
	PidInc3.out_p = KP3 * (error - PidInc3.last_error);    
	PidInc3.out_i = KI3 * error;                        
	PidInc3.out_d = KD3 * ((error - PidInc3.last_error) - PidInc3.last_derivative);    

	PidInc3.last_derivative = error - PidInc3.last_error;
	PidInc3.last_error = error;

	PidInc3.out += (int)(PidInc3.out_p + PidInc3.out_i + PidInc3.out_d); 

	if(PidInc3.out > MOTOR_MAX)PidInc3.out=MOTOR_MAX;
	if(PidInc3.out < MOTOR_MIN)PidInc3.out=MOTOR_MIN;
	return PidInc3.out;
}

float PidIncCtrl4(float error)                                    //右后电机增量式
{
	if(KI4_step==1)
	{
	  if(g_SpeedGetRight2>=60)KI4=3;
		KI4_step=0;
	}
	PidInc4.out_p = KP4 * (error - PidInc4.last_error);    
	PidInc4.out_i = KI4 * error;                        
	PidInc4.out_d = KD4 * ((error - PidInc4.last_error) - PidInc4.last_derivative);    

	PidInc4.last_derivative = error - PidInc4.last_error; 
	PidInc4.last_error = error;                         

	PidInc4.out += (int)(PidInc4.out_p + PidInc4.out_i + PidInc4.out_d);   

	if(PidInc4.out > MOTOR_MAX)PidInc4.out=MOTOR_MAX;
	if(PidInc4.out < MOTOR_MIN)PidInc4.out=MOTOR_MIN;
	return PidInc4.out;
}







float Chasu_KP;                 //=8800  5000            //直跑角度串环左电机参数************************************************************
float Chasu_KD;                  //=50   50
      
float Chasu_Control(float Errorr_Output )                  
{      
	float Rate_Angle_Error1;
	float Rate_Angle_Error21;
	float Rate_Angle_Output1;

	
	float Angle_Error;
	
	
	 Angle_Error=angle_nowcoord - myCar_yaw_Change;	
	
	if(-180<=Angle_Error&&Angle_Error<=180) 
		Rate_Angle_Error1=Errorr_Output/Chasu_KP+ Angle_Error;    
	else  if(Angle_Error>180)	
		{
			Angle_Error=angle_nowcoord-myCar_yaw_Change-360;
			Rate_Angle_Error1=Errorr_Output/Chasu_KP+Angle_Error;
		}
	else if(Angle_Error<-180)	
		{
			Angle_Error=360+angle_nowcoord-myCar_yaw_Change;
			Rate_Angle_Error1=Errorr_Output/Chasu_KP+Angle_Error;
		}
	
	Rate_Angle_Output1=Chasu_KP*Rate_Angle_Error1+Chasu_KD*(Rate_Angle_Error1-Rate_Angle_Error21);	
	Rate_Angle_Error21=Rate_Angle_Error1;                                                                   
	Rate_Angle_Output1=Rate_Angle_Output1>15000?15000:(Rate_Angle_Output1<(-15000)?(-15000):Rate_Angle_Output1); 
	
	return Rate_Angle_Output1;
}





float Chasu_Control2(float Errorr_Output )                   //直跑角串环右电机
{      
	float Rate_Angle_Error2;
	float Rate_Angle_Error22;
	float Rate_Angle_Output2;
	
	float Angle_Error;
	
	Angle_Error=angle_nowcoord - myCar_yaw_Change;	
	
	
	if(-180<=Angle_Error&&Angle_Error<=180) 
		Rate_Angle_Error2=Errorr_Output/Chasu_KP- Angle_Error;      
	else if(Angle_Error>180)	
		{
			Angle_Error=angle_nowcoord-myCar_yaw_Change-360;
			Rate_Angle_Error2=Errorr_Output/Chasu_KP-Angle_Error;
		}
	else if(Angle_Error<-180)	
		{
			Angle_Error=360+angle_nowcoord-myCar_yaw_Change;
			Rate_Angle_Error2=Errorr_Output/Chasu_KP-Angle_Error;
		}
		
	Rate_Angle_Output2=Chasu_KP*Rate_Angle_Error2+Chasu_KD*(Rate_Angle_Error2-Rate_Angle_Error22);
	Rate_Angle_Error22=Rate_Angle_Error2;
	Rate_Angle_Output2=Rate_Angle_Output2>15000?15000:(Rate_Angle_Output2<(-15000)?(-15000):Rate_Angle_Output2);   //7000
	
	return Rate_Angle_Output2;
}

float RAngle_KP0;       //80    120       //直跑角加速度串外环参数************************************************************
float RAngle_KD0=1;       //1     1

extern EulerAngleTypedef      SystemAttitudeRate; 
float Rate_SControl(float Errorr_Output )            //角加速度串环
{  
	float RAngle_Error;
	float RAngle_Error2;
  float RAngle_Output;
	RAngle_Error=Errorr_Output/RAngle_KP0-SystemAttitudeRate.Yaw; 
	RAngle_Output=RAngle_KP0*RAngle_Error+RAngle_KD0*(RAngle_Error-RAngle_Error2);
	
	RAngle_Error2=RAngle_Error;
	RAngle_Output=RAngle_Output>25000?25000:(RAngle_Output<(-25000)?(-25000):RAngle_Output);   //7000
	
	return RAngle_Output;
}
////**************************************************************角并环左电机
//float SAngle_P=1000;                 //1000
//float SAngle_D=10;                   //50	

//float Turn_Rate_Control1(float Errorr_Output )                   //角并环左电机
//{      
//	float Rate_Angle_Error1;
//	float Rate_Angle_Error21;
//	float Rate_Angle_Output1;

//	
//	if(myCar_yaw_Change>=0)
//	{
//		Rate_Angle_Error1=(angle_nowcoord-myCar_yaw_Change);       //Change_Angle(180)
//	}
//  else 
//	{
//		if(-180<=myCar_yaw_Change&&myCar_yaw_Change<=-160)
//			Rate_Angle_Error1=-(angle_nowcoord-fabs(myCar_yaw_Change));
//		else
//		  Rate_Angle_Error1=(angle_nowcoord-myCar_yaw_Change);
//	}
//	
//	Rate_Angle_Output1=SAngle_P*Rate_Angle_Error1+SAngle_D*(Rate_Angle_Error1-Rate_Angle_Error21)+Errorr_Output;		//9000限幅p为5000,d为0
//	Rate_Angle_Error21=Rate_Angle_Error1;                                                                       //11000限幅p为3000,d为50
//	Rate_Angle_Output1=Rate_Angle_Output1>18000?18000:(Rate_Angle_Output1<(-18000)?(-18000):Rate_Angle_Output1);    //7000
//	
//	return Rate_Angle_Output1;
//	
//}


