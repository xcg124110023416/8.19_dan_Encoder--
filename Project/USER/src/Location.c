#include "Location.h"
#include "headfile.h"

#include "math.h"

uint8_t flag;
float myCar_yaw_Change,dt_myCar_yaw;

int angle_step,angle_nowcoord;    //目标角度

int location_x,location_y,last_location_x,lastlocation_y;
int replenish;

int pose_x,pose_y,pose_a;

float coord_x_integral=1,coord_y_integral=-2;

float smoothing_x,smoothing_y;
float angle_distance;


float angle_error,angle_error_P,angle_error_D,angle_errorr_Output,last_angle_error,last_last_angle_error,angle_error_I;

float Instant_Distance;
float Real_Angle;
float angle_coord;
float yellow_angle_error;


  

float Angle_P;   //800  1200             //转向串内环（左右）参数****************************************************************
float Angle_I;   //5    5
float Angle_D;   //0    30
  

float Change_Angle(float goal_angle)               //新位置式串环转向PID
{
	float Angle_Error,Last_Angle_Error;
	float Errorr_Output;	

	Angle_Error=goal_angle - myCar_yaw_Change;	

	if(Angle_Error>180)Angle_Error=goal_angle-myCar_yaw_Change-360;
	else if(Angle_Error<-180)Angle_Error=360+goal_angle-myCar_yaw_Change;
			
	static float ins=0;
	ins += Angle_Error;
	ins=ins>600?600:(ins<(-600)?(-600):ins);//限幅
	Errorr_Output=Angle_P*Angle_Error+Angle_I*ins+Angle_D*(Angle_Error-Last_Angle_Error);
	Last_Angle_Error=Angle_Error; 

	return Errorr_Output;
}


float RAngle_KP;       //80    120       //转向串外环（阻力）参数************************************************************
float RAngle_KD;       //1     1
float RAngle_Output;

extern EulerAngleTypedef      SystemAttitudeRate; 
float Turn_Rate_Control(float Errorr_Output )            //角加速度串环
{  
	float RAngle_Error;
	float RAngle_Error2;

	RAngle_Error=Errorr_Output/RAngle_KP-SystemAttitudeRate.Yaw; 
	RAngle_Output=RAngle_KP*RAngle_Error+RAngle_KD*(RAngle_Error-RAngle_Error2);
	
	RAngle_Error2=RAngle_Error;
	RAngle_Output=RAngle_Output>25000?25000:(RAngle_Output<(-25000)?(-25000):RAngle_Output);  
	
	return RAngle_Output;
}
		

void Angle_run(float Errorr_Output)                      //角度转向
{
	 int moter1,moter2,moter3,moter4;

	 moter1=RAngle_Output;
	 moter2=-RAngle_Output;
	 moter3=RAngle_Output;
	 moter4=-RAngle_Output;	
	 Motor_Output(moter1, moter2, moter3, moter4); 		 

}


void Yellow_Angle2(float return_angle_error)               //新位置式PID黄线矫正
{   
	 float Angle_Error,Last_Angle_Errer;
	 float Angle_P,Angle_I,Angle_D; 
	 float Errorr_Output;
	 float moter1,moter2,moter3,moter4;

	 if(return_angle_error>=0&&return_angle_error<=80)
	 yellow_angle_error=return_angle_error;
	 
	 if(return_angle_error>=100&&return_angle_error<=180)
	 yellow_angle_error=return_angle_error-180;			 
	 
	 Angle_Error=yellow_angle_error;
	 if(abs(yellow_angle_error)<=1)
		 {
			Angle_P=3800;		//2633
			Angle_D=100;
		 }
	 else if(abs(yellow_angle_error)>1&&abs(yellow_angle_error)<=3)
		 {
			Angle_P=1500;    //1000
			Angle_D=100;
		 }
	 else if(abs(yellow_angle_error)>3&&abs(yellow_angle_error)<=5)
		 {
			Angle_P=580;
			Angle_D=100;
		 } 
	 else if(abs(yellow_angle_error)>5&&abs(yellow_angle_error)<=8)
		{
			Angle_P=300;
			Angle_D=100;
		}
	 else
	 {
			Angle_P=230;
			Angle_D=100;
		}
		
	 Errorr_Output=Angle_P*Angle_Error+Angle_D*(Angle_Error-Last_Angle_Errer);
	 Last_Angle_Errer=Angle_Error; 

	 if(Errorr_Output>3800)Errorr_Output=3800;
	 if(Errorr_Output<-3800)Errorr_Output=-3800; 		 

	 moter1=Errorr_Output;
	 moter2=-Errorr_Output;
	 moter3=Errorr_Output;
	 moter4=-Errorr_Output;	
	 
	 Motor_Output(moter1, moter2, moter3, moter4); 	
}








float Angle_Control_x(float pose_error_x)             //xy姿态矫正，主摄像头,x方向
{
    float angle_error = 0.0 ,angle_error_P=0,angle_error_I=0,angle_error_D=0;       //左电机误差
	  int out_x;
    angle_error =pose_error_x;   //Left_Encoder ：编码器反馈值
		static float ins=0,last_angle_error=0;
		ins += angle_error;
	
	  if(abs(angle_error)<=2)//桌子   
		{
			angle_error_P=1800;		//23    
			angle_error_I=0;		//1    
			angle_error_D=0;		//5    
		}
		else if(abs(angle_error)==3)
		{
			angle_error_P=1200;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)==4)
		{
			angle_error_P=1000;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>4&&abs(angle_error)<=9)
		{
			angle_error_P=500;     //8
			angle_error_I=0;			//1
			angle_error_D=0;			//3
		}
//		else if(abs(angle_error)>6&&abs(angle_error)<9)
//		{
//			angle_error_P=500;      //5
//			angle_error_I=0;			//0
//			angle_error_D=0;			//2
//		}
		else
		{
			angle_error_P=500;			//4
			angle_error_I=0;			//0
			angle_error_D=0;			//0
		}
		

	
    angle_errorr_Output = angle_error_P* angle_error+ angle_error_I* ins+ angle_error_D*(angle_error - last_angle_error);
	
	
	  if(angle_errorr_Output > MOTOR_MAX)angle_errorr_Output=MOTOR_MAX;    //积分限幅
    if(angle_errorr_Output < MOTOR_MIN)angle_errorr_Output=MOTOR_MIN;
	
    last_angle_error = angle_error ;
    out_x=angle_errorr_Output;
  	return out_x;
} 






float Rate_x_Error;
float Rate_x_Error2;
float Rate_x_Output;
extern int g_SpeedGetLeft1,g_SpeedGetRight1;

float Turn_x_Control()                   //x串环
{      
	
	float Rate_x_KP=100;                //80
	float Rate_x_KD=0;                  //1
	
	if(20<fabs(pose_x)&&fabs(pose_x)<=30) Rate_x_KP=150;
	else if(12<fabs(pose_x)&&fabs(pose_x)<=20) Rate_x_KP=300; 
	else if(8<fabs(pose_x)&&fabs(pose_x)<=12) Rate_x_KP=400;
	else if(3<fabs(pose_x)&&fabs(pose_x)<=8) Rate_x_KP=800; 
	else if(fabs(pose_x)<=3) Rate_x_KP=500; 

	if(pose_x>=0)	Rate_x_Error=Angle_Control_x(pose_x)/Rate_x_KP-(g_SpeedGetLeft1+g_SpeedGetRight2)/2;       //Change_Angle(180)
	if(pose_x< 0)	Rate_x_Error=Angle_Control_x(pose_x)/Rate_x_KP+(g_SpeedGetRight1+g_SpeedGetLeft2)/2;       //Change_Angle(180)
	Rate_x_Output=Rate_x_KP*Rate_x_Error+Rate_x_KD*(Rate_x_Error-Rate_x_Error2);
	Rate_x_Error2=Rate_x_Error;
	Rate_x_Output=Rate_x_Output>15000?15000:(Rate_x_Output<(-15000)?(-15000):Rate_x_Output);   //7000
	
	return Rate_x_Output;
	
}








float Angle_Control_y(float pose_error_x)             //xy姿态矫正，主摄像头,y方向
{
    float angle_error = 0.0 ,angle_error_P=0,angle_error_I=0,angle_error_D=0;       //左电机误差
	  int out_x;
    angle_error =pose_error_x-4;   //Left_Encoder ：编码器反馈值
		static float ins=0,last_angle_error=0;
		ins += angle_error;
	
		
	  if(abs(angle_error)<=2)
		{
			angle_error_P=1300;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>2&&abs(angle_error)<=4)
		{
			angle_error_P=800;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>4&&abs(angle_error)<=6)
		{
			angle_error_P=550;     //8
			angle_error_I=0;			//1
			angle_error_D=0;			//3
		}
//		else if(abs(angle_error)>6&&abs(angle_error)<9)
//		{
//			angle_error_P=500;      //5
//			angle_error_I=0;			//0
//			angle_error_D=0;			//2
//		}
		else if(abs(angle_error)>6&&abs(angle_error)<10)
		{
			angle_error_P=350;      //5
			angle_error_I=0;			//0
			angle_error_D=0;			//2
		}
		else
		{
			angle_error_P=300;      //5
			angle_error_I=0;			//0
			angle_error_D=0;			//2
		}
		

    angle_errorr_Output = angle_error_P* angle_error+ angle_error_I* ins+ angle_error_D*(angle_error - last_angle_error);
	
	
	  if(angle_errorr_Output > MOTOR_MAX)angle_errorr_Output=MOTOR_MAX;    //积分限幅
    if(angle_errorr_Output < MOTOR_MIN)angle_errorr_Output=MOTOR_MIN;
	
    last_angle_error = angle_error ;
    out_x=angle_errorr_Output;
  	return out_x;
}



float Rate_y_Error;
float Rate_y_Error2;
float Rate_y_Output;
extern int g_SpeedGetLeft1,g_SpeedGetRight1,g_SpeedGetLeft2,g_SpeedGetRight2;

float Turn_y_Control()                   //y串环
{      
	
	float Rate_y_KP=100;              
	float Rate_y_KD=0; 
	
	if(10<fabs(pose_y)&&fabs(pose_y)<=15) Rate_y_KP=150; 
	else if (4<fabs(pose_y)&&fabs(pose_y)<=10) Rate_y_KP=500; 
	else if(fabs(pose_y)<=4) Rate_y_KP=300; 
	                
	
	if(pose_x>=0) Rate_y_Error=Angle_Control_y(pose_y)/Rate_y_KP-(g_SpeedGetRight1+g_SpeedGetLeft2)/2;       //Change_Angle(180)
	if(pose_x< 0) Rate_y_Error=Angle_Control_y(pose_y)/Rate_y_KP-(g_SpeedGetLeft1+g_SpeedGetRight2)/2;       //Change_Angle(180)
	Rate_y_Output=Rate_y_KP*Rate_y_Error+Rate_y_KD*(Rate_y_Error-Rate_y_Error2);
	Rate_y_Error2=Rate_y_Error;
	Rate_y_Output=Rate_y_Output>15000?15000:(Rate_y_Output<(-15000)?(-15000):Rate_y_Output);   //7000
	
	return Rate_y_Output;
	
}





float Angle_Control_z(float pose_error_x)             //xy姿态矫正，主摄像头,z方向
{
    float angle_error = 0.0 ,angle_error_P=0,angle_error_I=0,angle_error_D=0;       //左电机误差
	  int out_x;
    angle_error =pose_error_x;   //Left_Encoder ：编码器反馈值
		static float ins=0,last_angle_error=0;
		ins += angle_error;
    angle_error =pose_error_x;   //Left_Encoder ：编码器反馈值
		
	  if(abs(angle_error)==1)
		{
			angle_error_P=3200;		//1000
			angle_error_I=0;		//200
			angle_error_D=0;		//100
		}
		else if(abs(angle_error)==2)
		{
			angle_error_P=1600;		//520
			angle_error_I=0;		//100
			angle_error_D=0;		//100
		}
		else if(abs(angle_error)>2&&abs(angle_error)<=4)
		{
			angle_error_P=1125;			//240
			angle_error_I=0;		//50
			angle_error_D=0;		//80
		}
		else if(abs(angle_error)>4&&abs(angle_error)<=8)
		{
			angle_error_P=900;    //200
			angle_error_I=0;		//0
			angle_error_D=0;		//50
		}
//		else if(abs(angle_error)>8&&abs(angle_error)<=13)
//		{
//			angle_error_P=500;     //130
//			angle_error_I=0;			//0
//			angle_error_D=20;			//50
//		}
//		else if(abs(angle_error)>13&&abs(angle_error)<=25)
//		{
//			angle_error_P=250;     //90
//			angle_error_I=0;			//0
//			angle_error_D=0;			//0
//		}
//		else if(abs(angle_error)>25&&abs(angle_error)<=35)
//		{
//			angle_error_P=200;     //70
//			angle_error_I=0;			//0
////			angle_error_D=0;			//0
//		}
		else
		{
			angle_error_P=800;			//60
			angle_error_I=0;			//0
			angle_error_D=1000;			//0
		}
		
    
	
    angle_errorr_Output = angle_error_P* angle_error+ angle_error_I* ins+ angle_error_D*(angle_error - last_angle_error);
	
	
	  if(angle_errorr_Output > MOTOR_MAX)angle_errorr_Output=MOTOR_MAX;    //积分限幅
    if(angle_errorr_Output < MOTOR_MIN)angle_errorr_Output=MOTOR_MIN;
	
    last_angle_error = angle_error ;
    out_x=angle_errorr_Output;
  	return out_x;
}




float Rate_z_Error;
float last_Rate_z_Error;
float Rate_z_Output;

extern EulerAngleTypedef      SystemAttitudeRate; 
float Turn_z_Control()      //串级角加速度控制z
{
		float Rate_z_KP=150;//80
		float Rate_z_KD=0;//1
		Rate_z_Error=Angle_Control_z(pose_a)/Rate_z_KP-SystemAttitudeRate.Yaw;
		Rate_z_Output=Rate_z_KP*Rate_z_Error+Rate_z_KD*(Rate_z_Error-last_Rate_z_Error);
		last_Rate_z_Error=Rate_z_Error;
		Rate_z_Output=Rate_z_Output>8000?8000:(Rate_z_Output<(-8000)?(-8000):Rate_z_Output); 
		return Rate_z_Output;
}




float Angle_Control_x2(float pose_error_x)        //副摄像头x方向
{
    float angle_error = 0.0 ,angle_error_P=0,angle_error_I=0,angle_error_D=0;       //左电机误差
	  int out_x;
    angle_error =pose_error_x;   //Left_Encoder ：编码器反馈值
		static float ins=0,last_angle_error=0;
		ins += angle_error;
	
	  if(abs(angle_error)<=2)//桌子   
		{
			angle_error_P=2100;		//23    
			angle_error_I=0;		//1    
			angle_error_D=0;		//5    
		}
		else if(abs(angle_error)==3)
		{
			angle_error_P=1600;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>3&&abs(angle_error)<=4)
		{
			angle_error_P=1350;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>4&&abs(angle_error)<=9)
		{
			angle_error_P=1000;     //8
			angle_error_I=0;			//1
			angle_error_D=0;			//3
		}
//		else if(abs(angle_error)>6&&abs(angle_error)<9)
//		{
//			angle_error_P=500;      //5
//			angle_error_I=0;			//0
//			angle_error_D=0;			//2
//		}
		else
		{
			angle_error_P=800;			//4
			angle_error_I=0;			//0
			angle_error_D=0;			//0
		}
		

	
    angle_errorr_Output = angle_error_P* angle_error+ angle_error_I* ins+ angle_error_D*(angle_error - last_angle_error);
	
	
	  if(angle_errorr_Output > MOTOR_MAX)angle_errorr_Output=MOTOR_MAX;    //积分限幅
    if(angle_errorr_Output < MOTOR_MIN)angle_errorr_Output=MOTOR_MIN;
	
    last_angle_error = angle_error ;
    out_x=angle_errorr_Output;
  	return out_x;
} 






float Rate_x_Error2;
float Rate_x_Error22;
float Rate_x_Output2;
extern int g_SpeedGetLeft1,g_SpeedGetRight1;

float Turn_x_Control2()                   //  //副摄像头x串环
{      
	
	float Rate_x_KP=50;                //80
	float Rate_x_KD=0;                  //1
	
	if(pose_y>0)  Rate_x_KP=50;    
	else
	{	
		if(7<fabs(pose_x)&&fabs(pose_x)<=20)	Rate_x_KP=200;  
		else if(3<fabs(pose_x)&&fabs(pose_x)<=7)	Rate_x_KP=800;  
		else if(fabs(pose_x)<=3)	Rate_x_KP=300;
	}
	
	if(pose_x>=0)	Rate_x_Error2=Angle_Control_x2(pose_x)/Rate_x_KP-(g_SpeedGetLeft1+g_SpeedGetRight2)/2;       //Change_Angle(180)
	if(pose_x< 0)	Rate_x_Error2=Angle_Control_x2(pose_x)/Rate_x_KP+(g_SpeedGetRight1+g_SpeedGetLeft2)/2;       //Change_Angle(180)
	Rate_x_Output2=Rate_x_KP*Rate_x_Error2+Rate_x_KD*(Rate_x_Error2-Rate_x_Error22);
	Rate_x_Error22=Rate_x_Error2;
	Rate_x_Output2=Rate_x_Output2>15000?15000:(Rate_x_Output2<(-15000)?(-15000):Rate_x_Output2);   //7000
	
	return Rate_x_Output2;
	
}








float Angle_Control_y2(float pose_error_y)      //副摄像头y方向
{
    float angle_error = 0.0 ,angle_error_P=0,angle_error_I=0,angle_error_D=0;       //左电机误差
	  int out_x;
    angle_error =pose_error_y+15;   //Left_Encoder ：编码器反馈值
		static float ins=0,last_angle_error=0;
		ins += angle_error;
	
		
	  if(abs(angle_error)<=3)
		{
			angle_error_P=700;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>3&&abs(angle_error)<=5)
		{
			angle_error_P=500;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>5&&abs(angle_error)<=8)
		{
			angle_error_P=500;     //11		
			angle_error_I=0;			//1		
			angle_error_D=0;			//4		
		}
		else if(abs(angle_error)>8&&abs(angle_error)<10)
		{
			angle_error_P=350;     //8
			angle_error_I=0;			//1
			angle_error_D=0;			//3
		}
		else if(abs(angle_error)==10)
		{
			angle_error_P=350;     //8
			angle_error_I=0;			//1
			angle_error_D=0;			//3
		}	
		else if(abs(angle_error)>10&&abs(angle_error)<=15)
		{
			angle_error_P=350;      //5
			angle_error_I=0;			//0
			angle_error_D=0;			//2
		}
		else
		{
			angle_error_P=300;      //5
			angle_error_I=0;			//0
			angle_error_D=0;			//2
		}
		

    angle_errorr_Output = angle_error_P* angle_error+ angle_error_I* ins+ angle_error_D*(angle_error - last_angle_error);
	
	
	  if(angle_errorr_Output > MOTOR_MAX)angle_errorr_Output=MOTOR_MAX;    //积分限幅
    if(angle_errorr_Output < MOTOR_MIN)angle_errorr_Output=MOTOR_MIN;
	
    last_angle_error = angle_error ;
    out_x=angle_errorr_Output;
  	return out_x;
}



float Rate_y_Error2;
float Rate_y_Error22;
float Rate_y_Output2;
extern int g_SpeedGetLeft1,g_SpeedGetRight1,g_SpeedGetLeft2,g_SpeedGetRight2;

float Turn_y_Control2()                   //  //副摄像头y串环
{      
	float Rate_y_KP=50;                 //80
	float Rate_y_KD=0;                  //1
	
	

		if(7<pose_y&&pose_y<=10)	Rate_y_KP=100;  
		else if(3<pose_y&&pose_y<=7)	Rate_y_KP=200;  
		else if(0<pose_y&&pose_y<=3)	Rate_y_KP=250; 
		else if(pose_y==0) Rate_y_KP=300; 
		else if(-3<pose_y&&pose_y<0)	Rate_y_KP=400; 
		else if(-9<pose_y&&pose_y<=-3)	Rate_y_KP=500;
		else if(-13<pose_y&&pose_y<=-9)	Rate_y_KP=750;
		else if(pose_y<=-13)	Rate_y_KP=4000;

	

	
	if(pose_x>=0) Rate_y_Error2=Angle_Control_y2(pose_y)/Rate_y_KP-(g_SpeedGetRight1+g_SpeedGetLeft2)/2;       //Change_Angle(180)
	if(pose_x< 0) Rate_y_Error2=Angle_Control_y2(pose_y)/Rate_y_KP-(g_SpeedGetLeft1+g_SpeedGetRight2)/2;       //Change_Angle(180)
	Rate_y_Output2=Rate_y_KP*Rate_y_Error2+Rate_y_KD*(Rate_y_Error2-Rate_y_Error22);
	Rate_y_Error22=Rate_y_Error2;
	Rate_y_Output2=Rate_y_Output2>15000?15000:(Rate_y_Output2<(-15000)?(-15000):Rate_y_Output2);   //7000
	
	return Rate_y_Output2;
	
}






float Angle_Count(float coord_x_target,float coord_y_target)      //计算目标坐标与当前坐标角度
{
	  float dtx,dty;
	
	  dtx=coord_x_target-coord_x_integral; 
    dty=coord_y_target-coord_y_integral;
	  
	  angle_distance=sqrt(pow(dtx,2)+pow(dty,2));
	
	  if(dtx>=0)
			angle_coord=acos(dty/angle_distance);	
		else
			angle_coord=-acos(dty/angle_distance);	
	
		angle_coord=angle_coord*360/2/PI;
		
  	return angle_coord;
}


void Coord_Count(void)                                       //编码器计算车实时坐标
{
	 float coord_x,coord_y;	
	
	 Instant_Distance=Average_Pulse* Unit_Range_Pulse; 
	
	 Real_Angle=2*PI*myCar_yaw_Change/360.0;
		
	 coord_x=Instant_Distance*sin(Real_Angle)*5;
   coord_y=Instant_Distance*cos(Real_Angle)*5;
	
	 coord_x_integral+=coord_x;
	 coord_y_integral+=coord_y;
}


void BMX055_Change()                                         //陀螺仪更新
{
	if(abs(myCar_yaw-0)<=10)
		dt_myCar_yaw=myCar_yaw-0;
	
	if(abs(myCar_yaw-90)<=10)
		dt_myCar_yaw=myCar_yaw-90;
	
	if(abs(myCar_yaw-180)<=10)
		dt_myCar_yaw=myCar_yaw-180;
	
	if(abs(myCar_yaw+90)<=10)
		dt_myCar_yaw=myCar_yaw+90;
	
	if(abs(myCar_yaw+180)<=10)
		dt_myCar_yaw=myCar_yaw+180;
	myCar_yaw_Change=myCar_yaw-dt_myCar_yaw;
}


