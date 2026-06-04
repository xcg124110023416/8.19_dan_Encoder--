#include "Process.h"
#include "headfile.h"

int16 m,aa,bb,cc,dd,xx,yy,zz;

float step = 0;


#define x_leng 35
#define y_leng 25

int text_angle2,last_text_angle2;
extern int time_int_i;
int apose;

int coo_xarray[30] = {1}; //初始点，此x值与y值勿改，路径规划不能为负数和0
int coo_yarray[30] = {1};

//int coo_xarray[20] = {1,6,5,  2,6, 13,18,23,16,20,22,15,12 };
//int coo_yarray[20] = {1,3,8 ,17,18,16,16,15,11,9, 2, 4, 7};

float text_pid,text_angle=999;
int flag_angle_distance=0;
uint8 stuck_i=0,rightmove_i=0,leftmove_i=0;


unsigned char s[21],best_i;
float dis;
void banyun_ljguihua()
{
  int temp_x,temp_y;
	float temp_dis=9999;
	for(int i=1;i<flag_lastcoo;i++){
		if(s[i]){
			continue;
		}
		temp_x = coo_xarray[i]-coord_x_integral;   //车子自身的坐标
		temp_y = coo_yarray[i]-coord_y_integral;
		dis = sqrt(temp_y*temp_y+temp_x*temp_x);
		if(temp_dis>dis){
			temp_dis = dis;
			best_i = i;	
		}
	}
		s[best_i] = 1;
}
	






//float Angle_Count_flag;





int i;

void liucheng(float aim_Coordx,float aim_Coordy )   //跑图流程
{
	int send_i=0,jiuzhen_i=20,angle_i=500,tss=0;	

	uint8 jiting_flag=1,close_i=0,first_jud=0,jud_i=0,go_i=0;
	float gx_x=0,gx_y=0;
	int Angle_Count_flag=0;  //旋转标志位
	
	
	encoder_step=1;          //编码器标志位

		while((step==10*i&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
		{ 
			if(Angle_Count_flag==0)    //测试角度
			{	
				angle_nowcoord=Angle_Count(aim_Coordx,aim_Coordy);    //计算目标角度	
//			if(45<=angle_nowcoord&&angle_nowcoord<135){if(fabs(aim_Coordx-coord_x_integral)>3||fabs(aim_Coordy-coord_y_integral)>3) aim_Coordx=aim_Coordx-1;} 
//			else if(-45<=angle_nowcoord&&angle_nowcoord<45) {if(fabs(aim_Coordx-coord_x_integral)>3||fabs(aim_Coordy-coord_y_integral)>3) aim_Coordy=aim_Coordy-1;} 
//			else if(-135<=angle_nowcoord&&angle_nowcoord<-45) {if(fabs(aim_Coordx-coord_x_integral)>3||fabs(aim_Coordy-coord_y_integral)>3) aim_Coordx=aim_Coordx+1;} 
//			else if(135<=fabs(angle_nowcoord)&&fabs(angle_nowcoord<=180)) {if(fabs(aim_Coordx-coord_x_integral)>3||fabs(aim_Coordy-coord_y_integral)>3)aim_Coordy=aim_Coordy+1;} 
//			angle_nowcoord=Angle_Count(aim_Coordx,aim_Coordy);    //计算目标角度	
				Angle_Count_flag=1;
				encoder_step=0;
			}

			Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
				
			if(angle_nowcoord<-175||angle_nowcoord>175)
			{
				text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
			}
			else
			{
				text_angle=myCar_yaw_Change-angle_nowcoord;	
			}
			if(fabs(text_angle)<=0.8)angle_i--;	
		}     
	
	Motor_Stop();	
	
	angle_i=500;
	encoder_step=1;
	
	systick_delay_ms(15);
  uart_putchar(USART_1,'a');     //开始副纠正摄像头
		
	motor_step=1; //电机增量式输出使能
		
	step=10*i+1;
		
  while(step==10*i+1)                               //*************************************************************直跑至图片
	{
		Angle_Count(aim_Coordx,aim_Coordy);
		if(send_i==0)
		{
			send_i=1;
			if(angle_distance<=5)	go_i=1;
			else if(5<angle_distance&&angle_distance<=10)	go_i=2;
			else if(10<angle_distance&&angle_distance<=15)	go_i=3;
			else go_i=4;
		}	
			
		while(go_i==1)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>3.5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=0.5)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==2)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>4.25); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=0.6)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==3)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>4.5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=0.7)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==4)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=0.8)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
	}

		canshu();      //参数回归,正常直跑速度

//	systick_delay_ms(5);
		uart_putchar(USART_5,'a');   //开始主纠正摄像头
		uart_jz_flag=0;
	
		step = 10*i+2;
		while(step == 10*i+2)
		{
			if(uart_jz_flag==1)
			{
				uart_putchar(USART_1,'b');  //停止副纠正摄像头
				uart1_jz_flag=0;
				stuck_i=1;
				Beep_Off();
				break;
			}	
			else
			{
				 get_information_1();
				 dd=Turn_x_Control2();
				 cc=Turn_y_Control2();
//				 if(pose_y<=-2) xyz_pid(dd,cc,0);
//				 else
					 xyz_pid2(dd,cc,0);
			}
		}
		
		step=10*i+3;
	
		while(step==10*i+3&&stuck_i)
		{		
			get_information();
			xx=Turn_x_Control();
			yy=Turn_y_Control();
			xyz_pid2(xx,yy,0);
			if(rightmove_i) 
			{
				xyz_pid2(6000,0,0);
				systick_delay_ms(50);
				Motor_Stop();
				rightmove_i=0;
			}
			else if(leftmove_i)
			{
				xyz_pid2(-6000,0,0);
				systick_delay_ms(50);
				Motor_Stop();
				leftmove_i=0;
			}
		}

		Motor_Stop();
//		uart_putchar(USART_1,'b');  //停止副纠正摄像头
//		uart1_jz_flag=0;

		uart_putchar(USART_5,'b');  //停止主纠正摄像头纠正并开启识别
		get_result();
		uart_jz_flag=0;	
	
		pose_x = 0;
	  pose_y = 0;
		memset(uart_data1,'\0',sizeof(uart_data1));
		memset(uart_data,'\0',sizeof(uart_data));
		
		step=10*i+4;
	
		while(step==10*i+4)  //****************************************************************************坐标更新
		{

//		if(fabs(myCar_yaw_Change)<10)
//		{
//			coord_x_integral=aim_Coordx;
//			coord_y_integral=aim_Coordy-1.5;			
//		}		
//		if(myCar_yaw_Change>80&&myCar_yaw_Change<100)
//		{
//			coord_x_integral=aim_Coordx-1.5;
//			coord_y_integral=aim_Coordy;			
//		}
//		
//		if(fabs(myCar_yaw_Change)>170)
//		{
//			coord_x_integral=aim_Coordx;
//			coord_y_integral=aim_Coordy+1.5;			
//		}			
//		if(myCar_yaw_Change>-100&&myCar_yaw_Change<-80)
//		{
//			coord_x_integral=aim_Coordx+1.5;
//			coord_y_integral=aim_Coordy;			
//		}			

		
			if(myCar_yaw_Change>=0&&myCar_yaw_Change<=90)
			{
				gx_x=coord_x_integral=aim_Coordx-1.5*sin(Real_Angle);
				gx_y=coord_y_integral=aim_Coordy-1.5*cos(Real_Angle);	
			}		
			else if(myCar_yaw_Change>90&&myCar_yaw_Change<=180)
			{
				gx_x=coord_x_integral=aim_Coordx-1.5*sin(PI-Real_Angle);
				gx_y=coord_y_integral=aim_Coordy+1.5*cos(PI-Real_Angle);	
			}

			else if(myCar_yaw_Change<0&&myCar_yaw_Change>=-90)
			{
				gx_x=coord_x_integral=aim_Coordx+1.5*sin(-Real_Angle);
				gx_y=coord_y_integral=aim_Coordy-1.5*cos(-Real_Angle);		
			}			
			else if(myCar_yaw_Change>=-180&&myCar_yaw_Change<-90)
			{
				gx_x=coord_x_integral=aim_Coordx+1.5*sin(PI+Real_Angle);
				gx_y=coord_y_integral=aim_Coordy+1.5*cos(PI+Real_Angle);	
			}	
			break;
		}
		

//		systick_delay_ms(100000);
		
		
		
	 //************************************************************************搬运程序    
		PickUp();              
		systick_delay_ms(200);
		
		big_num=9;
		text_angle=999;
    encoder_step=0;
		
		step=10*i+5;
		
		while((step==10*i+5&&fabs(text_angle)>=0.5)||angle_i>0)        //*************************************旋转图片至场外
		{
			if(tuxiang==animal)           	 //动物
			{
				aim_Coordx=0;
				angle_nowcoord=-90;
			}
			else if(tuxiang==fruit)      		 //水果
			{
				aim_Coordx=x_leng;
				angle_nowcoord=90;
			}
			else if(tuxiang==transport)       // 交通工具
			{
				aim_Coordy=y_leng;   
				angle_nowcoord=0;
			}
			Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));
			text_angle=myCar_yaw_Change-angle_nowcoord;//目标角度与当前角度偏差
			if(fabs(text_angle)<=0.8)angle_i--;
		}
//		systick_delay_ms(100);	
		Motor_Stop();	
		
		encoder_step=1;
		systick_delay_ms(15);
		motor_step=1;
		
		step=10*i+6;	
		
	int dt_disx=999,dt_disy=999;	
		
	while(step==10*i+6)
	{
			if(tuxiang==animal)
			{
				dt_disx=fabs(aim_Coordx-coord_x_integral);
			}
			else if(tuxiang==fruit)
			{
				dt_disy=fabs(aim_Coordx-coord_x_integral);
			}
			else if(tuxiang==transport)
			{
				dt_disx=fabs(aim_Coordy-coord_y_integral);
			}

//			if(first_jud==0)
//			{
//				if(dt_disy<=3||dt_disx<=3) jud_i=1;
//				else jud_i=2;
//				first_jud=1;
//			}	
//			
//			if(jud_i==1)
//			{
				if(dt_disx==0||dt_disy==0)
					{
						Motor_Quickstop();
						LayDown();
						systick_delay_ms(100);
						motor_step=0;
						break;
					}
//			 }	
//		
//			else if(jud_i==2)
//			{
//				if((dt_disx<=3.5||dt_disy<=3.5)&&send_i == 1)
//					{
//						uart_putchar(USART_5,'l');   //开始2摄像头
//						send_i = 2;
//					}
//					if((dt_disx<=2||dt_disy<=2))
//					{
//						slow_down();
//					}
//					get_information();
//				if(pose_x || pose_y)
//					{	
//						if(pose_y>=-6) continue;
//						Motor_Quickstop();
//						LayDown(); 
//						systick_delay_ms(100);
//						break;
//					}
//			}	
		}
		
		motor_step=0;

		if(tuxiang==animal)
		{
			coord_x_integral=0;
			coord_y_integral=gx_y;
		}
		else if(tuxiang==fruit)
		{
			coord_x_integral=x_leng;
			coord_y_integral=gx_y;
		}
		else if(tuxiang==transport)
		{
			coord_y_integral=y_leng;
			coord_x_integral=gx_x;
		}
									
		canshu();         //参数回归
    systick_delay_ms(10);
		label_num = 0;
		big_num=0;
		
		systick_delay_ms(5);
		uart_putchar(USART_5,'e'); 
		uart_jz_flag=0;
		
	  pose_x = 0;
	  pose_y = 0;
		memset(uart_data1,'\0',sizeof(uart_data1));
		memset(uart_data,'\0',sizeof(uart_data));
}










void liucheng_banyun(int aim_Coordx,int aim_Coordy)
{
	int send_i=0,jiuzhen_i=20,angle_i=500,tss=0;	

	uint8 jiting_flag=1,close_i=0,first_jud=0,jud_i=0,go_i=0;
	float gx_x=0,gx_y=0;
	int Angle_Count_flag=0;  //旋转标志位
	
	encoder_step=1;          //编码器标志位

		while((step==10*i&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
		{ 
			if(Angle_Count_flag==0)    //测试角度
			{	
				angle_nowcoord=Angle_Count(aim_Coordx,aim_Coordy);    //计算目标角度	
				Angle_Count_flag=1;
				encoder_step=0;
			}

			Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
				
			if(angle_nowcoord<-175||angle_nowcoord>175)
			{
				text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
			}
			else
			{
				text_angle=myCar_yaw_Change-angle_nowcoord;	
			}
			if(fabs(text_angle)<=0.8)angle_i--;	
		}     
	
	Motor_Stop();	
	
	angle_i=500;
	encoder_step=1;
	motor_step=1; //电机增量式输出使能
		
	step=10*i+1;
  while(step==10*i+1)                               //*************************************************************直跑至图片
	{
		Angle_Count(aim_Coordx,aim_Coordy);
		if(angle_distance<=1)	
		{	
			Motor_Quickstop();
			systick_delay_ms(100);
			break;
		}	
	}
	motor_step=0; 
  encoder_step=0;
	
	step=10*i+2;
	while((step==10*i+2&&fabs(text_angle)>=2)||angle_i>0) //*****************************************旋转图片 
	{ 
		angle_nowcoord=0;
		Angle_run(Turn_Rate_Control(Change_Angle(0)));  //pid转目标角度
		
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=1)angle_i--;	
	}
		Motor_Stop();	
		canshu();
		encoder_step=1; 
		motor_step=1;
		angle_i=500;
		
		step=10*i+3;
		while(step==10*i+3)
		{
			if(coord_y_integral>27) 				//直跑
			{
					Motor_Quickstop();
	//				Laydown();
					systick_delay_ms(100);
					break;
			}	
		}
	motor_step=0;
	Angle_Count_flag=0;
	
	step=10*i+4;
	while((step==10*i+4&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 
		if(Angle_Count_flag==0)    //测试角度
		{	
			angle_nowcoord=Angle_Count(37,23);    //计算目标角度	
			Angle_Count_flag=1;
			encoder_step=0;
		}
		
		Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
			
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	}     

	Motor_Stop();
	canshu();
  encoder_step=1;
	motor_step=1; 
	
	step=10*i+5;
	while(step==10*i+5)                                 //*************************************************************直跑至图片
	{
		 Angle_Count(37,23);
	   if(angle_distance<=0.5)	
		 { 
				Motor_Quickstop();
//				Laydown();
				systick_delay_ms(100);
				break;
		 }
	}

	angle_i=500;
	motor_step=0;
	encoder_step=0;
	
	step=10*i+6;
	while((step==10*i+6&&fabs(text_angle)>=2)||angle_i>0) //*****************************************旋转图片 
	{ 
	  angle_nowcoord=-90;
	  Angle_run(Turn_Rate_Control(Change_Angle(-90)));  //pid转目标角度
		
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=1)angle_i--;	
	}
	Motor_Stop();	
	canshu();
	encoder_step=1; 
	motor_step=1;
	
	step=10*i+7;
	while(step==10*i+7)						//直跑
	{
		if(coord_x_integral<=-2)
		{
				Motor_Quickstop();
//				Laydown();
				systick_delay_ms(100);
				break;
		}	
	}	
	motor_step=0;
	canshu();
}













void liucheng_withoutpack(int aim_Coordx,int aim_Coordy )   //跑图流程
{
	int send_i=0,jiuzhen_i=10,angle_i=2000,go_i=0;	

	int jiting_flag=1,close_i=0;
	
	int Angle_Count_flag=0;  //旋转标志位
	encoder_step=1;          //编码器标志位
	
	
	while((step==10*i&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 
		if(Angle_Count_flag==0)    //测试角度
		{	
			angle_nowcoord=Angle_Count(aim_Coordx,aim_Coordy);    //计算目标角度	
			Angle_Count_flag=1;
			encoder_step=0;
		}
		
		Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
			
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	}     

	angle_i=500;
  encoder_step=1;
	step=10*i+1;
	uart_putchar(USART_1,'a');     //开始副纠正摄像头
	systick_delay_ms(100);
	
	motor_step=1; //电机增量式输出使能
//	do                                 //*************************************************************直跑至图片
//	{
//		Angle_Count(aim_Coordx,aim_Coordy);

//			if(3<angle_distance&&angle_distance<=5)
//			{
//			 slow_down();
//			}
//			else if(angle_distance<=3&&send_i == 0)
//			{
//				uart_putchar(USART_1,'a');     //开始副纠正摄像头
//				send_i = 1;
//			}
////			else if(angle_distance<=3) Motor_Quickstop();
//			
//			get_information_1();
//			if(pose_x || pose_y)	
//			{	
//				break;
//			}
////		}
//	}while((step==10*i+1)&&angle_distance>0); 
	
	
	
	while(step==10*i+1)                               //*************************************************************直跑至图片
	{
		Angle_Count(aim_Coordx,aim_Coordy);
		if(send_i==0)
		{
			send_i=1;
			if(angle_distance<=3.5) go_i=0;
			else if(3.5<angle_distance&&angle_distance<=7.5)	go_i=1;
			else if(7.5<angle_distance&&angle_distance<=12.5)	go_i=2;
			else if(12.5<angle_distance&&angle_distance<=20)	go_i=3;
			else if(angle_distance>20)	go_i=4;
		}	
		
		while(go_i==0)
		{	 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=1.5)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
			
		while(go_i==1)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>3.5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=1.75)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==2)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>4); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=2)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==3)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>4.5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=2.5)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
		
		while(go_i==4)
		{	
			do
			{
				Angle_Count(aim_Coordx,aim_Coordy);
				get_information_1();
			}while(angle_distance>5); 
			slow_down();
			Beep_On();
			if(pose_y)
			{
				motor_step=0;
				xyz_pid2(0,0,0);
				step=10*i+2;
				break;
			}
			else if(angle_distance<=3)
			{
				Motor_Quickstop();
				systick_delay_ms(100);
				break;
			}
		}
	}
	
	
	    step = 10*i+2;

	    motor_step=0;
	    canshu();      //参数回归,正常直跑速度

	uart_putchar(USART_5,'a');   //开始主纠正摄像头
                                                   //*******************************************副摄像头和主摄像头先后依次纠正

	
	
	
	while(step == 10*i+2)
		{
			if(uart_jz_flag==1)
			{
				uart_putchar(USART_1,'b');  //停止副纠正摄像头
				uart1_jz_flag=0;
				stuck_i=1;
				Beep_Off();
				break;
			}
			else
			{
				 get_information_1();
				 dd=Turn_x_Control2();
				 cc=Turn_y_Control2();
//				 if(pose_y<=-13&&abs(pose_x)<=3) xyz_pid(dd,cc,0);
//				 else 
					 xyz_pid2(dd,cc,0);
			}
		}
	
	
	
	while(step==10*i+2&&stuck_i)
		{	
			get_information();
			xx=Turn_x_Control();
			yy=Turn_y_Control();
//			if(abs(pose_y)<=10) xyz_pid(xx,yy,0); 
//			else	
				xyz_pid2(xx,yy,0);
			if(rightmove_i) 
			{
				xyz_pid2(8000,0,0);
				systick_delay_ms(50);
				Motor_Stop();
				rightmove_i=0;
			}
			else if(leftmove_i)
			{
				xyz_pid2(-8000,0,0);
				systick_delay_ms(50);
				Motor_Stop();
				leftmove_i=0;
			}
		}
	
	
//	static uint8 last_posex,last_posey;
//	uint8 dt_posex,dt_posey;
//	while((step==10*i+2)&&jiuzhen_i>0)				//(abs(pose_y)>=1 || abs(pose_x)>=1)				
//	{
////		if(uart_jz_flag==1)
////		{
////			if(close_i == 0)
////			{
////				uart_putchar(USART_1,'b');  //停止副纠正摄像头
////				uart1_jz_flag=0;
////				close_i = 1;
////			}
//			do	
//			{
//						get_information();
//						dt_posex=pose_x-last_posex;
//						dt_posey=pose_y-last_posey;
//						last_posex=pose_x;
//						last_posey=pose_y;
//				  	xx=Turn_x_Control();
//					  yy=Turn_y_Control();			
//						xyz_pid2(xx,yy,0);					
//			}while(dt_posex||dt_posey);

//			if((abs(pose_y))<=1&&abs(pose_x)<=2)jiuzhen_i--;			
////		}
////		else if(uart1_jz_flag==1)
////		{		
////				 dd=Turn_x_Control2();
////				 cc=Turn_y_Control2();
////				 xyz_pid2(1*dd,1*cc,0);
////				 get_information_1();	
////		}
//	}
		Motor_Stop();
    step=10*i+3;
	
	
		uart_putchar(USART_5,'b');  //停止主纠正摄像头纠正并开启识别
					
		get_result();
		uart_jz_flag=0;	


		while(step==10*i+3)  //****************************************************************************坐标更新
		{
//		if(fabs(myCar_yaw_Change)<10)
//		{
//			coord_x_integral=aim_Coordx;
//			coord_y_integral=aim_Coordy-1.5;			
//		}		
//		if(myCar_yaw_Change>80&&myCar_yaw_Change<100)
//		{
//			coord_x_integral=aim_Coordx-1.5;
//			coord_y_integral=aim_Coordy;			
//		}
//		
//		if(fabs(myCar_yaw_Change)>170)
//		{
//			coord_x_integral=aim_Coordx;
//			coord_y_integral=aim_Coordy+1.5;			
//		}			
//		if(myCar_yaw_Change>-100&&myCar_yaw_Change<-80)
//		{
//			coord_x_integral=aim_Coordx+1.5;
//			coord_y_integral=aim_Coordy;			
//		}			

		
		
		
		if(myCar_yaw_Change>=0&&myCar_yaw_Change<=90)
			{
				coord_x_integral=aim_Coordx-1.5*sin(Real_Angle);
				coord_y_integral=aim_Coordy-1.5*cos(Real_Angle);	
			}		
			else if(myCar_yaw_Change>90&&myCar_yaw_Change<=180)
			{
				coord_x_integral=aim_Coordx-1.5*sin(PI-Real_Angle);
				coord_y_integral=aim_Coordy+1.5*cos(PI-Real_Angle);	
			}

			else if(myCar_yaw_Change<0&&myCar_yaw_Change>=-90)
			{
				coord_x_integral=aim_Coordx+1.5*sin(-Real_Angle);
				coord_y_integral=aim_Coordy-1.5*cos(-Real_Angle);		
			}			
			else if(myCar_yaw_Change>=-180&&myCar_yaw_Change<-90)
			{
				coord_x_integral=aim_Coordx+1.5*sin(PI+Real_Angle);
				coord_y_integral=aim_Coordy+1.5*cos(PI+Real_Angle);	
			}	
		
		
		
		step=10*i+4;	
		}
		
		
		
		

		
    systick_delay_ms(100);		//此延时是为了将识别的信息通过无线通讯模块发出去
		label_num = 0;
		big_num=0;
	  pose_x = 0;
	  pose_y = 0;

		memset(uart_data1,'\0',sizeof(uart_data1));
		memset(uart_data,'\0',sizeof(uart_data));


}































void angleText()//旋转角度测试
{
	
	int angle_i=3500;
  int Angle_Count_flag=0;
	
	while((step==0&&fabs(text_angle)>=0.5)||angle_i>0)   //旋转图片 
		{ 
		
		last_text_angle2=text_angle2;
		
//		if(Angle_Count_flag==0)    //测试角度
//			{	
//			angle_nowcoord=Angle_Count(0,1);    //计算目标角度	
//			Angle_Count_flag=1;
//			}
		angle_nowcoord=90;
    Angle_run(Turn_Rate_Control(Change_Angle(90)));;
			if(angle_nowcoord<-175||angle_nowcoord>175)
			{
				text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
			}
      else
			{
			  text_angle=myCar_yaw_Change-angle_nowcoord;	
			}
		text_angle2=text_angle;	
		if(fabs(text_angle)<0.5)angle_i--;	

		}               
		Motor_Stop();		
		//Angle_Count_flag=0;
		
		step=1;	
		
		do                                    //跑一段距离
		{
//			while(flag_angle_distance==0)
//			{
//				Distance_Integral=0;		//坐标清零
//				Real_Distance=0;
//				flag_angle_distance=1;
//			}
		//	Motor_PidCorrect();
    //	Motor_Angle_PidCorrect();	
						motor_step=1;
		}while(step==1&&fabs(Real_Distance)<=5);
			motor_step=1;
		Motor_Stop();		
		Distance_Integral=0;		
		Real_Distance=0;
		flag_angle_distance=0;
		systick_delay_ms(10000);
}














void ruku()                           //******************************入库普通
{
	step=666;
	int angle_i=3500;
	int Angle_Count_flag=0;
  encoder_step=0;	
	while((step==666&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 
		if(Angle_Count_flag==0)    //测试角度
		{	
			angle_nowcoord=Angle_Count(1,1);    //计算目标角度	
			Angle_Count_flag=1;
			encoder_step=0;
		}
		
		Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
			
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	}     

	Motor_Stop();		
	angle_i=2000;
  encoder_step=1;

	step=667;

	systick_delay_ms(100);
	

	do                                 //*************************************************************直跑至图片
	{
		  Angle_Count(1,1);
		
	    motor_step=1;                    //中断里直跑	
	

	}while((step==667)&&angle_distance>=1); 


	Motor_Quickstop();
	systick_delay_ms(400);
	step = 668;
	angle_i=3500;

	motor_step=0;
//  Motor_Stop();


	  encoder_step=0;
	
while((step==668&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 

	  angle_nowcoord=180;
	  Angle_run(Turn_Rate_Control(Change_Angle(180)));  //pid转目标角度
		
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	} 
	

	Motor_Stop();		
  encoder_step=1;
	step=669;
	systick_delay_ms(100);
	flag_angle_distance=0;

	
		
    do                                    //*********************************************************跑一段距离
		{

			while(flag_angle_distance==0)
			{
				Distance_Integral=0;		//坐标清零
				Real_Distance=0;
				flag_angle_distance=1;
			}
		//	Motor_PidCorrect();
	Motor_Output(7000,7000, 7000,7000);
		}while(step==669&&fabs(Real_Distance)<=0.555);
    motor_step=0;
		Motor_Stop();
		Distance_Integral=0;		
		Real_Distance=0;
		flag_angle_distance=0;
		systick_delay_ms(500);
	
	  systick_delay_ms(10000);	
}






















void rukujiaozheng()         //*******************************************************入库矫正黄线
{
	int send_i=2;
	int jiuzhen_i=100;
	step=666;
	int angle_i=3500;
	int Angle_Count_flag=0;
  encoder_step=0;	
	while((step==666&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 
		if(Angle_Count_flag==0)    //测试角度
		{	
			angle_nowcoord=Angle_Count(3,3);    //计算目标角度	
			Angle_Count_flag=1;
			encoder_step=0;
		}
		
		Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
			
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	}     

	Motor_Stop();		
	angle_i=2000;
  encoder_step=1;

	step=667;
//	systick_delay_ms(100);
	

	do                                 //*************************************************************直跑至图片
	{
		  Angle_Count(3,3);
	    motor_step=1;                    //中断里直跑	
	}while((step==667)&&angle_distance>=1); 


	Motor_Quickstop();
	systick_delay_ms(100);
	step = 668;
	angle_i=100;

	motor_step=0;
//  Motor_Stop();
	encoder_step=0;
	
while((step==668&&fabs(text_angle)>=2)||angle_i>0) //*****************************************旋转图片 
	{ 

	  angle_nowcoord=-90;
	  Angle_run(Turn_Rate_Control(Change_Angle(-90)));  //pid转目标角度
		
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=1)angle_i--;	
	} 
	

  encoder_step=1;
	step=670;
//	systick_delay_ms(100);
	flag_angle_distance=0;
	Motor_Stop();		
	canshu();
	slow_down();
		QIWANG=20;
		do                                    //*************************************************************直跑至场外
		{
			Angle_Count(-2,3);
angle_nowcoord=-90;
  		motor_step=1;
			
			
			
//		if(angle_distance<=3.5)
//		{
//     slow_down();

//		}			
//			
			if(angle_distance<=3.5&&send_i == 2)
			{
				uart_putchar(USART_5,'l');   //开始2摄像头
				send_i = 3;
			}
			get_information();
			 if(pose_x || pose_y)
			{
					break;
			}
//						if(angle_distance<=5.5)    //减速
//					{
//						QIWANG=10;
//					}
//        if(angle_distance<=1)    //减速
//					{
//						KI=100;
//						QIWANG=20;
//						step++;
//					}
		}while(step==670);      //&&angle_distance>=-2
angle_nowcoord=-90;
		step=671;		
		angle_i=500;		
		Motor_Quickstop();
		systick_delay_ms(100);	
		motor_step=0;
		

		pose_x = 0;       //pose清零
	  pose_y = 0;

		memset(uart_data1,'\0',sizeof(uart_data1));
		memset(uart_data,'\0',sizeof(uart_data));
		
	
	
		
		

		
	
		
		
		
		
		
angle_i=1500;		
		
		
while((step==671&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 

	  angle_nowcoord=180;
	  Angle_run(Turn_Rate_Control(Change_Angle(180)));  //pid转目标角度
		
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	} 
	systick_delay_ms(15);	
	Motor_Stop();		
  encoder_step=1;
	step=672;
	flag_angle_distance=0;
	
			pose_x = 0;       //pose清零
	  pose_y = 0;

		memset(uart_data1,'\0',sizeof(uart_data1));
		memset(uart_data,'\0',sizeof(uart_data));
		
	
	canshu();
	slow_down();
		do                                    //*************************************************************直跑至场外
		{
			Angle_Count(1,-5);
  		motor_step=1;
		if(angle_distance<=2.5)
		{
     slow_down();
		}			

			
			if(angle_distance<=3.5&&send_i == 2)
			{
				
				uart_putchar(USART_5,'l');   //开始2摄像头
				send_i = 3;
			}
			get_information();
			 if(pose_x || pose_y)
			{
					break;
			}
//						if(angle_distance<=5.5)    //减速
//					{
//						QIWANG=10;
//					}
//        if(angle_distance<=1)    //减速
//					{
//						KI=100;
//						QIWANG=20;
//						step++;
//					}
		}while(step==672);      //&&angle_distance>=-2
		
	Motor_Quickstop();
		
systick_delay_ms(100);	
		  		motor_step=0;		
step=673;
//systick_delay_ms(100000);	
//	

//    do                                    //*********************************************************跑黄线一段距离
//		{
//			while(flag_angle_distance==0)
//			{
//				Distance_Integral=0;		//坐标清零
//				Real_Distance=0;
//				flag_angle_distance=1;
//			}
//		//	Motor_PidCorrect();
//			Motor_Output(7000,7000, 7000,7000);
//		}while(step==673&&fabs(Real_Distance)<=3.5);

//		Motor_Stop();		
//		Distance_Integral=0;		
//		Real_Distance=0;
//		flag_angle_distance=0;
//		systick_delay_ms(50000);
//		step++;


////		while(step==10*i+11)                 //**********************************************************偏航角和坐标更新
////		{
//////		coord_x_integral=aim_Coordx;//coord_x_integral        aim_Coordx
//////		coord_y_integral=aim_Coordy;
////		pose_x=0;
////		pose_y=0; 
////		Angle_Count_flag=0;
//////		BMX055_Change();
////		step++;	
////		}
//systick_delay_ms(500);
//LayDown();                  //***********************************************************************放下图片
////systick_delay_ms(1000);
	
	
	
	
	
	
	
		
    do                                    //*********************************************************跑一段距离
		{

			while(flag_angle_distance==0)
			{
				Distance_Integral=0;		//坐标清零
				Real_Distance=0;
				flag_angle_distance=1;
			}
		//	Motor_PidCorrect();
	Motor_Output(7000,7000, 7000,7000);
		}while(step==673&&fabs(Real_Distance)<=0.4);
    motor_step=0;
		Motor_Stop();
		Distance_Integral=0;		
		Real_Distance=0;
		flag_angle_distance=0;
//		systick_delay_ms(500);
		lcd_showint16(50,5,time_int_i);
	  systick_delay_ms(10000);	
}




























void yidian()         //*******************************************************入库矫正黄线
{

	step=888;
	int angle_i=1000;
	int Angle_Count_flag=0;
  encoder_step=0;	
	text_angle=999;
	while((step==888&&fabs(text_angle)>=0.8)||angle_i>0) //*****************************************旋转图片 
	{ 
		if(Angle_Count_flag==0)    //测试角度
		{	
			angle_nowcoord=Angle_Count(1,1);    //计算目标角度	
			Angle_Count_flag=1;
			encoder_step=0;
		}
		
		Angle_run(Turn_Rate_Control(Change_Angle(angle_nowcoord)));  //pid转目标角度
			
		if(angle_nowcoord<-175||angle_nowcoord>175)
		{
			text_angle=fabs(myCar_yaw_Change)-fabs(angle_nowcoord);	
		}
		else
		{
			text_angle=myCar_yaw_Change-angle_nowcoord;	
		}
		if(fabs(text_angle)<=0.8)angle_i--;	
	}     

	Motor_Stop();		
	angle_i=2000;
  encoder_step=1;

	step=889;
//	systick_delay_ms(100);
	
	int dt_disy=999;
	do                                 //*************************************************************直跑至图片
	{
			dt_disy = fabs(1 - coord_y_integral);
//		  Angle_Count(1,1);
	    motor_step=1;                    //中断里直跑	
	}while((step==889)&&dt_disy>=0.1); 


	Motor_Quickstop();
	systick_delay_ms(65);

	motor_step=0;
	encoder_step=0;
		canshu();
//		systick_delay_ms(10000);
}