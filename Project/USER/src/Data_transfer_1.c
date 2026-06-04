/*
 * Data_transfer.c
 *
 *  Created on: Dec 20, 2020
 *      Author: dell
 */
 #include "Data_transfer.h"
#include "headfile.h"
#define BYTE0(dwTemp)       (*(char *)(&dwTemp))
#define BYTE1(dwTemp)       (*((char *)(&dwTemp) + 1))
#define BYTE2(dwTemp)       (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp)       (*((char *)(&dwTemp) + 3))

unsigned char data_to_send[50];

static unsigned char RxBuffer[50];
static unsigned char RxState = 0;
int Debug_num1;
int Debug_num2;
uint8 RxData_uwb[9];
uint8 distance;
uint8 char1;
//各大上位机接口函数
uint8 put_flag = 0;
void receive_data_uwb(void)
{
      uint8 static RxState=0;
      uint8 ch=0;
         // uart_getchar(uart4,&char1);
      uart_getchar(USART_1,&ch);
//         uart_query(UART_0,&ch))
//    if(uart_getchar(uart4,&ch))
//    {
        if((RxState==0)&&(ch==0x6d))
        {
            RxState=1;
            RxData_uwb[0] = ch;
        }
        else if((RxState==1)&&(ch==0xd6))
        {
            RxState=2;
            RxData_uwb[1] = ch;
        }
        else if(RxState==2)
        {
            RxState=3;
            RxData_uwb[2] = ch;
        }
        else if(RxState==3)
        {
            RxState=4;
            RxData_uwb[3] = ch;
        }
        else if(RxState==4)
        {
            RxState=5;
            RxData_uwb[4] = ch;
        }
        else if(RxState==5)
        {
            RxState=6;
            RxData_uwb[5] = ch;
                 distance = (RxData_uwb[5]<<24)|(RxData_uwb[4]<<16)|(RxData_uwb[3]<<8)|RxData_uwb[2];
        }
        else if(RxState==6)
        {
            RxState = 7;
            RxData_uwb[6] = ch;

        }
        else if(RxState==7)
        {
            RxState = 8;
            RxData_uwb[7] = ch;


        }
        else if((RxState==8)&&(ch==0xff))
        {
            RxState = 0;
            RxData_uwb[8] = ch;
//          receive_qt_handle();
        }
        else
        {
            RxState = 0;
            for(uint8 i=0;i<9;i++)
                RxData_uwb[i]=0;
        }
//    }

}
void Data_Receive(unsigned char com_data)
{
  static unsigned char _data_len = 0,_data_cnt = 0;
  if(RxState==0&&com_data==0xAA)
  {
          RxState=1;
          RxBuffer[0]=com_data;
  }
  else if(RxState==1&&com_data==0xAF)
  {
          RxState=2;
          RxBuffer[1]=com_data;
  }
  else if(RxState==2&&com_data>0&&com_data<0XF1)
  {
          RxState=3;
          RxBuffer[2]=com_data;
  }
  else if(RxState==3&&com_data<50)
  {
          RxState = 4;
          RxBuffer[3]=com_data;
          _data_len = com_data;
          _data_cnt = 0;
  }
  else if(RxState==4&&_data_len>0)
  {
          _data_len--;
          RxBuffer[4+_data_cnt++]=com_data;
          if(_data_len==0)
          RxState = 5;
  }
  else if(RxState==5)
  {
          RxState = 0;
          RxBuffer[4+_data_cnt]=com_data;
          Data_Receive_Anl(RxBuffer,_data_cnt+5);
  }
  else
          RxState = 0;
}





void Data_Receive_Anl(unsigned char *data_buf,unsigned char num)
{                                                             //接收上位机数据解码
    unsigned char sum = 0;
    unsigned char i=0;
    for(i=0;i<(num-1);i++)
        sum += *(data_buf+i);
    if(!(sum==*(data_buf+num-1)))       return;     //判断sum
    if(!(*(data_buf)==0xAA && *(data_buf+1)==0xAF))     return;     //判断帧头
/////////////////////////////////////////////////////////////////////////////////////
    if(*(data_buf+2)==0X01)
    {
        if(*(data_buf+4)==0X01)
                  ;
//          MPU6050_CalOff_Acc();
        if(*(data_buf+4)==0X02)
                  ;
//          MPU6050_CalOff_Gyr();
//      if(*(data_buf+4)==0X03)
//      {MPU6050_CalOff_Acc();MPU6050_CalOff_Gyr();}
        if(*(data_buf+4)==0X04)
//          Cal_Compass();
                  ;
        if(*(data_buf+4)==0X05)
//          MS5611_CalOffset();
                  ;
    }
    if(*(data_buf+2)==0X02)
    {
        if(*(data_buf+4)==0X01)
        {
            //Send_PID1 = 1;
//          Send_PID2 = 1;
//          Send_PID3 = 1;
                  ;
        }
        if(*(data_buf+4)==0X02);
//          Send_Offset = 1;
    }
    if(*(data_buf+2)==0X10)                             //PID1
    {

    }
    if(*(data_buf+2)==0X11)                             //PID2
    {

            Data_Send_Check(sum);
    }
        if(*(data_buf+2)==0X12)                             //PID2
    {
            Data_Send_Check(sum);
    }
        if(*(data_buf+2)==0X13)                             //PID2
    {
            Data_Send_Check(sum);
    }
        if(*(data_buf+2)==0X14)                             //PID2
    {
            Data_Send_Check(sum);
    }
        if(*(data_buf+2)==0X15)                             //PID2
    {
            Data_Send_Check(sum);
    }
}

void Data_Send_MotoPWM(void)
{
    unsigned char _cnt=0;                                                       //发送PWM信息
    unsigned char sum = 0;
    unsigned char i=0;
        int pwm1,pwm2,pwm3,pwm4;
    pwm1= 1;
    pwm2= 2;
    pwm3= 3;
    pwm4= 4;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0x06;
    data_to_send[_cnt++]=0;
    data_to_send[_cnt++]=BYTE1(pwm1);
    data_to_send[_cnt++]=BYTE0(pwm1);
    data_to_send[_cnt++]=BYTE1(pwm2);
    data_to_send[_cnt++]=BYTE0(pwm2);
    data_to_send[_cnt++]=BYTE1(pwm3);
    data_to_send[_cnt++]=BYTE0(pwm3);
    data_to_send[_cnt++]=BYTE1(pwm4);
    data_to_send[_cnt++]=BYTE0(pwm4);

    data_to_send[3] = _cnt-4;


    for(i=0;i<_cnt;i++)
        sum += data_to_send[i];

    data_to_send[_cnt++]=sum;

    uart_putbuff (NIMINGUART,data_to_send,_cnt);
}

extern EulerAngleTypedef      SystemAttitudeRate;
void Data_Send_Line(UARTN_enum uartn)       //匿名上位机传数据
{
    unsigned char  _cnt=0;
        int temp = 0;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0x02;
    data_to_send[_cnt++]=0x00;

        temp=g_SpeedGetLeft1;                  //icm_acc_x    改这个
    data_to_send[_cnt++]=BYTE1(temp);          //高8位ACC
    data_to_send[_cnt++]=BYTE0(temp);          //低8位
        temp=g_SpeedGetRight1; 
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=g_SpeedGetLeft2;                  //3
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=g_SpeedGetRight2;                 //4
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=QIWANG;                           //5
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=RAngle_Output;                        //6
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=myCar_yaw_Change;
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=0;
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);
        temp=0;
    data_to_send[_cnt++]=BYTE1(temp);
    data_to_send[_cnt++]=BYTE0(temp);

    data_to_send[3] = _cnt-4;

    unsigned char  sum = 0;
    for(unsigned char i=0;i<_cnt;i++)
        sum += data_to_send[i];
    data_to_send[_cnt++] = sum;

    uart_putbuff (uartn,data_to_send,_cnt);
}

void Data_Send_PID1(void)
{                                                                         //发送PID参数
    unsigned char _cnt=0;
    unsigned int _temp;
    unsigned char sum = 0;
    unsigned char i=0;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0x10;
    data_to_send[_cnt++]=0;


        _temp=1;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[3] = _cnt-4;


    for(i=0;i<_cnt;i++)
        sum += data_to_send[i];

    data_to_send[_cnt++]=sum;

    uart_putbuff (NIMINGUART,data_to_send,_cnt);
}

//发送PID2
void Data_Send_PID2(void)
{
    unsigned char _cnt=0;
    unsigned int _temp;
    unsigned char sum = 0;
    unsigned char i=0;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0xAA;
    data_to_send[_cnt++]=0x11;
    data_to_send[_cnt++]=0;


    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);
    _temp = 0;
    data_to_send[_cnt++]=BYTE1(_temp);
    data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[3] = _cnt-4;


    for(i=0;i<_cnt;i++)
        sum += data_to_send[i];

    data_to_send[_cnt++]=sum;

    uart_putbuff (NIMINGUART,data_to_send,_cnt);
}

void Data_Send_Check(unsigned int check)
{                                                                           //校验
    unsigned char sum = 0;
    unsigned char i=0;
    data_to_send[0]=0xAA;
    data_to_send[1]=0xAA;
    data_to_send[2]=0xF0;
    data_to_send[3]=3;
    data_to_send[4]=0xBA;

    data_to_send[5]=BYTE1(check);
    data_to_send[6]=BYTE0(check);


    for(i=0;i<7;i++)
        sum += data_to_send[i];

    data_to_send[7]=sum;

        for(i=0;i<8;i++)
        {
           uart_putchar(NIMINGUART, data_to_send[i]);
        }
}





