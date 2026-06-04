/*
 * Data_transfer.h
 *
 *  Created on: Dec 20, 2020
 *      Author: dell
 */

#ifndef USER_DATA_TRANSFER_H_
#define USER_DATA_TRANSFER_H_
#include "headfile.h"

#define NIMINGUART      USART_2  
extern uint8 temp_recv;
extern int Debug_num1;
extern int Debug_num2;
extern uint8 distance;
extern uint8 char1;
extern uint8 RxData_uwb[9];
extern uint8 put_flag ;
void Data_Receive_Anl(unsigned char *data_buf,unsigned char num);
void receive_data_uwb(void);
void Data_Send_PID1(void);
void Data_Send_PID2(void);
void Data_Send_MotoPWM(void);
void Data_Send_Line(UARTN_enum uartn);//匿名上位机传数据

void Data_Send_Check(unsigned int check);


#endif /* USER_DATA_TRANSFER_H_ */
