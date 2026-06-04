#ifndef UART_DATA_H_
#define UART_DATA_H_

#include "common.h"
#include "headfile.h"
extern uint8_t uart1_jz_flag,uart_jz_flag;

extern char uart_data[16],uart_data6[30],uart_data1[12],coo_i,coo_x,coo_y;
extern int uart_data_i,uart_data_i6,uart_data_i1;

extern int tuxiang,xxx;

extern int coo_xarray[30];
extern int coo_yarray[30];
extern unsigned char label_num,big_num;
extern uint8 msg[18];


extern uint8 example_rx_buffer;
extern lpuart_transfer_t   example_receivexfer;
extern lpuart_handle_t     example_g_lpuartHandle;


extern uint8 example_rx_buffer1;
extern lpuart_transfer_t   example_receivexfer1;
extern lpuart_handle_t     example_g_lpuartHandle1;


extern uint8 example_rx_buffer6;    //上位机串口6
extern lpuart_transfer_t   example_receivexfer6;
extern lpuart_handle_t     example_g_lpuartHandle6;
extern uint8 get_uart_i;

void example_uart_callback6(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData);
void example_uart_callback1(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData);
void example_uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData);
void get_information();
void get_information_1();
void get_result();
void get_information_loc();
void lj_run();
void get_A4loc();
void UartData_init();
void send_msg(UARTN_enum uartn, uint16 second, uint16 msecond);
void draw_line(unsigned int x1,unsigned int y1,unsigned int x2,unsigned int y2, unsigned char color);
void get_uart();
#endif
