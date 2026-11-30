#include "esp8266.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define max_byte 32 //单帧最大缓存长度

static char uart_rx_bytes[2][max_byte] = {0};
static volatile uint8_t rx_flag = 0; //有一帧数据，可以读取了
static uint16_t sts3032_target_data = 0;
static uint8_t uart_rx_byte = 0;
static volatile uint8_t write_index = 0;
static volatile uint8_t read_index = 0;
static uint8_t rx_len = 0; //当前帧已缓存的字节数（只在中断中使用）

void esp8266_start_init(void)
{
    rx_len = 0;
    rx_flag = 0;
    HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1);
}
void esp8266_deint(void)
{
    __HAL_UART_DISABLE_IT(&huart3,UART_IT_RXNE);
}

uint16_t sts3032_receive_date(void)
{
    return sts3032_target_data;
}

/*
 *@brief 接收8266的数据，解析 "H:<数值>" 帧
 */
void esp8266_receive(void)
{
    char *frame;
    uint8_t index;

    if (rx_flag == 0)
        return;

    rx_flag = 0;
    index = read_index;
    frame = uart_rx_bytes[index];

    if (strncmp(frame, "H:", 2) == 0)
    {
        sts3032_target_data = (uint16_t)atoi(frame + 2); 
        // printf("H:%u\r\n", (unsigned)sts3032_target_data);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char ch = (char)uart_rx_byte;

        if (ch == '\n')
        {
            /* 一帧结束：补结束符、发布这一帧并切到另一个缓冲区 */
            uart_rx_bytes[write_index][rx_len] = '\0';
            read_index = write_index;
            write_index ^= 1;
            rx_len = 0;
            rx_flag = 1;
        }
        else if (ch != '\r' && rx_len < max_byte - 1)
        {
            uart_rx_bytes[write_index][rx_len++] = ch;
        }

        HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1);
    }
}

/* 溢出/帧错误时 HAL 会中止接收，需要重新开启，否则会永久收不到数据 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        rx_len = 0;
        HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1);
    }
}


module_t mod_esp8266 = {
    .name           = "esp8266",
    .init_order     = 1,
    .init           = esp8266_start_init,
    .deinit         = esp8266_deint,
    .fast_tick      = NULL,
    .slow_tick      = esp8266_receive,   
    .tick_period_ms = 100
};