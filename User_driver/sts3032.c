#include "sts3032.h"

static volatile uint8_t rxdata[16] = {0};
static uint16_t position[2] = {0};
/*
    * @brief 舵机自动校准函数，将当前位置设为2048中位
*/
void Servo_autoCalibrate(uint8_t ID)
{
    uint8_t data[8] = {0};

    data[0] = 0xff;
    data[1] = 0xff;
    data[2] = ID;
    data[3] = 0x04;
    data[4] = 0x03;
    data[5] = 0x28;
    data[6] = 0x80;

    /* 校验和随 ID 变化，不能写死（ID1 是 0x4F，ID2 是 0x4E） */
    uint8_t checksum = 0;
    for (uint8_t i = 2; i <= 6; i++) {
        checksum += data[i];
    }
    data[7] = (uint8_t)(~checksum);

    HAL_UART_Transmit(&huart2,data,8,100);
}
// /*
//     * @brief 写舵机单个寄存器（LEN=4：指令+地址+数据+校验）
//     * @param ID：舵机ID
//     * @param addr：寄存器地址
//     * @param value：写入值
// */
// static void Servo_WriteByte(uint8_t ID, uint8_t addr, uint8_t value)
// {
//     uint8_t data[8] = {0};

//     data[0] = 0xFF;                 // 字头
//     data[1] = 0xFF;                 // 字头
//     data[2] = ID;                   // ID
//     data[3] = 0x04;                 // 长度：指令+地址+数据+校验
//     data[4] = 0x03;                 // 指令：写
//     data[5] = addr;                 // 寄存器地址
//     data[6] = value;                // 写入值

//     uint8_t checksum = 0;
//     for (uint8_t i = 2; i <= 6; i++) {
//         checksum += data[i];
//     }
//     data[7] = (uint8_t)(~checksum); // 校验和

//     HAL_UART_Transmit(&huart2, data, 8, 100);
// }

void Servo_init(uint8_t ID)
{
    // HAL_UARTEx_ReceiveToIdle_DMA(&huart2,(uint8_t*)rxdata,sizeof(rxdata));
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx,DMA_IT_HT);
}
/*
    * @brief 控制舵机移动到指定位置
    * @param ID：舵机ID
    * @param Position：位置，范围为0到4095
*/
void Servo_ControlPosition(uint8_t ID, uint16_t Position)
{
    uint8_t data[13] = {0};   // 总共 13 个字节
    uint16_t Speed = 1000;    // 根据例程，速度设为 1000

    data[0] = 0xFF;                             // 字头
    data[1] = 0xFF;                             // 字头
    data[2] = ID;                               // ID (如果是 ID1 就是 0x01)
    data[3] = 0x09;                             // 长度 (固定为 9)
    data[4] = 0x03;                             // 指令：写
    data[5] = 0x2A;                             // 首地址：目标位置
    data[6] = (uint8_t)(Position & 0xFF);       // 位置低位 (例：2048 的 00)
    data[7] = (uint8_t)(Position >> 8);         // 位置高位 (例：2048 的 08)
    data[8] = 0x00;                             // 预留数据低
    data[9] = 0x00;                             // 预留数据高
    data[10] = (uint8_t)(Speed & 0xFF);         // 速度低位 (例：1000 的 E8)
    data[11] = (uint8_t)(Speed >> 8);           // 速度高位 (例：1000 的 03)

    // 自动计算校验和 (从 data[2] 加到 data[11])
    uint8_t checksum = 0;
    for(uint8_t i = 2; i <= 11; i++) {
        checksum += data[i];
    }
    data[12] = (uint8_t)(~checksum);            // 校验和 (例：D5)

    // 发送 13 个字节
    HAL_UART_Transmit(&huart2, data, 13, 100);
}
/* 发送"读当前位置"指令 */
void Servo_Send_Read(uint8_t ID)
{
    uint8_t cmd[8];
    cmd[0] = 0xFF;
    cmd[1] = 0xFF;
    cmd[2] = ID;
    cmd[3] = 0x04;   // LEN
    cmd[4] = 0x02;   // 读指令
    cmd[5] = 0x38;   // 当前位置寄存器
    cmd[6] = 0x02;   // 读 2 字节（应答共 8 字节，超出会撑爆接收缓冲）
    uint8_t checksum = 0;
    for (uint8_t i = 2; i <= 6; i++) {
        checksum += cmd[i];
    }
    cmd[7] = (uint8_t)(~checksum);
    HAL_UART_Transmit(&huart2, cmd, 8, 100);
}
void Servo_ReceivePosition(uint8_t ID1)
{
    Servo_Send_Read(ID1);
}
uint16_t* Servo_ReadPosition(void)
{
    return position;
}
/* 调试用：把收到的原始帧按十六进制从 USART1 打出去（一次发送，避免 printf 重入） */
static void Servo_DebugPrint(const uint8_t *buf, uint16_t len)
{
    static const char hex[] = "0123456789ABCDEF";
    char line[3 * 16 + 2 + 1];
    uint16_t n = 0;

    if (len > 16) len = 16;

    for (uint16_t i = 0; i < len; i++) {
        line[n++] = hex[buf[i] >> 4];
        line[n++] = hex[buf[i] & 0x0F];
        line[n++] = ' ';
    }
    line[n++] = '\r';
    line[n++] = '\n';

    HAL_UART_Transmit(&huart1, (uint8_t *)line, n, 100);
}

/* IDLE 回调：NORMAL 模式下 HAL 在调用本回调前已停掉 DMA 并把 RxState 恢复 READY，
 * 所以这里可以直接重新启动接收 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART2) return;

    uint16_t len = Size;
    if (len > sizeof(rxdata)) len = sizeof(rxdata);

    Servo_DebugPrint((const uint8_t *)rxdata, len);

    if (len >= 6 && rxdata[0] == 0xFF && rxdata[1] == 0xFF) {
        uint8_t checksum = 0;
        for (uint16_t i = 2; i < len - 1; i++) {
            checksum += rxdata[i];
        }
        checksum = (uint8_t)(~checksum);

        /* 校验和对 + 错误码为 0 + 是读指令的应答（8 字节）才解析位置；
           写指令的应答只有 6 字节，不能按位置解析 */
        if (checksum == rxdata[len - 1] && rxdata[4] == 0x00 && len >= 8) {
            uint16_t pos = (uint16_t)(rxdata[5] | ((uint16_t)rxdata[6] << 8));
            if (rxdata[2] == ID_one)      position[0] = pos;
            else if (rxdata[2] == ID_two) position[1] = pos;
        }
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, (uint8_t*)rxdata, sizeof(rxdata));
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}


/* ========================== 模块描述符 ========================== */
static int sts3032_mod_init(module_t *self)
{
    (void)self;
    // printf("123\r\n");

    static uint8_t toggle = 0;
    if (toggle == 0) {
            Servo_ControlPosition(0x02,2100);
            vTaskDelay(2);
            Servo_ControlPosition(0x01,2100);
            toggle = 1;
      }
    return 0;
}

static void sts3032_mod_deinit(module_t *self)
{
    (void)self;
    /* 停止空闲中断接收；重新 init 后恢复 */
    HAL_UART_AbortReceive(&huart2);
}
void sts3032_mod_Control(module_t *self)
{
    (void)self;
    uint8_t target = sts3032_receive_date();
    static uint8_t toggle = 0;

    /* 100ms 周期内交替下发：这次 ID2、下次 ID1，不再只执行一次 */
    if (toggle == 0) {
        Servo_ControlPosition(0x02, 1980 - target);
    } else {
        Servo_ControlPosition(0x01, 2048 + target);
    }
    toggle ^= 1;
}

module_t mod_sts3032 = {
    .name           = "sts3032",
    .init_order     = 0,
    .init           = sts3032_mod_init,
    .deinit         = sts3032_mod_deinit,
    .fast_tick      = NULL,
    .slow_tick      = sts3032_mod_Control,   
    .tick_period_ms = 100
};