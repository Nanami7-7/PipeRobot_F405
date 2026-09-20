/**
 * @file    bsp_rs485.h
 * @brief   USART3 + 自动收发 TTL-RS485 适配层
 */
#ifndef BSP_RS485_H
#define BSP_RS485_H

#include <stdint.h>

/* RS485 初始化和运行时资源错误。发送/接收接口仍保留原有 HAL 风格返回值。 */
enum bsp_rs485_result {
    BSP_RS485_OK = 0,
    BSP_RS485_ERR_INVALID = -1,
    BSP_RS485_ERR_MUTEX = -2,
    BSP_RS485_ERR_UART = -3,
    BSP_RS485_ERR_NOT_INITIALIZED = -4,
};

/**
 * @brief  初始化 RS485 驱动资源并校验串口格式。
 * @param  baudrate  波特率
 * @param  parity    校验方式；当前硬件配置只接受 'N'
 * @param  data_bits 数据位；当前硬件配置固定为 8
 * @param  stop_bits 停止位；当前硬件配置固定为 1
 * @retval BSP_RS485_OK 或 BSP_RS485_ERR_*。
 * @note   自动收发芯片不需要软件控制 DE/RE；该函数只创建互斥锁并确保
 *         USART3 的实际 HAL 配置与请求一致。必须在 osKernelInitialize()
 *         之后、调度器启动前调用。
 */
int BSP_Rs485_Init(uint32_t baudrate, char parity,
                   uint8_t data_bits, uint8_t stop_bits);

/* 保留统一接口；自动收发硬件下这两个函数为空操作。 */
void BSP_Rs485_SetRxMode(void);
void BSP_Rs485_SetTxMode(void);

/**
 * @brief  发送数据。HAL_UART_Transmit 返回前会等待发送完成（TC）。
 */
int BSP_Rs485_Send(const uint8_t *data, uint16_t len, uint32_t timeout);

int BSP_Rs485_SendString(const char *str);

/**
 * @brief  设置 USART3 波特率。
 * @note   当前驱动固定支持 19200 8N1；调用该函数会重新校验并配置 UART，
 *         不能在正在进行 Modbus 事务时调用。
 */
int BSP_Rs485_SetBaud(uint32_t baud);

/**
 * @brief  接收一个字节。
 * @retval 0 成功；-2 等待超时；-1 参数、互斥锁或 UART 错误。
 */
int BSP_Rs485_RecvByte(uint8_t *data, uint32_t timeout_ms);

/**
 * @brief  清空 UART 接收残留字节。
 * @retval 清除的字节数；失败返回负值。
 */
int BSP_Rs485_Flush(void);

#endif /* BSP_RS485_H */
