/**
 * @file    uart_device.h
 * @brief   抽象 UART 设备接口（供 libmodbus 后端使用）
 */
#ifndef UART_DEVICE_H
#define UART_DEVICE_H

#include <stdint.h>

/** @brief UART 设备操作函数表 */
/** @brief UART 适配层操作表，libmodbus 通过它访问实际串口。 */
struct UART_Device {
  /* 注册表中的只读设备名称，例如 rs485。 */
  const char *name;
  /* 配置串口参数；成功返回 0。 */
  int (*Init)(struct UART_Device *pDev, int baud, char parity, int data_bit, int stop_bit);
  /* 发送一整帧；成功返回 0，失败返回负值。 */
  int (*Send)(struct UART_Device *pDev, uint8_t *datas, uint32_t len, int timeout);
  /* 接收一个字节；超时和底层错误由实现映射为负值。 */
  int (*RecvByte)(struct UART_Device *pDev, uint8_t *data, int timeout);
  /* 清理接收缓冲区，避免上一帧残留数据影响当前事务。 */
  int (*Flush)(struct UART_Device *pDev);
};

/**
 * @brief  按名称查找 UART 设备
 * @param  name  只读设备名称字符串
 * @retval 设备指针，未找到返回 NULL
 */
struct UART_Device *GetUARTDevice(const char *name);

#endif
