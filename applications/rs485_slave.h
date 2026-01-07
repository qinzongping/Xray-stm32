/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-07-12     lenovo       the first version
 */
#ifndef APPLICATIONS_RS485_SLAVE_H_
#define APPLICATIONS_RS485_SLAVE_H_

#include <rtthread.h>
#include <rtdevice.h>
#include <stdint.h>
#include "agile_modbus.h"


int rs485_slave_init(void);
int rs485_slave_send(uint8_t *buf, int len);
int rs485_slave_receive(uint8_t *buf, int bufsz, int timeout, int bytes_timeout);



#endif /* APPLICATIONS_RS485_SLAVE_H_ */
