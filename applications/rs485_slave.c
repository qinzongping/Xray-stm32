// /*
// * Copyright (c) 2006-2021, RT-Thread Development Team
// *
// * SPDX-License-Identifier: Apache-2.0
// *
// * Change Logs:
// * Date           Author       Notes
// * 2022-07-12     lenovo       the first version
// */
//#include "rs485_slave.h"
//#include <board.h>
//#define DBG_TAG "rs485_slave"
//#define DBG_LVL DBG_INFO
//#include <rtdbg.h>
//
////#define RS485_SLAVE_RE_PIN GET_PIN(B, 15)
////#define RS485_SLAVE_TX_EN() rt_pin_write(RS485_SLAVE_RE_PIN, PIN_HIGH)
////#define RS485_SLAVE_RX_EN() rt_pin_write(RS485_SLAVE_RE_PIN, PIN_LOW)
//
//#define HV_BOOST   5
//#define HI_BOOST   6
//
//static rt_device_t _dev = RT_NULL;
//static rt_sem_t _rx_sem = RT_NULL;
//
//#define TAB_MAX_NUM 40
//static uint8_t _tab_bits[TAB_MAX_NUM] = { 0,1,0,1,0, 1, 0, 1, 0, 1 };
//static uint8_t _tab_input_bits[TAB_MAX_NUM] = { 0,1,0, 1, 0, 1, 0, 1, 0, 1 };
//
//uint16_t _tab_registers[TAB_MAX_NUM] = {0,0,HV_BOOST,HI_BOOST};
//static uint16_t _tab_input_registers[TAB_MAX_NUM] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
//
//static rt_uint16_t hv_set_value,hi_set_value; //高压管压、管流值；
//static rt_uint16_t collimator_set_value;
//static rt_uint16_t collimator_m_value;
//static rt_uint16_t fite_set_value;
//static rt_uint16_t fite_m_value;
//static rt_uint16_t  hv_value1,hi_value2 ;
//static uint16_t hv_control;
//static uint16_t hv_set_control;
//static uint8_t power_sign;
//static uint8_t power_sign_set;
//static  rt_uint8_t S_set_year, S_set_month, S_set_date, S_set_hour, S_set_min,set_sec;
//static  rt_uint8_t year, month, date, hour, min, sec;
//static uint16_t temp_raw;
//static  int64_t  p;  // 用于中间计算的变量
//static rt_uint16_t vol_3v3,vol_5v,vol_pv,vol_pdv;
//static  float temperature, pressure;
//static rt_int16_t bat_value;
//static uint32_t latitude;//纬度
//static rt_int16_t lat_dir;
//static uint32_t longitude;//经度
//static rt_int16_t long_dir;
//static rt_int16_t gps_power;
//static rt_int16_t  gps_valid;
//static float altitude;
///**
// * @brief   从机回调函数
// * @param   ctx modbus 句柄
// * @param   slave_info 从机信息体
// * @return  =0:正常;
// *          <0:异常
// *             (-AGILE_MODBUS_EXCEPTION_UNKNOW(-255): 未知异常，从机不会打包响应数据)
// *             (其他负数异常码: 从机会打包异常响应数据)
// */
//static int slave_callback(agile_modbus_t *ctx, struct agile_modbus_slave_info *slave_info)
//{
//    int function = slave_info->sft->function;
//    int ret = 0;
//
//    switch (function)
//    {
//    case AGILE_MODBUS_FC_READ_COILS:
//    case AGILE_MODBUS_FC_READ_DISCRETE_INPUTS:
//    {
//        int address = slave_info->address;
//        int nb = slave_info->nb;
//        int send_index = slave_info->send_index;
//        int is_input = (function == AGILE_MODBUS_FC_READ_DISCRETE_INPUTS);
//
//        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
//        {
//            if (now_address >= 0 && now_address < TAB_MAX_NUM)
//            {
//                int index = now_address - 0;
//                agile_modbus_slave_io_set(ctx->send_buf + send_index, i,
//                        is_input ? _tab_input_bits[index] : _tab_bits[index]);
//            }
//        }
//    }
//        break;
//
//    case AGILE_MODBUS_FC_READ_HOLDING_REGISTERS:
//    case AGILE_MODBUS_FC_READ_INPUT_REGISTERS:
//    {
//        int address = slave_info->address;
//        int nb = slave_info->nb;
//        int send_index = slave_info->send_index;
//        int is_input = (function == AGILE_MODBUS_FC_READ_INPUT_REGISTERS);
//
//        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
//        {
//            if (now_address >= 0 && now_address < TAB_MAX_NUM)
//            {
//                int index = now_address - 0;
//                agile_modbus_slave_register_set(ctx->send_buf + send_index, i,
//                        is_input ? _tab_input_registers[index] : _tab_registers[index]);
//            }
//        }
//    }
//        break;
//
//    case AGILE_MODBUS_FC_WRITE_SINGLE_COIL:
//    case AGILE_MODBUS_FC_WRITE_MULTIPLE_COILS:
//    {
//        int address = slave_info->address;
//
//        if (function == AGILE_MODBUS_FC_WRITE_SINGLE_COIL)
//        {
//            if (address >= 0 && address < TAB_MAX_NUM)
//            {
//                int index = address - 0;
//                int data = *((int *) slave_info->buf);
//                _tab_bits[index] = data;
//            }
//        }
//        else
//        {
//            int nb = slave_info->nb;
//            for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
//            {
//                if (now_address >= 0 && now_address < TAB_MAX_NUM)
//                {
//                    int index = now_address - 0;
//                    uint8_t status = agile_modbus_slave_io_get(slave_info->buf, i);
//                    _tab_bits[index] = status;
//                }
//            }
//        }
//    }
//        break;
//
//    case AGILE_MODBUS_FC_WRITE_SINGLE_REGISTER:
//    case AGILE_MODBUS_FC_WRITE_MULTIPLE_REGISTERS:
//    {
//        int address = slave_info->address;
//
//        if (function == AGILE_MODBUS_FC_WRITE_SINGLE_REGISTER)
//        {
//            if (address >= 0 && address < TAB_MAX_NUM)
//            {
//                int index = address - 0;
//                int data = *((int *) slave_info->buf);
//                _tab_registers[index] = data;
//            }
//        }
//        else
//        {
//            int nb = slave_info->nb;
//            for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
//            {
//                if (now_address >= 0 && now_address < TAB_MAX_NUM)
//                {
//                    int index = now_address - 0;
//                    uint16_t data = agile_modbus_slave_register_get(slave_info->buf, i);
//                    _tab_registers[index] = data;
//                }
//            }
//        }
//
//    }
//        break;
//
//    case AGILE_MODBUS_FC_MASK_WRITE_REGISTER:
//    {
//        int address = slave_info->address;
//        if (address >= 0 && address < TAB_MAX_NUM)
//        {
//            int index = address - 0;
//            uint16_t data = _tab_registers[index];
//            uint16_t and = (slave_info->buf[0] << 8) + slave_info->buf[1];
//            uint16_t or = (slave_info->buf[2] << 8) + slave_info->buf[3];
//
//            data = (data & and) | (or & (~and));
//
//            _tab_registers[index] = data;
//        }
//    }
//        break;
//
//    case AGILE_MODBUS_FC_WRITE_AND_READ_REGISTERS:
//    {
//        int address = slave_info->address;
//        int nb = (slave_info->buf[0] << 8) + slave_info->buf[1];
//        uint16_t address_write = (slave_info->buf[2] << 8) + slave_info->buf[3];
//        int nb_write = (slave_info->buf[4] << 8) + slave_info->buf[5];
//        int send_index = slave_info->send_index;
//
//        /* Write first. 7 is the offset of the first values to write */
//        for (int now_address = address_write, i = 0; now_address < address_write + nb_write; now_address++, i++)
//        {
//            if (now_address >= 0 && now_address < TAB_MAX_NUM)
//            {
//                int index = now_address - 0;
//                uint16_t data = agile_modbus_slave_register_get(slave_info->buf + 7, i);
//                _tab_registers[index] = data;
//            }
//        }
//
//        /* and read the data for the response */
//        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
//        {
//            if (now_address >= 0 && now_address < TAB_MAX_NUM)
//            {
//                int index = now_address - 0;
//                agile_modbus_slave_register_set(ctx->send_buf + send_index, i, _tab_registers[index]);
//            }
//        }
//    }
//        break;
//
//    default:
//        ret = -AGILE_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
//        break;
//    }
//
//    return ret;
//}
//
//static rt_err_t rs485_ind_cb(rt_device_t dev, rt_size_t size)
//{
//
//    if (size > 0)
//    {
//        rt_sem_release(_rx_sem);
//    }
//    return RT_EOK;
//}
//
//int rs485_slave_send(uint8_t *buf, int len)
//{
////    rt_kprintf("Sending data: ");
////    for (int i = 0; i < len; i++)
////    {
////        rt_kprintf("%02X ", buf[i]);
////    }
////    rt_kprintf("\n");
//    rt_device_write(_dev, 0, buf, len);
//
//    return len;
//}
//
//int rs485_slave_receive(uint8_t *buf, int bufsz, int timeout, int bytes_timeout)
//{
//    int len = 0;
//    //rt_kprintf("rs485_slave_receive started. bufsz: %d, timeout: %d, bytes_timeout: %d\n", bufsz, timeout, bytes_timeout);
//    while (1)
//    {
//        //rt_kprintf("Waiting for data. Current len: %d\n", len);
//        rt_sem_control(_rx_sem, RT_IPC_CMD_RESET, RT_NULL);
//
//        int rc = rt_device_read(_dev, 0, buf + len, bufsz);
//        //rt_kprintf("Read result: %d\n", rc);
//        if (rc > 0)
//        {
//            timeout = bytes_timeout;
//            len += rc;
//            bufsz -= rc;
//            //rt_kprintf("Data received. len: %d, bufsz: %d\n", len, bufsz);
//            if (bufsz == 0)
//                break;
//
//            continue;
//        }
//
//        if (rt_sem_take(_rx_sem, rt_tick_from_millisecond(timeout)) != RT_EOK)
//        {
//            //rt_kprintf("Semaphore take timeout.\n");
//            break;
//        }
//
//        timeout = bytes_timeout;
//    }
//    //rt_kprintf("rs485_slave_receive ended. Total len: %d\n", len);
//    return len;
//}
//
//int rs485_slave_init(void)
//{
//    /* init config paras */
//    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
//
//    /* 删除 RS485 特定的引脚初始化 */
//    // rt_pin_mode(RS485_SLAVE_RE_PIN, PIN_MODE_OUTPUT); //初始化RE引脚
//    // RS485_SLAVE_TX_EN();
//
//    _rx_sem = rt_sem_create("rs485_slave", 0, RT_IPC_FLAG_FIFO); //串口阻塞用信号量
//    if (_rx_sem == RT_NULL)
//    {
//        LOG_E("create rs485_slave_sem failed.");
//        return -RT_ERROR;
//    }
//
//    /* step1： find serial device  */
//    _dev = rt_device_find("uart4");
//    if (_dev == RT_NULL)
//    {
//        LOG_E("can't find device uart4.");
//        rt_sem_delete(_rx_sem);
//        return -RT_ERROR;
//    }
//
//    /* step2： change serial config */
//    config.baud_rate = BAUD_RATE_115200;  //baud_rate 9600
//    config.data_bits = DATA_BITS_8;     //data_bits 8
//    config.stop_bits = STOP_BITS_1;     //stop_bits 1
//    config.bufsz = 1024;                //bufsz     512
//    config.parity = PARITY_NONE;        //parity    none
//
//    /* step3：  control serial config */
//    rt_device_control(_dev, RT_DEVICE_CTRL_CONFIG, &config);
//
//    /* step4：  set reback function */
//    rt_device_set_rx_indicate(_dev, rs485_ind_cb);        //回调函数
//
//    /* step5：  open serial device */
//    rt_device_open(_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);        //
//
//    return RT_EOK;
//}
//
//void print_hex(const char *tag, const uint8_t *buf, int len)
//{
//    char msg[256];  // 注意长度，确保能容纳
//    int offset = 0;
//
//    offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "%s[%d]: ", tag, len);
//    for (int i = 0; i < len; i++)
//    {
//        if (offset < sizeof(msg) - 4)
//        {
//            offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "%02X ", buf[i]);
//        }
//    }
//    offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "\r\n");
//
//    rt_device_write(_dev, 0, msg, rt_strlen(msg));
//}
//
//void rs485_slave_thread_entry(void *p)
//{
//    rs485_slave_init();
//
//    uint8_t ctx_send_buf[AGILE_MODBUS_MAX_ADU_LENGTH];
//    uint8_t ctx_read_buf[AGILE_MODBUS_MAX_ADU_LENGTH];
//
//    agile_modbus_rtu_t ctx_rtu;
//    agile_modbus_t *ctx = &ctx_rtu._ctx;
//    agile_modbus_rtu_init(&ctx_rtu, ctx_send_buf, sizeof(ctx_send_buf), ctx_read_buf, sizeof(ctx_read_buf));
//    agile_modbus_set_slave(ctx, 0x31);
//
//    // LOG_I("Running.");
//    _tab_input_registers[5] = 0x0005;
//
//    while (1)
//    {
//        // 等待信号量
//        if (rt_sem_take(_rx_sem, RT_WAITING_FOREVER) == RT_EOK)
//        {
//            // 读取数据
//            int read_len = rs485_slave_receive(ctx->read_buf, ctx->read_bufsz, 60, 20); // 20
//            if (read_len == 0)
//            {
//                // rt_kprintf("Receive timeout.\n");
//                continue;
//            }
//            else
//            {
//                // rt_kprintf("Received data length: %d\n", read_len);
//            }
//
//            // 处理数据
////            int rc = agile_modbus_slave_handle(ctx, read_len, 1, slave_callback, NULL);
//            int frame_length = 0;
//            int rc = agile_modbus_slave_handle(ctx, read_len, 1, slave_callback, NULL, &frame_length);
//            if (rc < 0)
//            {
//                // rt_kprintf("Receive failed. Error code:%d\n", -128 - rc);
//                continue;
//            }
//
//
////            fite_set_value = _tab_registers[0]; // 滤光片设置
////            collimator_set_value = _tab_registers[1];
////            hv_set_value = _tab_registers[2]; // 高压设置管压
////            hi_set_value = _tab_registers[3]/2; // 高压设置管流
////            lamp1_value = _tab_registers[4];  // 面光源1设置 0-99
////            lamp2_value = _tab_registers[5];  // 面光源2设置 0-99
////            safety_switch = _tab_registers[12]; // 安全开关设置
////            sigal = _tab_registers[13];
////            //_tab_registers[20] = collimator_m_value; // 准直器状态
////            //_tab_registers[19] = fite_m_value; // 滤光片状态
////            _tab_registers[21] = hv_adc_value; // 回读管压反馈参数
////            _tab_registers[22] = hi_adc_value*2; // 回读管流反馈参数
////            _tab_registers[23] = value; // 回读管流反馈参数
////            _tab_registers[33] = Door; // 安全开关返回参数
//            fite_set_value = _tab_registers[0]; // 滤光片设置
//            collimator_set_value = _tab_registers[1];
//            hv_set_value = _tab_registers[2]; // 高压设置管压
//            hi_set_value = _tab_registers[3]; // 高压设置管流
//            _tab_registers[4] = collimator_m_value; //
//            _tab_registers[5] = fite_m_value; //
//
//            power_sign_set = _tab_registers[6];//设置关机
//            _tab_registers[7] = power_sign;//关机信号
//            hv_set_control = _tab_registers[8];//打开高压 1 关闭高压 0
//            _tab_registers[9] = hv_control;//高压开关状态
//            S_set_year  =  _tab_registers[10];
//            S_set_month =  _tab_registers[11];
//            S_set_date  =  _tab_registers[12];
//            S_set_hour  =  _tab_registers[13];
//            S_set_min   =  _tab_registers[14];
////            set_sec   =  _tab_registers[15];
////            _tab_registers[16] = year;
////            _tab_registers[17] = month;
////            _tab_registers[18] = date;
////            _tab_registers[19] =hour;
////            _tab_registers[20] =min;
////            _tab_registers[21] = sec;
////            _tab_registers[22] = temp_raw;
////            _tab_registers[23] = (uint16_t)pressure;
////            _tab_registers[24]  =  hv_value1;   //回读管压值
////            _tab_registers[25]  =  hi_value2;   //回读管流值
////
////            _tab_registers[31] = bat_value;
//            _tab_registers[15] = year;
//            _tab_registers[16] = month;
//            _tab_registers[17] = date;
//            _tab_registers[18] =hour;
//            _tab_registers[19] =min;
//            _tab_registers[20] = temp_raw;
//            _tab_registers[21] = (uint16_t)pressure;
//            _tab_registers[22]  =  hv_value1;   //回读管压值
//            _tab_registers[23]  =  hi_value2;   //回读管流值
//
//            _tab_registers[26] = vol_3v3;
//            _tab_registers[27] = vol_5v;
//            _tab_registers[28] = vol_pv;
//            _tab_registers[29] = vol_pdv;
//
//            _tab_registers[30] = bat_value;
//            gps_power  =_tab_registers[31];
//            _tab_registers[32] = gps_valid;
//
//            _tab_registers[33] = (latitude >> 16) & 0xFFFF;
//            _tab_registers[34] = latitude & 0xFFFF;
//            _tab_registers[35] = lat_dir;
//            _tab_registers[36] = (longitude >> 16)& 0xFFFF;
//            _tab_registers[37] = longitude & 0xFFFF;
//            _tab_registers[38] = long_dir;
//            _tab_registers[39] = altitude;
//            // 返回数据
//            //print_hex("recv", ctx->read_buf, read_len);  // 打印接收到的数据
//            //print_hex("send", ctx->send_buf, rc);        // 打印发送出去的数据
//            rs485_slave_send(ctx->send_buf, rc);
//        }
//    }
//}
//
//int rs485_slave_app(void)
//{
//    rt_thread_t rs485_slave_thread = RT_NULL;
//
//    rs485_slave_thread = rt_thread_create("rs485_slave_app", rs485_slave_thread_entry, RT_NULL, 2048, 10, 10);
//    if (rs485_slave_thread == RT_NULL)
//    {
//        return RT_ERROR;
//    }
//    rt_thread_startup(rs485_slave_thread);
//
//    return RT_EOK;
//}
//
////INIT_APP_EXPORT(rs485_slave_app);
