/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-07-24     RT-Thread    first version
 */

#include <rtthread.h>
#include "sensor_bs_bmp280.h"
#include "agile_modbus.h"
#include <rtdevice.h>
#include <drivers/adc.h>
#include <drivers/dac.h>
#include "ws2812binterface.h"
#include "agile_modbus.h"
#include "agile_modbus_rtu.h"
#include "agile_modbus_slave_util.h"

#define HV_BOOST    2048
#define HI_BOOST    3278

static rt_device_t _dev = RT_NULL;
static rt_sem_t _rx_sem = RT_NULL;

#define TAB_MAX_NUM 30
static uint8_t _tab_bits[TAB_MAX_NUM] = { 0,1,0,1,0,1,0,1,0,1 };
static uint8_t _tab_input_bits[TAB_MAX_NUM] = { 0,1,0,1,0,1,0,1,0,1 };

uint16_t _tab_registers[TAB_MAX_NUM] = {0,0,HV_BOOST,HI_BOOST};
static uint16_t _tab_input_registers[TAB_MAX_NUM] = {0};

/* 外部变量，业务逻辑相关 */
static uint16_t lamp1_value,lamp2_value;
static uint16_t Door;
static uint16_t collimator_set_value,fite_set_value,safety_switch;
static uint16_t collimator_value,fite_value,collimator_m_value1;

static rt_uint16_t hv_set_value,hi_set_value,value;
static rt_uint16_t hv_adc_value,hi_adc_value;
static rt_uint16_t collimator_m_value,fite_m_value;
static rt_uint16_t sige,sige1;

/* ------------------- Modbus 从机回调 ------------------- */
static int slave_callback(agile_modbus_t *ctx, struct agile_modbus_slave_info *slave_info)
{
    int function = slave_info->sft->function;
    int ret = 0;

    switch (function)
    {
    case AGILE_MODBUS_FC_READ_COILS:
    case AGILE_MODBUS_FC_READ_DISCRETE_INPUTS:
    {
        int address = slave_info->address;
        int nb = slave_info->nb;
        int send_index = slave_info->send_index;
        int is_input = (function == AGILE_MODBUS_FC_READ_DISCRETE_INPUTS);

        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
        {
            if (now_address >= 0 && now_address < TAB_MAX_NUM)
            {
                int index = now_address;
                agile_modbus_slave_io_set(ctx->send_buf + send_index, i,
                        is_input ? _tab_input_bits[index] : _tab_bits[index]);
            }
        }
    }
        break;

    case AGILE_MODBUS_FC_READ_HOLDING_REGISTERS:
    case AGILE_MODBUS_FC_READ_INPUT_REGISTERS:
    {
        int address = slave_info->address;
        int nb = slave_info->nb;
        int send_index = slave_info->send_index;
        int is_input = (function == AGILE_MODBUS_FC_READ_INPUT_REGISTERS);

        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
        {
            if (now_address >= 0 && now_address < TAB_MAX_NUM)
            {
                int index = now_address;
                agile_modbus_slave_register_set(ctx->send_buf + send_index, i,
                        is_input ? _tab_input_registers[index] : _tab_registers[index]);
            }
        }
    }
        break;

    case AGILE_MODBUS_FC_WRITE_SINGLE_COIL:
    case AGILE_MODBUS_FC_WRITE_MULTIPLE_COILS:
    {
        int address = slave_info->address;

        if (function == AGILE_MODBUS_FC_WRITE_SINGLE_COIL)
        {
            if (address >= 0 && address < TAB_MAX_NUM)
            {
                int data = *((int *) slave_info->buf);
                _tab_bits[address] = data;
            }
        }
        else
        {
            int nb = slave_info->nb;
            for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
            {
                if (now_address >= 0 && now_address < TAB_MAX_NUM)
                {
                    uint8_t status = agile_modbus_slave_io_get(slave_info->buf, i);
                    _tab_bits[now_address] = status;
                }
            }
        }
    }
        break;

    case AGILE_MODBUS_FC_WRITE_SINGLE_REGISTER:
    case AGILE_MODBUS_FC_WRITE_MULTIPLE_REGISTERS:
    {
        int address = slave_info->address;

        if (function == AGILE_MODBUS_FC_WRITE_SINGLE_REGISTER)
        {
            if (address >= 0 && address < TAB_MAX_NUM)
            {
                int data = *((int *) slave_info->buf);
                _tab_registers[address] = data;
            }
        }
        else
        {
            int nb = slave_info->nb;
            for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
            {
                if (now_address >= 0 && now_address < TAB_MAX_NUM)
                {
                    uint16_t data = agile_modbus_slave_register_get(slave_info->buf, i);
                    _tab_registers[now_address] = data;
                }
            }
        }
    }
        break;

    case AGILE_MODBUS_FC_MASK_WRITE_REGISTER:
    {
        int address = slave_info->address;
        if (address >= 0 && address < TAB_MAX_NUM)
        {
            uint16_t data = _tab_registers[address];
            uint16_t and = (slave_info->buf[0] << 8) + slave_info->buf[1];
            uint16_t or = (slave_info->buf[2] << 8) + slave_info->buf[3];
            data = (data & and) | (or & (~and));
            _tab_registers[address] = data;
        }
    }
        break;

    case AGILE_MODBUS_FC_WRITE_AND_READ_REGISTERS:
    {
        int address = slave_info->address;
        int nb = (slave_info->buf[0] << 8) + slave_info->buf[1];
        uint16_t address_write = (slave_info->buf[2] << 8) + slave_info->buf[3];
        int nb_write = (slave_info->buf[4] << 8) + slave_info->buf[5];
        int send_index = slave_info->send_index;

        for (int now_address = address_write, i = 0; now_address < address_write + nb_write; now_address++, i++)
        {
            if (now_address >= 0 && now_address < TAB_MAX_NUM)
            {
                uint16_t data = agile_modbus_slave_register_get(slave_info->buf + 7, i);
                _tab_registers[now_address] = data;
            }
        }

        for (int now_address = address, i = 0; now_address < address + nb; now_address++, i++)
        {
            if (now_address >= 0 && now_address < TAB_MAX_NUM)
            {
                agile_modbus_slave_register_set(ctx->send_buf + send_index, i, _tab_registers[now_address]);
            }
        }
    }
        break;

    default:
        ret = -AGILE_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
        break;
    }

    return ret;
}

/* ------------------- 串口收发 ------------------- */
static rt_err_t uart_rx_ind_cb(rt_device_t dev, rt_size_t size)
{
    if (size > 0)
        rt_sem_release(_rx_sem);
    return RT_EOK;
}

int uart_modbus_send(uint8_t *buf, int len)
{
    rt_device_write(_dev, 0, buf, len);
    return len;
}

int uart_modbus_receive(uint8_t *buf, int bufsz, int timeout, int bytes_timeout)
{
    int len = 0;
    while (1)
    {
        rt_sem_control(_rx_sem, RT_IPC_CMD_RESET, RT_NULL);
        int rc = rt_device_read(_dev, 0, buf + len, bufsz);
        if (rc > 0)
        {
            timeout = bytes_timeout;
            len += rc;
            bufsz -= rc;
            if (bufsz == 0)
                break;
            continue;
        }
        if (rt_sem_take(_rx_sem, rt_tick_from_millisecond(timeout)) != RT_EOK)
            break;
        timeout = bytes_timeout;
    }
    return len;
}

/* ------------------- 初始化 ------------------- */
int uart_modbus_init(void)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

    _rx_sem = rt_sem_create("modbus_sem", 0, RT_IPC_FLAG_FIFO);
    if (_rx_sem == RT_NULL)
    {
        LOG_E("create sem failed.");
        return -RT_ERROR;
    }

    _dev = rt_device_find("uart4");
    if (_dev == RT_NULL)
    {
        LOG_E("can't find device uart4.");
        rt_sem_delete(_rx_sem);
        return -RT_ERROR;
    }

    config.baud_rate = BAUD_RATE_115200;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.bufsz = 1024;
    config.parity = PARITY_NONE;

    rt_device_control(_dev, RT_DEVICE_CTRL_CONFIG, &config);
    rt_device_set_rx_indicate(_dev, uart_rx_ind_cb);
    rt_device_open(_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);

    return RT_EOK;
}

void print_hex(const char *tag, const uint8_t *buf, int len)
{
    char msg[256];  // 注意长度，确保能容纳
    int offset = 0;

    offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "%s[%d]: ", tag, len);
    for (int i = 0; i < len; i++)
    {
        if (offset < sizeof(msg) - 4)
        {
            offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "%02X ", buf[i]);
        }
    }
    offset += rt_snprintf(msg + offset, sizeof(msg) - offset, "\r\n");

    rt_device_write(_dev, 0, msg, rt_strlen(msg));
}

/* ------------------- Modbus 线程 ------------------- */
void uart_modbus_thread_entry(void *p)
{
    uart_modbus_init();

    uint8_t ctx_send_buf[AGILE_MODBUS_MAX_ADU_LENGTH];
    uint8_t ctx_read_buf[AGILE_MODBUS_MAX_ADU_LENGTH];

    agile_modbus_rtu_t ctx_rtu;
    agile_modbus_t *ctx = &ctx_rtu._ctx;
    agile_modbus_rtu_init(&ctx_rtu, ctx_send_buf, sizeof(ctx_send_buf),
                          ctx_read_buf, sizeof(ctx_read_buf));
    agile_modbus_set_slave(ctx, 0x31);

    while (1)
    {
        memset(ctx->read_buf, 0, ctx->read_bufsz);
        int read_len = uart_modbus_receive(ctx->read_buf, ctx->read_bufsz, 600, 200);
//        char msg[32];
//        rt_snprintf(msg, sizeof(msg), "read_len=%d\r\n", read_len);
//        rt_device_write(_dev, 0, msg, rt_strlen(msg));
        if (read_len == 0)
            continue;

//        int rc = agile_modbus_slave_handle(ctx, read_len, 1, slave_callback, NULL);
        int frame_length = 0;
        int rc = agile_modbus_slave_handle(ctx, read_len, 1, slave_callback, NULL, &frame_length);
//        char msg1[32];
//        rt_snprintf(msg1, sizeof(msg1), "rc_len=%d\r\n", rc);
//        rt_device_write(_dev, 0, msg1, rt_strlen(msg1));
        if (rc < 0)
            continue;

        /* 更新寄存器逻辑 (示例) */
        if (Door == 0)
            collimator_set_value = _tab_registers[1];

        fite_set_value = _tab_registers[0];
        hv_set_value   = _tab_registers[2];
        hi_set_value   = _tab_registers[3] / 2;
        lamp1_value    = _tab_registers[4];
        lamp2_value    = _tab_registers[5];
        safety_switch  = _tab_registers[12];

        _tab_registers[20] = 1;
        _tab_registers[19] = 2;
        _tab_registers[21] = 3;
        _tab_registers[22] = 4;
        _tab_registers[23] = 5;
        _tab_registers[33] = 6;
        //char msg2[64];
        //print_hex("recv", ctx->read_buf, read_len);  // 打印接收到的数据
        //print_hex("send", ctx->send_buf, rc);        // 打印发送出去的数据
        uart_modbus_send(ctx->send_buf, rc);

    }
}

int uart_modbus_app(void)
{
    rt_thread_t tid;
    tid = rt_thread_create("uart_modbus", uart_modbus_thread_entry, RT_NULL,
                           2048, 20, 10);
    if (tid == RT_NULL)
        return RT_ERROR;
    rt_thread_startup(tid);
    return RT_EOK;
}

INIT_APP_EXPORT(uart_modbus_app);



int bmp280_port(void);//bmp280初始化
rt_size_t Get_Data_Bmp280(void);//获取压力值

struct bmp280_dev bmp;

rt_uint32_t atmos = 0;  //大气压值
rt_uint32_t temp = 0;  //温度

//初始化空闲时间
#define SYSTEM_INIT_TIME 300

// 补偿参数（需要从传感器读取校准寄存器获得）
uint16_t dig_T1;     // unsigned short
int16_t dig_T2 ;      // signed short
int16_t dig_T3;      // signed short

int32_t t_fine = 0;          // 全局变量，用于温度和后续压力/湿度补偿

#define BATTERY_ADDR 0x0B     // 智能电池 SMBus 地址 0x16  // 0x76
#define CMD_SOC      0x08     // RelativeStateOfCharge 命令码
#define REG_VACTUAL   0x22
#define REG_XTARGET   0x2D
#define REG_DRVCTRL   0x00  // 假设0x00写1启动电机（GCONF的某个位启动）

static agile_modbus_t *ctx;
static struct rt_i2c_bus_device *i2c_bus = RT_NULL;
#define I2C_BUS_NAME "i2c1"

#define PWM_DEV_NAME        "pwm2"     // 对应 TIM2
#define PWM_DEV_CHANNEL     1          // 对应 Channel 1
#define PWM_PERIOD_US       20000      // 20ms周期（50Hz）
#define TARGET_PULSES 1280  // 1圈脉冲数（20*4*16）


#define PWM_PERIOD_US      5000    // 5ms 周期 = 200Hz
#define DUTY_MODE_1        1000    // 传动模式 1 - 20%
#define DUTY_MODE_2        2000    // 传动模式 2 - 40%
#define DUTY_NEUTRAL       1500    // 停止/中立 - 30%
#define LOOP_INTERVAL_MS   100     // 100ms 更新一次
#define PULSE_THRESHOLD_1  (TARGET_PULSES / 2)
#define PULSE_THRESHOLD_2  (TARGET_PULSES)

uint32_t step_interval_us = 0;  // 脉冲间隔时间，控制速度


typedef enum {
    DRIVE_STOP,
    DRIVE_MODE_1,
    DRIVE_MODE_2
} drive_mode_t;


#define STEP_PIN    GET_PIN(A, 15)   // 替换为实际 STEP 引脚
#define DIR_PIN     GET_PIN(C, 9)   // 替换为实际 DIR 引脚
#define EN_PIN      GET_PIN(C, 8)   // 如使用 Enable，可选
#define HALL_C_PIN  GET_PIN(B, 14)   // HALL_C_PB14
#define HALL_C_SWITCH  GET_PIN(C, 7)   // 霍尔开关 HALL_C_SWITCH

#define ADC_DEV_NAME        "adc1"
#define ADC_CH_VOLTAGE      0       // PA0
#define ADC_CH_CURRENT      1       // PA1

#define DAC_DEV_NAME1    "dac1"  // 管流调节

#define DAC_CH_HIC       1       // PA4
#define DAC_CH_HVC       2       // PA5

#define ADC_SAMPLE_TIMES 10       // 增加采样次数
#define ADC_SAMPLE_DELAY 30        // 每次采样间延时(ms)

extern TIM_HandleTypeDef htim2;
#define DUTY_CYCLE_RATIO 2

uint32_t read_encoder_pulse(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

void motor_timer_start(uint32_t freq_hz)
{
    uint32_t timer_clk = HAL_RCC_GetPCLK1Freq(); // e.g. 36MHz
    uint32_t total_ticks = timer_clk / freq_hz;

    uint32_t prescaler = (total_ticks / 1000);  // 目标是 Period = 1000
    uint32_t period = 1000 - 1;

    __HAL_TIM_DISABLE(&htim2);
    htim2.Init.Prescaler = prescaler - 1;
    htim2.Init.Period = period;
    HAL_TIM_Base_Init(&htim2);

    HAL_TIM_Base_Start_IT(&htim2);
}

int motor_start(void)
{
    motor_timer_start(1000);  // 1000Hz 步进频率
    return 0;
}


//步进控制函数
void step_motor_move(rt_uint32_t steps, rt_uint32_t speed_hz, rt_bool_t dir)
{
    rt_pin_write(DIR_PIN, dir);  // 设置方向

    rt_uint32_t delay_us = 1000000 / speed_hz / 2;  // 一半周期（占空比50%）

    for (rt_uint32_t i = 0; i < steps; i++)
    {
        rt_pin_write(STEP_PIN, PIN_HIGH);
        rt_hw_us_delay(delay_us);

        rt_pin_write(STEP_PIN, PIN_LOW);
        rt_hw_us_delay(delay_us);
    }
}

//主控循环 motor_control_loop1()
void motor_control_loop1(void)
{
    stepper_gpio_init();

    rt_uint32_t pulse_count = 0;
    rt_uint32_t target_pulses = 1000;

    while (1)
    {
        pulse_count = read_encoder_pulse();
        rt_kprintf("Current encoder count: %lu\n", pulse_count);

        if (pulse_count < target_pulses / 2)
        {
            step_motor_move(1, 1000, RT_TRUE);  // 快速推进
        }
        else if (pulse_count < target_pulses)
        {
            step_motor_move(1, 500, RT_TRUE);   // 慢速推进
        }
        else
        {
            rt_kprintf("Target reached, motor idle\n");
            rt_thread_mdelay(100);
        }
    }
}

rt_err_t battery_read_soc(uint8_t *soc)
{
    struct rt_i2c_bus_device *i2c_bus = rt_i2c_bus_device_find(I2C_BUS_NAME);
    if (i2c_bus == RT_NULL)
    {
        rt_kprintf("i2c1 not found!\n");
        return -1;
    }

    uint8_t cmd = 0x0D;
    uint8_t data = 0;

    struct rt_i2c_msg msgs[2];

    msgs[0].addr  = 0x0B;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf   = &cmd;
    msgs[0].len   = 1;

    msgs[1].addr  = 0x0B;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf   = &data;
    msgs[1].len   = 1;

    int ret = rt_i2c_transfer(i2c_bus, msgs, 2);
    if (ret == 2)
    {
        *soc = data;
        rt_kprintf("SOC: %d%%\n", *soc);
        return 0;
    }
    else
    {
        rt_kprintf("Read failed, ret = %d\n", ret);
        return -1;
    }

    cmd = 0x08;
    msgs[0].buf = &cmd;
    msgs[1].len = 2;  // 温度读2字节
    uint8_t temp_buf[2];
    msgs[1].buf = temp_buf;

    ret = rt_i2c_transfer(i2c_bus, msgs, 2);
    if (ret == 2)
    {
        *soc = data;
        rt_kprintf("SOC: %d%%\n", *soc);
        return 0;
    }
    else
    {
        rt_kprintf("Read failed, ret = %d\n", ret);
        return -1;
    }

}

void modbus_init(void)
{
    ctx = agile_modbus_rtu_init("/dev/uart1", 115200, 'N', 8, 1);  // Serial port parameters
    if (ctx == RT_NULL)
    {
        rt_kprintf("[Modbus] Creation failed!\n");
        return;
    }

    agile_modbus_set_slave(ctx, 1);  // Set target slave address (Modbus address of the motor driver)

    rt_kprintf("[Modbus] Initialization successful.\n");
}

void stepper_move(int position, int speed)
{
    if (ctx == RT_NULL)
    {
        rt_kprintf("[Modbus] Not initialized, cannot move.\n");
        return;
    }

    // Write speed
    if (agile_modbus_serialize_write_registers(ctx, REG_VACTUAL, 1, speed) < 0)
    {
        rt_kprintf("[Modbus] Failed to write speed!\n");
        return;
    }

    // Write target position
    if (agile_modbus_serialize_write_registers(ctx, REG_XTARGET, 1, position) < 0)
    {
        rt_kprintf("[Modbus] Failed to write position!\n");
        return;
    }

    // Start driver (assuming 0x01 is the start command)
    if (agile_modbus_serialize_write_registers(ctx, REG_DRVCTRL, 1, 0x01) < 0)
    {
        rt_kprintf("[Modbus] Failed to start driver!\n");
        return;
    }

    rt_kprintf("[Modbus] Stepper motor started: position=%d, speed=%d\n", position, speed);
}

void stepper_stop(void)
{
    if (ctx == RT_NULL)
    {
        rt_kprintf("[Modbus] Not initialized, cannot stop.\n");
        return;
    }

    if (agile_modbus_serialize_write_registers(ctx, REG_DRVCTRL, 1, 0x00) < 0)
    {
        rt_kprintf("[Modbus] Failed to stop driver!\n");
        return;
    }

    rt_kprintf("[Modbus] Motor stopped.\n");
}

void set_dac_voltage(const char *dac_name, rt_uint32_t channel, rt_uint32_t millivolts)
{
    rt_dac_device_t dac_dev = (rt_dac_device_t)rt_device_find(dac_name);
    if (dac_dev == RT_NULL)
    {
        rt_kprintf("DAC device %s not found!\n", dac_name);
        return;
    }

    rt_dac_enable(dac_dev, channel);

    rt_uint32_t value;

    if (millivolts > 3300)
        millivolts = 3300;

    value = millivolts * 4095 / 3300;

    if (value > 4095) value = 4095;
    rt_kprintf("millivolts=%d, dac_write_value=%d\n", millivolts, value);
    rt_dac_write(dac_dev, channel, value);

}

static rt_adc_device_t adc_dev = RT_NULL;

void adc_read_all(void)
{
//    rt_uint32_t value_volt = 0, value_current = 0;
//
//    adc_dev = (rt_adc_device_t)rt_device_find(ADC_DEV_NAME);
//    if (adc_dev == RT_NULL)
//    {
//        rt_kprintf("ADC device %s not found!\n", ADC_DEV_NAME);
//        return;
//    }
//
//    rt_adc_enable(adc_dev, ADC_CH_VOLTAGE);
//    rt_adc_enable(adc_dev, ADC_CH_CURRENT);
//    rt_thread_mdelay(5);  // 延时稳定
//    value_volt = rt_adc_read(adc_dev, ADC_CH_VOLTAGE);
//    value_current = rt_adc_read(adc_dev, ADC_CH_CURRENT);
//
//    rt_kprintf("gy(ADC0) = %d, gl(ADC1) = %d\n", value_volt, value_current);

    rt_uint32_t value_volt = 0, value_current = 0;
    rt_uint32_t sum_volt = 0, sum_current = 0;

    adc_dev = (rt_adc_device_t)rt_device_find(ADC_DEV_NAME);
    if (adc_dev == RT_NULL)
    {
        rt_kprintf("ADC device %s not found!\n", ADC_DEV_NAME);
        return;
    }

    rt_adc_enable(adc_dev, ADC_CH_VOLTAGE);
    rt_adc_enable(adc_dev, ADC_CH_CURRENT);


    rt_uint32_t sum_volt1 = rt_adc_read(adc_dev, ADC_CH_VOLTAGE);
    rt_uint32_t sum_current1 = rt_adc_read(adc_dev, ADC_CH_CURRENT);


    rt_kprintf("gy1(ADC0) = %d, gl1(ADC1) = %d\n", sum_volt1, sum_current1);

//    for (int i = 0; i < 10; i++)
//    {
//        sum_volt += rt_adc_read(adc_dev, ADC_CH_VOLTAGE);
//        sum_current += rt_adc_read(adc_dev, ADC_CH_CURRENT);
//        rt_thread_mdelay(50);  // 每次采样之间延时 2ms，避免太快
//
//        rt_kprintf("gy(sum_volt) = %d, gl(sum_current) = %d\n", sum_volt, sum_current);
//    }
//
//    value_volt = sum_volt / 10;
//    value_current = sum_current / 10;
//
//    rt_kprintf("gy(ADC0) = %d, gl(ADC1) = %d\n", value_volt, value_current);

}

/**
 * 读取 ADC 通道多次并取平均值
 * @param dev_name  ADC 设备名称（如 "adc1"）
 * @param channel   ADC 通道号（如 PA0 是 0，PA1 是 1）
 * @return          平均 ADC 值
 */
int adc_read_average_with_delay(const char *dev_name, rt_uint32_t channel, int sample_delay)
{
    rt_adc_device_t adc_dev;
    rt_uint32_t i, value = 0;

    adc_dev = (rt_adc_device_t)rt_device_find(dev_name);
    if (adc_dev == RT_NULL)
    {
        rt_kprintf("Cannot find %s device!\n", dev_name);
        return -1;
    }

    rt_adc_enable(adc_dev, channel);

    for (i = 0; i < ADC_SAMPLE_TIMES; i++)
    {
        value += rt_adc_read(adc_dev, channel);
        rt_thread_mdelay(sample_delay);
    }

    rt_adc_disable(adc_dev, channel);

    value /= ADC_SAMPLE_TIMES;

    return value;
}

// 控制步进电机以指定频率转动
void step_motor_run(rt_uint32_t freq_hz)
{
    rt_uint32_t interval_us;

    if (freq_hz == 0)
    {
        rt_kprintf("Frequency must be > 0\n");
        return;
    }

    interval_us = 1000000 / freq_hz;

    rt_kprintf("Motor run at freq: %d Hz, interval: %dus\n", freq_hz, interval_us);

    while (1)
    {
        rt_pin_write(STEP_PIN, 0);
        rt_hw_us_delay(2);                 // 脉宽，确保大于2μs
        rt_pin_write(STEP_PIN, 1);
        rt_hw_us_delay(interval_us -5);   // 间隔时间控制速度
    }
}

void step_motor_run2(rt_uint32_t freq_hz, rt_uint32_t rev_count)
{
    if (freq_hz == 0)
    {
        rt_kprintf("Frequency must be > 0\n");
        return;
    }

    if (rev_count == 0)
    {
        rt_kprintf("Revolution count must be > 0\n");
        return;
    }

    const rt_uint32_t steps_per_rev = 1280; // 例如1280步一圈（细分后）

    rt_uint32_t total_steps = rev_count * steps_per_rev;
    rt_uint32_t interval_us = 1000000 / freq_hz;

    rt_kprintf("Motor run at freq: %d Hz, rev: %d, total steps: %d\n", freq_hz, rev_count, total_steps);

    for (rt_uint32_t step = 0; step < total_steps; step++)
    {
        rt_pin_write(STEP_PIN, 0);
        rt_hw_us_delay(2);                 // 脉宽，确保大于2μs
        rt_pin_write(STEP_PIN, 1);
        if (interval_us > 5)
            rt_hw_us_delay(interval_us - 5);   // 间隔时间控制速度
    }

    rt_kprintf("Motor run complete\n");
}

TIM_HandleTypeDef htim2;

void MX_TIM2_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 72 - 1;  // 1 MHz 计数频率（假设主频 72MHz）
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 100 - 1;    // 总周期 = 100us
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.RepetitionCounter = 0;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_OnePulse_Init(&htim2, TIM_OPMODE_SINGLE);
}

void start_single_pulse(void)
{
    TIM_OnePulse_InitTypeDef sConfig = {0};

    sConfig.OCMode = TIM_OCMODE_PWM1;
    sConfig.Pulse = 30; // 高电平持续 30 us
    sConfig.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfig.ICPolarity = TIM_ICPOLARITY_RISING;
    sConfig.ICSelection = TIM_ICSELECTION_DIRECTTI;
    sConfig.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    sConfig.OCIdleState = TIM_OCIDLESTATE_RESET;
    sConfig.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    HAL_TIM_OnePulse_ConfigChannel(&htim2, &sConfig, TIM_CHANNEL_1, TIM_CHANNEL_1);

    HAL_TIM_OnePulse_Start(&htim2, TIM_CHANNEL_1);  // 启动一个单脉冲
}

// 每圈步数（根据细分设置）
#define STEPS_PER_REV  1280

// 初始化引脚
void step_motor_gpio_init(void)
{
    rt_pin_mode(STEP_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(DIR_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(EN_PIN,  PIN_MODE_OUTPUT);

    rt_pin_write(STEP_PIN, 0);
    rt_pin_write(DIR_PIN, 0);  // 正转
    rt_pin_write(EN_PIN,  0);  // 低电平使能
}

// 设置电机方向（0 正转，1 反转）
void step_motor_set_dir(rt_uint8_t dir)
{
    rt_pin_write(DIR_PIN, dir);
}

// 步进函数：指定频率、步数
void step_motor_run3(rt_uint32_t freq_hz, rt_uint32_t steps)
{
    if (freq_hz == 0 || steps == 0)
    {
        rt_kprintf("Invalid freq or steps\n");
        return;
    }

    rt_uint32_t interval_us = 1000000 / freq_hz;

    for (rt_uint32_t i = 0; i < steps; i++)
    {
        rt_pin_write(STEP_PIN, 1);
        rt_hw_us_delay(2); // 脉宽 ≥2us
        rt_pin_write(STEP_PIN, 0);
        rt_hw_us_delay(interval_us - 2);
    }

    rt_kprintf("Step motor run complete: %d steps @ %d Hz\n", steps, freq_hz);
}

// 按圈数转动
void step_motor_rotate(rt_uint8_t dir, rt_uint32_t rev_count, rt_uint32_t freq_hz)
{
    step_motor_set_dir(dir);
    step_motor_run3(freq_hz, rev_count * STEPS_PER_REV);
}


#define STEP_PWM_DEV        "pwm2"
#define STEP_PWM_CHANNEL    1           // TIM2_CH1 --> PA15
//#define DIR_PIN             GET_PIN(C, 9)
//#define EN_PIN              GET_PIN(C, 8)
//#define HUOER_PIN           GET_PIN(C, 7)

static struct rt_device_pwm *pwm_dev = RT_NULL;

void step_motor_pwm_init(void)
{

    // 初始化方向、使能引脚
    rt_pin_mode(HALL_C_SWITCH, PIN_MODE_OUTPUT);
    rt_pin_write(HALL_C_SWITCH, 1);


    pwm_dev = (struct rt_device_pwm *)rt_device_find(STEP_PWM_DEV);
    if (pwm_dev == RT_NULL)
    {
        rt_kprintf("Error: Cannot find %s\n", STEP_PWM_DEV);
        return;
    }


    rt_pin_mode(DIR_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(EN_PIN, PIN_MODE_OUTPUT);

    rt_pin_write(DIR_PIN, 0);   // 默认正转
    rt_pin_write(EN_PIN, 0);    // 默认使能低电平

}

void step_motor_pwm_run(rt_uint32_t freq_hz, rt_uint32_t duration_ms)
{
    if (freq_hz == 0)
    {
        rt_kprintf("Invalid frequency\n");
        return;
    }

    rt_uint32_t period_ns = 1000000000UL / freq_hz;
    rt_uint32_t pulse_ns  = period_ns / 2;  // 50%占空比

    rt_kprintf("Start PWM: freq=%d Hz, period=%d ns\n", freq_hz, period_ns);

    rt_pwm_set(pwm_dev, STEP_PWM_CHANNEL, period_ns, pulse_ns);
    rt_pwm_enable(pwm_dev, STEP_PWM_CHANNEL);

    // 延时 duration_ms 时间
    rt_thread_mdelay(duration_ms);

    // 停止 PWM
    rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL);
    rt_kprintf("PWM stopped.\n");
}


static volatile int motor_zero_found = 0; // 标记是否找到零点

// 霍尔传感器中断回调
static void hall_zero_callback(void *args)
{
    motor_zero_found = 1; // 标记找到零点
    rt_kprintf("Zero point found!\n");
    rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL);
    rt_pin_irq_enable(HALL_C_PIN, PIN_IRQ_DISABLE);
}

// 回零函数
void motor_find_zero_pwm(rt_uint32_t freq_hz)
{

    rt_uint8_t hall_state;
    hall_state = rt_pin_read(HALL_C_PIN);
    rt_kprintf("Hall pin raw value = %d\r\n", hall_state);

    motor_zero_found = 0;

    // 设置中断检测零点（下降沿）
    rt_pin_mode(HALL_C_PIN, PIN_MODE_INPUT);
    rt_pin_attach_irq(HALL_C_PIN, PIN_IRQ_MODE_FALLING, hall_zero_callback, RT_NULL);
    rt_pin_irq_enable(HALL_C_PIN, PIN_IRQ_ENABLE);

    rt_kprintf("Finding zero point...\n");

    // 启动 PWM
    rt_uint32_t period_ns = 1000000000UL / freq_hz;
    rt_uint32_t pulse_ns  = period_ns / 2;  // 50% 占空比
    rt_pwm_set(pwm_dev, STEP_PWM_CHANNEL, period_ns, pulse_ns);
    rt_pwm_enable(pwm_dev, STEP_PWM_CHANNEL);

    rt_kprintf("Finding zero point with PWM...\n");

    // 等待霍尔触发或超时
    rt_tick_t start = rt_tick_get();
    rt_tick_t timeout = rt_tick_from_millisecond(5000); // 5 秒超时
    while (!motor_zero_found)
    {
        if (rt_pin_read(HALL_C_PIN) == PIN_LOW)
        {
            rt_kprintf("Hall triggered!\n");
            motor_zero_found = 1;      // 标记找到零点
            rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL); // 停止电机
            break;
        }

        if (rt_tick_get() - start > timeout)
        {
            rt_kprintf("Timeout! Zero point not found.\n");
            rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL);
            break;
        }
        rt_thread_mdelay(1); // 让出 CPU
    }

    rt_kprintf("Motor zeroing finished.\n");
}


#define MOTOR_STEPS_PER_CIRCLE 200     // 电机一圈标准步数
#define MICROSTEP 16                   // 驱动细分
#define TOTAL_STEPS_PER_CIRCLE (MOTOR_STEPS_PER_CIRCLE * MICROSTEP)

// 硬件 PWM 输出控制电机旋转指定圈数
void motor_move_to_circle_pwm_time(int target_circle, rt_uint32_t freq_hz, int dir)
{
    // 计算目标总步数
    int target_steps = target_circle * TOTAL_STEPS_PER_CIRCLE;

    // 根据目标步数和 PWM 频率计算运行时间（毫秒）
    // freq_hz 是每秒输出的脉冲数
    rt_uint32_t run_time_ms = (target_steps * 1000UL) / freq_hz;

    // 设置方向
    rt_pin_write(DIR_PIN, dir);
    rt_pin_write(EN_PIN, 0); // 使能电机

    // 设置 PWM 参数
    rt_uint32_t period_ns = 1000000000UL / freq_hz; // 周期（纳秒）
    rt_uint32_t pulse_ns  = period_ns / 2;          // 50% 占空比

    // 启动 PWM
    rt_pwm_set(pwm_dev, STEP_PWM_CHANNEL, period_ns, pulse_ns);
    rt_pwm_enable(pwm_dev, STEP_PWM_CHANNEL);

    rt_kprintf("Moving %d circles (%d steps) at %d Hz for %d ms\n",
               target_circle, target_steps, freq_hz, run_time_ms);

    // 等待运行时间
    rt_thread_mdelay(run_time_ms);

    // 停止 PWM
    rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL);
    rt_pin_write(EN_PIN, 1); // 关闭使能

    rt_kprintf("Reached target position.\n");
}

void motor_move_subcircle_pwm_time(int sub_circle, rt_uint32_t freq_hz, int dir)
{
    int steps_per_subcircle = TOTAL_STEPS_PER_CIRCLE / 6;
    int target_steps = sub_circle * steps_per_subcircle;

    // 根据目标步数和 PWM 频率计算运行时间（毫秒）
    rt_uint32_t run_time_ms = (target_steps * 1000UL) / freq_hz;

    // 设置方向
    rt_pin_write(DIR_PIN, dir);
    rt_pin_write(EN_PIN, 0); // 使能电机

    // 设置 PWM
    rt_uint32_t period_ns = 1000000000UL / freq_hz;
    rt_uint32_t pulse_ns  = period_ns / 2;

    rt_pwm_set(pwm_dev, STEP_PWM_CHANNEL, period_ns, pulse_ns);
    rt_pwm_enable(pwm_dev, STEP_PWM_CHANNEL);

    rt_kprintf("Moving %d sub-circles (%d steps) at %d Hz for %d ms\n",
               sub_circle, target_steps, freq_hz, run_time_ms);

    rt_thread_mdelay(run_time_ms);

    rt_pwm_disable(pwm_dev, STEP_PWM_CHANNEL);
    rt_pin_write(EN_PIN, 1);

    rt_kprintf("Reached target sub-circle.\n");
}


static ws2812b_handle_t gs_handle; /**< ws2812b handle */
static uint8_t gs_buffer[1024];    /**< inner temp buffer */
static uint32_t gs_rgb[21];

uint32_t red = 0xFF0000U;
uint32_t green = 0x00FF00U;
uint32_t blue = 0x0000FFU;

uint32_t yellow = 0xFF7F00U;
uint32_t purple = 0x8F00FFU;
uint32_t cyan = 0x00FFFFU;
uint32_t sunlight = 0xFFFF00U;
uint32_t unknow = 0xFFD700U;
//
////初始化
uint8_t ws2812_init()
{
    uint8_t res;
    /* link interface function */
    DRIVER_WS2812B_LINK_INIT(&gs_handle, ws2812b_handle_t);
    //等价于：gs_handle.spi_10mhz_init = ws2812b_interface_spi_10mhz_init;
    DRIVER_WS2812B_LINK_SPI_10MHZ_INIT(&gs_handle, ws2812b_interface_spi_10mhz_init);
    DRIVER_WS2812B_LINK_SPI_DEINIT(&gs_handle, ws2812b_interface_spi_deinit);
    DRIVER_WS2812B_LINK_SPI_WRITE_COMMAND(&gs_handle, ws2812b_interface_spi_write_cmd);
    DRIVER_WS2812B_LINK_DELAY_MS(&gs_handle, ws2812b_interface_delay_ms);
    DRIVER_WS2812B_LINK_DEBUG_PRINT(&gs_handle, ws2812b_interface_debug_print);

    /* ws2812b initialization */
    res = ws2812b_init(&gs_handle);
    if (res != 0)
    {
        ws2812b_interface_debug_print("ws2812b: init failed.\n");

        return 1;
    }

    ws2812b_interface_debug_print("ws2812_init: success.\n");

    return 0;
}


/**
 * @brief     向ws2812写数据
 * @param     cnt：节点（灯珠）个数，colors：颜色
 * @return    status code
 *            - 0 success
 *            - 1 write byte failed
 * @note      none
 */

static uint32_t rgb2grb(uint32_t rgb)
{
    uint8_t r = (rgb >> 16) & 0xFF;
    uint8_t g = (rgb >> 8) & 0xFF;
    uint8_t b = rgb & 0xFF;
    return (g << 16) | (r << 8) | b;
}
//
//
uint8_t ws2812b_write_test(uint32_t cnt,uint32_t colors)
{
    ws2812b_interface_debug_print("ws2812b_write_test: cnt=%d, color=0x%06X\n", cnt, colors);


    uint8_t res;
    uint32_t num;
    uint32_t j;
    const uint32_t color[1] = {colors};

    /* set number */
    num = cnt > 21 ? 21 : cnt;

    for (j = 0; j < num; j++)
    {
        //gs_rgb[j] = color[0];
        gs_rgb[j] = rgb2grb(color[0]);
    }
    res = ws2812b_write(&gs_handle, (uint32_t *)gs_rgb, num, gs_buffer, 1024);
    if (res != 0)
    {
        ws2812b_interface_debug_print("ws2812b: write failed.\n");
        (void)ws2812b_deinit(&gs_handle);

        return 1;
    }

    /* delay 50 ms */
    ws2812b_interface_delay_ms(50);

    ws2812b_interface_debug_print("ws2812b_write_test: success.\n");

    return 0;
}

//uint8_t ws2812b_write_test(uint32_t cnt, uint32_t *colors, uint8_t multi)
//{
//    ws2812b_interface_debug_print("ws2812b_write_test: cnt=%d\n", cnt);
//
//    if (cnt == 0) return 1;
//
//    uint8_t res;
//    uint32_t num = cnt > 21 ? 21 : cnt;
//
//    // 填充 LED 数据
//    for (uint32_t j = 0; j < num; j++)
//    {
//        if (multi)
//        {
//            gs_rgb[j] = rgb2grb(colors[j]);  // 多颜色模式
//        }
//        else
//        {
//            gs_rgb[j] = rgb2grb(colors[0]);  // 单色模式
//        }
//    }
//
//    // 写入 LED
//    res = ws2812b_write(&gs_handle, gs_rgb, num, gs_buffer, sizeof(gs_buffer));
//    if (res != 0)
//    {
//        ws2812b_interface_debug_print("ws2812b: write failed.\n");
//        (void)ws2812b_deinit(&gs_handle);
//        return 1;
//    }
//
//    // RESET 延时 ≥200us
//    ws2812b_interface_delay_ms(1);
//
//    ws2812b_interface_debug_print("ws2812b_write_test: success.\n");
//    return 0;
//}


//
////关闭所有灯
uint8_t ws2812_clearn_all(uint32_t cnt1)
{
    ws2812b_interface_debug_print("ws2812_clearn_all: clear %d leds.\n", cnt1);

    uint8_t res;
    uint32_t num1;
    uint32_t j;

    num1 = cnt1 > 21 ? 21 : cnt1;

    for (j = 0; j < num1; j++)
    {
        gs_rgb[j] = 0x00;
    }
    res = ws2812b_write(&gs_handle, (uint32_t *)gs_rgb, num1, gs_buffer, 1024);

    ws2812b_interface_delay_ms(100);

    return 0;
}

#define LED_NUM 4
#define BYTES_PER_LED 32


// 初始化 WS2812B 驱动
static uint8_t ws2812_init_driver(void)
{
    DRIVER_WS2812B_LINK_INIT(&gs_handle, ws2812b_handle_t);
    DRIVER_WS2812B_LINK_SPI_10MHZ_INIT(&gs_handle, ws2812b_interface_spi_10mhz_init);
    DRIVER_WS2812B_LINK_SPI_DEINIT(&gs_handle, ws2812b_interface_spi_deinit);
    DRIVER_WS2812B_LINK_SPI_WRITE_COMMAND(&gs_handle, ws2812b_interface_spi_write_cmd);
    DRIVER_WS2812B_LINK_DELAY_MS(&gs_handle, ws2812b_interface_delay_ms);
    DRIVER_WS2812B_LINK_DEBUG_PRINT(&gs_handle, ws2812b_interface_debug_print);

    if (ws2812b_init(&gs_handle) != 0)
    {
        ws2812b_interface_debug_print("ws2812b: init failed.\n");
        return 1;
    }

    ws2812b_interface_debug_print("ws2812_init: success.\n");
    return 0;
}

static inline uint32_t RGB2GRB(uint8_t r, uint8_t g, uint8_t b)
{
    return ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
}

#define LED_NUM 5

static void ws2812_set_colors(void)
{
    gs_rgb[0] = RGB2GRB(255,0,0);   // LED0 红
    gs_rgb[1] = RGB2GRB(0,255,0);   // LED1 绿
    gs_rgb[2] = RGB2GRB(0,0,255);   // LED2 蓝
    gs_rgb[3] = RGB2GRB(255,255,0); // LED3 黄
    gs_rgb[4] = RGB2GRB(255,0,255); // LED4 品红
}

static void ws2812_send(void)
{
    uint16_t buf_size = LED_NUM * 24; // 每 LED 24 bit → 3 bytes
    if (buf_size > sizeof(gs_buffer)) buf_size = sizeof(gs_buffer);

    uint8_t res = ws2812b_write(&gs_handle, gs_rgb, LED_NUM, gs_buffer, buf_size);
    if (res != 0)
    {
        ws2812b_interface_debug_print("ws2812b write failed: %d\n", res);
    }
}

// 主任务示例
void ws2812_thread_entry(void *parameter)
{
//    if (rt_hw_spi_ws2812_init() != RT_EOK)
//    {
//        rt_kprintf("SPI init failed!\n");
//        return;
//    }

    if (ws2812_init_driver() != 0)
    {
        rt_kprintf("WS2812B driver init failed!\n");
        return;
    }

    ws2812_set_colors();
    ws2812_send();

    rt_kprintf("LED colors sent.\n");
}

#define LED_NUM 2
static rt_device_t spi_dev;

/* 将 24bit RGB 编码成 WS2812B 的 SPI 数据 */
static void ws2812b_encode(uint32_t color, uint8_t *buffer)
{
    for (int i = 23; i >= 0; i--)
    {
        if (color & (1 << i))
        {
            // WS1 = 110
            *buffer++ = 0b11000000;
        }
        else
        {
            // WS0 = 100
            *buffer++ = 0b10000000;
        }
    }
}

/* 发送 N 个 LED 数据 */
static void ws2812b_show(uint32_t *colors, int num_leds)
{
    uint8_t buf[24 * 3 * LED_NUM]; // 每个 WS2812B bit = 3 SPI bits
    uint8_t *p = buf;

    for (int i = 0; i < num_leds; i++)
    {
        ws2812b_encode(colors[i], p);
        p += 24;
    }

    rt_device_write(spi_dev, 0, buf, sizeof(buf));
    rt_thread_mdelay(1); // reset > 50 µs
}

//int ws2812b_demo(void)
//{
//    rt_kprintf("WS2812B 2-LED demo start\n");
//    rt_hw_spi_device_attach("spi1", "spi10", GPIOB, GPIO_PIN_12);
//    spi_dev = rt_device_find("spi10");
//    if (!spi_dev)
//    {
//        rt_kprintf("spi10 not found!\n");
//        return -1;
//    }
//
//    struct rt_spi_configuration cfg;
//    cfg.data_width = 8;
//    cfg.mode = RT_SPI_MASTER | RT_SPI_MODE_0 | RT_SPI_MSB;
//    cfg.max_hz = 2400000;  // 2.4 MHz
//    rt_spi_configure((struct rt_spi_device *)spi_dev, &cfg);
//
//    uint32_t colors[LED_NUM];
//    colors[0] = 0xFF0000; // Red
//    colors[1] = 0x00FF00; // Green
//
//    ws2812b_show(colors, LED_NUM);
//
//    return 0;
//}


#define WS_PIN GET_PIN(A, 8)

// 初始时序
static int T1H_CYCLE = 50;
static int T1L_CYCLE = 43;
static int T0H_CYCLE = 25;
static int T0L_CYCLE = 64;

/* 精确延时 (空循环实现) */
static void ws_delay_ns(volatile int ns)
{
    while(ns--) __NOP();
}

static void ws_send_bit(int bit)
{
    if(bit)
    {
        rt_pin_write(WS_PIN, PIN_HIGH);
        ws_delay_ns(T1H_CYCLE);
        rt_pin_write(WS_PIN, PIN_LOW);
        ws_delay_ns(T1L_CYCLE);
    }
    else
    {
        rt_pin_write(WS_PIN, PIN_HIGH);
        ws_delay_ns(T0H_CYCLE);
        rt_pin_write(WS_PIN, PIN_LOW);
        ws_delay_ns(T0L_CYCLE);
    }
}

//static void ws_send_byte(uint8_t byte)
//{
//    for(int i=7; i>=0; i--)
//        ws_send_bit((byte >> i) & 0x01);
//}
//
//static void ws_send_color(uint8_t r, uint8_t g, uint8_t b)
//{
//    ws_send_byte(g);
//    ws_send_byte(r);
//    ws_send_byte(b);
//}

static void ws_show(uint8_t r, uint8_t g, uint8_t b)
{
    ws_send_color(r, g, b);
    rt_thread_mdelay(1); // Reset > 50µs
}

// 方向标志：+1 表示增加，-1 表示减少
static int timing_dir = 1;

void ws_adjust_timing(void)
{
    // 定义上下限
    const int min_cycle = -10;
    const int max_cycle = 150;

    // 根据方向调整
    T1H_CYCLE += timing_dir;
    T1L_CYCLE += timing_dir;
    T0H_CYCLE += timing_dir;
    T0L_CYCLE += timing_dir;

    // 到达上限或下限时翻转方向
    //if(T1H_CYCLE >= max_cycle || T1H_CYCLE <= min_cycle)
        //timing_dir = -timing_dir;

    rt_kprintf("Timing: T1H=%d T1L=%d T0H=%d T0L=%d dir=%d\n",
                T1H_CYCLE, T1L_CYCLE, T0H_CYCLE, T0L_CYCLE, timing_dir);
}

// 发送一个字节，高位在前
static void ws_send_byte(uint8_t byte)
{
    for (int i = 0; i < 8; i++)
    {
        int bit = (byte & (1 << (7 - i))) ? 1 : 0;
        ws_send_bit(bit);
    }
}

// 发送一个LED的颜色，注意WS2812是 GRB 顺序
void ws_send_color(uint8_t r, uint8_t g, uint8_t b)
{
    ws_send_byte(g);  // 先发绿
    ws_send_byte(r);  // 再发红
    ws_send_byte(b);  // 最后发蓝
}

// 发送完成后需要一个大于 50µs 的低电平复位
static void ws_reset(void)
{
    rt_hw_us_delay(50);  // >50µs，80µs更稳
}

// brightness: 0~255
void ws_send_color_brightness(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness)
{
    uint8_t r_adj = (r * brightness) / 255;
    uint8_t g_adj = (g * brightness) / 255;
    uint8_t b_adj = (b * brightness) / 255;

    ws_send_byte(g_adj);  // GRB 顺序
    ws_send_byte(r_adj);
    ws_send_byte(b_adj);
}

// 发送完成后记得复位
void ws_show_color(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness)
{
    ws_send_color_brightness(r, g, b, brightness);
    ws_reset();
}


/* -------------------- 配置 -------------------- */
#define SLAVE_ADDR       0x31
#define UART_NAME        "uart4"
#define BAUD_RATE_115200 115200

#define MB_SEND_BUF_SIZE   256
#define MB_READ_BUF_SIZE   256

/* -------------------- 寄存器空间 -------------------- */
#define HOLDING_NREGS   16
static uint16_t holding_regs[HOLDING_NREGS] = {0};

#define INPUT_NREGS     8
static uint16_t input_regs[INPUT_NREGS] = {0};

#define COIL_NBITS      32
static uint8_t coils[COIL_NBITS/8] = {0};

#define DISCRETE_NBITS  32
static uint8_t discrete[DISCRETE_NBITS/8] = {0};

/* -------------------- Modbus 对象 -------------------- */
static struct agile_modbus_rtu rtu_obj;

/* 串口设备 */
static rt_device_t serial = RT_NULL;

/* 收发缓冲区 */
static uint8_t send_buf[MB_SEND_BUF_SIZE];
static uint8_t read_buf[MB_READ_BUF_SIZE];

/* 信号量，用于唤醒接收线程 */
static struct rt_semaphore rx_sem;

/* -------------------- 串口接收中断 -------------------- */
static rt_err_t uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&rx_sem); // 仅释放信号量
    return RT_EOK;
}

/* -------------------- Modbus CRC16 -------------------- */
uint16_t agile_modbus_crc16(const uint8_t *buf, int len)
{
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < len; pos++)
    {
        crc ^= (uint16_t)buf[pos];
        for (int i = 0; i < 8; i++)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc = crc >> 1;
        }
    }
    return crc;
}

/* -------------------- Modbus 从机回调 -------------------- */
//static int slave_callback(agile_modbus_t *ctx,
//                          void *parameter,
//                          const uint8_t *req,
//                          uint8_t *resp)
//{
//    int resp_len = 0;
//
//    // 打印收到的数据
//    rt_kprintf("Rx: ");
//    for (int i = 0; i < 8 && i < 256; i++)
//        rt_kprintf("%02X ", req[i]);
//    rt_kprintf("...\n");
//
//    if (req[0] != SLAVE_ADDR)
//        return 0; // 地址不匹配
//
//    uint8_t func = req[1];
//
//    switch (func)
//    {
//        case 0x03: // 读保持寄存器
//        {
//            uint16_t start = (req[2]<<8) | req[3];
//            uint16_t qty   = (req[4]<<8) | req[5];
//            if (start + qty > HOLDING_NREGS) break;
//
//            resp[0] = SLAVE_ADDR;
//            resp[1] = func;
//            resp[2] = qty*2;
//
//            for (int i=0; i<qty; i++)
//            {
//                resp[3+i*2] = holding_regs[start+i] >> 8;
//                resp[4+i*2] = holding_regs[start+i] & 0xFF;
//            }
//            resp_len = 3 + qty*2;
//            break;
//        }
//        case 0x04: // 读输入寄存器
//        {
//            uint16_t start = (req[2]<<8) | req[3];
//            uint16_t qty   = (req[4]<<8) | req[5];
//            if (start + qty > INPUT_NREGS) break;
//
//            resp[0] = SLAVE_ADDR;
//            resp[1] = func;
//            resp[2] = qty*2;
//
//            for (int i=0; i<qty; i++)
//            {
//                resp[3+i*2] = input_regs[start+i] >> 8;
//                resp[4+i*2] = input_regs[start+i] & 0xFF;
//            }
//            resp_len = 3 + qty*2;
//            break;
//        }
//        default:
//            rt_kprintf("Unsupported function 0x%02X\n", func);
//            return 0;
//    }
//
//    // 添加 CRC
//    if (resp_len > 0)
//    {
//        uint16_t crc = agile_modbus_crc16(resp, resp_len);
//        resp[resp_len++] = crc & 0xFF;
//        resp[resp_len++] = (crc >> 8) & 0xFF;
//
//        // 打印响应
//        rt_kprintf("Tx: ");
//        for (int i=0; i<resp_len; i++)
//            rt_kprintf("%02X ", resp[i]);
//        rt_kprintf("\n");
//    }
//
//    return resp_len;
//}

/* -------------------- 从机线程 -------------------- */
static void modbus_slave_thread(void *parameter)
{
    uint8_t buf[256];
    int len;

    while (1)
    {
        rt_sem_take(&rx_sem, RT_WAITING_FOREVER);

        len = rt_device_read(serial, 0, buf, sizeof(buf));

        if (len > 0)
        {
            // 日志：收到串口中断触发
            const char *msg = "uart_rx_ind triggered!\r\n";
            rt_device_write(serial, 0, msg, strlen(msg));

            // 调用 Modbus 回调
            int send_len = 0;//slave_callback((struct agile_modbus_rtu *)&rtu_obj, NULL, buf, buf);

            // 日志：发送回响应数据
            if (send_len > 0)
            {
                const char *tx_msg = "Sending response:\r\n";
                rt_device_write(serial, 0, tx_msg, strlen(tx_msg));
                rt_device_write(serial, 0, buf, send_len);
            }
        }
    }
}

/* -------------------- 初始化从机 -------------------- */
int modbus_slave_init(void)
{
    rt_kprintf("agile-modbus RTU slave demo start\n");

    serial = rt_device_find(UART_NAME);
    if (!serial)
    {
        rt_kprintf("find %s failed!\n", UART_NAME);
        return -1;
    }

    rt_device_open(serial, RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_STREAM);
    rt_device_set_rx_indicate(serial, uart_rx_ind);

    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = BAUD_RATE_115200;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity    = PARITY_NONE;
    //config.bufsz = 1024;
    rt_device_control(serial, RT_DEVICE_CTRL_CONFIG, &config);

    agile_modbus_rtu_init(&rtu_obj, send_buf, MB_SEND_BUF_SIZE, read_buf, MB_READ_BUF_SIZE);
    agile_modbus_set_slave((struct agile_modbus_rtu *)&rtu_obj, SLAVE_ADDR);

    rt_sem_init(&rx_sem, "mb_rx", 0, RT_IPC_FLAG_FIFO);

    rt_thread_t tid = rt_thread_create("mb_slave",
                                       modbus_slave_thread,
                                       RT_NULL,
                                       1024,
                                       20,
                                       10);
    if (tid) rt_thread_startup(tid);

    return 0;
}

INIT_APP_EXPORT(modbus_slave_init);


//#define UART_NAME   "uart4"   // 使用 USART1
//#define BAUD_RATE   115200
//
//static rt_device_t serial_dev;
//
//static void uart_polling_test(void *parameter)
//{
//    uint8_t buf[64];
//
//    while (1)
//    {
//        /* 轮询读取串口数据 */
//        int len = rt_device_read(serial_dev, 0, buf, sizeof(buf));
//        if (len > 0)
//        {
//            rt_kprintf("Rx: ");
//            for (int i = 0; i < len; i++)
//                rt_kprintf("%02X ", buf[i]);
//            rt_kprintf("\n");
//
//            /* 回发收到的数据 */
//            rt_device_write(serial_dev, 0, buf, len);
//            /* 发送自定义信息到串口 */
//            const char *msg = "Hello\r\n";
//            rt_device_write(serial_dev, 0, (const void*)msg, strlen(msg));
//
//            /* 发送 len 的值到串口（ASCII） */
//                char len_str[8];
//                int n = snprintf(len_str, sizeof(len_str), "Len=%d\r\n", len);
//                rt_device_write(serial_dev, 0, len_str, n);
//
//        }
//
//        rt_thread_mdelay(50); // 50ms 轮询一次
//    }
//}
//
//int uart_polling_init(void)
//{
//    serial_dev = rt_device_find(UART_NAME);
//    if (serial_dev == RT_NULL)
//    {
//        rt_kprintf("find %s failed!\n", UART_NAME);
//        return -1;
//    }
//
//    /* 配置串口参数 */
//    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
//    config.baud_rate = BAUD_RATE;
//    config.data_bits = DATA_BITS_8;
//    config.stop_bits = STOP_BITS_1;
//    config.parity    = PARITY_NONE;
//    rt_device_control(serial_dev, RT_DEVICE_CTRL_CONFIG, &config);
//
//    /* 以轮询模式打开串口 (不用中断) */
//    rt_device_open(serial_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_OFLAG_RDWR);
//
//    /* 启动线程测试 */
//    rt_thread_t tid = rt_thread_create("uart_poll",
//                                       uart_polling_test,
//                                       RT_NULL,
//                                       1024,
//                                       20,
//                                       10);
//    if (tid)
//        rt_thread_startup(tid);
//
//    /* 发送第一次 hello */
//    const char *msg = "UART Hello World!\r\n";
//    rt_device_write(serial_dev, 0, msg, strlen(msg));
//    //rt_kprintf("%s", msg);
//
//    rt_kprintf("UART polling test started\n");
//    return 0;
//}
//INIT_APP_EXPORT(uart_polling_init);

void step_motor_pwm_init1(rt_base_t hall_pin)
{
    pwm_dev = (struct rt_device_pwm *)rt_device_find(STEP_PWM_DEV);
    if (pwm_dev == RT_NULL)
    {
        rt_kprintf("Error: Cannot find %s\n", STEP_PWM_DEV);
        return;
    }

    // 初始化固定引脚
    rt_pin_mode(DIR_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(EN_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(DIR_PIN, 0);
    rt_pin_write(EN_PIN, 0);

    // 初始化传入的霍尔引脚
    rt_pin_mode(hall_pin, PIN_MODE_OUTPUT);
    rt_pin_write(hall_pin, 1);

    //rt_kprintf("初始化完成 hall_pin=%d\n", hall_pin);
}

void test_hall_pin(rt_base_t hall_pin)
{
    step_motor_pwm_init1(hall_pin);

    for (int round = 1; round <= 2; round++)
    {
        rt_kprintf("\n=== 测试 hall_pin=%d 第 %d 次 ===\n", hall_pin, round);

        // 正转
        rt_pin_write(DIR_PIN, 1);
        motor_find_zero_pwm(2400);

        // 打印一段时间信号
        rt_thread_mdelay(50);
    }
}

int main(void)
{

    // 配置输出和PWM，跟你原来代码一样
    rt_pin_mode(21, PIN_MODE_INPUT);
    rt_pin_mode(21, PIN_MODE_INPUT_PULLUP);
    rt_int8_t key_state = rt_pin_read(21);
    rt_kprintf("key_state %d...\n", key_state);

    //按下，给他高电平
    if(key_state == 0){
        rt_pin_mode(23, PIN_MODE_OUTPUT);
        rt_pin_write(23, GPIO_PIN_SET);
    }

    //thread_ws2812b_pwm_dma_entry(NULL);


//    rt_pin_mode(WS_PIN, PIN_MODE_OUTPUT);
//    rt_pin_write(WS_PIN, PIN_LOW);


    //modbus_slave_init();


    // 显示绿色
//    ws_send_color(0, 255, 0);
//    ws_reset();
//    rt_thread_mdelay(5000);
//
//    ws_send_color(128, 0, 0); // 半红
//    ws_reset();
//    rt_thread_mdelay(500);
//
//    // 显示黄色 (红+绿)
//    ws_send_color(255, 255, 0);
//    ws_reset();
//    rt_thread_mdelay(5000);
//
//    // 显示白色 (红+绿+蓝)
//    ws_send_color(255, 255, 255);
//    ws_reset();
//    rt_thread_mdelay(5000);
//
//    //红色全亮
//    ws_show_color(255, 0, 0, 255);
//    rt_thread_mdelay(500);
//
//    // 红色半亮
//    ws_show_color(255, 0, 0, 128);
//    rt_thread_mdelay(500);
//
//    // 黄色，亮度 200
//    ws_show_color(255, 255, 0, 200);
//    rt_thread_mdelay(500);
//
//    // 白色，亮度 100
//    ws_show_color(255, 255, 255, 100);
//    rt_thread_mdelay(500);


//    ws_send_color(255,0,0); ws_reset(); rt_thread_mdelay(500);  // 红
//    ws_send_color(0,255,0); ws_reset(); rt_thread_mdelay(500);  // 绿
//    ws_send_color(0,0,255); ws_reset(); rt_thread_mdelay(500);  // 蓝

    //    rt_pin_mode(35, PIN_MODE_OUTPUT);
    //    rt_int8_t key_state1 = rt_pin_read(35);
    //    rt_kprintf("key_state1 %d...\n", key_state1);
    //
        // 打开高压是 PB9这个引脚，是高压使能
        //rt_pin_mode(25, PIN_MODE_OUTPUT);
        //rt_pin_write(25, PIN_HIGH);
    //

    //
    //    rt_int8_t key_state2 = rt_pin_read(25);
    //    rt_kprintf("key_state2 %d...\n", key_state2);
    //
        //set_dac_voltage(DAC_DEV_NAME1, DAC_CH_HIC, 500);  // 管流 0.825V
        //set_dac_voltage(DAC_DEV_NAME1, DAC_CH_HVC, 1000);  // 管压 1.65V
    //    rt_thread_mdelay(50);  // 延迟足够时间让 DAC 输出稳定、电路电容充电
    //    // adc_read_all();
    //
    //    //int gy_val = adc_read_average("adc1", 0);  // PA0 管压通道
    //    //int gl_val = adc_read_average("adc1", 1);  // PA1 管流通道
    ////    int delay;
    ////    for (delay = 2; delay <= 60; delay += 4)
    ////    {
    ////
    ////    }
    //
    //    // 这里不能用 #undef 和 #define 了，直接用变量控制延时
    //    int val = adc_read_average_with_delay("adc1", 0, 12);
    //    int val1 = adc_read_average_with_delay("adc1", 1, 12);
    //    rt_kprintf("Delay %d ms: ADC val = %d  val1 = %d\n", 12, val,val1);
    //
    //
    //    //rt_kprintf("gy(ADC0) = %d, gl(ADC1) = %d\n", gy_val, gl_val);
    //
    //    // 关闭高压
    //    // 关闭高压是 PB9这个引脚，是高压使能
    //    rt_pin_mode(25, PIN_MODE_OUTPUT);
    //    rt_pin_write(25, PIN_LOW);
    //
    //    rt_int8_t key_state3 = rt_pin_read(25);
    //    rt_kprintf("key_state3 %d...\n", key_state3);
    //
        // 假设 PIN 15 作为 STEP 输出引脚
//        rt_pin_mode(15, PIN_MODE_OUTPUT);
//        rt_pin_write(15, 0);
//
//        // 电机方向设置
//        rt_pin_mode(41, PIN_MODE_OUTPUT); // DIR 引脚
//        rt_pin_write(41, 0);       // 设置方向
//
//        // 电机使能
//        rt_pin_mode(EN_PIN, PIN_MODE_OUTPUT); // EN 引脚
//        rt_pin_write(EN_PIN, 0);        // 低电平使能
    // 以 1000Hz 运行（速度控制点）

//        step_motor_gpio_init();
    //
    //    rt_kprintf("Start motor: 正转 2 圈 @ 2400Hz\n");
    //    step_motor_rotate(0, 2, 2400);  // 正转2圈
    //
    //    rt_thread_mdelay(1000);
    //
    //    rt_kprintf("Start motor: 反转 1 圈 @ 1200Hz\n");
    //    step_motor_rotate(1, 1, 1200);  // 反转1圈


        step_motor_pwm_init();

        //找零点
        rt_pin_write(DIR_PIN, 1);
        motor_find_zero_pwm(2400);

//    for (rt_base_t pin = 14; pin <= 175; pin++)
//    {
//        test_hall_pin(pin);
//    }

    //
//        motor_move_to_circle_pwm_time(1,2400, 1); // 顺时针转 3 圈  一大圈
//        motor_move_subcircle_pwm_time(2,2400,1); // 转2个小圈
//        motor_move_subcircle_pwm_time(3,2400, 0); // 逆时针转3个小圈

    //while(1){
    //        rt_kprintf("Run motor: z@ 2400Hz, 2 s\n");
    //        rt_pin_write(DIR_PIN, 0);


    //        step_motor_pwm_run(2400, 2000);
    //
    //        rt_thread_mdelay(1000);
    //
    //        rt_kprintf("Run motor: f @ 1000Hz, 3 s\n");
    //        rt_pin_write(DIR_PIN, 1);
    //        step_motor_pwm_run(2400, 3000);

    //}

    //    step_motor_pwm_init();
    //    step_motor_run1(2400);

    //    step_motor_run2(1000,3);

    //    motor_control_loop();
    //
    //    rt_pwm_set(PWM_DEV_NAME, PWM_DEV_CHANNEL, PWM_PERIOD_US, 1500);  // 1.5ms 占空比（中间值）
    //    rt_pwm_enable(PWM_DEV_NAME, PWM_DEV_CHANNEL);                    // 启动 PWM
    //
    //    rt_kprintf("PWM 输出已启动\n");
    //
    //    // 示例：控制占空比模拟“传动1/传动2”
    //    while (1)
    //    {
    //        rt_pwm_set(PWM_DEV_NAME, PWM_DEV_CHANNEL, PWM_PERIOD_US, 1000); // 1ms 占空比，传动1
    //        rt_kprintf("传动 1 启动\n");
    //        rt_thread_mdelay(3000); // 转动3秒
    //
    //        rt_pwm_set(PWM_DEV_NAME, PWM_DEV_CHANNEL, PWM_PERIOD_US, 2000); // 2ms 占空比，传动2
    //        rt_kprintf("传动 2 启动\n");
    //        rt_thread_mdelay(3000); // 转动3秒
    //    }
    //
    //    return RT_EOK;

    //rt_thread_mdelay(SYSTEM_INIT_TIME);
    //bmp280_port(); //bmp280初始化

    //    uint8_t soc = 0;
    //rt_kprintf("Before modbus_init()\n");
    //rt_kprintf("After modbus_init()\n");

    //stepper_move(1000, 200);  // 移动到位置1000，速度200

    //rt_thread_mdelay(5000);  // 等待运行

    //stepper_stop();          // 停止电机

    //    bmp280_port();
    //
    //    while(1)
    //    {
    //        Get_Data_Bmp280(); //读取BMP280数据
    //        rt_kprintf("temp: %d.%02d\n", temp / 100, abs(temp % 100));
    //        rt_kprintf("atmos: %u %u %u %u Pa\n", atmos,dig_T1,dig_T2,dig_T3);
    //        uint8_t soc = 0;
    //        if (battery_read_soc(&soc) == RT_EOK)
    //        {
    //            rt_kprintf("Battery SOC: %d%%\n", soc);
    //        }
    //        else
    //        {
    //            rt_kprintf("Failed to read battery SOC\n");
    //        }
    //
    //        rt_thread_mdelay(2000);
    //    }

    //0x00FF00
    //0xFF0000


    //rt_kprintf("WS2812B 2-LED demo start\n");

//    list_device();
//    ws2812_init();
//    ws2812_clearn_all(1);
//    rt_thread_mdelay(1);          // 上电/复位缓冲 > 50us
//    ws2812b_write_test(1, unknow); // 先点1颗（GRB里是红色），但此时只验证“能不能亮”
    //ws2812b_write_test(2, red);
//    //rt_thread_mdelay(1);
//    ws2812b_write_test(5, 0x00FF00); // 红

//    ws2812_spi_demo();

//    uint32_t color = 0xFF0000; // 红色
//    ws2812b_write_test(5, &color, 0); // 点亮 5 个 LED，全红
//
//    uint32_t colors[3] = {0xFF0000, 0x00FF00, 0x0000FF};
//    ws2812b_write_test(3, colors, 1); // 前三个 LED 红绿蓝

//
//    ws2812b_write_test(0, 0xFF0000); // 红
//    ws2812b_write_test(1, 0x00FF00); // 绿
    //ws2812_clearn_all(1);
    //ws2812b_write_test(1, 0xFF0000); // 蓝


//    ws2812_clearn_all(10);
//    ws2812b_write_test(10,red);
//    rt_thread_mdelay(2000);

//    ws2812_init();
//    ws2812_clearn_all(10);
//    ws2812b_write_test(5,blue);
//    ws2812_clearn_all(10);
//    ws2812b_write_test(10,red);
//    rt_thread_mdelay(2000);
//
//    ws2812_clearn_all(10);

//    if(ws2812_init() != 0)
//    {
//        rt_kprintf("SPI WS2812 Init Failed!\n");
//        return;
//    }

//    rt_kprintf("WS2812B test start...\n");
//
//        // 直接调用线程入口函数（阻塞执行）
//        ws2812_thread_entry(RT_NULL);


}

int bmp280_port(void)
{
    struct rt_sensor_config cfg;
    cfg.intf.dev_name = BMP280_I2CBUS_NAME;
    cfg.intf.user_data = (void *)BMP280_ADDR_DEFAULT; //I2C从机地址
    rt_hw_bmp280_init("bmp280", &cfg);
    return 0;
}

rt_size_t Get_Data_Bmp280(void)
{
    struct bmp280_uncomp_data ucomp_data;
    uint32_t pres32;
    uint32_t pres33;

    int res = bmp280_get_uncomp_data(&ucomp_data, &bmp);
    if (res != BMP280_OK)
    {
        LOG_E("bmp280_get_uncomp_data failed, code = %d", res);
        return 0;
    }

    /* Getting the compensated pressure using 32 bit precision */
    bmp280_get_comp_pres_32bit(&pres32, ucomp_data.uncomp_press, &bmp);
    bmp280_get_comp_temp_32bit(&pres33, ucomp_data.uncomp_temp, &bmp);

    atmos = pres32;
    temp = pres33;


    uint8_t calib_data[26];
    bmp280_get_regs(BMP280_ADDR_DEFAULT, 0x88, calib_data, 26);

    // 解析部分温度校准参数：
    dig_T1 = (uint16_t)((calib_data[1] << 8) | calib_data[0]);
    dig_T2 = (int16_t)((calib_data[3] << 8) | calib_data[2]);
    dig_T3 = (int16_t)((calib_data[5] << 8) | calib_data[4]);

    return 1;
}
