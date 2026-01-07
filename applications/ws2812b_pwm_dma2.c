//#include <rtthread.h>
//#include <rtdevice.h>
//#include <board.h>
//#include "stm32f1xx_hal.h" // 根据实际芯片修改
//
///* ----------------------- LED 配置 ----------------------- */
//#define WS2812B_LED_COUNT      5
//#define WS2812B_BITS_PER_LED   24
//#define WS2812B_RESET_BITS     50
//#define WS2812B_TOTAL_BITS     (WS2812B_LED_COUNT*WS2812B_BITS_PER_LED + WS2812B_RESET_BITS)
//
///* PWM/DMA timing */
//#define WS2812B_PWM_PERIOD     90
//#define WS2812B_CODE_1         54
//#define WS2812B_CODE_0         27
//#define WS2812B_RESET_LOW      0
//
///* 电源控制 */
//#define WS2812B_POWER_PIN      28
//
///* DMA buffer */
//static uint16_t pwm_buffer[WS2812B_TOTAL_BITS];
//static volatile rt_bool_t dma_transfer_complete = RT_TRUE;
//
///* TIM + DMA */
//extern TIM_HandleTypeDef htim1;
//extern DMA_HandleTypeDef hdma_tim1_ch1;
//
///* ----------------------- Color 定义 ----------------------- */
//typedef struct { uint8_t g,r,b; } ws2812b_color_t;
//#define COLOR_RED     (ws2812b_color_t){0,255,0}
//#define COLOR_YELLOW  (ws2812b_color_t){255,255,0}
//#define COLOR_OFF     (ws2812b_color_t){0,0,0}
//
//void MX_TIM1_Init(void)
//{
//
//  /* USER CODE BEGIN TIM1_Init 0 */
//
//  /* USER CODE END TIM1_Init 0 */
//
//  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
//  TIM_MasterConfigTypeDef sMasterConfig = {0};
//  TIM_OC_InitTypeDef sConfigOC = {0};
//  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
//
//  /* USER CODE BEGIN TIM1_Init 1 */
//
//  /* USER CODE END TIM1_Init 1 */
//  htim1.Instance = TIM1;
//  htim1.Init.Prescaler = 0;
//  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
//  htim1.Init.Period = 65535;
//  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
//  htim1.Init.RepetitionCounter = 0;
//  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
//  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
//  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
//  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
//  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  sConfigOC.OCMode = TIM_OCMODE_PWM1;
//  sConfigOC.Pulse = 0;
//  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
//  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
//  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
//  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
//  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
//  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
//  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
//  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
//  sBreakDeadTimeConfig.DeadTime = 0;
//  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
//  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
//  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
//  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  /* USER CODE BEGIN TIM1_Init 2 */
//
//  /* USER CODE END TIM1_Init 2 */
//  HAL_TIM_MspPostInit(&htim1);
//
//}
//
//
///* ----------------------- DMA & TIM 初始化 ----------------------- */
//void WS2812B_DMA_TIM_Init(void)
//{
//    __HAL_RCC_DMA1_CLK_ENABLE();
//
//    /* DMA1_Channel2 配置：Memory to Peripheral */
//    hdma_tim1_ch1.Instance = DMA1_Channel2;
//    hdma_tim1_ch1.Init.Direction = DMA_MEMORY_TO_PERIPH;
//    hdma_tim1_ch1.Init.PeriphInc = DMA_PINC_DISABLE;
//    hdma_tim1_ch1.Init.MemInc = DMA_MINC_ENABLE;
//    hdma_tim1_ch1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
//    hdma_tim1_ch1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
//    hdma_tim1_ch1.Init.Mode = DMA_NORMAL;
//    hdma_tim1_ch1.Init.Priority = DMA_PRIORITY_HIGH;
//    HAL_DMA_Init(&hdma_tim1_ch1);
//
//    __HAL_LINKDMA(&htim1, hdma[TIM_DMA_ID_CC1], hdma_tim1_ch1);
//
//    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn,0,0);
//    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
//
//    /* TIM1 初始化，如果 CubeMX 已生成可直接调用 */
//    MX_TIM1_Init();
//}
//
///* DMA IRQ Handler */
//void DMA1_Channel2_IRQHandler(void)
//{
//    HAL_DMA_IRQHandler(&hdma_tim1_ch1);
//}
//
///* ----------------------- PWM 回调 ----------------------- */
//void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
//{
//    if(htim->Instance == TIM1)
//    {
//        HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);
//        dma_transfer_complete = RT_TRUE;
////        rt_kprintf("DMA Pulse Finished Callback triggered!\n");
//    }
//}
//
///* ----------------------- WS2812B 数据填充 ----------------------- */
//static void WS2812B_SetColorData(ws2812b_color_t color, uint16_t led_index)
//{
//    uint32_t grb = (color.g << 16) | (color.r << 8) | color.b;
//    uint16_t bit_idx = led_index * WS2812B_BITS_PER_LED;
//
//    for(int8_t i=23; i>=0; i--)
//    {
//        pwm_buffer[bit_idx++] = (grb & (1<<i)) ? WS2812B_CODE_1 : WS2812B_CODE_0;
//    }
//
//    /* Reset 信号 */
//    for(uint16_t i=WS2812B_LED_COUNT*WS2812B_BITS_PER_LED; i<WS2812B_TOTAL_BITS; i++)
//        pwm_buffer[i] = WS2812B_RESET_LOW;
//}
//
//static void WS2812B_Update(void)
//{
//    if(!dma_transfer_complete) return;
//    dma_transfer_complete = RT_FALSE;
//    HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t*)pwm_buffer, WS2812B_TOTAL_BITS);
//}
//
//static void WS2812B_SetColorAll(ws2812b_color_t color)
//{
//    for(uint16_t i=0;i<WS2812B_LED_COUNT;i++)
//        WS2812B_SetColorData(color,i);
//
//    WS2812B_Update();
//}
//
///* ----------------------- 初始化 ----------------------- */
//static void WS2812B_Init(void)
//{
//    /* 电源 */
//    rt_pin_mode(WS2812B_POWER_PIN, PIN_MODE_OUTPUT);
//    rt_pin_write(WS2812B_POWER_PIN, PIN_HIGH);
//
//    /* TIM + DMA */
//    WS2812B_DMA_TIM_Init();
//
//    /* 清空缓冲 */
//    for(uint16_t i=0;i<WS2812B_TOTAL_BITS;i++)
//        pwm_buffer[i] = WS2812B_RESET_LOW;
//    dma_transfer_complete = RT_TRUE;
//}
//
///* ----------------------- RT-Thread 演示线程 ----------------------- */
//static void ws2812b_thread_entry(void *param)
//{
//    WS2812B_Init();
//    rt_thread_mdelay(100);
//
//    while(1)
//    {
//        rt_kprintf("Set RED\n");
//        WS2812B_SetColorAll(COLOR_RED);
//        rt_thread_mdelay(2000);
//
//        rt_kprintf("Set YELLOW\n");
//        WS2812B_SetColorAll(COLOR_YELLOW);
//        rt_thread_mdelay(2000);
//
//        rt_kprintf("Set OFF\n");
//        WS2812B_SetColorAll(COLOR_OFF);
//        rt_thread_mdelay(1000);
//    }
//}
//
///* ----------------------- 应用入口 ----------------------- */
//int ws2812b_pwm_dma_app(void)
//{
//    static rt_thread_t tid = RT_NULL;
//    tid = rt_thread_create("ws2812b", ws2812b_thread_entry, RT_NULL,
//                           1024, 18, 5);
//    if(tid) rt_thread_startup(tid);
//    return RT_EOK;
//}
//
//INIT_COMPONENT_EXPORT(ws2812b_pwm_dma_app);
