/*
 * WS2812B PWM+DMA Driver - Simplified Version
 * Only RED and YELLOW LED control
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

// Thread configuration
#define THREAD_PRIORITY         18
#define THREAD_STACK_SIZE       1024
#define THREAD_TIMESLICE        5

// Static thread memory allocation
#define RT_ALIGN_SIZE 4
static rt_uint8_t thread_stack[THREAD_STACK_SIZE];
static struct rt_thread tid2;

// External function declarations (avoid CubeMX header conflicts)
extern TIM_HandleTypeDef htim1;
extern DMA_HandleTypeDef hdma_tim1_ch1;
extern void MX_TIM1_Init(void);
extern void MX_DMA_Init(void);

// WS2812B configuration
#define WS2812B_LED_COUNT           5       // LED count
#define WS2812B_BITS_PER_LED        24      // Bits per LED (GRB)
#define WS2812B_RESET_BITS          50      // Reset signal bits
#define WS2812B_TOTAL_BITS          (WS2812B_LED_COUNT * WS2812B_BITS_PER_LED + WS2812B_RESET_BITS)

// PWM timing parameters (800kHz PWM, Period=90)
#define WS2812B_PWM_PERIOD          90      // ARR value (72MHz/800kHz = 90)
#define WS2812B_CODE_1              59      // Logic '1' (60%)
#define WS2812B_CODE_0              30      // Logic '0' (30%)
#define WS2812B_RESET_LOW           0       // Reset signal

#define WS2812B_POWER               28      // Power control pin

// Color structure (GRB format)
typedef struct {
    rt_uint8_t g;  // Green
    rt_uint8_t r;  // Red
    rt_uint8_t b;  // Blue
} ws2812b_color_t;

// Color constants
#define COLOR_RED       (ws2812b_color_t){0, 255, 0}
#define COLOR_YELLOW    (ws2812b_color_t){255, 255, 0}
#define COLOR_OFF       (ws2812b_color_t){0, 0, 0}

// DMA buffer
static rt_uint16_t pwm_buffer[WS2812B_TOTAL_BITS];
static rt_bool_t dma_transfer_complete = RT_TRUE;

/**
 * @brief Set WS2812B color data to DMA buffer
 */
static void WS2812B_SetColorData(ws2812b_color_t color, rt_uint16_t led_index)
{
    rt_uint32_t grb_value = (color.g << 16) | (color.r << 8) | color.b;
    rt_uint16_t bit_index = led_index * WS2812B_BITS_PER_LED;

    // Encode 24-bit data (from MSB)
    for (rt_int8_t i = 23; i >= 0; i--) {
        if (grb_value & (1 << i)) {
            pwm_buffer[bit_index] = WS2812B_CODE_1;
        } else {
            pwm_buffer[bit_index] = WS2812B_CODE_0;
        }
        bit_index++;
    }

    // Add reset signal
    for (rt_uint16_t i = WS2812B_LED_COUNT * WS2812B_BITS_PER_LED;
         i < WS2812B_TOTAL_BITS; i++) {
        pwm_buffer[i] = WS2812B_RESET_LOW;
    }
}

/* DMA IRQ Handler */
void DMA1_Channel2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_tim1_ch1);
}

/**
 * @brief DMA transfer complete callback
 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);
        dma_transfer_complete = RT_TRUE;
    }
}


void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 89;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}


/* ----------------------- DMA & TIM 初始化 ----------------------- */
void WS2812B_DMA_TIM_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* DMA1_Channel2 配置：Memory to Peripheral */
    hdma_tim1_ch1.Instance = DMA1_Channel2;
    hdma_tim1_ch1.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tim1_ch1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tim1_ch1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tim1_ch1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_tim1_ch1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_tim1_ch1.Init.Mode = DMA_NORMAL;
    hdma_tim1_ch1.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_tim1_ch1);

    __HAL_LINKDMA(&htim1, hdma[TIM_DMA_ID_CC1], hdma_tim1_ch1);

    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn,0,0);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

    /* TIM1 初始化，如果 CubeMX 已生成可直接调用 */
    MX_TIM1_Init();
}

/**
 * @brief Initialize WS2812B driver
 */
static rt_err_t WS2812B_Init(void)
{
    rt_kprintf("Initializing WS2812B PWM+DMA driver...\n");

    // Power control
    rt_pin_mode(WS2812B_POWER, PIN_MODE_OUTPUT);
    rt_pin_write(WS2812B_POWER, PIN_HIGH);

    // Initialize DMA and TIM1
    //MX_DMA_Init();
    //MX_TIM1_Init();
    WS2812B_DMA_TIM_Init();
//    rt_kprintf("1111111111111111111111111\n");

    // Clear DMA buffer
    for (rt_uint16_t i = 0; i < WS2812B_TOTAL_BITS; i++) {
        pwm_buffer[i] = WS2812B_RESET_LOW;
    }

    dma_transfer_complete = RT_TRUE;

    rt_kprintf("WS2812B initialized successfully\n");
    return RT_EOK;
}

/**
 * @brief Update WS2812B display
 */
static rt_err_t WS2812B_Update(void)
{
    if (!dma_transfer_complete) {
        return -RT_EBUSY;
    }

    // Stop PWM+DMA
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);

    // Start DMA transfer
    dma_transfer_complete = RT_FALSE;

    if (HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1,
                             (uint32_t*)pwm_buffer, WS2812B_TOTAL_BITS) != HAL_OK) {

        dma_transfer_complete = RT_TRUE;
        return -RT_ERROR;

    }

    return RT_EOK;
}

/**
 * @brief Wait for DMA transfer complete
 */
static void WS2812B_WaitComplete(void)
{

    rt_uint32_t timeout = 0;
    const rt_uint32_t max_timeout = 1000; // 1s timeout

    while (!dma_transfer_complete && timeout < max_timeout) {
        volatile int delay_count = 72000; // ~1ms @ 72MHz
        while(delay_count--) {
            __asm("nop");
        }
        timeout++;
    }

    if (timeout >= max_timeout) {
        dma_transfer_complete = RT_TRUE;
    }
}

/**
 * @brief Set LED color for all LEDs
 */
static void WS2812B_SetColor(ws2812b_color_t color)
{
    // Set the same color for all 5 LEDs
    for (rt_uint16_t i = 0; i < WS2812B_LED_COUNT; i++) {
        WS2812B_SetColorData(color, i);
    }

    rt_kprintf("Setting color for %d LEDs\n", WS2812B_LED_COUNT);
    WS2812B_Update();
    WS2812B_WaitComplete();
}

/**
 * @brief Set RED color
 */
static void WS2812B_SetRed(void)
{
    rt_kprintf("Setting LED to RED\n");
    WS2812B_SetColor(COLOR_RED);

}

/**
 * @brief Set YELLOW color
 */
static void WS2812B_SetYellow(void)
{
    rt_kprintf("Setting LED to YELLOW\n");
    WS2812B_SetColor(COLOR_YELLOW);
}

/**
 * @brief Turn OFF LED
 */
static void WS2812B_Clear(void)
{
    rt_kprintf("Turning OFF LED\n");
    WS2812B_SetColor(COLOR_OFF);
}

/**
 * @brief WS2812B demonstration thread
 */
static void thread_ws2812b_pwm_dma_entry(void *parameter)
{
    rt_kprintf("WS2812B PWM+DMA Demo Starting...\n");

    // Initialize WS2812B
    if (WS2812B_Init() != RT_EOK) {
        rt_kprintf("WS2812B initialization failed!\n");
        return;
    }

    // Wait for system stabilization
    rt_thread_mdelay(1000);

    // Simple loop: Red -> Yellow -> Off
    rt_uint32_t cycle_count = 0;
    while (1) {
        rt_kprintf("Cycle %d: RED -> YELLOW -> OFF\n", ++cycle_count);

        WS2812B_SetRed();
        rt_thread_mdelay(2000);

        WS2812B_SetYellow();
        rt_thread_mdelay(2000);

        WS2812B_Clear();
        rt_thread_mdelay(1000);
    }
}

/**
 * @brief Application entry point
 */
int ws2812b_pwm_dma_app(void)
{

    rt_thread_init(&tid2, "ws2812b_pwm_dma", thread_ws2812b_pwm_dma_entry, RT_NULL,
                   thread_stack, THREAD_STACK_SIZE, THREAD_PRIORITY, THREAD_TIMESLICE);
    rt_thread_startup(&tid2);


    return RT_EOK;
}


//INIT_COMPONENT_EXPORT(ws2812b_pwm_dma_app);
