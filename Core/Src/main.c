/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "OLED.h"
#include <string.h>
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
#define LED_NUM 3
typedef enum
{
  STATE_STOP = 0,
  STATE_RUN  = 1
} RunStateTypeDef;
typedef enum
{
  DIR_FORWARD = 0,
  DIR_REVERSE = 1
} RunDirTypeDef;
typedef struct
{
  uint8_t header;
  uint8_t run;
  uint8_t dir;
  uint8_t step_l;
  uint8_t step_h;
  uint8_t check;
} UartPacketTypeDef;
_Static_assert(sizeof(UartPacketTypeDef) == 6, "数据包结构体必须是6字节");
/* 串口反馈发送队列：连续按键或连续发包时，每条反馈都能发出去，不被覆盖 */
#define TX_QUEUE_NUM 4
#define TX_MSG_MAX   64
static char tx_queue[TX_QUEUE_NUM][TX_MSG_MAX];
static volatile uint8_t tx_qlen[TX_QUEUE_NUM];
static volatile uint8_t tx_head  = 0;    // 下一个写入槽
static volatile uint8_t tx_count = 0;    // 队列里待发条数
static char tx_buf[TX_MSG_MAX];          // 正在发送的那一条（中断里还要读，必须独立）
static uint16_t tx_len = 0;
volatile uint8_t  rx_byte;
volatile uint8_t  rx_buf[6];
volatile uint8_t  rx_index = 0;
volatile uint8_t  rx_flag = 0;
volatile uint8_t  uart_tx_busy = 0;
RunStateTypeDef  run_state = STATE_RUN;
RunDirTypeDef    run_dir   = DIR_FORWARD;
uint16_t step_time = 500;
uint8_t  led_index = 0;
uint32_t led_last_time  = 0;
uint32_t oled_last_time = 0;
void LED_SetOne(uint8_t index);
void LED_Next(void);
void KEY_Scan(void);
void UART_ParsePacket(void);
void UART_SendStatus(void);
void OLED_ShowStatus(void);
static void UART_TxKick(void);
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief 串口接收完成回调：只做收字节和置标志，解析放在主循环
  * @retval None
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1)
  {
    if(rx_byte == 0xAA)
    {
      if(rx_index == 0)
      {
        rx_buf[rx_index++] = rx_byte;          // 帧头，开始收包
      }
      else if(rx_index < 6)
      {
        rx_buf[rx_index++] = rx_byte;          // 0xAA也可能是合法数据(如STEP_L)，不能重同步
      }
      else
      {
        rx_index = 0;                          // 只在包外异常时重新对齐
        rx_buf[rx_index++] = rx_byte;
      }
    }
    else
    {
      if(rx_index > 0 && rx_index < 6)
      {
        rx_buf[rx_index++] = rx_byte;
      }
      // 未收到帧头时，丢弃非0xAA字节
    }

    if(rx_index >= 6)
    {
      rx_index = 0;
      rx_flag = 1;                             // 收满6字节，交给主循环解析
    }

    HAL_UART_Receive_IT(&huart1, (uint8_t *)&rx_byte, 1);
  }
}

/**
  * @brief 从反馈队列取一条发出去（中断回调和主循环都会调用）
  * @retval None
  */
static void UART_TxKick(void)
{
    uint8_t tail;
    if(uart_tx_busy)
        return;
    __disable_irq();
    if(tx_count == 0)
    {
        __enable_irq();
        return;
    }
    tail = (uint8_t)((tx_head + TX_QUEUE_NUM - tx_count) % TX_QUEUE_NUM);
    tx_len = tx_qlen[tail];
    memcpy(tx_buf, tx_queue[tail], tx_len);
    tx_count--;
    uart_tx_busy = 1;
    __enable_irq();
    if(HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_buf, tx_len) != HAL_OK)
    {
        uart_tx_busy = 0;     // 启动失败就丢掉这条，避免在中断里死等
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == USART1)
  {
    uart_tx_busy = 0;
    UART_TxKick();          // 这一条发完，立刻发队列里的下一条
  }
}

void LED_SetOne(uint8_t index)
{
    if(index >= LED_NUM)
        index = 0;
    led_index = index;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0,
        (led_index == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3,
        (led_index == 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7,
        (led_index == 2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void LED_Next(void)
{
    if(run_state != STATE_RUN)
        return;
    if(run_dir == DIR_FORWARD)
    {
        led_index++;
        if(led_index >= LED_NUM)
            led_index = 0;
    }
    else
    {
        if(led_index == 0)
            led_index = LED_NUM - 1;
        else
            led_index--;
    }
    LED_SetOne(led_index);
}

/**
  * @brief 按键扫描（40ms消抖，只在主循环调用）
  * @retval None
  */
void KEY_Scan(void)
{
    static uint32_t key1_tick = 0;
    static uint32_t key2_tick = 0;
    static uint8_t key1_last = GPIO_PIN_SET;
    static uint8_t key2_last = GPIO_PIN_SET;
    static uint8_t key1_wait = 0;
    static uint8_t key2_wait = 0;
    const uint32_t DEBOUNCE_TIME = 40;
    uint8_t k1_now = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
    uint8_t k2_now = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    //================ KEY1 PB1 切换方向 =================
    if(key1_last == GPIO_PIN_SET && k1_now == GPIO_PIN_RESET)
    {
        key1_tick = HAL_GetTick();
        key1_wait = 1;   //标记需要等待消抖
    }
    key1_last = k1_now;
    if(key1_wait == 1)
    {
        if(HAL_GetTick() - key1_tick >= DEBOUNCE_TIME)
        {
            //消抖时间到，再次确认按键仍然是低电平，才执行
            if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET)
            {
                run_dir = (run_dir == DIR_FORWARD) ? DIR_REVERSE : DIR_FORWARD;
                OLED_ShowStatus();
                UART_SendStatus();
            }
            key1_wait = 0;
        }
    }
    //================ KEY2 PB3 启停 =================
    if(key2_last == GPIO_PIN_SET && k2_now == GPIO_PIN_RESET)
    {
        key2_tick = HAL_GetTick();
        key2_wait = 1;
    }
    key2_last = k2_now;
    if(key2_wait == 1)
    {
        if(HAL_GetTick() - key2_tick >= DEBOUNCE_TIME)
        {
            if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET)
            {
                run_state = (run_state == STATE_RUN) ? STATE_STOP : STATE_RUN;
                led_last_time = HAL_GetTick();   // 启停后重新计时，避免恢复瞬间多跳一格
                OLED_ShowStatus();
                UART_SendStatus();
            }
            key2_wait = 0;
        }
    }
}

/**
  * @brief 主循环里解析数据包并更新状态
  * @retval None
  */
void UART_ParsePacket(void)
{
    UartPacketTypeDef pkt;
    uint8_t check;
    if(rx_flag == 0)
        return;
    __disable_irq();
    memcpy(&pkt, (const void *)rx_buf, sizeof(pkt));   // 整包一次性搬进结构体
    rx_flag = 0;
    __enable_irq();
    if(pkt.header != 0xAA)
        return;
    check = (uint8_t)((0xAA + pkt.run + pkt.dir + pkt.step_l + pkt.step_h) % 256);
    if(check != pkt.check)
        return;
    run_state = pkt.run ? STATE_RUN : STATE_STOP;
    run_dir   = pkt.dir ? DIR_REVERSE : DIR_FORWARD;
    step_time = ((uint16_t)pkt.step_h << 8) | pkt.step_l;
    if(step_time < 100)  step_time = 100;    // 作业规定范围 100~2000ms
    if(step_time > 2000) step_time = 2000;
    led_last_time = HAL_GetTick();           // 间隔或状态变化后重新计时
    OLED_ShowStatus();
    UART_SendStatus();
}

/**
  * @brief 把当前状态压入反馈队列，并尝试启动中断发送
  * @retval None
  */
void UART_SendStatus(void)
{
    int len;
    if(tx_count >= TX_QUEUE_NUM)
        return;                              // 队列满（4条约10ms发完），极端情况下丢弃本条
    len = sprintf(tx_queue[tx_head],
        "STATE=%s,DIR=%s,STEP=%u,LED=%u\r\n",
        (run_state == STATE_RUN) ? "RUN" : "STOP",
        (run_dir == DIR_FORWARD) ? "FWD" : "REV",
        (unsigned int)step_time,
        (unsigned int)(led_index + 1));
    tx_qlen[tx_head] = (uint8_t)len;
    __disable_irq();
    tx_head = (uint8_t)((tx_head + 1) % TX_QUEUE_NUM);
    tx_count++;
    __enable_irq();
    UART_TxKick();                           // 空闲就马上发，忙就排队
}

void OLED_ShowStatus(void)
{
    OLED_Clear();
    // 第1行：运行状态
    OLED_ShowString(1, 1, "STATE:");
    if(run_state == STATE_RUN)
    {
        OLED_ShowString(1, 8, "RUN");
    }
    else
    {
        OLED_ShowString(1, 8, "STOP");
    }

    // 第2行：方向
    OLED_ShowString(2, 1, "DIR:");
    if(run_dir == DIR_FORWARD)
    {
        OLED_ShowString(2, 6, "FWD");
    }
    else
    {
        OLED_ShowString(2, 6, "REV");
    }

    // 第3行：间隔时间（100~999 显示3位，1000~2000 显示4位，不加前导0）
    OLED_ShowString(3, 1, "STEP:");
    uint8_t digits = (step_time >= 1000) ? 4 : 3;
    OLED_ShowNum(3, 7, step_time, digits);
    OLED_ShowString(3, 7 + digits, "ms");

    // 第4行：当前LED编号
    OLED_ShowString(4, 1, "LED:");
    OLED_ShowNum(4, 6, (led_index + 1), 1);
}
/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
  /* MCU Configuration--------------------------------------------------------*/
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  /* Configure the system clock */
  SystemClock_Config();
  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  LED_SetOne(0);
  OLED_ShowStatus();
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&rx_byte, 1);
  led_last_time  = HAL_GetTick();
  oled_last_time = HAL_GetTick();
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    KEY_Scan();
    UART_ParsePacket();
    if(run_state == STATE_RUN)
    {
        if(HAL_GetTick() - led_last_time >= step_time)
        {
            led_last_time = HAL_GetTick();
            LED_Next();
        }
    }
    if(HAL_GetTick() - oled_last_time >= 500)
    {
        oled_last_time = HAL_GetTick();
        OLED_ShowStatus();
    }
    /* USER CODE END 3 */
  }
  /* USER CODE BEGIN 4 */
  /* USER CODE END 4 */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error source line number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
/**
  * @brief This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();
    while (1)
    {
        // 卡住在这里，代表硬件初始化出错
    }
    /* USER CODE END Error_Handler_Debug */
}
