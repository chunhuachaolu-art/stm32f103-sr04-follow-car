/* USER CODE BEGIN Header */
/**
  * @file    main.c
  * @brief   7qy - 双超声波目标跟随小车 v3
  *          顺序状态机：测距→方向判断→距离判断→动作→循环
  *          两个HC-SR04交替探测（30ms触发，60ms一轮）
  *          目标距离30cm，3级速度（100%/70%/50%）
  *          运动时停止测距（禁用TIM4中断）
  *          传感器故障时PC13 LED常亮（同时禁用TB6612）
  *          TB6612: PA2=AIN1 PA3=AIN2 PA4=BIN1 PA5=BIN2 PC13=STBY/LED
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sr04.h"
#include <stdio.h>
#include <math.h>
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
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
SR04_t sr04_left;
SR04_t sr04_right;

static volatile float g_dist_left  = SR04_ERROR_DISTANCE;
static volatile float g_dist_right = SR04_ERROR_DISTANCE;
static volatile uint32_t g_last_valid_left  = 0;
static volatile uint32_t g_last_valid_right = 0;

/* ----- 阈值 ----- */
#define SR04_TIMEOUT_MS      100     /* SR04 状态超时复位（ms） */
#define SENSOR_FAIL_MS       300     /* 300ms 无有效数据视为传感器故障 */
#define DETECT_RANGE_CM      100.0f  /* 1 米检测范围 */
#define TARGET_DIST_CM       30.0f   /* 目标保持距离 30cm */
#define CENTER_THRESHOLD     5.0f    /* 居中消抖阈值 5cm */
#define DIST_HYSTERESIS      5.0f    /* 距离消抖阈值 5cm */
#define MOVE_TIME_MS         30      /* 每步运动时间 30ms */
#define BLINK_INTERVAL_MS    500     /* LED 闪烁间隔 */

/* ----- 速度等级（TIM1 Period=499） ----- */
#define SPEED_HIGH  499   /* 100% */
#define SPEED_MED   349   /* ~70% */
#define SPEED_LOW   250   /* ~50% */

/* ----- TB6612 引脚 ----- */
#define MOTOR_AIN1_PORT  GPIOA
#define MOTOR_AIN1_PIN   GPIO_PIN_2
#define MOTOR_AIN2_PORT  GPIOA
#define MOTOR_AIN2_PIN   GPIO_PIN_3
#define MOTOR_BIN1_PORT  GPIOA
#define MOTOR_BIN1_PIN   GPIO_PIN_4
#define MOTOR_BIN2_PORT  GPIOA
#define MOTOR_BIN2_PIN   GPIO_PIN_5
#define STBY_PORT        GPIOC
#define STBY_PIN         GPIO_PIN_13

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void Motor_Forward(int pwm);
static void Motor_Backward(int pwm);
static void Motor_TurnLeft(int pwm);
static void Motor_TurnRight(int pwm);
static void Motor_Stop(void);
static int  SelectSpeed(float error);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* printf 重定向 */
#ifdef __GNUC__
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
#endif

/* ===== 电机控制函数 ===== */

static void Motor_Forward(int pwm)
{
    HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm);
}

static void Motor_Backward(int pwm)
{
    HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm);
}

static void Motor_TurnLeft(int pwm)
{
    HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm);
}

static void Motor_TurnRight(int pwm)
{
    HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm);
}

static void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    HAL_GPIO_WritePin(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, GPIO_PIN_RESET);
}

/**
  * @brief  根据误差大小自动选择速度等级
  */
static int SelectSpeed(float error)
{
    if (error > 20.0f)  return SPEED_HIGH;
    if (error > 10.0f)  return SPEED_MED;
    return SPEED_LOW;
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
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  SR04_Init(&sr04_left,  &htim3, TIM_CHANNEL_1, GPIOB, GPIO_PIN_0);
  SR04_Init(&sr04_right, &htim3, TIM_CHANNEL_2, GPIOB, GPIO_PIN_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
  HAL_TIM_Base_Start_IT(&htim4);
  printf("7qy: Dual SR04 Follow v3 (STM32F103)\r\n");

  /* ===== 上电预热：等待两个 SR04 首次有效读数（最多 3 秒） ===== */
  {
      uint32_t t0 = HAL_GetTick();
      int got_left = 0, got_right = 0;
      while ((HAL_GetTick() - t0) < 3000)
      {
          if (SR04_IsDataReady(&sr04_left))
          {
              float d = SR04_GetDistance(&sr04_left);
              if (d > 0) {
                  g_dist_left = d;
                  printf("First L: %.1f cm\r\n", d);
              }
              g_last_valid_left = HAL_GetTick();
              got_left = 1;
          }
          if (SR04_IsDataReady(&sr04_right))
          {
              float d = SR04_GetDistance(&sr04_right);
              if (d > 0) {
                  g_dist_right = d;
                  printf("First R: %.1f cm\r\n", d);
              }
              g_last_valid_right = HAL_GetTick();
              got_right = 1;
          }
          if (got_left && got_right) break;

          /* 超时保护（预热期间） */
          {
              static uint32_t tl = 0, tr = 0;
              uint32_t now = HAL_GetTick();
              if (sr04_left.state == SR04_STATE_IDLE)
                  tl = now;
              else if ((now - tl) > SR04_TIMEOUT_MS) {
                  sr04_left.state = SR04_STATE_IDLE;
                  tl = now;
              }
              if (sr04_right.state == SR04_STATE_IDLE)
                  tr = now;
              else if ((now - tr) > SR04_TIMEOUT_MS) {
                  sr04_right.state = SR04_STATE_IDLE;
                  tr = now;
              }
          }
          HAL_Delay(10);
      }
      if (!got_left)  printf("!! SR04 LEFT warm-up FAILED !!\r\n");
      if (!got_right) printf("!! SR04 RIGHT warm-up FAILED !!\r\n");
      if (got_left && got_right)
          printf("Both SR04 sensors OK\r\n");
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ===== 1. 等待一轮完整测距（两个传感器都有新数据） ===== */
    /* 清除旧的 data_ready，确保获取新一轮数据 */
    __disable_irq();
    sr04_left.data_ready = 0;
    sr04_right.data_ready = 0;
    __enable_irq();

    /* 等待两个传感器都完成测量，或整轮超时 */
    {
        uint32_t t_l = HAL_GetTick(), t_r = HAL_GetTick();
        uint32_t round_start = HAL_GetTick();

        while (!sr04_left.data_ready || !sr04_right.data_ready)
        {
            uint32_t now = HAL_GetTick();

            /* SR04 状态超时保护：卡在 WAIT_ECHO/CAPTURING 超过 100ms 则复位 */
            if (sr04_left.state == SR04_STATE_IDLE)
                t_l = now;
            else if ((now - t_l) > SR04_TIMEOUT_MS) {
                sr04_left.state = SR04_STATE_IDLE;
                t_l = now;
            }
            if (sr04_right.state == SR04_STATE_IDLE)
                t_r = now;
            else if ((now - t_r) > SR04_TIMEOUT_MS) {
                sr04_right.state = SR04_STATE_IDLE;
                t_r = now;
            }

            /* 整轮超时：超过 300ms 放弃等待 */
            if ((now - round_start) > SENSOR_FAIL_MS)
                break;
        }
    }

    /* ===== 2. 读取测距结果（关中断防止 TIM4 ISR 触发新测量覆盖数据） ===== */
    {
        float dl, dr;
        uint8_t left_ready, right_ready;

        __disable_irq();
        dl = sr04_left.distance_cm;
        dr = sr04_right.distance_cm;
        left_ready  = sr04_left.data_ready;
        right_ready = sr04_right.data_ready;
        sr04_left.data_ready = 0;
        sr04_right.data_ready = 0;
        __enable_irq();

        g_dist_left  = (dl > 0 && left_ready)  ? dl : SR04_ERROR_DISTANCE;
        g_dist_right = (dr > 0 && right_ready) ? dr : SR04_ERROR_DISTANCE;

        if (left_ready)  g_last_valid_left  = HAL_GetTick();
        if (right_ready) g_last_valid_right = HAL_GetTick();
    }

    /* ===== 3. 传感器健康检测 ===== */
    {
        uint32_t now = HAL_GetTick();
        uint8_t left_ok  = (g_last_valid_left  != 0) &&
                           ((now - g_last_valid_left)  < SENSOR_FAIL_MS);
        uint8_t right_ok = (g_last_valid_right != 0) &&
                           ((now - g_last_valid_right) < SENSOR_FAIL_MS);

        if (!left_ok || !right_ok)
        {
            /* 任一传感器故障 → PC13 LOW = LED 常亮 + TB6612 失能 */
            Motor_Stop();
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);//

            {
                static uint32_t t_fail = 0;
                if ((now - t_fail) >= 1000)
                {
                    uint32_t age_l = (g_last_valid_left != 0) ? (now - g_last_valid_left) : 9999;
                    uint32_t age_r = (g_last_valid_right != 0) ? (now - g_last_valid_right) : 9999;
                    printf("SENSOR FAIL! L:%d(%ums) R:%d(%ums)\r\n",
                           left_ok, (unsigned)age_l, right_ok, (unsigned)age_r);
                    t_fail = now;
                }
            }
            continue;
        }
    }

    /* ===== 4. 方向与距离判断（顺序状态机） ===== */
    {
        float dl = g_dist_left;
        float dr = g_dist_right;

        uint8_t left_in  = (dl > 0 && dl <= DETECT_RANGE_CM);
        uint8_t right_in = (dr > 0 && dr <= DETECT_RANGE_CM);

        /* 步骤 A：1m 内无物体 → 停车 + LED 闪烁 → 跳回测距 */
        if (!left_in && !right_in)
        {
            Motor_Stop();

            {
                static uint32_t blink_tick = 0;
                if ((HAL_GetTick() - blink_tick) >= BLINK_INTERVAL_MS)
                {
                    HAL_GPIO_TogglePin(STBY_PORT, STBY_PIN);
                    blink_tick = HAL_GetTick();
                }
            }
            continue;
        }

        /* 启用 TB6612 */
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);

        /* 步骤 B：仅一侧检测到 → 转向该侧 → 跳回测距 */
        if (left_in != right_in)
        {
            /* 运动前：停止测距（禁用 TIM4 更新中断） */
            __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);

            if (left_in)
                Motor_TurnLeft(SPEED_MED);    /* 仅左侧检测到 → 物体偏左 */
            else
                Motor_TurnRight(SPEED_MED);   /* 仅右侧检测到 → 物体偏右 */
            HAL_Delay(MOVE_TIME_MS);
            Motor_Stop();

            /* 运动后：恢复测距 */
            __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
            continue;
        }

        /* 步骤 C：两侧都有目标 → 先检查方向 */
        /* 近距离时使用更小的居中阈值，防止近距离遮挡时两侧读数接近被误判为居中 */
        float diff = fabsf(dl - dr);
        float center_th = (fminf(dl, dr) < TARGET_DIST_CM) ? 2.0f : CENTER_THRESHOLD;
        if (diff > center_th)
        {
            /* 方向不正确 → 转向使两侧距离相等 → 跳回测距 */
            int spd = SelectSpeed(diff);

            __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);
            if (dl < dr)
                Motor_TurnLeft(spd);    /* 左近右远 → 物体偏左 → 左转 */
            else
                Motor_TurnRight(spd);   /* 右近左远 → 物体偏右 → 右转 */
            HAL_Delay(MOVE_TIME_MS);
            Motor_Stop();
            __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
            continue;
        }

        /* 步骤 D：方向正确 → 检查距离 */
        float avg = (dl + dr) / 2.0f;
        if (avg > TARGET_DIST_CM + DIST_HYSTERESIS)
        {
            /* 距离 > 35cm → 前进 → 跳回测距 */
            int spd = SelectSpeed(avg - TARGET_DIST_CM);

            __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);
            Motor_Forward(spd);
            HAL_Delay(MOVE_TIME_MS);
            Motor_Stop();
            __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
            continue;
        }
        if (avg < TARGET_DIST_CM - DIST_HYSTERESIS)
        {
            /* 距离 < 25cm → 后退 → 跳回测距 */
            int spd = SelectSpeed(TARGET_DIST_CM - avg);

            __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);
            Motor_Backward(spd);
            HAL_Delay(MOVE_TIME_MS);
            Motor_Stop();
            __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
            continue;
        }

        /* 步骤 E：方向和距离都正确 → 停车 → 跳回测距 */
        Motor_Stop();
    }

    /* 每 500ms 打印一次诊断 */
    {
        static uint32_t t_print = 0;
        uint32_t now = HAL_GetTick();
        if ((now - t_print) >= 500)
        {
            int dl = (int)g_dist_left;
            int dr = (int)g_dist_right;
            printf("L:%d R:%d\r\n", dl, dr);
            t_print = now;
        }
    }

    /* USER CODE END 3 */
  }
  /* USER CODE END WHILE */
}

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

  /** Initializes the CPU, AHB, APB buses clocks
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 24;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 499;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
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

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 719;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 2999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */
  /* 强制将 ARR 预装载值写入影子寄存器，确保首个周期就是 30ms */
  __HAL_TIM_ENABLE(&htim4);
  htim4.Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_DISABLE(&htim4);
  __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA2 PA3 PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ===== TIM4 周期中断：交替触发左右 SR04 ===== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        static uint8_t toggle = 0;
        if (toggle)
            SR04_Trigger(&sr04_left);
        else
            SR04_Trigger(&sr04_right);
        toggle = !toggle;
    }
}

/* ===== TIM3 输入捕获中断：处理 SR04 回波 ===== */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
            SR04_IC_IRQHandler(&sr04_left);
        if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
            SR04_IC_IRQHandler(&sr04_right);
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and the line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
