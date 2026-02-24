/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body (Integrated Fixes)
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
//0x21用データ
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ★速度制御モード有効化 (ここをコメントアウトすると位置制御モードになります)
#define SpeedControl

#ifndef SpeedControl
#define AngleControl
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define TIMER (double)(TIM6->CNT + Tim_over * 65535)

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
const int AveCount = 4;

uint8_t SendData[8] = {0};
int8_t RecieveData[2] = {0};

uint32_t Tim_over = 0;

int32_t TIM_Count[2] = {0};
int32_t _TIM_Count[2] = {0};

const uint16_t TIM_ppr[2] = {500, 500};

const uint16_t DIR_PIN[2] = {GPIO_PIN_3, GPIO_PIN_10}; // PA3, PA10

uint32_t TIM6_Count = 0;

double TIM_rpm[2] = {0};
double _duty[2] = {0};

double SpareDuty[2] = {0};


double MAX_rpm[2] = {10000.0, 10000.0};

const int32_t MAX_Count[2] = {100000, 100000};
double Kp[2] = {1.0, 1.3}; //ゲイン調整が必要（おそらく振動は信号部によるチャタリングノイズ対策が悪影響をおよぼしているかもしれない）
double Ki[2] = {0.0, 0.0};
double Kd[2] = {0.0, 0.0};

double duty[2] = {0};

enum
{
  TIM2_Motor = 0, // tim1ch1
  TIM3_Motor,     // tim1ch2
  Num_Of_Motor,
  previous = 0,
  current,
  TimeNumber
};

uint16_t TIM_CHANNEL[2] = {TIM_CHANNEL_1, TIM_CHANNEL_2};

TIM_HandleTypeDef TIM[2] = {0}; // tim1,tim1

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM7_Init(void);
/* USER CODE BEGIN PFP */
void Error_Handler(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
inline static long double get_time_s()
{
  return (long double)(TIMER / 1000000.0);
}

inline static long double get_time_ms()
{
  return (long double)(TIMER / 1000.0);
}

inline static uint32_t get_time_us()
{
  return (uint32_t)(TIMER) * 10;
}

inline static void timer_reset()
{
  TIM6->CNT = 0;
  Tim_over = 0;
}

/////USART_PRINTF/////
int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10);
  return len;
}

/////PID_MAIN/////
inline static void _update(double *array, double present)
{
  array[0] = array[1];
  array[1] = present;
}

inline static void _datatoduty(int8_t *Data)
{
  duty[TIM2_Motor] = (double)(Data[0]) / 127.0;
  duty[TIM3_Motor] = (double)(Data[1]) / 127.0;
}

// ----------------------------------------------------------------------------
// PID Drive Function (Fixed)
// ----------------------------------------------------------------------------
double PidDrive(uint8_t number, double target, double interval)
{
  static double integral[Num_Of_Motor] = {0};
  static double diff[Num_Of_Motor][TimeNumber] = {0};
  // ★修正: static変数を配列化し、モータ間の干渉を防ぐ
  static double target_pre[Num_Of_Motor] = {0};

  double p = 0, i = 0, d = 0;
  double pid = 0;

  // モードに応じた現在値と最大値の取得
#ifdef SpeedControl
  double present = TIM_rpm[number];
  double max_val = MAX_rpm[number];
#else
  double present = TIM_Count[number];
  double max_val = MAX_Count[number];
#endif

  // 偏差の更新
  _update(diff[number], target - (present / max_val));

  // 積分項の計算
  integral[number] += ((diff[number][previous] + diff[number][current]) / 2.0) * interval;

  // ★修正: ゼロ除算回避と積分リセット判定
  // 目標値の符号反転、または出力が極小(停止時)に積分をリセット
  // (target * target_pre < 0 で符号違いを判定)
  if ((target * target_pre[number]) < 0.0 || fabs(target) <= 0.01)
  {
    integral[number] = 0;
  }

  target_pre[number] = target; // 次回用に保存

  p = Kp[number] * diff[number][current];
  i = Ki[number] * integral[number];
  d = Kd[number] * (diff[number][current] - diff[number][previous]) / interval;

  pid = p + i + d;

  // 出力リミット (98%)
  if (pid >= 0.98 || pid <= -0.98)
  {
    pid = (pid > 0) ? 0.98 : -0.98;
  }

  // ハードウェアへの出力反映
  if (pid >= 0)
  {
    HAL_GPIO_WritePin(GPIOA, DIR_PIN[number], GPIO_PIN_RESET); // forward
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, DIR_PIN[number], GPIO_PIN_SET); // backward
  }
  __HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(pid));

  return pid;
}

// ----------------------------------------------------------------------------
// Timer 7 Callback (Control Loop - 20ms)
// ----------------------------------------------------------------------------
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  static int32_t ave_diff[Num_Of_Motor][4];
  static int32_t ave[Num_Of_Motor];
  static uint32_t diff_count = 0;

  static long double tim_m[TimeNumber] = {1, 0};
  static long double ave_time[TimeNumber] = {0};

  static int32_t TIM_Count_pre[Num_Of_Motor] = {0};

  if (htim == &htim7) // 20ms Loop
  {
    // エンコーダ値取得（オーバーフロー処理含む）
    TIM_Count[TIM2_Motor] -= (int32_t)(TIM2->CNT - 2147483648);
    TIM2->CNT = 2147483648;

    TIM_Count[TIM3_Motor] += (int32_t)(TIM3->CNT - 32768);
    TIM3->CNT = 32768;

    // 時間計測
    tim_m[current] = get_time_s();
    ave_time[diff_count % 2] = tim_m[current] - tim_m[previous];
    tim_m[previous] = get_time_s();

    for (int num = 0; num < Num_Of_Motor; num++)
    {
      // 速度(RPM)計算
      ave_diff[num][diff_count % AveCount] = TIM_Count[num] - TIM_Count_pre[num];
      ave[num] = (ave_diff[num][0] + ave_diff[num][1] + ave_diff[num][2] + ave_diff[num][3]) / (double)AveCount;
      TIM_rpm[num] = ((double)(ave[num])) / ((ave_time[0] + ave_time[1]) / 2.0) * 60 / TIM_ppr[num];

      // PID制御実行 (インターバル約0.02s)
      _duty[num] = PidDrive(num, duty[num], (ave_time[0] + ave_time[1]) / 2.0);
      TIM_Count_pre[num] = TIM_Count[num];

      // ==========================================================
      // ★追加修正: I2C送信データの事前生成 (オーバーヘッド対策)
      // ==========================================================
      int32_t send_val = 0;

      #ifdef SpeedControl
        // 速度制御時: RPMを送る
        send_val = (int32_t)TIM_rpm[num];
      #else
        // 位置制御時: カウント値を送る
        send_val = TIM_Count[num];
      #endif

      // Big Endian形式でバッファに詰める (MSB -> LSB)
      SendData[num * 4 + 0] = (send_val >> 24) & 0xFF;
      SendData[num * 4 + 1] = (send_val >> 16) & 0xFF;
      SendData[num * 4 + 2] = (send_val >> 8)  & 0xFF;
      SendData[num * 4 + 3] = (send_val >> 0)  & 0xFF;
    }
    diff_count++;
  }
  else if (htim == &htim6) // Microsecond Timer
  {
    Tim_over++;
  }
}

// ----------------------------------------------------------------------------
// I2C Callback (Simplified for Low Overhead)
// ----------------------------------------------------------------------------
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection, uint16_t AddrMatchCode)
{
  if (hi2c->Instance == I2C1)
  {
    if (AddrMatchCode == hi2c->Init.OwnAddress1)
    {
      switch (TransferDirection)
      {
      case I2C_DIRECTION_TRANSMIT:
        // ROSからのデータ受信
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET); // Debug LED ON

        if (HAL_I2C_Slave_Seq_Receive_IT(hi2c, (uint8_t *)RecieveData, (Num_Of_Motor), I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
          Error_Handler();
        }
        _datatoduty(RecieveData);

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET); // Debug LED OFF
        break;

      case I2C_DIRECTION_RECEIVE:
        // ROSへのデータ送信
        // ★修正: 計算済みのSendData配列を送るだけにする
        if (HAL_I2C_Slave_Seq_Transmit_IT(hi2c, SendData, (Num_Of_Motor * 4), I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
          Error_Handler();
        }
        break;
      }
    }
  }
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    HAL_I2C_EnableListen_IT(&hi2c1);
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->ErrorCode != HAL_I2C_ERROR_NONE)
  {
    duty[TIM2_Motor] = 0;
    duty[TIM3_Motor] = 0;
    __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_AF | I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR);
  }
}

// UserInitFunction
void UserInit()
{
  printf("System Init...\r\n");
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_2);

  HAL_TIM_Base_Start_IT(&htim6); // timer 1count=1μs
  HAL_TIM_Base_Start_IT(&htim7); // interrupt timer 20ms

  HAL_TIM_PWM_Start(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor]);
  HAL_TIM_PWM_Start(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor]);

  __HAL_TIM_SET_COMPARE(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor], 0);
  __HAL_TIM_SET_COMPARE(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor], 0);

  HAL_GPIO_WritePin(GPIOA, DIR_PIN[TIM2_Motor], GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, DIR_PIN[TIM3_Motor], GPIO_PIN_RESET);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  printf("System Init Complete\r\n");
  printf("I2C device Address : 0x%lX\r\nI2C DataLength : %d\r\n", hi2c1.Init.OwnAddress1 >> 1, sizeof(RecieveData));

  #ifdef SpeedControl
    printf("DriveMode : SpeedDrive\r\n");
  #else
    printf("DriveMode : AngleDrive\r\n");
  #endif
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
  /* USER CODE BEGIN 1 */
  setbuf(stdout, NULL);
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */

  // Initialize TIM array pointers
  TIM[TIM2_Motor] = htim1;
  TIM[TIM3_Motor] = htim1;

  UserInit();
  while (HAL_I2C_EnableListen_IT(&hi2c1) != HAL_OK);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    printf("Count:%ld,%ld\tRPM:%4.0f,%4.0f\tDuty:%1.2f,%1.2f\tIn:[%d,%d]\r\n",
            TIM_Count[TIM2_Motor], TIM_Count[TIM3_Motor],
            TIM_rpm[TIM2_Motor], TIM_rpm[TIM3_Motor],
            _duty[TIM2_Motor], _duty[TIM3_Motor],
            RecieveData[0], RecieveData[1]);

    HAL_Delay(100);
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  // 20MHz Configuration: HSI(8MHz) / 2 * PLL(5) = 20MHz
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_TIM1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ... Standard MX_Init functions omitted except those modified ... */

/**
 * @brief TIM7 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM7_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim7.Instance = TIM7;
  // ★修正: 20MHzクロックで正確に20ms(50Hz)を作る
  // 20MHz / 2000 = 10kHz
  htim7.Init.Prescaler = 1999;
  // 10kHz / 200 = 50Hz (20ms)
  htim7.Init.Period = 199;

  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

// ----------------------------------------------------------------------------
// Boilerplate Init Functions (Standard)
// ----------------------------------------------------------------------------
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2000090E;
  hi2c1.Init.OwnAddress1 = 66; // 0x21
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM1_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000 - 1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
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
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM2_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  TIM2->CNT = 2147483648;
}

static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  TIM3->CNT = 32768;
}

static void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 20 - 1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3 | GPIO_PIN_10, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void StopAll()
{
  duty[TIM2_Motor] = 0;
  duty[TIM3_Motor] = 0;

  __HAL_TIM_SET_COMPARE(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor], 0);
  __HAL_TIM_SET_COMPARE(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor], 0);

  HAL_TIM_PWM_Stop(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor]);
  HAL_TIM_PWM_Stop(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor]);

  HAL_TIM_Encoder_Stop(&htim2, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Stop(&htim2, TIM_CHANNEL_2);
  HAL_TIM_Encoder_Stop(&htim3, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Stop(&htim3, TIM_CHANNEL_2);

  HAL_TIM_Base_Stop_IT(&htim6);
  HAL_TIM_Base_Stop_IT(&htim7);

  HAL_GPIO_WritePin(GPIOA, DIR_PIN[TIM2_Motor], GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, DIR_PIN[TIM3_Motor], GPIO_PIN_RESET);
}

void Error_Handler(void)
{
  StopAll();
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
