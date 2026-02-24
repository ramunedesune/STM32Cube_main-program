/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Fixed: I2C Size 2-Bytes for 0x24 Slave)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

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
// ★速度制御モード
#define SpeedControl

#ifndef SpeedControl
#define AngleControl
#endif

// 加速度リミット (ランプ制御用)
#define ACCEL_LIMIT 0.02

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

// 通信データバッファ
uint8_t SendData[8]={0};

// ★修正: 受信バッファ (2バイト受信を想定)
int8_t ReceiveData[2]={0};

uint32_t Tim_over=0;

int32_t TIM_Count[2] = {0};
int32_t TIM_Offset[2] = {0};

int32_t _TIM_Count[2] = {0};

const uint16_t TIM_ppr[2] = {100, 100};

// GPIOAを使用
const uint16_t DIR_PIN[2] = {GPIO_PIN_3, GPIO_PIN_10};

uint32_t TIM6_Count = 0;

double TIM_rpm[2] = {0};
double _duty[2] = {0};

double SpareDuty[2] = {0};

double MAX_rpm[2] = {10000.0, 10000.0};

const int32_t MAX_Count[2] = {100000, 100000};

double Kp[2] = {0.8, 1.1};
double Ki[2] = {0.0, 0.0};
double Kd[2] = {0.0, 0.0};

double duty[2] = {0};
double ramped_target[2] = {0};

enum{
	TIM2_Motor = 0,//tim1ch1 (Cable: Makitori)
	TIM3_Motor,    //tim1ch2 (Brush: Kaishu)
	Num_Of_Motor,
	previous = 0,
	current,
	TimeNumber
};

uint16_t TIM_CHANNEL[2] = {TIM_CHANNEL_1, TIM_CHANNEL_2};

TIM_HandleTypeDef TIM[2] = {0};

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
static void Config_PWM_Pins(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
inline static long double get_time_s(){
	return (long double)(TIMER / 1000000.0);
}

inline static long double get_time_ms(){
	return (long double)(TIMER / 1000.0);
}

inline static uint32_t get_time_us(){
	return (uint32_t)(TIMER)*10;
}

inline static void timer_reset(){
	TIM6->CNT = 0;
	Tim_over = 0;
}

/////USART_PRINTF/////
int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2,(uint8_t *)ptr,len,10);
  return len;
}

////MOTOR_DRIVE_TEST////
void drive_duty(uint8_t number,double duty){
	if(duty >= 0){
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_RESET);//正転
	}else{
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_SET);  //逆転
	}
	__HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(duty));
}

/////PID_MAIN/////
inline static void _update(double *array,double present)
{
	array[0] = array[1];
	array[1] = present;
}

inline static void _datatoduty(int8_t* Data){
	 // ★修正: 受信データマッピング
	 // ROS側が [Makitori, Kaishu] の順で送っていると仮定
	 duty[TIM2_Motor] = (double)(Data[0]) / 127.0; // ケーブル
	 duty[TIM3_Motor] = (double)(Data[1]) / 127.0; // ブラシ
}

// PID Drive Function
double PidDrive(uint8_t number, double target, double interval)
{
	/*
	static double integral[Num_Of_Motor] = {0};
	static double diff[Num_Of_Motor][TimeNumber] = {0};
	static double target_pre[Num_Of_Motor] = {0};

	double p=0 ,i=0 ,d=0;
	*/
	double pid = target;

	/*
	#ifdef SpeedControl
		double present = TIM_rpm[number];
		double max_val = MAX_rpm[number];
	#else
		double present = TIM_Count[number] - TIM_Offset[number];
		double max_val = MAX_Count[number];
	#endif

	_update(diff[number], target - (present/max_val));
	integral[number] += ((diff[number][previous]+diff[number][current])/2.0) * interval;

	if((target * target_pre[number]) < 0.0 || fabs(target) <= 0.01){
		integral[number] = 0;
	}

	target_pre[number] = target;

	p = Kp[number] * diff[number][current];
	i = Ki[number] * integral[number];
	d = Kd[number] * (diff[number][current]-diff[number][previous])/interval;
	pid = p + i + d;
*/
	if (pid >= 0.98 || pid <= -0.98){
		pid = (pid > 0) ? 0.98 : -0.98;
	}

	if(pid >= 0){
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_RESET);
	}else{
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_SET);
	}
	__HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(pid));

	return pid;
}

// ----------------------------------------------------------------------------
// Timer 7 Callback (Control Loop)
// ----------------------------------------------------------------------------
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static int32_t ave_diff[Num_Of_Motor][4];
	static int32_t ave[Num_Of_Motor];
	static uint32_t diff_count=0;

	static long double tim_m[TimeNumber]={1,0};
	static long double ave_time[TimeNumber]={0};

	static int32_t TIM_Count_pre[Num_Of_Motor] ={0};

	if (htim == &htim7){//20ms Loop

		_datatoduty(ReceiveData);

		// エンコーダ更新
		TIM_Count[TIM2_Motor] += (int32_t)(TIM2->CNT - 2147483648);
    	TIM2->CNT = 2147483648;

	    TIM_Count[TIM3_Motor] += (int32_t)(TIM3->CNT - 32768);
	    TIM3->CNT = 32768;

		// 時間計測
		tim_m[current] = get_time_s();
		ave_time[diff_count % 2] = tim_m[current] - tim_m[previous];
		tim_m[previous] = get_time_s();

    	for(int num = 0; num < Num_Of_Motor; num++){
    		// 速度計算
    		ave_diff[num][diff_count % AveCount] = TIM_Count[num] - TIM_Count_pre[num];
    		ave[num] = (ave_diff[num][0] + ave_diff[num][1] + ave_diff[num][2] + ave_diff[num][3]) / (double)AveCount;
    		TIM_rpm[num] = ((double)(ave[num])) / ((ave_time[0] + ave_time[1]) / 2.0) * 60 / TIM_ppr[num];

    		// ランプ制御
    		double final_target = duty[num];
    		double current_cmd = ramped_target[num];
    		double step = ACCEL_LIMIT;

    		if (final_target > current_cmd + step) {
    			current_cmd += step;
    		} else if (final_target < current_cmd - step) {
    			current_cmd -= step;
    		} else {
    			current_cmd = final_target;
    		}
    		ramped_target[num] = current_cmd;

    		// PID制御
    		_duty[num] = PidDrive(num, ramped_target[num], (ave_time[0] + ave_time[1])/2.0);

    		TIM_Count_pre[num] = TIM_Count[num];

			// 送信データ生成
			int32_t send_val = 0;
			#ifdef SpeedControl
				send_val = (int32_t)TIM_rpm[num];
			#else
				send_val = TIM_Count[num] - TIM_Offset[num];
			#endif

			SendData[num*4+0] = (send_val >> 24) & 0xFF;
			SendData[num*4+1] = (send_val >> 16) & 0xFF;
			SendData[num*4+2] = (send_val >> 8)  & 0xFF;
			SendData[num*4+3] = (send_val >> 0)  & 0xFF;
    	}
    	diff_count++;

	} else if(htim == &htim6){//Timer Overflow
    	Tim_over++;
    }
}

// ----------------------------------------------------------------------------
// I2C Callback
// ----------------------------------------------------------------------------
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection, uint16_t AddrMatchCode) {
   if(hi2c->Instance == I2C1) {
     if(AddrMatchCode == hi2c->Init.OwnAddress1)
     {
    	 switch(TransferDirection){
    	 case I2C_DIRECTION_TRANSMIT:
    		 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_SET);
    		 // ★修正: 受信サイズを2バイトに指定 (ROS側が2バイト送信しているため)
    		 if(HAL_I2C_Slave_Seq_Receive_IT(hi2c, (uint8_t*)ReceiveData, 2, I2C_FIRST_AND_LAST_FRAME) != HAL_OK){
    			 Error_Handler();
    		 }
    		 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);
		 	 break;

    	 case I2C_DIRECTION_RECEIVE:
    		 if (HAL_I2C_Slave_Seq_Transmit_IT(hi2c, SendData, 8, I2C_FIRST_AND_LAST_FRAME) != HAL_OK){
				 Error_Handler();
		 	 }
		 	 break;
    	 }
     }
   }
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance==I2C1){
      HAL_I2C_EnableListen_IT(&hi2c1);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
	if (hi2c->ErrorCode != HAL_I2C_ERROR_NONE) {
		duty[TIM2_Motor] = 0;
		duty[TIM3_Motor] = 0;
		__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_AF | I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR);
	}
}

// PWMピン(PA8, PA9)を強制的に有効にする関数
static void Config_PWM_Pins(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* TIM1 GPIO Configuration
       PA8     ------> TIM1_CH1
       PA9     ------> TIM1_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF6_TIM1; // STM32F3系の場合
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

//UserInitFunction
void UserInit(){
	printf("System Init...\r\n");
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_2);

	HAL_TIM_Base_Start_IT(&htim6);
	HAL_TIM_Base_Start_IT(&htim7);

	// PWMピンの設定を適用
	Config_PWM_Pins();

	HAL_TIM_PWM_Start(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor]);
	HAL_TIM_PWM_Start(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor]);

	__HAL_TIM_SET_COMPARE(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor], 0);
	__HAL_TIM_SET_COMPARE(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor], 0);

	HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM2_Motor],GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM3_Motor],GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);

	// Offset処理
	HAL_Delay(100);
	TIM_Offset[TIM2_Motor] = TIM_Count[TIM2_Motor];
	TIM_Offset[TIM3_Motor] = TIM_Count[TIM3_Motor];

	printf("System Init Complete\r\n");
	// アドレス表示: 0x48(Dec:72) >> 1 = 0x24(Dec:36)
	printf("I2C Address : 0x%lX\r\n", hi2c1.Init.OwnAddress1 >> 1);

	#ifdef SpeedControl
		printf("DriveMode : SpeedDrive\r\n");
	#else
		printf("DriveMode : AngleDrive\r\n");
	#endif
}
/* USER CODE END 0 */

/**
* @brief The application entry point.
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

while(HAL_I2C_EnableListen_IT(&hi2c1) != HAL_OK);

/* USER CODE END 2 */

/* Infinite loop */
/* USER CODE BEGIN WHILE */
while (1)
{
/* USER CODE END WHILE */

/* USER CODE BEGIN 3 */
// デバッグ表示
printf("Rx:[%d,%d]\tDuty:%1.2f,%1.2f\r\n",
ReceiveData[0], ReceiveData[1],
_duty[TIM2_Motor], _duty[TIM3_Motor]);

HAL_Delay(100);
}
/* USER CODE END 3 */
}

void SystemClock_Config(void)
{
RCC_OscInitTypeDef RCC_OscInitStruct = {0};
RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
RCC_OscInitStruct.HSIState = RCC_HSI_ON;
RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL5; // 20MHz
if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
{
Error_Handler();
}

RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
{
Error_Handler();
}
PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1|RCC_PERIPHCLK_TIM1;
PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
{
Error_Handler();
}
}

static void MX_I2C1_Init(void)
{
hi2c1.Instance = I2C1;
hi2c1.Init.Timing = 0x2000090E;
// ★修正: アドレス0x24 (7bit) -> 0x48 (8bit/Shifted)
hi2c1.Init.OwnAddress1 = 72; // (0x24 << 1)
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

static void MX_TIM7_Init(void)
{
TIM_MasterConfigTypeDef sMasterConfig = {0};

htim7.Instance = TIM7;
htim7.Init.Prescaler = 400-1;
htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
htim7.Init.Period = 1000-1;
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

static void MX_TIM1_Init(void)
{
TIM_MasterConfigTypeDef sMasterConfig = {0};
TIM_OC_InitTypeDef sConfigOC = {0};
TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

htim1.Instance = TIM1;
htim1.Init.Prescaler = 0;
htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
htim1.Init.Period = 1000-1;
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
htim6.Init.Prescaler = 20-1;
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

HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_10, GPIO_PIN_RESET);
HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_10;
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

void StopAll(){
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

HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM2_Motor],GPIO_PIN_RESET);
HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM3_Motor],GPIO_PIN_RESET);
}

void Error_Handler(void)
{
__disable_irq();
StopAll();
while (1)
{
}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
