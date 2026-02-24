/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

uint8_t SendData[8]={0};
int8_t RecieveData[2]={0};

uint32_t Tim_over=0;

int32_t TIM_Count[2] = {0};
int32_t _TIM_Count[2] = {0};

const uint16_t TIM_ppr[2] = {100,
							 100};

const uint16_t DIR_PIN[2] = {GPIO_PIN_3,
					   GPIO_PIN_10};

uint32_t TIM6_Count = 0;

double TIM_rpm[2] = {0};
double _duty[2] = {0};

double SpareDuty[2] = {0};

double MAX_rpm[2] = {10000.0,
					 10000.0};

const int32_t MAX_Count[2] = {100000,//
							  100000};

double Kp[2] = {1.0,1.0};
double Ki[2] = {0.0,0.0};
double Kd[2] = {0.0,0.0};

double duty[2] = {0};

enum{
	TIM2_Motor = 0,//tim1ch1
	TIM3_Motor,    //tim1ch2
	Num_Of_Motor,
	previous = 0,
	current,
	TimeNumber
};

uint16_t TIM_CHANNEL[2] = {TIM_CHANNEL_1, //tim1ch1
						   TIM_CHANNEL_2}; //tim1ch2

TIM_HandleTypeDef TIM[2] = {0};//tim1,tim1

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
int _write(int file, char *ptr, int len)//over write uart _write()
{
  HAL_UART_Transmit(&huart2,(uint8_t *)ptr,len,10);
  return len;
}

////MOTOR_DRIVE_TEST////
void drive_duty(uint8_t number,double duty){
	if(duty >= 0){
		HAL_GPIO_WritePin(GPIOC,DIR_PIN[number],GPIO_PIN_RESET);//正転
	}else{
		HAL_GPIO_WritePin(GPIOC,DIR_PIN[number],GPIO_PIN_SET);
	}
	__HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(duty));
}

/////PID_MAIN/////
inline static void _update(double *array,double present)
{
	array[0] = array[1];
	array[1] = present;
}

#ifdef AngleControl

int mode = 1;
double PidDrive(uint8_t number,double target,double interval)//INPUT  target:target Angle(-1.0~1.0),present:now Count,interval:process time
{
	static double integral[Num_Of_Motor] = {0};
	static double diff[Num_Of_Motor][TimeNumber] = {0};
	static double target_pre = 0;

	double p=0 ,i=0 ,d=0;
	double pid = 0;
	double present = TIM_Count[number];
	_update(diff[number],target-(present/MAX_Count[number]));
	integral[number] += ((diff[number][previous]+diff[number][current])/2.0) * interval;

	if((target/target_pre) < 0.0 || fabs(duty[number]) <= 0.01){
		integral[number] = 0;
	}

	target_pre = target;

	p = Kp[number] * diff[number][current];
	i = Ki[number] * integral[number];
	d = Kd[number] * (diff[number][current]-diff[number][previous])/interval;
	pid = p + i + d;

	if (pid >= 0.98 || pid <= -0.98){//limit pid value
		pid /= fabs(pid);
		pid *= 0.98;
	}

	if(pid >= 0){
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_RESET);//forward
	}else{
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_SET);//backward
	}
	__HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(pid));
	return pid;
}

#endif

#ifdef SpeedControl

int mode = 2;
double PidDrive(uint8_t number,double target,double interval)//INPUT  target:target RPM,present:now RPM,interval:process time
{
	static double integral[Num_Of_Motor] = {0};
	static double diff[Num_Of_Motor][TimeNumber] = {0};
	static double target_pre = 0;

	double p=0 ,i=0 ,d=0;
	double pid = 0;
	double present = TIM_rpm[number];
	_update(diff[number],target-(present/MAX_rpm[number]));
	integral[number] += ((diff[number][previous]+diff[number][current])/2.0) * interval;

	if((target/target_pre) < 0.0 || fabs(duty[number]) <= 0.01){
		integral[number] = 0;
	}

	target_pre = target;

	p = Kp[number] * diff[number][current];
	i = Ki[number] * integral[number];
	d = Kd[number] * (diff[number][current]-diff[number][previous])/interval;
	pid = p + i + d;

	if (pid >= 0.98 || pid <= -0.98){
		pid /= fabs(pid);
		pid *= 0.98;
	}

	if(pid >= 0){
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_RESET);//forward
	}else{
		HAL_GPIO_WritePin(GPIOA,DIR_PIN[number],GPIO_PIN_SET);//backward
	}
	__HAL_TIM_SET_COMPARE(&TIM[number], TIM_CHANNEL[number], TIM[number].Init.Period * fabs(pid));
	return pid;
}//OUTPUT  duty(-1.0~1.0)

#endif

/////QEI_AND_PID/////
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static int32_t ave_diff[Num_Of_Motor][4];
	static int32_t ave[Num_Of_Motor];
	static uint32_t diff_count=0;

	static long double tim_m[TimeNumber]={1,0};
	static long double ave_time[TimeNumber]={0};

	static int32_t TIM_Count_pre[Num_Of_Motor] ={0};

	if (htim == &htim7){//20ms
		TIM_Count[TIM2_Motor] += (int32_t)(TIM2->CNT - 2147483648);
    	TIM2->CNT = 2147483648;

	    TIM_Count[TIM3_Motor] += (int32_t)(TIM3->CNT - 32768);
	    TIM3->CNT = 32768;//8bitMax/2

		tim_m[current] = get_time_s();
		ave_time[diff_count % 2] = tim_m[current] - tim_m[previous];
		tim_m[previous] = get_time_s();

    	for(int num = 0;num < Num_Of_Motor;num++){
    		ave_diff[num][diff_count % AveCount] = TIM_Count[num] - TIM_Count_pre[num];
    		ave[num] = (ave_diff[num][0] + ave_diff[num][1] + ave_diff[num][2] + ave_diff[num][3]) / (double)AveCount;
    		TIM_rpm[num] = ((double)(ave[num])) / ((ave_time[0] + ave_time[1]) / 2.0) * 60 / TIM_ppr[num];
    		_duty[num] = PidDrive(num,duty[num],(ave_time[0] + ave_time[1])/2.0);
    		TIM_Count_pre[num] = TIM_Count[num];
    	}
    	diff_count++;

	} else if(htim == &htim6){//Timer Overflow 6.5535ms
    	Tim_over++;
    }
}

inline static void _datatoduty(int8_t* Data){
	 duty[TIM2_Motor] = (double)(Data[0]) / 127.0;
	 duty[TIM3_Motor] = (double)(Data[1]) / 127.0;
}

/////JETSON_I2C_COMMUNICATION/////
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection, uint16_t AddrMatchCode) {
   if(hi2c->Instance == I2C1) {
     if(AddrMatchCode == hi2c->Init.OwnAddress1)
     {
    	 switch(TransferDirection){
    	 case I2C_DIRECTION_TRANSMIT:
    		 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_SET);
    		 SpareDuty[TIM2_Motor] = duty[TIM2_Motor];
    		 SpareDuty[TIM3_Motor] = duty[TIM3_Motor];

		 	 if(HAL_I2C_Slave_Seq_Receive_IT(hi2c, (uint8_t*)RecieveData, (Num_Of_Motor),I2C_FIRST_AND_LAST_FRAME) != HAL_OK){
		 		 Error_Handler();
		 	 }
		 	 _datatoduty(RecieveData);

    		 HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);
		 	 break;

    	 case I2C_DIRECTION_RECEIVE:
    	 	_TIM_Count[TIM2_Motor] = TIM_Count[TIM2_Motor];
			_TIM_Count[TIM3_Motor] = TIM_Count[TIM3_Motor];
    		 for(int i=0;i<Num_Of_Motor;i++){
    			 SendData[i*4+3] = _TIM_Count[i] & 0x000000FF;			//32bit -> 8bit(0XFF)
    			 SendData[i*4+2] = (_TIM_Count[i] & 0X0000FF00) >> 8;	//32bit -> 16bit(0XFF00) -> 8bit(0XFF)
    			 SendData[i*4+1] = (_TIM_Count[i] & 0X00FF0000) >> 16;	//32bit -> 24bit(0XFF0000) -> 8bit(0XFF)
    			 SendData[i*4] = (_TIM_Count[i] & 0XFF000000) >> 24;	//32bit -> 32bit(0XFF000000) -> 8bit(0XFF)
    		 }
    		 if (HAL_I2C_Slave_Seq_Transmit_IT(hi2c, SendData, (Num_Of_Motor*4), I2C_FIRST_AND_LAST_FRAME) != HAL_OK){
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

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {//NewErrorCountermeasures
	//printf("ERROR!!\r\n");
	if (hi2c->ErrorCode == HAL_I2C_ERROR_NONE) {
		return;
	}else{
		duty[TIM2_Motor] = 0;
		duty[TIM3_Motor] = 0;
		switch(hi2c->ErrorCode){
		case (HAL_I2C_ERROR_AF):
			printf("ACKFailError");
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_AF);// エラーフラグクリア
			break;

		case (HAL_I2C_ERROR_BERR) :// BusError
			printf("BusError");
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_BERR); // エラーフラグクリア
			break;

		case (HAL_I2C_ERROR_ARLO) :// AddressLostError
			printf("AddressLostError");
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_ARLO); // エラーフラグクリア
			break;

		case (HAL_I2C_ERROR_OVR) :// DataOverRunError
			printf("DataOverRunError");
			__HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_OVR); // エラーフラグクリア
			break;

		case (HAL_I2C_ERROR_TIMEOUT) :// TimeOutError
			printf("TimeOutError");
			break;

		default : // OtherError
			printf("OtherError");
			__HAL_I2C_CLEAR_FLAG(hi2c, hi2c->ErrorCode);
			//Error_Handler();
		}
	}
}

//UserInitFunction
void UserInit(){
	printf("System Init...\r\n");
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_2);

	HAL_TIM_Base_Start_IT(&htim6);//timer 1count=1μs
	HAL_TIM_Base_Start_IT(&htim7);//interrupt timer 20ms

	HAL_TIM_PWM_Start(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor]);//tim2Motor用PWM
	HAL_TIM_PWM_Start(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor]);//tim3Motor用PWM

	__HAL_TIM_SET_COMPARE(&TIM[TIM2_Motor], TIM_CHANNEL[TIM2_Motor], 0);//tim2Motor用
	__HAL_TIM_SET_COMPARE(&TIM[TIM3_Motor], TIM_CHANNEL[TIM3_Motor], 0);//tim3Motor用

	HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM2_Motor],GPIO_PIN_RESET);//tim2Motor用DIRECTION
	HAL_GPIO_WritePin(GPIOA,DIR_PIN[TIM3_Motor],GPIO_PIN_RESET);//tim3Motor用DIRECTION

	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);
	printf("System Init Complete\r\n");
	printf("I2C device Address : 0x%X\r\nI2C DataLength : %d\r\n",hi2c1.Init.OwnAddress1 >> 1,sizeof(RecieveData));
	if(mode == 1){
		printf("DriveMode : AngleDrive\r\n");
	}else if(mode == 2){
		printf("DriveMode : SpeedDrive\r\n");
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	setbuf(stdout, NULL);//uartのバッファをクリアする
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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  UserInit();
  while(HAL_I2C_EnableListen_IT(&hi2c1) != HAL_OK);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //int x = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  //duty[0] = sin(x*(M_PI/200));
	  //duty[1] = -sin(x*(M_PI/200));
	  //x++;

	  //printf("%d\t%d\r\n",htim2.Instance->CNT,TIM2->CNT);
	  printf("CountTim2:%d\tCountTim3:%d\tdutyTim2:%f\tdutyTim3:%f\t[0]%d\t[1]%d\r\n",TIM_Count[TIM2_Motor],TIM_Count[TIM3_Motor],duty[TIM2_Motor],duty[TIM3_Motor],RecieveData[0],RecieveData[1]);
	  //printf("%f[s]\r\n",get_time_s());
	  //printf("[Tick]:%d[ms]\t[Time]:%d\t[Diff]:%f[ms]\r\n",HAL_GetTick(),(uint32_t)get_time_ms(),((long double)HAL_GetTick()-get_time_ms()));

  	  //printf("%d\t%d\t%f\t%f\r\n",TIM_Count[TIM2_Motor],TIM_Count[TIM3_Motor],_duty[TIM2_Motor],_duty[TIM3_Motor]);
	  //printf("%d\r\n",TIM_Count[TIM2_Motor]);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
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

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x0000020B;
  hi2c1.Init.OwnAddress1 = 74;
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

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  /* USER CODE BEGIN TIM1_Init 2 */

  TIM[0] = htim1;
  TIM[1] = htim1;

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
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
  /* USER CODE BEGIN TIM2_Init 2 */
  TIM2->CNT = 2147483648;
  /* USER CODE END TIM2_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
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
  /* USER CODE BEGIN TIM3_Init 2 */
  TIM3->CNT = 32768;//8bitMax/2
  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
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
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 40-1;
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
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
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
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA3 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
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

	HAL_GPIO_WritePin(GPIOC,DIR_PIN[TIM2_Motor],GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC,DIR_PIN[TIM3_Motor],GPIO_PIN_RESET);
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
	StopAll();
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
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

