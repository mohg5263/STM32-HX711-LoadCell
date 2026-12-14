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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "hx711.h"
#include "cubemars.h"
#include <stdio.h>
#include <string.h>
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
CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* Hardcoded calibration: the existing HX711 driver is unchanged. */
HX711_t loadcell1 = {
    .dout_port=GPIOA, .dout_pin=GPIO_PIN_0,
    .sck_port=GPIOA,  .sck_pin=GPIO_PIN_1,
    .offset=13229, .scale=25848.474609f
};
HX711_t loadcell2 = {
    .dout_port=GPIOB, .dout_pin=GPIO_PIN_0,
    .sck_port=GPIOB,  .sck_pin=GPIO_PIN_1,
    .offset=585800, .scale=97598.601562f
};

/* CubeMonitor: live axial and horizontal force in lb (read-only). */
volatile float weight1_lb = 0.0f;
volatile float weight2_lb = 0.0f;
volatile uint32_t axial_timestamp_ms = 0U;
volatile uint32_t horizontal_timestamp_ms = 0U;
volatile uint8_t axial_valid = 0U;
volatile uint8_t horizontal_valid = 0U;
volatile uint32_t control_cycle_count = 0U;

/* Three independent joints on the same CAN bus.
 * CubeMonitor: select_motor_id=5,6,9; motor_command='e','d','+','-','x'.
 * Legacy ankle variables motor_position_rad, motor_target_rad remain available. */
#define MOTOR_COMMAND_PERIOD_MS 20U   /* 50 Hz per active motor */
#define MOTOR_START_GRACE_MS 700U
#define MOTOR_FEEDBACK_MAX_AGE_MS 400U
#define MOTOR_POSITION_STEP_RAD 0.05f
#define MOTOR_P_MIN (-12.5f)
#define MOTOR_P_MAX 12.5f
#define HIP_KNEE_MAX_DELTA_RAD 2.0f /* conservative FIRST-TEST travel bound */
#define ANKLE_MAX_DELTA_RAD 2.0f    /* from position captured on enable */

volatile uint8_t select_motor_id=9U; /* CubeMonitor writable */
volatile uint8_t motor_command=0U;  /* ASCII control mailbox */
volatile uint8_t motor_active=0U;   /* legacy ankle read-only */

typedef struct {
    uint8_t id, active, ready, stop_pending, lockout;
    uint32_t start_ms, last_command_ms, rx_at_enable;
    float start_pos, target, kp, kd;
} MotorCtrl_t;
static MotorCtrl_t ctrls[3]={
    { .id=5U,.kp=1.0f,.kd=0.2f },
    { .id=6U,.kp=1.0f,.kd=0.2f },
    { .id=9U,.kp=1.0f,.kd=0.2f }
};
/* Convenience read-only CubeMonitor values, raw motor radians. */
volatile float hip_position_rad=0.0f, knee_position_rad=0.0f;
volatile float hip_target_rad=0.0f, knee_target_rad=0.0f;
volatile uint8_t hip_active=0U,knee_active=0U;
static char uart_buffer[260];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Serial_Print(const char *text)
{
    /* UART is only used in the foreground, never inside either ISR. */
    HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

/* Only the selected motor gets an e/d/step command. 'x' stops all. */
static float PositionLimitDelta(uint8_t id) {
    return id==9U?ANKLE_MAX_DELTA_RAD:HIP_KNEE_MAX_DELTA_RAD;
}
static void Motor_RequestStop(MotorCtrl_t *c,uint8_t fault) {
    c->active=0U;c->ready=0U;c->stop_pending=1U;
    if(fault)c->lockout=1U;
}
static void Motor_StopAll(uint8_t fault) {
    for(uint8_t i=0;i<3;i++)Motor_RequestStop(&ctrls[i],fault);
}
static void Process_MotorCommand(uint8_t ch) {
    if(ch=='x'||ch=='X') {
        Motor_StopAll(0U);Serial_Print("Disable requested for ALL motors.\r\n");return;
    }
    if(ch=='5'||ch=='6'||ch=='9') {
        select_motor_id=(uint8_t)(ch-'0');
        snprintf(uart_buffer,sizeof(uart_buffer),"Selected motor ID %u\r\n",(unsigned)select_motor_id);
        Serial_Print(uart_buffer);return;
    }
    int8_t idx=CubeMars_Index(select_motor_id);
    if(idx<0){Serial_Print("Select a motor first: 5,6,9.\r\n");return;}
    MotorCtrl_t *c=&ctrls[idx];CubeMarsFeedback_t *f=&cube_feedback[idx];
    uint32_t now=HAL_GetTick();
    if(ch=='e') {
        if(c->active||c->stop_pending||c->lockout) {
            Serial_Print("Cannot enable: active/stopping/fault lockout. Reset after a fault.\r\n");return;
        }
        c->rx_at_enable=f->rx_count;
        if(!CubeMars_EnableId(&hcan1,c->id)){
            Serial_Print("Enable frame could not be queued.\r\n");return;
        }
        c->active=1U;c->ready=0U;c->start_ms=now;c->last_command_ms=now;
        Serial_Print("Enable queued; waiting for fresh feedback before position hold.\r\n");
    } else if(ch=='d') {
        Motor_RequestStop(c,0U);Serial_Print("Selected motor disable requested.\r\n");
    } else if(ch=='+'||ch=='-') {
        if(!c->active||!c->ready||c->stop_pending||!f->valid||
           (uint32_t)(now-f->last_rx_ms)>MOTOR_FEEDBACK_MAX_AGE_MS){
            Serial_Print("Motor not ready/fresh; command rejected.\r\n");return;
        }
        float next=c->target+((ch=='+')?MOTOR_POSITION_STEP_RAD:-MOTOR_POSITION_STEP_RAD);
        if(!isfinite(next)||next<MOTOR_P_MIN||next>MOTOR_P_MAX||
           fabsf(next-c->start_pos)>PositionLimitDelta(c->id)) {
            Serial_Print("Target rejected: initial travel limit or MIT range.\r\n");return;
        }
        c->target=next;
        if(c->id==9U)motor_target_rad=next;
        snprintf(uart_buffer,sizeof(uart_buffer),"ID %u target %.3f motor rad\r\n",
                 (unsigned)c->id,(double)next);Serial_Print(uart_buffer);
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
if (HAL_TIM_Base_Start(&htim2) != HAL_OK) Error_Handler();

  /* Receive all standard CAN frames, decode only MIT feedback for motor 9. */
  CAN_FilterTypeDef can_filter = {0};
  can_filter.FilterBank = 0;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  can_filter.FilterActivation = CAN_FILTER_ENABLE;
  can_filter.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &can_filter) != HAL_OK) Error_Handler();
  if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
      Error_Handler();
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) Error_Handler();

  Serial_Print("\r\nDual HX711 + 3 CubeMars motors: HIP 5, KNEE 6, ANKLE 9\r\n");
  Serial_Print("No motor auto-enabled; no MIT zero command sent.\r\n");
  Serial_Print("UART: select 5/6/9, e enable, d disable, +/- 0.05 motor rad, x disable ALL.\r\n");
  Serial_Print("Limits from initial enable: hip/knee 0.30 rad, ankle 0.50 rad.\r\n");
  Serial_Print("These are motor encoder radians, not verified joint angles. Physical E-stop required.\r\n");
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
uint32_t last_print_ms = HAL_GetTick();
  while (1)
  {
       uint32_t now = HAL_GetTick();

       /* CubeMonitor command mailbox; one action at a time. */
       uint8_t pending=motor_command;
       if(pending){motor_command=0U;Process_MotorCommand(pending);}

       /* If CAN goes bus-off, stop every enabled motor. */
       if((hcan1.Instance->ESR & CAN_ESR_BOFF)!=0U){
           uint8_t any=0U;
           for(uint8_t i=0;i<3;i++) if(ctrls[i].active)any=1U;
           if(any){Motor_StopAll(1U);Serial_Print("FAULT: CAN bus-off; all motor disable requested.\r\n");}
       }

       /* Handle all three motors independently. Stagger CAN commands using one
        * transmit attempt per foreground pass; each at most 50 Hz. */
       for(uint8_t i=0;i<3;i++) {
           MotorCtrl_t *c=&ctrls[i];CubeMarsFeedback_t *f=&cube_feedback[i];
           if(!c->active)continue;
           if(!c->ready && f->rx_count!=c->rx_at_enable && f->valid &&
              (uint32_t)(now-f->last_rx_ms)<=MOTOR_FEEDBACK_MAX_AGE_MS) {
               c->target=f->position_rad;c->start_pos=f->position_rad;c->ready=1U;
               if(c->id==9U)motor_target_rad=c->target;
               snprintf(uart_buffer,sizeof(uart_buffer),"ID %u fresh position acquired; holding %.3f rad.\r\n",
                        (unsigned)c->id,(double)c->target);Serial_Print(uart_buffer);
           }
           if((uint32_t)(now-c->start_ms)>=MOTOR_START_GRACE_MS &&
              (!c->ready || (uint32_t)(now-f->last_rx_ms)>MOTOR_FEEDBACK_MAX_AGE_MS)) {
               Motor_StopAll(1U);
               snprintf(uart_buffer,sizeof(uart_buffer),"FAULT: stale/no feedback ID %u; stopping ALL.\r\n",(unsigned)c->id);
               Serial_Print(uart_buffer);break;
           }
           /* Keep legacy ankle gains writable in CubeMonitor. */
           if(c->id==9U){c->kp=motor_kp;c->kd=motor_kd;}
           if(c->ready && (!isfinite(c->target)||!isfinite(c->kp)||!isfinite(c->kd)||
               c->target<MOTOR_P_MIN||c->target>MOTOR_P_MAX||
               c->kp<0.0f||c->kp>500.0f||c->kd<0.0f||c->kd>5.0f||
               fabsf(c->target-c->start_pos)>PositionLimitDelta(c->id))) {
               Motor_StopAll(1U);Serial_Print("FAULT: target or gain limit; stopping ALL.\r\n");break;
           }
           if((uint32_t)(now-c->last_command_ms)>=MOTOR_COMMAND_PERIOD_MS &&
              HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)>0U){
               uint8_t ok=c->ready?
                   CubeMars_SendPositionId(&hcan1,c->id,c->target,c->kp,c->kd):
                   CubeMars_SendPassiveId(&hcan1,c->id);
               if(!ok){Motor_StopAll(1U);Serial_Print("FAULT: CAN TX error; stopping ALL.\r\n");break;}
               c->last_command_ms=now;
           }
       }

       /* Prioritize queued disable frames. They may have to be retried. */
       for(uint8_t i=0;i<3;i++) {
           if(ctrls[i].stop_pending && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)>0U){
               if(CubeMars_DisableId(&hcan1,ctrls[i].id))ctrls[i].stop_pending=0U;
           }
       }
       motor_active=ctrls[2].active;
       hip_active=ctrls[0].active;knee_active=ctrls[1].active;
       hip_position_rad=cube_feedback[0].position_rad;
       knee_position_rad=cube_feedback[1].position_rad;
       hip_target_rad=ctrls[0].target;knee_target_rad=ctrls[1].target;

       if((uint32_t)(now-last_print_ms)>=500U) {
           last_print_ms=now;
           const char *a=!axial_valid?"NO DATA":((uint32_t)(now-axial_timestamp_ms)>250U?"STALE":"OK");
           const char *h=!horizontal_valid?"NO DATA":((uint32_t)(now-horizontal_timestamp_ms)>250U?"STALE":"OK");
           snprintf(uart_buffer,sizeof(uart_buffer),
               "Ax %.2f [%s] Hz %.2f [%s] | ID5 %.3f %c | ID6 %.3f %c | ID9 %.3f %c\r\n",
               (double)weight1_lb,a,(double)weight2_lb,h,
               (double)cube_feedback[0].position_rad,ctrls[0].active?'E':'-',
               (double)cube_feedback[1].position_rad,ctrls[1].active?'E':'-',
               (double)cube_feedback[2].position_rad,ctrls[2].active?'E':'-');
           Serial_Print(uart_buffer);
           snprintf(uart_buffer,sizeof(uart_buffer),
               "RX count [5,6,9]=[%lu,%lu,%lu] | selected=%u | target [5,6,9]=[%.3f,%.3f,%.3f]\r\n",
               (unsigned long)cube_feedback[0].rx_count,
               (unsigned long)cube_feedback[1].rx_count,
               (unsigned long)cube_feedback[2].rx_count,
               (unsigned)select_motor_id,(double)ctrls[0].target,
               (double)ctrls[1].target,(double)ctrls[2].target);
           Serial_Print(uart_buffer);
       }
       uint8_t ch;
       if(HAL_UART_Receive(&huart2,&ch,1U,1U)==HAL_OK)Process_MotorCommand(ch);
  /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 5;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 79;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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

  /* USER CODE END TIM2_Init 2 */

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
  htim6.Init.Prescaler = 79;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 2999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  huart2.Init.BaudRate = 115200;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* TIM6: check each HX711 when ready. Existing HX711 driver unchanged. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM6) return;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);  /* D13 scope reference, 6ms waveform */
    control_cycle_count++;
    float reading;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET &&
        HX711_GetWeight(&loadcell1, &reading))
    {
        weight1_lb = reading;
        axial_timestamp_ms = HAL_GetTick();
        axial_valid = 1U;
    }
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET &&
        HX711_GetWeight(&loadcell2, &reading))
    {
        weight2_lb = reading;
        horizontal_timestamp_ms = HAL_GetTick();
        horizontal_valid = 1U;
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1) return;
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
            break;
        CubeMars_ProcessRx(&header, data);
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
