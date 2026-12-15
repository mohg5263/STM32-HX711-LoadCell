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
 * CubeMonitor: motor_command='e' starts all, "x" disables all.
 * Legacy ankle variables motor_position_rad, motor_target_rad remain available. */
#define MOTOR_COMMAND_PERIOD_MS 20U   /* 50 Hz per active motor */
#define MOTOR_START_GRACE_MS 700U
#define MOTOR_FEEDBACK_MAX_AGE_MS 400U
#define MOTOR_POSITION_STEP_RAD 0.05f /* ankle rotation per +/- key */
#define MOTOR_P_MIN (-12.5f)
#define MOTOR_P_MAX 12.5f
#define HIP_KNEE_MAX_DELTA_RAD 13.00f /* motor radians about first enabled positions; SET FOR YOUR HARDWARE */
#define ANKLE_MAX_DELTA_RAD 3.00f    /* from position captured on enable */

/* THREE-LINK MODEL AND LEVEL-FOOT MODE
 * Based on measured centers: hip->knee=0.36m, knee->ankle=0.29m,
 * ankle->end effector=0.15m. Ground plane horizontal in camera view;
 * +X is LEFT, +Y is UP. In the neutral reference pose, the 15 cm
 * ankle-to-EE offset points straight DOWN while the contact plate is LEVEL.
 * The foot plate MUST be physically level and the leg straight DOWN when e is sent.
 * Absolute encoders alone cannot determine that reference.
 * Gear conversion 65/12 for AK80-9 motors 5 & 6 comes from old robot code.
 * AK40-10 ID9 command conversion is currently assumed 1 raw MIT rad per
 * physical ankle rad: VERIFY with protractor before engaging XY control.
 */
#define LINK1_M                0.36f
#define LINK2_M                0.29f
#define FOOT_OFFSET_M          0.15f
#define MOTOR_TO_JOINT         (65.0f/12.0f)
#define HIP_JOINT_SIGN         (-1.0f)
#define KNEE_JOINT_SIGN        (+1.0f)
#define ANKLE_JOINT_SIGN       (-1.0f) /* ID9 + command observed negative rotation */
#define ANKLE_MOTOR_PER_JOINT  (1.0f)  /* MUST verify physical vs encoder angle */
#define FOOT_LEVEL_PHI_RAD     (0.0f) /* neutral ankle-to-EE link points DOWN */
#define CART_STEP_M            0.005f
#define CART_X_ABS_MAX_M       0.48f
#define CART_Y_MIN_M           (-0.81f) /* include -0.80 m neutral home */
#define CART_Y_MAX_M           (-0.20f)
#define HIP_MIN_RAD            (-1.22f)
#define HIP_MAX_RAD            (+1.22f)
#define KNEE_MIN_RAD           (-2.18f)
#define KNEE_MAX_RAD           (0.001f)
#define MOTOR_SLEW_RAD_STEP    (0.035f) /* motor radians per 20 ms target update */
/* STARTUP ASSUMPTION, NOT MEASURED HOMING:
 * hip = 0, knee = 0 are defined by BOTH LINKS pointing straight down.
 * The plate is assumed already HORIZONTAL at enable time.
 * The measured motor angles on first feedback are used only as offsets.
 * If the physical pose is different, DO NOT use Cartesian mode.
 */
volatile float reference_hip_deg=0.0f;
volatile float reference_knee_deg=0.0f;
volatile float foot_x_m=0.0f,foot_y_m=0.0f;
volatile float foot_target_x_m=0.0f,foot_target_y_m=0.0f;
volatile float foot_orientation_deg=0.0f; /* estimated absolute plate pitch from reference */
volatile uint8_t cartesian_ready=0U;
static float ref_motor_hip=0.0f,ref_motor_knee=0.0f,ref_motor_ankle=0.0f;
static float commanded_x=0.0f,commanded_y=0.0f;
static float goal_motor[3]={0.0f,0.0f,0.0f};
static uint32_t last_slew_ms=0U;
static uint8_t arrow_state=0U;

volatile uint8_t select_motor_id=9U; /* CubeMonitor writable */
volatile uint8_t motor_command=0U;  /* ASCII control mailbox */
volatile uint8_t motor_active=0U;   /* legacy ankle read-only */

typedef struct {
    uint8_t id, active, ready, stop_pending, lockout;
    uint32_t start_ms, last_command_ms, rx_at_enable;
    float start_pos, target, kp, kd;
} MotorCtrl_t;
static MotorCtrl_t ctrls[3]={
    { .id=5U,.kp=5.0f,.kd=0.5f },
    { .id=6U,.kp=5.0f,.kd=0.5f },
    { .id=9U,.kp=5.0f,.kd=0.5f }
};
/* CubeMonitor WRITABLE gains. MIT limits: Kp [0,500], Kd [0,5].
 * Invalid writes trigger the existing all-motor fault lockout.
 * Do not change gains abruptly while the leg is loaded. */
volatile float Kp_Hip=3.0f, Kd_Hip=0.5f;
volatile float Kp_Knee=3.0f, Kd_Knee=0.5f;
volatile float Kp_Ankle=3.0f, Kd_Ankle=0.5f;

/* CubeMonitor READ-ONLY telemetry. All motor angles below are RAW MIT
 * reported motor radians (NOT physical joint radians).
 * desired_* = final requested Cartesian goal; target_* = currently
 * transmitted slewed setpoint; encoder_* = measured motor feedback.
 * Model joint angles / XY require a valid assumed straight-down reference. */
volatile float target_hip_rad=0.0f, target_knee_rad=0.0f, target_ankle_rad=0.0f;
volatile float encoder_hip_rad=0.0f, encoder_knee_rad=0.0f, encoder_ankle_rad=0.0f;
volatile float desired_hip_rad=0.0f, desired_knee_rad=0.0f, desired_ankle_rad=0.0f;
volatile float ordered_x_m=0.0f, ordered_y_m=0.0f;
volatile float calculated_x_m=0.0f, calculated_y_m=0.0f;
volatile float joint_hip_deg=0.0f, joint_knee_deg=0.0f, joint_ankle_deg=0.0f;
volatile uint8_t measured_xy_valid=0U; /* 1 only with reference + fresh CAN */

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

/* e enables all, x disables all. WASD/arrows move the EE; foot level is automatic. */
static float PositionLimitDelta(uint8_t id) {
    return id==9U?ANKLE_MAX_DELTA_RAD:HIP_KNEE_MAX_DELTA_RAD;
}
static void InvalidateCartesian(void) { cartesian_ready=0U; measured_xy_valid=0U; }
static void Motor_RequestStop(MotorCtrl_t *c,uint8_t fault) {
    c->active=0U;c->ready=0U;c->stop_pending=1U;
    if(fault)c->lockout=1U;
    InvalidateCartesian();
}
static void Motor_StopAll(uint8_t fault) {
    for(uint8_t i=0;i<3;i++)Motor_RequestStop(&ctrls[i],fault);
    InvalidateCartesian();
}
static uint8_t LegFeedbackFresh(uint32_t now) {
    for(uint8_t i=0;i<3;i++) {
        if(!ctrls[i].active||!ctrls[i].ready||ctrls[i].stop_pending||
           !cube_feedback[i].valid||
           (uint32_t)(now-cube_feedback[i].last_rx_ms)>MOTOR_FEEDBACK_MAX_AGE_MS)
            return 0U;
    }
    return 1U;
}
static float deg2rad(float deg){return deg*0.01745329251994329577f;}
/* Standard 2-link FK, returning location of ankle pivot (motor 9). */
static void LegFK(float qhip,float qknee,float *x,float *y){
    *x=LINK1_M*sinf(qhip)+LINK2_M*sinf(qhip+qknee);
    *y=-LINK1_M*cosf(qhip)-LINK2_M*cosf(qhip+qknee);
}
/* Inverse kinematics: OPPOSITE elbow branch relative to prior firmware.
 * Negative knee bend is the selected physical configuration. */
static uint8_t LegIK(float x,float y,float *qhip,float *qknee){
    float r2=x*x+y*y;
    float c=(r2-LINK1_M*LINK1_M-LINK2_M*LINK2_M)/(2.0f*LINK1_M*LINK2_M);
    if(!isfinite(c)||c < -1.0f||c > 1.0f)return 0U;
    float knee=-acosf(fminf(1.0f,fmaxf(-1.0f,c)));
    float hip=atan2f(x,-y)-atan2f(LINK2_M*sinf(knee),LINK1_M+LINK2_M*cosf(knee));
    if(!isfinite(hip)||!isfinite(knee)||hip<HIP_MIN_RAD||hip>HIP_MAX_RAD||
       knee<KNEE_MIN_RAD||knee>KNEE_MAX_RAD)return 0U;
    *qhip=hip;*qknee=knee;return 1U;
}
static uint8_t CartInWorkspace(float x,float y){
    return isfinite(x)&&isfinite(y)&&fabsf(x)<=CART_X_ABS_MAX_M&&
           y>=CART_Y_MIN_M&&y<=CART_Y_MAX_M;
}
/* Physical q, joint angles referenced to measured pose. */
static float MotorFromJoint(uint8_t id,float joint){
    if(id==5U)return ref_motor_hip+MOTOR_TO_JOINT*HIP_JOINT_SIGN*
        (joint-deg2rad(reference_hip_deg));
    return ref_motor_knee+MOTOR_TO_JOINT*KNEE_JOINT_SIGN*
        (joint-deg2rad(reference_knee_deg));
}
static float JointFromMotor(uint8_t id,float motor){
    if(id==5U)return deg2rad(reference_hip_deg)+HIP_JOINT_SIGN*
        (motor-ref_motor_hip)/MOTOR_TO_JOINT;
    return deg2rad(reference_knee_deg)+KNEE_JOINT_SIGN*
        (motor-ref_motor_knee)/MOTOR_TO_JOINT;
}
/* Reference assumes that foot plate was manually leveled before e.
 * theta9 is a RELATIVE ankle joint angle. Its absolute reference is
 * theta9ref=phi_des - hipref - kneeref, never simply motor9 position.
 */
static float AnkleJointFromMotor(float motor){
    float qhr=deg2rad(reference_hip_deg);
    float qkr=deg2rad(reference_knee_deg);
    return FOOT_LEVEL_PHI_RAD-qhr-qkr+
        ANKLE_JOINT_SIGN*(motor-ref_motor_ankle)/ANKLE_MOTOR_PER_JOINT;
}
static float AnkleMotorFromJoint(float ankle_q){
    float qhr=deg2rad(reference_hip_deg);
    float qkr=deg2rad(reference_knee_deg);
    float q9ref=FOOT_LEVEL_PHI_RAD-qhr-qkr;
    return ref_motor_ankle+ANKLE_JOINT_SIGN*ANKLE_MOTOR_PER_JOINT*(ankle_q-q9ref);
}
static void FootFK(float qh,float qk,float q9,float *x,float *y,float *phi){
    float ax,ay;
    LegFK(qh,qk,&ax,&ay);
    *phi=qh+qk+q9;
    *x=ax+FOOT_OFFSET_M*sinf(*phi);
    *y=ay-FOOT_OFFSET_M*cosf(*phi);
}
/* Automatic reference after all three motors report a fresh position.
 * This DOES NOT move the robot or verify that it really is vertical/level.
 * Treat motor encoders at startup as zero physical hip/knee displacement.
 */
static void TryAutomaticReference(void){
    uint32_t now=HAL_GetTick();
    if(cartesian_ready || !LegFeedbackFresh(now)) return;
    for(uint8_t i=0;i<3;i++){
        if(fabsf(ctrls[i].target-cube_feedback[i].position_rad)>0.10f) return;
    }
    ref_motor_hip=cube_feedback[0].position_rad;
    ref_motor_knee=cube_feedback[1].position_rad;
    ref_motor_ankle=cube_feedback[2].position_rad;
    reference_hip_deg=0.0f;reference_knee_deg=0.0f;
    commanded_x=0.0f;
    commanded_y=-(LINK1_M+LINK2_M+FOOT_OFFSET_M);
    foot_target_x_m=commanded_x;foot_target_y_m=commanded_y;
    ordered_x_m=commanded_x;ordered_y_m=commanded_y;
    foot_x_m=commanded_x;foot_y_m=commanded_y;
    foot_orientation_deg=0.0f;
    for(uint8_t i=0;i<3;i++)goal_motor[i]=ctrls[i].target;
    last_slew_ms=now;
    cartesian_ready=1U;
    Serial_Print("Auto-reference: assumed neutral/level foot, X=0.00 m Y=-0.80 m. Move W first.\r\n");
}

/* Apply a common target interpolation factor to all three motors.
 * Avoid sudden large IK commands near the straight-leg singularity.
 * Note: motor tracking delays can still cause temporary plate tilt. */
static void SlewMotorTargets(uint32_t now){
    if(!cartesian_ready || !LegFeedbackFresh(now)) return;
    if((uint32_t)(now-last_slew_ms)<MOTOR_COMMAND_PERIOD_MS)return;
    last_slew_ms=now;
    float largest=0.0f;
    for(uint8_t i=0;i<3;i++){
        float d=fabsf(goal_motor[i]-ctrls[i].target);
        if(d>largest)largest=d;
    }
    if(largest<0.00001f)return;
    float alpha=(largest<=MOTOR_SLEW_RAD_STEP)?1.0f:(MOTOR_SLEW_RAD_STEP/largest);
    for(uint8_t i=0;i<3;i++){
        ctrls[i].target += alpha*(goal_motor[i]-ctrls[i].target);
    }
    motor_target_rad=ctrls[2].target;
}

static void CartesianStep(uint8_t ch){
    uint32_t now=HAL_GetTick();
    if(!cartesian_ready||!LegFeedbackFresh(now)){
        Serial_Print("Not ready: press e and wait for all three motor feedback channels.\r\n");return;
    }
    float x=commanded_x,y=commanded_y;
    if(ch=='a')x+=CART_STEP_M;
    else if(ch=='d')x-=CART_STEP_M;
    else if(ch=='w')y+=CART_STEP_M;
    else if(ch=='s')y-=CART_STEP_M;
    else return;
    float qh,qk;
    /* Neutral vertical foot offset: x_ankle=x_EE, y_ankle=y_EE+L3.
     * Motor 9 compensates hip/knee to preserve the neutral foot orientation. */
    if(!CartInWorkspace(x,y)||!LegIK(x,y+FOOT_OFFSET_M,&qh,&qk)){
        Serial_Print("Rejected: unreachable EE target, workspace or joint limit.\r\n");return;
    }
    float q9=FOOT_LEVEL_PHI_RAD-qh-qk;
    float target[3]={MotorFromJoint(5U,qh),MotorFromJoint(6U,qk),AnkleMotorFromJoint(q9)};
    for(uint8_t i=0;i<3;i++){
        if(!isfinite(target[i])||target[i]<MOTOR_P_MIN||target[i]>MOTOR_P_MAX||
           fabsf(target[i]-ctrls[i].start_pos)>PositionLimitDelta(ctrls[i].id)){
            Serial_Print("Rejected: joint/foot motor travel limit or excessive step.\r\n");return;
        }
    }
    /* Set the coordinated goal; targets slew gradually in the main loop. */
    for(uint8_t i=0;i<3;i++)goal_motor[i]=target[i];
    commanded_x=x;commanded_y=y;
    foot_target_x_m=x;foot_target_y_m=y;
    ordered_x_m=x;ordered_y_m=y;
    snprintf(uart_buffer,sizeof(uart_buffer),
      "LEVEL EE target: X=%+.3f Y=%+.3f m | motor [5,6,9]=[%.3f %.3f %.3f] rad\r\n",
      (double)x,(double)y,(double)target[0],(double)target[1],(double)target[2]);
    Serial_Print(uart_buffer);
}
static void Process_MotorCommand(uint8_t ch) {
    if(ch=='x'||ch=='X'){
        Motor_StopAll(0U);Serial_Print("Disable requested for ALL motors.\r\n");return;
    }
    if(ch=='e'){
        for(uint8_t i=0;i<3;i++){
            if(ctrls[i].active||ctrls[i].stop_pending||ctrls[i].lockout){
                Serial_Print("All-motor enable rejected: active/stopping/fault. Press x; reset after a fault.\r\n");return;
            }
        }
        if(HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)<3U){
            Serial_Print("CAN TX mailboxes busy; retry e.\r\n");return;
        }
        uint32_t now=HAL_GetTick();
        for(uint8_t i=0;i<3;i++){
            MotorCtrl_t *c=&ctrls[i];CubeMarsFeedback_t *f=&cube_feedback[i];
            c->rx_at_enable=f->rx_count;
            if(!CubeMars_EnableId(&hcan1,c->id)){
                Motor_StopAll(1U);
                Serial_Print("FAULT: enable transmission failed; disable all requested.\r\n");return;
            }
            c->active=1U;c->ready=0U;c->start_ms=now;c->last_command_ms=now;
        }
        InvalidateCartesian();
        Serial_Print("All 3 enable queued. Acquiring fresh feedback and automatic straight-down reference.\r\n");
        return;
    }
    if(ch=='w'||ch=='a'||ch=='s'||ch=='d'){
        CartesianStep(ch);return;
    }
    /* There is intentionally no h/p manual calibration or individual selection. */
}
/* Decode ANSI arrow-key triplets ESC [ A/B/C/D. Partial sequences are safe. */
static void Process_TerminalByte(uint8_t ch){
    if(arrow_state==1U){
        arrow_state=0U;
        if(ch=='['||ch=='O'){arrow_state=2U;return;}
        if(ch==27U){arrow_state=1U;return;}
        Process_MotorCommand(ch);return;
    }
    if(arrow_state==2U){
        arrow_state=0U;
        if(ch=='A')CartesianStep('w');
        else if(ch=='B')CartesianStep('s');
        else if(ch=='C')CartesianStep('d');
        else if(ch=='D')CartesianStep('a');
        return;
    }
    if(ch==27U){arrow_state=1U;return;}
    Process_MotorCommand(ch);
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
  Serial_Print("No power-on motor enabling; e enables all, no MIT zero command sent.\r\n");
  Serial_Print("UART: e enable ALL, x disable ALL. WASD/arrows move EE 5 mm per key.\r\n");
  Serial_Print("Automatic reference ASSUMES straight-down hip/knee and already LEVEL plate at e.\r\n");
  Serial_Print("Knee IK branch reversed. FIRST press W to bend before lateral moves.\r\n");
  Serial_Print("No h/p commands. Do not enable unless the mechanical pose matches this assumption.\r\n");
  Serial_Print("CubeMonitor gains: Kp_Hip/Kd_Hip, Kp_Knee/Kd_Knee, Kp_Ankle/Kd_Ankle.\r\n");
  Serial_Print("CubeMonitor telemetry: target/encoder/desired joint motor radians; ordered/calculated XY meters.\r\n");
  Serial_Print("Foot level is modeled only, no inclinometer. Physical E-stop required.\r\n");
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
uint32_t last_print_ms = HAL_GetTick();
uint8_t last_report_state = 255U; /* 0=disabled, 1=initializing, 2=running */
  while (1)
  {
       uint32_t now = HAL_GetTick();

       /* CubeMonitor command mailbox; one action at a time. */
       uint8_t pending=motor_command;
       if(pending){motor_command=0U;Process_TerminalByte(pending);}

       /* If CAN goes bus-off, stop every enabled motor. */
       if((hcan1.Instance->ESR & CAN_ESR_BOFF)!=0U){
           uint8_t any=0U;
           for(uint8_t i=0;i<3;i++) if(ctrls[i].active)any=1U;
           if(any){Motor_StopAll(1U);Serial_Print("FAULT: CAN bus-off; all motor disable requested.\r\n");}
       }

       TryAutomaticReference();
       SlewMotorTargets(now);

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
           /* Read writable gain globals EVERY cycle, so CubeMonitor edits
            * take effect at the next scheduled 50 Hz CAN command. */
           if(i==0U){c->kp=Kp_Hip;c->kd=Kd_Hip;}
           else if(i==1U){c->kp=Kp_Knee;c->kd=Kd_Knee;}
           else {c->kp=Kp_Ankle;c->kd=Kd_Ankle;}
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

       /* Fresh feedback for the three enable frames can arrive during loop. */
       TryAutomaticReference();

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

       /* Export live read-only CubeMonitor telemetry on EVERY foreground
        * iteration (not only when UART prints). Units noted above. */
       encoder_hip_rad=cube_feedback[0].position_rad;
       encoder_knee_rad=cube_feedback[1].position_rad;
       encoder_ankle_rad=cube_feedback[2].position_rad;
       target_hip_rad=ctrls[0].target;
       target_knee_rad=ctrls[1].target;
       target_ankle_rad=ctrls[2].target;
       desired_hip_rad=goal_motor[0];
       desired_knee_rad=goal_motor[1];
       desired_ankle_rad=goal_motor[2];
       ordered_x_m=foot_target_x_m;ordered_y_m=foot_target_y_m;
       measured_xy_valid=0U;
       if(cartesian_ready && LegFeedbackFresh(now)){
           float qh=JointFromMotor(5U,encoder_hip_rad);
           float qk=JointFromMotor(6U,encoder_knee_rad);
           float q9=AnkleJointFromMotor(encoder_ankle_rad);
           float px,py,phi;
           FootFK(qh,qk,q9,&px,&py,&phi);
           if(isfinite(px) && isfinite(py) && isfinite(phi)){
               calculated_x_m=px;calculated_y_m=py;
               foot_x_m=px;foot_y_m=py;
               joint_hip_deg=qh*57.2957795f;
               joint_knee_deg=qk*57.2957795f;
               joint_ankle_deg=q9*57.2957795f;
               foot_orientation_deg=(phi-FOOT_LEVEL_PHI_RAD)*57.2957795f;
               measured_xy_valid=1U;
           }
       }

       /* Compact serial display. Keep detailed motor telemetry in CubeMonitor.
        * Print disabled/initializing states only when they change; print live
        * measured/ordered XY and forces every 500 ms during normal operation. */
       if((uint32_t)(now-last_print_ms)>=500U) {
           last_print_ms=now;
           uint8_t any_active = (ctrls[0].active || ctrls[1].active || ctrls[2].active);
           uint8_t status = !any_active ? 0U : (measured_xy_valid ? 2U : 1U);
           if(status==0U) {
               if(last_report_state!=status)
                   Serial_Print("DISABLED | Press e to enable all motors.\r\n");
           } else if(status==1U) {
               if(last_report_state!=status)
                   Serial_Print("INITIALIZING | Waiting for fresh feedback and XY reference.\r\n");
           } else {
               /* Do not label stale load-cell readings as current forces. */
               uint8_t axial_fresh = axial_valid &&
                   ((uint32_t)(now-axial_timestamp_ms)<=250U);
               uint8_t horizontal_fresh = horizontal_valid &&
                   ((uint32_t)(now-horizontal_timestamp_ms)<=250U);
               snprintf(uart_buffer,sizeof(uart_buffer),
                   "RUN | X cmd/enc %+5.1f/%+5.1f cm | Y cmd/enc %+5.1f/%+5.1f cm | Fz %+6.2f lb [%s] | Fx %+6.2f lb [%s]\r\n",
                   (double)(ordered_x_m*100.0f),(double)(calculated_x_m*100.0f),
                   (double)(ordered_y_m*100.0f),(double)(calculated_y_m*100.0f),
                   (double)weight1_lb,axial_fresh?"OK":"STALE",
                   (double)weight2_lb,horizontal_fresh?"OK":"STALE");
               Serial_Print(uart_buffer);
           }
           last_report_state=status;
       }
       uint8_t ch;
       if(HAL_UART_Receive(&huart2,&ch,1U,1U)==HAL_OK)Process_TerminalByte(ch);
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
