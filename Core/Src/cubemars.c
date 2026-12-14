#include "cubemars.h"
#include <math.h>
#include <stddef.h>

/* AK80-9 values copied from the user's previous quadruped main(1).c.
 * AK40-10 values preserved from the working ankle driver. Verify against
 * the exact motor firmware/manual before interpreting torque as calibrated. */
typedef struct { uint8_t id; float v_min,v_max,t_min,t_max; } MotorSpec;
static const MotorSpec specs[CUBEMARS_COUNT] = {
    {5U,-50.0f,50.0f,-18.0f,18.0f},
    {6U,-50.0f,50.0f,-18.0f,18.0f},
    {9U,-45.5f,45.5f,-5.0f,5.0f}
};
#define P_MIN (-12.5f)
#define P_MAX (12.5f)

CubeMarsFeedback_t cube_feedback[CUBEMARS_COUNT] = {0};
volatile float motor_position_rad=0.0f, motor_target_rad=0.0f;
volatile float motor_kp=1.0f, motor_kd=0.2f;
volatile uint8_t motor_position_valid=0U;
volatile uint32_t motor_last_rx_ms=0U, motor_rx_count=0U;

int8_t CubeMars_Index(uint8_t id) {
    for (uint8_t i=0U;i<CUBEMARS_COUNT;i++) if (specs[i].id==id) return (int8_t)i;
    return -1;
}
static uint16_t encode(float x,float lo,float hi,uint32_t maxv) {
    if (x < lo) x = lo;
    if (x > hi) x = hi;
    uint32_t n=(uint32_t)(((x-lo)*(float)maxv)/(hi-lo)+0.5f);
    return (uint16_t)(n>maxv?maxv:n);
}
static float decode(uint16_t x,float lo,float hi,uint32_t maxv) {
    return lo+(float)x*(hi-lo)/(float)maxv;
}
static uint8_t send_frame(CAN_HandleTypeDef *hcan,uint8_t id,const uint8_t data[8]) {
    if(hcan==NULL||CubeMars_Index(id)<0||HAL_CAN_GetTxMailboxesFreeLevel(hcan)==0U)return 0U;
    CAN_TxHeaderTypeDef h={0};uint32_t mb;
    h.StdId=id;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8U;h.TransmitGlobalTime=DISABLE;
    return (HAL_CAN_AddTxMessage(hcan,&h,(uint8_t *)data,&mb)==HAL_OK);
}
static uint8_t special(CAN_HandleTypeDef *hcan,uint8_t id,uint8_t last) {
    uint8_t d[8]={255U,255U,255U,255U,255U,255U,255U,last};
    return send_frame(hcan,id,d);
}
uint8_t CubeMars_EnableId(CAN_HandleTypeDef *hcan,uint8_t id){return special(hcan,id,0xFCU);}
uint8_t CubeMars_DisableId(CAN_HandleTypeDef *hcan,uint8_t id){return special(hcan,id,0xFDU);}
static uint8_t send_mit(CAN_HandleTypeDef *hcan,uint8_t id,float p,float kp,float kd){
    int8_t idx=CubeMars_Index(id);if(idx<0)return 0U;
    const MotorSpec *s=&specs[idx];
    uint16_t pi=encode(p,P_MIN,P_MAX,65535U);
    uint16_t vi=encode(0.0f,s->v_min,s->v_max,4095U);
    uint16_t ki=encode(kp,0.0f,500.0f,4095U);
    uint16_t di=encode(kd,0.0f,5.0f,4095U);
    uint16_t ti=encode(0.0f,s->t_min,s->t_max,4095U);
    uint8_t d[8]={(uint8_t)(pi>>8),(uint8_t)pi,(uint8_t)(vi>>4),
        (uint8_t)(((vi&15U)<<4)|(ki>>8)),(uint8_t)ki,
        (uint8_t)(di>>4),(uint8_t)(((di&15U)<<4)|(ti>>8)),(uint8_t)ti};
    return send_frame(hcan,id,d);
}
uint8_t CubeMars_SendPassiveId(CAN_HandleTypeDef *hcan,uint8_t id){return send_mit(hcan,id,0.0f,0.0f,0.0f);}
uint8_t CubeMars_SendPositionId(CAN_HandleTypeDef *hcan,uint8_t id,float p,float kp,float kd){
    if(CubeMars_Index(id)<0||!isfinite(p)||p<P_MIN||p>P_MAX||
       !isfinite(kp)||kp<0.0f||kp>500.0f||!isfinite(kd)||kd<0.0f||kd>5.0f)return 0U;
    return send_mit(hcan,id,p,kp,kd);
}
/* Feedback layout from the prior quadruped code: [ID,p_hi,p_lo,v_hi,v_lo+torque_hi,torque_lo,temp,...].
 * Require both arbitration StdId and data[0] to match a configured motor. */
void CubeMars_ProcessRx(const CAN_RxHeaderTypeDef *h,const uint8_t d[8]) {
    if(h==NULL||d==NULL||h->IDE!=CAN_ID_STD||h->RTR!=CAN_RTR_DATA||h->DLC!=8U)return;
    int8_t idx=CubeMars_Index(d[0]);
    if(idx<0||h->StdId!=(uint32_t)d[0])return;
    const MotorSpec *s=&specs[idx];
    uint16_t pi=((uint16_t)d[1]<<8)|d[2];
    uint16_t vi=((uint16_t)d[3]<<4)|(d[4]>>4);
    uint16_t ti=((uint16_t)(d[4]&15U)<<8)|d[5];
    cube_feedback[idx].position_rad=decode(pi,P_MIN,P_MAX,65535U);
    cube_feedback[idx].velocity_rad_s=decode(vi,s->v_min,s->v_max,4095U);
    cube_feedback[idx].torque_nm=decode(ti,s->t_min,s->t_max,4095U);
    cube_feedback[idx].temperature_raw=(float)d[6];
    cube_feedback[idx].last_rx_ms=HAL_GetTick();
    cube_feedback[idx].rx_count++;
    cube_feedback[idx].valid=1U;
    if(d[0]==CUBEMARS_ANKLE_ID){
        motor_position_rad=cube_feedback[idx].position_rad;
        motor_last_rx_ms=cube_feedback[idx].last_rx_ms;
        motor_rx_count=cube_feedback[idx].rx_count;
        motor_position_valid=1U;
    }
}
uint8_t CubeMars_Enable(CAN_HandleTypeDef *h){return CubeMars_EnableId(h,9U);}
uint8_t CubeMars_Disable(CAN_HandleTypeDef *h){return CubeMars_DisableId(h,9U);}
uint8_t CubeMars_SendPassive(CAN_HandleTypeDef *h){return CubeMars_SendPassiveId(h,9U);}
uint8_t CubeMars_SendPosition(CAN_HandleTypeDef *h,float p,float kp,float kd){return CubeMars_SendPositionId(h,9U,p,kp,kd);}
