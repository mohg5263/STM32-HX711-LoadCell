#ifndef CUBEMARS_H
#define CUBEMARS_H
#include "main.h"
#include <stdint.h>

/* Three motors, same legacy MIT CAN protocol but model-specific ranges. */
#define CUBEMARS_HIP_ID    5U
#define CUBEMARS_KNEE_ID   6U
#define CUBEMARS_ANKLE_ID  9U
#define CUBEMARS_COUNT     3U

/* Order: [0] hip(5), [1] knee(6), [2] ankle(9). Feedback
 * angles are raw MIT-reported motor positions in radians; NOT joint angles. */
typedef struct {
    volatile float position_rad;
    volatile float velocity_rad_s;
    volatile float torque_nm;
    volatile float temperature_raw;
    volatile uint32_t last_rx_ms;
    volatile uint32_t rx_count;
    volatile uint8_t valid;
} CubeMarsFeedback_t;

extern CubeMarsFeedback_t cube_feedback[CUBEMARS_COUNT];
int8_t CubeMars_Index(uint8_t motor_id);
uint8_t CubeMars_EnableId(CAN_HandleTypeDef *hcan, uint8_t motor_id);
uint8_t CubeMars_DisableId(CAN_HandleTypeDef *hcan, uint8_t motor_id);
uint8_t CubeMars_SendPassiveId(CAN_HandleTypeDef *hcan, uint8_t motor_id);
uint8_t CubeMars_SendPositionId(CAN_HandleTypeDef *hcan, uint8_t motor_id,
                                float target_rad, float kp, float kd);
void CubeMars_ProcessRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/* Preserve previous ankle (ID 9) CubeMonitor readouts/API. */
extern volatile float motor_position_rad;
extern volatile float motor_target_rad;
extern volatile float motor_kp;
extern volatile float motor_kd;
extern volatile uint8_t motor_position_valid;
extern volatile uint32_t motor_last_rx_ms;
extern volatile uint32_t motor_rx_count;
extern volatile uint8_t motor_active;
extern volatile uint8_t motor_command;
extern volatile float weight1_lb, weight2_lb;
uint8_t CubeMars_Enable(CAN_HandleTypeDef *hcan);
uint8_t CubeMars_Disable(CAN_HandleTypeDef *hcan);
uint8_t CubeMars_SendPassive(CAN_HandleTypeDef *hcan);
uint8_t CubeMars_SendPosition(CAN_HandleTypeDef *hcan,float pos,float kp,float kd);
#endif
