#ifndef __GIMBAL_SERVO_H
#define __GIMBAL_SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef struct
{
  float yaw_min_deg;
  float yaw_max_deg;
  float pitch_min_deg;
  float pitch_max_deg;
  uint16_t yaw_min_us;
  uint16_t yaw_max_us;
  uint16_t pitch_min_us;
  uint16_t pitch_max_us;
  float update_thresh_deg;
} gimbal_servo_cfg_t;

void gimbal_servo_init(TIM_HandleTypeDef *yaw_tim, uint32_t yaw_channel,
                       TIM_HandleTypeDef *pitch_tim, uint32_t pitch_channel,
                       const gimbal_servo_cfg_t *cfg);

void gimbal_servo_set_angles(float yaw_deg, float pitch_deg);
void gimbal_servo_update_filtered(float yaw_target_deg, float pitch_target_deg, float alpha);
void gimbal_servo_reset_filter(void);
float gimbal_servo_get_yaw(void);
float gimbal_servo_get_pitch(void);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_SERVO_H */
