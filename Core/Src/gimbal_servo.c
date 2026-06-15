#include "gimbal_servo.h"

/* Runtime binding */
static TIM_HandleTypeDef *s_yaw_tim = (TIM_HandleTypeDef *)0;
static TIM_HandleTypeDef *s_pitch_tim = (TIM_HandleTypeDef *)0;
static uint32_t s_yaw_channel = TIM_CHANNEL_1;
static uint32_t s_pitch_channel = TIM_CHANNEL_2;

/* Servo model parameters */
static gimbal_servo_cfg_t s_cfg = {
    -60.0f, 60.0f,
    -60.0f, 60.0f,
    1000U, 2000U,
    1000U, 2000U,
    0.18f};

/* Output state */
static float s_yaw_angle = 0.0f;
static float s_pitch_angle = 0.0f;
static float s_yaw_last_sent = 1000.0f;
static float s_pitch_last_sent = 1000.0f;

/* Command LPF state */
static float s_yaw_cmd_filt = 0.0f;
static float s_pitch_cmd_filt = 0.0f;
static uint8_t s_filter_inited = 0U;

static float clampf_local(float v, float vmin, float vmax)
{
  if (v < vmin) return vmin;
  if (v > vmax) return vmax;
  return v;
}

static float absf_local(float v)
{
  return (v >= 0.0f) ? v : -v;
}

static uint16_t map_angle_to_pulse(float angle_deg,
                                   float angle_min_deg,
                                   float angle_max_deg,
                                   uint16_t pulse_min,
                                   uint16_t pulse_max)
{
  float angle = clampf_local(angle_deg, angle_min_deg, angle_max_deg);
  float ratio = (angle - angle_min_deg) / (angle_max_deg - angle_min_deg);
  float pulse = pulse_min + ratio * (pulse_max - pulse_min);
  return (uint16_t)(pulse + 0.5f);
}

static void set_yaw_angle(float angle_deg)
{
  s_yaw_angle = clampf_local(angle_deg, s_cfg.yaw_min_deg, s_cfg.yaw_max_deg);
  if (absf_local(s_yaw_angle - s_yaw_last_sent) < s_cfg.update_thresh_deg)
  {
    return;
  }

  if (s_yaw_tim != (TIM_HandleTypeDef *)0)
  {
    uint16_t pulse = map_angle_to_pulse(s_yaw_angle,
                                        s_cfg.yaw_min_deg, s_cfg.yaw_max_deg,
                                        s_cfg.yaw_min_us, s_cfg.yaw_max_us);
    __HAL_TIM_SET_COMPARE(s_yaw_tim, s_yaw_channel, pulse);
  }
  s_yaw_last_sent = s_yaw_angle;
}

static void set_pitch_angle(float angle_deg)
{
  s_pitch_angle = clampf_local(angle_deg, s_cfg.pitch_min_deg, s_cfg.pitch_max_deg);
  if (absf_local(s_pitch_angle - s_pitch_last_sent) < s_cfg.update_thresh_deg)
  {
    return;
  }

  if (s_pitch_tim != (TIM_HandleTypeDef *)0)
  {
    uint16_t pulse = map_angle_to_pulse(s_pitch_angle,
                                        s_cfg.pitch_min_deg, s_cfg.pitch_max_deg,
                                        s_cfg.pitch_min_us, s_cfg.pitch_max_us);
    __HAL_TIM_SET_COMPARE(s_pitch_tim, s_pitch_channel, pulse);
  }
  s_pitch_last_sent = s_pitch_angle;
}

void gimbal_servo_init(TIM_HandleTypeDef *yaw_tim, uint32_t yaw_channel,
                       TIM_HandleTypeDef *pitch_tim, uint32_t pitch_channel,
                       const gimbal_servo_cfg_t *cfg)
{
  s_yaw_tim = yaw_tim;
  s_pitch_tim = pitch_tim;
  s_yaw_channel = yaw_channel;
  s_pitch_channel = pitch_channel;

  if (cfg != (const gimbal_servo_cfg_t *)0)
  {
    s_cfg = *cfg;
  }

  s_yaw_angle = 0.0f;
  s_pitch_angle = 0.0f;
  s_yaw_last_sent = 1000.0f;
  s_pitch_last_sent = 1000.0f;
  s_yaw_cmd_filt = 0.0f;
  s_pitch_cmd_filt = 0.0f;
  s_filter_inited = 0U;
}

void gimbal_servo_set_angles(float yaw_deg, float pitch_deg)
{
  set_yaw_angle(yaw_deg);
  set_pitch_angle(pitch_deg);
}

void gimbal_servo_update_filtered(float yaw_target_deg, float pitch_target_deg, float alpha)
{
  yaw_target_deg = clampf_local(yaw_target_deg, s_cfg.yaw_min_deg, s_cfg.yaw_max_deg);
  pitch_target_deg = clampf_local(pitch_target_deg, s_cfg.pitch_min_deg, s_cfg.pitch_max_deg);
  alpha = clampf_local(alpha, 0.0f, 0.98f);

  if (s_filter_inited == 0U)
  {
    s_yaw_cmd_filt = yaw_target_deg;
    s_pitch_cmd_filt = pitch_target_deg;
    s_filter_inited = 1U;
  }
  else
  {
    s_yaw_cmd_filt = alpha * s_yaw_cmd_filt + (1.0f - alpha) * yaw_target_deg;
    s_pitch_cmd_filt = alpha * s_pitch_cmd_filt + (1.0f - alpha) * pitch_target_deg;
  }

  set_yaw_angle(s_yaw_cmd_filt);
  set_pitch_angle(s_pitch_cmd_filt);
}

void gimbal_servo_reset_filter(void)
{
  s_filter_inited = 0U;
  s_yaw_cmd_filt = s_yaw_angle;
  s_pitch_cmd_filt = s_pitch_angle;
}

float gimbal_servo_get_yaw(void)
{
  return s_yaw_angle;
}

float gimbal_servo_get_pitch(void)
{
  return s_pitch_angle;
}
