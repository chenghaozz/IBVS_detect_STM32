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
#include <stdio.h>
#include <string.h>
#include "gimbal_servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  CTRL_SEARCH = 0,
  CTRL_ACQUIRE,
  CTRL_TRACK,
  CTRL_RECOVER
} ctrl_state_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* ---------- Angle safety limits ---------- */
const float yaw_min_deg = -60.0f;
const float yaw_max_deg =  60.0f;
const float pitch_min_deg = -60.0f;
const float pitch_max_deg =  60.0f;

/* ---------- Servo pulse limits ---------- */
const gimbal_servo_cfg_t gimbal_cfg = {
  .yaw_min_deg = -60.0f,
  .yaw_max_deg = 60.0f,
  .pitch_min_deg = -60.0f,
  .pitch_max_deg = 60.0f,
  .yaw_min_us = 1000U,
  .yaw_max_us = 2000U,
  .pitch_min_us = 1000U,
  .pitch_max_us = 2000U,
  .update_thresh_deg = 0.12f
};

/* ---------- UART RX line buffer ---------- */
uint8_t uart_rx_byte = 0;
char uart_rx_line[64];
volatile uint8_t uart_line_ready = 0;
int uart_rx_index = 0;

/* ---------- OpenMV observation packet ---------- */
volatile int obs_cx_rx = 160;
volatile int obs_cy_rx = 120;
volatile int obs_area_rx = 0;
volatile int obs_score_rx = 0;
volatile int obs_state_rx = 0;
volatile int obs_frame_id_rx = 0;
volatile int obs_source_rx = 0; /* 1=M packet, 2=T legacy packet */
volatile uint32_t last_uart_rx_ms = 0U;
volatile uint32_t rx_frame_counter = 0U;

/* ---------- Image geometry / stage-A calibration ---------- */
const float img_cx0 = 160.0f;
const float img_cy0 = 120.0f;
const float fx_eff = 165.0f;
const float fy_eff = 165.0f;

/* Axis sign for calibration stage-A */
const float yaw_ctrl_sign = 1.0f;
const float pitch_ctrl_sign = 1.0f;

/* ---------- IBVS control model / stage-B initial J^-1 ---------- */
const float jinv_11 = 93.0f;   /* yaw rate per normalized x error  (deg/s) */
const float jinv_12 = 8.0f;
const float jinv_21 = 0.0f;
const float jinv_22 = 85.0f;   /* pitch rate per normalized y error (deg/s) */

const float lambda_acquire = 1.6f;
const float lambda_track = 2.5f;
const float control_dt_s = 0.020f; /* TIM6 = 20ms */

const float ibvs_ki_yaw = 3.2f;
const float ibvs_ki_pitch = 3.2f;
const float int_e_limit = 0.22f;
const float angle_sat_margin_deg = 1.2f;
float int_e_x = 0.0f;
float int_e_y = 0.0f;

const float e_lpf_alpha_x = 0.70f;
const float e_lpf_alpha_y = 0.74f;
float e_x_filt = 0.0f;
float e_y_filt = 0.0f;
uint8_t e_filter_inited = 0U;

const float e_deadband_x = 0.0062f;
const float e_deadband_y = 0.0062f;

const float yaw_rate_limit_acquire = 68.0f;
const float pitch_rate_limit_acquire = 62.0f;
const float yaw_rate_limit_track = 116.0f;
const float pitch_rate_limit_track = 106.0f;
const float yaw_rate_delta_limit = 22.0f;   /* per control tick, deg/s change */
const float pitch_rate_delta_limit = 20.0f; /* per control tick, deg/s change */

/* ---------- Observation quality gates ---------- */
const int score_enter_track = 130;
const int area_enter_track = 130;
const int score_keep_track = 85;
const int area_keep_track = 70;
const int acquire_need_cycles = 2;
const int recover_reacquire_need_cycles = 2;
const int legacy_area_default = 320;
const int legacy_score_default = 300;

/* ---------- Area-based scheduling ---------- */
const int area_sched_far = 900;
const int area_sched_mid = 1800;
const int area_sched_near = 4200;

/* ---------- State machine ---------- */
ctrl_state_t ctrl_state = CTRL_SEARCH;
int acquire_count = 0;
int recover_count = 0;
int track_miss_count = 0;
int recover_reacq_count = 0;
const int track_miss_to_recover = 4;
const int recover_hold_cycles = 18;
const int recover_to_search_cycles = 50;

/* ---------- Observation freshness ---------- */
int last_obs_frame_id_used = -1;
int last_obs_source_used = 0;

/* ---------- Safety ---------- */
const uint32_t uart_timeout_ms = 200U;
const float recenter_rate_deg_s = 3.5f;
const float stale_obs_control_scale = 0.88f;
const float stale_obs_cmd_alpha_add = 0.05f;

/* ---------- Servo command output ---------- */
const float cmd_lpf_alpha_track = 0.66f;
const float cmd_lpf_alpha_acquire = 0.58f;
const float cmd_lpf_alpha_recover = 0.88f;

/* ---------- Debug/record ---------- */
float last_e_x_used = 0.0f;
float last_e_y_used = 0.0f;
float last_u_yaw_used = 0.0f;
float last_u_pitch_used = 0.0f;
int last_score_used = 0;
int last_area_used = 0;
int last_obs_lost = 1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM8_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
float clampf_local(float v, float vmin, float vmax);
float absf_local(float v);
float limit_step(float v, float vmax);
int clampi_local(int v, int vmin, int vmax);

void reset_ibvs_filters(void);
void apply_recenter(float dt_s);
int gate_quality(int score, int area, ctrl_state_t state);
void apply_ibvs_control(float e_x, float e_y, float lambda,
                        float yaw_rate_limit, float pitch_rate_limit,
                        float cmd_alpha_base,
                        int obs_score, int obs_area);

void parse_uart_line(char *line);
void control_ibvs_tick(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
float clampf_local(float v, float vmin, float vmax)
{
  if (v < vmin) return vmin;
  if (v > vmax) return vmax;
  return v;
}

float absf_local(float v)
{
  return (v >= 0.0f) ? v : -v;
}

float limit_step(float v, float vmax)
{
  if (v > vmax) return vmax;
  if (v < -vmax) return -vmax;
  return v;
}

int clampi_local(int v, int vmin, int vmax)
{
  if (v < vmin) return vmin;
  if (v > vmax) return vmax;
  return v;
}

void reset_ibvs_filters(void)
{
  e_filter_inited = 0U;
  int_e_x = 0.0f;
  int_e_y = 0.0f;
  last_u_yaw_used = 0.0f;
  last_u_pitch_used = 0.0f;
}

void apply_recenter(float dt_s)
{
  float yaw_now = gimbal_servo_get_yaw();
  float pitch_now = gimbal_servo_get_pitch();
  float max_step = recenter_rate_deg_s * dt_s;
  float dyaw = clampf_local(0.0f - yaw_now, -max_step, max_step);
  float dpitch = clampf_local(0.0f - pitch_now, -max_step, max_step);
  float yaw_target = clampf_local(yaw_now + dyaw, yaw_min_deg, yaw_max_deg);
  float pitch_target = clampf_local(pitch_now + dpitch, pitch_min_deg, pitch_max_deg);

  gimbal_servo_update_filtered(yaw_target, pitch_target, cmd_lpf_alpha_recover);
}

int gate_quality(int score, int area, ctrl_state_t state)
{
  if (state == CTRL_TRACK)
  {
    if (score < score_keep_track) return 0;
    if (area < area_keep_track) return 0;
    return 1;
  }

  if (score < score_enter_track) return 0;
  if (area < area_enter_track) return 0;
  return 1;
}

void apply_ibvs_control(float e_x, float e_y, float lambda,
                        float yaw_rate_limit, float pitch_rate_limit,
                        float cmd_alpha_base,
                        int obs_score, int obs_area)
{
  float e_mag = absf_local(e_x) + absf_local(e_y);
  float yaw_rate;
  float pitch_rate;
  float yaw_rate_p;
  float pitch_rate_p;
  float cmd_alpha = cmd_alpha_base;
  float quality_scale = 1.0f;
  float area_scale = 1.0f;
  float yaw_now = gimbal_servo_get_yaw();
  float pitch_now = gimbal_servo_get_pitch();
  uint8_t x_in_deadband = 0U;
  uint8_t y_in_deadband = 0U;
  uint8_t freeze_ix = 0U;
  uint8_t freeze_iy = 0U;

  /* Quality-adaptive aggressiveness: low confidence -> steadier, high confidence -> faster. */
  if (obs_score < 120 || obs_area < 90)
  {
    quality_scale = 0.78f;
    cmd_alpha = 0.82f;
  }
  else if (obs_score > 260 && obs_area > 220)
  {
    quality_scale = 1.08f;
    cmd_alpha = clampf_local(cmd_alpha - 0.05f, 0.35f, 0.95f);
  }

  /* Area-based scheduling: smaller target => faster, larger target => steadier. */
  if (obs_area < area_sched_far)
  {
    area_scale = 1.24f;
    cmd_alpha = clampf_local(cmd_alpha - 0.08f, 0.32f, 0.95f);
  }
  else if (obs_area < area_sched_mid)
  {
    area_scale = 1.10f;
    cmd_alpha = clampf_local(cmd_alpha - 0.04f, 0.32f, 0.95f);
  }
  else if (obs_area > area_sched_near)
  {
    area_scale = 0.90f;
    cmd_alpha = clampf_local(cmd_alpha + 0.06f, 0.32f, 0.95f);
  }
  else
  {
    area_scale = 0.95f;
  }

  lambda *= (quality_scale * area_scale);
  yaw_rate_limit *= (quality_scale * area_scale);
  pitch_rate_limit *= (quality_scale * area_scale);

  if (absf_local(e_x) < e_deadband_x)
  {
    e_x = 0.0f;
    x_in_deadband = 1U;
  }
  if (absf_local(e_y) < e_deadband_y)
  {
    e_y = 0.0f;
    y_in_deadband = 1U;
  }

  yaw_rate_p = -lambda * (jinv_11 * e_x + jinv_12 * e_y) * yaw_ctrl_sign;
  pitch_rate_p = -lambda * (jinv_21 * e_x + jinv_22 * e_y) * pitch_ctrl_sign;

  /* Integrator anti-windup at angular limits: avoid integrating in the direction of saturation. */
  freeze_ix = (((yaw_now > (yaw_max_deg - angle_sat_margin_deg)) && (yaw_rate_p > 0.0f)) ||
               ((yaw_now < (yaw_min_deg + angle_sat_margin_deg)) && (yaw_rate_p < 0.0f))) ? 1U : 0U;
  freeze_iy = (((pitch_now > (pitch_max_deg - angle_sat_margin_deg)) && (pitch_rate_p > 0.0f)) ||
               ((pitch_now < (pitch_min_deg + angle_sat_margin_deg)) && (pitch_rate_p < 0.0f))) ? 1U : 0U;

  if (x_in_deadband)
  {
    int_e_x *= 0.90f;
  }
  else if (!freeze_ix)
  {
    if ((int_e_x * e_x) < 0.0f)
    {
      int_e_x *= 0.70f;
    }
    int_e_x += e_x * control_dt_s;
    int_e_x = clampf_local(int_e_x, -int_e_limit, int_e_limit);
  }
  else
  {
    int_e_x *= 0.92f;
  }

  if (y_in_deadband)
  {
    int_e_y *= 0.90f;
  }
  else if (!freeze_iy)
  {
    if ((int_e_y * e_y) < 0.0f)
    {
      int_e_y *= 0.70f;
    }
    int_e_y += e_y * control_dt_s;
    int_e_y = clampf_local(int_e_y, -int_e_limit, int_e_limit);
  }
  else
  {
    int_e_y *= 0.92f;
  }

  yaw_rate = yaw_rate_p - ibvs_ki_yaw * int_e_x;
  pitch_rate = pitch_rate_p - ibvs_ki_pitch * int_e_y;

  if (e_mag > 0.35f)
  {
    yaw_rate_limit += 25.0f;
    pitch_rate_limit += 20.0f;
    cmd_alpha = 0.40f;
  }
  else if (e_mag > 0.18f)
  {
    yaw_rate_limit += 12.0f;
    pitch_rate_limit += 10.0f;
    cmd_alpha = 0.52f;
  }
  else if (e_mag < 0.060f)
  {
    /* Near target: keep stable but avoid overly slow "step-by-step" convergence. */
    lambda *= 0.88f;
    yaw_rate_limit *= 0.80f;
    pitch_rate_limit *= 0.80f;
    cmd_alpha = 0.74f;
    int_e_x *= 0.99f;
    int_e_y *= 0.99f;
  }

  yaw_rate = limit_step(yaw_rate, yaw_rate_limit);
  pitch_rate = limit_step(pitch_rate, pitch_rate_limit);

  /* Suppress abrupt control jumps that can cause overshoot/loss when observation jitters. */
  yaw_rate = clampf_local(yaw_rate,
                          last_u_yaw_used - yaw_rate_delta_limit,
                          last_u_yaw_used + yaw_rate_delta_limit);
  pitch_rate = clampf_local(pitch_rate,
                            last_u_pitch_used - pitch_rate_delta_limit,
                            last_u_pitch_used + pitch_rate_delta_limit);

  {
    float yaw_target = clampf_local(yaw_now + yaw_rate * control_dt_s, yaw_min_deg, yaw_max_deg);
    float pitch_target = clampf_local(pitch_now + pitch_rate * control_dt_s, pitch_min_deg, pitch_max_deg);
    gimbal_servo_update_filtered(yaw_target, pitch_target, cmd_alpha);
  }

  last_e_x_used = e_x;
  last_e_y_used = e_y;
  last_u_yaw_used = yaw_rate;
  last_u_pitch_used = pitch_rate;

}

void parse_uart_line(char *line)
{
  int cx_i = 0;
  int cy_i = 0;
  int area_i = 0;
  int score_i = 0;
  int state_i = 0;
  int frame_i = 0;
  int ex_i = 0;
  int ey_i = 0;

  if (sscanf(line, "M,%d,%d,%d,%d,%d,%d",
             &cx_i, &cy_i, &area_i, &score_i, &state_i, &frame_i) == 6)
  {
    obs_cx_rx = clampi_local(cx_i, 0, 319);
    obs_cy_rx = clampi_local(cy_i, 0, 239);
    obs_area_rx = clampi_local(area_i, 0, 20000);
    obs_score_rx = clampi_local(score_i, 0, 1000);
    obs_state_rx = (state_i != 0) ? 1 : 0;
    obs_frame_id_rx = frame_i;
    obs_source_rx = 1;
    last_uart_rx_ms = HAL_GetTick();
    uart_line_ready = 1U;
    rx_frame_counter++;
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    return;
  }

  if (sscanf(line, "T,%d,%d,%d", &ex_i, &ey_i, &state_i) == 3)
  {
    int cx_legacy = (int)img_cx0 + ex_i;
    int cy_legacy = (int)img_cy0 + ey_i;

    obs_cx_rx = clampi_local(cx_legacy, 0, 319);
    obs_cy_rx = clampi_local(cy_legacy, 0, 239);
    obs_state_rx = (state_i != 0) ? 1 : 0;
    obs_area_rx = (obs_state_rx != 0) ? legacy_area_default : 0;
    obs_score_rx = (obs_state_rx != 0) ? legacy_score_default : 0;
    obs_frame_id_rx = (int)(++rx_frame_counter);
    obs_source_rx = 2;
    last_uart_rx_ms = HAL_GetTick();
    uart_line_ready = 1U;
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
  }
}

void control_ibvs_tick(void)
{
  int cx = obs_cx_rx;
  int cy = obs_cy_rx;
  int area = obs_area_rx;
  int score = obs_score_rx;
  int obs_state = obs_state_rx;
  int obs_frame_id = obs_frame_id_rx;
  int obs_source = obs_source_rx;
  uint32_t now = HAL_GetTick();
  float e_x_raw = 0.0f;
  float e_y_raw = 0.0f;
  int has_valid_obs = 0;
  int has_fresh_valid_obs = 0;
  int obs_fresh = 0;
  float lambda_use = 0.0f;
  float yaw_rate_limit_use = 0.0f;
  float pitch_rate_limit_use = 0.0f;
  float cmd_alpha_use = 0.0f;

  if ((now - last_uart_rx_ms) > uart_timeout_ms)
  {
    obs_state = 0;
  }

  if (obs_state != 0)
  {
    if ((obs_source != last_obs_source_used) || (obs_frame_id != last_obs_frame_id_used))
    {
      obs_fresh = 1;
      last_obs_source_used = obs_source;
      last_obs_frame_id_used = obs_frame_id;

      e_x_raw = ((float)cx - img_cx0) / fx_eff;
      e_y_raw = ((float)cy - img_cy0) / fy_eff;

      if (!e_filter_inited)
      {
        e_x_filt = e_x_raw;
        e_y_filt = e_y_raw;
        e_filter_inited = 1U;
      }
      else
      {
        e_x_filt = e_lpf_alpha_x * e_x_filt + (1.0f - e_lpf_alpha_x) * e_x_raw;
        e_y_filt = e_lpf_alpha_y * e_y_filt + (1.0f - e_lpf_alpha_y) * e_y_raw;
      }
    }

    has_valid_obs = gate_quality(score, area, ctrl_state);
    has_fresh_valid_obs = (has_valid_obs && obs_fresh) ? 1 : 0;
  }
  else
  {
    has_valid_obs = 0;
    has_fresh_valid_obs = 0;
  }

  last_score_used = score;
  last_area_used = area;
  last_obs_lost = (has_valid_obs == 0) ? 1 : 0;

  switch (ctrl_state)
  {
    case CTRL_SEARCH:
      if (has_fresh_valid_obs)
      {
        ctrl_state = CTRL_ACQUIRE;
        acquire_count = 1;
        recover_count = 0;
        track_miss_count = 0;
        recover_reacq_count = 0;
        int_e_x = 0.0f;
        int_e_y = 0.0f;
      }
      else
      {
        apply_recenter(control_dt_s);
      }
      break;

    case CTRL_ACQUIRE:
      if (has_valid_obs)
      {
        track_miss_count = 0;
        recover_reacq_count = 0;
        lambda_use = lambda_acquire;
        yaw_rate_limit_use = yaw_rate_limit_acquire;
        pitch_rate_limit_use = pitch_rate_limit_acquire;
        cmd_alpha_use = cmd_lpf_alpha_acquire;
        if (!has_fresh_valid_obs)
        {
          lambda_use *= stale_obs_control_scale;
          yaw_rate_limit_use *= stale_obs_control_scale;
          pitch_rate_limit_use *= stale_obs_control_scale;
          cmd_alpha_use = clampf_local(cmd_alpha_use + stale_obs_cmd_alpha_add, 0.0f, 0.95f);
        }
        apply_ibvs_control(e_x_filt, e_y_filt, lambda_use,
                           yaw_rate_limit_use, pitch_rate_limit_use,
                           cmd_alpha_use,
                           score, area);
        if (has_fresh_valid_obs)
        {
          acquire_count++;
        }

        if (acquire_count >= acquire_need_cycles)
        {
          ctrl_state = CTRL_TRACK;
          recover_count = 0;
        }
      }
      else
      {
        ctrl_state = CTRL_RECOVER;
        recover_count = 0;
        track_miss_count = 0;
        recover_reacq_count = 0;
      }
      break;

    case CTRL_TRACK:
      if (has_valid_obs)
      {
        track_miss_count = 0;
        recover_count = 0;
        recover_reacq_count = 0;
        lambda_use = lambda_track;
        yaw_rate_limit_use = yaw_rate_limit_track;
        pitch_rate_limit_use = pitch_rate_limit_track;
        cmd_alpha_use = cmd_lpf_alpha_track;
        if (!has_fresh_valid_obs)
        {
          lambda_use *= stale_obs_control_scale;
          yaw_rate_limit_use *= stale_obs_control_scale;
          pitch_rate_limit_use *= stale_obs_control_scale;
          cmd_alpha_use = clampf_local(cmd_alpha_use + stale_obs_cmd_alpha_add, 0.0f, 0.95f);
        }
        apply_ibvs_control(e_x_filt, e_y_filt, lambda_use,
                           yaw_rate_limit_use, pitch_rate_limit_use,
                           cmd_alpha_use,
                           score, area);
      }
      else
      {
        track_miss_count++;
        if (track_miss_count >= track_miss_to_recover)
        {
          ctrl_state = CTRL_RECOVER;
          recover_count = 0;
          track_miss_count = 0;
          recover_reacq_count = 0;
        }
      }
      break;

    case CTRL_RECOVER:
      if (has_fresh_valid_obs)
      {
        recover_reacq_count++;
        if (recover_reacq_count >= recover_reacquire_need_cycles)
        {
          ctrl_state = CTRL_ACQUIRE;
          acquire_count = 1;
          recover_count = 0;
          track_miss_count = 0;
          recover_reacq_count = 0;
        }
      }
      else
      {
        recover_reacq_count = 0;
        recover_count++;
        if (recover_count > recover_hold_cycles)
        {
          apply_recenter(control_dt_s);
        }

        if (recover_count > recover_to_search_cycles)
        {
          ctrl_state = CTRL_SEARCH;
          acquire_count = 0;
          recover_count = 0;
          track_miss_count = 0;
          recover_reacq_count = 0;
          reset_ibvs_filters();
        }
      }
      break;

    default:
      ctrl_state = CTRL_SEARCH;
      track_miss_count = 0;
      recover_reacq_count = 0;
      reset_ibvs_filters();
      break;
  }
}

/* UART逐字节接收回调 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (uart_rx_byte == '\n')
    {
      uart_rx_line[uart_rx_index] = '\0';
      uart_rx_index = 0;
      parse_uart_line(uart_rx_line);
    }
    else if (uart_rx_byte != '\r')
    {
      if (uart_rx_index < (int)(sizeof(uart_rx_line) - 1))
      {
        uart_rx_line[uart_rx_index++] = (char)uart_rx_byte;
      }
      else
      {
        uart_rx_index = 0;
      }
    }

    HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);
  }
}

/* TIM6每20ms一次 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    control_ibvs_tick();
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
  MX_TIM3_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   // 姘村钩
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);   // 绔栫洿

  gimbal_servo_init(&htim3, TIM_CHANNEL_1,
                    &htim8, TIM_CHANNEL_2,
                    &gimbal_cfg);

  /* 鍏堝洖涓?*/
  gimbal_servo_set_angles(0.0f, 0.0f);
  HAL_Delay(1000);
  gimbal_servo_reset_filter();
  reset_ibvs_filters();
  ctrl_state = CTRL_SEARCH;

  /* 鍚姩涓插彛涓柇鎺ユ敹 */
  HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);

  /* 鍚姩TIM6 20ms鍛ㄦ湡涓柇 */
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 杩欓噷鍏堢┖鐫€ */
  }
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 199;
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
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 83;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 19999;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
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
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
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
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
