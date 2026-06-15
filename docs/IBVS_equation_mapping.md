# 2DOF IBVS Equation-to-Code Mapping

## System Definition
- Platform: OpenMV observation + STM32 control.
- Control target: image feature center to image center.
- Feature vector: `s = [x_n, y_n]^T`.
- Error: `e = s - s* = [x_n, y_n]^T` where `s* = [0, 0]^T`.

## Observation Model
- Pixel to normalized coordinates:
  - `x_n = (cx - cx0) / fx_eff`
  - `y_n = (cy - cy0) / fy_eff`
- In code:
  - `control_ibvs_tick()` computes `e_x_raw`, `e_y_raw` from `obs_cx_rx`, `obs_cy_rx`.
  - Parameters: `img_cx0`, `img_cy0`, `fx_eff`, `fy_eff`.

## IBVS Control Law (2DOF)
- Continuous-time law:
  - `u = -lambda * J_inv * e`
  - `u = [yaw_rate, pitch_rate]^T`
- With integral bias compensation:
  - `yaw_rate += -ki_yaw * int(e_x dt)`
  - `pitch_rate += -ki_pitch * int(e_y dt)`
- In code:
  - `apply_ibvs_control()` implements matrix term + integral term.
  - `jinv_11..jinv_22` are stage-B initial Jacobian inverse parameters.
  - `lambda_acquire`, `lambda_track` are state-dependent gains.

## Discretization
- Control period: `dt = 0.020 s` (TIM6, 20 ms).
- Angle update:
  - `yaw[k+1] = yaw[k] + yaw_rate * dt`
  - `pitch[k+1] = pitch[k] + pitch_rate * dt`
- In code:
  - `control_dt_s` and update in `apply_ibvs_control()`.

## Stability/Safety Layers
- Observation quality gate: `score/area` thresholds by state.
- State machine: `SEARCH -> ACQUIRE -> TRACK -> RECOVER`.
- Command smoothing: low-pass in `update_servo_command()`.
- Rate limits: `yaw_rate_limit_*`, `pitch_rate_limit_*`.
- Deadband/integral anti-windup:
  - `e_deadband_x`, `e_deadband_y`, `int_e_limit`.
- Timeout and fallback:
  - UART timeout `uart_timeout_ms`.
  - Legacy packet fallback `T,ex,ey,state` supported.

## Calibration Notes
- Stage-A:
  - Calibrate `fx_eff/fy_eff` and axis signs `yaw_ctrl_sign/pitch_ctrl_sign`.
- Stage-B:
  - Estimate local Jacobian inverse around center (`jinv_11..jinv_22`).
- Stage-C (optional):
  - Gain scheduling / online Jacobian refinement.
