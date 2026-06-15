# 基于IBVS的最小伺服系统验证 (IBVS Minimum Servo System Verification)

本项目是一个基于图像的视觉伺服（Image-Based Visual Servoing, IBVS）理论的最小验证系统。项目利用 STM32 微控制器和 OpenMV 摄像头，结合二维舵机云台（Gimbal），实现对于目标特征的实时视觉反馈跟踪。

## 🎯 系统概述

在基于图像的视觉伺服（IBVS）中，控制回路直接在二维图像特征空间中闭环，以误差趋于零为目标进行控制。本系统利用 OpenMV 进行目标特征提取，将像素级坐标及误差信息传递给 STM32 主控，随后 STM32 根据 IBVS 控制律（基于图像雅可比矩阵及运动学映射）生成云台补偿控制量，驱动舵机完成对目标的动态追踪，保持目标在视野期望位置。

## ⚙️ 硬件需求

* **主控 MCU**: STM32F446RETX
* **视觉传感器**: OpenMV Cam
* **执行机构**: 二维舵机云台 (Gimbal - 包含 Pan 偏航与 Tilt 俯仰轴舵机)
* **通信方式**: UART (OpenMV 与 STM32 数据交互)

## 📁 主要文件及目录说明

* **`Core/Src/` & `Core/Inc/`**: 包含 STM32 底层硬件驱动。
  * `gimbal_servo.c` / `gimbal_servo.h`: 云台舵机 PWM 驱动与控制的实现代码。
  * `main.c`: 包含串口接收解析逻辑、IBVS 控制算法解算主循环。
* **`openmv_tracking_uart.py`**: 运行在 OpenMV 端的 MicroPython 脚本，负责图像采集、目标识别以及通过 UART 将坐标误差数据封装发送。
* **`docs/`**: 项目文档及理论支撑。
  * `IBVS_equation_mapping.md`: IBVS 特征雅可比矩阵映射关系推导及数学模型。
  * `ibvs_log_template.csv`: 用于串口记录和后续分析的系统响应日志测试模板。
* **`IBVS_dectect1.ioc`**: STM32CubeMX 工程配置源文件，用于图形化生成外设（TIM, UART等）初始化代码。

## 🚀 工作流程 (Workflow)

1. **视觉捕获**: OpenMV 检测跟踪目标，计算目标在当前像素平面的特征坐标。
2. **数据传输**: OpenMV 计算出偏离中心期望坐标的误差，并通过 UART 传输给 STM32。
3. **算法解算**: STM32 根据接收到的误差，结合 `IBVS_equation_mapping.md` 中记录的映射方程计算目标旋转角速度补偿。
4. **执行控制**: STM32 输出对应的 PWM 脉宽，驱动舵机转动，使目标的像素投影始终处于或收敛到镜头的视野中心区域进行闭环跟随。

## 🛠️ 部署与运行指南

1. **环境测试**:
   * 打开 **STM32CubeIDE**，导入当前工作区项目，编译并下载程序到 `STM32F446` 开发板。
   * 使用 OpenMV IDE 打开 `openmv_tracking_uart.py` 文件并运行，将波特率设置为与 STM32 相同的数值。
2. **硬件连接**: 确保系统共地(GND)；正确连接 OpenMV 的 TX/RX 到 STM32 相应的 RX/TX 引脚；舵机信号线正确接入配置的 TIM CH 引脚。
3. **效果验证**: 改变目标在视野中的位置，观察云台是否能自主平滑跟踪目标；你也可以配置串口上位机依据 `ibvs_log_template.csv` 格式记录收敛曲线以便调节增益系数。
