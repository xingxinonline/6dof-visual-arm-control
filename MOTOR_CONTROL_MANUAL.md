# 总线舵机控制使用说明

## 1. 硬件概述
本系统采用异步串行总线通讯方式控制多个串行舵机。
- **通讯接口**: UART (TTL电平)
- **波特率**: 115200 bps
- **数据位**: 8
- **停止位**: 1
- **校验位**: 无
- **物理连接**: 半双工模式，TX与RX短接（会导致回显）。

### 舵机ID分配
| ID  | 名称            | 说明           | 状态                  |
| --- | --------------- | -------------- | --------------------- |
| 1   | 机械爪 (Claw)   | 末端执行器     | **未连接** (通讯超时) |
| 2   | 云台旋转 (Roll) | 摄像头横滚     | 正常                  |
| 3   | 大臂 (Tilt)     | 摄像头俯仰     | 正常                  |
| 4   | 中臂 (Joint 3)  | 关节3          | 正常                  |
| 5   | 小臂 (Joint 2)  | 关节2          | 正常                  |
| 6   | 底座 (Pan)      | 摄像头水平旋转 | 正常                  |

## 2. 通讯协议
所有指令包均以 `0x55 0x55` 开头。

### 指令列表 (参考 C SDK)
| 指令名                            | 值  | 说明                 |
| --------------------------------- | --- | -------------------- |
| SERIAL_SERVO_MOVE_TIME_WRITE      | 1   | 位置控制 (带时间)    |
| SERIAL_SERVO_MOVE_TIME_READ       | 2   | 读取位置控制指令     |
| SERIAL_SERVO_MOVE_TIME_WAIT_WRITE | 7   | 位置控制 (等待)      |
| SERIAL_SERVO_MOVE_TIME_WAIT_READ  | 8   | 读取位置控制 (等待)  |
| SERIAL_SERVO_MOVE_START           | 11  | 开始运动             |
| SERIAL_SERVO_MOVE_STOP            | 12  | 停止运动             |
| SERIAL_SERVO_ID_WRITE             | 13  | 修改ID               |
| SERIAL_SERVO_ID_READ              | 14  | 读取ID               |
| SERIAL_SERVO_ANGLE_OFFSET_ADJUST  | 17  | 调整偏差 (不保存)    |
| SERIAL_SERVO_ANGLE_OFFSET_WRITE   | 18  | 保存偏差             |
| SERIAL_SERVO_ANGLE_OFFSET_READ    | 19  | 读取偏差             |
| SERIAL_SERVO_ANGLE_LIMIT_WRITE    | 20  | 设置角度限制         |
| SERIAL_SERVO_ANGLE_LIMIT_READ     | 21  | 读取角度限制         |
| SERIAL_SERVO_VIN_LIMIT_WRITE      | 22  | 设置电压限制         |
| SERIAL_SERVO_VIN_LIMIT_READ       | 23  | 读取电压限制         |
| SERIAL_SERVO_TEMP_MAX_LIMIT_WRITE | 24  | 设置温度限制         |
| SERIAL_SERVO_TEMP_MAX_LIMIT_READ  | 25  | 读取温度限制         |
| SERIAL_SERVO_TEMP_READ            | 26  | 读取当前温度         |
| SERIAL_SERVO_VIN_READ             | 27  | 读取当前电压         |
| SERIAL_SERVO_POS_READ             | 28  | 读取当前位置         |
| SERIAL_SERVO_OR_MOTOR_MODE_WRITE  | 29  | 设置模式 (舵机/电机) |
| SERIAL_SERVO_OR_MOTOR_MODE_READ   | 30  | 读取模式             |
| SERIAL_SERVO_LOAD_OR_UNLOAD_WRITE | 31  | 扭矩开关 (上电/掉电) |
| SERIAL_SERVO_LOAD_OR_UNLOAD_READ  | 32  | 读取扭矩状态         |
| SERIAL_SERVO_LED_CTRL_WRITE       | 33  | LED控制              |
| SERIAL_SERVO_LED_CTRL_READ        | 34  | 读取LED状态          |
| SERIAL_SERVO_LED_ERROR_WRITE      | 35  | 设置报警LED          |
| SERIAL_SERVO_LED_ERROR_READ       | 36  | 读取报警LED          |

### 默认复位位置 (参考 global.h)
| ID  | 复位值 (0-1000) | 对应角度 (约) |
| --- | --------------- | ------------- |
| 1   | 226             | ~54°          |
| 2   | 500             | 120° (中位)   |
| 3   | 177             | ~42°          |
| 4   | 129             | ~31°          |
| 5   | 408             | ~98°          |
| 6   | 500             | 120° (中位)   |

### 数据包格式
| 帧头 (2字节) | ID (1字节) | 数据长度 (1字节) | 指令 (1字节) | 参数 (N字节) | 校验和 (1字节) |
| ------------ | ---------- | ---------------- | ------------ | ------------ | -------------- |
| 0x55 0x55    | Servo ID   | N + 3            | Cmd          | P1...Pn      | Checksum       |

- **数据长度**: 指令(1) + 参数(N) + 校验和(1) 的总字节数。实际上通常等于 `参数个数 + 3`。
    - *注：C SDK 中 `cmd_frame_complete` 函数计算长度为 `args_num + 3`。*
- **校验和计算**: `Checksum = (~(ID + Length + Cmd + P1 + ... + Pn)) & 0xFF`

### 常用指令详解

#### 1. 舵机运动控制 (SERIAL_SERVO_MOVE_TIME_WRITE)
- **指令值**: 1
- **功能**: 控制舵机在指定时间内转动到指定角度。
- **参数**:
    1. 角度低8位
    2. 角度高8位 (范围 0-1000, 对应 0-240度)
    3. 时间低8位
    4. 时间高8位 (单位 ms)
- **示例**: ID 1 转动到 500 (120度), 耗时 1000ms
  `55 55 01 07 01 F4 01 E8 03 <Checksum>`

#### 2. 读取位置 (SERIAL_SERVO_POS_READ)
- **指令值**: 28
- **功能**: 读取当前角度。
- **发送**: `55 55 ID 03 1C <Checksum>`
- **返回**: `55 55 ID 05 1C <PosLow> <PosHigh> <Checksum>`
- **数据类型**: `int16_t` (有符号短整型)

#### 3. 读取电压 (SERIAL_SERVO_VIN_READ)
- **指令值**: 27
- **功能**: 读取输入电压 (mV)。
- **发送**: `55 55 ID 03 1B <Checksum>`
- **返回**: `55 55 ID 05 1B <VinLow> <VinHigh> <Checksum>`

## 3. Python 控制实现
本项目的核心控制逻辑位于 `gui_control.py` 中，通过 `ServoControlUI` 类实现对总线舵机的全面控制。

### 关键函数
- **`_send_packet(id, cmd, params)`**: 
  底层协议封装函数。负责构建符合上述协议的数据包，自动计算校验和，并处理线程安全锁 (`serial_lock`)。
- **`move_servo(id, physical_angle, time_ms)`**: 
  位置控制封装。将物理角度 (0-240°) 转换为协议数值 (0-1000)，并发送 `SERIAL_SERVO_MOVE_TIME_WRITE` 指令。包含发送节流保护。
- **`_handle_serial_error(e)`**:
  串口异常处理机制。当检测到严重通信故障（如线缆拔出）时，自动安全断开连接，防止程序崩溃。

## 4. 高级功能特性

### 4.1 智能视觉追踪系统
- **双模式追踪**:
  - **人脸追踪 (Face)**: 使用 **MediaPipe Face Detection**，适合近距离高精度交互。
  - **人体追踪 (Pose)**: 使用 **MediaPipe Pose**，结合 **Kalman 滤波器** 预测运动轨迹，适合全身跟随及抗遮挡。
- **控制算法**: **PD控制器** (比例-微分) + **动态增益调度**。
  - **基础参数**: Kp=4.5, Kd=3.0。
  - **极速模式 (Fast Mode)**: 误差 > 30% 时，增益提升至 1.5倍。
  - **精密模式 (Precision)**: 误差 < 15% 时，增益降低至 0.7倍。
  - **独立轴死区**: X/Y 轴独立计算，仅当单轴误差超出死区时才输出控制信号。
- **自适应控制**: 舵机运动时间基于实时帧率 (`avg_loop_dt`) 动态计算，确保指令平滑。

### 4.2 手势交互控制
- **算法**: **MediaPipe Hands**。
- **逻辑**: 识别 "Open Palm" (张开手掌) 手势。
- **交互**: 
  - 当检测到手掌张开并保持 **2秒** 后，触发状态切换。
  - **功能**: 切换 "开始追踪" / "暂停追踪" 状态。
  - **反馈**: 视频画面中会显示进度条和操作提示 (HOLD TO STOP/START)。

### 4.3 系统安全保护
- **防掉线保护**: 实时监控串口状态，捕获 `PermissionError`, `Access is denied` 等底层错误，实现热拔插保护。
- **线程安全**: 所有串口写入操作均由 `threading.Lock` 保护，确保 UI 线程和 视觉线程 不会冲突。
- **资源管理**: 程序退出时自动释放摄像头、串口和 AI 模型资源，防止进程残留。
- **数据类型**: `uint16_t` (无符号短整型)

#### 4. 扭矩开关 (SERIAL_SERVO_LOAD_OR_UNLOAD_WRITE)
- **指令值**: 31
- **功能**: 开启或关闭电机扭矩（卸载/装载）。
- **参数**: 0 (卸载/掉电), 1 (装载/上电)
- **示例**: ID 1 上电
  `55 55 01 04 1F 01 <Checksum>`

## 3. 软件实现 (Python)

### 核心控制逻辑 (`gui_control.py`)
- **线程安全**: 使用 `threading.Lock()` 保护串口写入操作，防止多线程竞争。
- **非阻塞发送**: `move_servo` 使用 `lock.acquire(blocking=False)`，如果串口正忙（如正在关闭或被其他线程占用），则跳过本次发送，防止UI卡死。
- **回显处理**: 由于 RX/TX 短接，每次发送前调用 `ser.reset_input_buffer()` 清空缓冲区，防止回显数据堆积。
- **人脸追踪**:
    - 采用**增量式控制**：根据人脸偏移量动态调整当前角度。
    - **坐标映射**:
        - Pan (ID 6): 镜像后，人脸在左 -> 机械臂右转 (角度减小)。
        - Tilt (ID 3): 人脸在下 -> 机械臂下视 (角度减小)。

### 调试工具 (`test_servo_comm.py`)
用于独立测试舵机通讯功能的脚本。
- 扫描 ID 1-6。
- 读取并打印位置和电压信息。
- 验证校验和逻辑。

## 4. 常见问题与解决
1.  **串口拒绝访问 (PermissionError)**:
    - 原因: 串口被其他程序（如之前的 Python 进程）占用。
    - 解决: 使用 `taskkill /F /IM python.exe` 结束所有 Python 进程，或重新插拔 USB。
2.  **界面卡死/未响应**:
    - 原因: 主线程等待串口锁，而后台线程正在进行耗时的串口操作（如关闭）。
    - 解决: 已在代码中实现非阻塞锁获取机制。
3.  **舵机不动作**:
    - 检查电源电压（应在 4.5V - 14V 之间）。
    - 检查 ID 是否正确。
    - 检查是否处于“卸载”状态 (Torque Off)。
