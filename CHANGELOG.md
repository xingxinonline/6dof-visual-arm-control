# 更新日志 (Changelog)

## [2025-12-23] - 视觉追踪与控制系统优化

### 新增功能 (Features)
- **人体追踪模式 (Person Tracking)**: 
  - 集成 MediaPipe Pose 模型，使用鼻子作为追踪中心。
  - 引入 Kalman 滤波器 (Kalman Filter) 进行轨迹预测，解决目标短暂遮挡或检测丢失的问题。
- **可视化 HUD (Heads-Up Display)**:
  - 新增三层状态显示 (Global Status, Control Mode, Vision State)。
  - 优化文本布局，解决左上角文字重叠问题。
  - 新增死区 (Deadzone) 范围可视化框。

### 优化 (Improvements)
- **控制算法升级**:
  - **动态增益调度 (Dynamic Gain Scheduling)**: 
    - 误差 > 30% 触发 "FAST MODE" (1.5x 增益)。
    - 误差 < 15% 触发 "PRECISION" (0.7x 增益)。
  - **独立轴死区**: X 轴和 Y 轴独立计算死区，只有当单轴误差超过阈值时才输出控制信号，大幅减少静止时的微小抖动。
  - **自适应舵机时间**: 舵机运动时间不再固定，而是基于实时帧率 (`avg_loop_dt`) 动态计算，确保运动指令与视觉处理频率同步。
- **性能调优**:
  - 优化 PID 参数，提高响应速度。
  - 调整平滑系数 (`alpha`) 从 0.5 提升至 0.7，减少跟随滞后。

### 修复 (Fixes)
- 修复了 UI 状态文字在左上角重叠显示的问题。
- 修复了舵机指令发送频率与视觉帧率不匹配导致的顿挫感。
