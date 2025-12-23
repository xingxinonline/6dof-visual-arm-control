import tkinter as tk
from tkinter import ttk
import serial
import sys
import threading
import cv2
from PIL import Image, ImageTk
import time
import os
import signal
import queue
import mediapipe as mp
import numpy as np

# 全局退出标志
_shutdown_flag = threading.Event()

class KalmanTracker:
    """简单的卡尔曼滤波器，用于平滑和预测目标位置"""
    def __init__(self):
        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.measurementMatrix = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], np.float32)
        self.kf.transitionMatrix = np.array([[1, 0, 1, 0], [0, 1, 0, 1], [0, 0, 1, 0], [0, 0, 0, 1]], np.float32)
        # 增加过程噪声，使滤波器对运动变化更敏感 (0.03 -> 0.1)
        self.kf.processNoiseCov = np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], np.float32) * 0.1
        # 稍微降低测量噪声，更信任观测值 (0.5 -> 0.1)
        self.kf.measurementNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 0.1
        self.kf.errorCovPost = np.eye(4, dtype=np.float32)
        self.kf.statePost = np.zeros((4, 1), np.float32)
        self.found = False

    def update(self, x, y):
        """更新观测值"""
        measurement = np.array([[np.float32(x)], [np.float32(y)]])
        if not self.found:
            self.kf.statePost = np.array([[np.float32(x)], [np.float32(y)], [0], [0]], np.float32)
            self.kf.errorCovPost = np.eye(4, dtype=np.float32)
            self.found = True
        self.kf.correct(measurement)
        return self.predict()

    def predict(self):
        """预测下一个位置"""
        prediction = self.kf.predict()
        return int(prediction[0][0]), int(prediction[1][0])

    def reset(self):
        self.found = False

def force_exit():
    """强制退出程序"""
    print("[INFO] 强制退出...")
    _shutdown_flag.set()
    os._exit(0)

SERVO_CONFIG = {
    1: {"name": "机械爪 (Claw)", "min": 0, "max": 90, "phys_min": 30, "phys_max": 120, "reset": 24},
    2: {"name": "云台旋转 (Roll)", "min": -90, "max": 90, "phys_min": 30, "phys_max": 210, "reset": 0},
    3: {"name": "大臂 (Joint 4)", "min": -90, "max": 90, "phys_min": 30, "phys_max": 210, "reset": -78},
    4: {"name": "中臂 (Joint 3)", "min": -90, "max": 90, "phys_min": 30, "phys_max": 210, "reset": -89},
    5: {"name": "小臂 (Joint 2)", "min": 0, "max": 180, "phys_min": 30, "phys_max": 210, "reset": 68},
    6: {"name": "底座 (Joint 1)", "min": -90, "max": 90, "phys_min": 30, "phys_max": 210, "reset": 0},
}

class ServoControlUI:
    def __init__(self, root):
        self.root = root
        self.root.title("机械臂控制面板")
        self.com = None
        
        # 串口锁，防止多线程并发写入
        self.serial_lock = threading.Lock()
        
        # 发送节流：记录每个舵机上次发送时间
        self.last_send_time = {}
        self.min_send_interval = 0.04  # 40ms (25Hz) - 尝试与摄像头帧率同步
        
        # 调试日志控制
        self.last_log_time = 0
        self.last_loop_time = time.time()
        
        # 注册关闭窗口事件
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
        
        # 串口设置区域
        setup_frame = ttk.LabelFrame(root, text="串口设置")
        setup_frame.pack(padx=10, pady=5, fill="x")
        
        ttk.Label(setup_frame, text="端口:").pack(side="left", padx=5)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(setup_frame, textvariable=self.port_var, width=10)
        self.port_combo.pack(side="left", padx=5)
        self.refresh_ports()
        
        self.connect_btn = ttk.Button(setup_frame, text="连接", command=self.toggle_connect)
        self.connect_btn.pack(side="left", padx=5)
        
        ttk.Button(setup_frame, text="刷新", command=self.refresh_ports).pack(side="left", padx=5)
        ttk.Button(setup_frame, text="复位所有", command=self.reset_all).pack(side="left", padx=5)

        # 创建选项卡
        self.notebook = ttk.Notebook(root)
        self.notebook.pack(padx=10, pady=5, fill="both", expand=True)

        # Tab 1: 调试模式 (所有电机)
        self.debug_frame = ttk.Frame(self.notebook)
        self.notebook.add(self.debug_frame, text="调试模式 (全部)")
        self.init_debug_tab()

        # Tab 2: 云台模式 (专注控制)
        self.gimbal_frame = ttk.Frame(self.notebook)
        self.notebook.add(self.gimbal_frame, text="云台模式 (Pan/Tilt/Roll)")
        self.init_gimbal_tab()

        # Tab 3: 坐标控制
        self.coord_frame = ttk.Frame(self.notebook)
        self.notebook.add(self.coord_frame, text="坐标控制 (640x480)")
        self.init_coord_tab()

        # Tab 4: 人脸追踪
        self.face_frame = ttk.Frame(self.notebook)
        self.notebook.add(self.face_frame, text="人脸追踪")
        self.init_face_track_tab()

    def init_debug_tab(self):
        control_frame = ttk.LabelFrame(self.debug_frame, text="所有关节控制")
        control_frame.pack(padx=5, pady=5, fill="both", expand=True)
        
        self.sliders = {}
        self.val_labels = {}
        
        for id, cfg in SERVO_CONFIG.items():
            frame = ttk.Frame(control_frame)
            frame.pack(fill="x", padx=5, pady=5)
            
            ttk.Label(frame, text=f"ID {id}: {cfg['name']}", width=20).pack(side="left")
            
            val_label = ttk.Label(frame, text="0°", width=6)
            self.val_labels[id] = val_label
            
            slider = ttk.Scale(
                frame, from_=cfg['min'], to_=cfg['max'], orient="horizontal",
                command=lambda v, idx=id: self.on_slider_change(idx, v)
            )
            self.sliders[id] = slider
            
            # 设置初始位置为复位位置
            slider.set(cfg['reset'])
            slider.pack(side="left", fill="x", expand=True, padx=5)
            
            val_label.config(text=f"{int(cfg['reset'])}°")
            val_label.pack(side="left")

    def init_gimbal_tab(self):
        # 云台控制配置
        GIMBAL_IDS = {
            "pan": 6,   # ID 6: 底座 (水平)
            "tilt": 3,  # ID 3: 大臂 (俯仰)
            "roll": 2   # ID 2: 云台 (横滚)
        }
        
        frame = ttk.Frame(self.gimbal_frame)
        frame.pack(fill="both", expand=True, padx=20, pady=20)
        
        # Pan (水平)
        pan_frame = ttk.LabelFrame(frame, text="水平 (Pan) - ID 6")
        pan_frame.pack(fill="x", pady=10)
        self.pan_slider = ttk.Scale(
            pan_frame, from_=SERVO_CONFIG[GIMBAL_IDS['pan']]['min'], to_=SERVO_CONFIG[GIMBAL_IDS['pan']]['max'], 
            orient="horizontal", command=lambda v: self.on_slider_change(GIMBAL_IDS['pan'], v)
        )
        self.pan_slider.pack(fill="x", padx=10, pady=10)
        
        # Tilt (俯仰)
        tilt_frame = ttk.LabelFrame(frame, text="俯仰 (Tilt) - ID 3")
        tilt_frame.pack(fill="x", pady=10)
        self.tilt_slider = ttk.Scale(
            tilt_frame, from_=SERVO_CONFIG[GIMBAL_IDS['tilt']]['min'], to_=SERVO_CONFIG[GIMBAL_IDS['tilt']]['max'], 
            orient="horizontal", command=lambda v: self.on_slider_change(GIMBAL_IDS['tilt'], v)
        )
        self.tilt_slider.pack(fill="x", padx=10, pady=10)
        
        # Roll (横滚)
        roll_frame = ttk.LabelFrame(frame, text="横滚 (Roll) - ID 2 [扩展]")
        roll_frame.pack(fill="x", pady=10)
        self.roll_slider = ttk.Scale(
            roll_frame, from_=SERVO_CONFIG[GIMBAL_IDS['roll']]['min'], to_=SERVO_CONFIG[GIMBAL_IDS['roll']]['max'], 
            orient="horizontal", command=lambda v: self.on_slider_change(GIMBAL_IDS['roll'], v)
        )
        self.roll_slider.pack(fill="x", padx=10, pady=10)
        
        # 设置云台模式的初始位置
        self.pan_slider.set(0)
        self.tilt_slider.set(0)
        self.roll_slider.set(0)

    def init_coord_tab(self):
        frame = ttk.Frame(self.coord_frame)
        frame.pack(fill="both", expand=True, padx=10, pady=10)
        
        # Info
        ttk.Label(frame, text="屏幕区域: 640x480 (点击或拖动红点控制)").pack(pady=5)
        self.coord_label = ttk.Label(frame, text="X: 0, Y: 0 -> Pan: 0°, Tilt: 0°")
        self.coord_label.pack(pady=5)
        
        # Canvas (Scale 1:2 for UI compactness: 320x240 represents 640x480)
        self.cv_width = 320
        self.cv_height = 240
        self.canvas = tk.Canvas(frame, width=self.cv_width, height=self.cv_height, bg="white", cursor="cross")
        self.canvas.pack()
        
        # Draw grid
        self.canvas.create_line(self.cv_width/2, 0, self.cv_width/2, self.cv_height, fill="#ddd")
        self.canvas.create_line(0, self.cv_height/2, self.cv_width, self.cv_height/2, fill="#ddd")
        
        # Indicator
        self.indicator = self.canvas.create_oval(0, 0, 10, 10, fill="red", outline="")
        self.update_indicator(self.cv_width/2, self.cv_height/2)
        
        self.canvas.bind("<B1-Motion>", self.on_canvas_drag)
        self.canvas.bind("<Button-1>", self.on_canvas_click)

    def update_indicator(self, x, y):
        r = 5
        self.canvas.coords(self.indicator, x-r, y-r, x+r, y+r)

    def on_canvas_drag(self, event):
        self.process_coord(event.x, event.y)

    def on_canvas_click(self, event):
        self.process_coord(event.x, event.y)

    def process_coord(self, cv_x, cv_y):
        # Clamp to canvas
        cv_x = max(0, min(self.cv_width, cv_x))
        cv_y = max(0, min(self.cv_height, cv_y))
        
        self.update_indicator(cv_x, cv_y)
        
        # Map to 640x480
        real_x = cv_x * (640 / self.cv_width)
        real_y = cv_y * (480 / self.cv_height)
        
        # Map to Angles
        # Pan (ID 6): 0(Left) -> 90, 640(Right) -> -90
        pan_angle = 90 - (real_x / 640) * 180
        
        # Tilt (ID 3): 0(Top) -> 90, 480(Bottom) -> -90
        tilt_angle = 90 - (real_y / 480) * 180
        
        self.coord_label.config(text=f"X: {int(real_x)}, Y: {int(real_y)} -> Pan: {int(pan_angle)}°, Tilt: {int(tilt_angle)}°")
        
        # Send commands
        self.send_angle_direct(6, pan_angle)
        self.send_angle_direct(3, tilt_angle)
        
        # Sync sliders if they exist
        if 6 in self.sliders: self.sliders[6].set(pan_angle)
        if 3 in self.sliders: self.sliders[3].set(tilt_angle)
        if hasattr(self, 'pan_slider'): self.pan_slider.set(pan_angle)
        if hasattr(self, 'tilt_slider'): self.tilt_slider.set(tilt_angle)

    def send_angle_direct(self, id, angle):
        cfg = SERVO_CONFIG[id]
        # Clamp angle
        angle = max(cfg['min'], min(cfg['max'], angle))
        
        phys_angle = cfg['phys_min'] + (angle - cfg['min']) * (cfg['phys_max'] - cfg['phys_min']) / (cfg['max'] - cfg['min'])
        # 直接调用，move_servo内部有锁和节流
        self.move_servo(id, phys_angle, 50)

    def init_face_track_tab(self):
        print("[INFO] 初始化人脸追踪模块...")
        self.tracking_active = False
        self.cap = None
        self._camera_thread = None
        self._frame_queue = queue.Queue(maxsize=2)  # 帧队列，最多缓存2帧
        self._stop_camera = threading.Event()  # 停止摄像头线程的信号
        
        try:
            cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
            print(f"[INFO] 加载人脸检测模型: {cascade_path}")
            self.face_cascade = cv2.CascadeClassifier(cascade_path)
            if self.face_cascade.empty():
                print("[ERROR] 人脸检测模型加载失败")
            else:
                print("[INFO] 人脸检测模型加载成功")
        except Exception as e:
            print(f"[ERROR] 加载人脸检测模型异常: {e}")
            self.face_cascade = None
        
        frame = ttk.Frame(self.face_frame)
        frame.pack(fill="both", expand=True, padx=10, pady=10)
        
        # Control buttons
        btn_frame = ttk.Frame(frame)
        btn_frame.pack(pady=5)
        
        self.start_track_btn = ttk.Button(btn_frame, text="启动追踪", command=self.toggle_tracking)
        self.start_track_btn.pack(side="left", padx=5)
        
        self.track_info_label = ttk.Label(frame, text="未启动")
        self.track_info_label.pack(pady=5)
        
        # PID parameters
        pid_frame = ttk.LabelFrame(frame, text="控制参数")
        pid_frame.pack(fill="x", pady=5)
        
        ttk.Label(pid_frame, text="响应速度:").pack(side="left", padx=5)
        self.speed_var = tk.DoubleVar(value=1.0)
        ttk.Scale(pid_frame, from_=0.1, to_=2.0, orient="horizontal", variable=self.speed_var, length=200).pack(side="left", padx=5)
        
        ttk.Label(pid_frame, text="死区:").pack(side="left", padx=5)
        self.deadzone_var = tk.IntVar(value=15)
        ttk.Scale(pid_frame, from_=5, to_=50, orient="horizontal", variable=self.deadzone_var, length=200).pack(side="left", padx=5)
        
        # Video display
        self.video_label = ttk.Label(frame)
        self.video_label.pack()
        
        # 追踪目标ID（简单的距离匹配）
        self.target_face_center = None

        # 初始化 MediaPipe Pose
        self.mp_pose = mp.solutions.pose
        self.pose = self.mp_pose.Pose(
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5,
            model_complexity=1
        )
        self.kalman = KalmanTracker()
        
        # 追踪模式选择
        mode_frame = ttk.LabelFrame(frame, text="追踪模式")
        mode_frame.pack(fill="x", pady=5)
        
        self.use_person_tracking = tk.BooleanVar(value=False)
        ttk.Checkbutton(mode_frame, text="启用人体追踪 (Pose + Kalman)", variable=self.use_person_tracking).pack(side="left", padx=5)

        self.lost_target_counter = 0
        
        # 人脸位置滤波（减少抖动）
        self.face_history = []
        self.history_size = 10  # 增大历史窗口，更强的滤波
        
        # 上次发送的角度（用于角度死区）
        self.last_sent_pan = None
        self.last_sent_tilt = None
        self.angle_deadzone = 0.5  # 减小角度死区，提高微调精度
        
        # PD控制状态
        self.last_error_x = 0.0
        self.last_error_y = 0.0
        
        # 初始姿态
        self.face_track_init_angles = {
            1: 20,
            2: -35,
            3: -40,
            4: -50,
            5: 65,
            6: -10
        }
        
        # 手势识别初始化
        try:
            self.mp_hands = mp.solutions.hands
            self.mp_face_detection = mp.solutions.face_detection
            self.mp_draw = mp.solutions.drawing_utils
        except AttributeError:
            # 兼容性处理：如果 mp.solutions 不存在，尝试直接导入
            try:
                import mediapipe.python.solutions.hands as mp_hands_mod
                import mediapipe.python.solutions.face_detection as mp_face_detection_mod
                import mediapipe.python.solutions.drawing_utils as mp_drawing_mod
                self.mp_hands = mp_hands_mod
                self.mp_face_detection = mp_face_detection_mod
                self.mp_draw = mp_drawing_mod
            except ImportError:
                print("[ERROR] 无法加载 MediaPipe 模块")
                self.mp_hands = None
                self.mp_face_detection = None
                self.mp_draw = None

        if self.mp_hands:
            self.hands = self.mp_hands.Hands(
                static_image_mode=False,
                max_num_hands=1,
                min_detection_confidence=0.7,
                min_tracking_confidence=0.5
            )
        else:
            self.hands = None

        if self.mp_face_detection:
            self.face_detection = self.mp_face_detection.FaceDetection(
                min_detection_confidence=0.5
            )
        else:
            self.face_detection = None
        
        # 手势控制状态
        self.gesture_hold_start_time = 0
        self.gesture_hold_duration = 2.0  # 需要保持2秒
        self.is_holding_gesture = False
        self.tracking_paused = False  # 追踪暂停状态（手势控制）

    def toggle_tracking(self):
        if not self.tracking_active:
            print("\n[INFO] ==================== 启动人脸追踪 ====================")
            if (self.face_cascade is None or self.face_cascade.empty()) and self.face_detection is None:
                msg = "人脸检测模型未加载"
                print(f"[ERROR] {msg}")
                self.track_info_label.config(text=msg)
                return
            
            # 禁用按钮，防止重复点击
            self.start_track_btn.config(state="disabled")
            self.track_info_label.config(text="正在初始化摄像头...")
            
            # 清空队列和重置停止信号
            self._stop_camera.clear()
            while not self._frame_queue.empty():
                try:
                    self._frame_queue.get_nowait()
                except:
                    pass
            
            # 启动摄像头线程
            self._camera_thread = threading.Thread(target=self._camera_worker, daemon=True)
            self._camera_thread.start()
        else:
            self._stop_tracking()
    
    def _stop_tracking(self):
        """停止追踪 - 非阻塞"""
        print("[INFO] 停止追踪...")
        self.tracking_active = False
        self._stop_camera.set()  # 通知摄像头线程停止
        
        self.start_track_btn.config(text="启动追踪", state="normal")
        self.track_info_label.config(text="已停止")
        self.video_label.config(image="")
    
    def _camera_worker(self):
        """摄像头工作线程 - 独立运行，不会阻塞主线程"""
        cap = None
        try:
            print("[INFO] [摄像头线程] 正在打开摄像头...")
            
            # 尝试打开摄像头
            backends = [
                (cv2.CAP_DSHOW, "DirectShow"),
                (cv2.CAP_MSMF, "MSMF"),
                (cv2.CAP_ANY, "自动检测"),
            ]
            
            for backend, name in backends:
                if self._stop_camera.is_set() or _shutdown_flag.is_set():
                    print("[INFO] [摄像头线程] 收到停止信号，退出初始化")
                    return
                    
                print(f"[INFO] [摄像头线程] 尝试 {name} 后端...")
                cap = cv2.VideoCapture(0, backend)
                if not cap.isOpened():
                    print(f"[WARN] [摄像头线程] {name} 后端无法打开")
                    cap.release()
                    cap = None
                    continue
                
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                
                # 测试读取
                success = False
                for _ in range(3):
                    if self._stop_camera.is_set():
                        break
                    ret, frame = cap.read()
                    if ret and frame is not None:
                        success = True
                        break
                    time.sleep(0.03)
                
                if success:
                    print(f"[INFO] [摄像头线程] ✓ {name} 后端成功")
                    break
                else:
                    cap.release()
                    cap = None
            
            if cap is None or self._stop_camera.is_set():
                self.root.after(0, lambda: self._on_camera_failed("无法打开摄像头"))
                return
            
            # 通知UI初始化成功
            self.root.after(0, self._on_camera_ready)
            
            # 主循环：读取帧并放入队列
            print("[INFO] [摄像头线程] 开始读取循环...")
            consecutive_failures = 0
            
            while not self._stop_camera.is_set() and not _shutdown_flag.is_set():
                ret, frame = cap.read()
                if not ret:
                    consecutive_failures += 1
                    if consecutive_failures > 10:
                        print("[ERROR] [摄像头线程] 连续读取失败，退出")
                        self.root.after(0, lambda: self._on_camera_failed("摄像头断开"))
                        break
                    time.sleep(0.01)
                    continue
                
                consecutive_failures = 0
                
                # 放入队列（非阻塞，如果队列满了就丢弃旧帧）
                try:
                    if self._frame_queue.full():
                        try:
                            self._frame_queue.get_nowait()
                        except:
                            pass
                    self._frame_queue.put_nowait(frame)
                except:
                    pass
                
                time.sleep(0.01)  # ~100fps 上限，减少CPU占用
                
        except Exception as e:
            print(f"[ERROR] [摄像头线程] 异常: {e}")
        finally:
            # 清理摄像头
            print("[INFO] [摄像头线程] 正在释放摄像头...")
            if cap is not None:
                try:
                    cap.release()
                except:
                    pass
            print("[INFO] [摄像头线程] 已退出")
    
    def _on_camera_failed(self, msg):
        """摄像头失败回调"""
        print(f"[ERROR] {msg}")
        self.tracking_active = False
        self.track_info_label.config(text=msg)
        self.start_track_btn.config(text="启动追踪", state="normal")
    
    def _on_camera_ready(self):
        """摄像头就绪，开始追踪"""
        self.tracking_active = True
        self.start_track_btn.config(text="停止追踪", state="normal")
        self.track_info_label.config(text="正在移动到初始姿态...")
        print("[INFO] 设置机械臂到人脸追踪初始姿态...")
        
        # 初始化当前角度
        self.current_pan = self.face_track_init_angles[6]
        self.current_tilt = self.face_track_init_angles[3]
        
        # 移动到初始姿态
        for servo_id, angle in self.face_track_init_angles.items():
            print(f"[INFO] ID {servo_id} -> {angle}°")
            self.send_angle_direct(servo_id, angle)
        
        # 等待1秒后开始处理帧
        self.root.after(1000, self._start_frame_processing)
    
    def _start_frame_processing(self):
        """开始处理帧"""
        if self.tracking_active:
            self.track_info_label.config(text="追踪中...")
            print("[INFO] 开始帧处理循环...")
            self._process_frame()

    def _process_frame(self):
        """处理一帧 - 从队列获取，不直接读取摄像头"""
        if not self.tracking_active:
            return
        
        try:
            # 从队列获取帧（非阻塞）
            try:
                frame = self._frame_queue.get_nowait()
            except queue.Empty:
                # 队列为空，稍后重试
                self.root.after(10, self._process_frame)
                return
            
            # 处理帧
            frame = cv2.flip(frame, 1)  # 镜像
            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            frame_h, frame_w = frame.shape[:2]
            
            # ==================== 手势识别 ====================
            if self.hands:
                try:
                    results = self.hands.process(frame_rgb)
                    
                    is_palm_open = False
                    hand_bbox = None
                    
                    if results.multi_hand_landmarks:
                        for hand_landmarks in results.multi_hand_landmarks:
                            # 绘制手部骨架
                            self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                            
                            # 获取关键点
                            lm = hand_landmarks.landmark
                            h, w, _ = frame.shape
                            
                            # 计算包围盒
                            x_list = [l.x for l in lm]
                            y_list = [l.y for l in lm]
                            min_x, max_x = min(x_list), max(x_list)
                            min_y, max_y = min(y_list), max(y_list)
                            hand_bbox = (int(min_x*w), int(min_y*h), int(max_x*w), int(max_y*h))
                            
                            # 简单的手指伸展检测 (Open Palm)
                            # 只要食指、中指、无名指、小指的指尖高于指关节(Y坐标更小)
                            fingers_extended = 0
                            if lm[8].y < lm[6].y: fingers_extended += 1   # Index
                            if lm[12].y < lm[10].y: fingers_extended += 1 # Middle
                            if lm[16].y < lm[14].y: fingers_extended += 1 # Ring
                            if lm[20].y < lm[18].y: fingers_extended += 1 # Pinky
                            
                            # 拇指判断 (指尖距离小指指关节 比 拇指关节距离小指指关节 远)
                            # 简化：只要4个手指伸直就算Open Palm
                            if fingers_extended >= 4:
                                is_palm_open = True
                                break
                    
                    # 手势状态机
                    if is_palm_open:
                        if not self.is_holding_gesture:
                            self.is_holding_gesture = True
                            self.gesture_hold_start_time = time.time()
                        
                        # 计算进度
                        elapsed = time.time() - self.gesture_hold_start_time
                        progress = min(1.0, elapsed / self.gesture_hold_duration)
                        
                        # 绘制进度条
                        if hand_bbox:
                            bx, by, bx2, by2 = hand_bbox
                            bar_w = max(50, bx2 - bx)
                            cv2.rectangle(frame, (bx, by-20), (bx + int(bar_w * progress), by-10), (0, 255, 255), -1)
                            cv2.rectangle(frame, (bx, by-20), (bx + bar_w, by-10), (255, 255, 255), 1)
                            
                            action_text = "STOP" if not self.tracking_paused else "START"
                            cv2.putText(frame, f"HOLD TO {action_text}", (bx, by-25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                        
                        if progress >= 1.0:
                            # 触发切换
                            self.tracking_paused = not self.tracking_paused
                            self.is_holding_gesture = False # 重置
                            self.gesture_hold_start_time = time.time() + 1.0 # 增加1秒冷却时间
                            print(f"[GESTURE] 切换追踪状态: {'暂停' if self.tracking_paused else '恢复'}")
                    else:
                        self.is_holding_gesture = False
                    
                    # 状态显示
                    status_color = (0, 0, 255) if self.tracking_paused else (0, 255, 0)
                    status_text = "PAUSED (Gesture)" if self.tracking_paused else "TRACKING"
                    cv2.putText(frame, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
                    
                except Exception as e:
                    print(f"[WARN] 手势识别异常: {e}")


            # 如果暂停，跳过人脸追踪逻辑，但继续显示画面
            if self.tracking_paused:
                try:
                    # frame_rgb 已在上方生成
                    img = Image.fromarray(frame_rgb)
                    imgtk = ImageTk.PhotoImage(image=img)
                    self.video_label.imgtk = imgtk
                    self.video_label.config(image=imgtk)
                except Exception as e:
                    pass
                self.root.after(10, self._process_frame)
                return

            target_center = None
            
            # ==================== 模式 A: 人体追踪 (Pose + Kalman) ====================
            if self.use_person_tracking.get():
                try:
                    pose_results = self.pose.process(frame_rgb)
                    if pose_results.pose_landmarks:
                        # 获取关键点
                        lm = pose_results.pose_landmarks.landmark
                        ih, iw, _ = frame.shape
                        
                        # 使用鼻子作为追踪中心
                        nose = lm[self.mp_pose.PoseLandmark.NOSE]
                        cx, cy = int(nose.x * iw), int(nose.y * ih)
                        
                        # 绘制骨架
                        self.mp_draw.draw_landmarks(frame, pose_results.pose_landmarks, self.mp_pose.POSE_CONNECTIONS)
                        
                        # 卡尔曼更新
                        pred_x, pred_y = self.kalman.update(cx, cy)
                        target_center = (pred_x, pred_y)
                        
                        # 绘制实际检测点（绿色）和预测点（红色）
                        cv2.circle(frame, (cx, cy), 5, (0, 255, 0), -1)
                        cv2.circle(frame, (pred_x, pred_y), 5, (0, 0, 255), -1)
                        cv2.putText(frame, "Person Detected", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                        
                        self.lost_target_counter = 0
                    else:
                        # 丢失目标，使用卡尔曼预测
                        pred_x, pred_y = self.kalman.predict()
                        
                        # 简单的边界检查，防止预测飞出屏幕
                        if 0 <= pred_x < frame_w and 0 <= pred_y < frame_h:
                            target_center = (pred_x, pred_y)
                            cv2.circle(frame, (pred_x, pred_y), 5, (0, 0, 255), -1)
                            cv2.putText(frame, "Predicting...", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        else:
                            self.kalman.reset()
                            
                except Exception as e:
                    print(f"[ERROR] Pose检测异常: {e}")

            # ==================== 模式 B: 人脸追踪 (Face Only) ====================
            else:
                self.kalman.reset() # 切换模式时重置
                faces = []
                # 优先使用 MediaPipe 人脸检测 (带关键点)
                if self.face_detection:
                    try:
                        results = self.face_detection.process(frame_rgb)
                        if results.detections:
                            for detection in results.detections:
                                bboxC = detection.location_data.relative_bounding_box
                                ih, iw, _ = frame.shape
                                x, y, w, h = int(bboxC.xmin * iw), int(bboxC.ymin * ih), \
                                             int(bboxC.width * iw), int(bboxC.height * ih)
                                faces.append((x, y, w, h))
                                
                                # 绘制关键点
                                for keypoint in detection.location_data.relative_keypoints:
                                    kx, ky = int(keypoint.x * iw), int(keypoint.y * ih)
                                    cv2.circle(frame, (kx, ky), 4, (0, 255, 255), -1)
                    except Exception as e:
                        print(f"[ERROR] MediaPipe人脸检测异常: {e}")
                
                # 降级使用 Haar Cascade
                elif self.face_cascade:
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    try:
                        faces = self.face_cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))
                    except Exception as e:
                        print(f"[ERROR] Haar人脸检测异常: {e}")
                        faces = []

                if len(faces) > 0:
                    selected_face = None
                    if self.target_face_center is None:
                        selected_face = max(faces, key=lambda f: f[2] * f[3])
                    else:
                        min_dist = float('inf')
                        last_cx, last_cy = self.target_face_center
                        for face in faces:
                            x, y, w, h = face
                            cx, cy = x + w // 2, y + h // 2
                            dist = (cx - last_cx)**2 + (cy - last_cy)**2
                            if dist < min_dist:
                                min_dist = dist
                                selected_face = face
                        if min_dist > (frame_w / 3)**2:
                            selected_face = max(faces, key=lambda f: f[2] * f[3])

                    if selected_face is not None:
                        x, y, w, h = selected_face
                        for f in faces:
                            fx, fy, fw, fh = f
                            cv2.rectangle(frame, (fx, fy), (fx+fw, fy+fh), (100, 100, 100), 1)
                        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
                        
                        target_center = (x + w // 2, y + h // 2)
                        self.target_face_center = target_center
                        self.lost_target_counter = 0

            # ==================== 通用控制逻辑 ====================
            # 帧计数
            if not hasattr(self, '_frame_count'):
                self._frame_count = 0
            self._frame_count += 1
            
            # 计算循环耗时 (dt)
            current_time = time.time()
            loop_dt = current_time - self.last_loop_time
            self.last_loop_time = current_time
            
            # 更新平均循环时间 (平滑)
            if not hasattr(self, 'avg_loop_dt'):
                self.avg_loop_dt = 0.040
            self.avg_loop_dt = self.avg_loop_dt * 0.9 + loop_dt * 0.1
            
            center_x, center_y = frame_w // 2, frame_h // 2
            
            if target_center is not None:
                face_center_x, face_center_y = target_center
                
                # 滤波 (仅对Face模式保留简单平均，Pose模式已有Kalman)
                if not self.use_person_tracking.get():
                    self.face_history.append((face_center_x, face_center_y))
                    if len(self.face_history) > self.history_size:
                        self.face_history.pop(0)
                    avg_x = sum(p[0] for p in self.face_history) / len(self.face_history)
                    avg_y = sum(p[1] for p in self.face_history) / len(self.face_history)
                else:
                    avg_x, avg_y = face_center_x, face_center_y
                
                # 绘制中心点
                cv2.circle(frame, (int(avg_x), int(avg_y)), 8, (255, 0, 0), 2)
                cv2.circle(frame, (face_center_x, face_center_y), 5, (0, 0, 255), -1)
                
                # 计算偏移
                offset_x = avg_x - center_x
                offset_y = avg_y - center_y
                
                deadzone = self.deadzone_var.get()
                
                # 绘制死区框 (可视化锁定范围)
                cv2.rectangle(frame, (center_x - deadzone, center_y - deadzone), 
                                     (center_x + deadzone, center_y + deadzone), (200, 200, 200), 1)
                
                if abs(offset_x) > deadzone or abs(offset_y) > deadzone:
                    speed = self.speed_var.get()
                    
                    # 独立轴死区处理：如果某轴误差小于死区，则视为0误差
                    eff_offset_x = offset_x if abs(offset_x) > deadzone else 0
                    eff_offset_y = offset_y if abs(offset_y) > deadzone else 0
                    
                    norm_x = eff_offset_x / (frame_w / 2)
                    norm_y = eff_offset_y / (frame_h / 2)
                    
                    # ==================== 动态增益调度 (Dynamic Gain Scheduling) ====================
                    # 根据误差大小自动调整响应力度
                    error_magnitude = max(abs(norm_x), abs(norm_y))
                    dynamic_boost = 1.0
                    
                    if error_magnitude > 0.3: 
                        # 误差 > 30% (目标快速移动或大幅度偏离): 开启“极速模式”
                        dynamic_boost = 1.5  
                        cv2.putText(frame, "FAST MODE", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    elif error_magnitude < 0.15:
                        # 误差 < 15% (目标接近中心): 开启“精密模式” (扩大范围以平滑微调)
                        dynamic_boost = 0.7
                        cv2.putText(frame, "PRECISION", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                    else:
                        cv2.putText(frame, "TRACKING", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
                    
                    # PD控制 (比例-微分)
                    # 实际上这是一个PI控制器 (位置式PI的增量实现)
                    # Kp (代码中的kp) -> 积分增益 (I): 负责消除稳态误差
                    # Kd (代码中的kd) -> 比例增益 (P): 负责快速响应
                    
                    # 基础参数 (基于之前的优化值)
                    base_kp = 4.5
                    base_kd = 3.0
                    
                    # 应用动态增益
                    kp = base_kp * speed * dynamic_boost
                    kd = base_kd * speed * dynamic_boost
                    
                    # 计算误差变化率 (微分)
                    d_error_x = norm_x - self.last_error_x
                    d_error_y = norm_y - self.last_error_y
                    
                    # 更新上次误差
                    self.last_error_x = norm_x
                    self.last_error_y = norm_y
                    
                    # 计算输出增量
                    delta_pan = (norm_x * kp) + (d_error_x * kd)
                    delta_tilt = -((norm_y * kp) + (d_error_y * kd))
                    
                    # 简单的低通滤波，平滑输出
                    if not hasattr(self, 'smooth_pan'): self.smooth_pan = self.current_pan
                    if not hasattr(self, 'smooth_tilt'): self.smooth_tilt = self.current_tilt
                    
                    # 目标角度
                    target_pan = self.current_pan + delta_pan
                    target_tilt = self.current_tilt + delta_tilt
                    
                    # 滤波系数 (0.0-1.0)，越小越平滑但滞后越大
                    # 0.5 -> 0.7 减小滤波强度，减少滞后
                    alpha = 0.7
                    self.smooth_pan = self.smooth_pan * (1 - alpha) + target_pan * alpha
                    self.smooth_tilt = self.smooth_tilt * (1 - alpha) + target_tilt * alpha
                    
                    self.current_pan = self.smooth_pan
                    self.current_tilt = self.smooth_tilt
                    
                    # 限制角度范围
                    cfg_pan = SERVO_CONFIG[6]
                    cfg_tilt = SERVO_CONFIG[3]
                    self.current_pan = max(cfg_pan['min'], min(cfg_pan['max'], self.current_pan))
                    self.current_tilt = max(cfg_tilt['min'], min(cfg_tilt['max'], self.current_tilt))
                    
                    send_pan = self.last_sent_pan is None or abs(self.current_pan - self.last_sent_pan) > self.angle_deadzone
                    send_tilt = self.last_sent_tilt is None or abs(self.current_tilt - self.last_sent_tilt) > self.angle_deadzone
                    
                    # 简化日志：每10帧输出一次
                    if self._frame_count % 10 == 0:
                        print(f"[TRACK] 偏移: X={offset_x:+4.0f}, Y={offset_y:+4.0f} | Pan={self.current_pan:+5.1f}°, Tilt={self.current_tilt:+5.1f}°")
                    
                    if send_pan:
                        # 策略调整：同步模式
                        # 运动时间 = 平均刷新间隔 + 少量缓冲
                        # 避免时间过长导致新指令打断旧指令的加速过程
                        diff_pan = abs(self.current_pan - (self.last_sent_pan if self.last_sent_pan else self.current_pan))
                        
                        # 自适应运动时间
                        base_time = int(self.avg_loop_dt * 1000)
                        base_time = max(20, min(100, base_time)) # 限制在 20ms - 100ms 之间
                        
                        move_time = int(base_time + diff_pan * 1) 
                        
                        # 调试日志 (频率降低到每30帧，减少刷屏)
                        if self._frame_count % 30 == 0:
                            print(f"[DEBUG] Pan Move: {self.current_pan:.1f}° (Diff: {diff_pan:.1f}°) in {move_time}ms | Loop dt: {loop_dt*1000:.1f}ms")
                            
                        self.move_servo(6, self._angle_to_phys(6, self.current_pan), move_time)
                        self.last_sent_pan = self.current_pan
                        
                    if send_tilt:
                        diff_tilt = abs(self.current_tilt - (self.last_sent_tilt if self.last_sent_tilt else self.current_tilt))
                        
                        base_time = int(self.avg_loop_dt * 1000)
                        base_time = max(20, min(100, base_time))
                        move_time = int(base_time + diff_tilt * 1)
                        
                        self.move_servo(3, self._angle_to_phys(3, self.current_tilt), move_time)
                        self.last_sent_tilt = self.current_tilt
                    
                    self.track_info_label.config(text=f"追踪中 | 偏移: X={offset_x:+4.0f}, Y={offset_y:+4.0f} | Pan={self.current_pan:.1f}°, Tilt={self.current_tilt:.1f}°")
                else:
                    # 目标在死区内 (HOLDING)
                    cv2.putText(frame, "HOLDING", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                    
                    # 重置滤波器状态，防止下次启动时跳变
                    self.smooth_pan = self.current_pan
                    self.smooth_tilt = self.current_tilt
                    self.last_error_x = 0.0
                    self.last_error_y = 0.0
                    self.track_info_label.config(text=f"人脸居中 | Pan={self.current_pan:.1f}°, Tilt={self.current_tilt:.1f}°")
            else:
                # 目标丢失处理
                self.lost_target_counter += 1
                if self.lost_target_counter > 10: # 连续10帧丢失才认为彻底丢失
                    self.target_face_center = None
                    self.track_info_label.config(text="目标丢失 - 停止移动")
                else:
                    self.track_info_label.config(text=f"目标丢失 ({self.lost_target_counter})")
            
            # 绘制中心十字
            
            # 绘制中心十字
            cv2.line(frame, (center_x - 20, center_y), (center_x + 20, center_y), (255, 0, 0), 2)
            cv2.line(frame, (center_x, center_y - 20), (center_x, center_y + 20), (255, 0, 0), 2)
            
            # 显示图像
            try:
                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                img = Image.fromarray(frame_rgb)
                imgtk = ImageTk.PhotoImage(image=img)
                self.video_label.imgtk = imgtk
                self.video_label.config(image=imgtk)
            except Exception as e:
                print(f"[ERROR] 图像显示异常: {e}")
            
            # 继续处理下一帧 (尽可能快，减少等待)
            self.root.after(1, self._process_frame)
            
        except Exception as e:
            print(f"[ERROR] 帧处理异常: {e}")
            self.root.after(100, self._process_frame)

    def _angle_to_phys(self, id, angle):
        """辅助函数：将用户角度转换为物理角度"""
        cfg = SERVO_CONFIG[id]
        return cfg['phys_min'] + (angle - cfg['min']) * (cfg['phys_max'] - cfg['phys_min']) / (cfg['max'] - cfg['min'])

    def refresh_ports(self):
        import serial.tools.list_ports
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            if "COM4" in ports:
                self.port_combo.set("COM4")
            else:
                self.port_combo.set(ports[0])

    def append_checksum(self, command):
        check_sum = 0
        for b in command:
            check_sum += b
        check_sum = (~check_sum & 0x00FF)
        command += bytes([check_sum])
        return b'\x55\x55' + command

    def _handle_serial_error(self, e):
        """统一处理串口异常，检测断开并重置状态"""
        err_msg = str(e)
        print(f"[SERIAL ERROR] {err_msg}")
        
        # 检测关键错误关键词 (Windows/Linux通用)
        # PermissionError: 端口被拔出或占用
        # OSError: I/O错误
        # ClearCommError: Windows特有的串口错误
        critical_errors = ["PermissionError", "Access is denied", "device not found", "ClearCommError", "IOError", "OSError", "Element not found"]
        
        if any(k in err_msg for k in critical_errors) or (self.com and not self.com.is_open):
            print("[SERIAL] 检测到严重通信故障，正在断开连接...")
            try:
                if self.com:
                    self.com.close()
            except:
                pass
            self.com = None
            # 更新UI状态
            self.root.after(0, lambda: self.connect_btn.config(text="连接", state="normal"))
            # 停止追踪
            self.tracking_active = False

    def move_servo(self, id, physical_angle, time_ms=500):
        if not self.com or not self.com.is_open:
            return
        
        # 节流：检查是否过于频繁
        import time
        current_time = time.time()
        if id in self.last_send_time:
            elapsed = current_time - self.last_send_time[id]
            if elapsed < self.min_send_interval:
                return  # 跳过这次发送
        self.last_send_time[id] = current_time
        
        # 尝试获取锁（非阻塞），如果获取不到（例如正在关闭串口），则跳过本次发送
        # 这样可以防止UI线程因为等待锁而卡死
        if not self.serial_lock.acquire(blocking=False):
            return

        try:
            if not self.com or not self.com.is_open:
                return
            
            # 清空输入缓冲区，防止回显数据堆积（因为RX/TX互连）
            self.com.reset_input_buffer()
            
            cmd = bytes([id])
            cmd += b'\x07\x01'
            # 协议：0-240度 对应 0-1000
            cmd += int((float(physical_angle)/240)*1000).to_bytes(2, byteorder="little")
            cmd += (time_ms).to_bytes(2, byteorder="little")    
            cmd = self.append_checksum(cmd)
            self.com.write(cmd)
        except Exception as e:
            self._handle_serial_error(e)
        finally:
            self.serial_lock.release()

    def _send_packet(self, id, cmd_value, params=None):
        """通用数据包发送函数"""
        if not self.com or not self.com.is_open:
            return
        
        if params is None:
            params = []
            
        # 尝试获取锁（非阻塞）
        if not self.serial_lock.acquire(blocking=False):
            return

        try:
            if not self.com or not self.com.is_open:
                return
            
            self.com.reset_input_buffer()
            
            # Length = Params count + 3
            length = len(params) + 3
            
            # Construct packet content: ID + Length + Cmd + Params
            packet_content = bytes([id, length, cmd_value]) + bytes(params)
            
            # Calculate checksum
            checksum = 0
            for b in packet_content:
                checksum += b
            checksum = (~checksum & 0xFF)
            
            # Full packet
            full_packet = b'\x55\x55' + packet_content + bytes([checksum])
            
            self.com.write(full_packet)
        except Exception as e:
            self._handle_serial_error(e)
        finally:
            self.serial_lock.release()

    def set_torque(self, id, enable):
        """设置扭矩开关 (Cmd 31)"""
        # 1: Load (Torque On), 0: Unload (Torque Off)
        val = 1 if enable else 0
        self._send_packet(id, 31, [val])

    def set_id(self, old_id, new_id):
        """修改ID (Cmd 13)"""
        self._send_packet(old_id, 13, [new_id])

    def set_angle_limit(self, id, min_angle, max_angle):
        """设置角度限制 (Cmd 20)"""
        # min_angle, max_angle: 0-1000
        min_l = min_angle & 0xFF
        min_h = (min_angle >> 8) & 0xFF
        max_l = max_angle & 0xFF
        max_h = (max_angle >> 8) & 0xFF
        self._send_packet(id, 20, [min_l, min_h, max_l, max_h])

    def set_vin_limit(self, id, min_vin, max_vin):
        """设置电压限制 (Cmd 22)"""
        # Unit: mV
        min_l = min_vin & 0xFF
        min_h = (min_vin >> 8) & 0xFF
        max_l = max_vin & 0xFF
        max_h = (max_vin >> 8) & 0xFF
        self._send_packet(id, 22, [min_l, min_h, max_l, max_h])

    def set_temp_limit(self, id, max_temp):
        """设置温度限制 (Cmd 24)"""
        self._send_packet(id, 24, [max_temp])

    def reset_all(self):
        """复位所有舵机 - 非阻塞"""
        def do_reset():
            for id, cfg in SERVO_CONFIG.items():
                # 在UI线程更新滑块
                self.root.after(0, lambda i=id, c=cfg: self.sliders[i].set(c['reset']))
                # 计算物理角度并发送
                user_angle = cfg['reset']
                phys_angle = cfg['phys_min'] + (user_angle - cfg['min']) * (cfg['phys_max'] - cfg['phys_min']) / (cfg['max'] - cfg['min'])
                self.move_servo(id, phys_angle, 1000)
                time.sleep(0.02)
        threading.Thread(target=do_reset, daemon=True).start()

    def servo_on(self, id):
        if not self.com or not self.com.is_open: return
        with self.serial_lock:
            try:
                cmd = bytes([id]) + b'\x04\x1F\x01'
                self.com.write(self.append_checksum(cmd))
            except Exception as e:
                self._handle_serial_error(e)

    def on_slider_change(self, id, value):
        cfg = SERVO_CONFIG[id]
        user_angle = float(value)
        self.val_labels[id].config(text=f"{int(user_angle)}°")
        
        # 映射用户角度到物理角度 (0-240)
        phys_angle = cfg['phys_min'] + (user_angle - cfg['min']) * (cfg['phys_max'] - cfg['phys_min']) / (cfg['max'] - cfg['min'])
        
        # 直接调用，move_servo内部有锁和节流
        self.move_servo(id, phys_angle, 100)

    def toggle_connect(self):
        if self.com and self.com.is_open:
            # 1. 立即停止追踪，防止继续发送指令
            if self.tracking_active:
                self._stop_tracking()
                
            # 在后台线程关闭，避免阻塞UI
            def close_serial():
                try:
                    # 获取锁，确保没有正在进行的写入操作
                    with self.serial_lock:
                        if self.com:
                            print("[INFO] 正在断开串口连接...")
                            self.com.close()
                            self.com = None
                    self.root.after(0, lambda: self.connect_btn.config(text="连接"))
                    print("[INFO] 串口已关闭")
                except Exception as e:
                    print(f"[ERROR] 关闭串口失败: {e}")
            threading.Thread(target=close_serial, daemon=True).start()
        else:
            # 禁用按钮防止重复点击
            self.connect_btn.config(state="disabled")
            
            # 在后台线程连接，避免阻塞UI
            def connect_serial():
                max_retries = 3
                for attempt in range(max_retries):
                    try:
                        port = self.port_var.get()
                        # 减少写超时，避免界面卡顿
                        self.com = serial.Serial(port, 115200, timeout=0.5, write_timeout=0.1)
                        self.root.after(0, lambda: self.connect_btn.config(text="断开", state="normal"))
                        print(f"已连接到 {port}")
                        
                        time.sleep(0.2)  # 等待串口稳定
                        
                        # 初始化所有舵机（带延迟）
                        for i in range(1, 7):
                            try:
                                self.servo_on(i)
                                time.sleep(0.05)
                            except Exception as e:
                                print(f"[WARN] 舵机 {i} 初始化失败: {e}")
                        return  # 成功连接，退出
                    except Exception as e:
                        print(f"连接失败 (尝试 {attempt+1}/{max_retries}): {e}")
                        if self.com:
                            try:
                                self.com.close()
                            except:
                                pass
                            self.com = None
                        time.sleep(0.5)  # 等待后重试
                
                # 所有重试失败
                self.root.after(0, lambda: self.connect_btn.config(text="连接", state="normal"))
                print("[ERROR] 无法连接串口")
            
            threading.Thread(target=connect_serial, daemon=True).start()

    def on_closing(self):
        """关闭窗口时的清理操作 - 立即退出"""
        print("[INFO] 正在关闭程序...")
        
        try:
            # 设置全局退出标志
            _shutdown_flag.set()
            
            # 立即停止追踪
            self.tracking_active = False
            if hasattr(self, '_stop_camera'):
                self._stop_camera.set()
            
            # 释放 MediaPipe 资源
            if hasattr(self, 'hands') and self.hands:
                try: self.hands.close()
                except: pass
            
            if hasattr(self, 'face_detection') and self.face_detection:
                try: self.face_detection.close()
                except: pass
            
            # 尝试优雅关闭串口
            if self.com:
                try:
                    # 尝试获取锁，避免与后台线程冲突
                    if self.serial_lock.acquire(blocking=False):
                        try:
                            if self.com.is_open:
                                print("[INFO] 退出前关闭串口...")
                                self.com.close()
                        finally:
                            self.serial_lock.release()
                    else:
                        # 锁被占用，直接强制关闭
                        if self.com.is_open:
                            self.com.close()
                except Exception as e:
                    print(f"[ERROR] 退出前关闭串口失败: {e}")
        except Exception as e:
            print(f"[ERROR] 退出清理异常: {e}")
        finally:
            # 强制退出
            print("[INFO] 销毁窗口并退出")
            try:
                self.root.destroy()
            except:
                pass
            os._exit(0)

if __name__ == "__main__":
    root = tk.Tk()
    app = ServoControlUI(root)
    root.mainloop()
