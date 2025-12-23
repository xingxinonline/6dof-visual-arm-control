import cv2
import sys
import numpy as np

print("=" * 60)
print("人脸检测模型对比测试")
print("=" * 60)
print("可用模型:")
print("  1 - Haar Cascade (传统，速度快，精度一般)")
print("  2 - LBP Cascade (改进版，速度快，精度较好)")
print("  3 - DNN ResNet-SSD (深度学习，精度高，速度中等)")
print("=" * 60)

# 选择模型
try:
    model_choice = input("请选择模型 (1/2/3, 默认3): ").strip()
    if not model_choice:
        model_choice = "3"
except:
    model_choice = "3"

print(f"\n使用模型: {model_choice}")

# 测试摄像头
print("\n[1] 打开摄像头...")
backends = [
    (cv2.CAP_MSMF, "MSMF"),
    (cv2.CAP_ANY, "自动"),
    (cv2.CAP_DSHOW, "DirectShow"),
]

cap = None
for backend, name in backends:
    print(f"   尝试 {name}...", end=" ")
    cap_test = cv2.VideoCapture(0, backend)
    if cap_test.isOpened():
        print(f"✓")
        cap = cap_test
        break
    else:
        print(f"✗")
        cap_test.release()

if cap is None:
    print("[ERROR] 无法打开摄像头")
    sys.exit(1)

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

ret, frame = cap.read()
if not ret:
    print("[ERROR] 无法读取画面")
    cap.release()
    sys.exit(1)

print(f"   摄像头分辨率: {frame.shape[1]}x{frame.shape[0]}")

# 加载模型
print("\n[2] 加载人脸检测模型...")

face_detector = None
detector_name = ""

if model_choice == "1":
    # Haar Cascade
    detector_name = "Haar Cascade"
    cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
    face_cascade = cv2.CascadeClassifier(cascade_path)
    if face_cascade.empty():
        print("[ERROR] 模型加载失败")
        cap.release()
        sys.exit(1)
    face_detector = ("cascade", face_cascade)
    
elif model_choice == "2":
    # LBP Cascade - 更快更准的级联分类器
    detector_name = "LBP Cascade"
    cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_alt2.xml'
    face_cascade = cv2.CascadeClassifier(cascade_path)
    if face_cascade.empty():
        print("[WARN] LBP模型不可用，使用 Haar")
        cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
        face_cascade = cv2.CascadeClassifier(cascade_path)
        detector_name = "Haar Cascade"
    face_detector = ("cascade", face_cascade)
        
elif model_choice == "3":
    # DNN Face Detector - 使用 Caffe 模型
    detector_name = "DNN ResNet-SSD"
    print("   使用 OpenCV DNN 模块...")
    
    try:
        # 使用 OpenCV 内置的 face detector
        model_file = "opencv_face_detector_uint8.pb"
        config_file = "opencv_face_detector.pbtxt"
        
        import urllib.request
        import os
        
        base_url = "https://raw.githubusercontent.com/opencv/opencv/master/samples/dnn/face_detector/"
        
        if not os.path.exists(config_file):
            print("   下载配置文件...")
            urllib.request.urlretrieve(base_url + config_file, config_file)
        
        if not os.path.exists(model_file):
            print("   下载模型文件 (可能较慢)...")
            model_url = "https://github.com/opencv/opencv_3rdparty/raw/dnn_samples_face_detector_20180220_uint8/opencv_face_detector_uint8.pb"
            urllib.request.urlretrieve(model_url, model_file)
        
        net = cv2.dnn.readNetFromTensorflow(model_file, config_file)
        face_detector = ("dnn", net)
        print("   ✓ DNN 模型加载成功")
    except Exception as e:
        print(f"[ERROR] DNN 模型加载失败: {e}")
        print("   使用 Haar Cascade 作为备选")
        cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
        face_cascade = cv2.CascadeClassifier(cascade_path)
        face_detector = ("cascade", face_cascade)
        detector_name = "Haar Cascade (备选)"

print(f"   ✓ {detector_name} 准备就绪")

# 开始检测
print("\n[3] 启动实时检测...")
print(f"   模型: {detector_name}")
print("   按 'q' 退出，'s' 截图")
print("=" * 60)

frame_count = 0
face_count = 0

while True:
    ret, frame = cap.read()
    if not ret:
        break
    
    frame_count += 1
    frame = cv2.flip(frame, 1)
    h, w = frame.shape[:2]
    
    faces = []
    
    # 检测人脸
    if face_detector[0] == "cascade":
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detected = face_detector[1].detectMultiScale(
            gray, scaleFactor=1.1, minNeighbors=5, minSize=(40, 40)
        )
        faces = [(x, y, w, h, 1.0) for (x, y, w, h) in detected]
        
    elif face_detector[0] == "dnn":
        blob = cv2.dnn.blobFromImage(frame, 1.0, (300, 300), [104, 117, 123], False, False)
        face_detector[1].setInput(blob)
        detections = face_detector[1].forward()
        
        for i in range(detections.shape[2]):
            confidence = detections[0, 0, i, 2]
            if confidence > 0.6:
                box = detections[0, 0, i, 3:7] * [w, h, w, h]
                x1, y1, x2, y2 = box.astype(int)
                faces.append((x1, y1, x2-x1, y2-y1, confidence))
    
    if len(faces) > 0:
        face_count += 1
    
    # 绘制结果
    for face_data in faces:
        x, y, fw, fh, conf = face_data
        
        # 颜色根据置信度
        if conf > 0.9:
            color = (0, 255, 0)
        elif conf > 0.7:
            color = (0, 255, 255)
        else:
            color = (0, 165, 255)
        
        cv2.rectangle(frame, (x, y), (x+fw, y+fh), color, 2)
        
        # 人脸中心
        cx, cy = x + fw//2, y + fh//2
        cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
        
        # 标签
        label = f"{fw}x{fh} ({conf:.2f})"
        cv2.putText(frame, label, (x, y-10), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    
    # 屏幕中心十字
    cx, cy = w//2, h//2
    cv2.line(frame, (cx-20, cy), (cx+20, cy), (255, 0, 0), 2)
    cv2.line(frame, (cx, cy-20), (cx, cy+20), (255, 0, 0), 2)
    
    # 信息显示
    info = f"{detector_name} | Faces: {len(faces)} | Frame: {frame_count} | Rate: {face_count/frame_count*100:.1f}%"
    cv2.putText(frame, info, (10, 30), 
               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, "Press 'q' to quit, 's' to save", (10, h-20), 
               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    
    cv2.imshow("Face Detection Test", frame)
    
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        print("\n退出")
        break
    elif key == ord('s'):
        filename = f"face_test_{detector_name.replace(' ', '_')}_{frame_count}.jpg"
        cv2.imwrite(filename, frame)
        print(f"   保存: {filename}")

cap.release()
cv2.destroyAllWindows()

print("\n" + "=" * 60)
print(f"测试完成")
print(f"  总帧数: {frame_count}")
print(f"  检测到人脸的帧数: {face_count}")
print(f"  检测率: {face_count/frame_count*100:.1f}%")
print("=" * 60)
