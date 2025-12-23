import cv2
import sys

print("=" * 60)
print("摄像头和人脸检测测试工具")
print("=" * 60)

# 测试摄像头
print("\n[1] 测试摄像头...")
backends = [
    (cv2.CAP_MSMF, "MSMF (Microsoft Media Foundation)"),
    (cv2.CAP_ANY, "自动检测"),
    (cv2.CAP_DSHOW, "DirectShow"),
]

cap = None
for backend, name in backends:
    print(f"   尝试 {name}...", end=" ")
    cap_test = cv2.VideoCapture(0, backend)
    if cap_test.isOpened():
        print(f"✓ 成功")
        cap = cap_test
        break
    else:
        print(f"✗ 失败")
        cap_test.release()

if cap is None:
    print("\n[ERROR] 无法打开摄像头！")
    print("请检查：")
    print("  1. 摄像头是否被其他程序占用")
    print("  2. Windows 隐私设置是否允许访问摄像头")
    sys.exit(1)

# 设置分辨率
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# 测试读取帧
ret, frame = cap.read()
if not ret:
    print("[ERROR] 无法读取摄像头画面")
    cap.release()
    sys.exit(1)

actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
print(f"   摄像头分辨率: {actual_w}x{actual_h}")

# 加载人脸检测模型
print("\n[2] 加载人脸检测模型...")
cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
print(f"   模型路径: {cascade_path}")
face_cascade = cv2.CascadeClassifier(cascade_path)

if face_cascade.empty():
    print("[ERROR] 人脸检测模型加载失败")
    cap.release()
    sys.exit(1)

print("   ✓ 模型加载成功")

# 开始实时检测
print("\n[3] 启动实时人脸检测...")
print("   按 'q' 键退出，按 's' 键保存截图")
print("=" * 60)

frame_count = 0
face_detected_count = 0

while True:
    ret, frame = cap.read()
    if not ret:
        print("[ERROR] 读取帧失败")
        break
    
    frame_count += 1
    
    # 镜像翻转
    frame = cv2.flip(frame, 1)
    
    # 转灰度
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    # 人脸检测
    faces = face_cascade.detectMultiScale(
        gray,
        scaleFactor=1.1,
        minNeighbors=5,
        minSize=(30, 30)
    )
    
    # 绘制检测结果
    for (x, y, w, h) in faces:
        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        # 绘制人脸中心
        center_x = x + w // 2
        center_y = y + h // 2
        cv2.circle(frame, (center_x, center_y), 5, (0, 0, 255), -1)
        
        # 显示人脸大小
        cv2.putText(frame, f"{w}x{h}", (x, y-10), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    
    # 统计
    if len(faces) > 0:
        face_detected_count += 1
    
    # 绘制屏幕中心十字线
    h, w = frame.shape[:2]
    center_x, center_y = w // 2, h // 2
    cv2.line(frame, (center_x - 20, center_y), (center_x + 20, center_y), (255, 0, 0), 2)
    cv2.line(frame, (center_x, center_y - 20), (center_x, center_y + 20), (255, 0, 0), 2)
    
    # 显示信息
    info_text = f"Faces: {len(faces)} | Frame: {frame_count} | Detection Rate: {face_detected_count/frame_count*100:.1f}%"
    cv2.putText(frame, info_text, (10, 30), 
               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, "Press 'q' to quit, 's' to save", (10, h-20), 
               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    
    # 显示画面
    cv2.imshow("Face Detection Test", frame)
    
    # 按键处理
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        print("\n用户退出")
        break
    elif key == ord('s'):
        filename = f"face_test_{frame_count}.jpg"
        cv2.imwrite(filename, frame)
        print(f"   截图保存: {filename}")

# 清理
cap.release()
cv2.destroyAllWindows()

print("\n" + "=" * 60)
print(f"测试完成！")
print(f"  总帧数: {frame_count}")
print(f"  检测到人脸的帧数: {face_detected_count}")
print(f"  检测率: {face_detected_count/frame_count*100:.1f}%")
print("=" * 60)
