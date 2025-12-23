import serial 
import os
import sys
import struct
import time
from threading import Thread

com = serial.Serial(sys.argv[1],115200, timeout=2)
def append_checksum(command):
    check_sum = 0
    for b in command:
        check_sum += b
    check_sum = (~check_sum&0x00FF)
    command += bytes([check_sum])
    return b'\x55\x55'+command

def move_servo(id, angle, time):
    cmd = bytes([id])
    cmd += b'\x07\x01'     #\x80\x00\xb8\x0b'
    cmd += int((angle/240)*1000).to_bytes(2, byteorder="little")
    cmd += (time).to_bytes(2, byteorder="little")    
    cmd = append_checksum(cmd)
    print(cmd)
    com.write(cmd)

def servo_on(id):
    cmd = bytes([id])
    cmd += b'\x04\x1F\x01'
    cmd = append_checksum(cmd)
    print(cmd)
    com.write(cmd)

def servo_off(id):
    cmd = bytes([id])
    cmd += b'\x04\x1F\x00'
    cmd = append_checksum(cmd)
    print(cmd)
    com.write(cmd)

def set_angle(id, target, current):
    begintime = time.time_ns()
    while True:
        step = (target - current)/2
        print(f'Turn {step} digree')
        move_servo(id, current+step, 50)
        current += step
        print(f'Current:{current} , Target:{target}')
        if abs(step) < 3:
            break
        time.sleep(0.05)
        #print("Continue...")
    endtime = time.time_ns()
    print("Total time: %f"%((endtime - begintime)/1000000))

servo_on(1)
servo_on(2)
servo_on(3)
servo_on(4)
servo_on(5)
servo_on(6)
move_servo(1, 0, 1000)
move_servo(2, 120, 1000)
move_servo(3, 40, 1000)  #40
move_servo(4, 00, 1000)
move_servo(5, 45, 1000)
move_servo(6, 90, 1000)
exit()
time.sleep(5)

thread1 = Thread(target=set_angle, args=(2, 50, 120,))
thread1.start()
thread2 = Thread(target=set_angle, args=(3, 80, 40,))
thread2.start()
thread3 = Thread(target=set_angle, args=(6, 180, 90,))
thread3.start()

#thread1.join()
#thread2.join()
#thread3.join()

#set_angle(2, 50, 120)
#set_angle(3, 80, 40)
#set_angle(6, 180, 90)



#pos_read_cmd = b'\x02\x03\x1c'
#pos_read_cmd = append_checksum(pos_read_cmd)
#com.write(pos_read_cmd)

#time.sleep(2)
#servo_off(1)
#servo_off(2)
#servo_off(3)
#servo_off(4)
#servo_off(5)
#servo_off(6)


#com.write(load_unload_write)
#com.write(move_time_write_cmd)