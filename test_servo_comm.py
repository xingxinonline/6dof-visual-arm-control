import serial
import time
import struct

def calculate_checksum(data):
    checksum = 0
    for b in data:
        checksum += b
    return (~checksum) & 0xFF

def send_command(ser, servo_id, cmd_value, params=None):
    if params is None:
        params = []
    
    # Length = Parameters count + 3
    length = len(params) + 3
    
    # Construct packet content for checksum: ID + Length + Cmd + Params
    packet_content = [servo_id, length, cmd_value] + params
    
    checksum = calculate_checksum(packet_content)
    
    # Full packet: 55 55 + content + checksum
    full_packet = bytes([0x55, 0x55]) + bytes(packet_content) + bytes([checksum])
    
    # Clear input buffer before sending to ensure we align with echo
    ser.reset_input_buffer()
    
    print(f"Sending: {full_packet.hex().upper()}")
    ser.write(full_packet)
    
    # Because RX and TX are connected, we expect to receive the sent packet back as echo.
    # We read it back to clear it from the buffer.
    echo = ser.read(len(full_packet))
    print(f"Echo:    {echo.hex().upper()}")
    
    if echo != full_packet:
        print("Warning: Echo does not match sent packet!")

def read_response(ser):
    # Read header 55 55
    # We might need to read byte by byte to find sync
    start_time = time.time()
    header = b''
    while time.time() - start_time < 0.5: # 500ms timeout
        if ser.in_waiting > 0:
            b = ser.read(1)
            if b == b'\x55':
                header += b
                if len(header) == 2:
                    break
            else:
                # Reset if we get non-55 byte and haven't found full header
                if len(header) == 1:
                    header = b''
        else:
            time.sleep(0.001)
            
    if len(header) != 2:
        print("Timeout waiting for response header")
        return None

    # Read ID (1 byte)
    servo_id_bytes = ser.read(1)
    if len(servo_id_bytes) != 1: return None
    servo_id = servo_id_bytes[0]
    
    # Read Length (1 byte)
    length_bytes = ser.read(1)
    if len(length_bytes) != 1: return None
    length = length_bytes[0]
    
    # Length includes Cmd(1) + Params(N) + Checksum(1)
    # So remaining bytes = Length - 2 (for Cmd and Params) + 1 (Checksum) ? No.
    # Packet structure: 55 55 ID Length Cmd P1..Pn Checksum
    # Length value = N + 3 (Cmd + Params + Checksum + ID? No)
    # Let's stick to the logic: Length is the number of bytes following the Length byte? No.
    # Documentation says: "Length 3" for Read Pos (Cmd 28). Packet: ID 03 1C Checksum.
    # Bytes after Length byte: 1C (Cmd), Checksum. Total 2 bytes.
    # So Bytes to read = Length - 1.
    
    remaining_len = length - 1
    data = ser.read(remaining_len)
    if len(data) != remaining_len:
        print(f"Timeout waiting for data. Expected {remaining_len}, got {len(data)}")
        return None
        
    cmd = data[0]
    params = data[1:-1]
    received_checksum = data[-1]
    
    # Verify checksum
    # Checksum is calculated on ID + Length + Cmd + Params
    content_to_check = bytes([servo_id, length]) + data[:-1]
    calc_checksum = calculate_checksum(content_to_check)
    
    if calc_checksum != received_checksum:
        print(f"Checksum error! Calc: {calc_checksum:02X}, Recv: {received_checksum:02X}")
        return None
        
    return {
        "id": servo_id,
        "cmd": cmd,
        "params": params
    }

def test_servo(ser, servo_id):
    print(f"\n--- Testing Servo ID {servo_id} ---")
    
    # 1. Read Position (Cmd 28)
    # SERVO_POS_READ = 28
    print(f"Reading Position for ID {servo_id}...")
    send_command(ser, servo_id, 28)
    response = read_response(ser)
    if response:
        # Params: Low, High (Signed Short)
        if len(response['params']) == 2:
            pos = struct.unpack('<h', response['params'])[0]
            print(f"Position: {pos}")
        else:
            print(f"Unexpected params length: {len(response['params'])}")
    else:
        print("No response for Position Read")

    time.sleep(0.05)

    # 2. Read Voltage (Cmd 27)
    # SERVO_VIN_READ = 27
    print(f"Reading Voltage for ID {servo_id}...")
    send_command(ser, servo_id, 27)
    response = read_response(ser)
    if response:
        # Params: Low, High (Unsigned Short)
        if len(response['params']) == 2:
            vin = struct.unpack('<H', response['params'])[0]
            print(f"Voltage: {vin} mV")
        else:
            print(f"Unexpected params length: {len(response['params'])}")
    else:
        print("No response for Voltage Read")

if __name__ == "__main__":
    try:
        # Configure serial port
        # Note: timeout is important for read()
        # write_timeout is added to prevent blocking indefinitely
        ser = serial.Serial("COM3", 115200, timeout=0.1, write_timeout=1.0)
        print("Opened COM3")
        
        # Test ID 2 to 6 (Skipping 1 as per user info, but let's scan all just in case)
        # User said 1 is not connected, so we expect timeout there.
        print("Scanning servos 1-6...")
        for i in range(1, 7):
            test_servo(ser, i)
            # Small delay between servos
            time.sleep(0.1)
            
        ser.close()
    except Exception as e:
        print(f"Error: {e}")
