#!/usr/bin/env python3
"""
Quick test script to verify ESP32 serial communication
Run this to check if commands are reaching the ESP32 and servos are responding
"""
import serial
import time
import json

def test_serial(port='/dev/ttyUSB0', baud=115200):
    print(f"Connecting to {port} at {baud} baud...")
    try:
        ser = serial.Serial(port, baud, timeout=1)
        time.sleep(2)  # Wait for ESP32 to initialize
        
        # Flush buffers
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        
        # Test 1: Enable outputs
        print("\n=== Test 1: Enable outputs ===")
        cmd = '{"cmd":"enable","state":true}\n'
        ser.write(cmd.encode())
        print(f"Sent: {cmd.strip()}")
        time.sleep(0.5)
        response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
        print(f"Response: {response.strip()}")
        
        # Test 2: Request status
        print("\n=== Test 2: Request status ===")
        cmd = '{"cmd":"status"}\n'
        ser.write(cmd.encode())
        print(f"Sent: {cmd.strip()}")
        time.sleep(0.5)
        response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
        print(f"Response: {response.strip()}")
        
        # Test 3: Move servo 0 to 45 degrees
        print("\n=== Test 3: Move servo 0 to 45 degrees ===")
        cmd = '{"cmd":"set","servo":0,"angle":45}\n'
        ser.write(cmd.encode())
        print(f"Sent: {cmd.strip()}")
        print("Watch servo 0 - it should move!")
        time.sleep(1)
        response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
        print(f"Response: {response.strip()}")
        
        # Test 4: Move servo 0 to 135 degrees
        print("\n=== Test 4: Move servo 0 to 135 degrees ===")
        cmd = '{"cmd":"set","servo":0,"angle":135}\n'
        ser.write(cmd.encode())
        print(f"Sent: {cmd.strip()}")
        print("Watch servo 0 - it should move back!")
        time.sleep(1)
        response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
        print(f"Response: {response.strip()}")
        
        # Test 5: Center all servos
        print("\n=== Test 5: Center all servos ===")
        cmd = '{"cmd":"center"}\n'
        ser.write(cmd.encode())
        print(f"Sent: {cmd.strip()}")
        print("Watch all servos - they should move to center (90 degrees)")
        time.sleep(2)
        response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
        print(f"Response: {response.strip()}")
        
        ser.close()
        print("\n=== Test complete ===")
        print("If servos didn't move:")
        print("1. Check power supply - servos need adequate current")
        print("2. Check ESP32 is powered")
        print("3. Check serial connection")
        print("4. Check servos are properly connected to PCA9685")
        
    except serial.SerialException as e:
        print(f"ERROR: Serial port error: {e}")
        print("Make sure:")
        print("1. ESP32 is connected")
        print("2. Port is correct (check with: ls -l /dev/ttyUSB*)")
        print("3. No other program is using the port")
    except Exception as e:
        print(f"ERROR: {e}")

if __name__ == '__main__':
    import sys
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    test_serial(port)






