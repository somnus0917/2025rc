import serial

try:
    ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=1)
    print("串口打开成功")
    ser.close()
except Exception as e:
    print("串口打开失败:", e)
