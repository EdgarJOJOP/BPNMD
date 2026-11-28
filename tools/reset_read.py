"""复位 ESP32-S3（通过 DTR/RTS 序列）并读取串口日志。

用法: python reset_read.py COM3 25 [pattern]
"""
import re
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else 'COM3'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
pattern = sys.argv[3] if len(sys.argv) > 3 else None

ser = serial.Serial(port, 115200, timeout=0.2)
# ESP32-S3 USB-Serial/JTAG: RTS -> EN(reset), DTR -> BOOT(GPIO0)
ser.setDTR(False)
ser.setRTS(True)
time.sleep(0.15)
ser.setRTS(False)
time.sleep(0.05)

print('reset issued on %s, reading %.1fs' % (port, secs))
t0 = time.time()
buf = []
while time.time() - t0 < secs:
    chunk = ser.read(4096)
    if chunk:
        buf.append(chunk)
ser.close()
text = b''.join(buf).decode('utf-8', errors='replace')

if pattern:
    rx = re.compile(pattern)
    for line in text.splitlines():
        if rx.search(line):
            print(line)
else:
    sys.stdout.write(text)
