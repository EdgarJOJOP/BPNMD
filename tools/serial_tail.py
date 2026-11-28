"""持续抓串口日志，文件只保留最近的一段，避免历史越攒越大。

用法：
    python serial_tail.py COM3 [最大字节数]
默认写 D:\\kicad\\deepseek\\bps3\\bpnmd_log.txt，超过上限就只保留后半段（最近内容）。

Ctrl+C 退出。退出时会打印本次保留的字节数与行数。
"""
import os
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM3'
MAX_BYTES = int(sys.argv[2]) if len(sys.argv) > 2 else 64 * 1024
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'bpnmd_log.txt')

KEEP_TAIL = MAX_BYTES // 2      # 截断后保留的最后部分


def trim():
    """文件超过上限时，只保留最后 KEEP_TAIL 字节（对齐到换行）。"""
    try:
        if os.path.getsize(PATH) <= MAX_BYTES:
            return
    except OSError:
        return
    with open(PATH, 'rb') as f:
        data = f.read()
    tail = data[-KEEP_TAIL:]
    nl = tail.find(b'\n')
    if nl >= 0:
        tail = tail[nl + 1:]
    with open(PATH, 'wb') as f:
        f.write(tail)


def main():
    ser = serial.Serial(PORT, 115200, timeout=0.2)
    print('logging %s -> %s (max %d bytes, keep last %d)' % (PORT, PATH, MAX_BYTES, KEEP_TAIL))
    total = 0
    last_trim = time.time()
    try:
        while True:
            chunk = ser.read(4096)
            if chunk:
                with open(PATH, 'ab') as f:
                    f.write(chunk)
                total += len(chunk)
                sys.stdout.write(chunk.decode('utf-8', errors='replace'))
                sys.stdout.flush()
            if time.time() - last_trim > 5:
                trim()
                last_trim = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        trim()
        ser.close()
        size = os.path.getsize(PATH) if os.path.exists(PATH) else 0
        print('\n--- received %d bytes this session, file now %d bytes ---' % (total, size))


if __name__ == '__main__':
    main()
