from machine import UART, FPIOA
import time

# ===== 串口配置 =====
BAUDRATE = 115200
UART_TX_PIN = 50          # UART3 TX
UART_RX_PIN = 51          # UART3 RX

# ===== FPIOA 映射 =====
fpioa = FPIOA()
fpioa.set_function(UART_TX_PIN, FPIOA.UART3_TXD, oe=1)
fpioa.set_function(UART_RX_PIN, FPIOA.UART3_RXD, ie=1)

# ===== UART 初始化 =====
u1 = UART(
    UART.UART3,
    baudrate=BAUDRATE,
    bits=UART.EIGHTBITS,
    parity=UART.PARITY_NONE,
    stop=UART.STOPBITS_ONE
)

# ===== 缓冲区 =====
buf = b""

try:
    while True:
        #read()：读取所有可用字节
        r = u1.read()
        if r:
            buf += r
            print("received:", r.decode())

        #readline()：读取一整行数据（以 \n 结尾）
        r_line = u1.readline()
        if r_line:
            print("readline() received:", r_line.decode().strip())

        #readinto()：写入已有 bytearray
        b_array = bytearray(8)
        r_len = u1.readinto(b_array)
        if r_len:
            print("readinto() received:", b_array[:r_len])

        # 累积的字节连起来显示（直到遇到换行符）
        if b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            cmd = line.decode(errors="ignore").strip()
            print("Buffered command:", cmd)

        # 定时发送测试消息
        u1.write(b"UART3 test\r\n")
        time.sleep(0.5)

except KeyboardInterrupt:
    print("\nProgram stopped by user.")

finally:
    u1.deinit()
    print("Cleanup complete.")
