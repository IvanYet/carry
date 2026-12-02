import serial
import sys
import select
import time

PORT = (
    "/dev/serial/by-id/"
    "usb-Espressif_USB_JTAG_serial_debug_unit_"
    "50:78:7D:17:3B:84-if00"
)

ser = serial.Serial()
ser.port = PORT
ser.baudrate = 115200
ser.timeout = 0.02
ser.dtr = False
ser.rts = False
ser.exclusive = True
ser.open()

print("ESP32 MANUAL SERIAL CONSOLE")
print("Enter firmware commands below.")
print("Ctrl+C to exit.")
print("")

buffer = b""
last_j = 0

try:
    while True:

        data = ser.read(ser.in_waiting or 1)

        if data:
            buffer += data

            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                line = raw.decode("utf-8", errors="ignore").strip()

                if line.startswith("J "):
                    now = time.monotonic()
                    if now - last_j >= 0.25:
                        print(line, flush=True)
                        last_j = now
                elif line:
                    print(line, flush=True)

        ready, _, _ = select.select(
            [sys.stdin], [], [], 0.01
        )

        if ready:
            command = sys.stdin.readline().strip()

            if command:
                ser.write((command + "\n").encode())
                ser.flush()
                print("[SENT]", command, flush=True)

except KeyboardInterrupt:
    pass

finally:
    ser.close()
    print("\nSerial console closed.")

