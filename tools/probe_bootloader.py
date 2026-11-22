"""Probe COM30 for an STM32 UART bootloader, trying several DTR/RTS wirings.

Harmless: it only opens the port, toggles DTR/RTS, sends 0x7F and listens.
"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM30"
BAUD = 115200

COMBOS = [
    # (name, reset_line, boot0_line, reset_active_high, boot0_active_low)
    ("DTR=reset(low) RTS=boot0(high)", "dtr", "rts", False, False),
    ("RTS=reset(low) DTR=boot0(high)  [swap]", "rts", "dtr", False, False),
    ("DTR=reset(high) RTS=boot0(high)", "dtr", "rts", True, False),
    ("RTS=reset(high) DTR=boot0(high)", "rts", "dtr", True, False),
    ("DTR=reset(low) RTS=boot0(low)", "dtr", "rts", False, True),
    ("RTS=reset(low) DTR=boot0(low)", "rts", "dtr", False, True),
]


def sync_once(ser, tries=3):
    for _ in range(tries):
        ser.reset_input_buffer()
        ser.write(bytes([0x7F]))
        ser.flush()
        t0 = time.time()
        while time.time() - t0 < 0.4:
            b = ser.read(1)
            if b == b"\x79":
                return True
        time.sleep(0.05)
    return False


def set_line(ser, line, level):
    if line == "dtr":
        ser.dtr = level
    else:
        ser.rts = level


def main():
    print(f"Probing {PORT} @ {BAUD} 8E1 ...")
    found = None
    for name, reset_line, boot0_line, rst_high, boot0_low in COMBOS:
        try:
            ser = serial.Serial(PORT, BAUD, bytesize=8, parity="E", stopbits=1, timeout=0.05)
        except Exception as exc:  # noqa: BLE001
            print(f"[!] cannot open {PORT}: {exc}")
            return 2
        with ser:
            # boot0 asserted, then reset pulse, then release
            set_line(ser, boot0_line, 0 if boot0_low else 1)
            time.sleep(0.05)
            set_line(ser, reset_line, 1 if rst_high else 0)
            time.sleep(0.1)
            set_line(ser, reset_line, 0 if rst_high else 1)
            time.sleep(0.2)
            if sync_once(ser):
                print(f"[OK] bootloader answered with: {name}")
                found = name
                break
            print(f"[--] no answer: {name}")
    if not found:
        print("\nNo bootloader response. Either:")
        print("  - BOOT0 is not pulled to 3.3V (or the jumper is not set) and the board was not reset, or")
        print("  - the CH340 is not wired to USART1 (PA9/PA10), or")
        print("  - the board is not powered / the port is not the board.")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
