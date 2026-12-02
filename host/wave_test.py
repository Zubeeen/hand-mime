"""
wave_test.py - Milestone 6 test for the Hand Mime robot hand.

Sends finger positions to the STM32 over USB serial, 30 times a second,
making the fingers ripple open and closed in a wave.

Packet (8 bytes):  0xAA 0x55 thumb index middle ring pinky checksum
  - each finger: 0 (open) .. 100 (closed)
  - checksum: sum of the 5 finger bytes, mod 256

Run:   python3 wave_test.py            (finds the board automatically)
  or   python3 wave_test.py /dev/tty.usbmodemXXXX
Stop:  Ctrl+C   (the board should print "link lost")

Close any `screen` session first - only one program can use the port at a time.
"""

import glob
import math
import sys
import time

import serial  # pip install pyserial

SEND_HZ = 30          # packets per second
WAVE_HZ = 0.4         # how fast the wave moves (cycles per second)
PHASE_STEP = 0.7      # delay between neighbouring fingers (radians)


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = (glob.glob("/dev/hand-mime") + sorted(glob.glob("/dev/ttyACM*"))
             + glob.glob("/dev/tty.usbmodem*"))   # Jetson/Linux first, then Mac
    if not ports:
        sys.exit("No serial port found. Is the Feather plugged in?")
    return ports[0]


def make_packet(pcts):
    """pcts: list of 5 numbers 0..100 -> 8-byte packet."""
    data = bytes(int(max(0, min(100, round(p)))) for p in pcts)
    checksum = sum(data) & 0xFF
    return b"\xAA\x55" + data + bytes([checksum])


def main():
    port = find_port()
    ser = serial.Serial(port, 115200, timeout=0)
    print(f"Connected to {port}. Sending {SEND_HZ} packets/s. Ctrl+C to stop.\n")

    period = 1.0 / SEND_HZ
    t0 = time.time()
    next_send = t0
    try:
        while True:
            t = time.time() - t0
            # Each finger follows a sine wave, slightly behind the previous one
            pcts = [50 + 50 * math.sin(2 * math.pi * WAVE_HZ * t - i * PHASE_STEP)
                    for i in range(5)]
            ser.write(make_packet(pcts))

            # Show whatever the board prints (link up, pkts/s, ...)
            incoming = ser.read(512)
            if incoming:
                print(incoming.decode(errors="ignore"), end="", flush=True)

            next_send += period
            time.sleep(max(0, next_send - time.time()))
    except KeyboardInterrupt:
        print("\nStopped. Watching for 'link lost' for 1 second...")
        time.sleep(1.0)
        incoming = ser.read(512)
        if incoming:
            print(incoming.decode(errors="ignore"), end="")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
