#!/usr/bin/env python3
"""Hold J401 CAN1 IRQ PY.04 as an input; never drives an output value."""
import argparse
import ctypes
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=0, help='0 keeps running until stopped')
    parser.add_argument('--log', type=Path)
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()
    if args.seconds < 0:
        parser.error('seconds must not be negative')
    chip_name, offset = subprocess.check_output(['gpiofind', 'PY.04'], text=True).split()
    if (chip_name, int(offset)) != ('gpiochip0', 126):
        raise SystemExit('Unexpected J401 IRQ GPIO mapping; no line requested.')
    lib = ctypes.CDLL('libgpiod.so.2', use_errno=True)
    lib.gpiod_chip_open_by_name.argtypes = [ctypes.c_char_p]
    lib.gpiod_chip_open_by_name.restype = ctypes.c_void_p
    lib.gpiod_chip_get_line.argtypes = [ctypes.c_void_p, ctypes.c_uint]
    lib.gpiod_chip_get_line.restype = ctypes.c_void_p
    lib.gpiod_line_request_input.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.gpiod_line_request_input.restype = ctypes.c_int
    lib.gpiod_line_get_value.argtypes = [ctypes.c_void_p]
    lib.gpiod_line_get_value.restype = ctypes.c_int
    lib.gpiod_line_release.argtypes = [ctypes.c_void_p]
    lib.gpiod_chip_close.argtypes = [ctypes.c_void_p]
    chip = lib.gpiod_chip_open_by_name(chip_name.encode())
    if not chip:
        raise OSError(ctypes.get_errno(), 'cannot open GPIO chip')
    requested = False
    stream = None
    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        line = lib.gpiod_chip_get_line(chip, int(offset))
        if not line:
            raise OSError(ctypes.get_errno(), 'cannot get IRQ line')
        if lib.gpiod_line_request_input(line, b'masterarm-can1-irq-input') < 0:
            raise OSError(ctypes.get_errno(), 'cannot request IRQ as input')
        requested = True
        if args.log:
            stream = args.log.open('a', buffering=1)
        print('PY.04 held as INPUT; no output voltage driven.', flush=True)
        notify_address = os.environ.get('NOTIFY_SOCKET')
        if notify_address:
            if notify_address.startswith('@'):
                notify_address = '\0'+notify_address[1:]
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notification:
                notification.sendto(b'READY=1', notify_address)
        started = time.monotonic()
        previous = None
        while running and (not args.seconds or time.monotonic()-started < args.seconds):
            value = lib.gpiod_line_get_value(line)
            if value < 0:
                raise OSError(ctypes.get_errno(), 'cannot read IRQ input')
            record = json.dumps({'elapsed_s': time.monotonic()-started, 'irq_level': value})
            if stream:
                stream.write(record+'\n')
            if value != previous and not args.quiet:
                print(record, flush=True)
            previous = value
            time.sleep(.1)
    finally:
        if requested:
            lib.gpiod_line_release(line)
        lib.gpiod_chip_close(chip)
        if stream:
            stream.close()


if __name__ == '__main__':
    main()
