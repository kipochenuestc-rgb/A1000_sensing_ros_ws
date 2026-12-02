#!/usr/bin/env python3
"""Stop the A1000 recorder, sensors, and remaining local ROS 2 processes."""
import os
from pathlib import Path
import signal
import subprocess
import time


def ros_processes():
    result = {}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            args = (proc / 'cmdline').read_bytes().split(b'\0')
            if not args[0]:
                continue
            launch = any(arg.endswith(b'/ros2') and args[i+1:i+2] == [b'launch']
                         for i, arg in enumerate(args))
            daemon = b'--name' in args and b'ros2-daemon' in args
            if launch or daemon or b'/librcl.so' in (proc / 'maps').read_bytes():
                # Field 22 is the process start time; distinguish reused PIDs.
                start = (proc / 'stat').read_text().rsplit(')', 1)[1].split()[19]
                result[int(proc.name)] = start
        except (FileNotFoundError, ProcessLookupError):
            continue
    return result


def stop_remaining(sig, grace):
    targets = ros_processes()
    for pid, start in targets.items():
        try:
            stat = Path(f'/proc/{pid}/stat').read_text()
            if stat.rsplit(')', 1)[1].split()[19] == start:
                print(f'{sig.name} -> PID {pid}', flush=True)
                os.kill(pid, sig)
        except (FileNotFoundError, ProcessLookupError):
            pass
    deadline = time.monotonic() + grace
    while targets and time.monotonic() < deadline:
        time.sleep(0.5)
        current = ros_processes()
        targets = {p: s for p, s in targets.items() if current.get(p) == s}


if __name__ == '__main__':
    if os.geteuid() != 0:
        raise SystemExit('Run as root on bst.')
    for unit in ('hasco-native-recorder.service', 'hasco-native-sensors.service'):
        state = subprocess.check_output(
            ['systemctl', 'show', '-p', 'ActiveState', '--value', unit], text=True).strip()
        if state not in ('inactive', 'failed'):
            print(f'Stopping {unit}', flush=True)
            subprocess.run(['systemctl', 'stop', unit], check=True)
    stop_remaining(signal.SIGINT, 12)
    stop_remaining(signal.SIGTERM, 5)
    remaining = ros_processes()
    if remaining:
        raise SystemExit(f'ROS processes still running: {sorted(remaining)}')
    print('No local ROS 2 processes detected.')
