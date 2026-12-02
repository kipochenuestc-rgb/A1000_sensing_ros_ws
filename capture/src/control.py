"""Capture command entry: service management and live sensor checks."""
import argparse
import datetime
import fcntl
import json
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path
from topic_names import SENSING_NAMESPACE, topic as sensor_topic
from recording import (
    ROOT, HERE, RUNTIME, SENSORS, RECORDER, TOPICS, REQUIRED_TOPICS,
    config, storage, write_json, recorder_binary, record_run,
)

def run(args, **kwargs):
    return subprocess.run(list(map(str, args)), check=True, **kwargs)

def active(unit):
    return subprocess.run(['systemctl', 'is-active', '--quiet', unit]).returncode == 0

def unit_start(unit, args, clock=False):
    opts = ['systemd-run', '--collect', '--unit', unit, '-p', 'KillSignal=SIGINT', '-p', 'KillMode=mixed', '-p', 'TimeoutStopSec=180', '-p', 'WorkingDirectory=' + str(ROOT / 'catkin_ws')]
    if clock:
        opts += ['-p', 'CapabilityBoundingSet=~CAP_SYS_TIME']
    run(opts + args)

def conflict_check():
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            exe = Path(os.readlink(proc / 'exe')).name
            cmd = (proc / 'cmdline').read_bytes().replace(b'\x00', b' ').decode(errors='replace')
        except (OSError, PermissionError):
            continue
        if exe in ('himu_service', 'lidar_service_4lidars', 'data_cam_node') or 'ros2_ntrip_client.py run ' in cmd:
            found.append(int(proc.name))
    if found:
        raise RuntimeError('其他入口仍有传感器或 NTRIP 进程，请先正常停止；PID=' + str(found))
    lock = ROOT / 'ntrip_client/ntrip.lock'
    with lock.open('a') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('旧 NTRIP 客户端仍持有共享锁')

def latest_session():
    p = RUNTIME / 'latest_session.txt'
    if not p.exists():
        raise RuntimeError('尚未由本入口创建录包')
    return Path(p.read_text().strip())

def probe(seconds):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    rclpy.init()
    node = rclpy.create_node('hasco_native_capture_check', namespace=SENSING_NAMESPACE)
    counts = {t: 0 for t in TOPICS}
    latest = {}
    errors = {}
    subscriptions = []

    def callback(topic, msg):
        counts[topic] += 1
        if topic == sensor_topic('/point_cloud_hasco_4lidars'):
            latest[topic] = {'frame_id': msg.header.frame_id, 'points': msg.width * msg.height, 'bytes': len(msg.data)}
            if len(msg.data) != msg.row_step * msg.height:
                errors[topic] = 'data 长度与 row_step*height 不匹配'
        elif topic == sensor_topic('/Data_Cam_Global'):
            latest[topic] = {'encoding': msg.encoding, 'width': msg.width, 'height': msg.height, 'bytes': len(msg.data)}
        elif topic == sensor_topic('/odom'):
            latest[topic] = {'parent': msg.header.frame_id, 'child': msg.child_frame_id}
        elif topic == sensor_topic('/Data_IMU'):
            latest[topic] = {'frame_id': msg.header.frame_id, 'header_unix_s': msg.header.stamp.sec + msg.header.stamp.nanosec / 1000000000.0}
        elif topic == sensor_topic('/gnss/fix_fixed'):
            latest[topic] = {'latitude': msg.latitude, 'longitude': msg.longitude}
        else:
            latest[topic] = {'transforms': len(msg.transforms)}
    for (topic, typ) in TOPICS.items():
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE if topic == '/tf_static' else ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL if topic == '/tf_static' else DurabilityPolicy.VOLATILE)
        subscriptions.append(node.create_subscription(get_message(typ), topic, lambda m, t=topic: callback(t, m), qos))
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    required = REQUIRED_TOPICS
    return {'seconds': seconds, 'messages': counts, 'latest': latest, 'errors': errors, 'missing_required': [t for t in required if not counts[t]], 'fixed_solution_note': '固定解为可选输出；0 条表示本次检查未收到固定解'}

def main():
    parser = argparse.ArgumentParser(description='厂家驱动采集：域 0；不启动或停止底盘')
    parser.add_argument('action', choices=['start', 'stop', 'status', 'nodes', 'check', 'record-start', 'record-stop', 'record-status', 'sensors-run', 'record-run'])
    parser.add_argument('--seconds', type=float, default=0)
    parser.add_argument('--session', type=Path)
    args = parser.parse_args()
    RUNTIME.mkdir(exist_ok=True)
    if args.seconds < 0:
        raise RuntimeError('seconds 不能为负')
    if args.action == 'sensors-run':
        os.execvp('ros2', ['ros2', 'launch', str(HERE / 'launch/sensors.launch.py')])
    if args.action == 'record-run':
        return record_run(args.session, args.seconds)
    if args.action == 'check':
        print(json.dumps(probe(args.seconds or 10), ensure_ascii=False, indent=2))
        return
    if args.action == 'nodes':
        run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '3'])
        return
    if args.action == 'start':
        if active(SENSORS):
            print('本入口传感器已运行。')
            return
        conflict_check()
        unit_start(SENSORS, ['/bin/bash', ROOT / 'capture.sh', 'sensors-run'], clock=True)
        for _ in range(6):
            time.sleep(1)
            if not active(SENSORS):
                raise RuntimeError('采集服务启动后退出，请执行 journalctl -u hasco-native-sensors.service -n 80 --no-pager 查看原因')
        print('已提交启动：厂家雷达、相机、IMU 差分接口、NTRIP 和 TF。用 check 检查实际数据。')
        return
    if args.action == 'record-start':
        if active(RECORDER):
            raise RuntimeError('本入口已在录制')
        recorder_binary()
        cfg = config()
        disk = storage(cfg, True)
        if not active(SENSORS):
            raise RuntimeError('请先执行 start')
        check = probe(5)
        if check['missing_required'] or check['errors']:
            raise RuntimeError('录包前检查不通过：' + json.dumps(check, ensure_ascii=False))
        name = 'session_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6]
        session = Path(cfg['record_root']) / name
        session.mkdir()
        write_json(session / 'record_config.json', cfg)
        write_json(session / 'preflight.json', check)
        import shutil
        shutil.copytree(ROOT / 'calibration', session / 'calibration')
        write_json(session / 'status.json', {'state': 'starting', 'session': str(session)})
        (RUNTIME / 'latest_session.txt').write_text(str(session) + '\n')
        unit_start(RECORDER, ['/bin/bash', ROOT / 'capture.sh', 'record-run', '--session', session, '--seconds', str(args.seconds)])
        print('录包位置：' + str(session))
        print('相机与拼接点云按 ' + str(cfg.get('frame_group_hz', 6.5)) + ' Hz 配对保存；其他话题原频率，固定解未产生时仍会录制其余话题。')
        return
    if args.action in ('record-stop', 'stop'):
        was_recording = active(RECORDER)
        if was_recording:
            run(['systemctl', 'stop', RECORDER])
        if args.action == 'stop':
            was_sensing = active(SENSORS)
            if was_sensing:
                run(['systemctl', 'stop', SENSORS])
            print('已停止传感器服务。' if was_sensing else '传感器服务当前未运行。')
        print('已停止本次录包；用 record-status 查看结果。' if was_recording else '当前没有运行中的录包。')
        return
    if args.action == 'record-status':
        print((latest_session() / 'status.json').read_text())
        return
    if args.action == 'status':
        print(json.dumps({'sensors_running': active(SENSORS), 'recording': active(RECORDER), 'config': config()}, ensure_ascii=False, indent=2))
        for unit in (SENSORS, RECORDER):
            subprocess.run(['systemctl', 'show', unit, '-p', 'Id', '-p', 'ActiveState', '-p', 'MainPID'])

if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, subprocess.CalledProcessError, KeyError, FileNotFoundError) as e:
        print('错误：' + str(e), file=sys.stderr)
        sys.exit(1)
