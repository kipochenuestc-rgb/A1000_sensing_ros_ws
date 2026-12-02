"""Native recording configuration, storage checks, execution and final statistics."""
import fcntl
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
import yaml
from topic_names import topic

ROOT = Path(__file__).resolve().parents[2]
HERE = ROOT / 'capture'
CONFIG = HERE / 'config'
RUNTIME = HERE / 'runtime'
SENSORS = 'hasco-native-sensors.service'
RECORDER = 'hasco-native-recorder.service'
TOPIC_CONFIG = json.loads((CONFIG / 'topics.json').read_text())
TOPICS = TOPIC_CONFIG['topics']
REQUIRED_TOPICS = TOPIC_CONFIG['required']
if not set(REQUIRED_TOPICS) <= set(TOPICS):
    raise ValueError('Required topics must be present in topics.json')

def write_json(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temp.replace(path)

def config():
    return json.loads((CONFIG / 'config.json').read_text())

def storage(cfg, create=False):
    path = Path(cfg['record_root'])
    if not path.is_absolute():
        raise RuntimeError('record_root 必须是绝对路径')
    existing = path
    while not existing.exists():
        existing = existing.parent
    existing = existing.resolve()
    result = json.loads(subprocess.check_output(['findmnt', '-J', '-T', str(existing), '-o', 'SOURCE,TARGET'], text=True))
    fs = result['filesystems'][0]
    source = fs['source'].split('[')[0]
    disk_uuid = subprocess.check_output(['blkid', '-s', 'UUID', '-o', 'value', source], text=True).strip()
    if disk_uuid != cfg['storage_uuid']:
        raise RuntimeError('录包路径没有挂载预期硬盘；拒绝写入。实际 UUID=' + disk_uuid)
    free = os.statvfs(existing)
    free_gib = free.f_bavail * free.f_frsize / 2 ** 30
    if free_gib < float(cfg['minimum_free_gib']):
        raise RuntimeError('硬盘可用空间低于保留值')
    if create:
        path.mkdir(parents=True, exist_ok=True)
    return {'record_root': str(path), 'mount': fs['target'], 'uuid': disk_uuid, 'free_gib': round(free_gib, 2)}

def recorder_binary():
    import hashlib
    root = HERE / 'async_recorder'
    binary = root / 'recorder/bin/async_recorder'
    report = json.loads((binary.parent / 'build.json').read_text())
    if report.get('implementation') != 'native_grouped_pair_v1':
        raise RuntimeError('两话题成组录制后端尚未编译完成')
    if hashlib.sha256(binary.read_bytes()).hexdigest() != report['binary_sha256']:
        raise RuntimeError('录制后端二进制校验不通过')
    for (name, digest) in report['source_manifest'].items():
        if hashlib.sha256((root / name).read_bytes()).hexdigest() != digest:
            raise RuntimeError('录制后端源码与构建记录不一致：' + name)
    return (binary, report)

def topic_type(name):
    try:
        return TOPICS[name]
    except KeyError:
        raise ValueError('No configured recording type for ' + name) from None

def prepare(session, names, qos):
    session = Path(session)
    if len(names) != len(set(names)):
        raise ValueError('Duplicate recording topics')
    config = {'bag_uri': str(session / 'bag'), 'stats_file': str(session / 'receiver_stats.json'), 'storage_config_uri': str(session / 'mcap_storage.yaml'), 'split_bytes': 1024 ** 3, 'queue_bytes': 1024 * 1024 ** 2, 'executor_threads': 2, 'group_interval_ns': 153846154, 'topics': [{'name': name, 'type': topic_type(name), 'qos': qos.get(name, {'history': 'keep_last', 'depth': 200, 'reliability': 'best_effort', 'durability': 'volatile'})} for name in names]}
    config['grouped_topics'] = [topic('/point_cloud_hasco_4lidars'), topic('/Data_Cam_Global')]
    config['raw_imu_topic'] = topic('/Data_IMU')
    config['watchdog_topics'] = [t for t in REQUIRED_TOPICS if t not in ('/tf', '/tf_static')]
    (session / 'recorder_config.json').write_text(json.dumps(config, indent=2) + '\n')
    return config

def summarize(session):
    import yaml
    session = Path(session)
    path = session / 'receiver_stats.json'
    if not path.is_file():
        return {'warnings': ['Native receiver statistics missing']}
    report = json.loads(path.read_text())
    warnings = []
    if report.get('state') != 'closed' or not report.get('all_accepted_written'):
        warnings.append('Receiver did not finish writing all accepted messages')
    if report.get('error'):
        warnings.append(report['error'])
    if report.get('disk_error'):
        warnings.append(report['disk_error'])
    if report.get('queue_dropped_messages'):
        warnings.append('Receive queue overflow: ' + str(report['queue_dropped_messages']))
    if report.get('dds_reported_lost_messages'):
        warnings.append('DDS reported lost messages: ' + str(report['dds_reported_lost_messages']))
    metadata = session / 'bag/metadata.yaml'
    match = False
    if metadata.is_file():
        info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
        counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
        match = all((counts.get(t, 0) == c['written'] for (t, c) in report['topics'].items())) and info['message_count'] == report['written_messages']
    if not match:
        warnings.append('Receiver written counts differ from bag metadata')
    return {key: report.get(key) for key in ('implementation', 'received_messages', 'accepted_messages', 'written_messages', 'queue_dropped_messages', 'dds_reported_lost_messages', 'peak_queue_bytes', 'maximum_write_s', 'disk_peak_queue_bytes', 'disk_written_bytes', 'all_accepted_written', 'frame_groups', 'rate_policy_excluded_messages', 'unmatched_or_boundary_messages', 'duplicate_header_excluded_messages')} | {'metadata_counts_match': match, 'warnings': warnings}

def record_run(session, seconds):
    cfg = json.loads((session / 'record_config.json').read_text())
    state = {'session': str(session), 'topics_requested': list(TOPICS), 'started_unix_s': time.time(), 'state': 'starting', 'requested_duration_s': seconds, 'clock_policy': '原始 CDR 与 header 不变；bag 时间为域控接收时间。相机与厂家拼接按原始 header 配对选帧，不声称硬件触发同步或运动补偿。'}
    status = session / 'status.json'
    write_json(status, state)
    stopped = []
    signal.signal(signal.SIGINT, lambda *_: stopped.append('user_stop'))
    signal.signal(signal.SIGTERM, lambda *_: stopped.append('service_stop'))
    start = time.monotonic()
    child = None
    try:
        storage(cfg)
        (binary, build) = recorder_binary()
        qos = yaml.safe_load((CONFIG / 'qos.yaml').read_text())
        native = prepare(session, list(TOPICS), qos)
        import shutil
        shutil.copyfile(CONFIG / 'mcap_storage.yaml', session / 'mcap_storage.yaml')
        hz = float(cfg.get('frame_group_hz', 6.5))
        if not 0 < hz <= 10:
            raise RuntimeError('frame_group_hz 必须大于 0 且不超过 10')
        native.update(split_bytes=int(cfg['max_bag_size_bytes']), queue_bytes=int(cfg['cache_size_bytes']), group_interval_ns=round(1000000000.0 / hz))
        write_json(session / 'recorder_config.json', native)
        state['recorder_options'] = {'implementation': build['implementation'], 'frame_group_target_hz': hz, 'receive_queue_mib': native['queue_bytes'] / 2 ** 20, 'disk_queue_mib': 512, 'compression_workers': 6, 'zstd_level': 1, 'disk_io_mode': 'aligned_direct_io', 'split_bytes': native['split_bytes'], 'binary_sha256': build['binary_sha256']}
        cmd = ['/usr/bin/python3', '-u', '-B', str(Path(__file__).resolve()), '--exec-recorder', str(binary), str(session / 'recorder_config.json')]
        stats_file = session / 'receiver_stats.json'
        sampled_progress = 0
        last_selected = -1
        last_progress_sample = 0
        last_stats_seen = start
        with (session / 'recorder.log').open('w') as log:
            child = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            state.update(state='recording', recorder_pid=child.pid)
            write_json(status, state)
            while child.poll() is None and (not stopped):
                if seconds and time.monotonic() - start >= seconds:
                    stopped.append('duration_reached')
                    break
                try:
                    state['storage'] = storage(cfg)
                except Exception as e:
                    stopped.append(str(e))
                    break
                try:
                    with stats_file.open('r') as stats_stream:
                        stats = json.load(stats_stream)
                        stats_mtime = os.fstat(stats_stream.fileno()).st_mtime
                except (FileNotFoundError, json.JSONDecodeError):
                    stats = None
                if stats is not None:
                    state['receiver_summary'] = {k: stats.get(k) for k in ('state', 'received_messages', 'accepted_messages', 'written_messages', 'queue_dropped_messages', 'dds_reported_lost_messages', 'queue_bytes', 'disk_queue_bytes', 'frame_groups')}
                    if stats.get('error') or stats.get('disk_error'):
                        stopped.append(stats.get('error') or stats['disk_error'])
                        break
                    selected = stats.get('frame_groups', {}).get('selected', 0)
                    sampled_progress = stats.get('elapsed_s', 0)
                    if selected != last_selected:
                        last_selected = selected
                        last_progress_sample = sampled_progress
                    if sampled_progress > 10 and sampled_progress - last_progress_sample > 5:
                        stopped.append('camera/lidar frame groups stopped')
                        break
                    if time.time() - stats_mtime > 10:
                        stopped.append('recorder statistics stopped updating')
                        break
                    last_stats_seen = time.monotonic()
                elif time.monotonic() - last_stats_seen > 12:
                    stopped.append('recorder statistics missing for 12 seconds')
                    break
                state['elapsed_s'] = round(time.monotonic() - start, 2)
                write_json(status, state)
                time.sleep(1)
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                child.wait()
        state.update(recorder_returncode=child.returncode, stop_reason=stopped[0] if stopped else 'recorder_exited', elapsed_s=round(time.monotonic() - start, 2))
        metadata = session / 'bag/metadata.yaml'
        if metadata.exists():
            info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            state['message_counts'] = {x['topic_metadata']['name']: x['message_count'] for x in info['topics_with_message_count']}
            state['bag_size_bytes'] = sum((p.stat().st_size for p in (session / 'bag').glob('*.mcap')))
            state['bag_duration_s'] = info['duration']['nanoseconds'] / 1000000000.0
            state['missing_topics'] = [t for t in TOPICS if not state['message_counts'].get(t, 0)]
            for p in list((session / 'bag').glob('*.mcap')) + [metadata]:
                fd = os.open(p, os.O_RDONLY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
            state['disk_sync_complete'] = True
        summary = summarize(session)
        state['receiver_summary'] = summary
        state['reported_cache_lost_messages'] = summary.get('queue_dropped_messages', 0)
        state['dds_reported_lost_messages'] = summary.get('dds_reported_lost_messages', 0)
        state['loss_log_lines'] = [line for line in (session / 'recorder.log').read_text(errors='replace').splitlines() if re.search('Cache buffers lost|Total lost|\\[(ERROR|WARN)\\]|Recorder failed:', line)]
        warnings = list(summary.get('warnings', []))
        if state.get('missing_topics'):
            warnings.append('本次没有录到的话题：' + ', '.join(state['missing_topics']))
        state['warnings'] = warnings
        state['state'] = 'finished' if child.returncode == 0 and metadata.exists() and (not warnings) and (not state['loss_log_lines']) else 'finished_with_warnings'
    except BaseException as e:
        state.update(state='failed', error=str(e))
        if child and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            child.wait()
        raise
    finally:
        write_json(status, state)

def exec_recorder():
    if len(sys.argv) != 3:
        raise SystemExit('Usage: exec_async_recorder.py BINARY SESSION_CONFIG')
    if os.getsid(0) != os.getpid():
        raise SystemExit('Recorder must have its own session before changing autogroup priority')
    if os.environ.get('HASCO_RECORDER_CPU_SET'):
        cpus = {int(v) for v in os.environ['HASCO_RECORDER_CPU_SET'].split(',')}
        if not cpus or not cpus <= os.sched_getaffinity(0):
            raise SystemExit('Invalid recorder CPU reservation')
        os.sched_setaffinity(0, cpus)
        os.setpriority(os.PRIO_PROCESS, 0, -10)
    enabled = Path('/proc/sys/kernel/sched_autogroup_enabled')
    if enabled.is_file() and enabled.read_text().strip() == '1':
        path = Path('/proc/self/autogroup')
        path.write_text('-10\n')
        print('Recorder scheduling group: ' + path.read_text().strip(), file=sys.stderr, flush=True)
    os.execv(sys.argv[1], sys.argv[1:])

if __name__ == '__main__':
    if len(sys.argv) < 2 or sys.argv[1] != '--exec-recorder':
        raise SystemExit('Use capture.sh for capture commands')
    sys.argv.pop(1)
    exec_recorder()
