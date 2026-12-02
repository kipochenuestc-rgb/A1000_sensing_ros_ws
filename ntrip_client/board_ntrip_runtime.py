#!/usr/bin/env python3
"""检查或停止域控本目录的 NTRIP 客户端；不读取或打印私有配置。"""

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "capture/src"))
from topic_names import SENSING_NAMESPACE, topic as sensor_topic

import argparse
import json
import math
import os
import signal
import time


def identity(pid, proc_root=Path('/proc')):
    """只记录命令和启动时刻，停止时防止 PID 被复用。"""
    try:
        process=proc_root/str(pid)
        fields=(process/'stat').read_text().rsplit(') ',1)[1].split()
        args=tuple(os.fsdecode(v) for v in (process/'cmdline').read_bytes().split(b'\0') if v)
        return None if fields[0]=='Z' else {'args':args,'started':fields[19]}
    except (OSError,ValueError,IndexError):
        return None


def owned(record, root):
    """精确匹配客户端代码和配置路径，不按名称批量杀 Python。"""
    if not record or not record['args']:
        return False
    args=record['args']
    return (Path(args[0]).name.startswith('python') and str(root/'ros2_ntrip_client.py') in args
            and any(a=='--config' and b==str(root/'private/ntrip_cmcc.json')
                    for a,b in zip(args,args[1:])))


def processes(root):
    found={}
    for path in Path('/proc').iterdir():
        if path.name.isdigit():
            record=identity(int(path.name))
            if owned(record,root):
                found[int(path.name)]=record
    return found


def same(pid, record):
    return identity(pid)==record


def stop(root):
    selected=processes(root)
    if not selected:
        print('未发现本目录的域控 NTRIP 客户端，无需停止。')
        return
    # SIGINT 让客户端关闭网络线程；只有仍为原进程的目标才升级信号。
    for sig,seconds in ((signal.SIGINT,12),(signal.SIGTERM,4)):
        for pid,record in selected.items():
            if same(pid,record):
                try:
                    os.kill(pid,sig)
                except ProcessLookupError:
                    pass
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline and any(same(pid,r) for pid,r in selected.items()):
            time.sleep(.1)
    remaining=[pid for pid,r in selected.items() if same(pid,r)]
    if remaining:
        raise SystemExit('客户端仍未退出，请检查原终端；未停止其他程序。PID='+str(remaining))
    print('域控 NTRIP 客户端已停止；IMU、其他采集与 SSH 保留。')


def collect(root, seconds):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import String
    from ros2_ntrip_client import parse_gga
    rclpy.init()
    node=rclpy.create_node('hasco_board_ntrip_probe_'+str(os.getpid()), namespace=SENSING_NAMESPACE)
    counts={key:0 for key in ('gga','client','receiver','gps')}
    latest={}
    samples={'client':[],'receiver':[]}

    def receive(key,message):
        counts[key]+=1
        try:
            if key=='gga':
                value=parse_gga(message.data); value.pop('sentence',None)
            elif key=='gps':
                value={key:v if math.isfinite(v) else None for key,v in (
                    ('latitude',message.latitude),('longitude',message.longitude),
                    ('altitude_msl_vendor',message.altitude))}
            else:
                value=json.loads(message.data)
                # 仅保留已知状态字段，防止其他同名发布者把任意内容写入检查结果。
                keys=('state','error','client_host','client_pid','gga_age_s','gga','server','port','mountpoint','rtcm_frames',
                      'rtcm_bytes','rtcm_age_s','rtcm_message_types','reconnects') if key=='client' else (
                          'frames_written','bytes_written','errors')
                value={k:value[k] for k in keys if k in value}
                samples[key].append(value)
            latest[key]=value
        except (ValueError,TypeError,KeyError):
            pass

    subscriptions=[]
    for key,topic,message,qos in (
        ('gga',sensor_topic('/gnss/nmea_gga'),String,qos_profile_sensor_data),
        ('client',sensor_topic('/gnss/ntrip/status'),String,10),
        ('receiver',sensor_topic('/gnss/receiver/rtcm_status'),String,10),
        ('gps',sensor_topic('/Data_GPS'),NavSatFix,qos_profile_sensor_data)):
        subscriptions.append(node.create_subscription(message,topic,lambda m,k=key:receive(k,m),qos))
    deadline=time.monotonic()+seconds
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=min(.2,max(0,deadline-time.monotonic())))
        publishers={topic:[{'node':p.node_name,'namespace':p.node_namespace}
                           for p in node.get_publishers_info_by_topic(topic)]
                    for topic in (sensor_topic('/gnss/nmea_gga'),sensor_topic('/gnss/rtcm'),sensor_topic('/gnss/ntrip/status'),
                                  sensor_topic('/gnss/receiver/rtcm_status'))}
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

    def increase(key,field):
        values=[v[field] for v in samples[key] if isinstance(v.get(field),int)]
        return values[-1]-values[0] if len(values)>=2 else None
    pids=list(processes(root))
    deltas={'network_frames':increase('client','rtcm_frames'),
            'serial_frames':increase('receiver','frames_written'),
            'serial_errors':increase('receiver','errors')}
    client=latest.get('client',{})
    return {'execution_host':os.uname().nodename,'sample_seconds':seconds,
            'board_client_pids':pids, 'received':counts,'latest':latest,
            'counter_increase':deltas,
            'verification':{'client_is_local_board_process':client.get('client_pid') in pids
                              and client.get('client_host')==os.uname().nodename,
                            'network_frames_increased':(deltas['network_frames'] or 0)>0,
                            'serial_frames_increased':(deltas['serial_frames'] or 0)>0,
                            'serial_errors_unchanged':deltas['serial_errors']==0,
                            'single_rtcm_publisher':len(publishers[sensor_topic('/gnss/rtcm')])==1,
                            'gga_valid':latest.get('gga',{}).get('valid',False)},
            'publishers':publishers,
            'notice':'只订阅现有话题；计数为本次采样窗口变化，不代表固定解或绝对精度。'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('check','stop','status'))
    parser.add_argument('--seconds',type=float,default=15)
    args=parser.parse_args()
    if not 2<=args.seconds<=60:
        parser.error('采样秒数应为 2～60')
    root=Path(__file__).resolve().parent
    if args.mode=='stop': stop(root)
    elif args.mode=='status': print(json.dumps({'board_client_pids':list(processes(root))}))
    else: print(json.dumps(collect(root,args.seconds),ensure_ascii=False,indent=2,allow_nan=False))


if __name__=='__main__':
    main()
