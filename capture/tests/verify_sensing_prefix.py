#!/usr/bin/env python3
"""Hardware-free namespace + serialized recording acceptance, isolated ROS domain."""
import argparse, importlib.util, json, os, signal, struct, subprocess, sys, tempfile, threading, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'capture/src'))
from topic_names import REMAPS, PROTECTED, topic

def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module

def publisher():
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Image,PointCloud2,PointField,Imu,NavSatFix
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String,UInt8MultiArray
    from tf2_ros import StaticTransformBroadcaster,TransformBroadcaster
    from geometry_msgs.msg import TransformStamped
    rclpy.init();node=rclpy.create_node('sensing_prefix_synthetic_source', automatically_declare_parameters_from_overrides=True)
    assert node.get_fully_qualified_name()=='/sensing/sensing_prefix_synthetic_source'
    assert node.get_parameter('prefix_validation').value is True
    assert node.get_parameter('camera_count').value == 5
    q=QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
    def typ(n):
        if n.startswith('/point_cloud_'):return PointCloud2
        if n.startswith('/Data_Cam'):return Image
        if n=='/Data_IMU':return Imu
        if n in ('/Data_GPS','/gnss/fix_fixed'):return NavSatFix
        if n in ('/odom','/Data_odom'):return Odometry
        if n=='/gnss/rtcm':return UInt8MultiArray
        return String
    pubs={n:node.create_publisher(typ(n),n,q) for n in REMAPS}
    static=StaticTransformBroadcaster(node);dynamic=TransformBroadcaster(node)
    transform=TransformStamped();transform.header.frame_id='base_link';transform.child_frame_id='synthetic_sensor';transform.transform.rotation.w=1.;static.sendTransform(transform)
    tick=0
    def send():
        nonlocal tick
        tick+=1;stamp=node.get_clock().now().to_msg()
        imu=Imu();imu.header.stamp=stamp;imu.header.frame_id='Imu_qx';imu.linear_acceleration.z=9.81;pubs['/Data_IMU'].publish(imu)
        if tick%10:return
        for n,p in pubs.items():
            if n=='/Data_IMU':continue
            m=typ(n)()
            if hasattr(m,'header'):m.header.stamp=stamp
            if isinstance(m,PointCloud2):
                m.header.frame_id='hasco_lidar';m.height=1;m.width=100;m.point_step=20;m.row_step=2000
                m.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z'))]+[PointField(name='intensity',offset=12,datatype=2,count=1),PointField(name='timestamp',offset=16,datatype=6,count=1)]
                m.data=struct.pack('<fffB3xI',1.,2.,3.,7,1000)*100
            elif isinstance(m,Image):m.header.frame_id='Data_Cam_Front';m.width=16;m.height=24;m.step=16;m.encoding='nv12';m.data=bytes([114])*384
            elif isinstance(m,Odometry):m.header.frame_id='odom';m.child_frame_id='rear_axle';m.pose.pose.orientation.w=1.
            elif isinstance(m,NavSatFix):m.header.frame_id='gps_qx';m.latitude=31.;m.longitude=121.
            elif isinstance(m,String):m.data='synthetic_prefix_test'
            elif isinstance(m,UInt8MultiArray):m.data=[1,2,3] # No receiver/client is running.
            p.publish(m)
        transform.header.stamp=stamp;transform.child_frame_id='synthetic_dynamic';dynamic.sendTransform(transform)
    node.create_timer(.01,send)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

def verify_ntrip():
    """Construct real ROS publishers/subscribers with a stopped network stub."""
    import rclpy
    m=load('prefix_ntrip',ROOT/'ntrip_client/ros2_ntrip_client.py')
    class NoNetwork:
        def __init__(self,*args):self.stop=threading.Event()
        def run(self):self.stop.wait()
    original_spin=rclpy.spin;m.NtripStream=NoNetwork;seen={}
    def inspect(node):
        assert node.get_namespace()=='/sensing'
        pubs={n for n,_ in node.get_publisher_names_and_types_by_node(node.get_name(),node.get_namespace())}
        subs={n for n,_ in node.get_subscriber_names_and_types_by_node(node.get_name(),node.get_namespace())}
        assert {topic(n) for n in ('/gnss/rtcm','/gnss/ntrip/status','/gnss/fix_fixed')}<=pubs,pubs
        assert topic('/gnss/nmea_gga') in subs,subs
        assert not set(REMAPS).intersection(pubs|subs)
        seen.update(node=node.get_fully_qualified_name(),publishers=sorted(pubs),subscriptions=sorted(subs),network_started=False)
    rclpy.spin=inspect
    try:m.run_ros({})
    finally:rclpy.spin=original_spin
    return seen

def verify_tf():
    import rclpy
    m=load('prefix_rig_tf',ROOT/'capture/src/tf_publisher.py')
    rclpy.init();node=m.RigTF()
    try:
        assert node.get_fully_qualified_name()=='/sensing/hasco_native_tf'
        pubs={n for n,_ in node.get_publisher_names_and_types_by_node(node.get_name(),node.get_namespace())}
        subs={n for n,_ in node.get_subscriber_names_and_types_by_node(node.get_name(),node.get_namespace())}
        assert {'/tf','/tf_static'}<=pubs
        assert topic('/odom') in subs
        assert '/sensing/tf' not in pubs and '/sensing/tf_static' not in pubs
        return {'node':node.get_fully_qualified_name(),'standard_tf_topics_preserved':True}
    finally:node.destroy_node();rclpy.try_shutdown()

def verify(seconds,output):
    assert os.environ.get('ROS_DOMAIN_ID')=='149','Use ROS_DOMAIN_ID=149 for this test'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1','Use ROS_LOCALHOST_ONLY=1'
    assert seconds>=10,'Use at least 10 seconds to exercise the recorder watchdog'
    import rclpy,rosbag2_py,yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    import recording
    result={'scope':'Synthetic only; no sensor driver, chassis, NTRIP server or model started','domain':149,'ntrip':verify_ntrip(),'tf':verify_tf()}
    # Validate actual runtime checker after moving topics; it must not shadow the topic helper.
    load('prefix_ntrip_checker',ROOT/'ntrip_client/board_ntrip_runtime.py')
    launch=load('prefix_sensor_launch',ROOT/'capture/launch/sensors.launch.py')
    camera=load('prefix_camera_launch',ROOT/'catkin_ws/src/data_cam/launch/node_launch.py')
    imu=load('prefix_imu_launch',ROOT/'catkin_ws/src/imu_service/launch/himu.launch.py')
    camera_file=ROOT/'catkin_ws/src/data_cam/config/params.yaml'
    camera_parameters=camera.node_parameters(camera_file,'data_cam')
    assert camera_parameters==yaml.safe_load(camera_file.read_text())['/data_cam']['ros__parameters']
    imu_file=ROOT/'catkin_ws/src/imu_service/imuconfig/imu_params.yaml'
    assert imu.node_parameters(imu_file,'himu_service')==yaml.safe_load(imu_file.read_text())['/himu_service']['ros__parameters']
    himu_parameters=imu.node_parameters(imu_file,'himu_service')
    device_parameters=Path('/starj_conf/yaml/imuconfig/dev_params.yaml')
    if device_parameters.is_file():
        himu_parameters={**imu.node_parameters(device_parameters,'himu_service'),**himu_parameters}
    result['legacy_parameter_values_preserved']=True
    from launch import LaunchDescription,LaunchService
    from launch.actions import GroupAction
    from launch_ros.actions import Node
    # Reuse the exact production SetRemap actions, substitute only the hardware driver.
    ls=LaunchService();ls.include_launch_description(LaunchDescription([GroupAction([
        *launch.sensor_remap_actions(ROOT),Node(executable='/usr/bin/python3',arguments=['-B',str(Path(__file__).resolve()),'--publisher'],name='sensing_prefix_synthetic_source',parameters=[camera_parameters,himu_parameters,{'prefix_validation':True}],output='log')])]))
    binary,build=recording.recorder_binary();child=None
    with tempfile.TemporaryDirectory(prefix='sensing_prefix_') as temporary:
        session=Path(temporary)/'session';session.mkdir()
        native=recording.prepare(session,list(recording.TOPICS),yaml.safe_load((ROOT/'capture/config/qos.yaml').read_text()))
        (session/'mcap_storage.yaml').write_bytes((ROOT/'capture/config/mcap_storage.yaml').read_bytes())
        native.update(split_bytes=64*1024**2,queue_bytes=256*1024**2)
        (session/'recorder_config.json').write_text(json.dumps(native))
        # LaunchService must run on the main thread; orchestrate verification in a worker.
        errors=[]
        def check():
            nonlocal child
            node=None
            try:
                rclpy.init();node=rclpy.create_node('sensing_prefix_acceptance')
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.1)
                    names={n for n,_ in node.get_topic_names_and_types()}
                    if set(REMAPS.values())<=names:break
                assert set(REMAPS.values())<=names,('Missing',sorted(set(REMAPS.values())-names))
                probe=subprocess.run(['/usr/bin/python3','-B',str(ROOT/'capture/src/control.py'),'check','--seconds','2'],capture_output=True,text=True,check=True)
                checked=json.loads(probe.stdout)
                assert not checked['missing_required'] and not checked['errors'],checked
                result['production_input_check']=checked
                assert not set(REMAPS).intersection(names),('Legacy topics leaked',set(REMAPS).intersection(names))
                result['mapped_sensor_topics']=sorted(set(REMAPS.values()))
                result['namespaced_source_node_verified']='/sensing/sensing_prefix_synthetic_source'
                result['standard_tf_topics_present']={'/tf','/tf_static'}<=names
                log=(session/'recorder.log').open('w')
                child=subprocess.Popen(['/usr/bin/python3','-u','-B',str(ROOT/'capture/src/recording.py'),'--exec-recorder',str(binary),str(session/'recorder_config.json')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                deadline=time.monotonic()+seconds
                while time.monotonic()<deadline and child.poll() is None:rclpy.spin_once(node,timeout_sec=.1)
                assert child.poll() is None,'Recorder exited early: '+(session/'recorder.log').read_text()
                os.killpg(child.pid,signal.SIGINT);child.wait(timeout=40);log.close();assert child.returncode==0
                summary=recording.summarize(session);assert not summary['warnings'],summary
                groups=summary['frame_groups']
                assert groups['selected']>0 and groups['complete']==groups['selected']+groups['rate_policy_excluded'],summary
                reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(session/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
                counts={}
                while reader.has_next():
                    name,data,_=reader.read_next();counts[name]=counts.get(name,0)+1
                    m=deserialize_message(data,get_message(recording.TOPICS[name]))
                    if name==topic('/point_cloud_hasco_4lidars'):assert m.header.frame_id=='hasco_lidar' and bytes(m.data)==struct.pack('<fffB3xI',1.,2.,3.,7,1000)*100
                    elif name==topic('/Data_Cam_Global'):assert m.header.frame_id=='Data_Cam_Front' and m.encoding=='nv12' and bytes(m.data)==bytes([114])*384
                    elif name==topic('/odom'):assert m.header.frame_id=='odom' and m.child_frame_id=='rear_axle'
                    elif name==topic('/Data_IMU'):assert m.header.frame_id=='Imu_qx' and m.linear_acceleration.z==9.81
                assert all(counts.get(n,0)>0 for n in recording.TOPICS),counts
                result.update(recorded_messages=counts,recording_summary=summary,payloads_and_frame_ids_unchanged=True)
            except BaseException as e:errors.append(e)
            finally:
                if child and child.poll() is None:os.killpg(child.pid,signal.SIGINT);child.wait(timeout=40)
                if node:node.destroy_node()
                rclpy.try_shutdown();ls.shutdown()
        worker=threading.Thread(target=check);worker.start()
        ls.run();worker.join()
        if errors:raise errors[0]
    if output:output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__':
    if '--publisher' in sys.argv:publisher()
    else:
        p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=float,default=15);p.add_argument('--output',type=Path);a=p.parse_args();verify(a.seconds,a.output)
