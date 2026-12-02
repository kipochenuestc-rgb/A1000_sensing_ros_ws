#!/usr/bin/env python3
"""Expand the production launch with all process execution intercepted."""
import importlib.util,json
from pathlib import Path
from unittest.mock import patch
import yaml
from launch import LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch.utilities import perform_substitutions
ROOT=Path(__file__).resolve().parents[2]
def main():
    path=ROOT/'capture/launch/sensors.launch.py'
    spec=importlib.util.spec_from_file_location('dry_sensor_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    nodes=[]
    def intercept(action,context):
        if isinstance(action,Node):
            assert action.expanded_node_namespace=='/sensing',action.expanded_node_namespace
            command=[perform_substitutions(context,item) for item in action.cmd]
            values={}
            for i,item in enumerate(command[:-1]):
                if item=='--params-file':
                    # launch_ros-generated YAML may contain !!python/tuple tags.
                    document=yaml.load(Path(command[i+1]).read_text(),Loader=yaml.FullLoader)
                    for value in document.values():
                        if isinstance(value,dict):values.update(value.get('ros__parameters',{}))
            if action.node_name.endswith('/data_cam'):assert values['camera_count']==5
            if action.node_name.endswith('/himu_service'):
                assert 'device_id' in values and values['external_ntrip'] is True and values['tell_time_timeout']==0
            nodes.append({'name':action.node_name,'namespace':action.expanded_node_namespace,'parameter_count':len(values)})
        # Intercept both ROS nodes and non-ROS helpers. Nothing is spawned.
        return []
    service=LaunchService();service.include_launch_description(module.generate_launch_description())
    with patch.object(ExecuteProcess,'execute',intercept):assert service.run()==0
    assert {v['name'] for v in nodes}=={'/sensing/data_cam','/sensing/himu_service','/sensing/lidar_service_4lidars'},nodes
    print(json.dumps({'hardware_processes_started':False,'driver_nodes':nodes},indent=2))
if __name__=='__main__':main()
