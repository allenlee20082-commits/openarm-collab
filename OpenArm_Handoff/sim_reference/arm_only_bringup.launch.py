"""Local OpenArm 2.0 arm-only bringup. Run directly to prepare offline from official xacro.
Launch separately with hardware:=mock (default, domain 77) or hardware:=real (domain 78).
Does not edit vendor files. Physical operator must validate mounting, calibration and E-stop.
"""
import os
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from arm_checks import validate
import copy
from xml.etree import ElementTree as ET
import yaml

BASE = Path(__file__).resolve().parent
OUT = BASE / 'arm_only_config'
YAML = Path.home() / 'openarm_ws/src/openarm_ros2/openarm_bringup/config/controllers/openarm_bimanual_controllers.yaml'
CONTROLLERS = ['joint_state_broadcaster','left_joint_trajectory_controller','right_joint_trajectory_controller']
REAL = 'openarm_hardware/OpenArmHW'
MOCK = 'mock_components/GenericSystem'
SIDES = ('right','left')
ARM = {f'openarm_{s}_joint{i}' for s in SIDES for i in range(1,8)}

def parameter(hw,key):
    return next((p for p in hw.findall('param') if p.get('name')==key),None)

def SET(hw,key,value):
    p=parameter(hw,key)
    if p is None: p=ET.SubElement(hw,'param',{'name':key})
    p.text=value

def adjust(xml):
    real=ET.fromstring(xml)
    systems=real.findall('ros2_control')
    if {s.get('name') for s in systems}!={f'openarm_{side}_hardware_interface' for side in SIDES} or len(systems)!=2:
        raise RuntimeError('Expected exactly two known hardware systems')
    for side in SIDES:
        system=next(s for s in systems if s.get('name')==f'openarm_{side}_hardware_interface')
        hw=system.find('hardware')
        if hw.findtext('plugin')!=REAL: raise RuntimeError('Expected official OpenArmHW description')
        can=parameter(hw,'can_interface'); fd=parameter(hw,'can_fd')
        if can is None or can.text.strip()!=('can0' if side=='right' else 'can1') or fd is None or fd.text.strip().lower() not in ('false','0'):
            raise RuntimeError('Unexpected CAN parameters; do not guess wiring/protocol')
        expected={f'openarm_{side}_joint{i}' for i in range(1,8)}
        actual={j.get('name') for j in system.findall('joint')}
        if not expected<=actual or actual-expected not in (set(),{f'openarm_{side}_finger_joint1'}): raise RuntimeError('Unexpected control joint layout')
        SET(hw,'hand','false')
        for j in list(system.findall('joint')):
            if j.get('name') not in expected: system.remove(j)
    # Drop finger subtrees from visualization but keep the original J7 child frame
    # and all its upstream geometry. Any gripper-base mesh retained is a virtual reference.
    joints=real.findall('joint')
    removed={j.get('name') for j in joints if 'finger_joint' in j.get('name','')}
    links={j.find('child').get('link') for j in joints if j.get('name') in removed}
    while True:
        before=len(removed)
        for j in joints:
            m=j.find('mimic')
            if j.find('parent').get('link') in links or (m is not None and m.get('joint') in removed):
                removed.add(j.get('name')); links.add(j.find('child').get('link'))
        if len(removed)==before: break
    if removed & ARM: raise RuntimeError('Finger subtree overlaps arm chain')
    for j in joints:
        if j.get('name') in removed: real.remove(j)
    for link in list(real.findall('link')):
        if link.get('name') in links: real.remove(link)
    if not ARM<={j.get('name') for j in real.findall('joint')}: raise RuntimeError('Arm kinematic chain missing')
    mock=copy.deepcopy(real)
    for system in mock.findall('ros2_control'):
        hw=system.find('hardware')
        for elem in list(hw): hw.remove(elem)
        ET.SubElement(hw,'plugin').text=MOCK
        SET(hw,'hand','false')
        SET(hw,'fake_sensor_commands','false')
        SET(hw,'state_following_offset','0.0')
    return real,mock

def filter_yaml(obj):
    if isinstance(obj,dict):
        result={}
        for k,v in obj.items():
            if isinstance(k,str) and ('gripper_controller' in k or 'finger_joint' in k): continue
            result[k]=filter_yaml(v)
        return result
    if isinstance(obj,list): return [filter_yaml(x) for x in obj if not (isinstance(x,str) and ('gripper_controller' in x or 'finger_joint' in x))]
    return obj

def matching(d,name):
    if isinstance(d,dict):
        for k,v in d.items():
            if isinstance(k,str) and k.split('/')[-1]==name: yield v
            yield from matching(v,name)
    elif isinstance(d,list):
        for x in d: yield from matching(x,name)

def validate_yaml(d):
    for s in SIDES:
        name=f'{s}_joint_trajectory_controller'; joints=[v['ros__parameters'].get('joints') for v in matching(d,name) if isinstance(v,dict) and isinstance(v.get('ros__parameters'),dict)]
        expected=[f'openarm_{s}_joint{i}' for i in range(1,8)]
        if not joints or any(x!=expected for x in joints): raise RuntimeError(f'Unexpected {name} joints: {joints}')
        types=[v.get('type') for v in matching(d,name) if isinstance(v,dict) and 'type' in v]
        if 'joint_trajectory_controller/JointTrajectoryController' not in types: raise RuntimeError(f'{name} type not verified')
    if not list(matching(d,'joint_state_broadcaster')): raise RuntimeError('Missing joint state broadcaster')
    if 'finger_joint' in yaml.safe_dump(d) or 'gripper_controller' in yaml.safe_dump(d): raise RuntimeError('Unexpected remaining finger/gripper configuration')

def capture():
    import xacro
    from ament_index_python.packages import get_package_share_directory
    entry = Path(get_package_share_directory('openarm_description'))/'assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro'
    return xacro.process_file(str(entry), mappings=dict(use_fake_hardware='false',
        right_can_interface='can0', left_can_interface='can1', can_fd='false')).toxml()


def prepare():
    config=filter_yaml(yaml.safe_load(YAML.read_text())); validate_yaml(config)
    real,mock=adjust(capture())
    # Preserve and audit the exact IK chain used for A/B against the local model.
    import numpy as np
    from check_kinematics import Robot, model
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        p=Path(td)/'real.urdf'; p.write_text(ET.tostring(real,encoding='unicode')); new=Robot(p); old=model()
        for s in SIDES:
            if new.tips[s]!=old.tips[s] or new.names[s]!=old.names[s] or len(new.chains[s])!=len(old.chains[s]) or not np.allclose(new.limits[s],old.limits[s],atol=1e-9,rtol=0): raise RuntimeError('IK chain or limits changed')
            for a,b in zip(new.chains[s],old.chains[s]):
                for x,y in zip(a,b):
                    if (x is None)!=(y is None) or (x is not None and not np.allclose(x,y,atol=1e-9,rtol=0)): raise RuntimeError('IK geometry changed')
    validate(real,"real")
    validate(mock,"mock")
    OUT.mkdir(exist_ok=True)
    for label,root in [('real',real),('mock',mock)]:
        (OUT/f'{label}.urdf').write_text(ET.tostring(root,encoding='unicode'))
    (OUT/'controllers.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    config['/**/controller_manager']['ros__parameters']['update_rate'] = 100
    (OUT/'controllers_100hz.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    print('PREPARED:',OUT,'; both seven-axis IK chains unchanged; hand=false; no gripper controllers. No motion sent.')

def build(context):
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from ament_index_python.packages import get_package_share_directory
    mode=LaunchConfiguration('hardware').perform(context)
    if mode not in ('mock','real'): raise RuntimeError('hardware must be mock or real')
    if os.environ.get('ROS_DOMAIN_ID')!=('77' if mode=='mock' else '78'): raise RuntimeError('Incorrect ROS_DOMAIN_ID for selected hardware')
    path=OUT/f'{mode}.urdf'; desc=path.read_text(); root=ET.fromstring(desc)
    validate(root, mode)
    rate = LaunchConfiguration('update_rate').perform(context)
    config_path = OUT / {'750':'controllers.yaml','100':'controllers_100hz.yaml'}[rate]
    config = yaml.safe_load(config_path.read_text())
    validate_yaml(config)
    if config['/**/controller_manager']['ros__parameters']['update_rate'] != int(rate):
        raise RuntimeError('Controller rate does not match selected configuration')
    params = str(config_path)
    print(f'Controller manager: {rate} Hz, {params}', flush=True)
    if mode=='real':
        import subprocess
        import re
        for bus in ('can0','can1'):
            info=subprocess.check_output(['ip','-details','link','show',bus],text=True)
            if not all(re.search(pattern,info) for pattern in
                       (r'\bUP\b',r'mtu 16\b',r'bitrate 1000000\b',r'can state ERROR-ACTIVE')):
                raise RuntimeError(f'Check classic CAN 1 Mbps: {info}')
        with open('/dev/tty','r') as tty, open('/dev/tty','w') as prompt:
            prompt.write('WARNING: BOTH arms will ENABLE and AUTO-ZERO. Verify calibration, support, wiring, clear area and E-stop. Type ENABLE ZERO BOTH: ')
            prompt.flush()
            if tty.readline().strip()!='ENABLE ZERO BOTH':
                raise RuntimeError('Activation declined')
    return [Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':desc}],output='screen'),
            Node(package='controller_manager',executable='ros2_control_node',parameters=[params],remappings=[('~/robot_description','/robot_description'),('robot_description','/robot_description')],output='screen'),
            Node(package='controller_manager',executable='spawner',arguments=CONTROLLERS+['--controller-manager','/controller_manager','--controller-manager-timeout','30','--param-file',params],output='screen')]

def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument,OpaqueFunction
    return LaunchDescription([DeclareLaunchArgument('hardware',default_value='mock',choices=['mock','real']),
        DeclareLaunchArgument('update_rate', default_value='750', choices=['100','750']),
        OpaqueFunction(function=build)])

if __name__=='__main__': prepare()
