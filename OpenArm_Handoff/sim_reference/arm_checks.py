"""Shared launch and live checks. No ROS or hardware access."""
from pathlib import Path
from xml.etree import ElementTree as ET

PLUGINS = {'real':'openarm_hardware/OpenArmHW', 'mock':'mock_components/GenericSystem'}
ARMS = {s:[f'openarm_{s}_joint{i}' for i in range(1,8)] for s in ('right','left')}
LOCAL = Path(__file__).with_name('openarm_v20_bimanual.urdf')


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def validate(root, mode):
    local = ET.parse(LOCAL).getroot()
    systems = root.findall('ros2_control')
    require(len(systems)==2 and len(root.findall('ros2_control/hardware/plugin'))==2, 'Expected two systems')
    joints = root.findall('joint')
    moving = [j.get('name') for j in joints if j.get('type')!='fixed']
    require(sorted(moving)==sorted(sum(ARMS.values(), [])), 'Expected exactly 14 moving joints')
    links = [l.get('name') for l in root.findall('link')]
    children = [j.find('child').get('link') for j in joints]
    require(sorted(links)==sorted(children+['world']) and len(set(links))==len(links), 'Invalid world tree')
    for side, names in ARMS.items():
        system = root.find(f"ros2_control[@name='openarm_{side}_hardware_interface']")
        require(system is not None and [j.get('name') for j in system.findall('joint')]==names, 'Control joint mismatch')
        hw = system.find('hardware')
        require(hw.findtext('plugin')==PLUGINS[mode], 'Wrong plugin')
        params = {p.get('name'):p.text for p in hw.findall('param')}
        require(len(params)==len(hw.findall('param')) and params.get('hand')=='false', 'Require hand=false')
        if mode=='real':
            require(params.get('arm_prefix')==side+'_' and params.get('arm_type')=='v20'
                    and params.get('can_interface')==('can0' if side=='right' else 'can1')
                    and params.get('can_fd','').lower()=='false', 'Unexpected V2 CAN configuration')
        link = f'openarm_{side}_ee_base_link'
        while link!='world':
            ref = next(j for j in local.findall('joint') if j.find('child').get('link')==link)
            actual = [j for j in joints if j.get('name')==ref.get('name')]
            require(len(actual)==1 and ref.attrib==actual[0].attrib, f'Joint mismatch at {link}')
            for tag in ('parent','child','origin','axis','limit','mimic'):
                require([e.attrib for e in ref.findall(tag)]==[e.attrib for e in actual[0].findall(tag)],
                        f'{link} {tag} differs from local URDF')
            link = ref.find('parent').get('link')
