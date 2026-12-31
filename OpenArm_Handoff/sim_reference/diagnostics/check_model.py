"""Offline Xacro expansion. Does not call prepare(), build() or generate_launch_description()."""
from pathlib import Path
from xml.etree import ElementTree as ET
import sys,runpy,hashlib,yaml
d=Path(__file__).resolve().parent
s=d.parent
sys.path.insert(0,str(s))
from arm_checks import validate
a=runpy.run_path(str(s/'arm_only_bringup.launch.py'),run_name='offline_diagnostics')
recreated=a['adjust'](a['capture']())
for key,tree in zip(('real','mock'),recreated):
    validate(tree,key)
    old=(s/'arm_only_config'/f'{key}.urdf').read_bytes()
    new=ET.tostring(tree,encoding='unicode').encode()
    print('xacro regenerated',key,'identical',old==new,hashlib.sha256(old).hexdigest())
    if key=='real':
        root=ET.fromstring(old)
        ET.indent(root)
        (d/'evidence/real_indented.xml').write_text(ET.tostring(root,encoding='unicode'))
cfg=a['filter_yaml'](yaml.safe_load(a['YAML'].read_text()))
a['validate_yaml'](cfg)
print('upstream yaml',a['YAML'],'default',cfg['/**/controller_manager']['ros__parameters']['update_rate'])
for name,rate in [('controllers',750),('controllers_100hz',100)]:
    cfg['/**/controller_manager']['ros__parameters']['update_rate']=rate
    print(name,'matches filtered config',yaml.safe_load((s/f'arm_only_config/{name}.yaml').read_text())==cfg)
