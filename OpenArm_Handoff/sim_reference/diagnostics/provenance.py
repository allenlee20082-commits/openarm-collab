"""Offline rebuild in a private directory, never launch or install a plugin."""
from pathlib import Path
import hashlib, shlex, subprocess, tempfile, os, re, datetime
root=Path(__file__).resolve().parent
os.chdir(root)
ws=Path.home()/'openarm_ws'
b=ws/'build/openarm_hardware'
cm=b/'CMakeFiles/openarm_hardware.dir'
obj=cm/'src/openarm_simple_hardware.cpp.o'
cfg={s.split(' = ')[0]:shlex.split(s.split(' = ')[1]) for s in (cm/'flags.make').read_text().splitlines() if ' = ' in s}
src=ws/'src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp'
installed=ws/'install/openarm_hardware/lib/libopenarm_hardware.so'
can=Path('/usr/lib/x86_64-linux-gnu/libopenarm_can.so.1.4.1')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def output(*args):
 return subprocess.check_output(args,text=True).strip()
print(datetime.datetime.now().isoformat())
for repo in ['openarm_ros2','openarm_description']:
 print(repo,output('git','-C',ws/'src'/repo,'rev-parse','HEAD'), 'status',output('git','-C',ws/'src'/repo,'status','--short'))
print(output('dpkg-query','-W','libopenarm-can1','libopenarm-can-dev','ros-jazzy-controller-manager','ros-jazzy-joint-trajectory-controller','ros-jazzy-hardware-interface'))
print('dpkg verification',output('dpkg','--verify','libopenarm-can1','libopenarm-can-dev','ros-jazzy-joint-trajectory-controller','ros-jazzy-controller-manager'))
print('Headers versus PPA',output('diff','-qr','evidence/openarm-can-1.4.1/include/openarm','/usr/include/openarm'))
for p in [src,obj,installed,can,Path('/opt/ros/jazzy/lib/libjoint_trajectory_controller.so')]:
 print(p.resolve(),sha(p))
 if p.suffix!='.cpp':
  print(*[s for s in output('readelf','-n',p).splitlines() if 'Build ID' in s])
with tempfile.TemporaryDirectory(dir=root) as t:
 t=Path(t)
 # Reuse only compiler flags and explicit libraries. Output goes only to t.
 rebuilt=t/'driver.o'
 subprocess.run(['/usr/bin/c++',*cfg['CXX_DEFINES'],*cfg['CXX_INCLUDES'],*cfg['CXX_FLAGS'],'-o',rebuilt,'-c',src],check=True,cwd=t)
 link=shlex.split((cm/'link.txt').read_text())
 assert link[0]=='/usr/bin/c++' and link[link.index('-o')+1]=='libopenarm_hardware.so'
 link[link.index(str(obj.relative_to(b)))]=str(rebuilt)
 subprocess.run(link,cwd=t,check=True)
 print('Private .o',sha(rebuilt),'identical',sha(obj)==sha(rebuilt))
 lib=t/'libopenarm_hardware.so'
 print('Private .so',sha(lib),'identical',sha(installed)==sha(lib))
print('prefix',output('ros2','pkg','prefix','openarm_hardware'))
print(*[s for s in output('ldd',installed).splitlines() if 'openarm_can' in s or 'not found' in s])
for f in sorted((Path.home()/'.ros/log').glob('ros2_control_node_*.log')):
 txt=f.read_text()
 if 'openarm_hardware/OpenArmHW' not in txt:continue
 rate=re.findall(r'update rate is (\d+)',txt)
 print(f.name,rate, 'goals',txt.count('Accepted new action goal'),'overrun msgs',sum('overrun' in s.lower() and '[WARN]' in s for s in txt.splitlines()),'fifo fail','Could not enable FIFO' in txt)
