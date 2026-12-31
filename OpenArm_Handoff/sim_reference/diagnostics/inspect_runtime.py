"""Read-only on-disk vs mapped versions, serials and counters. No ROS, CAN sockets or privilege changes."""
from pathlib import Path
import os,hashlib,datetime
import sys
expected={'libopenarm_hardware.so':Path.home()/'openarm_ws/install/openarm_hardware/lib/libopenarm_hardware.so',
        'libopenarm_can.so':Path('/usr/lib/x86_64-linux-gnu/libopenarm_can.so.1.4.1'),
        'libjoint_trajectory_controller.so':Path('/opt/ros/jazzy/lib/libjoint_trajectory_controller.so')}
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def inspect():
    print(datetime.datetime.now().astimezone().isoformat(),'domain',os.environ.get('ROS_DOMAIN_ID','unset'))
    for name in ['can0','can1']:
        dev=Path('/sys/class/net')/name
        if not dev.is_dir():
            print(name,'missing')
            continue
        print(name,(dev/'device').resolve())
        for path in ['ifindex','operstate','mtu','device/../serial','statistics/rx_packets','statistics/tx_packets']:
            print(path,(dev/path).read_text().strip() if (dev/path).is_file() else 'UNKNOWN')
    procs=[]
    for d in Path('/proc').glob('[0-9]*'):
        try:
            if (d/'comm').read_text().strip()=='ros2_control_no':procs.append(d)
        except OSError:continue
    if not procs:
        print('NO VISIBLE ros2_control_node. Runtime binding UNKNOWN. Do not start for this check.')
        return 2
    if len(procs)>1:print('Multiple controller managers. Verify ownership and domains.');return 3
    p=procs[0]
    print(p,(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')[:440])
    try:
        mapped=[s.split(None,5) for s in (p/'maps').read_text().splitlines() if 'r-xp' in s]
    except OSError as ex:
        print('UNKNOWN',ex);return 4
    baseline={Path(x.split()[0]).name:x.split()[1] for x in
              Path(__file__).with_name("evidence").joinpath("build.txt").read_text().splitlines()
              if x.startswith("/") and len(x.split())==2 and len(x.split()[1])==64}
    failures=0
    for lib,local in expected.items():
        entries=[x for x in mapped if len(x)==6 and Path(x[5]).name.startswith(lib)]
        if len(entries)!=1 or '(deleted)' in entries[0][5]:
            print(lib,'UNKNOWN / missing or replaced',entries);failures+=1;continue
        x=entries[0]
        file=Path(x[5]);st=file.stat()
        same=(int(x[4])==st.st_ino and [int(a,16) for a in x[3].split(':')]==[os.major(st.st_dev),os.minor(st.st_dev)])
        matched=same and digest(file)==digest(local)==baseline.get(local.name)
        print(file,'mapping inode verified',same,'SHA256',digest(file),'matches local and diagnostic baseline',matched)
        failures+=int(not matched)
    print('Mapping only, physical wiring unverified.')
    return bool(failures)
if __name__=='__main__':sys.exit(inspect())
