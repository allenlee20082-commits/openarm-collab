"""Exercise the offline review on a temporary COPY of hold data plus simulated frames.
No ROS node, CAN socket, motor command or hardware access. Not experimental evidence.
"""
from pathlib import Path
from tempfile import TemporaryDirectory
import csv,shutil,subprocess,json
from socket_trace import FIELDS
root=Path(__file__).resolve().parent
src=root.parent/'motion_logs/20261222_232016_864766_real'
field=root/'field'
field.mkdir(exist_ok=True)
with TemporaryDirectory(prefix='TEST_SYNTHETIC_',dir=field) as tmp:
    run=Path(tmp)
    ros=run/'ros/test_real'
    ros.mkdir(parents=True)
    for name in ['can.csv','joints.csv','controller.csv','session.json']:
        shutil.copyfile(src/name,ros/name)
    meta=json.loads((ros/'session.json').read_text())
    poses=subprocess.check_output([root/'bin/codec'],text=True).splitlines()[1::3]
    wire=run/'wire';wire.mkdir()
    info=dict(start_ns=meta['start_ns']-1_000_000_000,end_ns=meta['end_ns']+2_000_000_000,completed=True,MSG_DONTROUTE=4,
              interfaces={'can0':{'ifindex':'1'},'can1':{'ifindex':'2'}})
    (wire/'info.json').write_text(json.dumps(info))
    with (wire/'raw.csv').open('w') as f:
        w=csv.writer(f);w.writerow(FIELDS)
        for t in range(info['start_ns']+1,info['end_ns'],10_000_000):
            for bus,i in [('can0',1),('can1',2)]:
                for j,tx in enumerate(poses,1):
                    w.writerow([t,t,bus,i,hex(j),8,4,0,tx.split()[-1]])
                    w.writerow([t,t,bus,i,hex(16+j),8,0,0,hex(16+j)[2:]+'7fff7ff7ff2222'])
    subprocess.run(['bash',root/'review_pair.sh',run],check=True,cwd=root.parent)
    assert len(list(ros.glob('*.png')))==14 and len(list(wire.glob('*.png')))==3
print('Synthetic pipeline OK. This was not a field test or any measured payload.')
