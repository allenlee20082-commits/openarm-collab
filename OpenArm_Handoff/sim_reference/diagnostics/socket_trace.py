"""Passive Linux Classic SocketCAN capture only. No ROS / socket sends / interface configuration."""
import argparse,csv,selectors,time,socket,signal,struct,json,sys
from collections import Counter
from contextlib import ExitStack
from pathlib import Path

BUSES=('can0','can1')
TS=getattr(socket,'SO_TIMESTAMPNS',35)
OV=getattr(socket,'SO_RXQ_OVFL',40)
FIELDS='kernel_ns dequeue_ns bus ifindex can_id dlc msg_flags drops hex'.split()
def inspect():
    result={}
    for name in BUSES:
        dev=Path('/sys/class/net')/name
        result[name]={s:(dev/s).read_text().strip() for s in ['ifindex','operstate','mtu','device/../serial']}
        result[name]['usb']=str((dev/'device').resolve())
    return result

def extract(s,name,index):
    raw,anc,flags,_=s.recvmsg(16,256)
    if len(raw)!=16 or flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):
        raise ValueError('Truncated frame or ancillary data')
    ident,dlc,payload=struct.unpack('=IB3x8s',raw)
    if dlc>8:raise ValueError('Unexpected DLC')
    stamp=None;drop=0
    for level,key,buf in anc:
        if level==socket.SOL_SOCKET and key==TS:
            sec,ns=struct.unpack_from('@ll',buf)
            stamp=sec*10**9+ns
        if level==socket.SOL_SOCKET and key==OV:drop=struct.unpack_from('=I',buf)[0]
    if stamp is None:raise ValueError('No kernel timestamp')
    return (stamp,time.time_ns(),name,index,hex(ident),dlc,flags,drop,payload[:dlc].hex())

def capture(folder,seconds,finish_on_sigusr1=False):
    status=inspect()
    if not all(d['operstate']=='up' and d['mtu']=='16' for d in status.values()):
        raise RuntimeError('Require existing UP classic interfaces, no changes made')
    folder.mkdir(parents=True,exist_ok=False)
    counts=Counter()
    stopped=False
    finished=False
    def halt(*_):
        nonlocal stopped
        stopped=True
    def finish(*_):
        nonlocal finished
        finished=True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    if finish_on_sigusr1:
        signal.signal(signal.SIGUSR1,finish)
    start=time.time_ns()
    meta=dict(start_ns=start,interfaces=status,seconds_requested=seconds,platform=sys.platform,
              MSG_DONTROUTE=socket.MSG_DONTROUTE,completed=False)
    path=folder/'info.json'
    path.write_text(json.dumps(meta,indent=2))
    try:
        with ExitStack() as stack:
            sel=stack.enter_context(selectors.DefaultSelector())
            f=stack.enter_context((folder/'raw.csv').open('x',buffering=2**20,newline=''))
            writer=csv.writer(f)
            writer.writerow(FIELDS)
            for bus,d in status.items():
                sock=stack.enter_context(socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW))
                sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1048576)
                sock.setsockopt(socket.SOL_SOCKET,TS,1)
                sock.setsockopt(socket.SOL_SOCKET,OV,1)
                sock.bind((bus,))
                sock.setblocking(False)
                sel.register(sock,selectors.EVENT_READ,(bus,d['ifindex']))
            print('Passive capture',folder,flush=True)
            t0=time.monotonic()
            tick=t0+1
            seen=set()
            announced=False
            while not stopped and not finished and time.monotonic()-t0<seconds:
                for key,_ in sel.select(.02):
                    for _ in range(128):
                        try:row=extract(key.fileobj,*key.data)
                        except BlockingIOError:break
                        writer.writerow(row)
                        counts[row[2]+('/local' if row[6]&socket.MSG_DONTROUTE else '/nonlocal')]+=1
                        local=bool(row[6]&socket.MSG_DONTROUTE)
                        ident=int(row[4],16)
                        if row[5]==8 and ((local and 1<=ident<=7) or (not local and 17<=ident<=23)):
                            seen.add((row[2],ident))
                        if row[7]:raise RuntimeError('Socket drops: discard run')
                if time.monotonic()>=tick:
                    f.flush()
                    if inspect()!=status:raise RuntimeError('Interface identity or status changed')
                    if len(seen)==28 and not announced:
                        print('Both buses: all TX and RX IDs seen',flush=True)
                        announced=True
                    if not announced and time.monotonic()-t0>5:
                        raise RuntimeError('Missing local transmissions or feedback. No motion test.')
                    tick=time.monotonic()+1
            if inspect()!=status:raise RuntimeError('Interface changed')
        meta['completed']=not finished or announced
    finally:
        meta.update(end_ns=time.time_ns(),counts=dict(counts),manual_stop=stopped)
        path.write_text(json.dumps(meta,indent=2))
        print('Capture ended',dict(counts))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True,help='New directory, will not overwrite')
    p.add_argument('--seconds',type=float,default=90)
    p.add_argument('--interfaces',action='store_true',help='Only read sysfs and exit')
    p.add_argument('--finish-on-sigusr1',action='store_true',help='Allow a supervisor to end a planned capture cleanly')
    a=p.parse_args()
    if a.interfaces: print(json.dumps(inspect(),indent=2));sys.exit()
    if not 0<a.seconds<=600:p.error('capture range (0,600] s')
    capture(a.output,a.seconds,a.finish_on_sigusr1)
