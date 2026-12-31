"""Offline only. Direction uses Linux MSG_DONTROUTE plus CAN ID and expected DLC.
RX velocity and motor-reported torque are quantized, not independently calibrated.
"""
from pathlib import Path
from collections import defaultdict,Counter
import csv,sys,os,math,json,argparse
import numpy as np
from xml.etree import ElementTree as ET

SIDE={'can0':'right','can1':'left'}  # ROS configuration only
V=[45,45,10,10,30,30,30];TAU=[54,54,28,28,10,10,10]
def scale(x,bits,span,offset=0):
    return x*span/((1<<bits)-1)+offset
def parse(ident,local,data):
    if ident>0x7ff or len(data)!=8:return 'other',0,{}
    if local and ident==0x7ff and data[1:]==bytes.fromhex('00cc0000000000') and 1<=data[0]<=7:
        return 'refresh',data[0],{}
    if local and 1<=ident<=7:
        if data[:7]==b'\xff'*7 and data[7] in (0xfc,0xfd,0xfe):
            return 'lifecycle',ident,{}
        j=ident
        q=int.from_bytes(data[0:2],'big')
        v=data[2]*16+(data[3]>>4)
        kp=(data[3]&15)*256+data[4]
        kd=data[5]*16+(data[6]>>4)
        torque=(data[6]&15)*256+data[7]
        kind='mit_tx'
        out=dict(kp_code=kp,kd_code=kd,kp=scale(kp,12,500),kd=scale(kd,12,5))
    elif not local and 0x11<=ident<=0x17:
        j=ident-16
        if (data[0]&15)!=j:return 'check_rx_id',j,{}
        q=int.from_bytes(data[1:3],'big')
        v=data[3]*16+(data[4]>>4)
        torque=(data[4]&15)*256+data[5]
        kind='feedback'
        out=dict(status=data[0]>>4,t_mos=data[6],t_rotor=data[7])
    else:return 'other',0,{}
    out.update(q_code=q,v_code=v,tau_code=torque,q_deg=math.degrees(scale(q,16,25,-12.5)),
               v_deg_s=math.degrees(scale(v,12,2*V[j-1],-V[j-1])),
               tau_Nm=scale(torque,12,2*TAU[j-1],-TAU[j-1]))
    return kind,j,out

def decode(folder):
    meta=json.loads((folder/'info.json').read_text())
    stats=defaultdict(list); counts=Counter(); flags=Counter()
    root=ET.parse(Path(__file__).resolve().parent.parent/'arm_only_config/real.urdf')
    gains={bus:{p.get('name'):p.text for p in root.findall(
        f"ros2_control[@name='openarm_{s}_hardware_interface']/hardware/param")} for bus,s in SIDE.items()}
    with (folder/'raw.csv').open() as src,(folder/'decoded.csv').open('w',newline='') as dst:
        fields='kernel_ns bus kind joint q_code v_code tau_code kp_code kd_code q_deg v_deg_s tau_Nm kp kd status t_mos t_rotor'.split()
        writer=csv.DictWriter(dst,fields);writer.writeheader()
        for r in csv.DictReader(src):
            bus=r['bus']; stamp=int(r['kernel_ns']);data=bytes.fromhex(r['hex'])
            if len(data)!=int(r['dlc']) or str(meta['interfaces'][bus]['ifindex'])!=r['ifindex']:
                raise ValueError('Invalid DLC or changed ifindex')
            local=bool(int(r['msg_flags'])&meta['MSG_DONTROUTE'])
            kind,j,vals=parse(int(r['can_id'],0),local,data)
            if int(r['drops']):flags['drops']+=1
            counts[bus+'/'+kind]+=1
            writer.writerow(dict(kernel_ns=stamp,bus=bus,kind=kind,joint=j,**vals))
            if kind not in ('mit_tx','feedback','refresh'):flags[kind]+=1
            if kind=='feedback' and vals['status']!=1:flags['rx_not_enabled_or_fault']+=1
            if kind=='mit_tx':
                for k,span in [('kp',500),('kd',5)]:
                    expected=int(float(gains[bus][k+str(j)])/span*4095)
                    if vals[k+'_code']!=expected:flags[k+'_conflict']+=1
                for k in ['tau_code','v_code']:
                    if vals[k]!=2047:flags[k+'_not_nominal_zero']+=1
            if vals:stats[bus,j,kind].append((stamp,vals['q_code'],vals['v_code'],vals['tau_code']))
    if not meta['completed'] or meta.get('manual_stop'):flags['incomplete']+=1
    rows=[]
    for bus in SIDE:
        for j in range(1,8):
            for k in ['mit_tx','feedback']:
                raw=stats[bus,j,k]
                if len(raw)<2:
                    flags['missing_stream']+=1
                    continue
                ns,q,v,tau=np.array(raw,dtype=np.int64).T
                dt=np.diff(np.r_[np.int64(meta['start_ns']),ns,np.int64(meta['end_ns'])])*1e-6
                if min(dt)<0 or max(dt)>=300:flags['time_discontinuity']+=1
                rows.append(dict(bus=bus,j=j,kind=k,count=len(q),max_gap_ms=max(dt),
                    p99_gap_ms=np.percentile(dt,99),q_repeat_pct=100*np.mean(np.diff(q)==0),
                    min_v_code=min(v),max_v_code=max(v),min_tau_code=min(tau),max_tau_code=max(tau)))
    with (folder/'summary.csv').open('w',newline='') as f:
        if rows:
            w=csv.DictWriter(f,rows[0].keys());w.writeheader();w.writerows(rows)
    print('Counts',dict(counts),'Review',dict(flags))
    print('Offline packet checks only. Does not identify the physical arm or certify motion safety.')
    return bool(flags)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    sys.exit(int(decode(p.parse_args().folder)))
