"""All tests are synthetic or offline. No real CAN or ROS activation."""
import sys,struct,socket,csv,json,subprocess,tempfile,unittest,contextlib,io
from pathlib import Path
from unittest.mock import Mock,patch
from types import SimpleNamespace
import numpy as np
from decode_mit import parse,decode
from socket_trace import extract,FIELDS,TS,OV
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base.parent))
from trajectory_client import TrajectoryClient
from ik_control_node import IKControlNode,validate_settled
import ik_control_node as ik
from motion_checks import StableWindow
from check_kinematics import model,rpy
from xml.etree import ElementTree as ET

class Check(unittest.TestCase):
    def test_mit_installed(self):
        samples=subprocess.check_output([base/'bin/codec'],text=True).splitlines()
        self.assertEqual(len(samples),21)
        for row in samples:
            j,s,h=row.split()
            j=int(j);s=int(s)
            name,_,v=parse(j,True,bytes.fromhex(h))
            self.assertEqual(name,'mit_tx')
            self.assertEqual(v['q_code'],[0,32767,65535][1+s])
            for k in ['v_code','tau_code']:self.assertEqual(v[k],[0,2047,4095][1+s])
            self.assertEqual(v['kp_code'],int([70,70,70,60,10,10,10][j-1]/500*4095))
            self.assertEqual(v['kd_code'],int([2.75,2.5,2,2,.7,.6,.5][j-1]/5*4095))
    def test_earlier_j4_payload(self):
        d=bytes.fromhex('83107ff1eb6667ff')
        tx=parse(4,True,d)[2]
        self.assertAlmostEqual(tx['q_deg'],17.146768531)
        self.assertEqual(tx['kp_code'],491)
        self.assertEqual(tx['v_code'],2047)
        self.assertEqual(parse(4,False,d)[0],'other')
        rx=parse(20,False,bytes.fromhex('1482cd80086d1b17'))[2]
        self.assertAlmostEqual(rx['q_deg'],15.682353628)
        self.assertEqual(rx['status'],1)
        self.assertEqual(parse(4,True,b'\xff'*7+b'\xfc')[0],'lifecycle')
        self.assertEqual(parse(2047,True,bytes.fromhex('0400cc0000000000'))[0],'refresh')
        self.assertEqual(parse(20,True,d)[0],'other')
    def test_fake_recv(self):
        fake=Mock()
        fake.recvmsg.return_value=(struct.pack('=IB3x8s',4,8,b'12345678'),
          [(socket.SOL_SOCKET,TS,struct.pack('@ll',3,4)),(socket.SOL_SOCKET,OV,struct.pack('=I',2))],socket.MSG_DONTROUTE,None)
        a=extract(fake,'can0',26)
        self.assertEqual(a[0],3000000004)
        self.assertEqual(a[7],2)
    def test_synthetic_trace(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            meta=dict(interfaces={'can0':{'ifindex':'20'},'can1':{'ifindex':'21'}},start_ns=1,end_ns=30000000,completed=True,MSG_DONTROUTE=4)
            (root/'info.json').write_text(json.dumps(meta))
            h=[a.split()[-1] for a in (base/'data/codec.txt').read_text().splitlines()][1::3]
            with (root/'raw.csv').open('w') as f:
                w=csv.writer(f);w.writerow(FIELDS)
                for n in range(2):
                    for b in [0,1]:
                        for j in range(1,8):
                            for flag,id_,payload in [(4,j,h[j-1]),(0,j+16,'1'+str(j)+'80008008001b17')]:
                                w.writerow([int(1e7*(n+1)),0,'can'+str(b),20+b,hex(id_),8,flag,0,payload])
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertFalse(decode(root))
                meta['completed']=False
                (root/'info.json').write_text(json.dumps(meta))
                self.assertTrue(decode(root))
    def test_window_20_samples_and_range(self):
        win=StableWindow()
        for k in range(19):self.assertFalse(win.add(k*27_000_000,np.zeros(14)))
        self.assertTrue(win.add(513_000_000,np.zeros(14)))
        self.assertFalse(win.add(540_000_000,np.full(14,np.deg2rad(.1001))))
        self.assertFalse(win.add(590_000_001,np.zeros(14)))
    def test_limits_speed_time(self):
        n=SimpleNamespace(robot=model(),real=True)
        a=np.zeros(7)
        q=a.copy();q[3]=.1
        self.assertEqual(TrajectoryClient.plan(n,a,q),8)
        for val in [-.01,.45]:
            q[3]=val
            with self.assertRaises(ValueError):TrajectoryClient.plan(n,a,q)
        q[3]=.3
        for bad in (17,61,float('nan')):
            with self.assertRaises(ValueError):TrajectoryClient.plan(n,a,q,bad)
    def test_one_bad_sample(self):
        stub=Mock();q=np.zeros(7)
        for mm,angle,err in [(5.01,0,0),(0,2.01,0),(0,0,1.01),(4.99,1.99,.99)]:
            stub.fk.return_value=(np.array([mm/1000,0,0]),rpy(np.deg2rad([0,0,angle])),None)
            with contextlib.redirect_stdout(io.StringIO()):
                cs=self.assertRaisesRegex(RuntimeError,'Final tolerance') if max(mm/5,angle/2,err)>1 else contextlib.nullcontext()
                with cs:validate_settled(stub,[q,np.full(7,np.deg2rad(err))],q,np.zeros(3),np.eye(3))
    def test_receipt(self):
        n=Mock(previous_pass=False,left=np.zeros(7));n.source_id.return_value='one'
        q=np.zeros(7);q[3]=np.deg2rad(3)
        with tempfile.TemporaryDirectory() as tmp,patch.object(ik,'RECEIPT',Path(tmp)/'pass'),patch('time.monotonic',return_value=300.):
            IKControlNode.check_start(n,q)
            n.previous_pass=True
            with self.assertRaises(RuntimeError):IKControlNode.check_start(n,q)
            for source,start,delta,ok in [('one',0.,0.,True),('two',0.,0.,False),('one',-.01,0.,False),('one',1.,.301,False)]:
                ik.RECEIPT.write_text(json.dumps(dict(source=source,time=start,positions=np.r_[q,n.left+np.deg2rad(delta)].tolist())))
                with contextlib.nullcontext() if ok else self.assertRaises(RuntimeError):
                    IKControlNode.check_start(n,q)
    def test_cancel_request_does_not_confirm_stop(self):
        for pending in [True,False]:
            h=Mock(accepted=True);h.cancel_goal_async.return_value.result.return_value.goals_canceling=[1]
            n=Mock(goal_handle=None if pending else h,pending_goal=Mock() if pending else None)
            if pending:n.pending_goal.result.return_value=h
            with contextlib.redirect_stdout(io.StringIO()): TrajectoryClient.cancel(n)
            h.cancel_goal_async.assert_called_once()
            h.get_result_async.assert_not_called()
    def test_speed_spike_is_not_a_position_excursion(self):
        n=Mock(left=np.zeros(7));zero=np.zeros(7)
        TrajectoryClient.check_excursion(n,np.full(7,.1),zero,np.full(7,.2),zero)
        with self.assertRaises(RuntimeError):TrajectoryClient.check_excursion(n,np.full(7,.26),zero,np.full(7,.2),zero)
        with self.assertRaises(RuntimeError):TrajectoryClient.check_excursion(n,zero,zero,zero,np.full(7,.036))
if __name__=='__main__':unittest.main()
