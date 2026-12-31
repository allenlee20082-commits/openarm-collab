"""Offline tests. No ROS initialization or CAN access."""
import unittest
from xml.etree import ElementTree as ET
from unittest.mock import Mock, patch
from types import SimpleNamespace
import numpy as np
from arm_checks import validate, LOCAL
from check_kinematics import model
from trajectory_client import TrajectoryClient
from ik_control_node import IKControlNode


class Guards(unittest.TestCase):
    def test_config(self):
        for mode in ('mock','real'):
            root = ET.parse(LOCAL.parent/'arm_only_config'/f'{mode}.urdf').getroot()
            validate(root,mode)
            for path,key in [("joint[@name='openarm_right_joint7']/axis",'xyz'),
                             ("joint[@name='openarm_left_joint4']/limit",'upper'),
                             ('joint/parent','link')]:
                elem = root.find(path)
                old = elem.get(key)
                elem.set(key,'invalid')
                with self.assertRaises(RuntimeError):
                    validate(root,mode)
                elem.set(key,old)
            root.find("ros2_control/hardware/param[@name='hand']").text='true'
            with self.assertRaises(RuntimeError):
                validate(root,mode)

    def test_no_send(self):
        n = Mock(robot=model(),real=True,preview=True,used=False,duration=None,left=np.zeros(7))
        n.verify.return_value = np.zeros(7)
        n.plan = lambda *args: TrajectoryClient.plan(n,*args)
        target = np.array([.01,-.1525,.266,0,0,0])
        IKControlNode.run_target(n,target)
        n.execute.assert_not_called()
        start = np.zeros(7)
        goal = model().solve('right',target[:3],np.eye(3),start)
        self.assertGreater(n.plan(start,goal),17.9)
        for q,sec in [(goal,5),(goal*2,None),(np.full(7,np.nan),None)]:
            with self.assertRaises(ValueError):
                n.plan(start,q,sec)
        n.preview = False
        with patch('select.select',return_value=([1],[],[])), patch('sys.stdin.isatty',return_value=True), patch('builtins.input',return_value='no'):
            with self.assertRaisesRegex(RuntimeError,'Declined'):
                TrajectoryClient.execute(n,goal,start,solve=Mock())
            with self.assertRaisesRegex(RuntimeError,'disabled'):
                TrajectoryClient.execute(n,goal,start,solve=Mock())
        n.action.send_goal_async.assert_not_called()

    def test_stale(self):
        n = Mock(q=np.zeros(7),stamp=1,received=0.)
        n.get_clock().now.return_value = SimpleNamespace(nanoseconds=400000001)
        with self.assertRaises(RuntimeError):
            TrajectoryClient.current(n)


class MotionChecks(unittest.TestCase):
    def test_can_receive_and_latched_gap(self):
        import socket
        import struct
        from motion_checks import CanGuard, TIMESTAMP, IDS, GAP
        guard = CanGuard.__new__(CanGuard)
        rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
        with rx, tx:
            rx.setsockopt(socket.SOL_SOCKET,TIMESTAMP,1)
            rx.setblocking(False)
            guard.sockets = {'can0':rx}
            guard.last = {('can0',i):None for i in IDS}
            for i in IDS:
                tx.send(struct.pack('=IB3x8x',i,8))
            guard.check()
            latest = guard.last['can0',0x17]
            with self.assertRaisesRegex(RuntimeError,'J7'):
                guard.record('can0',0x17,latest+GAP)
            guard.last['can0',0x17] = None
            with self.assertRaisesRegex(RuntimeError,'J7'):
                guard.check()

    def test_stable_window(self):
        from motion_checks import StableWindow
        win = StableWindow()
        for i in range(50):
            self.assertFalse(win.add(i*10**7,np.zeros(14)))
        self.assertTrue(win.add(500000000,np.zeros(14)))
        self.assertFalse(win.add(510000000,np.full(14,.01)))
        self.assertFalse(win.add(700000000,np.zeros(14)))

    def test_measured_A_fails_even_when_stable(self):
        from ik_control_node import validate_settled
        q = np.deg2rad([-7.17534846,.06130201,-.40995504,17.16808983,.42078438,9.99228737,-.06339888])
        measured = np.deg2rad([-5.7156,-.0109,-.1421,15.6824,1.0819,8.4477,-.7104])
        for samples in ([measured]*51,[measured]+[q]*50):
            with self.assertRaisesRegex(RuntimeError,'tolerance'):
                validate_settled(model(),samples,q,np.array([.01,-.1525,.266]),np.eye(3))

    def test_pass_required_for_next_goal(self):
        import tempfile
        from pathlib import Path
        n = Mock(robot=model(),real=True,preview=False,left=np.zeros(7),duration=None,previous_pass=False)
        n.source_id.return_value = 'test'
        n.check_start = lambda seed, **options: IKControlNode.check_start(n,seed,**options)
        n.plan = lambda *args: TrajectoryClient.plan(n,*args)
        n.verify.return_value = np.zeros(7)
        def finish(q,*args):
            n.settled = np.tile(q,(51,1))
            n.verify.return_value = q.copy()
            return q,q
        n.execute.side_effect = finish
        with tempfile.TemporaryDirectory() as tmp, patch('ik_control_node.RECEIPT',Path(tmp)/'pass'):
            for x,z in ((.01,.266),(.02,.271)):
                IKControlNode.run_target(n,np.array([x,-.1525,z,0.,0.,0.]))
            self.assertEqual(n.execute.call_count,2)
            n.verify.return_value[0] += .02
            with self.assertRaisesRegex(RuntimeError,'Outside'):
                IKControlNode.run_target(n,np.array([.01,-.1525,.266,0.,0.,0.]))
            self.assertEqual(n.execute.call_count,2)

    def test_can_worker_during_ros_wait(self):
        from motion_checks import CanGuard
        from contextlib import ExitStack
        import threading
        import time
        guard = CanGuard.__new__(CanGuard)
        guard.resources = ExitStack()
        guard.stop = threading.Event()
        guard.failure = None
        guard.last = {}
        guard.check = Mock()
        guard.start()
        try:
            time.sleep(1.06)
            guard.assert_healthy()
            self.assertGreater(guard.check.call_count,10)
            guard.check.side_effect = RuntimeError("can0 J4 gap")
            guard.worker.join(timeout=1)
            with self.assertRaisesRegex(RuntimeError,"can0 J4 gap"):
                guard.assert_healthy()
        finally:
            guard.close()
