"""Offline tests, no ROS initialization or physical CAN access."""
from contextlib import ExitStack
import csv
import math
from pathlib import Path
import socket
import struct
import tempfile
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock

from arm_checks import ARMS
from motion_recorder import Capture, controller_rows, joint_rows, receive, TIMESTAMP, OVERFLOW


class RecorderTests(unittest.TestCase):
    def test_same_message_and_joint_order(self):
        names = ARMS['right'][::-1]
        point = lambda angle: Obj(positions=[0]*6+[math.radians(angle)])
        msg = Obj(joint_names=names, reference=point(5), feedback=point(3), output=point(4))
        side, joint, ref, actual, error, output = next(controller_rows(msg,'right'))
        self.assertEqual((side,joint),('right',1))
        self.assertAlmostEqual(error,-2.)
        self.assertAlmostEqual(output,4.)
        js = Obj(name=names, position=[], velocity=[0]*6+[math.pi], effort=[0]*6+[-1.2])
        _, _, pos, vel, torque = next(joint_rows(js))
        self.assertTrue(math.isnan(pos))
        self.assertEqual((vel,torque),(180.,-1.2))

    def test_independent_intervals(self):
        with tempfile.TemporaryDirectory() as directory:
            with ExitStack() as stack:
                log = Capture(Path(directory),stack,True)
                log.frame('can0',17,log.start,0)
                log.frame('can1',17,log.start+1_000_000,0)
                log.frame('can0',18,log.start+2_000_000,0)
                log.frame('can0',17,log.start+9_000_000,1)
            with (log.path/'can.csv').open() as f:
                rows = list(csv.DictReader(f))
            self.assertTrue(all(math.isnan(float(r['interval_ms'])) for r in rows[:3]))
            self.assertEqual(float(rows[-1]['interval_ms']),9.)
            self.assertEqual(rows[-1]['socket_drops'],'1')

    def test_kernel_timestamp(self):
        sock = Mock()
        frame = struct.pack('=IB3x8x',0x17,8)
        anc = [(socket.SOL_SOCKET,TIMESTAMP,struct.pack('@ll',22,123)),
               (socket.SOL_SOCKET,OVERFLOW,struct.pack('=I',8))]
        sock.recvmsg.return_value = (frame,anc,0,None)
        self.assertEqual(receive(sock),(23,22000000123,8))
        sock.recvmsg.return_value = (frame,anc,socket.MSG_DONTROUTE,None)
        self.assertIsNone(receive(sock))
