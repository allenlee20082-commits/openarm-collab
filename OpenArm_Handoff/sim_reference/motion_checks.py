"""Receive-only Classic CAN guard and post-action stability window."""
from collections import deque
from contextlib import ExitStack
import socket
import struct
import time
import threading

import numpy as np

from arm_checks import require
from check_can_feedback import BUSES, IDS

# Linux SO_TIMESTAMPNS_OLD on the 64-bit Ubuntu target.
TIMESTAMP = getattr(socket, 'SO_TIMESTAMPNS', 35)
GAP = 300_000_000


class CanGuard:
    def __init__(self):
        self.last = {(bus,i):None for bus in BUSES for i in IDS}
        self.sockets = {}
        self.resources = ExitStack()
        self.stop = threading.Event()
        self.worker = None
        self.failure = None
        self.checked = None
        filters = b''.join(struct.pack('=II',i,0xC00007FF) for i in IDS)
        try:
            for bus in BUSES:
                sock = self.resources.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
                sock.setsockopt(socket.SOL_SOCKET, TIMESTAMP, 1)
                sock.bind((bus,))
                sock.setblocking(False)
                self.sockets[bus] = sock
        except BaseException:
            self.close()
            raise

    def start(self):
        # Drain both queues even during ROS graph discovery and blocking service waits.
        deadline = time.monotonic_ns()+GAP
        while None in self.last.values():
            self.drain()
            if time.monotonic_ns()>=deadline:
                missing = [f"{bus} J{i-16}" for (bus,i),t in self.last.items() if t is None]
                raise RuntimeError(f"CAN startup timeout (300 ms), missing: {missing}")
            if None in self.last.values():
                time.sleep(.005)
        self.check()
        self.checked = time.monotonic()
        self.worker = threading.Thread(target=self._run, name="can-receiver", daemon=True)
        self.worker.start()

    def _run(self):
        try:
            while not self.stop.wait(.01):
                self.check()
                now = time.monotonic()
                require(now-self.checked < GAP/1e9, "CAN reader stalled")
                self.checked = now
        except Exception as exc:
            self.failure = exc

    def assert_healthy(self):
        if self.failure is not None:
            raise RuntimeError(f"CAN monitor stopped: {self.failure}") from self.failure
        require(self.worker is not None and self.worker.is_alive()
                and time.monotonic()-self.checked < GAP/1e9, "CAN reader unavailable or stalled")

    def close(self):
        self.stop.set()
        if self.worker is not None and self.worker.is_alive():
            self.worker.join()
        self.resources.close()

    def record(self,bus,ident,stamp):
        key = (bus,ident)
        old = self.last[key]
        if old is not None:
            delta = stamp-old
            reason = "timestamp reversed" if delta < 0 else "gap"
            require(0 <= delta < GAP,
                    f"CAN {reason}: {bus} J{ident-16}, delta={delta/1e6:.3f} ms, "
                    f"read age={(time.time_ns()-stamp)/1e6:.3f} ms")
        self.last[key] = stamp

    def drain(self):
        for bus,sock in self.sockets.items():
            for _ in range(4096):
                try:
                    frame,anc,flags,_ = sock.recvmsg(16,128)
                except BlockingIOError:
                    break
                require(not flags & (socket.MSG_DONTROUTE | socket.MSG_CTRUNC | socket.MSG_TRUNC),
                        f"Local or truncated CAN feedback on {bus}")
                ident,size = struct.unpack_from('=IB',frame)
                require(len(frame)==16 and size==8 and ident in IDS, "Invalid CAN feedback")
                stamps = [struct.unpack('@ll',data) for level,kind,data in anc
                          if level==socket.SOL_SOCKET and kind==TIMESTAMP]
                require(len(stamps)==1, "Missing kernel CAN timestamp")
                sec,ns = stamps[0]
                self.record(bus,ident,sec*10**9+ns)
            else:
                raise RuntimeError("CAN receive backlog")

    def check(self):
        self.drain()
        now = time.time_ns()
        for (bus,ident),stamp in self.last.items():
            require(stamp is not None and 0<=now-stamp<GAP,
                    f"Missing/stale CAN feedback: {bus} J{ident-16}")


class StableWindow:
    def __init__(self):
        self.samples = deque()

    def add(self,stamp,both):
        if self.samples and stamp-self.samples[-1][0] > 50_000_000:
            self.samples.clear()
        self.samples.append((stamp,both.copy()))
        while len(self.samples)>1 and stamp-self.samples[1][0]>=500_000_000:
            self.samples.popleft()
        return (len(self.samples)>=20 and stamp-self.samples[0][0]>=500_000_000
                and np.max(np.ptp([q for _,q in self.samples],axis=0))<=np.deg2rad(.1))
