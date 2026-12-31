"""Read-only ROS 2 and SocketCAN capture for OpenArm. Plot only after capture."""
import argparse
from contextlib import ExitStack
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import selectors
import signal
import socket
import struct
import threading
import time

from arm_checks import ARMS
from check_can_feedback import IDS

ROOT = Path(__file__).resolve().parent / 'motion_logs'
SIDES = {'can0': 'right', 'can1': 'left'}
TOPICS = {s: f'/{s}_joint_trajectory_controller/controller_state' for s in ARMS}
# Ubuntu 24.04, 64-bit Linux. Kernel receive timestamp in CLOCK_REALTIME.
TIMESTAMP = getattr(socket, 'SO_TIMESTAMPNS', 35)
OVERFLOW = getattr(socket, 'SO_RXQ_OVFL', 40)
FIELDS = {
    'controller': 'reference_deg feedback_deg error_deg output_deg',
    'joints': 'position_deg velocity_deg_s effort_Nm',
    'can': 'bus id interval_ms socket_drops',
}
BASE = 'time_s stamp_ns side joint '


def stamp_ns(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def value(values, index, degrees=True):
    if index >= len(values) or not math.isfinite(values[index]):
        return math.nan
    return math.degrees(values[index]) if degrees else values[index]


def controller_rows(msg, side):
    # Pair reference and feedback from one controller update, not two ROS clocks.
    indices = {name: i for i, name in enumerate(msg.joint_names)}
    for joint, name in enumerate(ARMS[side], 1):
        i = indices.get(name)
        if i is None:
            continue
        ref = value(msg.reference.positions, i)
        fb = value(msg.feedback.positions, i)
        yield side, joint, ref, fb, fb-ref, value(msg.output.positions, i)


def joint_rows(msg):
    indices = {name: i for i, name in enumerate(msg.name)}
    for side, names in ARMS.items():
        for joint, name in enumerate(names, 1):
            i = indices.get(name)
            if i is not None:
                yield side, joint, value(msg.position, i), value(msg.velocity, i), value(msg.effort, i, False)


def receive(sock):
    frame, anc, flags, _ = sock.recvmsg(16, 128)
    if flags & socket.MSG_DONTROUTE:  # Ignore local CAN transmissions.
        return None
    if flags & (socket.MSG_CTRUNC | socket.MSG_TRUNC) or len(frame) != 16:
        raise RuntimeError('Truncated CAN frame or metadata')
    ident, size = struct.unpack_from('=IB', frame)
    if ident not in IDS or size != 8:
        return None
    stamp, drops = None, 0
    for level, kind, data in anc:
        if level != socket.SOL_SOCKET:
            continue
        if kind == TIMESTAMP:
            sec, ns = struct.unpack('@ll', data)
            stamp = sec*10**9 + ns
        elif kind == OVERFLOW:
            drops = struct.unpack('=I', data)[0]
    if stamp is None:
        raise RuntimeError('No kernel receive timestamp')
    return ident, stamp, drops


def can_sockets(stack):
    selector = stack.enter_context(selectors.DefaultSelector())
    filters = b''.join(struct.pack('=II', i, 0xC00007FF) for i in IDS)
    for bus in SIDES:
        sock = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        sock.setsockopt(socket.SOL_SOCKET, TIMESTAMP, 1)
        sock.setsockopt(socket.SOL_SOCKET, OVERFLOW, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
        sock.bind((bus,))
        sock.setblocking(False)
        selector.register(sock, selectors.EVENT_READ, bus)
    return selector


class Capture:
    def __init__(self, path, stack, real):
        self.path = path
        self.start = time.time_ns()
        self.files = {}
        self.writers = {}
        self.counts = {}
        self.stop = threading.Event()
        self.failure = None
        self.previous = {}
        for stream, fields in FIELDS.items():
            if stream == 'can' and not real:
                continue
            file = stack.enter_context((path / (stream+'.csv')).open('x', newline=''))
            self.files[stream] = file
            self.writers[stream] = csv.writer(file)
            self.writers[stream].writerow((BASE+fields).split())

    def write(self, stream, stamp, rows):
        if stamp < self.start:
            return
        offset = f'{(stamp-self.start)*1e-9:.9f}'
        for side, joint, *data in rows:
            self.writers[stream].writerow((offset, stamp, side, joint, *data))
            key = f'{stream}/{side}/J{joint}'
            self.counts[key] = self.counts.get(key, 0) + 1

    def frame(self, bus, ident, stamp, drops):
        if stamp < self.start:
            return
        key = bus, ident
        prev = self.previous.get(key)
        self.previous[key] = stamp
        gap = (stamp-prev)/1e6 if prev is not None else math.nan
        self.write('can', stamp, [(SIDES[bus], ident-0x10, bus, f'0x{ident:02X}', gap, drops)])

    def read_can(self, selector):
        flush = time.monotonic()
        try:
            while not self.stop.is_set():
                for key, _ in selector.select(.025):
                    for _ in range(256):
                        try:
                            event = receive(key.fileobj)
                        except BlockingIOError:
                            break
                        if event:
                            self.frame(key.data, *event)
                if time.monotonic()-flush >= 1:
                    self.files['can'].flush()
                    flush = time.monotonic()
        except Exception as exc:
            self.failure = exc
            self.stop.set()


def record(node, args, path, rclpy):
    from control_msgs.msg import JointTrajectoryControllerState
    from sensor_msgs.msg import JointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    with ExitStack() as stack:
        capture = Capture(path, stack, args.mode == 'real')
        for side, topic in TOPICS.items():
            def callback(msg, selected=side):
                capture.write('controller', stamp_ns(msg), controller_rows(msg, selected))
            node.create_subscription(JointTrajectoryControllerState, topic, callback, qos)
        node.create_subscription(JointState, '/joint_states', lambda m:
                                 capture.write('joints', stamp_ns(m), joint_rows(m)), qos)

        def request_stop(*_):
            capture.stop.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            stack.callback(signal.signal, sig, signal.signal(sig, request_stop))
        worker = None
        if args.mode == 'real':
            selector = can_sockets(stack)
            worker = threading.Thread(target=capture.read_can, args=(selector,), daemon=True)
            worker.start()
        start = last = time.monotonic()
        print('Recording to', path, ' | Ctrl+C to finish', flush=True)
        ready = False
        required = [f'{stream}/{s}/J{i}' for stream in capture.files for s in ARMS for i in range(1,8)]
        try:
            while rclpy.ok() and not capture.stop.is_set():
                now = time.monotonic()
                if args.seconds and now-start >= args.seconds:
                    break
                rclpy.spin_once(node, timeout_sec=.05)
                if now-last >= 1:
                    for stream in ('controller', 'joints'):
                        capture.files[stream].flush()
                    missing = [k for k in required if not capture.counts.get(k)]
                    if not ready and not missing:
                        print('Recording: both arms detected', flush=True)
                        ready = True
                    if not ready and int(now-start) % 5 == 0:
                        print('Waiting for data:', ', '.join(missing), flush=True)
                    last = now
        finally:
            capture.stop.set()
            if worker:
                worker.join()
            metadata = dict(mode=args.mode, domain=os.environ['ROS_DOMAIN_ID'],
                            start_ns=capture.start, end_ns=time.time_ns(), topics=TOPICS,
                            counts=capture.counts, missing=[k for k in required if not capture.counts.get(k)],
                            can_error=str(capture.failure) if capture.failure else None)
            (path/'session.json').write_text(json.dumps(metadata, indent=2)+'\n')
        return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', required=True, choices=('real','mock'))
    parser.add_argument('--seconds', type=float, help='Optional capture duration including ROS discovery')
    parser.add_argument('--output', type=Path, default=ROOT, help='Parent directory for each new session')
    parser.add_argument('--no-plot', action='store_true')
    args = parser.parse_args()
    if args.seconds is not None and not (math.isfinite(args.seconds) and args.seconds > 0):
        parser.error('Use a positive finite duration')
    domain = '78' if args.mode == 'real' else '77'
    if os.getenv('ROS_DOMAIN_ID') != domain:
        parser.error(f'{args.mode} requires ROS_DOMAIN_ID={domain}')
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    path = args.output.resolve() / (datetime.now().strftime('%Y%m%d_%H%M%S_%f_')+args.mode)
    path.mkdir(parents=True)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('openarm_motion_recorder', enable_rosout=False, start_parameter_services=False)
    try:
        metadata = record(node,args,path,rclpy)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print('Saved:',path, flush=True)
    if not metadata['counts']:
        raise SystemExit('No data. Check domain, ROS publishers and CAN interfaces.')
    if metadata['missing']:
        print('Missing streams:', ', '.join(metadata['missing']))
    if not args.no_plot:
        from motion_analysis import analyze
        analyze(path, 'right')
    if metadata['can_error'] or metadata['missing']:
        raise SystemExit(metadata['can_error'] or 'Incomplete capture. See session.json.')


if __name__ == '__main__':
    main()
