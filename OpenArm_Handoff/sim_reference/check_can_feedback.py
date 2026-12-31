"""Passive SocketCAN arrival monitor. No motor commands or ROS calls."""
import selectors
import socket
import struct
import time

IDS = range(0x11, 0x18)
BUSES = ('can0', 'can1')
WINDOW = 10.0


def report(samples, start, end):
    failed = False
    for (bus, ident), times in samples.items():
        stamps = [start, *times, end]
        gap = max(b-a for a,b in zip(stamps, stamps[1:]))
        stale = not times or gap >= .3
        failed |= stale
        print(f'{bus} J{ident-16} 0x{ident:02X} RX={len(times):5d} '
              f'max_gap={gap*1000:7.2f} ms' + (' STOP' if stale else ''))
    return int(failed)


def main():
    samples = {(bus,i):[] for bus in BUSES for i in IDS}
    filters = b''.join(struct.pack('=II',i,0xC00007FF) for i in IDS)
    with selectors.DefaultSelector() as selector:
        for bus in BUSES:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            sock.bind((bus,))
            selector.register(sock, selectors.EVENT_READ, bus)
        start = time.monotonic()
        end = start + WINDOW
        while time.monotonic() < end:
            for key,_ in selector.select(max(0,end-time.monotonic())):
                ident, size = struct.unpack_from('=IB',key.fileobj.recv(16))
                now = time.monotonic()
                if size == 8 and now <= end and (key.data,ident) in samples:
                    samples[key.data,ident].append(now)
        return report(samples,start,end)


if __name__ == '__main__':
    raise SystemExit(main())
