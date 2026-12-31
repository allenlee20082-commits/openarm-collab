"""Supervise the two passive recorders for one operator-confirmed point."""

from contextlib import contextmanager, ExitStack
from datetime import datetime
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


ROOT = Path(__file__).resolve().parent.parent
STARTUP_TIMEOUT = 15
PRE_SECONDS = 3
POST_SECONDS = 5
CAPTURE_LIMIT = '210'


def start_recorder(stack, log, script, finish_signal, *args):
    output = stack.enter_context(log.open('x'))
    process = subprocess.Popen(
        [sys.executable, str(ROOT / script), *args], cwd=ROOT,
        stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    stack.callback(finish_recorder, process, finish_signal)
    return process


def finish_recorder(process, finish_signal):
    if process.poll() is None:
        process.send_signal(finish_signal)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def read_metadata(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


@contextmanager
def record_point(pose, *, success_result='PASS', joint_test=None):
    parent = ROOT / 'motion_logs'
    parent.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_point_'), dir=parent))
    print(f'正在啟動 ROS 與 CAN 錄製。資料夾 {folder}', flush=True)
    metadata = {'target_xyz_m_rpy_deg': pose, 'point_result': 'NOT_STARTED',
                'expected_success_result': success_result}
    if joint_test is not None:
        metadata['joint_test'] = joint_test
    recorders = {}

    def check_active():
        for name, process in recorders.items():
            if process.poll() is not None:
                raise RuntimeError(f'{name} 錄製已停止。請查看 {folder / (name + ".log")}')

    try:
        with ExitStack() as stack:
            ros_log = folder / 'ros.log'
            wire_log = folder / 'wire.log'
            recorders['wire'] = start_recorder(
                stack, wire_log, 'diagnostics/socket_trace.py', signal.SIGUSR1,
                '--output', str(folder / 'wire'), '--seconds', CAPTURE_LIMIT, '--finish-on-sigusr1',
            )
            recorders['ros'] = start_recorder(
                stack, ros_log, 'motion_recorder.py', signal.SIGTERM,
                '--mode', 'real', '--output', str(folder / 'ros'), '--seconds', CAPTURE_LIMIT, '--no-plot',
            )

            deadline = time.monotonic() + STARTUP_TIMEOUT
            while True:
                check_active()
                if ('Both buses: all TX and RX IDs seen' in wire_log.read_text()
                        and 'Recording: both arms detected' in ros_log.read_text()):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'未收到完整 ROS 與 CAN 資料。請查看 {ros_log} 和 {wire_log}')
                time.sleep(.1)

            print(f'兩套錄製器已收到資料，先保留 {PRE_SECONDS} 秒回授。', flush=True)
            time.sleep(PRE_SECONDS)
            check_active()
            metadata['point_start_ns'] = time.time_ns()
            metadata['point_result'] = 'STOP'
            try:
                yield check_active
                metadata['point_result'] = success_result
            finally:
                metadata['point_end_ns'] = time.time_ns()
                print(f'點位流程結果 {metadata["point_result"]}，保留 {POST_SECONDS} 秒回授。', flush=True)
                time.sleep(POST_SECONDS)
                metadata['post_end_ns'] = time.time_ns()
    finally:
        code = {name: process.returncode for name, process in recorders.items()}
        ros_sessions = list((folder / 'ros').glob('*/session.json'))
        ros = read_metadata(ros_sessions[0]) if len(ros_sessions) == 1 else {}
        wire = read_metadata(folder / 'wire/info.json')
        complete = (
            code == {'ros': 0, 'wire': 0}
            and ros.get('missing') == [] and not ros.get('can_error')
            and wire.get('completed') and not wire.get('manual_stop')
            and 'post_end_ns' in metadata
            and all(stream.get('end_ns', 0) >= metadata['post_end_ns'] for stream in (ros, wire))
        )
        metadata.update(recorder_exit_codes=code, recording_complete=bool(complete))
        (folder / 'point.json').write_text(json.dumps(metadata, indent=2) + '\n')
        status = 'ROS 與 CAN 錄製已儲存' if complete else '已保留錄製檔，資料可能不完整，請查看兩個 .log 與 point.json'
        print(f'{status}\n{folder}', flush=True)
