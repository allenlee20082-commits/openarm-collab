#!/usr/bin/env bash
# Right-arm point tool. Before the first command, see OPENARM_IK_HANDOFF.md.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
openarm_entry="$PWD/openarm_point.sh"

usage() {
    cat <<'USAGE'
OpenArm 2.0 實機右臂

開啟操作選單
  bash openarm_point.sh

也可以在 Ubuntu 檔案管理員用「以程式執行」開啟本檔。
選單可檢查、另開 Bringup 視窗、預覽、執行、錄製點位和右臂回零。

終端 1　初次檢查與啟動
  bash openarm_point.sh --check
  bash openarm_point.sh --bringup

檢查應看到 can0、can1 均為 UP、ERROR-ACTIVE、1 Mbps、MTU 16。
沿線確認 can0 接實體右臂、can1 接左臂。現場確認可安全回零後才啟動。
請在視窗點選「使能雙臂並回零」，確認後雙臂會動作。
已有 Bringup 就沿用，保留終端 1。

終端 2　輸入座標、預覽和確認，無需另開發布終端
  bash openarm_point.sh 0.020 -0.1525 0.266
  bash openarm_point.sh --execute 0.020 -0.1525 0.266
  bash openarm_point.sh --execute --record 0.020 -0.1525 0.266
  bash openarm_point.sh --home

參數是 world 座標 X Y Z（m），可加 Roll Pitch Yaw（度）。
省略姿態時使用 0 0 0。預設唯讀預覽。
預覽及現場安全確認完成後，才選 --execute。每次最多執行一個目標，
在視窗點選「執行這個右臂動作」，60 秒內未確認會停止。
--execute --record（選單 6）將 ROS 與 CAN 原始資料存到 motion_logs/。
選單 7 錄製並執行中繼點。看到 WAYPOINT OK 後，用 3 從實測姿態預覽下一點。
最後一點用 4 或 6，通過最終驗收才顯示 PASS。
選單 8 離線規劃連續多點軌跡。每行一點，最後用空白行完成。
  bash openarm_point.sh --plan-path --demo
--home 是右臂七軸回到已校正的 0°。回零也必須通過原有起點與續動驗證。
沒有桌面時，可在操作參數前加 --keyboard，使用原本的文字確認。
USAGE
}

bringup_running() {
    pgrep -x ros2_control_no >/dev/null ||
        pgrep -f '[/]ros2 launch .*arm_only_bringup[.]launch[.]py' >/dev/null
}

with_operator_button() {
    if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || ! command -v zenity >/dev/null; then
        printf '%s\n' '找不到可顯示確認對話框的桌面。可在指令前加 --keyboard 使用文字確認。' >&2
        return 2
    fi

    # The original processes still enforce their own confirmation and guards.
    # This isolated terminal supplies one response only after the local dialog.
    python3 - "$@" <<'PY'
import signal
import subprocess
import sys
import time

try:
    import pexpect
except ImportError:
    raise SystemExit("缺少 pexpect。請加 --keyboard 使用原本的文字確認。")


def relay(child, timeout=0.1):
    try:
        print(child.read_nonblocking(size=4096, timeout=timeout), end="", flush=True)
    except pexpect.TIMEOUT:
        pass
    except pexpect.EOF:
        return False
    return True


def main():
    kind, command, *arguments = sys.argv[1:]
    if kind == "bringup":
        prompt = (r"(?m)^WARNING: BOTH arms will ENABLE and AUTO-ZERO\. Verify calibration, "
                  r"support, wiring, clear area and E-stop\. Type (ENABLE ZERO BOTH): ")
        title = "OpenArm 雙臂回零確認"
        label = "使能雙臂並回零"
        message = (
            "確認後雙臂會使能並自動回零。\n\n"
            "請在現場確認已校正、支撐可靠、掃掠空間淨空，且急停可用。\n"
            "沿線核對 can0 接實體右臂、can1 接實體左臂。"
        )
    else:
        prompt = (r"(?m)^Check both arms, swept volume, calibration, sole command source "
                  r"and E-stop\. Type (MOVE [0-9a-f]{6}): ")
        message = "確認雙臂掃掠空間淨空、校正及急停可用，且此處是唯一命令來源。"
        if kind == "home":
            title = "OpenArm 右臂回零確認"
            label = "右臂回到七軸零位"
            message = "右臂將回到既有的七軸 0°，左臂維持原本的保持目標。\n\n" + message
        else:
            title = "OpenArm 單次右臂動作確認"
            label = "執行這個右臂動作"
            if kind == "waypoint":
                title = "OpenArm 右臂中繼點確認"
                message = "本次是中繼點。通過後仍須另外預覽和確認下一段。\n\n" + message

    interrupted = False
    child = pexpect.spawn(command, arguments, encoding="utf-8", codec_errors="replace", echo=False)

    def stop_child(_signum, _frame):
        nonlocal interrupted
        if not interrupted:
            interrupted = True
            if child.isalive():
                child.kill(signal.SIGINT)

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_child)

    result = child.expect([prompt, pexpect.EOF, pexpect.TIMEOUT], timeout=55 if kind in ("record", "waypoint") else 35)
    print(child.before, end="", flush=True)
    if result == 0 and not interrupted:
        answer = child.match.group(1)
        deadline = time.monotonic() + 60
        preview = child.before.rfind("PREVIEW world -> openarm_right_ee_base_link")
        if kind != "bringup" and preview == -1:
            print("STOP 找不到這次的點位預覽，已取消。", flush=True)
            child.sendline("")
        else:
            if kind != "bringup":
                message = child.before[preview:].strip() + "\n\n" + message
            try:
                command = ["zenity", "--question", "--default-cancel", "--no-markup",
                           "--timeout=60", "--width=650", "--title=" + title,
                           "--ok-label=" + label, "--cancel-label=取消", "--text=" + message]
                dialog = subprocess.Popen(command, stdin=subprocess.DEVNULL)
            except OSError as exc:
                print(f"STOP 無法開啟確認視窗：{exc}", flush=True)
                if child.isalive():
                    child.sendline("")
            else:
                try:
                    while not interrupted and time.monotonic() < deadline and dialog.poll() is None:
                        if not relay(child):
                            break
                    if not interrupted and child.isalive():
                        approved = dialog.poll() == 0 and time.monotonic() < deadline
                        child.sendline(answer if approved else "")
                finally:
                    if dialog.poll() is None:
                        dialog.terminate()
                        try:
                            dialog.wait(timeout=1)
                        except subprocess.TimeoutExpired:
                            dialog.kill()
                            dialog.wait()
    elif result == 2:
        print("STOP 未收到預期的確認提示，已取消。", flush=True)
        stop_child(None, None)

    while relay(child):
        pass
    child.close()
    return child.exitstatus if child.exitstatus is not None else 1


raise SystemExit(main())
PY
}

openarm_menu() {
    if [[ ! -t 0 || ! -t 1 ]]; then
        if command -v gnome-terminal >/dev/null && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
            exec gnome-terminal --title="OpenArm 點位操作" -- bash "$openarm_entry"
        fi
        printf '%s\n' '請在終端執行 bash openarm_point.sh。' >&2
        return 2
    fi

    local choice pose_text
    local -a candidate=() previewed_pose=()
    while true; do
        printf '\n%s\n' 'OpenArm 2.0 實機右臂' \
            '1  檢查 CAN 和控制器' \
            '2  開啟 Bringup 視窗' \
            '3  輸入點位並預覽' \
            '4  執行剛才預覽的點位' \
            '5  右臂回到已校正零位（須通過起點檢查）' \
            '6  錄製並執行剛才預覽的點位' \
            '7  錄製並執行中繼點' \
            '8  離線預覽連續多點軌跡' \
            '0  離開選單，保留 Bringup'
        if (("${#previewed_pose[@]}")); then
            printf '上次預覽點位  %s\n' "${previewed_pose[*]}"
        fi
        choice=
        while [[ -z "$choice" ]]; do
            read -r -p '選擇 [0–8]：' choice || return 0
        done
        case "$choice" in
            1)
                bash "$openarm_entry" --check || true
                ;;
            2)
                if bringup_running; then
                    printf '%s\n' '已有控制器或 Bringup 程序，請沿用現有視窗。'
                elif command -v gnome-terminal >/dev/null && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
                    previewed_pose=()
                    gnome-terminal --title="OpenArm Bringup" -- bash "$openarm_entry" --bringup || true
                    printf '%s\n' '請在啟動確認視窗核對條件。雙臂可安全回零後，再點選確認。'
                else
                    printf '%s\n' '無法從這個終端另開視窗。請在另一個終端執行 bash openarm_point.sh --bringup。'
                fi
                ;;
            3)
                previewed_pose=()
                read -r -p '輸入 X Y Z（m），可加 Roll Pitch Yaw（度）：' pose_text || return 0
                read -r -a candidate <<< "$pose_text"
                if (("${#candidate[@]}" == 0)); then
                    printf '%s\n' '請輸入三個或六個數字。'
                elif bash "$openarm_entry" -- "${candidate[@]}"; then
                    previewed_pose=("${candidate[@]}")
                fi
                ;;
            4|6|7)
                if (("${#previewed_pose[@]}" == 0)); then
                    printf '%s\n' '請先用 3 預覽點位。'
                else
                    candidate=("${previewed_pose[@]}")
                    previewed_pose=()
                    if [[ "$choice" == 7 ]]; then
                        bash "$openarm_entry" --execute --record --waypoint -- "${candidate[@]}" || true
                    elif [[ "$choice" == 6 ]]; then
                        bash "$openarm_entry" --execute --record -- "${candidate[@]}" || true
                    else
                        bash "$openarm_entry" --execute -- "${candidate[@]}" || true
                    fi
                fi
                ;;
            5)
                previewed_pose=()
                bash "$openarm_entry" --home || true
                ;;
            8)
                bash "$openarm_entry" --plan-path || true
                ;;
            0)
                return 0
                ;;
            *)
                printf '%s\n' '請輸入 0 至 8。'
                ;;
        esac
    done
}

confirmation_ui=button
if [[ "${1:-}" == --keyboard ]]; then
    confirmation_ui=keyboard
    shift
fi

case "${1:-}" in
    "")
        openarm_menu
        exit 0
        ;;
    -h|--help)
        usage
        exit 0
        ;;
    --plan-path)
        shift
        exec nice -n 10 python3 -B diagnostics/plan_waypoints.py "$@"
        ;;
    --check|--bringup|--home)
        if [[ "$#" -ne 1 ]]; then
            printf '%s 不帶座標參數。\n' "$1" >&2
            exit 2
        fi
        ;;
esac

source diagnostics/field_env.bash

case "$1" in
    --check)
        ip -details link show type can
        for arm_bus in can0 can1; do
            usb_serial="/sys/class/net/$arm_bus/device/../serial"
            if [[ -r "$usb_serial" ]]; then
                printf '%s USB 序號 ' "$arm_bus"
                cat "$usb_serial"
            else
                printf '%s 未找到 USB 序號\n' "$arm_bus"
            fi
        done
        if pgrep -a -x ros2_control_no; then
            printf '%s\n' '已有控制器程序，請確認終端 1 的硬體模式和運行狀態。'
        else
            printf '%s\n' '目前沒有看見控制器程序。'
        fi
        exit 0
        ;;
    --bringup)
        if bringup_running; then
            printf '%s\n' '已有控制器或 Bringup 在跑，請保留原本的終端 1。' >&2
            exit 1
        fi
        printf '%s\n' '請依手冊核對實體側別、校正、支撐、掃掠範圍及急停，再回覆啟動提示。'
        if [[ "$confirmation_ui" == button ]]; then
            with_operator_button bringup ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
            exit $?
        fi
        exec ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
        ;;
    --execute)
        if [[ "$confirmation_ui" == button ]]; then
            if [[ "${2:-}" == --record && "${3:-}" == --waypoint ]]; then
                with_operator_button waypoint bash "$openarm_entry" --keyboard "$@"
            elif [[ "${2:-}" == --record ]]; then
                with_operator_button record bash "$openarm_entry" --keyboard "$@"
            else
                with_operator_button motion bash "$openarm_entry" --keyboard "$@"
            fi
            exit $?
        fi
        ;;
    --home)
        if [[ "$confirmation_ui" == button ]]; then
            with_operator_button home bash "$openarm_entry" --keyboard --home
            exit $?
        fi
        ;;
esac

# Python source comes from the here-document. During motion, explicitly use
# the operator's terminal for the original IK node's local confirmation prompt.
exec python3 - "$@" <<'PY'
import argparse
from contextlib import ExitStack
import math
import sys

parser = argparse.ArgumentParser(prog="bash openarm_point.sh", allow_abbrev=False)
movement = parser.add_mutually_exclusive_group()
movement.add_argument("--execute", action="store_true", help="允許單次實機動作，仍需當次確認")
movement.add_argument("--home", action="store_true", help="右臂七軸 0°，仍需通過起點驗證及當次確認")
parser.add_argument("--record", action="store_true", help="同步錄製 ROS 與 CAN，須搭配 --execute")
parser.add_argument("--waypoint", action="store_true", help="套用中繼點驗收，供選單 7 使用")
parser.add_argument("pose", nargs="*", type=float, metavar="VALUE")
options = parser.parse_args()
if options.record and not options.execute:
    parser.error("--record 須搭配 --execute。")
if options.waypoint and not options.execute:
    parser.error("--waypoint 須搭配 --execute。")
if options.home:
    if options.pose:
        parser.error("--home 不帶座標參數。")
else:
    if len(options.pose) not in (3, 6) or not all(map(math.isfinite, options.pose)):
        parser.error("請輸入有限的 X Y Z（m），或 X Y Z Roll Pitch Yaw（度）。")
    if len(options.pose) == 3:
        options.pose.extend([0.0, 0.0, 0.0])

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray
from check_kinematics import Robot
from ik_control_node import IKControlNode, WAYPOINT_JOINT_TOLERANCE_DEG
from trajectory_client import SIDE


class JointZeroModel(Robot):
    """Provide the one known joint solution for the right-arm home pose."""

    def home_pose(self):
        lo, hi = self.limits[SIDE].T
        if np.any(lo > 0) or np.any(hi < 0):
            raise RuntimeError("本機模型的關節限制不允許七軸全為 0°。")
        position, rotation, _ = self.fk(SIDE, np.zeros(7))
        if not np.allclose(rotation, np.eye(3), atol=1e-10, rtol=0):
            raise RuntimeError("本機模型的零位姿態與此回零配置不符。")
        return np.r_[position, np.zeros(3)]

    def solve(self, side, target_p, target_R, seed, tcp_xyz=None, tcp_R=None):
        if side != SIDE or tcp_xyz is not None or tcp_R is not None:
            return None
        position = self.home_pose()[:3]
        if (np.allclose(target_p, position, atol=1e-10, rtol=0)
                and np.allclose(target_R, np.eye(3), atol=1e-10, rtol=0)):
            return np.zeros(7)
        return None


class RecordedPointNode(IKControlNode):
    check_recording = None

    def plan(self, start, q, duration=None):
        if self.check_recording is not None:
            self.check_recording()
        return super().plan(start, q, duration)


def run_point(node, topic, pose, *, intermediate=False):
    # Preserve the established topic path for ordinary Cartesian targets.
    node.create_subscription(Float64MultiArray, topic, node.on_target, 1)
    publisher = node.create_publisher(Float64MultiArray, topic, 1)
    node.wait(lambda: publisher.get_subscription_count() > 0, 3)
    if (publisher.get_subscription_count() != 1 or node.count_subscribers(topic) != 1
            or node.count_publishers(topic) != 1 or node.pending is not None):
        raise RuntimeError("IK 目標通道出現其他發布端或訂閱者。")
    publisher.publish(Float64MultiArray(data=pose))
    node.wait(lambda: node.pending is not None, 3)
    if not np.array_equal(node.pending, pose):
        raise RuntimeError("收到的 IK 目標與本次輸入不同。")
    node.busy = True
    if intermediate:
        print(f"中繼點驗收，關節 ≤ {WAYPOINT_JOINT_TOLERANCE_DEG}°、FK ≤ 5 mm、姿態 ≤ 2°。", flush=True)
    node.run_target(node.pending, intermediate=intermediate, allow_waypoint=True)


def run_home(node, start):
    try:
        node.check_start(start)
    except RuntimeError as exc:
        if not str(exc).startswith("Outside initial 3 deg and no matching verified move"):
            raise
        angles = np.rad2deg(np.r_[start, node.left])
        index = int(np.argmax(np.abs(angles)))
        arm = "右臂" if index < 7 else "左臂"
        raise RuntimeError(
            f"回零未送出。{arm} J{index % 7 + 1} 目前為 {angles[index]:.2f}°，"
            "超出冷起點 ±3°，且沒有符合續動條件的 300 秒內 PASS 紀錄"
        ) from exc

    # run_target rechecks the start state using current feedback before execution.
    node.robot = JointZeroModel(node.robot.path)
    node.busy = True
    node.run_target(node.robot.home_pose())

with ExitStack() as cleanup:
    execute = options.execute or options.home
    if execute:
        try:
            terminal = cleanup.enter_context(open("/dev/tty", encoding="utf-8"))
        except OSError:
            parser.error("實機運動需要可供操作員確認的互動終端。")
        if not terminal.isatty():
            parser.error("實機運動需要可供操作員確認的互動終端。")
        cleanup.callback(setattr, sys, "stdin", sys.stdin)
        sys.stdin = terminal

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    cleanup.callback(rclpy.try_shutdown)
    try:
        node_type = RecordedPointNode if options.record else IKControlNode
        node = node_type(argparse.Namespace(mode="real", execute=execute, duration=None))
        cleanup.callback(node.destroy_node)
        try:
            print("正在檢查終端 1 的實機控制器與回授。", flush=True)
            node.start_monitor()
            start = node.verify()
            topic = "/ik/right/target"
            if node.count_subscribers(topic) or node.count_publishers(topic):
                raise RuntimeError("已有 IK 訂閱或目標發布端。先結束舊的 IK 與發布命令，保留 Bringup。")

            if options.home:
                run_home(node, start)
            elif options.record:
                from diagnostics.point_recording import record_point

                result = "WAYPOINT OK" if options.waypoint else "PASS"
                with record_point(options.pose, success_result=result) as check_recording:
                    node.check_recording = check_recording
                    run_point(node, topic, options.pose, intermediate=options.waypoint)
            else:
                run_point(node, topic, options.pose, intermediate=options.waypoint)
        finally:
            if node.can_guard is not None:
                node.can_guard.close()
    except KeyboardInterrupt:
        raise SystemExit("STOP 已中斷本次點位操作。請確認雙臂狀態。")
    except Exception as exc:
        raise SystemExit(f"STOP {exc}. 請確認實機狀態。")
PY
