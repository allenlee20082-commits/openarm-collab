# OpenArm 2.0 右臂現場操作

每個終端先執行

```bash
cd ~/OpenArm_IK/OpenArm_Handoff/sim_reference
source /opt/ros/jazzy/setup.bash
source ~/openarm_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=77
```

## 隔離模擬

```bash
python3 -m unittest test_arm_checks
bash test_mock_ab.sh
```

測試腳本自動用獨立 DDS portBase 31000 啟動 mock、送 A、等 PASS、送 B、等 PASS、關閉。手動測試請先確認一般 77 域無其他機器人或控制來源，再用三個終端。

```bash
# 1
ros2 launch ./arm_only_bringup.launch.py hardware:=mock update_rate:=100
# 2 等待三個控制器 active
python3 ik_control_node.py --mode mock
# 3 等 Ready 後用下方 A 指令，等 PASS 再用 B
```

## 100 Hz 獨立測試

指定 `update_rate:=100` 使用 controllers_100hz.yaml，省略參數仍使用 750 Hz。變更只在新啟動時生效。現有實機若已運行，先依現場程序支撐雙臂、停止 IK 並安全停用舊 Bringup，確認舊程序已退出。切勿同時啟動兩套控制器。重新啟動會再次使能及歸零。

## 實機前置條件

**官方 OpenArmHW 啟動會 enable 雙臂、直接送零位命令，再做約兩秒歸零。** 即使只想預覽也會發生。若無法確認可安全承受這個動作，請勿啟動。停用會解除使能，先確保雙臂有支撐。不得依賴 Ctrl+C 或 Action cancel 作為急停。先核對兩側接線、馬達 ID、零點、固定、活動範圍、急停及唯一控制來源。沒有自動碰撞檢查。

每個實機終端完成頁首設定後都要切換

```bash
export ROS_DOMAIN_ID=78
```

終端 1 先檢查。已有系統時不可重複啟動或重設 CAN。確認只有自己要啟動的控制系統，且兩個介面均 DOWN 後才做初始化。

```bash
ros2 node list --no-daemon
ip -details link show type can
readlink -f /sys/class/net/can{0,1}/device
```

僅限確認右 can0、左 can1、介面未使用且 DOWN，並已完成現場安全檢查。

```bash
sudo ip link set can0 type can bitrate 1000000 &&
sudo ip link set can1 type can bitrate 1000000 &&
sudo ip link set can0 up &&
sudo ip link set can1 up &&
ip -details link show type can
```

核對兩側 mtu 16、UP、ERROR-ACTIVE、bitrate 1000000。已獲現場授權雙臂歸零才執行下列指令並依提示輸入 ENABLE ZERO BOTH。

```bash
ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
```

終端 2 先確認實際頻率為 100，再被動觀察 10 秒。檢查兩側 14 個 ID 的數量和最大間隔。缺失或間隔達 300 ms 會標示 STOP。這是主機接收時間的抽樣，無法保證後續每軸資料持續更新。先前 J7 延遲問題尚待實機複驗。完成通訊與現場安全評估之前，只做預覽，不進入後續運動步驟。

```bash
ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate
python3 check_can_feedback.py
ip -details -statistics link show type can
```

終端 2 確認兩個 OpenArmHW active，僅有 broadcaster 和左右 JTC active，14 組手臂關節，無 finger。若回授或方向有疑問，停止測試。

```bash
ros2 control list_hardware_components -v
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states --once
python3 ik_control_node.py --mode real
```

終端 3 等 Ready 後送 A 或 B。預覽皆從當前實測姿態求解。要測 A→B，先預覽 A，按 Ctrl+C 結束終端 2 的預覽，保持 Bringup。終端 2 執行

```bash
python3 ik_control_node.py --mode real --execute
```

終端 3 在 Ready 後只送 A。終端 2 核對目標與路徑，確認現場安全後輸入畫面上的 MOVE 與隨機碼。每次最多一個 Goal。等 PASS，再從 A 預覽 B，重新啟動 --execute，送 B 並重新確認。不要重啟 Bringup 來切換目標。

## 終端 3 單次發布

A

```bash
ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.01, -0.1525, 0.266, 0.0, 0.0, 0.0]}'
```

B

```bash
ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.02, -0.1525, 0.271, 0.0, 0.0, 0.0]}'
```

## 判讀

初次雙臂每軸距零位須 ≤3°。續測只接受同一 /joint_states publisher、上次通過後 300 秒內、雙臂每軸漂移 ≤0.3°。逾時或失敗先調查，勿盲目回零。每次限制 25°，實機規劃峰值 0.025 rad/s，至少 8 秒，20 ms 三次插值。這些限制不涵蓋驅動的啟動歸零。

成功後取新回授，逐軸計算實測減目標，再用 FK 比較 world 到 openarm_right_ee_base_link。最大關節誤差 ≤1°、位置誤差 ≤5 mm、姿態誤差 ≤2° 才顯示 PASS。編碼器 FK 不代表外部量測精度。時間戳檢查無法判定每顆馬達是否更新 CAN 資料。

## 連續目標模式

不需要重啟 Bringup。修改後須重開 IK 節點，既有預覽可用 Ctrl+C 結束。從上次超標的位置無法直接續測，請先排查持續追蹤誤差。可用以下唯讀指令核對控制器位置目標與關節回授。

```bash
python3 inspect_right_hold.py
python3 ik_control_node.py --mode real
```

完成現場安全檢查且符合原有起點與誤差限制後，可選擇下列指令取代單次執行模式。

```bash
python3 ik_control_node.py --mode real --execute --continuous
```

每次只發布一筆。逐次檢查預覽並在 60 秒內輸入新確認碼。等到 PASS 及 Ready for next target 再發布下一筆。忙碌時收到的目標會被忽略。每次使用當前實測姿態重算。前次超標或監測異常時停止，沒有自動重試或歸零。

實機預覽及執行均開啟唯讀 SocketCAN，依 can0、can1 的 0x11 至 0x17 八位元組資料框核心時間戳檢查 300 ms 間隔。這只檢查封包抵達，不保證驅動已採用該筆數值。運動中偵測異常會嘗試取消 Goal，取消不保證實體停止。Action 完成後最多等待 3 秒取得連續 0.5 秒、至少 20 筆、相鄰不超過 50 ms、雙臂每軸峰谷差 ≤0.1° 的區間。右臂每筆都必須符合 1°、5 mm、2° 的原始限制。
