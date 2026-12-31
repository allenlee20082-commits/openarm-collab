# OpenArm 2.0 右臂逆運動學控制交接手冊

2026-12-23｜Ubuntu 24.04｜ROS 2 Jazzy｜雙臂各七軸，未裝夾爪馬達

> **暫停實機運動，先核對左右臂。** 2026-12-23 現場觀察到確認右臂目標後，機器人自身左臂移動。右臂控制器接收了 Goal，CAN 量測顯示 can0 保持該目標。完成第 3 節的實體接線核對及修正前，請勿啟動實機、重發目標或以試動辨認左右。可執行第 2 節隔離 Mock。
>
> 先前曾有最大關節誤差約 1.547°、FK 位置偏差約 6.18 mm 的讀值。左右對應存疑時，右臂模型的 FK 與 PASS 均無法證明實體右臂到位。實體右臂 A → B 仍待驗證。不要為解除 STOP 而重啟、強制回零、修改成功紀錄或放寬門檻。

## 先選要做的事

| 我要做什麼 | 要幾個終端 | 照哪個順序 |
|---|---|---|
| **讓實體右臂移動** | **3 個，全部用 Domain 78**。終端 1 跑實機 Bringup，終端 2 跑 IK，終端 3 發布座標。若 Bringup 已開著，只需再開兩個 | 第 1 節設定環境 → 第 3 節核對實機 → 第 4、5 節先預覽 → 第 6 節確認後執行 |
| **跑自動 Mock 測試** | **1 個，用 Domain 77**。環境設定、單元測試和 `bash test_mock_ab.sh` 都在同一個終端執行 | 第 1 節設定環境 → 第 2 節跑自動測試，看到兩次 PASS |
| 手動操作 Mock | 3 個，全部用 Domain 77 | 第 1 節設定環境 → 第 2 節的手動操作 → 第 5 節發布座標 |

## 1. 設定環境，自動測試用一個終端，手動操作用三個

| 終端 | 工作 | 執行時機 |
|---|---|---|
| 1 | Bringup 和控制器 | 每套系統只啟動一次。已有實機 Bringup 就跳過啟動 |
| 2 | IK 預覽或執行、人工確認 | 同時只跑一個 IK 節點 |
| 3 | 發布目標、查詢回授 | 等終端 2 顯示 Ready，每次只送一筆 |

以下假設三個終端都在同一台機器。每個新終端先貼上整段，再選擇同一個 Domain。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
source /opt/ros/jazzy/setup.bash
source /home/openarm/openarm_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
```

**執行位置**　只跑第 2 節的自動測試時，在同一個空閒終端設定一次。手動操作時，才在終端 1、2、3 各設定一次。

模擬用 `export ROS_DOMAIN_ID=77`，實機用 `export ROS_DOMAIN_ID=78`。若接手既有系統，先核對各終端的 Domain、探索範圍與 DDS 設定。曾使用 SUBNET，請避免與本機隔離設定混用。

## 2. 先跑模擬

單一終端即可完成離線及隔離 Mock 測試。測試腳本使用獨立 DDS 通訊埠、自動啟動 100 Hz Mock、依序送 A 和 B、測後關閉。應看到兩次 PASS。

```bash
export ROS_DOMAIN_ID=77
python3 -m unittest test_arm_checks
bash test_mock_ab.sh
```

**執行位置**　任一空閒終端。整段在同一個終端執行。

若要手動操作，三個終端都設定 Domain 77，確認該域沒有其他控制系統。不要和自動測試混用。

**終端 1**

```bash
ros2 launch ./arm_only_bringup.launch.py hardware:=mock update_rate:=100
```

**執行位置**　終端 1（手動 Mock）。

**終端 2** 在控制器啟動完成後執行。終端 3 使用第 5 節的發布指令。

```bash
python3 ik_control_node.py --mode mock
```

**執行位置**　終端 2（手動 Mock）。等終端 1 啟動完成。

## 3. 實機 Bringup，僅限冷啟動

> **官方 OpenArmHW 在啟動時會使能雙臂，先送零位命令，再執行約兩秒的歸零動作。** 即使只想預覽，啟動 Bringup 也可能使雙臂移動。必須先確認校正、固定、支撐、左右接線、馬達 ID、完整運動空間、唯一控制來源與實體急停。無法確認時不要啟動。系統沒有自動碰撞檢查。

三個實機終端都執行：

```bash
export ROS_DOMAIN_ID=78
echo "$ROS_DOMAIN_ID"
```

**執行位置**　終端 1、2、3 各執行一次（實機）。

終端 1 先唯讀檢查。若已有控制器，不可重複啟動。若曾有錯側運動，請停止發送目標，保持人員遠離雙臂，不可帶電換線或直接停掉 CAN 介面。依現場程序由合格人員確保雙臂支撐、防止下墜、安全停機、隔離能源並確認後，才能接觸線材。可參考[設備能源隔離與驗證](https://www.osha.gov/etools/lockout-tagout/tutorial/application-energy-control)。


先用下列腳本一次完成唯讀查詢。腳本會載入實機環境，列出控制器、CAN 介面及 USB 序號，並保存檢查日誌。

```bash
cd ~/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/preflight.sh
```

**執行位置**　終端 1（實機啟動前）。跑完後核對實體線路。終端 2、3 此時可以先空著。

需要逐項查詢時，可用下方的手動指令。已跑完腳本就可跳到「先核對實體線路」。

```bash
ros2 node list --no-daemon --spin-time 3
pgrep -af 'ros2_control_node|ik_control_node.py|arm_only_bringup.launch.py'
ip -details -statistics link show type can
for bus in can0 can1; do
    dev="/sys/class/net/$bus/device"
    if [[ ! -r "$dev/../serial" ]]; then
        echo "$bus 無法取得 USB 序號，請勿啟動實機"
        continue
    fi
    printf '%s  USB=%s  serial=%s\n' "$bus" "$(basename "$(readlink -f "$dev")")" "$(cat "$dev/../serial")"
done
```

**執行位置**　終端 1（實機啟動前查詢）。

### 先核對實體線路

以與機器人面向相同的方向判定左右。這份設定將右臂目標送到 Linux 的 `can0`，左臂使用 `can1`。USB 插孔號碼、轉接器序號和 Linux 介面名是三種不同的資訊。程式只驗證設定和通訊狀態，無法偵測線纜另一端接的是哪隻手。

| 必須符合的對應 | 現場核對方式 |
|---|---|
| `can0` → 機器人自身右臂 | 沿右臂 CAN 線追到轉接器，核對其完整序號與上方 can0 輸出 |
| `can1` → 機器人自身左臂 | 沿左臂 CAN 線追到轉接器，核對其完整序號與上方 can1 輸出 |

**異常紀錄，不能用來指定正確接線。** 12 月 23 日 18:05 和 18:15，兩個轉接器的 USB 路徑互換，但 `can0` 兩次都是 `LAB_USB_CAN_SERIAL_A`，`can1` 兩次都是 `LAB_USB_CAN_SERIAL_B`。只交換 USB 插孔沒有改變右臂指令的接收轉接器。重新插拔後必須重讀序號。若右臂接 can1、左臂接 can0，或任一側無法確認，停止於此，由現場人員先修正並重新核對。

兩側都核對完成後，若既有控制器已運行且現場已排除異常，跳至第 4 節。兩側均為 Classic CAN、MTU 16、1 Mbps。若已正確 UP，跳過下段 CAN 設定。

**僅在兩側均 DOWN、未使用且已核對接線時**，由具備相應權限的現場人員設定。

```bash
sudo ip link set can0 type can bitrate 1000000 &&
sudo ip link set can1 type can bitrate 1000000 &&
sudo ip link set can0 up &&
sudo ip link set can1 up &&
ip -details link show type can
```

**執行位置**　終端 1（僅在上方條件成立時）。

確認兩側 UP、ERROR-ACTIVE、bitrate 1000000、mtu 16。現場人員授權雙臂歸零後才執行：

```bash
ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
```

**執行位置**　終端 1（實機冷啟動）。

提示出現時再次核對歸零條件，再輸入 `ENABLE ZERO BOTH`。保持此終端運行。**勿省略 update_rate:=100**，預設仍為 750 Hz，先前曾觀測到 J7 的回覆間隔超過 300 ms。

## 4. 實機檢查與唯讀預覽

終端 2，Domain 78，已有 Bringup 時從這裡開始。

```bash
ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate
ros2 control list_hardware_components -v
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states --once
python3 check_can_feedback.py
ip -details -statistics link show type can
```

**執行位置**　終端 2（實機，Domain 78）。

- 頻率應為 100。兩個 OpenArmHW 均 active，雙側 hand=false，14 個手臂 position 介面已 claimed。
- 只有 joint_state_broadcaster、left_joint_trajectory_controller、right_joint_trajectory_controller 三個 active，無夾爪控制器。
- CAN 監聽 10 秒。檢查 14 個 ID 都有回覆，沒有 STOP 或新增錯誤。先前 100 Hz 測試每軸約 2,000 筆，最大間隔約 10 ms，僅供比較。ROS 發布頻率本身不能證明各馬達都已更新。
- 若機器人已在保持位置，先用第 7 節確認誤差。異常先排查，不進入實機執行。

啟動唯讀 IK 節點，看到 `Ready real preview only` 後再從終端 3 發布。此模式不建立運動 Action Client。底層既有控制器仍可能持續出力。

```bash
python3 ik_control_node.py --mode real
```

**執行位置**　終端 2（實機唯讀預覽）。

## 5. 終端 3 發布目標

> 實機發布前先完成第 3 節核對。這裡的 `/ik/right/target` 固定走 `can0`。請勿以 A、B 目標測試哪一臂會動。

**同一條發布指令在不同模式有不同效果。** Mock 會模擬移動，real 預覽只求解，real 執行模式則會要求人工確認。發布前先檢查只有預期的訂閱者，並確認終端 2 的模式。

```bash
ros2 topic info /ik/right/target --verbose --no-daemon --spin-time 3
```

**執行位置**　終端 3。先確認終端 2 的模式及唯一訂閱者。

格式為 `[X, Y, Z, Roll, Pitch, Yaw]`。XYZ 單位 m，RPY 單位 degree。輸入為 world 絕對位姿，控制右臂 J7 child frame `openarm_right_ee_base_link`，TCP 偏移為零。未校正實體工具尖端。零關節角的理論位置約為 [0, -0.1525, 0.261] m。不要用 XYZ 全零當作回零指令。

**A 點**（10、−152.5、266 mm）

```bash
ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.010, -0.1525, 0.266, 0.0, 0.0, 0.0]}'
```

**執行位置**　終端 3。等終端 2 顯示 Ready。

**B 點**（20、−152.5、271 mm）。預覽時可單獨求解。實機 A → B 必須先看到 A 的 PASS，再等節點 Ready。

```bash
ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.020, -0.1525, 0.271, 0.0, 0.0, 0.0]}'
```

**執行位置**　終端 3。實機續測先確認 A 點已 PASS，且終端 2 已就緒。

`publishing #1` 只表示已發布。到終端 2 查看 PREVIEW、確認提示、PASS 或 STOP。預覽 A 後預覽 B 時，B 仍使用當時的實測姿態為 Seed。

## 6. 實機運動選項，排除定位誤差並完成現場確認後使用

先停止尚在等待訂閱者的發布命令。終端 2 用 Ctrl+C 結束預覽，保留終端 1 的 Bringup。以下二選一，勿同時執行。

**單次**，最多送一個 Goal 後結束。

```bash
python3 ik_control_node.py --mode real --execute
```

**執行位置**　終端 2（實機單次）。先結束同一終端的預覽。

**連續**，每次 PASS 後等待下一筆，每筆都要重新確認。

```bash
python3 ik_control_node.py --mode real --execute --continuous
```

**執行位置**　終端 2（實機連續，與單次二選一）。

1. 等待 Ready。終端 3 只發布一筆目標。
2. 終端 2 核對實測角度、IK 解、預估秒數、整條手臂的掃掠範圍和急停。安全條件有疑問就不要確認。
3. 在 60 秒內輸入畫面產生的 `MOVE`、一個半形空格及當次隨機碼。不可有前後空白。確認後程式重查雙臂回授及 IK，通過才發送。
4. 單次模式等待 PASS 後結束。連續模式等 PASS 與 `Ready for next target` 再發下一筆。忙碌期間收到的目標會被忽略。STOP 後不得繼續發送。

## 7. 位置驗證與停止條件

以下指令唯讀。第一條取樣約三秒，列出控制器目標、輸出、回授及 FK 誤差。第二條持續顯示 TF，按 Ctrl+C 結束查詢。

```bash
python3 inspect_right_hold.py
ros2 run tf2_ros tf2_echo world openarm_right_ee_base_link
```

**執行位置**　終端 3（實機唯讀查詢）。

關節誤差為回授減命令。FK 是編碼器推算結果，需另以量具或外部追蹤設備驗證實體精度。

| 檢查 | 現行限制 |
|---|---|
| 首次起點 | 雙臂每軸距校正零位 ≤3°。非零位續測須符合上一筆成功紀錄 |
| 續測 | 同一 joint_states 發布來源、300 秒內、雙臂各軸漂移 ≤0.3° |
| 實機軌跡 | 單軸變化 ≤25°，規劃峰值 ≤0.025 rad/s，8–60 秒，20 ms 三次插值 |
| 時效 | 個別 CAN 回覆間隔須小於 300 ms，另查 ROS 回授時效。CAN 封包抵達不保證已被驅動採用 |
| 穩定條件 | 3 秒內取得 0.5 秒穩定區間，至少 20 筆，取樣間隔 ≤50 ms，雙臂各軸峰谷差 ≤0.1° |
| 到位 PASS | 穩定區間內每筆最大關節誤差 ≤1°、FK 位置誤差 ≤5 mm、姿態誤差 ≤2° |

## 8. 常見問題與停機

| 訊息 | 處理 |
|---|---|
| Waiting for at least 1 matching subscription | 先 Ctrl+C 停止等待中的發布端，避免稍後自動送出。檢查兩端 Domain、探索設定、Ready 和訂閱者數量 |
| Declined | 人工確認未通過，未送出該 Goal。確認碼每次不同 |
| Final tolerance exceeded | 已有可能完成實際運動。記錄輸出，用 inspect_right_hold.py 核對持續偏差，停止續測 |
| Outside initial 3 deg | 超出近零範圍且無匹配的成功紀錄。連續模式也會攔截。先查上次 PASS、時間、來源和姿態 |
| CAN gap、stale、reader stalled | 停止測試，檢查 Bringup、CAN 接線、各軸間隔和系統負載。不要直接增加 timeout |
| STOP 或 Action 取消 | 確認實機狀態。IK 程序結束不代表馬達解除使能，控制器仍可能保持前一目標 |

發生非預期運動時依現場程序使用實體急停，人員遠離掃掠和下墜區。Ctrl+C 與軟體取消不能取代急停。正常收工先確認運動已停、停止發布及 IK，依現場程序確保雙臂受到可靠支撐，再由人員停止 Bringup。停用驅動會解除使能，重啟會再次歸零。

## 9. 程式與資料流

`/ik/right/target` → `ik_control_node.py` → `check_kinematics.py`（DLS IK、FK）→ `trajectory_client.py` → `/right_joint_trajectory_controller/follow_joint_trajectory` → 官方 JTC → OpenArmHW → CAN。

- `/joint_states` 提供 Seed 與實測角度，`/robot_description` 用於比對本地 `openarm_v20_bimanual.urdf`。
- `arm_only_bringup.launch.py` 選取 `arm_only_config/real.urdf` 或 `mock.urdf`，100 Hz 使用 `controllers_100hz.yaml`。
- `arm_checks.py` 驗證機構和硬體。若更動工具、URDF 或軸向，須重新核對模型與實體基準。
- `motion_checks.py` 背景接收 CAN、檢查穩定窗口。`check_can_feedback.py` 與 `inspect_right_hold.py` 為獨立診斷工具。
- 日常操作使用 `ik_control_node.py`，不要同時啟動舊版 `ik_real_test.py` 或其他運動來源。

## 10. 錄製關節與 CAN 曲線

### 離線預覽連續多點軌跡

在點位選單選 `8`。每行輸入一點，中繼點在前、最後一點在最後，按空白行開始規劃。也可執行 `bash openarm_point.sh --plan-path --demo` 跑四點範例。預設起點是雙臂模型零位。指定 `--seed-joints 錄製資料夾/joints.csv` 可改用錄製中的第一筆完整雙臂姿態。

每點沿用 DLS，整條軌跡用保形三次插值銜接。首尾速度為零，各中繼點的左右速度連續，關節遇到方向反轉時可在該軸降為零。終端列出各段的 XYZ 直線偏差、相對兩端姿態最短旋轉曲線的角度偏差，以及模型表面間距。有任務容許值時，可用 `--corridor-mm` 和 `--orientation-corridor-deg` 指定離線判定上限。全段結果存為 `diagnostics/path_plans/` 下的 100 Hz CSV 和圖表。

選項 `8` 是離線功能，執行時無需 Bringup。模型檢查使用固定左臂，取樣每 100 ms 和所有中繼時刻的非相鄰網格距離。工作區障礙、線束、取樣之間的距離、實機偏差與中繼通過驗收需在實機整合前另行驗證。

### 用隔離 Mock 回放整條多點軌跡

由雙臂模型零位規劃的 `trajectory.csv` 可以交給 Mock 回放。指定選項 `8` 剛印出的檔案位置。

```bash
cd ~/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/play_mock_path.sh diagnostics/path_plans/20261230_151722_5t9_8ew8/trajectory.csv
```

回放工具用獨立網路和共享記憶體，啟動雙臂 Mock 及 100 Hz 控制器。確認左右硬體外掛和初始關節角後，將完整軌跡送為一個 Action。終端顯示錄製資料夾，通過驗收時印出 `MOCK PATH PASS`。實機上的選項 `7` 仍以單段中繼的方式操作。

預設由 Bubblewrap 建立隔離。如果本機拒絕非特權命名空間，具 sudo 權限的操作員可使用 `bash diagnostics/play_mock_path.sh --sudo-isolation 軌跡.csv`。sudo 只用於建立隔離網路與共享記憶體，ROS 以原操作帳號啟動。若兩種方式都無法建立隔離，回放會停止。

### 用操作選單錄製一次點位

多點移動從終端 2 的選單開始。每個中繼點先選 `3` 預覽，再選 `7` 錄製並執行，並確認這一段。看到 `WAYPOINT OK` 後，用 `3` 預覽下一點。最後一點用 `4` 執行或 `6` 錄製並執行，通過後顯示 `PASS`。每個點使用當下實測角度重新求 IK。

選項 `7` 的試行門檻為關節 ≤1.6°、FK 位置 ≤5 mm、姿態 ≤2°，仍須通過 0.5 秒穩定回授及原起點、CAN、關節步幅與人工確認。續動仍要求紀錄在 300 秒內、回授來源相同、雙臂各軸距驗證姿態 ≤0.3°。每段掃掠空間由現場確認。看到 `STOP` 時先查明原因。

中繼點在 Action 結束後，會在原有的 3 秒期限內等待同一段 0.5 秒回授既穩定又達標。提早穩定但誤差超標時會繼續觀察；期限內沒有合格視窗仍會 `STOP`。

在終端 2 執行 `bash openarm_point.sh`。用選項 `3` 預覽點位，再選 `6` 錄製並執行。等兩套錄製器收到資料，保留 3 秒回授後，依原本流程核對預覽並確認動作。錄製未就緒時會停止這次點位流程。

點位流程回報 `PASS` 或 `STOP` 後，選單會保留 5 秒回授並顯示 `motion_logs/*_point_*` 的資料夾。`ros/` 存關節和控制器 CSV，`wire/raw.csv` 存 CAN TX/RX，`point.json` 記錄目標和錄製狀態。圖表與封包解碼可在事後執行。選項 `4` 可照常執行單次點位。

### 手動錄製或靜態量測

另開終端 4。記錄器獨立於 IK，不發布目標、不啟動 Bringup、不改控制器。錄製前確認原有系統已在運行。只需做靜止量測時，不必啟動 IK。若系統已 STOP，保留當時紀錄，勿為收資料而強制再動。

### 實機錄製

```bash
cd ~/OpenArm_IK/OpenArm_Handoff/sim_reference
source /opt/ros/jazzy/setup.bash
source ~/openarm_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
python3 motion_recorder.py --mode real
```

**執行位置**　另開終端 4（選用，專門錄製）。

1. 等到 `Recording: both arms detected`，先錄至少 3 秒靜止資料。這行只表示已收到資料，不代表可以開始運動。
2. 若現場已有核准的測試，在整個測試過程中保持此終端錄製。記下抖動出現的時間、關節及當時的動作階段。
3. 測試結束後再錄 3 到 5 秒。只在終端 4 按一次 Ctrl+C。記錄器會關閉檔案、離線繪圖並印出完整路徑，不會停止 IK 或馬達。每次新建一個時間戳目錄，避免覆寫。
4. 只想錄固定秒數時，可改用 `python3 motion_recorder.py --mode real --seconds 30`。秒數包含 ROS 探索時間。加 `--no-plot` 可先只存 CSV。長時間測試建議分段，留意磁碟空間。

### 每次紀錄的檔案

輸出在 `motion_logs/年月日_時分秒_微秒_real/`。CSV 以 side、joint 分組，時間為相對起始的 time_s（秒）與原始 stamp_ns（奈秒）。三個來源各自保留時間戳，不能直接按列號相減。預設為同一台 Ubuntu 主機的系統時間，不要與模擬時鐘混用。

| 曲線 | 檔案與欄位 | 意義 |
|---|---|---|
| Angle | controller.csv 的 reference_deg、feedback_deg、output_deg | 每一時刻的 JTC 參考角、回授角與控制器輸出。圖上疊加參考與回授，單位 ° |
| Velocity | joints.csv 的 velocity_deg_s | /joint_states.velocity 換算 °/s，未對位置做差分 |
| Error | controller.csv 的 error_deg | 同一筆 controller_state 的回授角減參考角，單位 °。與 JTC 內建 error 可能符號相反 |
| Effort | joints.csv 的 effort_Nm | /joint_states.effort，驅動回報的力矩值（N·m）。不是經獨立感測器校正的末端外力 |
| CAN gap | can.csv 的 interval_ms | 同一 bus、同一回覆 ID 連續兩筆核心接收時間差（ms），第一筆無間隔。記錄器固定將 can0 標為右、can1 標為左，不能據此辨認實體側別。0x11–0x17 分別為 J1–J7 |

- `session.json` 保存起訖時間、模式及各來源筆數。缺值用 nan；若整段缺來源，查看 missing 或 can_error。
- `right_J1.png` 至 `right_J7.png` 每軸一張，五格共用時間軸。虛線為參考角，實線為回授角。圖上保留原始數據，未濾波。
- `right_summary.csv` 的 max_abs_error_deg 和 rms_error_deg 是錄製區間的追蹤誤差，包含移動過程，不能拿來當作停止後的 PASS 判定。
- CAN 每個控制週期可能收到多個封包。負間隔代表時間倒序，socket_drops 是每條匯流排接收 socket 的累積丟包數。沒有下一筆回覆時不會產生新間隔，請同時看最後時間與筆數。錄製器不取代 motion_checks.py 的時效保護。
- ROS 訂閱為 best effort。角度量化、速度回授切換和時間戳抖動都可能影響判讀。比較靜止與移動時同一軸的角度、力矩及 CAN 間隔，再判斷是否有實體震盪。

### 重新繪圖與放大局部

以下自動選取最近一個實機錄製資料夾。也可將 LOG 改成指定資料夾。只重繪特定時間時，輸出會另存到 window_* 子目錄。

```bash
LOG=$(ls -dt motion_logs/*_real/ | head -n 1)
echo "$LOG"
code "$LOG/right_J4.png"
cat "$LOG/right_summary.csv"
python3 motion_analysis.py "$LOG" --side left
python3 motion_analysis.py "$LOG" --side right --joint 4 --start 2 --end 3
```

**執行位置**　終端 3（錄製結束後離線分析）。

手動 Mock 測試時，先依第 2 節啟動同一 Domain 77 的模擬系統，再於選用的終端 4 執行 `ROS_DOMAIN_ID=77 python3 motion_recorder.py --mode mock`。Mock 不開啟 CAN，速度與力矩可能全為零。自動 A/B 腳本有獨立 DDS 設定，普通終端無法直接訂閱該隔離測試。
