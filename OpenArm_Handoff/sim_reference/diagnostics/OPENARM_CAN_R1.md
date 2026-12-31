# OpenArm 2.0 雙臂 CAN 路徑與 R1 現場紀錄表

2026-12-24 · vmrl-robot · ROS 2 Jazzy · **目前 R1-C 啟動前，實體側別及現場安全待操作員確認**。這份文件補充[原報告第 8 節](OPENARM_REAL_DIAGNOSTICS.md#field)。只做當前步驟，逐次回報結果後才進下一步。所有使能、啟動、目標發布、動作核准及停機均由現場操作員親自處理。

[CAN 資料流](#path) · [對照程式](#source) · [Linux 名稱與實體側別](#usb) · [R1-C](#r1c) · [R1-D](#r1d) · [R1-E](#r1e) · [R2](#r2)

<a id="path"></a>
## 1. 哪個動作會送到哪一條線

**啟動時先配好兩套硬體。執行時由 Action 名稱及完整關節名稱選到其中一套。** IK 不打開 CAN，JTC 沒有從末端的 Y 座標猜左右。以右臂 J4 為例，`openarm_right_joint4/position` 對應右側外掛的 `pos_commands_[3]`。它所屬的 socket 已經綁定 can0，使用 0x04 送出，接收 0x14。左側另有獨立的陣列、socket 和回覆查表。兩條線接反時，真實的左臂完全可能被系統當成右臂，連回授名稱都會跟著錯。

```text
組態生成（既有檔案，本輪沒有再生成）
capture → OpenArm V2 Xacro → adjust / prepare → arm_only_config/real.urdf
                                                  │
啟動（操作者核准後）                              ▼
build → robot_state_publisher → /robot_description → controller_manager
                     └────────→ IK 檢核             │ Resource Manager
controllers_100hz.yaml → spawner → JSB、左右 JTC    ├─ 右系統 right_ → OpenArmHW → SocketCAN can0
                                                    └─ 左系統 left_  → OpenArmHW → SocketCAN can1

每個目標（只在核准執行時送 Goal）
ros2 CLI 發布 /ik/right/target  Float64MultiArray [x,y,z,roll,pitch,yaw]
    ↓
/ik_control_node 訂閱 → 本地 DLS，右臂 /joint_states 為 seed → 預覽
    ↓ 執行模式，起始檢查、本人確認、回授與 IK 複驗
TrajectoryClient 產生七軸 positions、velocities、time_from_start
    ↓ FollowJointTrajectory Action Client
/right_joint_trajectory_controller/follow_joint_trajectory
    ↓ 右 JTC Action Server                           左 JTC 也 active，維持自己的命令
openarm_right_joint1…7/position                    openarm_left_joint1…7/position
    ↓ 右 OpenArmHW::write()                           ↓ 左 OpenArmHW::write()
MIT 打包 → can0 → 轉接器 → 實體側別待核對          MIT 打包 → can1 → 轉接器 → 實體側別待核對
    ↑ 0x11…0x17                                      ↑ 0x11…0x17
兩個獨立 socket 的 recv_all → 各自依回覆 ID 查表 → Motor 快取 → OpenArmHW::read()
    ├─ position → 左右 JTC → 各自 /…_joint_trajectory_controller/controller_state → motion_recorder
    └─ position、velocity、effort → joint_state_broadcaster → /joint_states
        └─ IK、robot_state_publisher、motion_recorder

旁路觀測    CanGuard 監看兩側回覆，socket_trace 獨立收本機 TX 回送與非本機 RX
```

控制器每輪整體順序為 read → update → write，圖中回授可能是上一輪已抵達的樣本。一般實機維持中仍會有兩條 bus 的 refresh、MIT 和回覆，無新 IK 目標不代表 TX 應為零。每次 publish 一個位姿，核准後送一個完整 Goal，100 Hz 是控制週期及本次軌跡點列的名義取樣頻率。

<a id="source"></a>
## 2. 檔案、函式和行號

以下路徑相對於 `/home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference`。原始碼快照在 `diagnostics/evidence`，已比對 OpenArmHW 本機 .cpp/.hpp、模組檔案與 XML 樹，[核對紀錄](evidence/r1c_20261224_map.txt)。對照快照的 ros2_control 4.50.0、JTC 4.43.1、libopenarm-can1 1.4.1 來源見[前次建置證據](evidence/build.txt)。

| 所在層 | 本機來源、函式、行號 | 做的事 |
|---|---|---|
| 介面指派 | [arm_only_bringup.launch.py](../arm_only_bringup.launch.py#L105) `capture()` L105–110 | **第 110 行**指定 `right_can_interface='can0', left_can_interface='can1', can_fd='false'`。同時指定真實硬體 |
| 官方模型 | `~/openarm_ws/src/openarm_description/assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro` L19–40，`assets/common/robot.xacro` 的 `openarm_robot` L41–55、65–69，`assets/common/ros2_control.xacro` L163–189 | 入口轉交左右參數，官方預設也是左 can1、右 can0，原始 can_fd 預設 True 在這裡被覆寫。合併每個 system 的 params 後產生 hardware/plugin/param |
| 寫入磁碟 | [launch](../arm_only_bringup.launch.py#L31) `adjust()` L31–48、`prepare()` L113–135、L178 | 驗左右對應，兩側 hand=false，移除手指設定，生成 real.urdf 和控制器檔案。直接以 Python 跑這支 launch 會呼叫 prepare，**本輪不做** |
| 實機採用的描述 | [arm_only_config/real.urdf](../arm_only_config/real.urdf) L1 是整行 XML。相同樹的排版檔[左 L607–631](evidence/real_indented.xml#L607)及[右 L739–763](evidence/real_indented.xml#L739) | `openarm_left_hardware_interface` 的 can_interface 在排版檔 L630 為 can1，`openarm_right_hardware_interface` L762 為 can0。兩側 can_fd=False。實機 launch 讀已有檔案，單改生成時的參數不會改已存 URDF |
| 啟動入口 | [launch](../arm_only_bringup.launch.py#L137) `build()` L137–169、`generate_launch_description()` L171–176，[arm_checks.py](../arm_checks.py#L15) `validate()` L15–44 | 讀既有描述及選定的 YAML，驗證硬體類型、關節、左右匯流排字串、Classic CAN、UP 與 bitrate。只暴露 hardware 和 update_rate，沒有 can_interface launch 選項。省略速率預設 750 |
| 硬體載入 | [controller_manager.cpp](evidence/controller_manager.cpp#L791) `robot_description_callback()`、`init_resource_manager()` L791–853，`~/openarm_ws/src/openarm_ros2/openarm_hardware/openarm_hardware.xml` L17–20 | controller_manager 接收 robot_description，兩個系統分別載入同一 plugin 類別 openarm_hardware::OpenArmHW 的不同實例 |
| 取得 CAN 名稱 | `~/openarm_ws/src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp`，[副本](evidence/openarm_simple_hardware.cpp#L31) `parse_config()` L31–71、`generate_joint_names()` L96–105、`on_init()` L123–155 | 從 `info.hardware_parameters["can_interface"]` 取值，L33–34 的驅動備援為 can0，但此專案 validate 會擋下缺項。arm_prefix 另建左右關節名。L150–151 將名稱與 FD 旗標交給 OpenArm 物件 |
| SocketCAN | [can/socket/openarm.cpp](evidence/openarm-can-1.4.1/src/openarm/can/socket/openarm.cpp#L24) `OpenArm()` L24–29、`init_arm_motors()` L32–45，[canbus/can_socket.cpp](evidence/openarm-can-1.4.1/src/openarm/canbus/can_socket.cpp#L96) `CANSocket()`、`initialize_socket()` L96–156 | 每個實例用 `socket(PF_CAN, SOCK_RAW, CAN_RAW)`，L115–125 以 `ioctl(SIOCGIFINDEX)` 取得該名介面的當前 index，L147 `bind()`。開啟失敗會拋錯，沒有自動換另一條 bus。這個動作不設定 bitrate，也不驗證 USB 序號。見 [Linux SocketCAN 文件](https://docs.kernel.org/networking/can.html) |
| 目標與求解 | [ik_control_node.py](../ik_control_node.py#L28) `on_target()` L28–36、`run_target()` L48–80、`main()` L97–130，[check_kinematics.py](../check_kinematics.py#L77) `Robot.fk()/solve()` L77–110 | world 到 openarm_right_ee_base_link，XYZ m、RPY degree，使用實測關節種子。預覽 L66–67 返回，不送 Goal |
| Action 客戶端 | [trajectory_client.py](../trajectory_client.py#L26) L26–28、`__init__()` L33–54、`verify()` L135–160、`execute()` L190–254 | SIDE、ACTION、NAMES 固定右臂。預覽沒有 ActionClient。執行模式核准、複驗後填右臂七個完整關節名，L222 依 0.01 s 點距，L250 send_goal_async |
| JTC 與資源 | [controllers_100hz.yaml](../arm_only_config/controllers_100hz.yaml#L3) L3、48–64、123–139，[JTC](evidence/joint_trajectory_controller.cpp#L200) `command_interface_configuration()` L200–210、`on_configure()` L1088–1094、`on_activate()` L1219–1235、`goal_accepted_callback()` L1515 起，[CM](evidence/controller_manager.cpp#L2654) `activate_controllers()` L2654、2717、2766 | JTC 用 joint_name 加 /position 列出資源。CM 向 Resource Manager claim 後 assign，JTC 按關節順序排列。控制器名稱決定哪一個 Action Server，實際資源名稱決定寫到哪個硬體 |
| 寫入 MIT | [JTC](evidence/joint_trajectory_controller.cpp#L429) `update()` L296–329、429–449，[OpenArmHW](evidence/openarm_simple_hardware.cpp#L205) `export_command_interfaces()` L205–218、`write()` L285–302，[CM 主迴圈](evidence/ros2_control_node.cpp#L156) L156–158 | 外掛可提供 position、velocity、effort。當前兩側 JTC 只 claim position，所以只寫 pos_commands_。vel_commands_、tau_commands_ L167–169 初始為 0。Goal 裡有速度，預期不會寫進 MIT 速度。實際 TX 留待 R1-D/E 核驗 |
| 封包傳輸 | [dm_motor_device_collection.cpp](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_device_collection.cpp#L104) `mit_control_all()/mit_control_one()/send_command_to_device()` L104–131，[dm_motor_control.cpp](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_control.cpp#L37) L37–39、136–155，[can_socket.cpp](evidence/openarm-can-1.4.1/src/openarm/canbus/can_socket.cpp#L191) `write_can_frame()` L191–198 | 依軸打包目標位置、速度、Kp、Kd、前饋力矩，用軸的 send_can_id 從已綁定 socket 寫出。不能單靠函式回傳推定馬達確實執行 |
| RX 與狀態 | [OpenArmHW](evidence/openarm_simple_hardware.cpp#L253) `read()` L253–266、`export_state_interfaces()` L190–203，[OpenArm](evidence/openarm-can-1.4.1/src/openarm/can/socket/openarm.cpp#L90) `recv_all()` L90–135，[裝置表](evidence/openarm-can-1.4.1/src/openarm/canbus/can_device_collection.cpp#L25) `add_device()/dispatch_frame_callback()` L25–31、44–54 | read 先刷新、收取，write 後也收取。每個 socket 各自查回覆 ID，將位置、速度及 effort 送給狀態介面。新的 ROS 時戳不能保證每顆馬達都有新封包 |

### 同一組 ID 為何能用兩次

[官方標頭](evidence/openarm_simple_hardware.hpp#L93)對應 `~/openarm_ws/src/openarm_ros2/openarm_hardware/include/openarm_hardware/openarm_simple_hardware.hpp` L93–96。兩側 J1–J7 均用 MIT TX 0x01–0x07、RX 0x11–0x17。另有 [refresh 0x7FF](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_control.cpp#L74)，內含被查詢的 ID。兩個獨立實體 CAN 網段各用自己的 socket 和裝置表，辨認鍵是「bus、方向、ID」。若把總線併接或橋接，兩顆同 ID 的馬達可能同時收命令，回覆也可能衝突。單看 0x14 或看到十四個回覆來源無法驗證實體左右。

### 若日後要控制左臂

保留已核對的硬體映射，選左側命令路徑。現版沒有可用的 `ik_control_node.py --side left`。需要新增左目標或受控選側、左臂 seed/IK/FK/限制與 `openarm_left_ee_base_link`、`openarm_left_joint1…7`、`/left_joint_trajectory_controller/follow_joint_trajectory`。重新驗證左臂目標和掃掠空間，不能只改 Y 的正負。

另須處理 `trajectory_client.py` L66–104、190–218 的「移動側／保持側」和雙臂順序。L90 現在組合 `NAMES + ARMS['left']`，僅改 NAMES 會重複左側。`ik_control_node.py` L38–46、63–80、84–94 的起點檢查、預覽、續動紀錄和到位驗證要能區分側別，避免誤用先前右臂 PASS。`review_run.py` 和 `wire_overlay.py` 目前專看 ROS right/can0，也須相應分側。左 JTC 已有設定，無須為控制左臂對調實體線或把右 JTC 改指 can1。本次不實作切換。


<a id="usb"></a>
## 3. Linux 名稱與實體側別

[12/24 00:02:54 主機檢查](field/preflight_20261224_000254_101358521.log)及[udev 與版本核對](evidence/r1c_20261224_map.txt)如下。兩側均為 gs_usb、UP、MTU 16、1 Mbps、ERROR-ACTIVE，顯示的錯誤和丟棄計數均為零。每側 RX 301168、TX 150584 與前一晚相同。這是累積值，無法證明現有馬達正在回覆。

| ROS 預期 | Linux 介面 | 當時 ifindex | USB 位置 | ID_SERIAL_SHORT 完整值 | 實體線另一端 |
|---|---|---:|---|---|---|
| right | can0 | 26 | 1-10.2:1.0 | `LAB_USB_CAN_SERIAL_B` | 待核對 |
| left | can1 | 27 | 1-10.1:1.0 | `LAB_USB_CAN_SERIAL_A` | 待核對 |

1. Linux 上游 7.0 的 [gs_usb](https://github.com/torvalds/linux/blob/v7.0/drivers/net/can/usb/gs_usb.c#L1261) 分配 CAN netdev，[CAN 核心](https://github.com/torvalds/linux/blob/v7.0/drivers/net/can/dev/dev.c#L305) 使用 `can%d`。[網路核心命名](https://github.com/torvalds/linux/blob/v7.0/net/core/dev.c#L1351)取可用號碼。註冊先後與當時空缺會影響結果，核心不懂機器人的右臂。重新開機、重插、增加另一個 CAN 介面均可能改變名字或 ifindex。若只拔掉一顆再插回，剛好可用的名稱也可能沒變。
2. 使用者空間可重新命名設備。本機兩側 udev 都顯示 `ID_NET_LINK_FILE=/usr/lib/systemd/network/73-usb-net-by-mac.link`，該檔 L1–5 是通用 USB 路徑和 `NamePolicy=mac`，未指定此兩個序號。查到的有效設定與可讀規則未見依左右實體序號固定命名的機制。[交接紀錄 L89](../OPENARM_IK_HANDOFF.md#L89)顯示 12/23 18:15 時兩顆序號與目前的 can0/can1 對應相反。
3. `arm_checks.py` 只比對預期介面字串。診斷工具 [inspect_runtime.py](inspect_runtime.py#L10) 印出 USB 辨識資料，[socket_trace.py](socket_trace.py#L11) 錄製中核對介面是否變動，二者都沒有一份能驗證「哪個序號應接右臂」的清單。`Mapping unconfirmed (exit 2)` 在這次指的是沒有可見的控制器程序可檢查 .so，與實體手臂對錯是兩回事。
4. 未來先由現場確認序號與實體線，兩端貼標籤。可另案增加啟動前序號白名單，缺失、重複、左右不符立即拒絕。也可評估以 [systemd .link](https://man7.org/linux/man-pages/man5/systemd.link.5.html) 的匹配規則依唯一 USB 屬性命名為 `can_right`、`can_left`，避免與核心暫時分配的 can0/can1 搶名。要同步更新 Xacro、生成模型、launch、驗證器、Guard、錄製與解碼工具並離線測試。固定序號仍無法防止有人只交換 CAN 線末端。未改系統設定。

完整唯讀查法，只有重插、重開機、接線變更或畫面需要更新才重查。無 sudo。

```bash
for bus in can0 can1; do
    echo "$bus"
    readlink -f "/sys/class/net/$bus/device"
    cat "/sys/class/net/$bus/device/../serial"
    udevadm info --query=property --path="/sys/class/net/$bus" | grep -E '^(ID_NET_DRIVER|ID_NET_NAME|ID_SERIAL_SHORT|ID_PATH|ID_NET_LINK_FILE)='
done
ip -details -statistics link show type can
```

<a id="r1c"></a>
## 4. R1-C　先核實接線，再核實實機執行版本

**當前步驟 C0 只需現場辨識。** 可用一個終端，Codex 已執行以下唯讀指令，不必重跑。`diagnostics/field_env.bash` 會切到專案、載入 Jazzy 和本機 workspace，設 domain 78 與 LOCALHOST。沒有查詢到本機控制器或 IK 程序，故尚無即時載入版本可驗。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/preflight.sh
```

**現場本人填寫後先回報，等待複核。** 以站在機器人背面、與機器人同向判左右。依實驗室程序確認支撐、能源隔離和殘餘能量安全後，從兩臂實體線各追到對應轉接器，讀其序號或與已確實辨識的實體標籤核對。未確認去力前不要碰線束或關節。不用回零、運動或通電扳動關節試左右。若序號看不到、兩顆外觀一樣無法區分，填未知。參考 [OSHA 能源隔離步驟](https://www.osha.gov/etools/lockout-tagout/tutorial/application-energy-control)。

```text
實體右臂 → 轉接器完整序號 ______ → Linux 介面 ______
實體左臂 → 轉接器完整序號 ______ → Linux 介面 ______
辨識依據 ______，00:02:54 後有無重插、重開或換線 ______
雙臂已校正且在可安全回零的近零姿態 ______
支撐、掃掠區、線束、急停、操作員及唯一命令來源 ______
工具／負載、機座姿態、其他與 12/22 不同之處 ______
```

**C0 通過條件**為兩條獨立總線，確認右接當下 can0、左接當下 can1、身分未再次變動，無不明控制來源且現場本人確認兩臂可安全承受啟動的第一筆零位置命令和後續自動回零。任何未知、曾移動錯側尚未釐清、姿態偏離或防護不明都停在 C0。C0 通過仍須由操作者決定是否啟動。

**共同停止規則**適用 C、D、E、R2。錯側、失控、意外移動、碰撞危險、掉臂、劇烈震動、異響、過熱或有人進入時立刻依現場緊急程序處置，使用實體急停並防範重力落下。STOP、Action Cancel 和 Ctrl+C 都無法替代實體急停。軟體 STOP、CAN gap、timeout、錯誤計數增加、錄製失敗或未知狀態時不發下一筆，先確認是否仍持扭，保留終端文字及原始檔，不強制回零、不重啟解錯、不放寬門檻。正常停用可能失去支撐，遵守實驗室停機程序。

<details>
<summary>C1、C2 後續參考，C0 未核准前請勿啟動</summary>

**目的**為核對唯一的控制器、實際 .so、更新率、介面與 CAN 回授。兩個終端。T1 已有實例時不要另開。先核對與現場情況一致才可由本人執行。外掛 [on_activate L223–232](evidence/openarm_simple_hardware.cpp#L223) 使能後呼叫 [return_to_zero L305–351](evidence/openarm_simple_hardware.cpp#L305)，**先送零位置，再讀取起點做漸進回零**，不等第一個 IK 目標。現場需先排除兩側風險。

T1 僅在獨立核准啟動後由本人執行。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
```

預期 `Controller manager: 100 Hz`、controllers_100hz.yaml、雙臂警告。只有本人在確認安全後按畫面提示核准，禁止腳本代填。觀察兩臂，記錄 T1 異常、FIFO 排程、overrun、限幅與 CAN 日誌。正常時保留 T1，保存 `~/.ros/log/` 當次檔案。若啟動停在警告或失敗，先回報，不試第二次。

T2 只在 T1 正常且已安全保持時進行。Codex 可代做唯讀部分。T3/T4 先不用。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/field_readonly.sh
```

[腳本 L7–27](field_readonly.sh#L7) 依序取 ip 統計、實際載入模組、ROS graph、/controller_manager update_rate 與 enforce_command_limits、右 JTC interpolation_method、兩硬體與介面、控制器、joint_states、右 Action、10 秒十四個 CAN 回覆和約 3 秒右臂保持值，寫入 `diagnostics/field/check_*/status.log`。失敗會提早退出，不能只看腳本有無跑完。補查左側與關鍵介面，T2 同環境。

```bash
ros2 param get --no-daemon --spin-time 3 /left_joint_trajectory_controller interpolation_method
ros2 action info /left_joint_trajectory_controller/follow_joint_trajectory
ros2 param get --no-daemon --spin-time 3 /controller_manager update_rate
ros2 control list_controllers --verbose
ros2 control list_hardware_interfaces
```

**R1-C PASS 逐項檢查**

- `inspect_runtime.py` L20–48 要有唯一可讀程序，三個模組均印 `mapping inode verified True`、`matches local and diagnostic baseline True`。程序 maps 的裝置及 inode 須對應磁碟上同檔，SHA-256 同時符合本機與[前次清單](evidence/build.txt#L24)。OpenArmHW 應為 `2db968a98e964d0bfd82e85f2a583d8dbb64ed67c5126c7c398004aed343f3d8`。若沒有程序、找不到庫、出現 deleted、權限不足或 mismatch，無法判 PASS。
- `update_rate` 要回 100，兩個 JTC interpolation_method 都回 none。核對 CM 日誌 100 Hz。此為設定值，實際週期要用 controller_state 時戳驗證。歷史曾未取得 FIFO、enforce_command_limits 關閉，需記錄並評估，不能假設硬體限位生效。有 overrun、設定不符核准值或風險不明時先停。
- 兩個 active `openarm_hardware/OpenArmHW`，各自前綴及 CAN 正確。active 控制器只應有 broadcaster 和兩個 JTC。左右各七個 `/position` 已 claimed，velocity、effort 可以列出但不可被 claim。兩側 Action 各一個預期 Server，無其他命令來源。
- /joint_states 只有一個預期發布者，14 個可識別關節，角度有限且在範圍，時戳前進、回授符合現場。每側 J1–J7 都有 RX，最大間隔小於 300 ms，沒有異常累增、警告、持續漂移或錯臂。300 ms 是失聯界線，遠小於它也可能有時序問題。
- 有 FAIL 或 UNKNOWN 就停在 C，回報 T1/T2 和 status.log。逐項確認 PASS 後才考慮 D。

</details>

<a id="r1d"></a>
## 5. R1-D　靜態保持，只在 C 通過後

三個終端，T1 保留控制器。**不開 IK，不發布目標**。原 [record_pair.sh](record_pair.sh#L6) 的 hold 為總共 30 s，包含 ROS 探索。為取得完整 30 s 資料，改用其原有兩個記錄程式多留頭尾，分析 ROS 相對時間 5–35 s。全程保持相同負載和姿態。

T2 先錄 CAN，印出 Run 後記下路徑，等到 Both buses: all TX and RX IDs seen。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
RUN="diagnostics/field/$(date +%Y%m%d_%H%M%S_%N)_hold"
mkdir -p "$RUN"
echo "Run: $RUN"
python3 -u diagnostics/socket_trace.py --output "$RUN/wire" --seconds 70 2>&1 | tee "$RUN/wire.log"
```

T3 於 T2 開始後 20 秒內啟動，貼上 Run 後面的路徑，看到 Recording: both arms detected。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
read -r -p '貼上本次 Run 路徑 ' RUN
test -f "$RUN/wire/info.json" && python3 -u motion_recorder.py --mode real --output "$RUN/ros" --seconds 40 --no-plot 2>&1 | tee "$RUN/ros.log"
```

兩邊都等自動結束。若只要中止記錄，僅在 T2 和 T3 記錄終端各按 Ctrl+C，標記本次不完整，勿按 T1。記錄器停止不會停止馬達。T3 保留 RUN，兩側寫檔完成後可交 Codex 執行離線分析。

```bash
bash diagnostics/review_pair.sh "$RUN"
ip -details -statistics link show type can
```

預期 Review {}、兩臂圖與 wire/decoded.csv、summary.csv、J4/J6/J1 疊圖。詳見[共用檢查](OPENARM_REAL_DIAGNOSTICS.md#L299)。另核對 5–35 秒雙側各七軸時戳覆蓋、TX/RX 頻率、gap、過期值、目標與實際角、速度、力矩、保持誤差、增益碼及靜態震盪。零速度和零前饋預期碼均為 2047。單靠不變的角度不能判定過期。任一缺流、錯碼、異常抖動、異常漂移、時鐘或接收問題先停在 D。

<a id="r1e"></a>
## 6. R1-E　只在 D 通過後執行一次 A

四個終端，依[原手冊第 8.4 節逐步指令](OPENARM_REAL_DIAGNOSTICS.md#L330)。T1 保留。T2 先預覽，T4 查唯一訂閱者再發布預覽。核對起始姿態、七軸目標、全程空間和支撐，結束預覽並確認節點退出。現場核准後 T2 開單次 execute，T4 再查唯一訂閱者及 Action。T3 執行下列被動記錄。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/record_pair.sh A
```

看到 ROS streams detected. Wire TX/RX IDs seen. 後保留至少 5 秒靜止。T4 現場本人只發一次執行目標，T2 本人核對並手動輸入當次 MOVE 碼。結束後再保留至少 5 秒，等 150 秒 ROS 和 154 秒 CAN 收完，依[第 8.3 節 R](OPENARM_REAL_DIAGNOSTICS.md#L299)複核，選本次 _A，不接 B。STOP 或異常依 C0 停止規則。

A 為 world 到右 J7 child 的 [0.010, −0.1525, 0.266, 0, 0, 0]，與[12/22 動態紀錄的終點 FK](evidence/mechanics.txt#L10)相符。固定 CM 和點列 100 Hz、none、原增益、限制、補償與防護。原始到位 PASS 要求穩定窗最大關節誤差 ≤1°、位置 ≤5 mm、姿態 ≤2°。資料品質另判。對照[歷史各軸](data/joint.csv)與[J4 事件](data/j4_events.csv)，比較動作窗峰速、最大與 RMS 誤差、追上事件、TX 與 JTC 差碼、重複率、RX 與 joint_states、末端 FK 和各軸貢獻。舊檔無完整 TX，必須將推算值分開。記錄起點、負載、運動時間和實體側別，不能將差異全歸給取樣率。

<a id="r2"></a>
## 7. R2　待 R1 三項都通過並完成判讀

先比較 J4 正反方向，再比較同姿態不同接近方向，最後比較不同姿態的靜態負載。保留 J1、J2、J6 對照。J4 下限為零，不能從零往負角測。現有右臂位姿 IK 無受保護的純單軸指令，不以直接 Action 或 CAN 代替。詳見[後續規劃](OPENARM_REAL_DIAGNOSTICS.md#later)。
