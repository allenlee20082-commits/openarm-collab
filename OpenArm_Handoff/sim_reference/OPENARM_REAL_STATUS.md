# OpenArm 2.0 實機問題與 ROS 2 通訊架構

2026-12-23 ｜ Ubuntu 24.04 ｜ ROS 2 Jazzy ｜ 右臂 J7 末端位姿控制

**優先調查右臂 J4 的追蹤行為。** 右臂已能接收目標、完成 IK 並移動。現階段的主要問題是移動中角度變化不均勻，以及停止後仍有位置偏差。兩者是否同一原因尚未確認。

本文依據 12 月 22 日的實機紀錄、12 月 23 日的本機程式和控制器設定。查詢本機 Domain 78 時沒有發現實機控制節點。因此以下列出實機啟動後的預期連線，並用相同 launch 的隔離 Mock 在 Domain 77 核對 ROS 端點。未啟動實機、下達目標或調整增益。

## 1. 實機遇到的問題

| 現象 | 實際觀察 | 判讀 |
|---|---|---|
| 移動時卡頓、抖動 | A 點錄檔中 J4 有一段約 420 ms，指令增加 0.297°，回授只增加 0.022°。接著約 100 ms，指令增加 0.077°，回授增加 0.699° | J4 有落後再追上的現象。J6、J1 也有速度尖峰。只有關節回授，無法確定機體的振動頻率 |
| 移動慢 | 實機每段至少 8 秒，規劃峰值關節速度上限 0.025 rad/s，約 1.43°/s。由接近零位移往 A 約需 17.6 秒 | 慢有明確的程式限速原因。J4 馬達曾回報 13.29°/s 的瞬間峰值，規劃上限不能保證回授峰值 |
| 移動後有位置偏差 | 不同次 A 點執行曾出現 4.007 mm 通過、7.941 mm 未通過。另一次 A 點保持狀態讀值約 3.44 mm | 每次起始姿態與狀態不同。誤差來自回授角的 FK，尚未以外部量具驗證實體 TCP |
| 第二次移動後無法再接收目標 | 實機第二個目標為 (20, −160, 271) mm，到位位置誤差 5.031 mm，超過 5 mm。當時最大關節誤差 0.939°、姿態誤差 0.743°，兩項均通過 | 這筆只因位置超標而 STOP，IK 行程結束。原訂 B 的 Y 是 −152.5 mm，兩個目標不同 |
| 新目標有時在送出前就 STOP | 曾出現起點超過 3° 且無符合條件的 300 秒內成功紀錄，也曾遇到 CAN gap | 這類 STOP 發生在起點或通訊檢查，該次可能完全沒有送出 Action。和到位後超差要分開判讀 |

### 如何判斷誤差與 STOP

- **求解**。以當下右臂回授作為 DLS IK 初值。發送前檢查 IK 解代回模型的殘差，位置 ≤ 0.01 mm、姿態 ≤ 0.0001 rad。這項檢查只驗證數學解。
- **移動中**。記錄器的追蹤誤差為同一時刻的回授角減 JTC 參考角。J4 本次最大絕對追蹤誤差約 1.25°。移動中的數值不直接套用到位門檻。
- **到位**。Action 成功後，IK 節點再檢查穩定的 0.5 秒回授。每筆都要同時滿足最大關節偏差 ≤ 1°、位置偏差 ≤ 5 mm、姿態偏差 ≤ 2°。位置偏差為 `1000 × ‖FK(q回授).xyz − 目標xyz‖₂`，輸入單位 m。姿態偏差使用兩姿態的相對旋轉角。
- **下一筆**。`--continuous` 沒有兩點上限。每次通過後等待新目標及人工確認，忙碌時會忽略新目標。首次啟動可以雙臂各軸均在零位 ±3° 內通過起點檢查，否則需比對有效成功紀錄。連續續動也要符合紀錄條件，包括同一回授來源、300 秒內、雙臂各軸與記錄差 ≤ 0.3°。STOP 後 IK 節點會退出，底層控制器可能仍在保持最後命令。

## 2. 可能原因與目前證據

| 優先查核 | 證據與限制 | 如何區分 |
|---|---|---|
| MIT 位置控制與負載補償 | 目前 JTC 只取得 position 命令介面。OpenArmHW 的速度與力矩命令初始化為零，這條路徑未見主動重力補償。Python 填入軌跡速度無法證明馬達有收到速度前饋 | 比對同一時刻的 JTC 輸出、實際 MIT 目標角、目標速度、前饋力矩和馬達回授。既有 can.csv 只有回覆時間與 ID，無法還原當時的命令內容 |
| 取樣階梯與數值量化 | 12 月 22 日錄檔為 100 Hz 控制器搭配 50 Hz 軌跡。JTC 使用 [none 模式](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)，不會在相鄰點間補曲線。Mock 改成 100 Hz 取樣後，J4 最大角度步距由 0.02862° 降到 0.01432°。經本機 MIT 編碼器離線轉換，仍有約 56% 的週期得到相同位置碼 | 同起點、同目標、同時長、同負載比較實機 50 和 100 Hz 的速度峰值、停滯段數及到位偏差。現有資料只證實上游命令較均勻 |
| 負載、零位與實體基準 | 姿態保持後仍有關節偏差。未獨立量測關節零位、工具偏移和實際負載 | 先比對目標角與回授角，再用外部量測核對 J7 座標原點與實體工具點。僅靠同一套 URDF 做 IK 和 FK 無法驗證絕對定位精度 |
| CAN 時序與資料新鮮度 | 過去曾有 CAN gap。這次 100 Hz 錄檔雙臂所有軸的最大回覆間隔約 10.25 ms，右 J4 約 8.52 ms，未見長時間斷訊 | 對齊抖動時刻與回覆時間、驅動採樣時間及控制器輸出。封包到達主機不代表當次控制迴圈已使用該筆資料 |
| 機械阻力 | 回授停滯後追上的形狀也可能與摩擦、傳動或線束有關 | 此輪先排查控制與負載。現有紀錄尚不能確認或排除機械因素 |

**取樣設定版本差異**。12 月 23 日讀到的 [trajectory_client.py](trajectory_client.py#L222) 使用 `ceil(seconds / 0.01)`，名義取樣 100 Hz。前一行的 20 ms／50 Hz 註解仍為舊值。啟動時的控制器頻率另由 `update_rate` 指定，取樣、控制器迴圈、CAN 回覆和 `ros2 topic pub --once` 的發布次數各有不同意義。現有實機錄檔不足以確認 100 Hz 取樣後的抖動改善幅度。

## 3. 實機通訊架構

```mermaid
flowchart TD
  CLI["終端 ros2 topic pub --once"] -->|"/ik/right/target"| IK["/ik_control_node<br/>DLS IK、軌跡規劃、確認、到位判定"]
  RSP["/robot_state_publisher"] -->|"/robot_description"| IK
  RSP -->|"/robot_description"| CM["/controller_manager"]
  IK -->|"兩個查詢 Service"| CM
  IK -->|"右臂 FollowJointTrajectory Goal"| R["/right_joint_trajectory_controller"]
  R -->|"Action 狀態與結果"| IK
  R -->|"七軸 position 命令介面"| HW["OpenArmHW 右臂與左臂實例"]
  L["/left_joint_trajectory_controller"] -->|"左臂 position 命令介面"| HW
  HW <-->|"Classic CAN，右 can0、左 can1"| M["兩側各七顆馬達"]
  HW -->|"硬體狀態介面"| JSB["/joint_state_broadcaster"]
  HW -->|"右臂 position 回授"| R
  HW -->|"左臂 position 回授"| L
  JSB -->|"/joint_states"| IK
  JSB -->|"/joint_states"| RSP
  JSB -->|"/joint_states"| REC["/openarm_motion_recorder（選用）"]
  R -->|"右臂 controller_state"| REC
  L -->|"左臂 controller_state"| REC
```

右臂控制目標為 `world` 下 `openarm_right_ee_base_link` 的絕對位姿，即 J7 child frame 的原點，沒有另設工具偏移。目標陣列順序為 `[X, Y, Z, Roll, Pitch, Yaw]`，位置 m，角度 degree。

### 3.1 控制與回授 Topic

| Topic | 訊息型別 | Publisher | Subscriber | 用途 |
|---|---|---|---|---|
| `/ik/right/target` | `std_msgs/msg/Float64MultiArray` | 操作者的 `ros2 topic pub --once` 暫時節點 | `/ik_control_node` | 一次發布一個六維位姿，發布後 CLI 退出 |
| `/joint_states` | `sensor_msgs/msg/JointState` | `/joint_state_broadcaster` | `/ik_control_node`、`/robot_state_publisher`、選用的 `/openarm_motion_recorder` | 14 軸位置、速度、力矩。IK 使用位置做初值、監看與 FK |
| `/robot_description` | `std_msgs/msg/String` | `/robot_state_publisher` | `/controller_manager`、`/ik_control_node` | 載入和核對 URDF、關節、座標、硬體設定 |
| `/right_joint_trajectory_controller/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | `/right_joint_trajectory_controller` | 選用的 `/openarm_motion_recorder`、`/inspect_right_hold` | 右臂參考、回授、控制器輸出 |
| `/left_joint_trajectory_controller/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | `/left_joint_trajectory_controller` | 選用的 `/openarm_motion_recorder` | 左臂狀態紀錄 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | `/robot_state_publisher` | 有啟動時的 RViz 或 TF listener | 動態及固定座標轉換。本 IK 路徑使用本地運動學模型 |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | `/joint_state_broadcaster` | 本流程沒有使用 | 其他動態狀態介面 |

### 3.2 有提供但此 IK 流程沒有發布的控制 Topic

| Topic | 型別 | Publisher | Subscriber |
|---|---|---|---|
| `/right_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 本流程無 | `/right_joint_trajectory_controller` |
| `/left_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 本流程無 | `/left_joint_trajectory_controller` |
| `/right_joint_trajectory_controller/speed_scaling_input` | `control_msgs/msg/SpeedScalingFactor` | 本流程無 | `/right_joint_trajectory_controller` |
| `/left_joint_trajectory_controller/speed_scaling_input` | `control_msgs/msg/SpeedScalingFactor` | 本流程無 | `/left_joint_trajectory_controller` |

JTC 代表 Joint Trajectory Controller。它提供 [Topic 與 Action 兩種命令入口](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。本流程只經右臂 Action 送整條軌跡，沒有再發布到 `joint_trajectory`。表格聚焦控制與量測，省略一般 ROS 日誌、參數事件、生命週期及統計 Topic。

### 3.3 Action

| Action 名稱 | 型別 | Action Client | Action Server |
|---|---|---|---|
| `/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `/ik_control_node`，實機需加 `--execute` | `/right_joint_trajectory_controller` |
| `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 目前右臂 IK 流程沒有左臂 Client | `/left_joint_trajectory_controller` |

[ik_control_node.py](ik_control_node.py) 的 IKControlNode 繼承 [trajectory_client.py](trajectory_client.py) 的 TrajectoryClient。執行右臂 IK 時這兩份程式共用同一個 ROS 節點，並在程式內呼叫 [check_kinematics.py](check_kinematics.py) 的 DLS IK 和 FK。預覽模式不建立運動 Action Client。執行模式每次人工確認後送出一個含七軸關節名稱、各軌跡點位置、速度及時間的 Goal。

[ROS 2 Action 的底層通訊](https://design.ros2.org/articles/actions.html) 使用以下端點。完整名稱在上表 Action 名稱後接上所列後綴。

| 後綴 | 機制 | 右臂方向 |
|---|---|---|
| `/_action/send_goal`、`/_action/get_result`、`/_action/cancel_goal` | Service | IK Client 向右臂 JTC Server 送出請求，Server 回覆 |
| `/_action/feedback`、`/_action/status` | Topic | 右臂 JTC 發布，IK Action Client 訂閱。左臂由左 JTC 發布，本流程無左臂 Client |

現有 Python 程式等待 Goal 接受及 Result，執行異常時會嘗試取消。未註冊自訂 Action feedback callback。實機關節安全監控和最終 FK 主要使用 `/joint_states`。因此應分別判讀終端的發布成功、Action 成功及 IK 的 PASS。

### 3.4 啟動檢查 Service 與 CAN

| Service | Client | Server | 用途 |
|---|---|---|---|
| `/controller_manager/list_hardware_components` | `/ik_control_node` | `/controller_manager` | 驗證兩側硬體外掛、啟用狀態、關節介面 |
| `/controller_manager/list_controllers` | `/ik_control_node` | `/controller_manager` | 驗證廣播器及左右 JTC 已啟動、各自取得七軸 position 命令介面 |

`/controller_manager` 管理硬體與控制器，透過 ros2_control 的 state/command interfaces 交換資料。OpenArmHW 在 read 讀馬達位置、速度、力矩，在 write 組合 MIT 命令送往 CAN。此段不需額外 ROS Topic。實機設定為 Classic CAN 1 Mbps，右臂 can0、左臂 can1，兩側 `hand=false`，合計 14 軸，沒有夾爪控制器。實體線路仍須和設定核對。

實機模式的 [CanGuard](motion_checks.py) 與選用的 [記錄器](motion_recorder.py) 各自透過 SocketCAN 接收馬達回覆。兩者都可檢查回覆間隔。IK 的 STOP 不等於硬體斷電，驅動啟用時會使能並呼叫歸零程序。

## 查證資料

- [右臂實機錄檔分析及圖表](motion_logs/20261222_232637_630020_real/analysis/README.md) · [J4 局部曲線](motion_logs/20261222_232637_630020_real/analysis/J4_detail.png) · [七軸統計](motion_logs/20261222_232637_630020_real/analysis/metrics.csv)
- [隔離 Mock 取樣比較與離線 MIT 編碼](frequency_test/20261222_235015/README.md) · [四組比較圖](frequency_test/20261222_235015/increments.png)
- [Bringup](arm_only_bringup.launch.py) · [100 Hz 控制器設定](arm_only_config/controllers_100hz.yaml) · [實機模型](arm_only_config/real.urdf) · [硬體與機構驗證](arm_checks.py)
- 本機驅動原始碼位於 `~/openarm_ws/src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp`。
