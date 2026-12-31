# OpenArm 2.0 實機抖動、卡頓與定位誤差診斷

2026-12-23 · 實驗室主機 vmrl-robot · Ubuntu 24.04 / ROS 2 Jazzy · 第一階段離線結果與第二階段現場操作表

**目前先停在接線核對。** 12 月 23 日有兩次明確的錯側觀察，右臂 Action 後實際左臂動。18:15 的 can0 序號跟 23:18 已不同。程式可以驗證介面名稱、標籤和外掛，無法單靠它們辨認實體側別。禁止以發送位置、重新啟動、試動歸零或拉扯通電關節辨認手臂。未完成第 8 節第一關前，只用離線和唯讀指令。

**核心結果。** 早期 A 點資料能重現 50 Hz 取樣造成的階梯，也能看到 J4 反覆先落後再追上。兩者的大小及時間尺度不同。數學 IK 幾乎精確，末端偏差則對 J1、J2、J4 的實際偏差和方向敏感。現有證據無法把主因唯一歸給摩擦、控制增益、負載、量化或回授延遲。下一次最有價值的量測是確認實體側別後，在**同一個 100 Hz A 點動作**同步記錄控制器輸出、MIT 本機發送回送和馬達回覆，保留前後靜止段。

[結論表](#findings) · [版本與架構](#architecture) · [IK 與誤差](#kinematics) · [軌跡重播](#planner) · [MIT 完整資料流](#mit) · [歷史訊號](#history) · [安全檢查](#safety) · [現場指令](#field) · [後續實驗](#later) · [重現與檔案](#files)

<a id="findings"></a>
## 1. 判定、信心與優先順序

CONFIRMED 表示有直接觀測、程式或可重播證據。SUSPECTED 表示有支持證據，機制待區分。RULED OUT 僅排除列出的狹義解釋。UNKNOWN 表示缺少所需量測。信心是對該列命題的判斷，沒有以單次實驗估計發生機率。

| 優先 | 判定／信心 | 命題及證據 | 下一項能區分原因的檢查 |
|---|---|---|---|
| 0 | CONFIRMED 高，現況 UNKNOWN | 右臂目標曾伴隨實體左臂移動。當時日誌顯示 right JTC 處理 Goal，右側配置指向 can0。現場的實體左臂身分來自操作者。當時持續運動中的原始訊框沒有存檔 | 目視追線、核對完整序號與實體標示，兩側均需確認。未確認時停止 |
| 1 | CONFIRMED 高 | J4 有「位置不變、落後與力矩增加、速度尖峰後追上」的重複模式。28 個尖峰中 21 個符合程式中定義的探索性聯合條件 | 同步比較 JTC、MIT 及原始回覆，判斷延遲出現在哪一段 |
| 1 | SUSPECTED 中高 | 低速阻力、傳動順應性、負載與位置迴路的交互作用。控制器只取 position，未見顯式前饋。靜態力矩與角度偏差並非單純隨重力成比例 | 同姿態不同接近方向、不同姿態靜態保持，外部量測與馬達狀態 |
| 2 | CONFIRMED 高，作為主因 SUSPECTED 中 | 舊 50 Hz 點列在 100 Hz、none 下約半數週期持有同一角度。100 Hz 離線可消掉此次 J4 上游重複點，但編碼後仍約 56% 重複 | 現版 100 Hz 實機先取一條可比較的曲線，再做單變因比較 |
| 2 | SUSPECTED 中 | 控制器每週期可能沿用某顆馬達的舊值。驅動沒有逐馬達新鮮度閘門，FIFO 排程設定曾失敗 | 量測原始回覆到 ROS 回授的延遲及重複樣本。查明驅動實際採用時間仍需額外時間戳 |
| 3 | CONFIRMED 高 | A 點起始幾何接近奇異、關節零位本身降秩。起步由舊零命令換至實測起點也有跳變 | 區分起點切換與整段反覆抖動，檢查重規劃與起點 |
| 3 | CONFIRMED 高 | 8 s 下限與 0.025 rad/s 峰值上限解釋慢。到位後 J1、J2 的偏差可造成數 mm 影響 | 同步驗證關節穩態、外部 TCP 和機座標定。暫不加速 |
| — | RULED OUT 高，限 12/22 此 A 段 | 毫米級偏差完全來自 IK 數學殘差、反覆跳換 IK 分支及長達 300 ms 的 CAN 回覆中斷。重算殘差 0.000595 mm、整段一個三次點列、兩側最大 gap 10.248 ms | 不推廣至其他目標、舊 750 Hz 測試或未記錄的總線事件 |
| — | UNKNOWN | 馬達韌體實際模式及 PMAX/VMAX/TMAX、內部限流、實體質量與摩擦、外部 TCP、真正結構振動頻率、100 Hz 改版後的實機改善量 | 需原始發送與回覆、廠商設定紀錄及外部感測。沒有變更任何設定 |

<a id="architecture"></a>
## 2. 系統、版本與證據邊界

### 2.1 控制與回授

`ros2 topic pub --once` 發布 `/ik/right/target`（`std_msgs/msg/Float64MultiArray`，world 絕對 m、RPY degree）→ `/ik_control_node` 呼叫本地 DLS → 同節點的 TrajectoryClient 組完整七軸點列 → `/right_joint_trajectory_controller/follow_joint_trajectory`（`control_msgs/action/FollowJointTrajectory`）→ 右 JTC → ros2_control position 介面 → 右 OpenArmHW → SocketCAN → 馬達。每筆位姿一個 Goal，取樣率不代表 Topic 發布率。

| 通訊 | 發布／提供端 | 接收／呼叫端 |
|---|---|---|
| `/joint_states` | joint_state_broadcaster 讀硬體狀態介面 | IK、robot_state_publisher、選用的 openarm_motion_recorder |
| `/robot_description` | robot_state_publisher | controller_manager、IK。後者對照本地 URDF |
| 左右各自的 `/…_joint_trajectory_controller/controller_state` | 相應 JTC | 記錄器，另有右側 inspect_right_hold |
| `/controller_manager/list_controllers` 與 `list_hardware_components` | controller_manager | IK 呼叫檢查控制器、外掛與 claimed 介面 |
| 右側 Action | Server 為 right_joint_trajectory_controller | Client 為 ik_control_node，實機預覽不建立 Action client。程式等待接受與結果，運動時用 joint_states 監看 |
| CAN 原始回覆 | 雙臂各 7 顆馬達 | OpenArmHW、CanGuard、錄製器各自有接收路徑。收到封包的時刻可能不同 |

左 JTC 也有 Action Server，右 IK 沒有對左側發 Goal。`/…/joint_trajectory` 是另外一個命令入口，本流程未使用，現場要排除其他命令來源。參閱[通訊表](../OPENARM_REAL_STATUS.md)及 [Jazzy JTC 介面](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。

### 2.2 運行與建置比對

- [唯讀快照](evidence/status.txt) 23:18 的本機 Domain 78 未發現活動控制器，兩個 CAN 介面 UP、MTU 16、ERROR-ACTIVE、1 Mbps。can0 為 `LAB_USB_CAN_SERIAL_B`，can1 為 `LAB_USB_CAN_SERIAL_A`。[23:37 複查](evidence/final_status.txt)仍無可見控制器，前後兩次封包計數未變，每側 RX 301168、TX 150584。18:15 的序號對應剛好相反。不能把這些序號寫死為左右。舊兩次記錄見 [17:51](evidence/ros2_control_node_62943_1798019474683.log) 與 [18:12](evidence/ros2_control_node_65787_1798020727433.log)。
- [最近控制器日誌](evidence/ros2_control_node_74522_1798038249156.log) L3、6、8、12、21、61、74、80–85 記錄 100 Hz、FIFO 申請失敗、URDF 命令限幅未啟用、左右配置、none 及兩次右臂 Action 成功。23:06 已關閉。沒有這兩次完整 motion_logs，無法據此判定 IK PASS、實體側別或新版本改善。
- [建置證據](evidence/build.txt) 中 openarm_ros2 Git `57576b7c`、openarm_description `1717c4fa`，當時工作樹乾淨。依本機 CMake flags.make 和 link.txt 在暫存目錄重建，與 build 的物件檔和 install 連結指向的共享檔逐位元相同。硬體 .so SHA-256 為 `2db968a98e964d0bfd82e85f2a583d8dbb64ed67c5126c7c398004aed343f3d8`。編譯有舊 on_init API 的棄用警告，未發現它造成運動異常的證據。
- **目前磁碟原始碼與安裝驅動一致。已退出程序實際載入的 inode 無法回溯證明。** 下次已合法啟動後，以 [inspect_runtime.py](inspect_runtime.py) 讀 /proc/PID/maps、比對裝置號、inode 和 SHA-256。這也能找出 overlay、替換檔或多個管理器。沒有活動程序時應報 UNKNOWN，不得為取得版本單獨開機。
- CAN 為 libopenarm-can1/dev `1.4.1-1.ubuntu24.04.1`，ldd 解析到 `libopenarm_can.so.1`。自[官方 PPA 原始碼目錄](https://ppa.launchpadcontent.net/openarm/main/ubuntu/pool/main/o/openarm-can/)取得 [dsc](evidence/openarm-can_1.4.1-1.ubuntu24.04.1.dsc) 及對應 orig/debian 壓縮檔，核對 dsc 內兩個 SHA-256、標頭樹與 /usr/include/openarm 全同，dpkg --verify 無異常。沒有把此比對推論為馬達韌體版本相同。
- controller_manager 4.50.0、JTC 4.43.1。已查閱對應版本的 [CM](https://github.com/ros-controls/ros2_control/tree/4.50.0/controller_manager) 和 [JTC](https://github.com/ros-controls/ros2_controllers/tree/4.43.1/joint_trajectory_controller) 原始碼。重播直接連結本機 .so，沒有初始化 ROS、啟動 Mock 或硬體。原始碼、記錄及程式的適用版本見 [SHA 清單](evidence/inputs.sha256)。
- [Xacro 離線重建](evidence/model.txt) 的 real、mock 與磁碟 URDF 逐位元一致，兩份 YAML 也與過濾後上游組態一致。`real.urdf` 本身只有一行，下文以[只增加排版的 XML](evidence/real_indented.xml)定位。未能讀到已停止系統的歷史 /robot_description。

### 2.3 週期與覆蓋來源

[arm_only_bringup.launch.py](../arm_only_bringup.launch.py#L129) L129–135、144–153、167–175 過濾原始控制器，保留原生 750 及另存 100 Hz。**省略 update_rate 預設 750**。顯式 `update_rate:=100` 選 [controllers_100hz.yaml](../arm_only_config/controllers_100hz.yaml#L3) L3 並核對數字，管理器及 spawner 讀同一路徑。工作空間 overlay、其他 launch、額外參數檔或啟動不同程序時需以實際 cmdline、日誌、param get 為準。另見 [CM](evidence/controller_manager.cpp#L751) L751、853、3450–3467、3592。

[12/22 A 日誌](evidence/ros2_control_node_30088_1797953131493.log) L3、6、8、61、74、81–82 證實 100 Hz、未取得 FIFO、未啟用管理器命令限幅、none。10 ms 是名目週期。8034 筆 controller_state 的時間差最小／中位／P99／最大為 9.406／9.999／10.256／10.471 ms。YAML 的 state_publish_rate=50 未將這批輸出限制到 50 Hz，對應原始碼每次 update 嘗試 publish，action_monitor_rate=50 管理 Action 事件。21 份含真機外掛且為 100 Hz 的日誌沒有符合 overrun 的 WARN，7 份 750 Hz 中 4 份有，共 75 條匹配訊息。警告可能節流，各次時長不同，不可當成丟幀率。無 WARN 也不能保證硬即時。


<a id="kinematics"></a>
## 3. 運動學與末端偏差

### 3.1 模型、座標與解的穩定性

- [本地模型](../openarm_v20_bimanual.urdf)、[生成後模型](../arm_only_config/real.urdf)、[檢核](../arm_checks.py#L14) L14–44 和 [DLS](../check_kinematics.py#L32) L32–110 使用 world 下的右 J7 child `openarm_right_ee_base_link`。零姿態原點 (0, −152.5, 261) mm，左肩在 +Y 側。此點位於模型 J7 轉軸上，無法由單一轉軸定義實體法蘭的軸向中心，更沒有量得工具偏移。[官方模型說明](https://docs.openarm.dev/api-reference/description/)只作背景，幾何以本機 URDF 為準。
- 右臂局部軸 J1 至 J7 依序為 −Y、−X、−Z、−Y、−Z、+Y、+X，左臂 J1、J6 反向。右臂位置範圍 rad 依序為 [−1.3963,3.4907]、[−0.17453,3.3161]、±1.5708、[0,2.4435]、±1.5708、±0.7854、±1.5708。J1–2、J3–4、J5–7 的 URDF 速度上限約 16.755、5.4454、20.944 rad/s，effort 上限 40、27、7 Nm。這些數字不可直接推論為驅動已啟用的限幅。兩側 hand=false，共十四個臂關節，無手指控制器。URDF 對得上仍不能驗證編碼器零位、安裝方向、機座水平或實際負載。
- RPY 以 Rz(yaw) Ry(pitch) Rx(roll) 組合，角度輸入度。DLS 使用世界座標線速度與角速度 Jacobian、旋轉對數、角權重 0.20、阻尼 0.015。每步各分量限 0.12 rad 並截到位置界，最多 90 次，內部位置與角殘差判準 1e−6 m、5e−6 rad，見 L13–14、L76–110、124–132。解算步幅不限制馬達速度。[IK 節點](../ik_control_node.py#L48) L48–64 用即時右臂實測作種子，外層再驗殘差 1e−5 m、1e−4 rad。沒有顯式零空間避限或保證全域最適。
- [獨立驗算](mechanics.py)以 SciPy 逐鏈 FK 及中央差分 h=1e−6 rad 測兩臂各 28 個姿態。FK 位置與矩陣最大差 2.22e−16 m、6.66e−16，Jacobian 平移與旋轉最大分量差 1.30e−10、2.16e−10。共用 URDF，故只能排查演算法。
- [奇異值與路徑](data/condition.csv)顯示零姿態秩 5，實測起點秩 6，加權條件數 1011.87、最小奇異值 0.000560，到 A 為 21.21、0.02652。201 點中離最近關節界最小 0.361°。條件數依角權重而異。起點對逆解較敏感，不能由此斷定整段反覆抖動。128 組一個位置碼量級的種子擾動全部成功，最大解差 0.02107°。此次實測種子重算 A 與存檔終點差 <1e−12°。另以三種種子測 A、原始 B 及 B′，結果見 [IK 表](data/ik.csv)、[數值紀錄](evidence/mechanics.txt)。這組小範圍測試未見不合理換支，遠端姿態或連續新目標尚未排除。

### 3.2 三種誤差要分開看

1. **IK 殘差**為規劃終點 FK 與輸入目標之差。歷史 A 重算為 0.000595 mm、0.00000948°。
2. **追蹤與模型末端誤差**。曲線關節誤差採回授減同時間 JTC reference，跟隨落後正向命令時是負值。運動中 FK 同樣比較回授與 reference。程式到位判定比較回授與 IK 終點，以及 FK 與使用者目標。位置為三維歐氏距離乘 1000，角度為相對旋轉最短角，非逐項相減 RPY。在運動開始前也能有上一次保持誤差，不能將剩餘路程當成跟隨誤差。
3. **實體 TCP 誤差**須用外部已標定量具，在同一 world、同一工具點、同一時刻與輸入目標比較。外部減 FK 可進一步找零位、連桿幾何、撓曲、負載與座標標定問題。整份歷史資料均缺這個真值。

| 來源，位置 mm | 回授 FK XYZ | 到目標 mm / ° | J1 / J2 / J3 / J4 對位置偏差的有號投影 mm |
|---|---|---|---|
| 動態檔 A (10,−152.5,266) 最後一筆 | 11.822, −155.390, 265.572 | 3.443 / 0.606 | +2.664 / +2.634 / −0.220 / −1.636 |
| 靜態檔 B′ (20,−160,271) 最後一筆 | 22.216, −155.533, 270.328 | 5.031 / 0.740 | +2.451 / +3.609 / +0.383 / −1.411 |
| 先前另一次 A 終端角度，四捨五入 | 16.300, −147.703, 265.411 | 7.941 / 1.918 | +9.344 / +3.082 / −0.171 / −4.314 |

B′ 的 Y 與原始 B (20,−152.5,271) 相差 7.5 mm。B′ 的穩定視窗最差角度曾報 0.743°，表中只列末筆。第三列來自終端，非同次錄製。A 動態檔的 J1、J2、J3、J4 貢獻向量長度分別約 5.066、3.139、0.261、3.292 mm。以 128 個關節子集合精算替換角度的 FK，依 Shapley 權重平均所有替換次序的邊際向量，再投影至「回授 FK 減參考 FK」方向。負值代表抵銷，向量總和精確還原偏差，投影和與到命令位置的誤差會差 IK 殘差。J5–7 在此模型指定點位置貢獻為零，仍影響姿態及有偏移的工具。**J4 的速度尖峰最明顯，定位則必須一起看 J1、J2。**

![末端誤差與有號貢獻](figures/FK.png)

[逐關節向量](data/contributions.csv) · [時間序列](data/fk.csv)

<a id="planner"></a>
## 4. 軌跡、取樣與 JTC

### 4.1 真正送出的點列

[trajectory_client.py](../trajectory_client.py#L174) L174–188、219–241 以所有關節共用的三次時間律生成 q、v，令 Δ 為終點減起點，u=t/T。

- q=q₀+Δ(3u²−2u³)，v=6Δu(1−u)/T，a=6Δ(1−2u)/T²，內部 jerk=−12Δ/T³。起終速度為零，位置及速度銜接靜止段。加速度在起終有跳變，整段沒有有限 jerk 保證，沒有獨立加速度及 jerk 限制。
- 實機 T 取 8 s 和 1.5 max|Δ|/0.025 的較大者，另檢查單次 25° 和 60 s。重播這一筆 A 得 T=17.60025 s，J4 峰值 1.43239°/s、0.32554°/s²、段內 |jerk| 0.03699°/s³。不同起點會得到約 17.74 s 等其他時間。加快 Topic 發布無法縮短這段。
- 現版 n=ceil(T/0.01)，含首尾 n+1 點。L221 舊註解與實作有落差。[舊檔](../backup_can_startup/trajectory_client.py#L223) 以 0.02 s 切分，其他防護亦有差異，不可直接換回。[早期 Mock 腳本](../frequency_test/run_mock.sh#L25) 預期舊值，不能拿來測現版。
- [JTC 原始碼](evidence/joint_trajectory_controller.cpp#L296) L296–329、429–449、614、1411–1444 在本設定以當下取 reference、超前一個 update 週期取 output，按已配置介面寫出。interpolate_from_desired_state=true，第一點時間為零。[取樣器](evidence/trajectory.cpp#L146) L146–200、279–365 的 none 在兩點間取下一點，**不做連續內插**。對 q+v 使用三次 Hermite 的參數字串為 `splines`，見本機 `/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/interpolation_methods.hpp` L30–39 及 [Jazzy 軌跡說明](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)。
- **切換當下另外有一步**。[首筆跳變](evidence/start.txt) 由原先 0° 輸出轉向回授起點，J6 +0.46996°、J2 +0.42621°、J4 +0.36070°，遠大於表內軌跡內部步距。這會改變原保持力矩。下表刻意分開，起步瞬態值得先記錄，不能解釋 10 s 後反覆發生的所有尖峰。

### 4.2 同時間戳、同目標，離線只換點距及插值

[重播器](src/sample.cpp)直接使用安裝的 Trajectory::sample 和 CAN 函式庫，沒有連接馬達。以動態檔前一筆實測和最終輸出重建三次點列，對照歷史兩路七軸訊號。50 Hz + none 的最大 reference、output 差都僅 1.07e−14°。100 Hz + none 最大差約 0.02151°。所以此動態檔能驗證舊版，不能當成新版效果。以下皆固定 CM 100 Hz，逐一沿用實測週期時間，多取樣只增加 Action 點數。

| 點列 Hz／JTC | 點數 | J4 最大相鄰步距 ° | 步距除實際 dt 峰值 °/s | 輸出重複 | 推算 MIT 碼重複 | 跨 ≥2 碼次數 |
|---|---:|---:|---:|---:|---:|---:|
| 50 none | 882 | 0.028616 | 2.893 | 49.97% | 61.40% | 89 |
| 75 none | 1322 | 0.019084 | 1.935 | 24.96% | 56.34% | 0 |
| 100 none | 1762 | 0.014316 | 1.452 | 0% | 56.34% | 0 |
| 200 none | 3522 | 0.014320 | 1.452 | 0% | 56.34% | 0 |
| 50、75、100、200 splines | 同各列 | 0.014520 | 1.432 | 0% | 56.34% | 0 |

這裡的差分斜率是離散輸出的變化速率，非馬達速度。[完整 8 組](data/jtc.csv)和[既有隔離 Mock](../frequency_test/20261222_235015/summary.csv)趨勢一致，後者 50 Hz 重複 49.91%，統計視窗略有差別。單次實驗看不出提高到 200 Hz 的必要，**100 Hz 是待驗基準，尚無最適頻率結論**。

![J4 輸出與重編碼](figures/MIT.png)

### 4.3 過衝、碰撞及選型

對每段 Hermite 求導數的實根、速度極值及端點，七軸上述四組超出位置端點至多 2.78e−17 rad，最大速度 0.025000001412 rad/s，奈秒截斷下沒有嚴格速度裕度。合成反例為首尾同角、兩端速度方向相反且大小 0.025 rad/s，能產生 0.007154° 過衝。實作若改成 splines 須先對每一條新軌跡含起點切換逐段驗界、驗速並核對時間戳。

[離線 FCL](src/mesh.cpp) 依 A 的共同關節路徑、固定錄得的左臂、25 個 URDF 碰撞網格、140 對涉及右臂的非相鄰組合取 201 個相位，最小[表面距離](data/surface_check.csv) 12.5483 mm，右 base 與 link2。工具點離起終直線最大 1.201 mm。這是表面取樣，不能排除取樣間穿越、完全包含、相鄰干涉、真實跟隨偏差、線束、工具、桌面或錯側。實機程式未見完整自碰與環境碰撞預檢，沒有宣告這條路徑對現場安全。

先保留現版。若證據集中在起停且已排除舊保持值跳變，再評估 [Ruckig](https://docs.ruckig.com/) 的 jerk 限制。若將來需要多段幾何路徑重新配時，再評估 [TOTG](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html) 與重新碰撞檢查。兩者都不能直接消除位置量化、傳動阻力或穩態負載偏差，本次未導入。


<a id="mit"></a>
## 5. MIT Control 完整資料流與總線

### 5.1 程式位置與變數

表中簡稱均指本次核對的版本。P 為 [trajectory_client.py](../trajectory_client.py)，I 為 [ik_control_node.py](../ik_control_node.py)，Y 為 [controllers_100hz.yaml](../arm_only_config/controllers_100hz.yaml)，J 為 [joint_trajectory_controller.cpp](evidence/joint_trajectory_controller.cpp)，T 為 [trajectory.cpp](evidence/trajectory.cpp)。官方硬體原檔位於 `~/openarm_ws/src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp`，C 為其[快照](evidence/openarm_simple_hardware.cpp)，H 為[標頭](evidence/openarm_simple_hardware.hpp)。D 為 [dm_motor_device_collection.cpp](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_device_collection.cpp)，M 為 [dm_motor_control.cpp](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_control.cpp)。行號以 1 起算。

| 變數或階段 | 來源 → 實際使用的介面 → 去向 | 檔案與行號 | 證據範圍 |
|---|---|---|---|
| Desired Position | XYZ、RPY → IK 右七軸 rad → positions → FollowJointTrajectory → JTC output → 每軸 position → pos_commands_[i] → MIT q | I 22–36、48–74、115，P 26–28、47–53、219–250，Y 123–141，J 296–329、429–449，C 167、210–212、285–293，D 104–131，M 136–155 | 歷史 JTC output 有存，完整實機 TX 待錄 |
| Desired Velocity | 三次導數 rad/s → velocities → JTC 點列。若用 splines 可參與內插。現版 none 且沒 claim velocity，vel_commands_[i] 由 0 初始化 → MIT dq | P 227–239、135–159，T 146–200、279–365，Y 134–139，J 429–449，C 168、213–215、291 | 正常此配置預期 0，Python 速度沒有沿速度命令介面傳給驅動 |
| Feedforward Torque | 點列沒填 effort，未 claim effort，tau_commands_[i] 初始 0 → MIT tau | P 234–241，Y 134–139，C 169、216–217、291，M 143–155 | 正常此配置預期 0。馬達回授 effort 可以非 0 |
| Kp | [control_gains.yaml](evidence/control_gains.yaml) → [ros2_control.xacro](evidence/ros2_control.xacro) → [real XML](evidence/real_indented.xml) → info.hardware_parameters → kp_[i] → 每軸 MIT | YAML 16–37，Xacro 59–86，XML 614–620、746–752，H 104–105，C 63–68、291，M 136–155 | URDF 指定值覆蓋預設，非 JTC PID |
| Kd | 同一路徑讀取 kd1 至 kd7 → kd_[i] → 每軸 MIT | 同上 YAML、Xacro，XML 621–627、753–759，C 69–71、291，M 136–155 | 沒有自動增益排程的證據 |
| 打包、送出 | MITParam 順序 kp,kd,q,dq,tau → mit_control_all → mit_control_one → 依型號限幅、整數截斷、排成 q,dq,kp,kd,tau → SocketCAN | C 285–302，D 63–69、104–131，M 136–155、222–243，[can_socket.cpp](evidence/openarm-can-1.4.1/src/openarm/canbus/can_socket.cpp) 152–155、191–213 | 非 MIT 模式路徑可能拒絕，底層發送失敗沒有逐軸傳回上層，write 回 OK 不代表馬達收到 |
| 回授 | CAN 狀態 → 解析 q,dq,tau、狀態與溫度 → 馬達快取 → read 複製 position、velocity、effort → broadcaster。JTC 只拿 position state | M 88–112，[dm_motor_device.cpp](evidence/openarm-can-1.4.1/src/openarm/damiao_motor/dm_motor_device.cpp) 36–65，D 184–207，C 192–206、253–266，Y 134–139 | ROS 速度是馬達回授，非 Python 速度或位置差分。不可視為校正過的力矩感測器 |

在本路徑未找到重力、摩擦、外載或速度前饋補償。雖然外掛匯出三種 command interface，啟動後要看 claimed 欄位才知道生效項目。上述 0 是正常路徑中**進編碼器前**的值。不可將未記錄的每一幀、其他控制器或韌體內部電流命令也定為 0。

### 5.2 尺度、截斷與增益

[馬達型號表](evidence/openarm_simple_hardware.hpp#L79) L79–96 和 [CAN 範圍表](evidence/openarm-can-1.4.1/include/openarm/damiao_motor/dm_motor_constants.hpp#L150) L150–164 的本機數字如下。對稱位置範圍全部 ±12.5 rad，16 bit，25/65535 rad = 0.02185694°/碼。速度與力矩各 12 bit。Kp 為 0–500，Kd 為 0–5，每碼 0.12210、0.001221。C 153–155 直接使用名稱仍寫 V10 的 DEFAULT_MOTOR_TYPES，與 XML 中 v20 機構版本分開指定。此處增益對應 default 組。須核對兩臂實際馬達銘牌、電壓版本及韌體的 PMAX/VMAX/TMAX 是否符合該表。舊字樣本身不足以證明裝錯驅動。

| J，左右相同 | 驅動型號 | 速度 ±rad/s，°/s 每碼 | 力矩 ±Nm，每碼 Nm | 設定 Kp / Kd | 依封包解碼 Kp / Kd |
|---|---|---|---|---|---|
| 1 | DM8009 | 45，1.259248 | 54，0.026374 | 70 / 2.75 | 69.96337 / 2.749695 |
| 2 | DM8009 | 45，1.259248 | 54，0.026374 | 70 / 2.5 | 69.96337 / 2.499389 |
| 3 | DM4340 | 10，0.279833 | 28，0.013675 | 70 / 2 | 69.96337 / 2 |
| 4 | DM4340 | 10，0.279833 | 28，0.013675 | 60 / 2 | 59.95116 / 2 |
| 5 | DM4310 | 30，0.839499 | 10，0.004884 | 10 / 0.7 | 9.89011 / 0.699634 |
| 6 | DM4310 | 30，0.839499 | 10，0.004884 | 10 / 0.6 | 9.89011 / 0.599512 |
| 7 | DM4310 | 30，0.839499 | 10，0.004884 | 10 / 0.5 | 9.89011 / 0.499389 |

M 222–243 先夾限再將 (x−min)/(max−min) × (2^bits−1) 轉整數，非四捨五入。以[實際編碼測試](data/codec.txt)驗證超界、零與飽和值。0 對應 q=32767，dq=tau=2047。線性反解在負半碼，J4 分別約 −0.01093°、−0.13992°/s、−0.00684 Nm。這不證明韌體真的給了固定負偏扭矩。J4 峰值時每 10 ms 僅前進約 0.01432°，不到一碼，重複命令符合預期。**這一碼的量級不足以直接等同於 1.25° 落後。** 歷史 A 輸出角、推定零速度及零前饋皆遠離此編碼飽和範圍。電流限制、保護、減速器背隙、真實摩擦和負載未知。

### 5.3 讀寫時序、ID 與失效可能

[控制迴圈](evidence/ros2_control_node.cpp#L141) L141–175 依序 read → update → write，100 Hz 共用 10 ms 預算。左右各一個系統，沒有假定兩臂在同一微秒更新。

1. 右 can0、左 can1 為 XML L607–631、739–763 的邏輯設定，Classic CAN，1 Mbps，標準 ID，DLC 8。H 79–96、[arm_component.cpp](evidence/openarm-can-1.4.1/src/openarm/can/socket/arm_component.cpp#L34) L34–41、[註冊](evidence/openarm-can-1.4.1/src/openarm/canbus/can_device_collection.cpp#L25) L25–31 以及 [map](evidence/openarm-can-1.4.1/include/openarm/canbus/can_device_collection.hpp#L35) L35、50，依回覆 ID 遞增迭代 J1→J7。每條 bus 重用 TX 0x01–0x07、RX 0x11–0x17。因此單看七個 ID 不能辨別左右。實際上線順序仍受排隊和仲裁影響。
2. C 253–266 先 refresh_all，以 ID 0x7FF 發各軸 `j 00 CC 00 00 00 00 00`（M 39、74–85），recv_all 預設首次等 500 µs，隨即取目前的馬達快取。write 重建 vector、依軸送 MIT 並 recv_all(100)。[openarm.cpp](evidence/openarm-can-1.4.1/src/openarm/can/socket/openarm.cpp#L72) L72–76、90–135 與 [openarm.hpp](evidence/openarm-can-1.4.1/include/openarm/can/socket/openarm.hpp#L74) L74 顯示後續 select 為零等待、上限 64，並不等滿七軸。socket L107、237–251 的 100 µs 接收逾時並非整輪的時限。執行緒喚醒、USB 排程、發送佇列、記憶體配置及解析另計。
3. 同一週期回覆可分批到達。後到的回覆可能下次才讀到，某軸舊值也可能再發布新 ROS stamp。CAN 庫本身會記 responses、last_response 及 error_code（dm_motor_device.cpp L36–65），部分回覆在驗證有效狀態前已計數。未見 OpenArmHW::read 用這些資訊設置每軸新鮮度或 fault 閘門。這是程式風險，舊紀錄缺逐軸實際取用時間，尚無法斷言發生率。
4. 若每軸每輪各一個 refresh 與 MIT 且各有回覆，每 bus 每輪 28 幀，100 Hz 為 2800 幀/s。以 8-byte 標準幀含幀間隔最少 111 bits 粗估，不含填充、重送等即 31.08%。750 Hz 同條件至少 233.1%，此回覆模式無法持續。這是容量檢查，不能反推歷史每次都成功交換 28 幀。勿用預設 750 在現場重試。

### 5.4 缺少的封包證據與被動診斷

[原記錄器](../motion_recorder.py#L67) L67–94 過濾至回覆 ID 並排除本地傳送，CAN CSV 沒有完整雙向 payload。[單元測試](test_diag.py#L31)使用的兩段保持資料只作解碼例，例如 J4 `83107ff1eb6667ff` 得 q≈17.1468°、dq/tau 碼 2047，`1482cd80086d1b17` 得回授約 15.6824°。**兩者並非本次歷史動作中可對時的 TX/RX。**

新增 [socket_trace.py](socket_trace.py) 在控制迴圈外獨立接收，保留 ifindex、USB 序號、SO_TIMESTAMPNS、取出時間、ID、DLC、flags、drop 計數與 hex，兩條 bus 同機收集，緩衝落盤。依 [Linux SocketCAN 文件](https://docs.kernel.org/networking/can.html)以 recvmsg 的 MSG_DONTROUTE 判斷本機產生，再交叉檢查 ID、DLC 與回覆低四位。**本機回送是傳送端證據，無法知道是哪個 PID、實體端是否執行或精確上線時間。** 若關閉回送、介面重建、多發送源、時間跳變、溢出或缺幀，該段不可作可靠配對。回覆沒有序號標示屬於哪次刷新，不能用鄰近時間假裝有一對一 RTT。

[離線解碼](decode_mit.py)將生命週期幀、refresh、一般 MIT、回授與未知分開。TX 按高位在前以 16/12/12/12/12 切割。RX 首位元組高半為狀態，後接 q16、dq12、tau12、兩個溫度欄。狀態非 1 先標記待查，詳細定義仍需對版韌體。檢查增益碼、零速度碼與零力矩碼、漏流、時間連續、介面和 drop。[分析器](review_run.py)以記錄開始時鐘對齊，取相差 <5 ms 的最近 JTC 時戳，報告一碼內比例、最大跨碼與重複率。這個分析窗沒有改任何控制門檻。觀測器沒有訂閱 CAN 錯誤幀，需另看 ip 的前後統計。第一輪需驗證主機負載與觀測本身是否影響時序，必要時使用另機獨立被動分析儀。


<a id="history"></a>
## 6. 歷史實機訊號

[動態 A](../motion_logs/20261222_232637_630020_real/session.json) 約 81 秒，左右均有資料。右側 controller 8034 筆、joint_states 對應 8033 筆。取 output 初變至末變及其後一個樣本，約 7.548–25.139 s，運動段兩種 ROS stamp 最近配對最大差 0.1561 ms，另核對 position 一致。[B′ 靜態檔](../motion_logs/20261222_232016_864766_real/session.json) 僅約 10 秒、990 筆右側狀態，不能取代第二次動態實驗。兩檔都以 ROS 名稱識別側別。

圖中的 Planner 為依端點及時間律**重建**，JTC reference 與 output 為實錄，Motor actual 為驅動送至 ROS 的馬達回授。速度和 effort 取 joint_states，沒有從圖線微分當成實測，CAN 間隔取同 bus 同回覆 ID 相鄰核心時間。ROS 觀測約 100 Hz，不能辨識更高頻的結構振動或驅動內迴路。

| 關節 | 規劃峰速 °/s | 回授峰速 °/s | 尖峰數 | 跟隨最大 / RMS ° | 最終有號差 ° | 回授絕對峰值 Nm |
|---|---:|---:|---:|---:|---:|---:|
| J4 | 1.4324 | 13.2921 | 28 | 1.2503 / 0.7751 | −0.8733 | 1.2513 |
| J6 | 0.8116 | 11.3332 | 25 | 1.1343 / 0.6599 | −0.4736 | 0.1783 |
| J1 | 0.6013 | 9.4444 | 19 | 0.9729 / 0.5763 | +0.6729 | 1.2527 |

[七軸指標](data/joint.csv) · [速度事件](data/peaks.csv) · [CAN 間隔](data/can.csv) · [對時與 FK 結果](evidence/traces.txt)。事件為絕對回授速度局部峰值 ≥4°/s、間隔至少 15 個樣本。此為離線提取規則，沒有改控制器。運動中相對瞬時參考的 FK 峰值 4.604 mm、1.339°。26 s 後相對 A 的位置偏差仍約 3.307–3.443 mm，J4 回報角度峰峰值 0°，表示偏差持續且在回授解析度內靜止。

![J4 同步五條曲線](figures/J4.png)

![J6 同步五條曲線](figures/J6.png)

![J1 同步五條曲線](figures/J1.png)

其他關節可逐張開啟 [J2](figures/J2.png) · [J3](figures/J3.png) · [J5](figures/J5.png) · [J7](figures/J7.png)。

### 6.1 J4 有沒有先卡住再追上

![J4 事件局部圖](figures/J4_zoom.png)

| 秒 | reference ° | output ° | 回授 ° | 回授−參考 ° | 速度 °/s | effort Nm |
|---:|---:|---:|---:|---:|---:|---:|
| 9.859 | 1.1580 | 1.1712 | 0.5136 | −0.6444 | −0.140 | 0.650 |
| 10.279 | 1.4535 | 1.4686 | 0.5355 | −0.9180 | +0.140 | 0.923 |
| 10.319 | 1.4838 | 1.4990 | 0.8196 | −0.6641 | **13.292** | 0.294 |
| 10.379 | 1.5298 | 1.5453 | 1.2349 | −0.2949 | −0.420 | 0.294 |

- 前 420 ms，JTC output 淨增 0.2974°，回授只進一碼 0.02186°。落後擴大，力矩整體上升但 42 步中有 3 步下降。接著約 100 ms 回授增加 0.6994°，output 只增加 0.0767°，回授力矩下降。可確認上游在推進，尚不能確認同時每個 MIT 封包。
- 中間 11.90–20.75 s 有 15 段回報完全相同 ≥200 ms，最長 470 ms。以峰前約 120 至 40 ms 檢查 output 上升、回授淨增加不超過一碼、落後與力矩上升，再以前 40 至後 60 ms 檢查回授增幅超過輸出且力矩下降。[28 筆中 21 筆符合](data/j4_events.csv)。峰距最小／中位／最大 0.24／0.50／1.13 s，不是固定週期。規則為回顧性探索，事件並不獨立，需用新資料重驗。
- can0 J4 共 16136 筆，平均間隔 5.000 ms、中位 1.999 ms、P99 8.320 ms、最大 8.521 ms。刷新及控制兩種回覆可以交錯，不能將平均 5 ms 當作 CM 200 Hz。逐峰 ±50 ms 內最大 gap 的中位 8.257 ms，離峰超過 100 ms 的相同窗為 8.259 ms，峰附近最差 8.444 ms。兩側最差 10.248 ms，記錄器未報 drops 或倒時。**該次未看到尖峰專屬長 gap。** 仍不能排除驅動快取、主機排程、命令漏送或別次出現的 CAN Guard 事件。
- 支持黏滑或彈性蓄力的部分為低速時回報位置停滯、落後與力矩一起增加、集中釋放。尚不能獨立歸因的部分為量化會形成平台，PD 本來就會隨位置差增力且速度上升時降低出力，力矩也是同源回報。缺負方向、獨立位移或電流、相同負載下的對照。速度尖峰同時有多碼位置變動，單純零附近速度量化也不足以解釋全貌。

### 6.2 靜態保持與負載

[重力估算](data/gravity.csv)用 URDF 七個連桿質量和質心、world −Z、實測姿態計算靜態對抗重力需求，以勢能差分交叉檢查，最大相差 3.95e−9 Nm。PD 試算用名目增益、ROS output 與回授，假設 dq 目標及前饋為 0，角度單位 rad。下列為各段代表值，細微非零 D 也可能是速度碼造成。

| 姿態／軸 | 假設 PD Nm | 回授 Nm | 模型重力 Nm | 其中末端連桿 Nm |
|---|---:|---:|---:|---:|
| 初始 J4 | −0.373 | −0.417 | +0.060 | +0.075 |
| A J4 | +0.919 | +0.868 | +0.618 | +0.263 |
| B′ J4 | +0.988 | +0.923 | +0.893 | +0.356 |
| A J1 | −0.792 | −0.884 | −0.240 | +0.134 |
| A J2 | −0.487 | −0.593 | +0.040 | −0.028 |
| A J6 | +0.083 | +0.066 | −0.073 | −0.073 |

A 到 B′ 的 J4 模型重力增約 0.275 Nm，回授僅增約 0.055 Nm，部分軸方向亦不符。J7 末端本體模型約 0.528 kg，是否符合現況無夾爪馬達、安裝件與線材質量需實秤。**不能直接將模型值或回授減模型值當成應補償力矩。** 建議先核對馬達設定、零位、安裝方向、質量與姿態依賴，再評估摩擦方向性。未加任何補償。

<a id="safety"></a>
## 7. 安全機制查核

| 項目 | 證據及結論 | 邊界或風險 |
|---|---|---|
| 啟動與停止 | C 223–246、305–351。activate 開啟馬達並呼叫 return_to_zero，先送一組零位置，之後才讀姿態，分 200 步、每步睡約 10 ms 回零。deactivate 三次 disable | **啟動本身可讓雙臂移動**，先於 IK 及人工確認。不是校正編碼器。正常停用無回零程序，失去支撐可能下落。異常退出不能保證三次 disable 執行 |
| 描述與控制器 | arm_checks L14–44，P 135–160。運行時比較兩套外掛、14 名稱、軸向、上下界、world 到兩端鏈、三控制器 active、各七個 position、唯一描述與狀態發布端 | 無法核對實體接線、外掛二進位、馬達 gain 或碰撞環境。預覽仍需活動硬體 |
| 起點與安全界 | I 38–46、66–80，P 87–123、174–188。首次雙臂絕對角 ≤3° 或有效上次 PASS。回授須 14 個不同正確名稱、有限、在限內、時間前進，訊息年齡和本機接收年齡 ≤0.3 s。目標與步幅再驗 | 預覽在起點許可之前返回。預覽成功並不等於可動。未見自動環境或完整自碰預檢，3° 不能替代 |
| 核准 | P 190–218、243–250。實機使用本機 TTY 和隨機 MOVE 字串，60 s，完全相符，持續檢查回授，複驗兩臂變化 ≤0.3°、來源 GID、重算 IK 變化 ≤0.3°、送前再核起點 | 不可代填、重播或加空白。Sending 日誌早於送出，不能當接收證明 |
| CAN Guard | [motion_checks.py](../motion_checks.py#L16) L16–114。兩側共 14 回覆 ID，300 ms 內收齊，背景約每 10 ms 排空。拒絕本機回送、截斷、倒時、≥300 ms 間隔或過舊及接收工作停滯，失敗鎖存 | 並不檢查原始 TX、所有狀態碼、馬達是否正確執行或 OpenArmHW 取用的樣本。系統時鐘變動也可能觸發。不是獨立安全回路 |
| 運動範圍 | P 66–85、257–262。右側各關節在起終點區間向外各 3°，左側相對起始 ≤2° | 不等於相對即時 reference 誤差 ≤1°，也未直接封鎖 13°/s 速度尖峰。錯側接線甚至可能同時騙過兩側軟體標籤 |
| Action 與取消 | P 249–286。等接受 4 s，結果等待 T+5 s，異常嘗試取消。若還等接受再等 2 s，取消答覆 2 s。[JTC 取消](evidence/joint_trajectory_controller.cpp#L1483) L1483–1514 切換保持等處理 | goals_canceling 只表示接受取消，沒有確證最終 CANCELED 或機械停止，失聯時結果未知。離線只驗證呼叫邏輯 |
| 穩定與到位 | P 66–81，motion_checks L116–127，I 84–94。Action 成功後 3 s 內，雙臂至少 20 個新樣本跨 ≥0.5 s，全軸峰峰值 ≤0.1°，間隔 >50 ms 重置。該窗各筆右臂最差關節 ≤1°、位置 ≤5 mm、姿態 ≤2° 三者都要過 | JTC 本設定每軸 goal、trajectory 0，Jazzy `tolerances.hpp` L307–311 對正值才啟用對應檢查。Action 成功與本節 PASS 不等價。5.031 mm 超過 5 mm 就會 STOP |
| 續動與 STOP | I 38–46、68–81、97–139。預設一次。continuous 僅在 PASS 後重開、每次重新確認。續動核對同發布端、單調時鐘 0–300 s、雙臂差 ≤0.3°，確認前消耗紀錄，通過才重建。忙碌期間不排隊 | 紀錄不綁實體序號。無兩點次數上限。終端到位 STOP 時 Action 已成功並清掉 handle，不會自動取消、停用 JTC 或斷電。未知狀態不得重發或強制回零 |

**操作上，STOP、Ctrl+C、Action Cancel 都不能代替實體急停。** 有錯臂、失控、脫落、碰撞風險或人員進入時，依實驗室緊急程序使用實體急停，注意去力後的重力與儲能危險，保持人員在掃掠範圍外。事後由合格人員支撐、隔離並驗證能源，再接觸設備。可參照 [OSHA 能源隔離步驟](https://www.osha.gov/etools/lockout-tagout/tutorial/application-energy-control)並遵循實驗室及設備商程序。


<a id="field"></a>
## 8. 第一輪現場操作表

**目前只做 8.1。以下分段逐關進行，不要整章貼進終端。** T1 至 T4 是四個獨立 Bash 終端，重開後先照該終端前一個含 field_env.bash 的區塊載入環境，並再次查核狀態。所有實機啟動、操作、確認、發布與停機一律由現場操作員親自決定和執行。Codex 可以核對唯讀狀態及事後檔案，本次沒有啟動實機、錄取即時封包或發送任何目標。以下實機命令是操作計畫，尚未現場驗證。

**全程共同停止條件**適用每一項實驗。錯臂、碰撞或干涉、失控、異常聲響、強烈抖動、掉臂、過熱、線束繃緊或有人進入，立即依第 7 節緊急程序處理。一般檢查失敗、版本不符、CAN 錯誤增加、Guard 異常、資料流消失、額外指令源、逾時或出現 STOP 時，不發下一筆，保留日誌，依現場規程確認是否仍在持扭。錄製器異常只會停止記錄，沒有停止馬達的功能。沒有模型或軟體能替現場人員確認安全。

### 8.1 第 0 關，實體側別、既有程序與總線，1 個終端

**假設**是重新插拔改變名稱或只換了 USB 路徑。T1 唯讀，操作者或 Codex 可查。現在可執行。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/preflight.sh
```

- 本次[實際唯讀檢查](field/preflight_20261223_233856_389301474.log)於 23:38:56 成功執行，無運行中的控制器，兩側介面正常列出。執行後預期印出記錄檔 `diagnostics/field/preflight_*.log`，顯示 can0、can1 的 ifindex、路徑、完整序號、UP、MTU 16、bitrate 1000000、ERROR-ACTIVE 及錯誤計數。控制器原本未開時 `NO VISIBLE ros2_control_node`、無節點和查不到程序是可預期的結果，不表示實機可動。本機 localhost 探索也看不到所有外部發送來源。確認磁碟容量充足。
- 操作者與機器人同向辨別左右。若需接觸設備，先由合格人員完成支撐、隔離與驗證。兩條 CAN 線各自由手臂追到實際轉接器，對照完整序號和介面，記下「實體右＝序號＝can0、實體左＝序號＝can1」及照片。若無法辨認序號，由合格人員在設備安全隔離下識別，重新列舉後再檢查。[先前異常紀錄](../OPENARM_IK_HANDOFF.md#L89)中光換 USB 孔沒有解決問題。
- **PASS** 要求兩側都已獨立確認、接線未再變動、總線設定符合、無不明程序或錯誤增加。若 DOWN、錯側、無法追線或既有系統狀態不明，**FAIL，停在這裡**。本檢查不會設定 CAN、啟動 controller_manager 或取得新權限。請先交回 preflight 日誌及兩個序號的實體側別。

### 8.2 第 1 關，已授權的 bringup 與運行檢查，2 個終端

**目的**是核對硬體、實際載入版本和 100 Hz。若已有唯一且符合條件的運行實例，保留原 T1，跳過 launch。若沒有實例，**只有操作者完成第 0 關並確認兩臂在已校正近零安全姿態、可安全自動回零、支撐及保護適當、掃掠區淨空、急停可用、沒有其他命令源後**，才可另行決定啟動。任何一臂姿態未知或無法承受第一筆零位置命令，就不要啟動。

T1 只供現場本人。這是可能立即運動的指令。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
ros2 launch ./arm_only_bringup.launch.py hardware:=real update_rate:=100
```

預期顯示 `Controller manager: 100 Hz` 與雙臂警告。現場核准才在 T1 回應畫面上的 `ENABLE ZERO BOTH`，不得管線代填。注意兩臂均會 enable 且依次自動回零。預期只啟用兩個 OpenArmHW、joint_state_broadcaster 及左右 JTC，留意 FIFO、overrun、限幅與 CAN 錯誤。保存 `~/.ros/log/` 下該次 launch 和 ros2_control_node 日誌。不要為排錯反覆啟動。

T2 於系統已穩定後唯讀查詢，操作者或 Codex 可執行。啟動未完成時不要執行後續檢查。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/field_readonly.sh
```

[指令腳本](field_readonly.sh)逐項查 /proc、節點、update_rate、enforce_command_limits、interpolation_method、硬體、控制器、claimed interfaces、joint_states、Action、10 秒 CAN 收包和 3 秒右側保持值。輸出存 `diagnostics/field/check_*/status.log`。若某項逾時即停，先看最後成功項，不要用重啟來消除逾時。

**PASS** 要求三個映射檔 inode 驗證與診斷版本 SHA 全相同，update_rate=100，none，兩套 active OpenArmHW、三個 active 控制器、每側僅七個 position claimed，一個 joint_states 發布者、十四個正確關節，右臂 Action 一個 server，無不明 client。十四個 RX 持續，無 STOP、無錯誤增量或單側靜默。核對限幅設定與歷史 disabled 的風險，若與核准組態不符或現場無法管理該風險，不進入運動。FIFO 警告須保留，若出現週期超時先調查。**FAIL** 留在唯讀排查版本、接線或服務，不發目標。

### 8.3 第 2 關，靜態保持與 TX/RX 基線，3 個終端

**假設**為無新目標時也有抖動、位置偏差、丟幀或不符設定的速度／前饋。T1 保留，T2 不開 IK。T3 由現場人員執行被動錄製，不改保持姿態。全程觀察兩臂。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/record_pair.sh hold
```

預期先印 `Run: diagnostics/field/…_hold`，接著 `ROS streams detected. Wire TX/RX IDs seen.`。ROS 收 30 s，CAN 提早開並多留時間，共約 34 s，等自動結束。沒有提示或腳本異常時停止本項，不靠動作喚醒。觀察靜止聲音、抖動、漂移、溫度，記下何時發生。兩臂保持值應穩定且輸出與保持姿態相符。主動保持時仍可能持續發送指令。

**共用離線檢查 R**。每次錄完在 T3 執行，操作者或 Codex 均可。只貼當次 `Run:` 後面的資料夾，不含前綴，避免誤選舊檔。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
read -r -p '貼上本次 Run 完整資料夾 ' RUN
bash diagnostics/review_pair.sh "$RUN"
ip -details -statistics link show type can
```

[錄製](record_pair.sh)和[複核](review_pair.sh)在該資料夾留下下列檔案。

| 檔案 | 用途 |
|---|---|
| `ros.log`、`wire.log`、`ros/*_real/session.json` | 結束狀態，missing 應空、can_error 應 null |
| `ros/*_real/{controller,joints,can}.csv`、左右 summary CSV 和各關節 PNG | 控制器、關節、回覆間隔與兩側曲線 |
| `wire/info.json`、`wire/raw.csv`、`wire/decoded.csv`、`wire/summary.csv` | 同一次介面辨識、核心時間、原始 bytes、解碼值與間隔。summary 包括靜止段，重複比例不能直接與運動段相比 |
| `decode.log`、`review.log`、`overlay.log`、`wire/J{4,6,1}_overlay.png` | 解碼旗標、動作區段重複率、尖峰、末 0.5 s 相對參考誤差、實際 TX/RX 與 ROS 對時。解碼有旗標時會跳過疊圖或因資料不全中止 |

**PASS** 要求 `Review {}`、兩側七軸各有本機 MIT 和非本機回覆、無漏流／截斷／socket drops、無 ≥300 ms gap、增益碼相符、速度及前饋碼 2047、未見非預期故障或其他傳送源。無運動時比對輸出保持值和靜態偏差，兩側皆須穩定，沒有持續漂移、明顯抖動、異常力矩或過熱。若任何欄位無法識別、兩套記錄對時失敗或資料不全，**FAIL 或 UNKNOWN**，先查版本、loopback、韌體、總線與時序，不進 A。這些是資料品質和實驗判讀條件，不是控制安全認證。

### 8.4 第 3 關，單筆 A 的實機預覽與同期錄製，4 個終端

**目的**是區分 JTC 階梯、MIT 量化、驅動回授與馬達反應。保持現版 100 Hz 點列、CM 100 Hz、none、原增益及全部檢查。T1 保持，先做預覽，後續是否運動由現場人員決定。切勿讓兩個 IK 節點同時接收同一個目標。

**步驟一**。T2 現場人員啟動預覽。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
python3 ik_control_node.py --mode real
```

等 `Ready real preview only`。T4 核對唯一訂閱者，只能有這個 ik_control_node，且現場已排除其他命令源。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
ros2 node list --no-daemon --spin-time 3
ros2 topic info /ik/right/target --verbose --no-daemon --spin-time 3
ros2 action info /right_joint_trajectory_controller/follow_joint_trajectory
```

T4 **現場本人**確認 T2 是 preview only 後，才單獨發布預覽目標。這個 Topic 在 execute 節點上也能觸發操作流程。

```bash
timeout 10 ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.010, -0.1525, 0.266, 0.0, 0.0, 0.0]}'
```

T2 預期 `PREVIEW world -> openarm_right_ee_base_link`、左右實測、IK 和時間，沒有 MOVE 或送出。近零時 J1 約 −7.18°、J4 約 +17.17°、J6 約 +9.99°，時間依起點而變。若外觀不符回授、突變、姿態不合、單一訂閱者無法確認或等待訂閱逾時，停止查明。發送端失去回應也可能已經發布，**不要自動重發**。確認兩臂位置、實際通道與整條掃掠區後，僅在 T2 預覽終端按 Ctrl+C 結束，可能印出 STOP。T4 再查 `ros2 node list --no-daemon --spin-time 3`，原預覽節點須消失。

**步驟二**。只在第 0–2 關及預覽均通過，現場另行核准一次動作後才做。T2 重新開一次性模式，保留提示供本人輸入。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
python3 ik_control_node.py --mode real --execute
```

T2 明示 `Ready real motion` 後，T4 再核對當前唯一目標訂閱者、單一預期 Action client 和 server。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
ros2 node list --no-daemon --spin-time 3
ros2 topic info /ik/right/target --verbose --no-daemon --spin-time 3
ros2 action info /right_joint_trajectory_controller/follow_joint_trajectory
```

T3 在送目標前開始新的原始封包與 ROS 同步記錄。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/record_pair.sh A
```

等待 `ROS streams detected. Wire TX/RX IDs seen.`，再保留至少 5 秒靜止資料。若捕捉尚未就緒、時間不足、回授不穩或他人仍在操作，不送出。T4 現場人員僅發一次。

```bash
timeout 10 ros2 topic pub --once /ik/right/target std_msgs/msg/Float64MultiArray '{data: [0.010, -0.1525, 0.266, 0.0, 0.0, 0.0]}'
```

T2 重新核對這次 PREVIEW、雙臂實際姿態、淨空與急停。決定執行才在 60 s 內手動逐字鍵入當次顯示的 `MOVE` 及隨機碼，不複製舊碼。預期 `Sending right arm target`、`Measured deg`、`Settled FK XYZ` 及 `PASS` 或 `STOP`。觀察真正的右臂、左臂是否保持、J4 起步及途中抖動的相對秒數、J6/J1 是否同步。若 T3 失效，記錄器不會替你取消動作，依共同停止條件處理。

**步驟三**。只做 A，不接 B、不用 continuous、不重啟。動作後保留至少 5 秒，T3 等 150 s 錄製自行結束，再跑 8.3 的 R，這次務必選 `_A`。T2 若單次 IK 已退出且設備仍由現場人員安全保持，可額外唯讀確認。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
python3 inspect_right_hold.py
ip -details -statistics link show type can
```

**判定**需分三層。動作 PASS 必須是真正右臂、左側無異常，且 IK 原有三項門檻全過。資料 PASS 需符合 8.3，並覆蓋起終和完整動態，無資料重疊不足。分析器末半秒相對 JTC 終點的值不取代 IK 當時的整窗判斷。性能比較則列同一運動窗的 J4、J6、J1 速度峰值、每秒事件數、最大與 RMS 跟隨誤差、兩碼跳變、gap、靜態偏差。單次改善只算線索，不宣稱最佳頻率。FAIL 後保留原始資料，不改門檻求過關。

| 觀察 | 下一步 |
|---|---|
| JTC output 本身不規則、初始跳變或時間跳點 | 查軌跡首點、舊保持與新起點、timestamp、實際參數和排程，先維持相同硬體 |
| JTC 正常但 MIT TX 缺失、比預期跨更多碼、速度或力矩碼異常 | 先查錄製回送、實際載入庫、其他發送者、模式與映射。排除錯配後再研究 write |
| TX 正常，原始 RX 已停滯並伴力矩累積與速度尖峰 | 進雙方向、姿態及負載對照，分開摩擦、彈性、機械與馬達迴路 |
| 原始 RX 在進展而 ROS 長時間保持舊值，或多軸同步出現時序異常 | 查 USB、執行緒與 recv 快取。核對時鐘和資料率後才考慮批准稀疏非阻塞時間戳 |
| 關節穩定但 FK 不過或實體位置不符 | 先看 J1/J2 分量抵銷、零位和外部 TCP。無外部量測不作實體精度結論 |

交回當次 preflight、check 目錄、hold 及 A 目錄、T1/T2 文字和操作者觀察，包括開始／停止時刻。現場結束與去力按設備安全程序進行，先安排支撐，正常 deactivate 可能掉臂。不要把關閉 T1 當成一般排障步驟。


<a id="later"></a>
## 9. 後續實驗與改善順序

### 9.1 共同條件與權限

先等第一輪結果。以下只列已存在、可複製的檢查與紀錄指令。**目前這版無指定單關節的受保護 CLI，也沒有切換 50 Hz 點距、splines、增益或補償的 launch 選項。** 因此這些項目的實機改版、切換與致動階段保留，須有後續明確授權、獨立版本、檢查過的回復方案及現場核准後，才依實際版本補上操作命令。不要把 `update_rate:=50`、`interpolation_method:=spline`、直接 Action 或舊程式換檔當替代做法。下面的 `record_pair.sh` 參數都只是**記錄標籤和長度**，絕不會改頻率、改參數或移動。

以下各列都繼承第 7 節與 8.1 的側別、設備、停止及資料品質條件。所有實機動作都只能由現場人員執行。各試驗 T1 沿用已安全核准的實例，T2 先跑 8.2 唯讀腳本，T3 使用下方該列錄製，再做 R，T4 只在動態項目且核准後用於單筆目標。外部儀器由現場人員操作。沒有核准版本時只有 T3 離線部分可做。每次保存 T1/T2 輸出與 `diagnostics/field/<時間>_<標籤>/`，看到 `ROS streams detected. Wire TX/RX IDs seen.` 表示觀測開始，R 預期 `Review {}`、七軸量測及 overlay。靜態 30 s、動態 150 s。若記錄不完整一律不納入比較。

| 項目與終端 | 目的、變因和現場觀察 | 判定與下一步 |
|---|---|---|
| J4 正、反向，4 個，J4plus／J4minus | 同起點負載、相同位移幅值及時間。兩方向分開錄，其他軸保持。檢查反向死區、首次移動前的累積誤差和力矩。J4 下界 0，不從零往負角試 | 其他軸也顯著運動則不算單軸試驗。方向翻轉時偏差及起動力矩也翻轉，支持摩擦／背隙，改做雙向保持。若同向偏差不變先查負載與零位。出現突跳立即中止 |
| J4 不同姿態，3 個，hold_alt | 對已安全到達的不同靜態姿態分開記錄，固定工具與支撐條件。配對正反向靠近的同一姿態。量測持續漂移、聲音和溫升 | 無外力扶持干擾且靜態通過才分析。漂移或異常熱則停。誤差隨方向變而非姿態變先查摩擦，反之做負載模型 |
| 50 對 100 Hz，4 個，A50／A | 只改點列間隔，固定 CM=100、none、增益、起點、時間及目的地，排除不同起始保持命令。記下卡頓相位 | 先要求 100 Hz 確實減少上游重複和跨兩碼。若多次配對下 J4 尖峰與 RMS 也下降且到位無退步才支持效果。若只改善 JTC，轉查編碼後與機構 |
| none 對 splines，4 個，A／Aspline | 固定點列和控制週期，核對 JTC 實際值。先針對該次目標驗所有段的極值、第一步與碰撞。比較起步及途中抖動 | 任何超界或安全裕度不足均不准開動。若峰速、跟隨、末端無一致改善則維持 none。暫不導入新規劃器 |
| 重力與負載，3 個，hold／hold_alt | 秤量實際末端，記重心、基座方向、線束與溫度。多個靜態姿態重算 G，對照正反向平均 effort 與 PD | 只有在方向、尺度及未用於擬合的姿態都可預測時才進補償評估。模型失配先查質量、零位、摩擦和感測器，不加外載試探 |
| MIT 增益，4 個，gain | 僅在原始 TX/RX、型號、限流和機構已核對後設計獨立實驗。每輪一個量，先靜態再小運動。查過衝、速度、噪音、電流及溫升 | 振盪、飽和、升溫或其他軸惡化立即中止。精度與平順性重複改善且不增加安全風險才考慮採用。沒有給定新 Kp/Kd |
| 重力補償，4 個，gravity | 先在靜態資料離線預測有無補償的殘差，核對符號、量程、姿態及載重。再另案核准實作、限幅與失效設計 | 位置誤差與持續偏差在多姿態皆改善且無不穩或過載才算有效。該版本會改變零前饋假設，現解碼器會標記差異，須另案檢核，勿略過旗標 |
| 外部 TCP，3 個加量測儀，tcp | 同步測 world 到 J7 child 或有標定偏移的工具，至少跨多個位置及方向。分開量重複性、絕對誤差和 FK 殘差 | 同座標、同工具、穩態、校正與不確定度完整才算有效。差異若超過量測不確定度且跨次重現，查基座、零位與撓曲。未定外部精度需求前不挪用內部 5 mm 宣告合格 |

配對實驗建議在可安全重現相同起點時，每條件至少三次，交錯順序、保留失敗試次並列中位數和範圍。三次只是探索性設計。安全復位方式未核准時不要為湊次數重啟或回零。不要在機器運動時跑編譯、繪圖或高負載離線程序。

### 9.2 各項完整的現有操作區塊

**T3 離線可先做**。Codex 已完成以下重播。±1° 僅為 A 歷史姿態的數學擾動，轉成 XYZ/RPY 再 DLS 回推時 J1、J6 也會微動，不能標為物理單關節實驗。下列不發布目標。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/offline.sh
cat diagnostics/evidence/extra.txt
cat diagnostics/data/jtc.csv
cat diagnostics/data/gravity.csv
```

**T1、T2 共同操作**。T1 不重新啟動，沿用第 8 節已核准的實例。T2 每項開始前在同一組態再核對。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
bash diagnostics/field_readonly.sh
```

**T3 每項只選一行**。先初始化 T3，再逐項按實驗條件執行。下列指令只有資料收集效果，若無對應實驗條件，不要用標籤冒充不同試驗。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
```

| 試驗 | T3 這一輪只執行該欄一條命令 |
|---|---|
| J4 正向 | `bash diagnostics/record_pair.sh J4plus` |
| J4 反向 | `bash diagnostics/record_pair.sh J4minus` |
| 每個不同姿態與負載保持 | `bash diagnostics/record_pair.sh hold_alt` |
| 靜態基準 | `bash diagnostics/record_pair.sh hold` |
| 核准的 50 Hz 點列 | `bash diagnostics/record_pair.sh A50` |
| 現版 100 Hz none | `bash diagnostics/record_pair.sh A` |
| 核准的 splines | `bash diagnostics/record_pair.sh Aspline` |
| 已核准的單一增益對照 | `bash diagnostics/record_pair.sh gain` |
| 已核准的重力對照 | `bash diagnostics/record_pair.sh gravity` |
| 外部量測 | `bash diagnostics/record_pair.sh tcp` |

**T4 動態試驗**僅在該條件已核准且仍使用完全相同的 A 點介面時，逐步沿用 8.4 的 T2 預覽、關閉預覽、單次模式、T4 核對與發布、T2 人工確認。T3 依表換錄製標籤。J4 單軸無此介面，不用 A 假代。目前沒有核准的新動態條件。

**T3 每次錄完執行 R**。做靜態負載或 TCP 分析時，下列區塊已包含 R，不需重跑。選 `hold` 或 `hold_alt` 中已確認 5–25 s 無運動的紀錄，若發現移動，這個視窗作廢。輸出是 Nm 中位數表、角度跨度及逐樣本 CSV，CSV 已存在時會拒絕覆蓋。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
read -r -p '貼上靜態 Run 資料夾 ' RUN
bash diagnostics/review_pair.sh "$RUN"
ROSLOG=$(find "$RUN/ros" -mindepth 1 -maxdepth 1 -type d -name '*_real' -print -quit)
python3 audit_mit_load.py "$ROSLOG" --start 5 --end 25 --csv "$RUN/static_5_25.csv"
```

**T3 外部 TCP 專用**。先錄 `tcp`，同步記下外部儀器平均區間、時間基準及校正資訊。以下例取 5–25 s，僅在完整靜止並對時時使用。程式從右臂各關節中位數 FK 生成一列，工具點是 J7 child，沒有額外補償。若量的是偏移工具，先用獨立量得的剛體變換換回同一個點。僅有 XYZ 時保留原始資料，不得將未知姿態填成零。

```bash
source /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/field_env.bash
read -r -p '貼上 tcp Run 資料夾 ' RUN
bash diagnostics/review_pair.sh "$RUN"
ROSLOG=$(find "$RUN/ros" -mindepth 1 -maxdepth 1 -type d -name '*_real' -print -quit)
python3 diagnostics/tcp_row.py "$ROSLOG" 5 25 "$RUN/tcp.csv"
cat "$RUN/tcp.csv"
```

操作員將已轉到 world 的外部 XYZ mm 和 RPY degree 寫入末六欄，保留儀器原檔。T3 在同一終端執行下列離線計算，預期輸出 external − FK 向量、長度和旋轉角。實際任務精度另用外部值減使用者目標，兩項都要存。

```bash
python3 diagnostics/external_tcp.py "$RUN/tcp.csv" | tee "$RUN/tcp_result.txt"
```

### 9.3 先做的改善與暫緩事項

1. 先固定雙側實體標示、接線與序號記錄，每次重插核對。後續若核准可把經驗證的序號加入啟動前檢查，仍須防止 CAN 端線纜互換。審查 activate 第一個零命令與實際回授的落差。
2. 保留現有 100 Hz 做一次完整量測。若證據落在回授延遲，優先設計每軸時間與狀態的非阻塞統計，不在 write 加密集輸出。若起步跳變可重現，再設計保持到新軌跡的連續銜接及速度、加速度、碰撞驗證。
3. 當 TX 平順而原始馬達仍跳動時，先做方向與姿態對照，查機械、負載及量測尺度。外部校正可與靜態記錄並行。完成前不升速、不調增益、不放寬 1°／5 mm／2°，不把單一姿態回授直接用作補償。


<a id="files"></a>
## 10. 離線重現、證據與檔案清單

### 10.1 如何重現

最小重現只在分析目錄生成結果，適用本機既有 ROS、Python、C++、FCL、Assimp、Eigen、OpenArm CAN 及工作空間。需要歷史 CSV 和原模型保持不變。沒有新開 Mock、沒有 ros2_control 服務或硬體，直接對已安裝的取樣器做記憶體內測試。原有測試之一用本機 AF_UNIX socketpair 模擬回覆。沒有依靠 Domain ID 當成硬體隔離。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
bash diagnostics/offline.sh
```

預期輸入 SHA 逐一 OK，10 個新增測試與 11 個原有測試各為 OK，最後 `Offline analysis complete`。首輪沙箱曾禁止建立本機 socketpair，見 [unit_base](evidence/unit_base.txt)。具備本機 socketpair 權限後[重跑](evidence/unit_verified.txt)及[整套流程](evidence/reproduce.log)皆通過。涵蓋數值、設定、防誤發、回授過舊、CAN 間隔與穩定窗、整窗容差、人工拒絕、續動紀錄及模擬取消。未實測硬體失聯、真機取消或 E-stop。

獨立核對版本、Xacro 和新資料工具也可離線執行。provenance 會在暫存目錄編譯並比對，不安裝驅動。後兩個測試使用合成封包，輸出不是新的實機數據。

```bash
cd /home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference
source /opt/ros/jazzy/setup.bash
source /home/openarm/openarm_ws/install/setup.bash
export MPLBACKEND=Agg PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python3 diagnostics/check_model.py
python3 diagnostics/provenance.py
python3 diagnostics/check_overlay.py
python3 diagnostics/check_pair.py
```

預期 real/mock 和兩套 YAML 比對為 True，Private .o 和 .so identical True。合成流程在暫存副本測試解碼、時間重疊、兩臂 14 張圖及 3 張 CAN 疊圖。合成的 TX 特意不跟歷史姿態相符，不能將這個測試的比例當作實測。初版測試封包沒有覆蓋最後一個 ROS 時戳，分析器拒絕。改以與正式捕捉相同的前後預留後通過，未放寬檢查。見 [pair_test](evidence/pair_test.txt)、[overlay_test](evidence/overlay_test.txt)、[新增單元測試](evidence/diag_final.txt)。現場腳本已檢查 Bash 語法與[本機 CLI 說明](evidence/cli.txt)，實機側別、即時接收能力與真實時序仍未驗證。

### 10.2 本次新增內容

以下均在 `/home/openarm/OpenArm_IK/OpenArm_Handoff/sim_reference/diagnostics/`。沒有覆蓋既有控制程式、launch、URDF、YAML、原始紀錄或原手冊，未碰 iAPF。不需重建或部署 ROS 套件。沒有操作馬達、切換控制器、設定 CAN、修改增益、速度、加速度、力矩、容差或 Guard。

| 檔案 | 用途 |
|---|---|
| `OPENARM_REAL_DIAGNOSTICS.md`、[清單](manifest.txt) | 本報告及檔案索引。清單不含未來實驗資料 |
| [common.py](common.py)、[mechanics.py](mechanics.py)、[extra_checks.py](extra_checks.py)、[traces.py](traces.py) | 檔案對時，求解、極值、貢獻、重力、事件與圖表 |
| [offline.sh](offline.sh)、[compile.sh](compile.sh)、`src/{sample,mesh,codec}.cpp`、`bin/` | 本機重播、碰撞表面距離及真實函式庫編碼測試。bin 可重建 |
| [provenance.py](provenance.py)、[check_model.py](check_model.py)、[inspect_runtime.py](inspect_runtime.py) | 私有重建、模型展開、運行映射與 USB 只讀檢查 |
| [field_env.bash](field_env.bash)、[preflight.sh](preflight.sh)、[field_readonly.sh](field_readonly.sh)、[record_pair.sh](record_pair.sh) | 現場環境、查詢、獨立觀測，沒有啟動實機或送 Goal 的腳本 |
| [socket_trace.py](socket_trace.py)、[decode_mit.py](decode_mit.py)、[review_pair.sh](review_pair.sh)、[review_run.py](review_run.py)、[wire_overlay.py](wire_overlay.py) | 雙向被動記錄、解析、比對與疊圖。對照主機最近可見的變動回覆與 ROS 位置碼，不能當成驅動延遲的精確測量 |
| [tcp_row.py](tcp_row.py)、[external_tcp.py](external_tcp.py)、[CSV 欄位](data/tcp_template.csv) | 靜態 FK 與同座標的外部姿態比較。已用已知 2 mm 的人工差值驗算 |
| [test_diag.py](test_diag.py)、[check_overlay.py](check_overlay.py)、[check_pair.py](check_pair.py) | 離線單元及資料流程測試 |
| `data/`、`figures/`、`evidence/` | 解析表、十張歷史圖、編譯紀錄、原始碼和日誌快照、套件與校驗證據，保留上游授權資訊 |
| `field/` | 現有一份 23:38 唯讀檢查日誌。未錄製新實機運動。之後每次實驗建立獨立目錄 |

[validate_report.py](validate_report.py) 僅檢查文件連結、腳本及指令區塊語法、輸入雜湊，不執行文件內的實機指令。

**結論的適用範圍**為一筆有完整動態曲線的 A、一筆不同 Y 的靜態 B′、一筆終端 A 及本地版本的離線測試。最先取得實體側別、雙向 MIT 時序與姿態／方向對照，才能把「已觀察到的停滯與追上」推進到有鑑別力的原因判定。

