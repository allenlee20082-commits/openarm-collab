# OpenArm 2.0 協作交接

這份壓縮檔包含目前 OpenArm 右臂實機與 ROS 2 Mock 的控制、單軸測試、錄製、分析、模型、設定和手冊，也包含分開的 Isaac Sim 裸法蘭 QP 原型。實機端的 12/31 單軸時效修正版已做離線檢查，尚待現場實機重測。

| 路徑 | 用途 |
|---|---|
| `OpenArm_Handoff/sim_reference` | 共用 ROS 2 控制程式、URDF 和測試 |
| `OpenArm_Handoff/sim_reference/openarm_point.sh` | 現場實機點位操作 |
| `OpenArm_Handoff/sim_reference/openarm_joint_test.sh` | 現場 J1、J4、J6 單軸診斷 |
| `OpenArm_Handoff/sim_reference/test_mock_ab.sh` | 另一台電腦的 ROS 2 Mock A/B |
| `OpenArm_Bare_QP_Self` | Isaac Sim 5.0 裸法蘭範例，請參考該資料夾的 README |
| `openarm-deps.repos` | 實驗室所用的官方依賴 commit |

## 用 GitHub 協作

1. 由專案負責人在 GitHub 建立一個空白的私有儲存庫。解壓後，在本 README 所在目錄執行：

   ```bash
   git init -b main
   git add .
   git commit -m "Import OpenArm real and simulation baseline"
   git remote add origin https://github.com/YOUR_ACCOUNT/YOUR_REPO.git
   git push -u origin main
   ```

   把 `YOUR_ACCOUNT/YOUR_REPO` 換成你的儲存庫。GitHub 的登入請在自己的電腦完成。

2. 到 GitHub 的 **Settings → Collaborators → Add people** 邀請隊友。
3. 隊友 clone 後用 `git switch -c sim/joint-jitter` 建立模擬分支，將成果以 Pull Request 提交。實機端繼續使用手上的固定 commit，完成檢查後再手動選擇更新。現場試驗請記錄所用 commit。
4. 需要比較實機數據時，另外分享該次所需的資料，以錄製編號、負載、起點、控制頻率與 commit 對照。

[GitHub 匯入指引](https://docs.github.com/en/migrations/importing-source-code/using-the-command-line-to-import-source-code/adding-locally-hosted-code-to-github) · [邀請協作者](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/repository-access-and-collaboration/inviting-collaborators-to-a-personal-repository)

## 模擬端第一步

隊友在獨立電腦或虛擬機上執行。ROS Mock 使用 Ubuntu 24.04、ROS 2 Jazzy、ROS 2 Control / Controllers、robot_state_publisher、Fast DDS、Python NumPy 與 PyYAML。既有專案腳本預期 `~/openarm_ws/install/setup.bash`。工作空間初次配置時，可從本資料夾使用版本鎖和 vcs：

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p "$HOME/openarm_ws/src"
vcs import "$HOME/openarm_ws/src" < openarm-deps.repos
(
    cd "$HOME/openarm_ws" || exit 1
    colcon build --symlink-install --packages-select openarm_description --cmake-args -DBUILD_TESTING=OFF
)
cd OpenArm_Handoff/sim_reference
RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash test_mock_ab.sh
```

既有工作空間請先核對版本，避免覆蓋自己的分支。A/B 腳本使用 Mock Hardware 和 Domain 77，預期有兩次 `PASS`。真實 CAN、MIT 馬達與抖動幅度請使用實機錄製比較。Isaac Sim 原型是另一個入口，應以其 README 的方式執行。

`diagnostics/field_env.bash` 是實驗室固定路徑及實機 Domain 78 的入口。需要模型掃掠檢查時，請在 `sim_reference` 內用 `bash diagnostics/compile.sh` 重建隨附 C++ 工具，或只編譯 mesh 工具：

```bash
mkdir -p diagnostics/bin
g++ -std=c++17 -O1 diagnostics/src/mesh.cpp -I/usr/include/eigen3     -lassimp -lfcl -lccd -loctomap -loctomath -o diagnostics/bin/mesh
```

## 資料範圍

本包收錄兩個專案所有現用原始碼、測試、設定、模型、手冊與可攜的參考資料。實機原始錄製、舊備份、執行快取與編譯輸出留在實驗室電腦。部分歷史手冊仍指向那些錄製。交接包中的實驗室 USB 序號已替換為代稱；實機操作仍使用你現場已驗證的對應。原專案的歷史校驗表保留供查閱，本包使用根目錄的 `PACKAGE_SHA256SUMS` 驗證內容。
