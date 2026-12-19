# ws/：電腦上程式的備份

> 🧭 [總操作手冊](../docs/guide.md) · [詳細步驟](../docs/steps/) · [指令網站](https://rekisss.github.io/bot/)

這個資料夾是 `~/ros2_ws/src` 裡**自己寫的程式**的複本，由 [`tools/sync.sh`](../tools/sync.sh) 自動複製，不要直接在這裡改（下次同步會被蓋掉）。要改請改電腦上的 `~/ros2_ws/src`，再跑 sync。

| 資料夾 | 對應電腦上的 | 哪一步做的 |
| --- | --- | --- |
| `r005_arm/` | `~/ros2_ws/src/r005_arm` | [09](../docs/steps/09-r005-arm.md)、[10](../docs/steps/10-r005-moveit.md)、[11](../docs/steps/11-octomap.md) |
| `r005_moveit_config/` | `~/ros2_ws/src/r005_moveit_config` | [10](../docs/steps/10-r005-moveit.md)、[11](../docs/steps/11-octomap.md) |
| `r005_apps/` | `~/ros2_ws/src/r005_apps` | [10](../docs/steps/10-r005-moveit.md)、[12](../docs/steps/12-object-detection.md) |
| `mogi_arm_mine/` | 教材手臂裡自己寫或改過的檔 | [06](../docs/steps/06-inverse-kinematics.md)、[07](../docs/steps/07-moveit.md)、[08](../docs/steps/08-pick-and-place.md)、[13](../docs/steps/13-grip-force.md) |
| `pendant/` | WSL `~/pendant/`（bridge）＋ Arduino 草稿碼（ESP32 韌體），**手動複製，不經 sync** | [15](../docs/steps/15-teach-pendant.md) |
| `r005_apps/r005_apps/esp32_cam.py` | `~/ros2_ws/src/r005_apps/r005_apps/esp32_cam.py` | [16](../docs/steps/16-esp32-camera.md) |
| `camera/` | 鏡頭韌體 Arduino 草稿碼（`文件\Arduino\esp32s3_cam_stream`）＋ WSL `~/fastdds.sh`、`~/fastdds_lo.xml`、`~/cyclonedds.xml`，**手動複製，不經 sync** | [16](../docs/steps/16-esp32-camera.md) |
| `bashrc_aliases.txt` | `~/.bashrc` 的綽號和環境變數 | — |

`r005_apps/r005_apps/esp32_cam.py` 和 `camera/` 是 2026-12-20 從對話手動放上來的（`setup.py` 的 `console_scripts` 已在電腦上加了 `esp32_cam`，下次 sync 會補齊）。`camera/CameraWebServer/` 只放改過的 `.ino`，其他檔用 Arduino 範例附的；Wi-Fi 密碼已改成佔位字，不要 commit 真的。

`r005_apps/r005_apps/r005_goto.py` 是 2026-12-08 從對話手動放上來的（夾爪朝下版本；`setup.py`、launch 檔等下次跑 sync 補齊）。

`r005_arm/` 是 2026-12-05 從電腦手動複製上來的（含 Gazebo 雙臂、ros2_control、dance 腳本）。之後改用 sync 同步，第一次設定見[操作手冊第 4 節](../docs/guide.md)。
