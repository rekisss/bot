# 測試用：讓這個視窗改用 Fast DDS（2026-12-20 為了鏡頭影像測試）
# 電腦上的位置：~/fastdds.sh
# 用法：每個要跟鏡頭溝通的視窗都先跑  source ~/fastdds.sh
# 12/21 確認：鏡頭不需要這份，平常的 CycloneDDS 就收得到（見 docs/steps/16-esp32-camera.md 第 6-0 節）
# 留著當紀錄
# 平常（示教器、MoveIt）不要 source 這份，維持 .bashrc 的 CycloneDDS

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
export ROS_SUPER_CLIENT=TRUE
source ~/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/fastdds_lo.xml
