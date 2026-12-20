# 測試用：讓這個視窗改用 Fast DDS（2026-12-20 為了鏡頭影像測試）
# 電腦上的位置：~/fastdds.sh
# 用法：每個要跟鏡頭溝通的視窗都先跑  source ~/fastdds.sh
# 注意：還沒確認是不是這份讓影像通的，見 docs/steps/16-esp32-camera.md 第 6 節
# 平常（示教器、MoveIt）不要 source 這份，維持 .bashrc 的 CycloneDDS

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
export ROS_SUPER_CLIENT=TRUE
source ~/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/fastdds_lo.xml
