#!/usr/bin/env bash
# 把 ~/ros2_ws 裡自己寫的程式複製進 ~/bot/ws，再推上 GitHub。
# 用法：~/bot/tools/sync.sh "今天做了什麼"
# 說明：docs/guide.md 第 4 節
set -e

BOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$HOME/ros2_ws/src"
MSG="${1:-同步程式}"
OUT="$BOT/ws"

cd "$BOT"
echo "① 拿 GitHub 上最新的文件（Claude 在雲端改的）"
git pull --rebase --autostash

echo "② 複製自己的程式到 ws/"
mkdir -p "$OUT"

# 整個套件都是自己的：整包複製（不含 build 產物）
for pkg in r005_arm r005_moveit_config r005_apps; do
  if [ -d "$SRC/$pkg" ]; then
    rsync -a --delete \
      --exclude build --exclude install --exclude log --exclude __pycache__ \
      "$SRC/$pkg/" "$OUT/$pkg/"
    echo "   ✔ $pkg"
  fi
done

# 教材套件裡自己寫或改過的檔：只挑那幾個
ARM="$SRC/Week-9-10-Simple-arm"
mkdir -p "$OUT/mogi_arm_mine"
for f in \
  bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/test_inverse_kinematics.py \
  bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/moveit_py_demo.py \
  bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/pick_place.py \
  bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/grip_force.py \
  bme_ros2_simple_arm_py/setup.py \
  bme_ros2_simple_arm_moveit_config/launch/start_all.launch.py \
  bme_ros2_simple_arm_moveit_config/launch/moveit_py_demo.launch.py \
  bme_ros2_simple_arm_moveit_config/launch/pick_place.launch.py ; do
  if [ -f "$ARM/$f" ]; then
    mkdir -p "$OUT/mogi_arm_mine/$(dirname "$f")"
    cp "$ARM/$f" "$OUT/mogi_arm_mine/$f"
    echo "   ✔ $f"
  fi
done

# .bashrc 裡的綽號
grep -E '^(alias|export GZ|export LIBGL|export GALLIUM)' "$HOME/.bashrc" > "$OUT/bashrc_aliases.txt" 2>/dev/null || true

echo "③ commit + push"
git add -A
if git diff --cached --quiet; then
  echo "   沒有新變更"
else
  git commit -q -m "$MSG"
  git push -q
  echo "   ✔ 已推上 GitHub：https://github.com/rekisss/bot"
fi
