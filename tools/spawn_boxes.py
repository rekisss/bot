#!/usr/bin/env python3
"""隨機放紅色方塊到 Gazebo（12/26）

用法（WSL，start_all 開著的時候）：
  python3 spawn_boxes.py          # 清掉舊的，隨機放 3 個
  python3 spawn_boxes.py 5        # 放 5 個
  python3 spawn_boxes.py 0        # 只清掉
  python3 spawn_boxes.py +2       # 不清掉舊的，再多放 2 個（會避開已經在桌上的）

範圍：夾爪朝下碰得到、環境相機也看得到的地方（下面 R_RANGE、ANG 可以改）
  🧠 為什麼離底座不能太近：夾爪朝下夾 4 cm 方塊時，手腕（joint5）大約在 z = 0.25，
     肩膀（joint2）在 z = 0.167。手肘最多只能彎 120°（URDF 極限），三角形 0.24、0.242
     夾角至少 60° → 肩膀到手腕至少 0.241 m → 方塊離底座至少約 0.23 m
方塊之間至少隔 GAP，才不會疊在一起、夾的時候也不會撞到隔壁
"""
import math
import random
import subprocess
import sys

WORLD = 'r005_world'
SIZE = 0.04                     # 方塊邊長 4 cm（夾爪開口 6 cm）
R_RANGE = (0.24, 0.38)          # 離底座中心的距離（太近手肘彎不過來，太遠手伸太直）
ANG = 40                        # 左右各幾度（以 x 軸正前方為 0°）
GAP = 0.08                      # 方塊中心至少隔 8 cm
MAX_BOXES = 10


def sdf(name):
    s = SIZE
    return f'''<sdf version="1.9"><model name="{name}"><link name="l">
<inertial><mass>0.05</mass><inertia><ixx>1.3e-5</ixx><iyy>1.3e-5</iyy><izz>1.3e-5</izz></inertia></inertial>
<collision name="c"><geometry><box><size>{s} {s} {s}</size></box></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><box><size>{s} {s} {s}</size></box></geometry>
<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
</link></model></sdf>'''


def remove(name):
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/remove',
                    '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '1000', '--req', f'name: "{name}" type: MODEL'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def existing_boxes():
    """Gazebo 裡現在有哪些 box_N，和它們的位置"""
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    names = [l.strip()[2:] for l in out.splitlines() if l.strip().startswith('- box_')]
    found = {}
    for name in names:
        info = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True).stdout
        nums = [l for l in info.splitlines() if l.strip().startswith('[')]
        try:
            x, y = [float(v) for v in nums[0].strip(' []').split()][:2]
            found[name] = (x, y)
        except (IndexError, ValueError):
            found[name] = None
    return found


def pick_spots(n, taken=()):
    spots = [(x, y, 0.0) for x, y in taken]
    n += len(spots)
    for _ in range(5000):
        if len(spots) == n:
            break
        r, a = random.uniform(*R_RANGE), math.radians(random.uniform(-ANG, ANG))
        x, y = r * math.cos(a), r * math.sin(a)
        if all(math.hypot(x - a, y - b) >= GAP for a, b, _ in spots):
            spots.append((x, y, random.uniform(-math.pi, math.pi)))
    return spots[len(taken):]


def main():
    arg = sys.argv[1] if len(sys.argv) > 1 else '3'
    add = arg.startswith('+')
    n = max(0, min(int(arg.lstrip('+')), MAX_BOXES))
    have = existing_boxes()
    if add:
        taken = [p for p in have.values() if p]
    else:                                          # 先把上一次放的清掉（只刪真的存在的）
        for name in have:
            remove(name)
        remove_if_exists('red_box')
        have, taken = {}, []
    free = [f'box_{i}' for i in range(MAX_BOXES) if f'box_{i}' not in have]
    spots = pick_spots(min(n, len(free)), taken)
    if len(spots) < n:
        print(f'範圍太小或已經太多，只放得下 {len(spots)} 個')
    for name, (x, y, yaw) in zip(free, spots):
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD, '-name', name,
                        '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', f'{SIZE / 2 + 0.002:.3f}',
                        '-Y', f'{yaw:.3f}', '-string', sdf(name)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f'{name}: x={x:.3f}  y={y:.3f}  轉 {math.degrees(yaw):.0f}°')


def remove_if_exists(name):
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    if f'- {name}' in out:
        remove(name)


if __name__ == '__main__':
    main()
