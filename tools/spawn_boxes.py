#!/usr/bin/env python3
"""隨機放紅色方塊到 Gazebo（12/26）

用法（WSL，start_all 開著的時候）：
  python3 spawn_boxes.py          # 清掉舊的，隨機放 3 個
  python3 spawn_boxes.py 5        # 放 5 個
  python3 spawn_boxes.py 0        # 只清掉
  python3 spawn_boxes.py tray     # 放藍色盒子；已經有的話 = 把盒子（連裡面的方塊）搬到別的地方
  python3 spawn_boxes.py tray 0   # 收掉盒子
  python3 spawn_boxes.py +2       # 不清掉舊的，再多放 2 個（會避開已經在桌上的）

範圍：夾爪朝下碰得到、環境相機也看得到的地方（下面 R_RANGE、ANG 可以改）
  🧠 為什麼離底座不能太近：夾爪朝下夾 4 cm 方塊時，手腕（joint5）大約在 z = 0.25，
     肩膀（joint2）在 z = 0.167。手肘最多只能彎 120°（URDF 極限），三角形 0.24、0.242
     夾角至少 60° → 肩膀到手腕至少 0.241 m → 方塊離底座至少約 0.23 m（實測要 0.25 以上才降得到桌面）
方塊之間至少隔 GAP，才不會疊在一起、夾的時候也不會撞到隔壁
"""
import math
import random
import subprocess
import sys

WORLD = 'r005_world'
SIZE = 0.04                     # 方塊邊長 4 cm（夾爪開口 6 cm）
R_RANGE = (0.27, 0.38)          # 離底座中心的距離（太近手肘彎不過來，太遠手伸太直）。12/26：0.25 以內實測放不到桌面
ANG = 40                        # 左右各幾度（以 x 軸正前方為 0°）
GAP = 0.08                      # 方塊中心至少隔 8 cm
MAX_BOXES = 10
TRAY = 0.16                     # 盒子邊長 16 cm、高 2 cm、壁厚 3 mm：放得下 2 × 2 個方塊
TRAY_R = (0.32, 0.35)           # 盒子中心離底座多遠
TRAY_ANG = 75                   # 盒子可以放得比方塊更旁邊
TRAY_GAP = TRAY / 2 * math.sqrt(2) + 0.05       # 盒子中心離方塊至少多遠（留夾爪的空間）


def sdf(name):
    s = SIZE
    return f'''<sdf version="1.9"><model name="{name}"><link name="l">
<inertial><mass>0.05</mass><inertia><ixx>1.3e-5</ixx><iyy>1.3e-5</iyy><izz>1.3e-5</izz></inertia></inertial>
<collision name="c"><geometry><box><size>{s} {s} {s}</size></box></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><box><size>{s} {s} {s}</size></box></geometry>
<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
</link></model></sdf>'''


def tray_sdf():
    a, h, w = TRAY, 0.02, 0.003
    parts = [(0, 0, 0.002, a, a, 0.004)]                                    # 底板
    for i in (-1, 1):                                                       # 四面牆
        parts += [(i * (a - w) / 2, 0, h / 2, w, a, h), (0, i * (a - w) / 2, h / 2, a, w, h)]
    body = ''.join(
        f'<{kind} name="{kind[0]}{k}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        + ('<material><ambient>0.05 0.2 0.9 1</ambient><diffuse>0.05 0.2 0.9 1</diffuse></material>' if kind == 'visual' else '')
        + f'</{kind}>'
        for k, (x, y, z, sx, sy, sz) in enumerate(parts) for kind in ('collision', 'visual'))
    return ('<sdf version="1.9"><model name="tray"><link name="l"><inertial><pose>0 0 0.005 0 0 0</pose><mass>0.5</mass>'
            '<inertia><ixx>0.0011</ixx><iyy>0.0011</iyy><izz>0.0021</izz></inertia></inertial>' + body + '</link></model></sdf>')


def remove(name):
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/remove',
                    '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '1000', '--req', f'name: "{name}" type: MODEL'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def pose_of(name):
    """Gazebo 裡一個模型現在的 (x, y, z, 轉幾度 rad)，讀不到就 None"""
    for _ in range(3):                              # Gazebo 忙的時候偶爾不回答 → 再問一次
        info = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True).stdout
        nums = [l for l in info.splitlines() if l.strip().startswith('[')]
        try:
            x, y, z = [float(v) for v in nums[0].strip(' []').split()][:3]
            return x, y, z, float(nums[1].strip(' []').split()[2])
        except (IndexError, ValueError):
            continue
    return None


def models():
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    return [l.strip()[2:] for l in out.splitlines() if l.strip().startswith('- ')]


def existing_boxes():
    """Gazebo 裡現在有哪些方塊（box_N = 這支放的，red_N = 控制台「放紅方塊」放的），和它們的位置"""
    found = {}
    for name in models():
        if name.startswith(('box_', 'red_')):
            p = pose_of(name)
            found[name] = p[:2] if p else None
    return found


def set_pose(name, x, y, z, yaw):
    req = (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
           f'orientation: {{z: {math.sin(yaw / 2):.5f}, w: {math.cos(yaw / 2):.5f}}}')
    out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req],
                         capture_output=True, text=True).stdout
    return 'true' in out


def in_tray(p, tray, margin=0.0):
    dx, dy, c, s = p[0] - tray[0], p[1] - tray[1], math.cos(tray[3]), math.sin(tray[3])
    return max(abs(c * dx + s * dy), abs(-s * dx + c * dy)) < TRAY / 2 + margin


def tray_spot(boxes, old=None):
    """隨機找一個盒子放得下的地方：不壓到方塊，搬家的話要離原本至少 12 cm"""
    for _ in range(5000):
        r, a = random.uniform(*TRAY_R), math.radians(random.uniform(-TRAY_ANG, TRAY_ANG))
        x, y = r * math.cos(a), r * math.sin(a)
        if all(math.hypot(x - b[0], y - b[1]) > TRAY_GAP for b in boxes) and \
                (old is None or math.hypot(x - old[0], y - old[1]) > 0.12):
            return x, y, random.uniform(-math.pi / 4, math.pi / 4)
    return None


def tray(arg=None):
    old = pose_of('tray') if 'tray' in models() else None
    if arg == '0':
        if old:
            remove('tray')
        print('盒子收掉了' if old else '本來就沒有盒子')
        return
    boxes = {n: pose_of(n) for n in existing_boxes()}
    boxes = {n: p for n, p in boxes.items() if p}
    inside = {n: p for n, p in boxes.items() if old and p[2] < 0.04 and in_tray(p, old)}   # 太高 = 夾在手上的，不算
    spot = tray_spot([p for n, p in boxes.items() if n not in inside], old)
    if spot is None:
        print('找不到放得下盒子的空位：方塊太多了，先清掉幾個')
        return
    x, y, yaw = spot
    if old is None and 'tray' in models():
        print('讀不到盒子的位置（Gazebo 太忙），再按一次')
        return
    if old is None:
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD, '-name', 'tray', '-x', f'{x:.3f}',
                        '-y', f'{y:.3f}', '-z', '0.002', '-Y', f'{yaw:.3f}', '-string', tray_sdf()],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f'放好藍色盒子：x={x:.3f}  y={y:.3f}')
        return
    turn = yaw - old[3]
    ok = set_pose('tray', x, y, 0.002, yaw)
    for name, p in inside.items():                              # 裡面的方塊跟著盒子一起搬
        dx, dy = p[0] - old[0], p[1] - old[1]
        set_pose(name, x + dx * math.cos(turn) - dy * math.sin(turn),
                 y + dx * math.sin(turn) + dy * math.cos(turn), SIZE / 2 + 0.007, p[3] + turn)
    print(f'盒子搬到 x={x:.3f}  y={y:.3f}（裡面 {len(inside)} 個方塊）' if ok else '搬不動：Gazebo 沒有回應 set_pose')


def pick_spots(n, taken=(), tray_at=None):
    spots = [(x, y, 0.0) for x, y in taken]
    n += len(spots)
    for _ in range(5000):
        if len(spots) == n:
            break
        r, a = random.uniform(*R_RANGE), math.radians(random.uniform(-ANG, ANG))
        x, y = r * math.cos(a), r * math.sin(a)
        if tray_at and math.hypot(x - tray_at[0], y - tray_at[1]) < TRAY_GAP:
            continue
        if all(math.hypot(x - a, y - b) >= GAP for a, b, _ in spots):
            spots.append((x, y, random.uniform(-math.pi, math.pi)))
    return spots[len(taken):]


def main():
    arg = sys.argv[1] if len(sys.argv) > 1 else '3'
    if arg == 'tray':
        return tray(*sys.argv[2:3])
    add = arg.startswith('+')
    n = max(0, min(int(arg.lstrip('+')), MAX_BOXES))
    have = existing_boxes()
    if add:
        taken = [p for p in have.values() if p]
    else:                                          # 先把上一次放的清掉（只刪真的存在的）
        for name in have:
            remove(name)
        if have:
            print(f'清掉 {len(have)} 個舊方塊')
        have, taken = {}, []
    free = [f'box_{i}' for i in range(MAX_BOXES) if f'box_{i}' not in have]
    spots = pick_spots(min(n, len(free)), taken, pose_of('tray') if 'tray' in models() else None)
    if len(spots) < n:
        print(f'範圍太小或已經太多，只放得下 {len(spots)} 個')
    for name, (x, y, yaw) in zip(free, spots):
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD, '-name', name,
                        '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', f'{SIZE / 2 + 0.002:.3f}',
                        '-Y', f'{yaw:.3f}', '-string', sdf(name)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f'{name}: x={x:.3f}  y={y:.3f}  轉 {math.degrees(yaw):.0f}°')


if __name__ == '__main__':
    main()
