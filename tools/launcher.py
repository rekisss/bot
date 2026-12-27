#!/usr/bin/env python3
"""r005 控制台：點按鈕就開 Gazebo / RViz / 鏡頭 / 辨識 …

全部在同一個終端機（tmux）裡跑，看 run_in_terminal() 的說明。

第一次（在 Ubuntu 終端機）：
    sudo apt install -y python3-tk fonts-noto-cjk tmux
    python3 ~/bot/tools/launcher.py --install     # 在 Windows 桌面建「r005 控制台」捷徑
之後：雙擊桌面捷徑，或 python3 ~/bot/tools/launcher.py

說明：docs/guide.md 第 3 節
"""
import base64
import os
import shlex
import shutil
import subprocess
import sys
import time

HERE = os.path.abspath(__file__)
DISTRO = os.environ.get('WSL_DISTRO_NAME', 'Ubuntu-24.04')
WS = 'conda deactivate 2>/dev/null; cd ~/ros2_ws && source install/setup.bash && '

BOX_SDF = ('<sdf version="1.9"><model name="{n}"><link name="l">'     # 12/26：拿掉 static，才夾得起來
           '<inertial><mass>0.05</mass><inertia><ixx>1.3e-5</ixx><iyy>1.3e-5</iyy><izz>1.3e-5</izz></inertia></inertial>'
           '<collision name="c"><geometry><box><size>{a} {b} {c}</size></box></geometry></collision>'
           '<visual name="v"><geometry><box><size>{a} {b} {c}</size></box></geometry>'
           '<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>'
           '</link></model></sdf>')


def find_cam_ip():
    """從 ARP 表找 ESP32 鏡頭（MAC e0:72:a1:...）"""
    try:
        out = subprocess.run(['ip', 'neigh'], capture_output=True, text=True).stdout
    except FileNotFoundError:
        return None
    for line in out.splitlines():
        if 'e0:72:a1' in line.lower():
            return line.split()[0]
    return None


# ---------------------------------------------------------------------------
# 每個按鈕真正要跑的指令（在新分頁裡用 bash -i 跑，會讀 ~/.bashrc：Fast DDS、rb ...）
# ---------------------------------------------------------------------------
def command_for(key, args):
    if key == 'start_all':
        return WS + 'ros2 launch r005_moveit_config start_all.launch.py'
    if key == 'cam':
        ip = args[0] if args else find_cam_ip()
        if not ip:
            return ('echo "找不到鏡頭的 IP：鏡頭有插電嗎？" && '
                    'echo "→ 用 Arduino 序列埠（COM8、115200）看 IP，填到控制台的 IP 欄再按一次"')
        return WS + f'echo "鏡頭 IP：{ip}" && ros2 run r005_apps esp32_cam --ros-args -p url:=http://{ip}:81/stream'
    if key == 'view_sim':
        return WS + 'ros2 run rqt_image_view rqt_image_view /camera/image'
    if key == 'view_cam':
        # rqt_image_view 的下拉選單常常不列 .../compressed → 用自己寫的小視窗
        return WS + 'python3 ~/bot/tools/view_compressed.py /camera/image/compressed'
    if key == 'hz':
        topic = args[0] if args else '/camera/image'
        return WS + f'ros2 topic hz {topic}'
    if key == 'box':
        x, y, a, b, c = (args + ['0.30', '0.0', '0.04', '0.04', '0.04'][len(args):])[:5]
        name = f'red_{int(time.time()) % 100000}'
        sdf = BOX_SDF.format(n=name, a=a, b=b, c=c)
        z = float(c) / 2                          # 放在地上：中心高度 = 高的一半
        return WS + (f"ros2 run ros_gz_sim create -name {name} -x {x} -y {y} -z {z} -string '{sdf}' "
                     f"&& echo '✔ 放好紅方塊 {name}：位置 ({x}, {y})、大小 {a} × {b} × {c} m'")
    if key == 'boxes':                            # 12/26：隨機放（3 = 清掉舊的放 3 個、+2 = 再多放 2 個、0 = 全清）
        return WS + f'python3 ~/bot/tools/spawn_boxes.py {args[0] if args else 3}'
    if key == 'tray':                             # 12/26：放藍色盒子；已經有的話 = 搬到別的地方
        return WS + 'python3 ~/bot/tools/spawn_boxes.py tray ' + ' '.join(args)
    if key == 'pick':                             # 12/26：自動夾放（說明在 tools/pick_place.py 最上面）
        to = f' --to={args[0]}' if args else ''   # [p]：不然 pkill 會連自己這行一起砍掉
        return WS + f'pkill -INT -f "[p]hone_teleop.py"; sleep 1; /usr/bin/python3 ~/bot/tools/pick_place.py{to}'
    if key in ('grip_open', 'grip_close'):        # 12/26：臨時夾爪。0 = 合起來、0.03 = 打開（每根手指離中線幾公尺）
        q = '0.03' if key == 'grip_open' else '0.0'
        goal = ('{trajectory: {joint_names: [finger_left_joint, finger_right_joint], '
                f'points: [{{positions: [{q}, {q}], time_from_start: {{sec: 1}}}}]}}}}')
        return WS + ('ros2 action send_goal /gripper_controller/follow_joint_trajectory '
                     f'control_msgs/action/FollowJointTrajectory "{goal}" | grep -E "accepted|rejected|error|status"')
    if key == 'view_wrist':
        return WS + 'ros2 run rqt_image_view rqt_image_view /wrist_camera/image'
    if key == 'phone':                            # 12/26：手機當手腕鏡頭（說明在 tools/phone_teleop.py 最上面）
        return WS + ('pkill -INT -f "[p]ick_place.py"; (/usr/bin/python3 -c "import hebi" 2>/dev/null || { echo "第一次用，安裝 hebi-py..."; '
                     '/usr/bin/python3 -m pip install --user --break-system-packages --no-deps hebi-py; }) && '
                     '/usr/bin/python3 ~/bot/tools/phone_teleop.py')
    if key == 'view_det':
        return WS + 'python3 ~/bot/tools/view_compressed.py /locate_object/image/compressed'
    if key == 'locate':
        return WS + 'ros2 run r005_apps locate_object --ros-args -p use_sim_time:=true'
    if key == 'goto':
        return WS + 'ros2 launch r005_apps goto_target.launch.py 2>&1 | grep -i -E "contact|①|②|③|④"'
    if key == 'build':
        return 'conda deactivate 2>/dev/null; cd ~/ros2_ws && colcon build --symlink-install && echo "✔ build 完成"'
    if key == 'sync':
        msg = ' '.join(args) or '同步程式'
        return f'~/bot/tools/sync.sh "{msg}"'
    if key == 'shell':
        return WS + 'echo "ROS 已 source，RMW = $RMW_IMPLEMENTATION"'
    return f'echo "不認得的按鈕：{key}"'


TITLES = {      # 也是 tmux 分頁名稱：不要有空白
    'clean': '清理', 'start_all': 'Gazebo+MoveIt', 'cam': 'ESP32鏡頭', 'view_sim': '模擬相機畫面',
    'view_cam': 'ESP32畫面', 'hz': 'hz', 'box': '放紅方塊', 'locate': '辨識', 'goto': '走過去',
    'boxes': '隨機方塊', 'grip_open': '夾爪', 'grip_close': '夾爪',
    'view_wrist': '手腕鏡頭', 'phone': '手機遙控', 'tray': '盒子', 'pick': '自動夾放', 'view_det': '辨識畫面',
    'build': 'build', 'sync': '收工同步', 'shell': '終端機',
}


def run_mode(key, args):
    """新分頁裡實際執行；跑完不關，方便看輸出"""
    cmd = command_for(key, args)
    print(f'▶ {TITLES.get(key, key)}\n$ {cmd}\n', flush=True)
    subprocess.call(['bash', '-ic', cmd])
    os.execvp('bash', ['bash', '-i'])          # 留一個可以打字的 shell


# ---------------------------------------------------------------------------
# 開新分頁
# ---------------------------------------------------------------------------
def open_tab(key, *args):
    """舊做法：每按一次開一個新分頁（沒有 tmux 時用）"""
    inner = ['wsl.exe', '-d', DISTRO, '--', 'python3', HERE, '--run', key, *args]
    title = TITLES.get(key, key)
    if shutil.which('wt.exe'):
        subprocess.Popen(['wt.exe', '-w', '0', 'new-tab', '--title', title, *inner])
    else:                                          # 沒有 Windows Terminal：開一般主控台視窗
        subprocess.Popen(['cmd.exe', '/c', 'start', title, *inner])


# ---------------------------------------------------------------------------
# 新做法（12/21）：全部在「同一個終端機」裡 —— 用 tmux
#   會一直跑的（Gazebo、鏡頭、辨識…）→ 各自一個 tmux 小分頁，再按一次 = 先停掉舊的再重開
#   跑一下就結束的（放方塊、走過去、build、同步…）→ 都打進「工作」那一頁
#   tmux 下面那排是分頁名稱：滑鼠點就能切換；Ctrl+B 再按 N = 下一頁
# ---------------------------------------------------------------------------
SESSION = 'r005'
LONG = {'start_all', 'cam', 'view_sim', 'view_cam', 'view_wrist', 'view_det', 'locate', 'hz'}      # phone、pick 會互相關掉對方，停了再按就重跑


def tmux(*a, **kw):
    return subprocess.run(['tmux', *a], capture_output=True, text=True, **kw)


def ensure_session():
    if tmux('has-session', '-t', SESSION).returncode != 0:
        tmux('new-session', '-d', '-s', SESSION, '-n', '工作', '-x', '220', '-y', '50')
        tmux('set', '-t', SESSION, 'mouse', 'on')                  # 滑鼠點分頁、捲動
        tmux('set', '-t', SESSION, 'history-limit', '20000')
        tmux('set', '-t', SESSION, 'status-style', 'bg=colour24,fg=white')
    if not tmux('list-clients', '-t', SESSION).stdout.strip():    # 還沒有視窗在看 → 開一個
        inner = ['wsl.exe', '-d', DISTRO, '--', 'tmux', 'attach', '-t', SESSION]
        if shutil.which('wt.exe'):
            subprocess.Popen(['wt.exe', '-w', '0', 'new-tab', '--title', 'r005', *inner])
        else:
            subprocess.Popen(['cmd.exe', '/c', 'start', 'r005', *inner])


def windows():
    out = tmux('list-windows', '-t', SESSION, '-F', '#{window_name}').stdout
    return [w for w in out.splitlines() if w]


IDLE = {'bash', 'sh', 'zsh', '-bash'}


def busy(win):
    """那一頁現在有沒有程式在跑（沒有 = 只剩 bash 在等你打字）"""
    cmd = tmux('display', '-p', '-t', f'{SESSION}:{win}', '#{pane_current_command}').stdout.strip()
    return cmd not in IDLE


def window_name(key, args):
    if key == 'hz':                                                # 點雲 hz、鏡頭 hz 分開兩頁
        return 'hz-鏡頭' if args and 'compressed' in args[0] else 'hz-點雲'
    return TITLES.get(key, key)


# ---------------------------------------------------------------------------
# 清理（12/26 改）：控制台自己直接砍，不再打進終端機跑
#   以前先跑 ~/clean.sh，它會停 ros2 daemon；daemon 卡死時整個卡在那裡，後面砍 Gazebo 的
#   指令輪不到，再按「清理」也只是切到那一頁（因為那頁還在忙）→ Gazebo 永遠關不掉
# ---------------------------------------------------------------------------
KILL = [            # 順序：先砍 launch（免得它收尾時又印一堆），再砍 Gazebo，最後其他
    'ros2 launch', 'gz sim', 'gz-sim', 'gzserver', 'gzclient', 'ros_gz', 'parameter_bridge',
    'move_group', 'rviz2', 'robot_state_publisher', 'controller_manager', 'pendant_bridge',
    'locate_object', 'goto_target', 'phone_teleop', 'pick_place', 'phone_tf', 'phone_udp', 'ros2 topic', 'ros2 action', '_ros2_daemon',
]


def survivors():
    """還活著的程式（殭屍 Z 不算：它已經死了，只是還沒被收走）"""
    out = subprocess.run(['ps', '-eo', 'pid=,stat=,args='], capture_output=True, text=True).stdout
    left = []
    for line in out.splitlines():
        pid, stat, cmd = (line.split(None, 2) + ['', ''])[:3]
        if int(pid) != os.getpid() and not stat.startswith('Z') and any(k in cmd for k in KILL):
            left.append((pid, cmd))
    return left


def clean_all():
    if shutil.which('tmux') and tmux('has-session', '-t', SESSION).returncode == 0:
        if '工作' not in windows():                                # 留一頁，不然整個終端機會關掉
            tmux('new-window', '-d', '-t', SESSION, '-n', '工作')
        for w in windows():
            if w != '工作':
                tmux('kill-window', '-t', f'{SESSION}:{w}')
    for _ in range(3):                                             # 有些會被重新拉起來 → 最多砍三輪
        left = survivors()
        if not left:
            break
        for pid, _cmd in sorted(left, key=lambda x: next(i for i, k in enumerate(KILL) if k in x[1])):
            subprocess.run(['kill', '-9', pid], capture_output=True)
        time.sleep(0.7)
    left = survivors()
    if left:
        print('清不掉：', *[f'{p} {c[:80]}' for p, c in left], sep='\n  ')
        return f'還有 {len(left)} 個關不掉 → wsl --shutdown'
    return '清完了，Gazebo 已關'


def run_in_terminal(key, *args):
    """規則（12/21 作者要的）：每個指令最多一頁
    - 一直跑的（Gazebo、鏡頭、辨識、看畫面、hz）：那頁已經存在 → 只切過去（不管在跑還是已經停了）
                                                  那頁不存在 → 開一頁跑
      想重開：到那頁按 ↑ 再按 Enter（或那頁打 exit 關掉，再按按鈕）
    - 跑一下就結束的（放方塊、走過去、build、同步、清理）：那頁閒著 → 在同一頁再跑一次
                                                         那頁還在跑 → 只切過去
    """
    if key == 'clean':
        return clean_all()
    if not shutil.which('tmux'):
        open_tab(key, *args)
        return '（沒有 tmux，用新分頁；sudo apt install -y tmux 之後就會在同一個終端機）'
    ensure_session()
    name = window_name(key, args)

    exists = name in windows()
    if exists and key == 'pick' and busy(name):                    # 12/27：「放進盒子」和「指定位置」共用一頁
        tmux('send-keys', '-t', f'{SESSION}:{name}', 'C-c')        # 以前在跑時按另一個只會切頁、模式沒換 → 先停再重跑
        for _ in range(30):
            time.sleep(0.2)
            if not busy(name):
                break
    if exists and (key in LONG or busy(name)):
        tmux('select-window', '-t', f'{SESSION}:{name}')
        state = '在跑' if busy(name) else '已經停了（要重開：在那頁按 ↑ 再 Enter）'
        return f'→ 切到「{name}」（{state}）'

    if not exists:
        tmux('new-window', '-t', SESSION, '-n', name)
        time.sleep(0.4)                                            # 等 bash 讀完 .bashrc
    cmd = command_for(key, list(args))
    tmux('send-keys', '-t', f'{SESSION}:{name}', '-l', cmd)
    tmux('send-keys', '-t', f'{SESSION}:{name}', 'Enter')
    tmux('select-window', '-t', f'{SESSION}:{name}')
    return f'→「{name}」：開始跑'


# ---------------------------------------------------------------------------
# 自動找 ESP32 鏡頭：掃同一個網段誰開了 port 81（鏡頭的串流）
# ---------------------------------------------------------------------------
def scan_cam(timeout=0.4):
    import socket
    from concurrent.futures import ThreadPoolExecutor
    ip = find_cam_ip()                                             # 先看 ARP 表（最快）
    if ip:
        return ip
    try:
        mine = subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
    except FileNotFoundError:
        return None
    nets = {'.'.join(a.split('.')[:3]) for a in mine if a.startswith('192.168.')}

    def probe(addr):
        try:
            with socket.create_connection((addr, 81), timeout=timeout):
                return addr
        except OSError:
            return None
    cands = [f'{n}.{k}' for n in nets for k in range(2, 255) if f'{n}.{k}' not in mine]
    with ThreadPoolExecutor(64) as ex:
        for r in ex.map(probe, cands):
            if r:
                return r
    return None


# ---------------------------------------------------------------------------
# 示教器「控制」頁（12/26）：示教器按按鈕 → 這裡幫它按控制台的按鈕
#   這裡每秒廣播「U,模擬有沒有在跑,文字」→ 示教器就知道控制台在哪
#   示教器回「B,編號,按鈕名稱」（同一個送三次，看編號只做一次）
#   只認 PENDANT_ACTIONS 裡的名稱，不會執行示教器（或區網上別人）送來的任意指令
# ---------------------------------------------------------------------------
PENDANT_PORT = 5005
PENDANT_ACTIONS = {
    'start_all': ('start_all',), 'clean': ('clean',),
    'box1': ('boxes', '1'), 'box3': ('boxes', '3'), 'boxadd': ('boxes', '+1'), 'box0': ('boxes', '0'),
    'grip_open': ('grip_open',), 'grip_close': ('grip_close',),
    'locate': ('locate',), 'view_wrist': ('view_wrist',), 'view_det': ('view_det',),
}


def broadcast_addrs():
    """跟 pendant_bridge.py 一樣：192.168.1.112 → 192.168.1.255"""
    import socket
    addrs = ['255.255.255.255']
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('8.8.8.8', 80))
            ip = s.getsockname()[0]
        if not ip.startswith('127.'):
            addrs.insert(0, ip.rsplit('.', 1)[0] + '.255')
    except OSError:
        pass
    return addrs


def sim_running():
    if not shutil.which('tmux'):
        return False
    name = TITLES['start_all']
    return name in windows() and busy(name)


def pendant_hub(press, addrs=None):
    """一直跑（放在背景執行緒）。press(按鈕, *參數) = 真的去按，回傳要顯示的文字"""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.bind(('0.0.0.0', 0))
    s.settimeout(0.2)
    last_beat, last_seq = 0.0, {}
    while True:
        if time.time() - last_beat > 1.0:
            last_beat = time.time()
            for a in addrs or broadcast_addrs():
                try:
                    s.sendto(f'U,{int(sim_running())},'.encode(), (a, PENDANT_PORT))
                except OSError:
                    pass
        try:
            data, who = s.recvfrom(256)
        except OSError:                                            # 沒收到（timeout）
            continue
        part = data.decode(errors='ignore').strip().split(',')
        if len(part) != 3 or part[0] != 'B' or part[2] not in PENDANT_ACTIONS:
            continue
        if last_seq.get(who[0]) == part[1]:                        # 同一次按的重送
            continue
        last_seq[who[0]] = part[1]
        try:
            msg = press(*PENDANT_ACTIONS[part[2]])
        except Exception as e:                                     # 一個按鈕失敗，不要讓整個 hub 停掉
            msg = f'失敗：{e}'
        msg = msg.replace('\n', ' ')[:26]                          # 示教器一行大約放得下這麼多字
        s.sendto(f'U,{int(sim_running())},{msg}'.encode(), who)


# ---------------------------------------------------------------------------
# 桌面捷徑
# ---------------------------------------------------------------------------
def install_shortcut():
    ps = (
        "$d=[Environment]::GetFolderPath('Desktop');"
        "$s=(New-Object -ComObject WScript.Shell).CreateShortcut($d+'\\r005 控制台.lnk');"
        "$s.TargetPath=$env:WINDIR+'\\System32\\wsl.exe';"
        f"$s.Arguments='-d {DISTRO} -- python3 {HERE}';"
        "$s.WindowStyle=7;"
        "$s.Description='r005 控制台';"
        "$s.Save();"
        "Write-Output ('OK: '+$d+'\\r005 控制台.lnk')"
    )
    enc = base64.b64encode(ps.encode('utf-16-le')).decode()
    r = subprocess.run(['powershell.exe', '-NoProfile', '-EncodedCommand', enc], capture_output=True)
    # PowerShell 輸出是 Windows 的中文編碼（cp950），不是 UTF-8
    out = (r.stdout or r.stderr)
    for enc_name in ('utf-8', 'cp950'):
        try:
            print(out.decode(enc_name).strip())
            break
        except UnicodeDecodeError:
            continue
    else:
        print(out.decode('utf-8', 'replace').strip())


# ---------------------------------------------------------------------------
# 視窗
# ---------------------------------------------------------------------------
def gui():
    import tkinter as tk
    from tkinter import ttk

    import tkinter.font as tkfont
    root = tk.Tk()
    root.title('r005 launcher')            # 視窗標題列由 WSLg 畫，中文可能變方塊 → 用英文
    # 中文字型：沒有的話中文全變方塊 → sudo apt install -y fonts-noto-cjk
    fams = set(tkfont.families())
    for fam in ('Noto Sans CJK TC', 'Noto Sans CJK JP', 'Noto Sans CJK SC', 'WenQuanYi Zen Hei', 'AR PL UMing TW'):
        if fam in fams:
            for name in ('TkDefaultFont', 'TkTextFont', 'TkHeadingFont', 'TkMenuFont'):
                tkfont.nametofont(name).configure(family=fam, size=10)
            break
    else:
        print('⚠ 找不到中文字型 → sudo apt install -y fonts-noto-cjk')
    root.resizable(False, False)
    pad = dict(padx=6, pady=4, sticky='ew')

    status = tk.StringVar(value='同一個終端機：在跑的就切過去，沒在跑就開；要重開先在那頁 Ctrl+C')

    def btn(parent, text, key, row, col, argf=None, span=1):
        def go():
            a = argf() if argf else []
            where = run_in_terminal(key, *a)
            status.set(f'{text}  {" ".join(a)}  {where}')
        ttk.Button(parent, text=text, command=go, width=18).grid(row=row, column=col, columnspan=span, **pad)

    left, right = ttk.Frame(root), ttk.Frame(root)             # 12/26：按鈕變多，改成左右兩欄
    left.grid(row=0, column=0, sticky='n')
    right.grid(row=0, column=1, sticky='n')

    def group(title, row, side=left):
        f = ttk.LabelFrame(side, text=title)
        f.grid(row=row, column=0, padx=8, pady=6, sticky='ew')
        return f

    f = group('① 開工', 0)
    btn(f, '清理殘留程式', 'clean', 0, 0)
    btn(f, 'Gazebo + MoveIt', 'start_all', 0, 1)
    ttk.Label(f, text='start_all 會一起開示教器橋接；開之前先按「清理」').grid(row=1, column=0, columnspan=2, padx=6, sticky='w')

    f = group('② 放方塊（模擬）', 1)
    row0 = ttk.Frame(f); row0.grid(row=0, column=0, columnspan=2, sticky='w', padx=6, pady=4)
    ttk.Label(row0, text='隨機放').pack(side='left')
    nb = ttk.Spinbox(row0, from_=1, to=10, width=4); nb.set(3); nb.pack(side='left', padx=4)
    ttk.Label(row0, text='個（夾爪碰得到、相機看得到的地方）').pack(side='left')

    def count():
        v = nb.get().strip()
        return v if v.isdigit() else '3'
    btn(f, '隨機放（清掉舊的）', 'boxes', 1, 0, lambda: [count()])
    btn(f, '再多放（舊的留著）', 'boxes', 1, 1, lambda: ['+' + count()])
    btn(f, '方塊全部清掉', 'boxes', 2, 0, lambda: ['0'], span=2)
    ttk.Separator(f).grid(row=3, column=0, columnspan=2, sticky='ew', padx=6, pady=4)
    xy = ttk.Frame(f); xy.grid(row=4, column=0, columnspan=2, sticky='w', padx=6)
    entries = []
    for text, val in (('指定位置 x', '0.30'), (' y', '0.0')):
        ttk.Label(xy, text=text).pack(side='left')
        e = ttk.Entry(xy, width=6); e.insert(0, val); e.pack(side='left'); entries.append(e)
    sz = ttk.Frame(f); sz.grid(row=5, column=0, columnspan=2, sticky='w', padx=6)
    for text in ('大小（公尺）長', ' 寬', ' 高'):
        ttk.Label(sz, text=text).pack(side='left')
        e = ttk.Entry(sz, width=6); e.insert(0, '0.04'); e.pack(side='left'); entries.append(e)
    btn(f, '放在指定位置', 'box', 6, 0, lambda: [e.get().strip() for e in entries], span=2)

    f = group('③ 辨識與夾爪', 2)
    btn(f, '辨識（locate_object）', 'locate', 0, 0)
    btn(f, '看辨識畫面（有框）', 'view_det', 0, 1)
    btn(f, '夾爪打開', 'grip_open', 1, 0)
    btn(f, '夾爪合起來', 'grip_close', 1, 1)
    btn(f, '走到最大的方塊（goto_target）', 'goto', 2, 0, span=2)
    btn(f, '放藍色盒子／搬到別處', 'tray', 3, 0)
    btn(f, '收掉盒子', 'tray', 3, 1, lambda: ['0'])
    btn(f, '自動夾放 → 放進盒子', 'pick', 4, 0)
    btn(f, '自動夾放 → 指定位置（不用盒子）', 'pick', 4, 1, lambda: [spot()])
    pt = ttk.Frame(f); pt.grid(row=5, column=0, columnspan=2, sticky='w', padx=6)
    ttk.Label(pt, text='指定位置 x,y（公尺）').pack(side='left')
    to_xy = ttk.Entry(pt, width=14); to_xy.insert(0, '0.05,-0.31'); to_xy.pack(side='left', padx=4)

    def spot():
        import re
        v = to_xy.get().replace('，', ',').replace(' ', '')
        return v if re.fullmatch(r'-?[0-9.]+,-?[0-9.]+', v) else '0.05,-0.31'
    ttk.Label(f, text='選哪一個：示教器「辨識」頁點方塊；「控制」頁有這些按鈕').grid(row=6, column=0, columnspan=2, padx=6, sticky='w')

    f = group('④ 模擬鏡頭', 0, right)
    btn(f, '環境相機畫面', 'view_sim', 0, 0)
    btn(f, '手腕鏡頭畫面', 'view_wrist', 0, 1)
    btn(f, '手機遙控手臂', 'phone', 1, 0)
    btn(f, '點雲 hz', 'hz', 1, 1, lambda: ['/camera/points'])
    ttk.Label(f, text='手機開 HEBI Mobile I/O，放平後按住 B1（不用填 IP）').grid(row=2, column=0, columnspan=2, padx=6, sticky='w')

    f = group('⑤ ESP32 鏡頭（實體，步驟 16）', 1, right)
    ttk.Label(f, text='IP（空白 = 自動找）').grid(row=0, column=0, sticky='w', padx=6)
    ip = ttk.Entry(f, width=16); ip.grid(row=0, column=1, sticky='ew', padx=6)
    btn(f, '開鏡頭 node', 'cam', 1, 0, lambda: [ip.get().strip()] if ip.get().strip() else [])
    btn(f, '看鏡頭畫面', 'view_cam', 1, 1)
    btn(f, '鏡頭 hz', 'hz', 2, 0, lambda: ['/camera/image/compressed'])
    auto = tk.BooleanVar(value=True)
    ttk.Checkbutton(f, text='鏡頭上線就自動開 node', variable=auto).grid(row=2, column=1, sticky='w', padx=6)
    cam_state = tk.StringVar(value='鏡頭：檢查中…')
    ttk.Label(f, textvariable=cam_state).grid(row=3, column=0, columnspan=2, sticky='w', padx=6)
    ttk.Label(f, text='示教器相機頁現在看的是模擬手腕鏡頭（橋接 USE_SIM_CAM）').grid(row=4, column=0, columnspan=2, sticky='w', padx=6)

    import threading

    def cam_loop():
        while True:
            found = ip.get().strip() or scan_cam()
            def update(found=found):
                if not found:
                    cam_state.set('鏡頭：沒找到（有插電嗎？或在上面 IP 欄手動填）')
                    return
                running = shutil.which('tmux') and tmux('has-session', '-t', SESSION).returncode == 0 \
                    and 'ESP32鏡頭' in windows() and busy('ESP32鏡頭')
                if running:
                    cam_state.set(f'鏡頭：{found} ✔ node 在跑')
                elif auto.get() and not (shutil.which('tmux') and tmux('has-session', '-t', SESSION).returncode == 0
                                         and 'ESP32鏡頭' in windows()):
                    run_in_terminal('cam', found)                  # 只在「還沒有那頁」時自動開，不會一直搶畫面
                    cam_state.set(f'鏡頭：{found} → 自動開 node')
                elif 'ESP32鏡頭' in windows():
                    cam_state.set(f'鏡頭：{found}（node 停了：到「ESP32鏡頭」頁按 ↑ 再 Enter）')
                else:
                    cam_state.set(f'鏡頭：{found}（node 沒開，按「開鏡頭 node」）')
            root.after(0, update)
            time.sleep(8)
    threading.Thread(target=cam_loop, daemon=True).start()

    def press(key, *a):                                            # 示教器按的
        where = run_in_terminal(key, *a)
        root.after(0, lambda: status.set(f'示教器按了：{TITLES.get(key, key)}  {where}'))
        return where
    threading.Thread(target=pendant_hub, args=(press,), daemon=True).start()

    f = group('⑥ 其他', 2, right)
    btn(f, 'build（rb）', 'build', 0, 0)
    btn(f, '空白終端機', 'shell', 0, 1)
    def open_url(u):
        subprocess.Popen(['explorer.exe', u])          # 用 Windows 預設瀏覽器開
        status.set(f'開網頁：{u}')
    ttk.Button(f, text='指令網站', width=18,
               command=lambda: open_url('https://rekisss.github.io/bot/')).grid(row=3, column=0, **pad)
    ttk.Button(f, text='操作手冊（guide）', width=18,
               command=lambda: open_url('https://github.com/rekisss/bot/blob/main/docs/guide.md')).grid(row=3, column=1, **pad)
    ttk.Button(f, text='口試問答', width=18,
               command=lambda: open_url('https://github.com/rekisss/bot/blob/main/docs/interview.md')).grid(row=4, column=0, **pad)
    ttk.Button(f, text='學習歷程', width=18,
               command=lambda: open_url('https://github.com/rekisss/bot/blob/main/docs/portfolio.md')).grid(row=4, column=1, **pad)
    ttk.Label(f, text='收工說明').grid(row=1, column=0, sticky='w', padx=6)
    msg = ttk.Entry(f, width=22); msg.insert(0, '今天做了什麼'); msg.grid(row=1, column=1, sticky='ew', padx=6)
    btn(f, '收工同步（sync.sh）', 'sync', 2, 0, lambda: msg.get().split(), span=2)

    ttk.Label(root, textvariable=status, foreground='#555').grid(row=1, column=0, columnspan=2, padx=8, pady=(0, 8), sticky='w')
    root.mainloop()


if __name__ == '__main__':
    if len(sys.argv) >= 2 and sys.argv[1] == '--clean':       # 不開視窗，直接清理
        print(clean_all())
    elif len(sys.argv) >= 3 and sys.argv[1] == '--run':
        run_mode(sys.argv[2], sys.argv[3:])
    elif len(sys.argv) >= 2 and sys.argv[1] == '--install':
        install_shortcut()
    elif len(sys.argv) >= 2 and sys.argv[1] == '--print':     # 測試用：印出某個按鈕的指令
        print(command_for(sys.argv[2], sys.argv[3:]))
    else:
        gui()
