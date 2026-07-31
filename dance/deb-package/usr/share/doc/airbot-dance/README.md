# airbot-dance deb 包

模仿 `zenoh-group-control` / `d1-airbot` 的 deb 结构，打包 AIRBOT 机械臂 + D1 跟音乐跳舞的全部功能。

## 一个 systemd 服务

| 服务 | 跑在哪 | 默认使能 | 说明 |
|------|--------|----------|------|
| `airbot_dance_web.service` | 主机（1台，需要浏览器访问的那台） | ❌ 否（只装 unit，不启动） | 运行 `dance_web.py`：录制/上传音乐/跟节拍播放的网页控制台，需用户手动开 |

`teach_record_replay.py` / `dance_to_music.py` / `d1_dancer.py` 只作为文件安装到
`/opt/airbot-dance/`，供 `dance_web.py` 内部 `import` 或手动敲命令行调用，不单独建服务。

**设计意图**：网页控制台只需要在你选定的那台主机上跑（局域网内浏览器访问），所以装了但
不自动启，由你手动决定何时开：

```bash
sudo systemctl start airbot_dance_web.service          # 立即开网页
sudo systemctl enable airbot_dance_web.service         # （可选）开机自启
# 浏览器打开 http://<该主机IP>:8082
```

## 目录结构

```
deb-package/
├── DEBIAN/
│   ├── control          # 包元信息，Depends: python3, python3-pip, systemd
│   ├── postinst         # 离线 pip3 装 wheels/ 下全部依赖（airbot_py/numpy/scipy/librosa/soundfile）；只装 web unit 不启动
│   ├── prerm             # 卸载前 stop+disable web 服务
│   └── postrm            # daemon-reload
├── etc/systemd/system/
│   └── airbot_dance_web.service
└── opt/airbot-dance/
    ├── dance_web.py
    ├── dance_to_music.py
    ├── teach_record_replay.py
    ├── d1_dancer.py
    ├── Bullseye.mp3          # 随包附带的示例音乐
    ├── airbot_trajectories/  # 随包附带的 3 条示例轨迹 (dance1/2/3.json)
    └── wheels/                # 离线安装用的全部 wheel（airbot_py + numpy/scipy/librosa/soundfile 及其依赖）
```

轨迹 (`airbot_trajectories/`)、上传的音乐、D1 序列 (`d1_sequences/`) 都在
`/opt/airbot-dance/` 下按脚本相对路径生成/读取。包内已附带 3 条示例轨迹
(`dance1.json`/`dance2.json`/`dance3.json`) 和一首示例音乐 (`Bullseye.mp3`)，
装完就能直接在网页控制台里试播；`d1_sequences/` 目录为空，由 postinst 预建，
postinst 还会把整个 `/opt/airbot-dance` `chown` 给 `robot` 用户，保证后续
录制/上传时有写权限。

## 依赖处理

- **全部 Python 依赖离线安装，不联网**：`wheels/` 目录下预置了 `airbot_py` +
  `numpy`(2.x) / `scipy` / `librosa` / `soundfile` 以及它们的全部传递依赖（audioread、
  numba、llvmlite、scikit-learn、soxr、requests 等），postinst 用一条
  `pip3 install --user --no-index --find-links=wheels/ ...` 全部装进 `~/.local`，
  不访问 PyPI。若某台机器人架构/Python 版本与 wheel 不匹配，安装会失败并打印警告，
  不会中断整体安装；此时需要重新 `pip3 download` 对应平台的 wheel 放进这个目录再重新打包。
  > ⚠️ **numpy 2.x 与系统 scipy 的 ABI 冲突**：机器人系统 apt 装的 scipy
  > (`/usr/lib/python3/dist-packages`) 是按 numpy 1.x 编译的，和 numpy 2.x 的 C-API
  > 不兼容，若被误用会在 `import scipy.signal` 处报
  > `AttributeError: _ARRAY_API not found`。这里改用离线 wheel 里匹配 numpy 2.x 的
  > scipy 一起装进 `~/.local`（`--user` 安装的包在 `sys.path` 中优先于系统
  > dist-packages，会覆盖掉旧的系统 scipy），不需要联网升级也不需要把 numpy 降级。
- **mpg123（MP3 自动播放，可选）**：`control` 里是 `Recommends` 而非 `Depends`，
  apt 装本包时通常会一起装上；也可以事后 `sudo apt install mpg123` 补装。

## 打包

在 Linux（如机器人或任意 aarch64 Ubuntu）上：

```bash
cd dance
bash build.sh
# 生成 airbot-dance_1.0_arm64.deb
```

## 安装 / 卸载

```bash
sudo dpkg -i airbot-dance_1.0_arm64.deb   # 装完 web 控制台待手动启动
sudo apt-get remove airbot-dance          # 卸载（保留 /opt/airbot-dance 下的轨迹/音乐/序列数据，走 purge 才会清）
```

## 验证

```bash
sudo systemctl start airbot_dance_web.service
systemctl status airbot_dance_web.service
journalctl -u airbot_dance_web.service -f
# 浏览器打开 http://<该主机IP>:8082
```

命令行方式（不经网页）：

```bash
cd /opt/airbot-dance
python3 teach_record_replay.py list
python3 dance_to_music.py preview --music song.mp3 --name dance1
```

> D1 编舞（`d1_dancer.py`）依赖机器人本机的 ROS2 humble + `ddt_msgs`，本包不处理这部分
> 环境搭建（假设机器人已按 `zenoh-group-control` / D1 官方镜像装好 ROS2）；只作为 arm-only
> 用途安装本包时可以忽略。`airbot_dance_web.service` 的 `ExecStart` 已按
> `d1_airbot_joy.service` 的方式 source 了 `/opt/ros/humble/setup.bash` +
> `/home/robot/.bashrc` + `/opt/d1_ros2/namespace.sh`，保证 systemd 拉起时也能
> `import rclpy`；`dance_web.py` 里 D1 相关导入仍是按需触发的（没装 ROS2 只在真正
> 选用 D1 跳舞模式时才会报错，不影响机械臂功能）。
