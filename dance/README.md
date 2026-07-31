# AIRBOT 机械臂随音乐跳舞

通过拖动每一帧录制动作，用 [librosa](https://librosa.org/) 分析音乐节拍，让 AIRBOT 机械臂**跟着节拍跳舞**（也可联动 D1 一起跳）。

## 安装

```bash
sudo dpkg -i airbot-dance_1.0_arm64.deb
```

装完会把三条示例轨迹（`dance1`/`dance2`/`dance3`）、一首示例音乐（`Bullseye.mp3`）和所有 Python 依赖一起装到 `/opt/airbot-dance/`，开箱即可用。

## 使用
先装好机械臂驱动包airbot-environment-deployment
网页控制台服务默认**只装不自启**，需要手动开：

```bash
systemctl start d1_airbot_app    # 启动机械臂驱动服务，等待绿灯就绪
systemctl start airbot_dance_web.service          # 启动网页控制台
```

浏览器打开 **`http://<机器真实IP>:8082`**
页面上可以：

1. **录制机械臂动作**：摆姿态记关键帧或录连续轨迹，保存为新轨迹。
2. **上传音乐**：支持 mp3/wav/ogg/flac/m4a。
3. **跟随音乐节拍播放**：选轨迹 + 音乐，点播放前会二次确认安全提示；可勾选“预演”先只放音乐核对节奏，不动机械臂。
4. **D1 动作编辑**：D1 可选“自动编舞（卡节拍）”或按自定义动作序列播放。

> ⚠️ 正式播放前务必确认机械臂周围留足空间、无人靠近。

停止服务：

```bash
systemctl stop d1_airbot_app
systemctl stop airbot_dance_web.service
```

也可以不走网页，直接用命令行（脚本装在 `/opt/airbot-dance/`）：

```bash
cd /opt/airbot-dance
python3 teach_record_replay.py list
python3 dance_to_music.py play --music Bullseye.mp3 --name dance1
```
