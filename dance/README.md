# AIRBOT 机械臂随音乐跳舞

通过拖动示教录制动作，用 [librosa](https://librosa.org/) 分析音乐节拍，让 AIRBOT 机械臂**跟着节拍跳舞**。

包含两个脚本：

| 脚本 | 作用 |
|------|------|
| `teach_record_replay.py` | 拖动示教：录制动作（连续轨迹 / 关键帧姿态）、重放、列表 |
| `dance_to_music.py` | 分析音乐节拍，让录好的动作按节拍播放 |

轨迹统一保存在 `~/airbot_trajectories/*.json`。

---

## 安装依赖

```bash
# 机械臂 SDK（本仓库根目录自带 whl）
pip install ../airbot_py-5.1.6-py3-none-any.whl

# 音频节拍分析
pip install librosa soundfile

# MP3 播放器（三选一，用于播放时自动放音乐；aplay 不支持 mp3）
sudo apt install -y mpg123      # 或 ffmpeg(ffplay) / vlc(cvlc)
```

---

## 两种录制模式怎么选

| 模式 | 命令 | 特点 | 适合 |
|------|------|------|------|
| **关键帧姿态** ⭐推荐 | `keyframe` | 每拍摆一个定格 pose，回车记录。播放时每到一拍平滑运动到下一姿态。 | 卡点舞、摆造型，最容易对拍 |
| **连续轨迹** | `record` | 按固定频率连续采样整条拖动轨迹，自动切成"动作段/静止段"。 | 想保留完整动作过程 |

---

## 快速上手（关键帧模式，推荐）

```bash
# 1. 录制：摆一个姿态按回车，重复攒出一串定格 pose
python3 teach_record_replay.py keyframe --name dance1

# 2. 检查录得对不对（不连机械臂）
python3 teach_record_replay.py replay --name dance1        # 慢速逐个走一遍
python3 dance_to_music.py preview --music song.mp3 --name dance1   # 看姿态数 vs 节拍数
python3 dance_to_music.py play --music song.mp3 --name dance1 --dry-run  # 只放音乐+打印时间线

# 3. 正式跟音乐跳
python3 dance_to_music.py play --music song.mp3 --name dance1
```

> ⚠️ 安全：正式播放/重放前务必确认机械臂周围留足空间、无人靠近。首次先用 `--dry-run` 或慢速 `replay` 观察。

---

## teach_record_replay.py —— 录制 / 重放

通用参数（所有子命令）：

| 参数 | 默认 | 说明 |
|------|------|------|
| `--url` | `localhost` | 机械臂地址 |
| `--port` | `50000` | 端口 |

### `keyframe` —— 关键帧录制（推荐）

```bash
python3 teach_record_replay.py keyframe --name dance1
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--name` | 必填 | 轨迹名 |
| `--force` | 关 | 覆盖同名轨迹 |

交互操作：进入拖动模式后，摆好姿态 → **回车**记录一个关键帧；输入 `u`+回车**撤销**上一个；输入 `q`+回车（或 `Ctrl+C`）**结束保存**。至少需要 2 个关键帧。

**录制要领**：一拍一个姿态，摆好后手完全松开让臂静止再回车；相邻姿态跨度别太大，否则快节奏时机械臂来不及走到位。

### `record` —— 连续轨迹录制

```bash
python3 teach_record_replay.py record --name pick1 --rate 30
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--name` | 必填 | 轨迹名 |
| `--rate` | `10` | 采样频率 Hz（建议 30，切段更准、播放更平滑） |
| `--force` | 关 | 覆盖同名轨迹 |

交互操作：回车进入拖动模式 → 摆到起始位置回车开始 → 拖动做动作 → `Ctrl+C` 结束保存。

**录制要领**：一拍一个动作，动作之间**停住 0.5 秒以上**（停顿用于自动切段）。

### `replay` —— 重放（自动识别两种类型）

```bash
python3 teach_record_replay.py replay --name dance1
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--name` | 必填 | 轨迹名 |
| `--loops` | `1` | 重放次数 |
| `--speed` | `1.0` | 速度倍率，<1 更慢更安全（仅连续轨迹） |
| `--hold` | `0.5` | 每个姿态停留秒数（仅关键帧轨迹） |

### `list` —— 列出所有轨迹

```bash
python3 teach_record_replay.py list
```

---

## dance_to_music.py —— 按节拍播放

三个子命令：`preview`（分析，不连机械臂）、`play`（连机械臂播放）。

### 通用参数（preview / play 都有）

| 参数 | 默认 | 说明 |
|------|------|------|
| `--music` | 必填 | mp3/wav 文件路径 |
| `--name` | 必填 | 已录制的轨迹名 |
| `--beats-per-move` | `1` | 每几拍触发一次动作（节拍太密时调 2） |
| `--speed-thresh` | `0.05` | **仅连续轨迹**：动/静切分的角速度阈值 rad/s |
| `--min-move-duration` | `0.15` | **仅连续轨迹**：动作段最短时长，太短并入相邻段 |
| `--min-still-duration` | `0.15` | **仅连续轨迹**：静止段最短时长，太短并入相邻段 |

### `preview` —— 分析节拍与动作匹配（不连机械臂）

```bash
python3 dance_to_music.py preview --music song.mp3 --name dance1
```

打印 BPM、节拍数、切出的动作段/关键帧数，帮你判断动作数和节拍是否匹配。

### `play` —— 连接机械臂按节拍播放

```bash
python3 dance_to_music.py play --music song.mp3 --name dance1
```

play 独有参数：

| 参数 | 默认 | 说明 |
|------|------|------|
| `--url` / `--port` | `localhost` / `50000` | 机械臂地址 |
| `--no-loop` | 关 | 动作/姿态播完一轮就停，不循环 |
| `--no-audio` | 关 | 不自动播放音频（只动机械臂） |
| `--dry-run` | 关 | 只放音乐+打印时间线，不连接/移动机械臂 |
| `--early-trigger-ms` | `50` | 提前多少毫秒触发，让动作在鼓点响时已在动 |
| `--max-speed-scale` | `2.0` | **仅连续轨迹**：动作最多加速几倍 |
| `--servo-rate` | `50` | **仅关键帧**：插值下发频率 Hz，越高越平滑 |
| `--move-ratio` | `0.6` | **仅关键帧**：一拍中用多少比例时间走动作、剩余定住（做卡点）。`--dance-speed>0` 时作为每拍运动时间上限 |
| `--dance-speed` | `1.5` | **仅关键帧**：自动调速，目标关节角速度 rad/s。>0 时按姿态间距离自动定速（远的多花时间、近的快走完）；`0`=关闭改用固定 `--move-ratio` |

---

## 关键帧模式的"速度"怎么调

播放时每一拍会算出当前姿态到目标姿态要转过的最大角度 Δ，然后决定走多快：

- **自动调速（默认 `--dance-speed 1.5`）**：以恒定角速度运动，远的姿态自动多花时间、近的快走完，都塞进当前这一拍。想整体更快就调高 `--dance-speed`（如 2.5），更慢调低（如 1.0）。
- **固定比例（`--dance-speed 0`）**：不看距离，每拍都用 `--move-ratio` 比例的时间走。`--move-ratio` 越小动作越快、定格越久、卡点感越强。

日志会显示 `Δ0.35rad 走0.23s 后定住`；若出现红色 `(距离大…可能到不了位)`，说明相邻姿态跨度对当前 BPM 太大，可调高 `--dance-speed`、加 `--beats-per-move 2`，或重录时缩小姿态过渡。

---

## 常见问题

- **`gRPC error: Another request is in progress`**：关键帧播放已改用伺服模式插值，不会再出现；若在其他地方出现，多为规划模式下重复下发运动请求。
- **动作跟不上节拍/到不了位**：节拍太密或姿态跨度太大。调 `--beats-per-move 2`、调高 `--dance-speed`，或重录缩小姿态间距离。
- **没自动播放音乐**：装 `mpg123`（`aplay` 不支持 mp3）。也可加 `--no-audio` 用外部播放器手动放，但节拍同步会依赖你手动对齐起点。
- **找不到轨迹**：确认 `--name` 与录制时一致，文件在 `~/airbot_trajectories/`，可用 `list` 查看。
