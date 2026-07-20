# zenoh_group_control —— 群控多台 D1 机器人（站立 / 平地行走）

> 🎯 **各机器人 ROS_DOMAIN_ID 不同 → 用纯 zenoh 方案（推荐）**
> ROS 图/DDS 发现受 `ROS_DOMAIN_ID` 隔离，domain 不同就互相扫不到。
> **zenoh 的发现机制（scouting/路由器）与 `ROS_DOMAIN_ID` 无关**，能跨 domain / 跨局域网。
> 所以：主机只用 zenoh 发现和发命令，ROS 只在每台机器人**自己内部**用。

## 推荐架构：纯 zenoh，跨 domain

```
   主机(1台，只装 zenoh，无需 ROS)
   python3 group_web_zenoh.py        ← 唯一网页
        │  zenoh(scouting/路由器，与 ROS_DOMAIN_ID 无关)
        │   心跳 group_ctrl/hb/*   命令 group_ctrl/cmd/<ns>|all
 ┌──────┼───────────────┬───────────────┐
 │从机1(domain=5)      │从机2(domain=7)  │从机N(domain=..)
 │group_agent_zenoh.py │ 同左           │ 同左       ← 无网页的后台代理
 │  └ 本地rclpy发到 /<ns>/command/user_command(本地domain内)
```

**每台从机运行 `group_agent_zenoh.py`（无网页的后台代理）**，它：
1. 通过 zenoh 广播心跳 → 主机网页自动发现它、显示在线状态；
2. 收到 zenoh 命令 → 在**本机本地**用 rclpy 发到 `/<ns>/command/user_command`（本地 domain 内，正常工作）。

zenoh 负责跨 domain 传输，DDS/ROS 只在机器人本机内部用，**彻底绕开 domain 隔离**。

### 用法（纯 zenoh 版）

```bash
# 主机（只需 zenoh）
pip install eclipse-zenoh
python3 group_web_zenoh.py                     # http://<主机IP>:8080
# 若不在同一网段无法自动发现，用 zenoh 路由器：
python3 group_web_zenoh.py --connect tcp/<路由器IP>:7447

# 每台从机（需 zenoh + 本机 ROS + ddt_msgs）
source /opt/d1_ros2/namespace.sh
python3 group_agent_zenoh.py                   # 自动读命名空间
python3 group_agent_zenoh.py --ns d15019978 --connect tcp/<路由器IP>:7447
```

网页流程：打开 → 从机心跳自动出现（含主机名/在线状态）→ 勾选 → 发布站立/蹲下/停止/平地行走。

> 不在同一网段、multicast 被交换机拦截时，zenoh 自动发现会失败。
> 解决：找一台机器跑 `zenohd`（zenoh 路由器），主机和从机都 `--connect tcp/<该IP>:7447`。

---

## 附：同一 domain 时的 ROS 版（更简单）

若所有机器人与主机在**同一 `ROS_DOMAIN_ID`**，可直接用 ROS 图发现，无需 zenoh 代理：

```
        ┌─────────────────────────┐
        │  主机(任意1台)            │
        │  python3 group_web.py    │  ← 唯一的网页
        └───────────┬─────────────┘
                    │  同一 ROS 网络(rmw_zenoh/DDS 自动发现)
     ┌──────────────┼──────────────┐
 ┌───▼───┐      ┌───▼───┐      ┌───▼───┐
 │ 从机1 │      │ 从机2 │      │ 从机N │   ← 正常开机即可，不需网页
 └───────┘      └───────┘      └───────┘
```

**从机不需要运行 `group_web.py`。** 只要在订阅 `/<ns>/command/user_command`，主机查 ROS 图就能扫到。
可选运行无网页的 `group_agent.py` 提供更准确的在线状态。

```bash
# 在每台从机上（可选）
source /opt/d1_ros2/namespace.sh
python3 group_agent.py
```

## 两个脚本

| 脚本 | 传输 | 群控/发现 | 何时用 |
|------|------|-----------|--------|
| `group_web.py` | rclpy（rmw_zenoh 下走 Zenoh） | 网页扫描 ROS 图 + 勾选后发布 | **图形界面群控**，先扫描再决定发布 |
| `group_control_ros2.py` | rclpy（rmw_zenoh 下走 Zenoh） | ROS 图自动发现 `/*/command/user_command` | 命令行群控，机器人是标准 ROS2 节点 |
| `group_control.py` | 原生 zenoh `put`（JSON） | 必须 `--ns` 指定具体命名空间 | 纯 Zenoh 网络，且有自定义桥接解析 JSON |

## 群控网页（推荐）

```bash
python3 group_web.py                 # 默认 0.0.0.0:8080
python3 group_web.py --port 8090
```

浏览器打开 `http://<运行主机IP>:8080`，流程：

1. **① 扫描**：点“扫描”列出局域网所有在线机器人（可勾选“自动刷新”每 3s 更新）。
   扫描原理 = 查 ROS 图里所有 `/<ns>/command/user_command`（`ddt_msgs/UserCommand`）话题。
2. **勾选**要控制的机器人（默认全选，可全选/全不选）。
3. **② 发布**：站立 / 蹲下 / 停止，或平地行走（填 vx/vy/wz + 距离或时长）。
   - 距离、时长都填 0 = 只切平地模式原地不动；
   - 填距离(m) = 按 `时长=距离/速度` 走完自动停；填时长(s) = 走该秒数后停。

> 扫不到机器人？确认：机器人已上电、与运行网页的主机**同网段**、`ROS_DOMAIN_ID` 一致、
> 运行主机能 `import ddt_msgs`（source 过机器人的 ROS2 工作区）。

## 机器人命名空间

每台机器人的命名空间通过下面命令获取：

```bash
robot@d1:~$ source /opt/d1_ros2/namespace.sh
Robot Namespace is d15019978
```

每台机器人订阅自己的话题：`/<namespace>/command/user_command`（`ddt_msgs/msg/UserCommand`）。

## 用法（推荐脚本）

```bash
# 自动发现所有在线机器人并让它们站立
python3 group_control_ros2.py stand

# 所有机器人向前平地行走 0.3 m/s，持续 5 秒后自动停下
python3 group_control_ros2.py walk --vx 0.3 --duration 5

# 蹲下
python3 group_control_ros2.py sit

# 只发给指定命名空间（可多次 --ns）
python3 group_control_ros2.py stand --ns d15019978 --ns d20000001
```

## 原生 zenoh 脚本用法（需自定义桥接）

```bash
pip install eclipse-zenoh
# 必须指定命名空间；不能用通配 *
python3 group_control.py stand --ns d15019978 --ns d20000001
python3 group_control.py walk --ns d15019978 --vx 0.3 --duration 5
```

## fsm_mode 取值

| 动作 | fsm_mode | 说明 |
|------|----------|------|
| 站立 | `transform_up` | 站起/站立 |
| 蹲下 | `transform_down` | 蹲下 |
| 平地行走 | `loco` | 平地行走/移动模式，配合 `twist.linear` 速度；起立后需先发一帧零速 `loco` 激活底盘再移动 |

## 与 ROS2 机器人互通说明

机器人端如果是标准 ROS2 节点订阅，需要一层桥接把 Zenoh key 上的报文
转成 `ddt_msgs/UserCommand` 再发到 ROS2：

- **rmw_zenoh**：机器人端用 `rmw_zenoh` 作为 RMW，key 前缀与 CDR 报文格式需与
  rmw_zenoh 约定一致（此时更简单的做法是直接用 rclpy 发布，底层自动走 Zenoh）。
- **zenoh-bridge-ros2dds**：在机器人端跑桥接，把 Zenoh <-> ROS2 DDS 话题互转。

本脚本用 JSON 序列化 UserCommand，便于自定义桥接端解析；若要对接
rmw_zenoh 的原生 CDR，请把 `build_user_command` 的序列化替换为 CDR 编码。
