# zenoh-group-control deb 包

模仿 `d1-follow-control` 的 deb 结构，打包 Zenoh 群控（跨 ROS_DOMAIN_ID）。

## 两个 systemd 服务

| 服务 | 跑在哪 | 默认使能 | 说明 |
|------|--------|----------|------|
| `zenoh_group_agent.service` | 每台机器人 | ✅ 是（安装后自动 enable + start） | 运行 `group_agent_zenoh.py`：广播心跳 + 把 zenoh 命令桥接到本机 ROS |
| `zenoh_group_web.service` | 主机（1台） | ❌ 否（只装 unit，不启动） | 运行 `group_web_zenoh.py`：发现 + 网页 + 发命令，需用户手动开 |

**设计意图**：agent 每台机器人都要跑，所以默认开机自启；web 只在你选定的那台主机上跑，
所以装了但不自动启，由你手动决定在哪台开：

```bash
# 在你选做主机的那台上
sudo systemctl start zenoh_group_web.service          # 立即开网页
sudo systemctl enable zenoh_group_web.service         # （可选）开机自启
# 浏览器打开 http://<该主机IP>:8080
```

## 目录结构

```
deb-package/
├── DEBIAN/
│   ├── control          # 包元信息，Depends: python3, python3-pip
│   ├── postinst         # 装 zenoh；enable+start agent；web 不启用
│   ├── prerm            # 卸载前 stop+disable 两个服务
│   └── postrm           # daemon-reload
├── etc/systemd/system/
│   ├── zenoh_group_agent.service
│   └── zenoh_group_web.service
└── opt/zenoh-group-control/
    ├── group_agent_zenoh.py
    ├── group_web_zenoh.py
    └── wheels/          # （可选）放 eclipse-zenoh wheel 实现离线安装
```

## 打包

在 Linux（如机器人或任意 Ubuntu）上：

```bash
cd zenoh_group_control
# （可选，离线安装）先下载 zenoh wheel：
pip3 download eclipse-zenoh -d deb-package/opt/zenoh-group-control/wheels
bash deb-package/build.sh
# 生成 zenoh-group-control_1.0_all.deb
```

## 安装 / 卸载

```bash
sudo dpkg -i zenoh-group-control_1.0_all.deb   # 装完 agent 自动跑；web 待手动
sudo apt-get remove zenoh-group-control        # 卸载
```

## 验证

```bash
# 每台机器人上：
systemctl status zenoh_group_agent.service
journalctl -u zenoh_group_agent.service -f     # 看到 "[d15019978] zenoh 代理启动 ..."

# 主机上手动开网页后：
systemctl status zenoh_group_web.service
```

> 注意：agent 依赖机器人本机的 ROS + `ddt_msgs`，service 里已 source
> `/opt/ros/humble/setup.bash`、`/opt/d1_ros2/local_setup.bash`、`/opt/d1_ros2/namespace.sh`。
> 若不同网段/multicast 被拦导致 zenoh 发现失败，需部署 `zenohd` 路由器，
> 并给两个 .py 加 `--connect tcp/<路由器IP>:7447`（改对应 service 的 ExecStart）。
