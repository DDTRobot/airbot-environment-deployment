#!/bin/bash
# build.sh —— 打包 zenoh-group-control_1.0_all.deb
# 在 Linux 上运行： bash build.sh
set -e
cd "$(dirname "$0")"

PKG=deb-package
OUT=zenoh-group-control_1.0_all.deb

# 规整权限（从 Windows 挂载拷来常是 707，dpkg 要求目录 0755、文件 0644）
find "$PKG" -type d -exec chmod 0755 {} +
find "$PKG" -type f -exec chmod 0644 {} +
# 维护者脚本必须可执行
chmod 0755 "$PKG/DEBIAN/postinst" "$PKG/DEBIAN/prerm" "$PKG/DEBIAN/postrm"

# 可选：把 eclipse-zenoh 的 wheel 放进 deb-package/opt/zenoh-group-control/wheels/
# 实现离线安装；不放则 postinst 回退到联网 pip 安装。
#   pip3 download eclipse-zenoh -d deb-package/opt/zenoh-group-control/wheels

dpkg-deb --build --root-owner-group "$PKG" "$OUT"
echo "已生成: $OUT"
echo "安装:   sudo dpkg -i $OUT"
