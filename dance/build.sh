#!/bin/bash
# build.sh —— 打包 airbot-dance_1.0_arm64.deb
# 在 Linux 上运行： bash build.sh
set -e
cd "$(dirname "$0")"

PKG=deb-package
OUT=airbot-dance_1.0_arm64.deb

# 规整权限（从 Windows 挂载拷来常是 707，dpkg 要求目录 0755、文件 0644）
find "$PKG" -type d -exec chmod 0755 {} +
find "$PKG" -type f -exec chmod 0644 {} +
# 维护者脚本 + 主程序必须可执行
chmod 0755 "$PKG/DEBIAN/postinst" "$PKG/DEBIAN/prerm" "$PKG/DEBIAN/postrm"
chmod 0755 "$PKG"/opt/airbot-dance/*.py

dpkg-deb --build --root-owner-group "$PKG" "$OUT"
echo "已生成: $OUT"
echo "安装:   sudo dpkg -i $OUT"
