#!/bin/bash
# 在 Linux (机器人或其他 aarch64/arm64 环境) 上运行，构建 d1-airbot deb 安装包
# 用法: bash build_deb.sh

set -e

PKG_DIR="$(dirname "$0")/deb-package"

chmod 755 "$PKG_DIR/DEBIAN"
chmod 755 "$PKG_DIR/DEBIAN/postinst"
chmod 755 "$PKG_DIR/DEBIAN/prerm"
chmod 755 "$PKG_DIR/DEBIAN/postrm"
chmod 755 "$PKG_DIR/opt/d1-airbot/airbot_joy_D1.py"
chmod 755 "$PKG_DIR/usr/local/bin/d1_airbot_stop.sh"

dpkg-deb --build "$PKG_DIR" d1-airbot_1.0.deb

echo "构建完成: d1-airbot_1.0.deb"
echo "安装前请先运行一次: bash install-prereqs.sh"
echo "然后: sudo dpkg -i d1-airbot_1.0.deb"
