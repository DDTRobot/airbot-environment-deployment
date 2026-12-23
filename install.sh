sudo cp slcan.ko /lib/modules/$(uname -r)
sudo depmod -a
echo "slcan" | sudo tee -a /etc/modules
sudo insmod slcan.ko
sudo apt-get install ./airbot-configure_5.1.6-1_all.deb
sudo update-alternatives --set iptables /usr/sbin/iptables-legacy
sudo dpkg -i docker-offline/*.deb
sudo usermod -aG docker $USER
sudo dpkg -i python3-wheel_0.37.1-2ubuntu0.22.04.1_all.deb
sudo dpkg -i python3-pip_22.0.2+dfsg-1ubuntu0.7_all.deb
pip3 install --no-index --find-links ./pip-offline ./airbot_py-5.1.6-py3-none-any.whl
sudo dpkg -i d1-airbot_2026.12.23.deb