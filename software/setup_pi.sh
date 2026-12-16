#!/bin/bash
# Prepares a Raspberry Pi 4 or 5 (Raspberry Pi OS Bookworm or newer) with a Waveshare RS485 CAN HAT.
# Run once:  bash setup_pi.sh     then restart the Pi.
set -e
cd "$(dirname "$0")"
CFG=/boot/firmware/config.txt
[ -f $CFG ] || CFG=/boot/config.txt
sudo apt-get update
sudo apt-get install -y python3-can can-utils
grep -q '^dtparam=spi=on' $CFG || echo 'dtparam=spi=on' | sudo tee -a $CFG
# Values from the Waveshare wiki for the current RS485 CAN HAT (12 MHz crystal).
# Boards bought before August 2019 have an 8 MHz crystal: use oscillator=8000000 and spimaxfrequency=1000000 instead.
grep -q 'dtoverlay=mcp2515-can0' $CFG || echo 'dtoverlay=mcp2515-can0,oscillator=12000000,interrupt=25,spimaxfrequency=2000000' | sudo tee -a $CFG
# bring the bus up at every start
sudo tee /etc/systemd/system/can0.service >/dev/null <<EOF
[Unit]
Description=CAN bus for the robot
After=sys-subsystem-net-devices-can0.device
BindsTo=sys-subsystem-net-devices-can0.device
[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/ip link set can0 up type can bitrate 1000000 restart-ms 100
ExecStartPost=/sbin/ip link set can0 txqueuelen 200
ExecStop=/sbin/ip link set can0 down
[Install]
WantedBy=multi-user.target
EOF
sudo tee /etc/systemd/system/rackbot.service >/dev/null <<EOF
[Unit]
Description=Robot control page
After=can0.service network.target
Requires=can0.service
[Service]
User=$USER
WorkingDirectory=$PWD
ExecStart=/usr/bin/python3 $PWD/main.py
Restart=on-failure
RestartSec=3
[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable can0.service
echo
echo 'Done. Restart the Pi, then test with:  python3 tools/scan.py'
echo 'When everything works, start the control page at every boot with:  sudo systemctl enable --now rackbot'
