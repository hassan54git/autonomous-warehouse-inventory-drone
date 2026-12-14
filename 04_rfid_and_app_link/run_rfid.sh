#!/bin/bash
# RFID reader on USB socket 1.3. Usage: ~/rfid/run_rfid.sh [power_dBm]   (default 20)
PWR=${1:-20}
RFID=/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0
pkill -f yrm1004_reader.py; sleep 1
mkdir -p ~/rfid/logs; cd ~/rfid/logs
python3 ~/rfid/yrm1004_reader.py --port $RFID --no-tof --power $PWR --session 0 --q 2
