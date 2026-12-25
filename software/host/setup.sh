#!/bin/bash
# Host setup for the robot (CM5) and the Pi 5 test box, Pi OS. Idempotent: rerun after changes.
#   sudo software/host/setup.sh                  # can0 (real bus), stack + vision
#   sudo CAN=vcan0 PROFILES=sim,vision software/host/setup.sh   # test box: simulated legs
#   GNSS=/dev/ttyAMA0 (default; "" = none), NAV=true for the EKFs and the waypoint follower,
#   SLAM=true with it: lidar SLAM and goals on its map instead of GNSS
#   LINKS=true (default with can0) for the link manager; ELRS=/dev/ttyAMA2 (UART2, default;
#   "" = none); LTE_AT=/dev/ttyUSB2 for a USB modem's signal ("" = default, don't ask it)
#   LTE=/dev/ttyAMA4: the A7670E plug-in board over PPP (on the carrier), with LTE_APN=<apn>
#   ("" = what the modem has), LTE_BAUD=921600, LTE_PWRKEY=low|high|none (how GPIO17 starts it)
#   CARRIER=true (default on a CM5) for the carrier: its CAN controller, the power board's shutdown lines and, as
#   defaults, IO=/dev/ttyAMA2 (the IO MCU on UART2), ELRS=io, GNSS="", IMU=true.
#   LIDAR_MODEL=lds02rr (default) or ld06 / ld19
#   PAGE_KEY=...   the operator page then asks for ?key=... (letters and digits)
#   DEMO=true: the operator page demo instead of the robot (no hardware needed)
#   CAMERA_NETS=boxes=a.rpk,masks=b.rpk: the networks the operator page switches between (and off);
#   default the YOLO11n detector and YOLO11n-seg from software/vision/export_imx.sh when installed.
#   CAMERA_NET: the one to start with, a name from that list, an .rpk or a name from
#   /usr/share/imx500-models (else ssd_mobilenetv2_fpnlite_320x320_pp); YOLO on the CPU only
#   stands in. "" = YOLO on the CPU for every frame
# What is set here is kept in /etc/vector.setup, so a rerun only needs what changes.
# Installs: Docker (with a sane open-files limit), CAN bring-up, the camera service, the
# stack as a systemd service, and the hardware watchdog. Images are built separately.
set -euo pipefail
[[ $EUID == 0 ]] || { echo "run with sudo"; exit 1; }

REPO=$(cd "$(dirname "$0")/../.." && pwd)
SAVED=/etc/vector.setup
given=()
for v in CARRIER CAN PROFILES CAMERA_WIDTH CAMERA_HEIGHT CAMERA_HFOV CAMERA_NET CAMERA_NETS GNSS NAV SLAM LINKS ELRS \
         LTE_AT LTE LTE_APN LTE_BAUD LTE_PWRKEY IO LIDAR_MODEL IMU PAGE_KEY DEMO; do
    if [[ -v $v ]]; then
        given+=("$v=${!v@Q}")
    elif [[ -f $SAVED ]] && line=$(grep "^$v=" "$SAVED"); then
        eval "$line"
        given+=("$line")
    fi
done
printf '%s\n' "${given[@]}" > "$SAVED"
if [[ ! -v CARRIER ]]; then
    CARRIER=$(grep -qs 'Compute Module 5' /proc/device-tree/model && echo true || echo false)
fi
if [[ $CARRIER == true ]]; then
    IO=${IO-/dev/ttyAMA2} ELRS=${ELRS-io} GNSS=${GNSS-} IMU=${IMU:-true}
fi
CAN=${CAN:-can0}
PROFILES=${PROFILES:-vision}
# capture size, also the stream's. Its shape picks a centred band of the sensor at full width, which
# the AI camera's network sees too: 2:1 fills a wide browser or a phone on its side (66 x 36 deg)
CAMERA_WIDTH=${CAMERA_WIDTH:-1920}
CAMERA_HEIGHT=${CAMERA_HEIGHT:-960}
CAMERA_HFOV=${CAMERA_HFOV:-66.0}
USER_NAME=${SUDO_USER:-pi}
GNSS=${GNSS-/dev/ttyAMA0}
NAV=${NAV:-false}
SLAM=${SLAM:-false}
LINKS=${LINKS:-$([[ $CAN == can0 ]] && echo true || echo false)}
ELRS=${ELRS-/dev/ttyAMA2}
LTE_AT=${LTE_AT:-}
LTE=${LTE:-}
LTE_APN=${LTE_APN:-}
LTE_BAUD=${LTE_BAUD:-921600}
LTE_PWRKEY=${LTE_PWRKEY:-low}
IO=${IO:-}
LIDAR_MODEL=${LIDAR_MODEL:-lds02rr}
IMU=${IMU:-false}
DEMO=${DEMO:-false}
# the operator page switches between these (and off); built by software/vision/export_imx.sh
NETS_DIR=/usr/local/share/imx500-models
default_nets=""
[[ -f $NETS_DIR/yolo11n-320x640.rpk ]] && default_nets+="boxes=$NETS_DIR/yolo11n-320x640.rpk,"
[[ -f $NETS_DIR/yolo11n-seg-320x640-p2.rpk ]] && default_nets+="masks=$NETS_DIR/yolo11n-seg-320x640-p2.rpk,"
CAMERA_NETS=${CAMERA_NETS-${default_nets%,}}
default_net=${CAMERA_NETS%%=*}
CAMERA_NET=${CAMERA_NET-${default_net:-ssd_mobilenetv2_fpnlite_320x320_pp}}

command -v docker >/dev/null || apt-get install -y docker.io docker-compose
[[ -z $CAMERA_NET ]] || dpkg -s imx500-all imx500-tools python3-picamera2 >/dev/null 2>&1 || apt-get install -y imx500-all imx500-tools python3-picamera2
usermod -aG docker "$USER_NAME"

# Docker's default open-files limit (~2^30) makes LTTng, loaded by every ROS 2 process,
# allocate 128 MB each. Fix it for every container, not just the ones in compose.yaml.
mkdir -p /etc/docker
DAEMON='{
  "default-ulimits": { "nofile": { "Name": "nofile", "Soft": 65536, "Hard": 65536 } },
  "log-driver": "journald"
}'
# only when it changes: a restart under running containers can race the next compose up
if [[ "$(cat /etc/docker/daemon.json 2>/dev/null)" != "$DAEMON" ]]; then
    echo "$DAEMON" > /etc/docker/daemon.json
    systemctl restart docker
fi

cat > /etc/vector.env <<E
# written by software/host/setup.sh: give it the setting to keep a change through the next run
CAN_INTERFACE=$CAN
COMPOSE_PROFILES=$PROFILES
CAMERA_WIDTH=$CAMERA_WIDTH
CAMERA_HEIGHT=$CAMERA_HEIGHT
CAMERA_HFOV=$CAMERA_HFOV
CAMERA_NET=$CAMERA_NET
CAMERA_NETS=$CAMERA_NETS
GNSS_PORT=$GNSS
NAV=$NAV
SLAM=$SLAM
LINKS=$LINKS
ELRS_PORT=$ELRS
LTE_AT_PORT=$LTE_AT
IO_PORT=$IO
LIDAR_MODEL=$LIDAR_MODEL
PAGE_KEY=${PAGE_KEY:-}
IMU=$IMU
DEMO=$DEMO
E

# UART0 on GPIO14 (TX) / 15 (RX) for the GNSS receiver, /dev/ttyAMA0 after a reboot. The
# Pi 5 / CM5 console lives on its own debug UART, so nothing else is on these pins.
BOOT_CFG=/boot/firmware/config.txt
if [[ -n $GNSS && -f $BOOT_CFG ]] && ! grep -q '^dtparam=uart0=on' "$BOOT_CFG"; then
    echo 'dtparam=uart0=on' >> "$BOOT_CFG"
    echo "UART0 enabled in $BOOT_CFG: reboot for /dev/ttyAMA0"
fi
# UART2 on GPIO4 (TX) / 5 (RX) for the ExpressLRS receiver, /dev/ttyAMA2 (Pi 5 / CM5 overlay)
if [[ ( -n $IO || ( -n $ELRS && $ELRS != io ) ) && -f $BOOT_CFG ]] && ! grep -q '^dtoverlay=uart2-pi5' "$BOOT_CFG"; then
    echo 'dtoverlay=uart2-pi5' >> "$BOOT_CFG"
    echo "UART2 enabled in $BOOT_CFG: reboot for /dev/ttyAMA2"
fi

# The carrier: MCP251863 on SPI1 (CE0 GPIO18, INT GPIO16, 40 MHz crystal) as can0, and the power
# board's J-SYSCTL lines: SHUTDOWN_REQ_N on GPIO22, HALTED on GPIO23 (high once Linux has stopped)
if [[ $CARRIER == true && -f $BOOT_CFG ]]; then
    for o in spi1-1cs,cs0_spidev=off mcp251xfd,spi1-0,oscillator=40000000,interrupt=16 \
             gpio-shutdown,gpio_pin=22 gpio-poweroff,gpiopin=23; do
        grep -qxF "dtoverlay=$o" "$BOOT_CFG" || { echo "dtoverlay=$o" >> "$BOOT_CFG"; echo "$o added to $BOOT_CFG: reboot"; }
    done
    # Wi-Fi on the CM5's U.FL connector: the built-in antenna is covered in the robot
    grep -qxF 'dtparam=ant2' "$BOOT_CFG" || { echo 'dtparam=ant2' >> "$BOOT_CFG"; echo "external antenna set in $BOOT_CFG: reboot"; }
fi

# A USB A7670E (RNDIS / ECM) shows up as a wired interface, which NetworkManager would put
# ahead of Wi-Fi. Match it by driver and give it a higher route metric: Wi-Fi first, LTE
# when there's no Wi-Fi.
if [[ -d /etc/NetworkManager/system-connections ]]; then
    cat > /etc/NetworkManager/system-connections/vector-lte.nmconnection <<'N'
[connection]
id=vector-lte
type=ethernet
autoconnect=true

[match]
driver=rndis_host;cdc_ether;cdc_ncm;

[ipv4]
method=auto
route-metric=700

[ipv6]
method=auto
route-metric=700
N
    chmod 600 /etc/NetworkManager/system-connections/vector-lte.nmconnection
    nmcli connection reload 2>/dev/null || true
fi

# LTE over PPP on the A7670E plug-in board (J801: UART4 on GPIO12 TX / 13 RX, PWRKEY GPIO17,
# SLEEP GPIO27). lte_modem.py powers it, sets the UART and the APN and waits for the network
# before every dial; pppd holds the UART while the link is up and systemd redials when it drops.
# Wi-Fi stays first (LTE's default route has metric 700). Public DNS servers, only when nothing
# else gives any: with usepeerdns Debian's own hook would put the carrier's ahead of Wi-Fi's. /run/vector/lte.json has the last signal reading for link_manager.
if [[ -n $LTE ]]; then
    command -v pppd >/dev/null || apt-get install -y ppp
    if [[ $LTE == /dev/ttyAMA4 && -f $BOOT_CFG ]] && ! grep -q '^dtoverlay=uart4-pi5' "$BOOT_CFG"; then
        echo 'dtoverlay=uart4-pi5' >> "$BOOT_CFG"
        echo "UART4 enabled in $BOOT_CFG: reboot for /dev/ttyAMA4"
    fi
    echo 'd /run/vector 0755 root root -' > /etc/tmpfiles.d/vector.conf
    systemd-tmpfiles --create /etc/tmpfiles.d/vector.conf
    mkdir -p /etc/chatscripts /etc/ppp/peers /etc/ppp/ip-up.d /etc/ppp/ip-down.d
    cat > /etc/chatscripts/vector-lte <<'C'
ABORT "NO CARRIER"
ABORT "ERROR"
ABORT "BUSY"
ABORT "NO DIALTONE"
TIMEOUT 30
"" AT
OK ATD*99***1#
CONNECT ""
C
    cat > /etc/ppp/peers/vector-lte <<P
$LTE
$LTE_BAUD
connect "/usr/sbin/chat -v -f /etc/chatscripts/vector-lte"
ipparam vector-lte
local
nocrtscts
lock
noauth
noipdefault
noipv6
maxfail 1
lcp-echo-interval 10
lcp-echo-failure 4
P
    cat > /usr/local/bin/vector-lte-dns <<'D'
#!/bin/sh
# DNS over LTE only while nothing else gives any: NetworkManager rewrites resolv.conf without
# nameservers when Wi-Fi goes, and with Wi-Fi's when it's back
ls -d /sys/class/net/ppp* >/dev/null 2>&1 || exit 0
grep -q '^nameserver' /etc/resolv.conf 2>/dev/null && exit 0
printf 'nameserver 1.1.1.1\nnameserver 9.9.9.9\n' >> /etc/resolv.conf
D
    cat > /usr/local/bin/vector-lte-state <<'S'
#!/usr/bin/python3
# vector-lte-state STATE [IFACE]: the link state into /run/vector/lte.json, the reading kept
import json, os, sys, time
path = '/run/vector/lte.json'
try:
    st = json.load(open(path))
except (OSError, ValueError):
    st = {}
st.update(state=sys.argv[1], iface=sys.argv[2] if len(sys.argv) > 2 else None, t=time.time())
json.dump(st, open(path + '.tmp', 'w'))
os.replace(path + '.tmp', path)
S
    cat > /etc/ppp/ip-up.d/vector-lte <<'U'
#!/bin/sh
# $1 interface, $6 ipparam
[ "$6" = vector-lte ] || exit 0
ip route replace default dev "$1" metric 700
/usr/local/bin/vector-lte-dns
/usr/local/bin/vector-lte-state up "$1"
U
    cat > /etc/ppp/ip-down.d/vector-lte <<'U'
#!/bin/sh
[ "$6" = vector-lte ] || exit 0
/usr/local/bin/vector-lte-state down
U
    chmod +x /usr/local/bin/vector-lte-dns /usr/local/bin/vector-lte-state /etc/ppp/ip-up.d/vector-lte /etc/ppp/ip-down.d/vector-lte
    if [[ -d /etc/NetworkManager/dispatcher.d ]]; then
        printf '#!/bin/sh\nexec /usr/local/bin/vector-lte-dns\n' > /etc/NetworkManager/dispatcher.d/90-vector-lte-dns
        chmod 755 /etc/NetworkManager/dispatcher.d/90-vector-lte-dns
    fi
    cat > /etc/systemd/system/vector-lte.service <<U
[Unit]
Description=LTE over PPP (A7670E board on $LTE)
After=network.target
StartLimitIntervalSec=0
[Service]
ExecStartPre=/usr/bin/python3 $REPO/software/host/lte_modem.py --port $LTE --baud $LTE_BAUD --apn=$LTE_APN --pwrkey-active $LTE_PWRKEY
ExecStart=/usr/sbin/pppd call vector-lte nodetach
ExecStopPost=/usr/local/bin/vector-lte-state down
# finding the modem (up to 80 s with a power cycle) and 90 s of waiting for the network
TimeoutStartSec=240
Restart=always
RestartSec=10
[Install]
WantedBy=multi-user.target
U
    systemctl daemon-reload
    systemctl enable vector-lte.service
    if [[ -e $LTE ]]; then systemctl restart --no-block vector-lte.service; else echo "no $LTE yet: vector-lte starts after the reboot"; fi
elif [[ -f /etc/systemd/system/vector-lte.service ]]; then
    systemctl disable --now vector-lte.service || true
fi

# I2C1 (GPIO2/3) for the nose board (VL53L8CX, compass) at 400 kHz, as /dev/i2c-1
if [[ -f $BOOT_CFG ]] && ! grep -q '^dtparam=i2c_arm=on' "$BOOT_CFG"; then
    echo 'dtparam=i2c_arm=on,i2c_arm_baudrate=400000' >> "$BOOT_CFG"
    echo "I2C enabled in $BOOT_CFG: reboot for /dev/i2c-1"
fi
echo i2c-dev > /etc/modules-load.d/i2c-dev.conf

cat > /usr/local/bin/vector-can-up <<'S'
#!/bin/bash
# vcan for testing without hardware, otherwise the real bus at 1 Mbit/s
set -e
. /etc/vector.env
if [[ $CAN_INTERFACE == vcan* ]]; then
    modprobe vcan
    ip link show "$CAN_INTERFACE" >/dev/null 2>&1 || ip link add dev "$CAN_INTERFACE" type vcan
else
    ip link set "$CAN_INTERFACE" down 2>/dev/null || true
    ip link set "$CAN_INTERFACE" type can bitrate 1000000 restart-ms 100
fi
ip link set "$CAN_INTERFACE" up
S
chmod +x /usr/local/bin/vector-can-up

cat > /etc/systemd/system/vector-can.service <<U
[Unit]
Description=Leg bus (CAN) up
Before=vector-stack.service
StartLimitIntervalSec=0
[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/bin/vector-can-up
# a CANable plugged in later is picked up
Restart=on-failure
RestartSec=5
[Install]
WantedBy=multi-user.target
U

# The camera stays on the host (native libcamera) and serves raw frames to the vision
# container; rpicam-vid exits when its reader goes, so systemd restarts it. With CAMERA_NET
# imx500_camera.py serves the same frames and sends the sensor's detections on UDP 9001.
cat > /etc/systemd/system/vector-camera.service <<U
[Unit]
Description=Camera raw frames on tcp://127.0.0.1:9000
StartLimitIntervalSec=0
[Service]
User=$USER_NAME
EnvironmentFile=/etc/vector.env
ExecStart=/bin/sh -c 'if [ -n "\$\$CAMERA_NET" ]; then exec /usr/bin/python3 $REPO/software/host/imx500_camera.py \$\$CAMERA_NET --nets=\$\$CAMERA_NETS --width \$\$CAMERA_WIDTH --height \$\$CAMERA_HEIGHT; else exec /usr/bin/rpicam-vid -t 0 -n --width \$\$CAMERA_WIDTH --height \$\$CAMERA_HEIGHT --framerate 15 --codec yuv420 --listen -o tcp://127.0.0.1:9000; fi'
Restart=always
RestartSec=1
[Install]
WantedBy=multi-user.target
U

cat > /etc/systemd/system/vector-stack.service <<U
[Unit]
Description=Robot stack (docker compose)
Requires=docker.service
Wants=vector-can.service
After=docker.service vector-can.service network-online.target
[Service]
Type=oneshot
RemainAfterExit=yes
EnvironmentFile=/etc/vector.env
WorkingDirectory=$REPO/software/docker
ExecStart=/usr/bin/docker compose up -d
ExecStop=/usr/bin/docker compose down
TimeoutStartSec=300
[Install]
WantedBy=multi-user.target
U

# Hardware watchdog: a hung system reboots; the legs crouch on their own meanwhile.
mkdir -p /etc/systemd/system.conf.d
cat > /etc/systemd/system.conf.d/vector-watchdog.conf <<'W'
[Manager]
RuntimeWatchdogSec=15
RebootWatchdogSec=2min
W

# The SD card: fewer writes, and a quick recovery when power goes anyway. Root stays
# writable (Docker's overlay2 can't sit on an overlay root without its own partition);
# the power board gives the CM5 a clean halt.
mkdir -p /etc/systemd/journald.conf.d
cat > /etc/systemd/journald.conf.d/vector.conf <<'J'
[Journal]
Storage=volatile
RuntimeMaxUse=64M
J
# swap only in zram (the default adds a writeback file on the card); /tmp is tmpfs already
if [[ -d /etc/rpi ]]; then
    mkdir -p /etc/rpi/swap.conf.d
    printf '[Main]\nMechanism=zram\n' > /etc/rpi/swap.conf.d/vector.conf
fi
grep -q 'fsck.repair=yes' /boot/firmware/cmdline.txt 2>/dev/null || sed -i 's/$/ fsck.repair=yes/' /boot/firmware/cmdline.txt

systemctl daemon-reload
systemctl daemon-reexec
systemctl enable vector-can.service vector-camera.service vector-stack.service
# restart, so new settings count; no CAN interface yet (before the reboot, or no CANable) isn't fatal
systemctl restart vector-camera.service || true
systemctl restart vector-can.service || echo "$CAN isn't there yet: vector-can keeps trying"
# the images come from firstboot.sh or a manual build; without them compose would try Docker Hub
if docker image inspect vector >/dev/null 2>&1; then
    systemctl restart vector-stack.service
else
    echo "no vector image yet: build it, then systemctl start vector-stack"
fi
echo "done: CAN=$CAN, profiles=$PROFILES, GNSS=${GNSS:-none}, nav=$NAV, slam=$SLAM, links=$LINKS, ELRS=${ELRS:-none}, IO=${IO:-none}, LTE=${LTE:-none}, IMU=$IMU, carrier=$CARRIER, demo=$DEMO; status: systemctl status vector-stack"
