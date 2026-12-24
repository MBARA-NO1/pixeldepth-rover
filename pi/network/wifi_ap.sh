#!/usr/bin/env bash
# Pi 5 built-in Wi-Fi (wlan0): access point for the phone <-> lab Wi-Fi.
# PHONE_PI_INTERFACE.md section 2 / 9 item 5. Details and the manual revert: pi/README.md.
#
#   sudo pi/network/wifi_ap.sh create        # once: NetworkManager profile + firewall rules
#   sudo pi/network/wifi_ap.sh ap            # switch wlan0 to the AP (checks first, see below)
#   sudo pi/network/wifi_ap.sh lab           # back to the lab Wi-Fi
#   sudo pi/network/wifi_ap.sh boot-ap|boot-lab   # what wlan0 starts as after a reboot
#        pi/network/wifi_ap.sh status
#
# While wlan0 is the AP, the Pi is NOT on the lab Wi-Fi. `ap` refuses unless another path to the
# Pi exists (wired LAN or a USB Wi-Fi adapter with an IPv4 address) and nothing else is on the
# AP subnet. --force skips the path check (you will then reach the Pi only through the AP:
# join it and `ssh student@192.168.50.1`).
#
# SSID and password are read from ~/.config/pixeldepth-rover/wifi_ap.env (AP_SSID=, AP_PSK=),
# which is never committed.
set -euo pipefail

AP_CON=rover-ap
LAB_CON=${LAB_CON:-icee-ds-student}
IFACE=${IFACE:-wlan0}
AP_ADDR=192.168.50.1/24     # NOT 192.168.4.x: the lab network is 192.168.4.0/24 (router 192.168.4.1)
AP_PREFIX=192.168.50.
AP_CHANNEL=6                # 2.4 GHz: longer range outdoors; regulatory domain is unset
# ROS 2 / DDS (spec v0.8: the phone is a ROS 2 node). RTPS ports for ROS_DOMAIN_ID 0:
# discovery 7400 (multicast) / 7410+, user traffic 7411+ (2 per participant). 7400-7700 = domain 0.
DDS_PORTS=7400:7700
USER_HOME=$(getent passwd "${SUDO_USER:-$USER}" | cut -d: -f6)
ENV_FILE=${ENV_FILE:-$USER_HOME/.config/pixeldepth-rover/wifi_ap.env}

die() { echo "error: $*" >&2; exit 1; }
need_root() { [ "$(id -u)" -eq 0 ] || die "run with sudo"; }

other_paths() {
  # IPv4 addresses on interfaces other than lo and the AP interface
  ip -4 -o addr show | awk -v ifc="$IFACE" '$2 != "lo" && $2 != ifc {print $2, $4}'
}

ssh_over_iface() {
  # established ssh sessions whose local address is on the AP interface
  local addrs n=0
  addrs=$(ip -o addr show dev "$IFACE" | awk '{split($4, a, "/"); print a[1]}')
  for a in $addrs; do
    n=$((n + $(ss -tnH state established "( sport = :22 )" | awk '{print $3}' | grep -cF "$a" || true)))
  done
  echo "$n"
}

cmd_create() {
  need_root
  [ -r "$ENV_FILE" ] || die "$ENV_FILE not found"
  # shellcheck disable=SC1090
  . "$ENV_FILE"
  [ -n "${AP_SSID:-}" ] && [ "${#AP_PSK}" -ge 8 ] || die "AP_SSID / AP_PSK (8+ chars) missing in $ENV_FILE"
  nmcli -t -f NAME connection show | grep -qx "$AP_CON" && nmcli connection delete "$AP_CON" >/dev/null
  nmcli connection add type wifi ifname "$IFACE" con-name "$AP_CON" ssid "$AP_SSID" \
    connection.autoconnect no \
    802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel "$AP_CHANNEL" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
    wifi-sec.psk "$AP_PSK" \
    ipv4.method shared ipv4.addresses "$AP_ADDR" ipv6.method disabled >/dev/null
  echo "profile $AP_CON: SSID $AP_SSID, $AP_ADDR, channel $AP_CHANNEL (autoconnect off)"
  if command -v ufw >/dev/null && ufw status | grep -q "Status: active"; then
    ufw allow in on "$IFACE" to any port 67 proto udp comment 'rover-ap DHCP' >/dev/null
    ufw allow in on "$IFACE" to any port 53 comment 'rover-ap DNS' >/dev/null
    ufw allow in on "$IFACE" to any port "$DDS_PORTS" proto udp comment 'ROS 2 DDS (domain 0)' >/dev/null
    ufw allow in on "$IFACE" to any port 22 proto tcp comment 'ssh via rover-ap' >/dev/null
    echo "ufw: allowed DHCP, DNS, $DDS_PORTS/udp (DDS), 22/tcp on $IFACE"
  fi
}

cmd_ap() {
  need_root
  local force=${1:-}
  nmcli -t -f NAME connection show | grep -qx "$AP_CON" || die "no profile $AP_CON: run 'create' first"
  # 2. the AP subnet must not appear on any other interface (e.g. a wired lab network)
  if ip -4 -o addr show | awk -v ifc="$IFACE" '$2 != ifc {print $4}' | grep -q "^${AP_PREFIX//./\\.}"; then
    die "another interface is already on ${AP_PREFIX}0/24: change AP_ADDR"
  fi
  # 1. keep a way in that does not go through wlan0
  local paths
  paths=$(other_paths)
  if [ -z "$paths" ]; then
    if [ "$force" != "--force" ]; then
      die "no other network path (wired LAN / USB Wi-Fi) has an IPv4 address.
       Switching would cut every ssh session over $IFACE ($(ssh_over_iface) now).
       Connect a LAN cable or USB Wi-Fi adapter first, or use --force and reach the Pi through the AP."
    fi
    echo "warning: --force: after the switch, join the AP and ssh student@${AP_ADDR%/*}"
  else
    echo "other path(s):"; echo "$paths" | sed 's/^/  /'
  fi
  echo "ssh sessions over $IFACE that will drop: $(ssh_over_iface)"
  echo "switching $IFACE to $AP_CON ..."
  nmcli connection up "$AP_CON" ifname "$IFACE"
  cmd_status
}

cmd_lab() {
  need_root
  nmcli connection down "$AP_CON" 2>/dev/null || true
  nmcli connection up "$LAB_CON" ifname "$IFACE"
  cmd_status
}

cmd_boot() {
  need_root
  if [ "$1" = ap ]; then
    nmcli connection modify "$AP_CON" connection.autoconnect yes connection.autoconnect-priority 100
    nmcli connection modify "$LAB_CON" connection.autoconnect no
    echo "after reboot: $IFACE starts as the AP ($AP_CON)"
  else
    nmcli connection modify "$AP_CON" connection.autoconnect no
    nmcli connection modify "$LAB_CON" connection.autoconnect yes
    echo "after reboot: $IFACE joins $LAB_CON"
  fi
}

cmd_status() {
  nmcli -f DEVICE,TYPE,STATE,CONNECTION device status
  ip -4 -br addr
}

case "${1:-status}" in
  create) cmd_create ;;
  ap) cmd_ap "${2:-}" ;;
  lab) cmd_lab ;;
  boot-ap) cmd_boot ap ;;
  boot-lab) cmd_boot lab ;;
  status) cmd_status ;;
  *) sed -n '2,20p' "$0"; exit 1 ;;
esac
