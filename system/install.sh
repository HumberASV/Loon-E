#!/bin/bash
# Loon-E boat installer: makes this Jetson match the repo. Idempotent, safe to re-run.
#   sudo -E ~/Loon-E/system/install.sh   apply (the first run needs HUMBERASV_PSK=... in the environment)
#   ~/Loon-E/system/install.sh --diff    show what differs from the repo and change nothing.
#                                        Runs as robo, no sudo. Exit status 1 = drift.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
case "$*" in
  '')     DIFF=0 ;;
  --diff) DIFF=1 ;;
  *)      echo "usage: $0 [--diff]" >&2; exit 2 ;;   # a typo must not fall through to applying
esac
if [ $DIFF = 0 ] && [ "$(id -u)" != 0 ]; then echo "run with sudo, or with --diff" >&2; exit 1; fi

# Pins. The driver and the SDK are built for this L4T release: bump them together.
L4T='R39 (release), REVISION: 2.2'
ZEDLINK_VER=1.5.1-SL-MAX9296-L4T39.2.2
ZEDLINK_URL=https://download.stereolabs.com/drivers/zedx/1.5.1/R39.2.2/stereolabs-zedlink-mono_${ZEDLINK_VER}_arm64.deb
ZEDLINK_SHA256=c1fee13c5c7c9fcf6c77314cf7f5900232273fde436e6098e85ac04f33238cff
ZED_SDK_VER=5.6.0
ZED_SDK_URL=https://stereolabs.sfo2.cdn.digitaloceanspaces.com/zedsdk/5.6/ZED_SDK_Tegra_L4T39.2-trt11_v5.6.0.zstd.run
ZED_SDK_SHA256=f64b30cef4963974f8821f4abc029114199269c77f4455f888faae97b55a49e4
ROS_SRC_URL=https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
ROS_SRC_SHA256=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
FASTFETCH_PPA=ppa:zhangsongcui3371/fastfetch   # its maintainer's PPA: Ubuntu 24.04 doesn't package it

# Boat settings.
EXTLINUX=/boot/extlinux/extlinux.conf
BOOT=Stereolabs                     # extlinux label of the camera entry (added by the ZED Link driver)
KERNEL_PARAMS=nvme_core.default_ps_max_latency_us=0   # on BOOT; Orin NVMe I/O timeouts with power saving
POWER_MODE=2                        # nvpmodel MAXN_SUPER
TZ_NAME=America/Toronto
WIFI_SSID=HumberASV                 # also the NetworkManager profile name
WIFI_IF=wlP1p1s0
DOWNLOADS=/opt/loone/drivers        # pinned downloads are kept here

# Each section below checks one thing and fixes it if it is wrong:
#   [ it is right ] || change "what change does" command args...
# change counts the difference and runs the command, or with --diff only says what it would do.
drift=0
change() {
  drift=$((drift + 1))
  if [ $DIFF = 1 ]; then echo "  would: $1"; else echo "  $1"; shift; "$@"; fi
}
say() { printf '\n== %s\n' "$*"; }
die() { echo "  $*" >&2; exit 1; }
words() { sed 's/#.*//' "$1" | tr -s ' \t' '\n' | grep . || true; }   # the words of a list file, minus comments
# installed PKG...: print the ones that are installed
installed() { { dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' "$@" 2>/dev/null || true; } | awk '/^.i/{print $2}'; }
# fetch URL SHA256: download once into $DOWNLOADS, check the sha256 on every run, print the path
fetch() {
  local file=$DOWNLOADS/${1##*/}
  mkdir -p "$DOWNLOADS"
  if [ ! -f "$file" ]; then
    { wget -q -O "$file.part" "$1" && mv "$file.part" "$file"; } || { echo "download failed: $1" >&2; return 1; }
  fi
  if ! echo "$2  $file" | sha256sum -c --quiet - >&2; then
    rm -f "$file"; echo "checksum mismatch: $1" >&2; return 1
  fi
  echo "$file"
}
apt_install() { apt-get update -qq; apt-get install -y "$@"; }
deb_install() { local file; file=$(fetch "$1" "$2"); apt-get install -y "$file"; }   # deb_install URL SHA256

say "L4T"
grep -qF "$L4T" /etc/nv_tegra_release || die "this is not L4T $L4T: update the pins at the top of $0 first"
echo "  $(head -1 /etc/nv_tegra_release | cut -c1-40)"

say "apt sources"
[ -n "$(installed ros2-apt-source)" ] || change "add the ROS 2 apt source" deb_install "$ROS_SRC_URL" "$ROS_SRC_SHA256"
grep -rqsF "${FASTFETCH_PPA#ppa:}/" /etc/apt/sources.list.d/ ||   # the PPA's URL has owner/name/
  change "add $FASTFETCH_PPA" add-apt-repository -y "$FASTFETCH_PPA"

say "Packages (packages.install)"
mapfile -t want_pkgs < <(words "$here/packages.install")
mapfile -t missing < <(comm -23 <(printf '%s\n' "${want_pkgs[@]}" | sort -u) <(installed "${want_pkgs[@]}" | sort -u))
[ ${#missing[@]} = 0 ] || change "apt-get install ${missing[*]}" apt_install "${missing[@]}"

say "Files (rootfs/ -> /)"
files_changed=0
while IFS= read -r -d '' src; do
  dst=/${src#"$here/rootfs/"}
  mode=644; [ -x "$src" ] && mode=755
  if ! cmp -s "$src" "$dst"; then
    if [ $DIFF = 1 ] && [ -e "$dst" ]; then diff -u --label "$dst" --label "repo" "$dst" "$src" | sed 's/^/    /' || true; fi
    change "install $dst$([ -e "$dst" ] || echo ' (new)')" install -D -m "$mode" "$src" "$dst"; files_changed=1
  elif [ "$(stat -c %a "$dst")" != "$mode" ]; then
    change "chmod $mode $dst" chmod "$mode" "$dst"; files_changed=1
  fi
done < <(find "$here/rootfs" -type f -print0 | sort -z)
if [ $DIFF = 0 ] && [ $files_changed = 1 ]; then
  systemctl daemon-reload
  sysctl -q --system
  hostnamectl set-hostname "$(cat /etc/hostname)"
  nmcli general reload conf
  systemctl try-reload-or-restart ssh   # validates the config first; open sessions stay up
  systemctl start dev-zram0.swap 2>/dev/null || true
fi

say "Services (services)"
while read -r act units; do
  for u in $units; do
    state=$(systemctl is-enabled "$u" 2>/dev/null || true)
    case $act in
      default) [ "$(systemctl get-default)" = "$u" ] || change "default target $u" systemctl set-default "$u" ;;
      enable)  [ "$state" = enabled ] || change "enable $u" systemctl enable "$u" ;;
      disable) case $state in enabled*) change "disable --now $u" systemctl disable --now "$u" ;; esac ;;
      mask)    [ "$state" = masked ] || change "mask $u" systemctl mask "$u" ;;
      *) die "unknown action '$act' in services" ;;
    esac
  done
done < <(sed 's/#.*//' "$here/services" | grep -v '^[[:space:]]*$')

say "Wi-Fi profile $WIFI_SSID"
has_wifi() { nmcli -t -f NAME con show | grep -qxF "$WIFI_SSID"; }
if ! has_wifi; then
  # The password comes from the environment, never from the repo.
  [ $DIFF = 1 ] || [ -n "${HUMBERASV_PSK:-}" ] ||
    die "no $WIFI_SSID profile: re-run as  HUMBERASV_PSK='...' sudo -E $0"
  change "create the $WIFI_SSID profile" nmcli con add type wifi ifname "$WIFI_IF" con-name "$WIFI_SSID" \
    ssid "$WIFI_SSID" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "${HUMBERASV_PSK:-}"
fi
if has_wifi; then
  # autoconnect-retries 0 = retry forever (default: 4 tries, then a 5 min block).
  # psk-flags 0 = password stored system-wide, so Wi-Fi comes up with nobody logged in.
  have=$(nmcli -g connection.autoconnect,connection.autoconnect-retries,802-11-wireless.powersave,802-11-wireless-security.psk-flags con show "$WIFI_SSID" | paste -sd' ')
  [ "$have" = "yes 0 disable 0" ] || change "set autoconnect yes, retries 0, powersave off, psk-flags 0 (now: $have)" \
    nmcli con modify "$WIFI_SSID" connection.autoconnect yes connection.autoconnect-retries 0 \
      802-11-wireless.powersave 2 802-11-wireless-security.psk-flags 0
fi

say "SSH keys for robo (ssh-github-users)"
keyfile=/home/robo/.ssh/authorized_keys
write_keys() {
  install -d -m 700 -o robo -g robo "${keyfile%/*}"
  printf '%s\n' "$1" > "$keyfile"; chown robo:robo "$keyfile"; chmod 600 "$keyfile"
}
want=$(grep -v ' github:[^ ]*$' "$keyfile" 2>/dev/null || true)   # untagged keys stay
ok=1
for u in $(words "$here/ssh-github-users"); do
  k=$(curl -fsS --max-time 20 "https://github.com/$u.keys") || { ok=0; break; }
  want+=$'\n'$(sed "/./s/\$/ github:$u/" <<< "$k")
done
want=$(grep . <<< "$want" || true)
if [ $ok = 0 ]; then
  echo "  can't fetch keys from github.com, left as they are"
elif [ -z "$want" ]; then
  echo "  no keys from github.com or $keyfile, left as it is (an empty file locks robo out)"
elif [ "$want" != "$(cat "$keyfile" 2>/dev/null)" ]; then
  if [ $DIFF = 1 ]; then diff -u --label "$keyfile" --label repo <(cat "$keyfile" 2>/dev/null) <(echo "$want") | sed 's/^/    /' || true; fi
  change "update $keyfile" write_keys "$want"
fi

say "Time zone"
[ "$(timedatectl show -p Timezone --value)" = "$TZ_NAME" ] || change "time zone $TZ_NAME" timedatectl set-timezone "$TZ_NAME"

say "ZED Link Mono driver $ZEDLINK_VER"
zedlink_install() {
  apt-mark unhold stereolabs-zedlink-mono >/dev/null 2>&1 || true
  deb_install "$ZEDLINK_URL" "$ZEDLINK_SHA256"   # its postinst adds LABEL Stereolabs (FDT + camera overlay)
}
[ "$(dpkg-query -W -f='${Version}' stereolabs-zedlink-mono 2>/dev/null || true)" = "$ZEDLINK_VER" ] ||
  change "install the ZED Link driver" zedlink_install
# The driver only fits this kernel. The hold makes apt keep back a kernel/L4T update instead of
# removing the camera driver to make room for it.
[ -n "$(apt-mark showhold stereolabs-zedlink-mono)" ] || change "hold stereolabs-zedlink-mono" apt-mark hold stereolabs-zedlink-mono

say "ZED SDK $ZED_SDK_VER"
zed_sdk_install() {
  local file; file=$(fetch "$ZED_SDK_URL" "$ZED_SDK_SHA256")
  # Stereolabs wants it run as the user (it calls sudo itself, and robo has passwordless sudo).
  # It also sets the Argus daemon's enableCamInfiniteTimeout and the 60-zed-* sysctl/limits files.
  (cd /tmp && sudo -u robo -H bash "$file" -- silent)
}
sdk=$(sed -n 's/^#define ZED_SDK_\(MAJOR\|MINOR\|PATCH\)_VERSION \([0-9]*\).*/\2/p' /usr/local/zed/include/sl/Camera.hpp 2>/dev/null | paste -sd. || true)
[ "$sdk" = "$ZED_SDK_VER" ] || change "install ZED SDK $ZED_SDK_VER (found ${sdk:-none})" zed_sdk_install

say "Power mode"
# Checked after the ZED SDK, whose installer can switch the power mode.
# </dev/null answers no when nvpmodel asks whether to reboot now.
grep -q "^pmode:000$POWER_MODE" /var/lib/nvpmodel/status 2>/dev/null ||
  change "nvpmodel -m $POWER_MODE (MAXN_SUPER)" nvpmodel -m "$POWER_MODE" </dev/null

say "Boot entry $BOOT"
# extlinux_edit AWK_ARGS...: rewrite extlinux.conf through awk (with boot=$BOOT), keeping a dated backup
extlinux_edit() {
  local backup; backup=$EXTLINUX.bak-$(date +%F-%H%M%S)
  # change runs this in an || list, where set -e is off, so each step is checked here: a failed
  # awk (a full disk) must not replace the boot config with a truncated one.
  { [ -e "$backup" ] || cp -a "$EXTLINUX" "$backup"; } &&   # two edits in the same second keep the original
    awk -v boot="$BOOT" "$@" "$EXTLINUX" > "$EXTLINUX.new" &&
    grep -q "^LABEL $BOOT\$" "$EXTLINUX.new" &&
    mv "$EXTLINUX.new" "$EXTLINUX" &&   # a rename, so a power cut leaves the old file or the new one, never half
    sync
}
add_param()   { extlinux_edit -v p="$1" '/^LABEL /{f=($2==boot)} f && /^[[:space:]]*APPEND /{$0=$0" "p} 1'; }
set_default() { extlinux_edit '/^DEFAULT /{$0="DEFAULT " boot} 1'; }
entry()       { awk -v boot="$BOOT" '/^LABEL /{f=($2==boot)} f' "$EXTLINUX"; }   # the lines of LABEL $BOOT
if ! grep -q "^LABEL $BOOT\$" "$EXTLINUX"; then
  # Applying, the ZED Link section above has just installed the driver, so the entry must exist.
  [ $DIFF = 1 ] || die "no LABEL $BOOT in $EXTLINUX, which the ZED Link driver's install should have added"
  drift=$((drift + 1)); echo "  no LABEL $BOOT yet (the ZED Link driver adds it)"
else
  for p in $KERNEL_PARAMS; do
    entry | awk -v p="$p" '/^[[:space:]]*APPEND /{for(i=2;i<=NF;i++) if($i==p) f=1} END{exit !f}' ||
      change "add $p to LABEL $BOOT" add_param "$p"
  done
  current=$(awk '/^DEFAULT /{print $2}' "$EXTLINUX")
  [ "$current" = "$BOOT" ] || change "DEFAULT $BOOT (now $current)" set_default
fi

say "rosdep"
# The workspace's own dependencies are installed by the build steps in README.md.
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || change "rosdep init" rosdep init

say "Done"
if [ $DIFF = 1 ]; then
  if [ $drift = 0 ]; then echo "  in sync with the repo"; else echo "  $drift difference(s)"; exit 1; fi
else
  echo "  $drift change(s). Reboot if the default target, power mode or boot entry changed."
  echo "  Then build the workspace (README.md)."
fi
