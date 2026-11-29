# Boat system setup

`install.sh` turns a fresh JetPack 7.2 flash into the boat: Jetson Orin Nano Super, L4T 39.2.2,
Ubuntu 24.04, ROS 2 Jazzy, ZED SDK 5.6.0, ZED Link Mono driver 1.5.1. Re-running it is safe.

| Path | What it is |
|---|---|
| `install.sh` | Applies everything below. Pinned downloads (with sha256) are at the top |
| `rootfs/` | Files copied to the same path under `/` |
| `packages.install` | apt packages |
| `services` | systemd default target, and units to enable, disable or mask |
| `ssh-github-users` | GitHub accounts whose public keys can log in as `robo` |

Change the boat by editing these files and re-running `install.sh`, not by hand. The Wi-Fi
password is never in git: it comes from the `HUMBERASV_PSK` environment variable.

## New boat

Flashing needs the USB cable, so somebody is at the bench. Use the wired port for the rest.

1. Flash JetPack 7.2 for the Orin Nano devkit (USB installer). User `robo`.
2. Install:
   ```bash
   sudo apt update && sudo apt -y dist-upgrade
   git clone --recurse-submodules https://github.com/HumberASV/Loon-E ~/Loon-E
   HUMBERASV_PSK='...' sudo -E ~/Loon-E/system/install.sh
   sudo reboot
   ```
3. Build the workspace ([README](../README.md#building)).

## Check for drift

```bash
~/Loon-E/system/install.sh --diff    # as robo, changes nothing. Exit 0 = matches the repo
```

## Boot entry

The ZED Link driver adds the `Stereolabs` entry to `/boot/extlinux/extlinux.conf` (the stock kernel
with the camera's device tree overlay) and makes it the default. `install.sh` keeps it the default
and adds the kernel parameters it needs. If a boot change leaves the boat unbootable, connect HDMI
and a keyboard (or the serial console) and pick `primary` in the 3-second boot menu.

## Not covered

- Tailscale is installed but logged out. Logging the boat in is the team's call.
- ZED calibration (`/usr/local/zed/settings/SN<serial>.conf`) downloads the first time a camera
  opens. Copy it over before going somewhere without internet.
