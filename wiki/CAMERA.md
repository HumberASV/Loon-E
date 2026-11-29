# Debugging the ZED X camera

When the launch gets no images from the ZED X, or the GPU looks idle, test one layer at a time
(ROS → ZED SDK → Argus → kernel) to find the one that's broken. `tools/CAMERA_DEBUG.py` runs
these checks for you.

How the camera stack fits together, top to bottom:

```
ros2 launch loone launch.py
  └─ zed_wrapper (component_container_isolated)   ← ROS
       └─ ZED SDK (libsl_zed.so)                  ← stereo sync, depth, object detection
            └─ nvargus-daemon (Argus)             ← NVIDIA camera service, owns /dev/video*
                 └─ kernel: sl_zedx, sl_max9295/9296, tegra VI/NVCSI
                      └─ GMSL cable → ZED Link card → camera (2 image sensors)
```

The ZED X is a stereo camera: the ZED SDK needs **both** image sensors streaming in sync, so one
dead sensor is enough to stop it.

## Symptoms

- jtop shows low GPU use with the launch running.
- The ZED node log shows any of:
  - `CAMERA STREAM FAILED TO START`
  - `checkStreamStatus: no NEW_FRAME state within 20000ms budget`
  - `Corrupted frames were detected. Please verify that your camera is properly connected.`
  - `[ZED-Argus][Critical] Reboot has failed for CAM0`
  - Floods of `(Argus) Error InvalidState: Receive thread is not running cannot send`
    or `(Argus) Error Timeout`
- `journalctl -u nvargus-daemon` shows `Error AlreadyAllocated: Device 0 (of 1) is in use`.

## Quick check: `tools/CAMERA_DEBUG.py`

Runs the checks below (restarting Argus before each capture test) and prints a chart of the
results with next steps:

```bash
tools/CAMERA_DEBUG.py               # everything, 2-4 min (asks for sudo)
tools/CAMERA_DEBUG.py --skip-sdk    # skip the slow ZED SDK test
tools/CAMERA_DEBUG.py --no-capture  # read-only checks, restarts nothing
```

It saves a full log to `/tmp/camera_debug_<time>.log`. Attach that to a Stereolabs ticket.

## Things that make it look worse than it is

### 1. A failed open locks Argus until it's restarted

When the ZED SDK gets no frames, it restarts `nvargus-daemon` on its own (look for
`Stopped/Started Argus daemon` in the journal with no sudo command from you), then gives up. The
dead capture session stays held, and **every later attempt** (ROS, `pyzed`, `gst-launch`,
`ZED_Diagnostic`) fails instantly with `Device 0 is in use` / `Failed to create CaptureSession`,
even on a sensor that works. Restart Argus before each test:

```bash
sudo systemctl restart nvargus-daemon && sleep 3
```

### 2. Don't change the power mode while the camera is running

Switching `nvpmodel` (or running `jetson_clocks`) at runtime changes clocks under the capture
pipeline and can break the stream until a reboot. Set the power mode first, reboot, then start the
camera. The Orin Nano Super has modes 0 (15W), 1 (25W) and 2 (MAXN_SUPER). `system/install.sh`
sets MAXN_SUPER.

### 3. `fast_reset` opens the camera itself

It restarts the whole camera stack (Argus, `zed_x_daemon`, the ZED driver loader, `IMU_Daemon`)
and finishes with `ZED_Explorer -a`. Running it right before a launch adds another open/restart
cycle, so on a clean boot don't run it before the first launch.

### 4. `IMU_Daemon` doesn't come back by itself

`IMU_Daemon` depends on `zed_x_daemon`. If `zed_x_daemon` is restarted (by `ZED_Diagnostic` or by
the SDK's automatic recovery), systemd stops `IMU_Daemon` and leaves it stopped. Video still
works, but IMU data is gone. Check with `systemctl is-active IMU_Daemon` and start it with
`sudo systemctl start IMU_Daemon`. `camera_check` checks this too.

### 5. `ZED_Diagnostic --dmesg` doesn't test the camera

`--dmesg` only saves the kernel log (as `dmesg*.log`, owned by root, in the current directory).
The full test is `sudo ZED_Diagnostic -c`, run on a freshly restarted Argus. It writes
`ZED_Diagnostic_Results.json`. Its "OK" lines only mean each check *ran*. Read
`USB Camera → GMSLList[0].state` in the JSON, where `"Not Available"` means the camera failed.

## Tests

Run them in this order. Stop ROS first (`Ctrl+C` the launch and check with
`pgrep -af component_container` that nothing is left).

### Test 1: each sensor through Argus (no ZED SDK)

```bash
for id in 0 1; do
  echo "== sensor $id"
  sudo systemctl restart nvargus-daemon && sleep 3
  timeout 25 gst-launch-1.0 -e nvarguscamerasrc sensor-id=$id num-buffers=60 \
    ! 'video/x-raw(memory:NVMM)' ! fakesink sync=false 2>&1 \
    | grep -E "Error|Done Success|Execution ended"
done
sudo systemctl restart nvargus-daemon
```

| What you see | Meaning |
|---|---|
| `Execution ended after 0:00:02-3...` and `Done Success` | Sensor is streaming |
| `Execution ended after 0:00:16...` and `NvBufSurfaceFromFd Failed` | **No frames from this sensor** |
| `Execution ended after 0:00:00.00...` and `Failed to create CaptureSession` | Argus is locked from an earlier failure. Restart it and rerun. |

Argus `sensor-id=0` is the left sensor and `sensor-id=1` the right one.

### Test 2: kernel view

Run right after a failed sensor test:

```bash
sudo dmesg | grep -iE "vi5|nvcsi|camrtc|corr|chansel|zedx|max929" | tail -20
```

- CSI/CRC/`corr`/`chansel` errors: data arrives damaged, so suspect the cable or connector.
- Nothing but the boot-time probe lines: no data arrives at all, so suspect the sensor.

### Test 3: ZED SDK alone (no ROS)

```bash
sudo systemctl restart nvargus-daemon && sleep 3
sudo ZED_Diagnostic -c
```

Then check `ZED_Diagnostic_Results.json` → `USB Camera` → `GMSLList[0].state`.

### Test 4: the full launch

Only once tests 1 and 3 pass:

```bash
ros2 launch loone launch.py
```

## When it's the hardware

1. **Power off fully** (unplug, not just reboot). Reseat the GMSL cable at the camera and at the
   ZED Link card. Look for bent pins, kinks, moisture or corrosion. It's a boat.
2. Boot, **don't** run `fast_reset`, and run Test 1 (or `tools/CAMERA_DEBUG.py`).
3. Move the camera to the other GMSL port on the ZED Link card and run Test 1 again. If it works
   there, the first port or the card is the problem.
4. Swap in a spare GMSL cable or another ZED X and run Test 1. Another camera working on this setup
   means ours is faulty. Another camera failing the same way points to the ZED Link card or the
   Jetson.
5. Still failing: contact Stereolabs support (stereolabs.com → Support) with the camera's model
   and serial, `ZED_Diagnostic_Results.json`, the `CAMERA_DEBUG.py` log, and the versions
   (`head -1 /etc/nv_tegra_release`, `dpkg-query -W stereolabs-zedlink-mono`, ZED SDK).

## The camera works but the GPU looks idle

- **Object detection only runs when something subscribes to it.** The wrapper skips inference when
  `/zedx/zed_node/obj_det/objects` has no subscribers (`processDetectedObjects()` in
  `src/zedx/zed_components/src/zed_camera/src/zed_camera_component_objdet.cpp`), and nothing in
  the boat stack subscribes yet. To check:
  ```bash
  ros2 topic echo /zedx/zed_node/obj_det/objects --no-arr > /dev/null
  ```
  GPU load in jtop should jump as soon as this starts. Images, depth and point clouds work the same
  way: they're only produced when something subscribes.
- **Power mode.** 15W caps the GPU at 612 MHz, MAXN_SUPER allows 1020 MHz.

Check the object detection rate with `ros2 topic echo /diagnostics`, under
"Object detection: Mean Frequency".
