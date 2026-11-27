# camsense_x1_ros2

ROS 2 driver for the **Camsense X1** 2D lidar. It reads the lidar's serial stream and publishes one `sensor_msgs/LaserScan` per revolution.

This was written for a bench test on 26 Nov 2026 and calibrated on 27 Nov, on ROS 2 Lyrical with Python 3.14. The X1 here is a spare unit; it is **not the study robot's lidar**.

## Quick start

```bash
# once: serial port access (log out and back in afterwards)
sudo usermod -aG dialout $USER

cd ~/mobile_ws
colcon build --packages-select camsense_x1_ros2
source install/setup.bash

ros2 launch camsense_x1_ros2 camsense_x1.launch.py                 # /dev/ttyUSB0
ros2 launch camsense_x1_ros2 camsense_x1.launch.py \
    port:=/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0

rviz2 -f lidar_link                                                # in a second terminal
```

In RViz, add a LaserScan display on `/scan`; the default QoS works. The fixed frame must match `frame_id`, which the config sets to `lidar_link`. The driver publishes with **Reliable** QoS (depth 10). A reliable publisher serves both reliable subscribers (RViz's default) and best-effort ones (slam_toolbox, Nav2). The first version used the best-effort sensor-data profile, and RViz then refused it with `offering incompatible QoS ... RELIABILITY_QOS_POLICY`.

Check it is running:

```bash
ros2 topic hz /scan        # about 6.0 Hz
```

Every 5 s the node also logs a status line, for example:

```
scans 29, 6.01 rev/s, 384 points in last turn; frames 1421, rejected 0, skipped bytes 33
```

## Files

| Path | What it is |
|---|---|
| `camsense_x1_ros2/protocol.py` | Frame decoding, grouping frames into revolutions, angle binning. No ROS imports. |
| `camsense_x1_ros2/node.py` | The ROS node: a serial reader thread, the `LaserScan` publisher and status logging. |
| `config/camsense_x1.yaml` | Default parameters. |
| `launch/camsense_x1.launch.py` | Starts the node with the config. Argument: `port`. RViz is started separately. |
| `test/test_protocol.py` | Parser tests on 4 kB captured from the real unit (`test/data/x1_capture_4k.bin`). |

## Parameters

`Default` is the value in `node.py`; `Config` is the value in `config/camsense_x1.yaml`, which the launch file loads.

| Name | Default | Config | Meaning |
|---|---|---|---|
| `port` | `/dev/ttyUSB0` | same (launch argument `port` overrides) | Serial device. The `/dev/serial/by-id/...` path is better because it doesn't change when other USB serial devices are plugged in. |
| `baud` | 115200 | 115200 | The X1's fixed speed. |
| `topic` | `scan` | `scan` | Output topic. |
| `frame_id` | `laser` | `lidar_link` | Frame written into each scan. Set it to the lidar's link name when the lidar is mounted on a robot. |
| `num_bins` | 360 | 360 | Number of equal angle bins per scan, so 1° each by default. The unit gives about 380 points per turn. |
| `angle_offset_deg` | 0.0 | **180.0** (calibrated 27 Nov) | Added to every angle. Set by calibration (see below). |
| `reverse_direction` | false | **true** (calibrated 27 Nov) | Negates the lidar's angles before the offset is added. Set by calibration (see below). |
| `range_min`, `range_max` | 0.08, 8.0 m | same | Points outside this range are dropped. **These are placeholders, not datasheet values.** |
| `no_data_timeout` | 2.0 s | 2.0 s | If no valid frame arrives for this long, the node warns and keeps trying. |

## How it works

### The serial protocol

The X1 sends continuously at **115200 baud, 8N1**, with no start command. Each frame is 36 bytes, little-endian:

| Offset | Size | Field | Conversion |
|---|---|---|---|
| 0 | 4 | header `55 AA 03 08` | `08` = 8 points per frame |
| 4 | 2 | rotation speed | raw / 3840 = revolutions per second (raw / 64 = rpm) |
| 6 | 2 | start angle | (raw − 0xA000) / 64 = degrees |
| 8 | 24 | 8 points × (distance u16, quality u8) | distance in mm; 0 = no return |
| 32 | 2 | end angle | same as the start angle |
| 34 | 2 | checksum | algorithm unknown (see Limitations) |

The layout was worked out from raw bytes captured off the real unit and matches the published Camsense X1 protocol. The capture and the analysis are in the prereq log (HW-6) and `research/sim_experiments/prereq_log/evidence/hw6_lidar_raw_*.bin`.

### Point angles

The 8 points in a frame are spread evenly from the start angle to the end angle, inclusive: point k is at start + k × (end − start)/7. On the real unit that spacing is about 1.0°.

### Frame validation

The checksum can't be verified, so the parser accepts a frame only if:
- both angles are within 0–360°;
- the span from start to end is between 0 and 20° (measured: about 7°);
- the speed is between 1 and 20 rev/s (measured: 6.0).

If a header match fails these checks, it's treated as a coincidence in the data and the parser resynchronises one byte later. `rejected` in the status line counts these; on the real unit it has stayed at 0.

### From frames to scans

1. **Revolutions.** A new revolution starts when a frame's start angle wraps past 360° back to a small value. The first, partial turn after start-up is dropped.
2. **Binning.** Each point's angle is converted to the ROS convention: θ = (−a if `reverse_direction` else a) + `angle_offset_deg`, wrapped to [−180°, 180°). The point then goes into one of `num_bins` equal bins, from `angle_min` = −π. If two points land in the same bin, the nearer one is kept.
3. **Empty bins and filtering.** Empty bins, and points with distance 0, are published as `+inf` (REP 117: no return). Points outside `range_min`/`range_max` are dropped.
4. **Intensity.** `intensities` carries the 0–255 quality byte.
5. **Timing.** `scan_time` = 1 / (mean rotation speed of the turn) and `time_increment` = `scan_time` / `num_bins`. The header stamp is the time the turn's first frame was received.

### Reading the serial port

A separate thread waits up to 0.1 s for the first byte, then takes everything that has arrived, so frames are timestamped close to when they came in. The first version read 512 bytes at a time, about 45 ms of data. That made scans arrive in clumps: intervals of 0.148–0.200 s, standard deviation 24 ms. The current reads give 0.164–0.168 s, standard deviation 1.7 ms. If the port drops out, the thread reopens it every 2 s.

## Calibrating direction and zero

The node's defaults pass the X1's angles through unchanged. Whether the X1's 0° points forward, and whether its angles increase counter-clockwise (ROS) or clockwise, has to be checked once with the lidar fixed in place:

1. Launch the driver, start `rviz2 -f lidar_link` and add the `/scan` display.
2. Put a box about 1 m away, straight ahead of where the lidar's front should be. It should appear on +x, the red axis. If it appears at another angle θ, set `angle_offset_deg` to −θ.
3. Move the box to the lidar's **left**. It should appear on +y, the green axis. If it appears on −y, set `reverse_direction: true` and redo step 2, because reversing also moves the zero.
4. Write the two values into `config/camsense_x1.yaml` and rebuild, since the config is installed by `colcon build`.

Watch for one case: if front and back are swapped but left and right are correct, the scan is **mirrored**, not rotated. The mirror is θ → 180° − θ, which needs both settings: `reverse_direction: true` and `angle_offset_deg: 180`. Either one alone would also swap left and right.

### Result (27 Nov 2026)

That mirror is what the bench unit showed. With `reverse_direction: true` and `angle_offset_deg: 180.0`, the user confirmed in RViz that an obstacle in front appears on +x and one on the left on +y. Both values are in `config/camsense_x1.yaml`.

What it means: θ_ROS = 180° − a. The X1's 0° is at the **rear** of the front chosen on the bench, and its angles increase **clockwise** seen from above (X1 90° = left, 180° = front, 270° = right). The front is whichever side was chosen on the bench. If the lidar is remounted or turned, redo the check.

## Verification (26 Nov 2026)

| Check | Result |
|---|---|
| Unit tests (`python3 -m pytest -q test` in the package folder) | 8 passed |
| Full 2 s capture through the parser | 572 frames, 0 rejected, 11 complete turns of 376–384 points at 6.01–6.02 rev/s; 322 of 360 bins with a return |
| Live, `ros2 topic hz /scan` | 6.012 Hz, intervals 0.164–0.168 s, standard deviation 1.7 ms (47 scans) |
| Live scan contents | 360 bins, 326 with a return, 0.14–2.95 m (bench clutter), `angle_increment` 0.01745 rad, `scan_time` 0.1665 s |
| Live status line | 6.01 rev/s, 384 points per turn, 0 rejected frames |
| Build | clean (`colcon build`, no stderr) |
| Calibration (27 Nov) | `reverse_direction: true`, `angle_offset_deg: 180.0`; front on +x, left on +y in RViz (user check) |

## Limitations

- **Checksum not checked.** The last two bytes match no common CRC-16 (every 16-bit polynomial, reflected or not, init 0 or 0xFFFF, over three byte ranges) and no simple sum or XOR. Frames are filtered by structure instead (see Frame validation). A corrupted distance inside an otherwise valid frame would get through.
- **Point spacing between frames.** Within a frame the points are about 1.0° apart, but from the last point of one frame to the first of the next the start angles show only about 0.54°. Either the reported angles slightly misplace the points, or the unit measures unevenly. At 1° bins this is at most one bin. It matters if you set `num_bins` above 360.
- **Range limits and noise** are placeholders. Measure them if the X1 is ever used for anything quantitative.
- **No motor control.** The X1 spins as soon as it has power. The driver can't stop it or set its speed.

## Full documentation

The code carries no comments. The design, the reasons behind each choice and a step-by-step rebuild guide are in `~/mobile_ws/src/camsense_x1_ros2_documentation.pdf`, built by `research/generators/build_camsense_x1_doc.py`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `cannot open /dev/ttyUSB0: Permission denied` | Not in `dialout`. Run `sudo usermod -aG dialout $USER`, then log out and back in. |
| `cannot open ...: No such file or directory` | Wrong port, or the adapter is unplugged. `ls -l /dev/serial/by-id/` shows what's connected. |
| `no valid frames for 2 s` | Lidar not powered or not spinning, TX/RX wires swapped, or a different lidar on that port. |
| `rejected` keeps rising | A different device or protocol on the port, or a bad cable. |
| RViz shows nothing but `ros2 topic hz` works | The fixed frame isn't the scan's `frame_id` (`lidar_link` with the config; RViz shows a TF error), or an old build that published best effort is still installed: rebuild. `ros2 topic info -v /scan` shows each side's QoS. |
| `offering incompatible QoS ... RELIABILITY_QOS_POLICY` | Publisher best effort, subscriber reliable. Fixed in the driver (it now publishes reliable). If you see it again, check the publisher's QoS with `ros2 topic info -v /scan`. |
| `ldlidar communication is abnormal` (from `ldlidar_stl_ros2`) | That's the LDRobot driver. The X1 uses a different protocol, so use this package instead (prereq log HW-6). |
