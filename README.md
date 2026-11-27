# camsense_x1_ros2

A ROS 2 driver for the **Camsense X1** 2D lidar. It reads the lidar over USB serial and publishes a `sensor_msgs/LaserScan` on `/scan` once per revolution, about 6 times a second.

Tested on ROS 2 Lyrical with Python 3.14.

## Install

```bash
cd ~/ros2_ws/src
git clone https://github.com/praiseorji4/camsense_x1_ros2.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select camsense_x1_ros2
source install/setup.bash
```

Allow your user to open serial ports. Do this once, then log out and back in:

```bash
sudo usermod -aG dialout $USER
```

## Run

Plug in the lidar, then:

```bash
ros2 launch camsense_x1_ros2 camsense_x1.launch.py
```

If the lidar isn't on `/dev/ttyUSB0`, pass the port:

```bash
ros2 launch camsense_x1_ros2 camsense_x1.launch.py port:=/dev/ttyUSB1
```

`ls /dev/serial/by-id/` lists the connected devices. Those paths don't change when other USB devices are plugged in.

Check that scans are arriving:

```bash
ros2 topic hz /scan     # about 6 Hz
```

## View in RViz

```bash
rviz2 -f lidar_link
```

Click **Add → LaserScan** and set its topic to `/scan`.

## Settings

The settings are in `config/camsense_x1.yaml`. Rebuild after editing it.

| Parameter | Default | What it does |
|---|---|---|
| `port` | `/dev/ttyUSB0` | Serial device (the launch argument `port` overrides it) |
| `frame_id` | `lidar_link` | Frame name written into each scan |
| `topic` | `scan` | Output topic |
| `angle_offset_deg` | `180.0` | Rotates the scan |
| `reverse_direction` | `true` | Flips the scan's direction of rotation |
| `range_min` / `range_max` | `0.08` / `8.0` m | Points outside this range are dropped |

### If the scan looks rotated or mirrored

Put an object straight in front of the lidar. In RViz it should appear on the red (+x) axis. Then move it to the lidar's left, where it should appear on the green (+y) axis.

- If it's at the wrong angle, change `angle_offset_deg`.
- If left and right are swapped, toggle `reverse_direction` and check the front again.

## Troubleshooting

| Problem | Fix |
|---|---|
| `Permission denied` on the port | Run the `dialout` step above, then log out and back in. |
| `No such file or directory` on the port | Wrong port, or the lidar isn't plugged in. Check `ls /dev/serial/by-id/`. |
| `no valid frames for 2 s` | The lidar isn't powered or spinning, or the TX/RX wires are swapped. |
| RViz shows nothing | Set RViz's **Fixed Frame** to `lidar_link`. |

## License

Apache-2.0
