# romi

ROS 2 for the Pololu Romi: a Raspberry Pi 4 on the Romi chassis with a Romi
32U4 Control Board. Replaces the WPILib Romi stack.

| | |
|---|---|
| Hostname | `romi` → `romi.home` (192.168.4.174, Wi-Fi `Robot_Garage`), eth0 DHCP |
| OS | Ubuntu 24.04 arm64 + ROS 2 Kilted, `ROS_DOMAIN_ID=42` (garage fleet) |
| Login | `ssh jtl@romi.home` (cortland key), `ansible@` (fleet key) |
| Service | `romi-base`: `/romi/cmd_vel` in; `/romi/odom`, `/romi/battery`, `/romi/buttons` out; `/romi/play` (buzzer notes); TF `romi/odom` → `romi/base_link` |

## Layout

- [romi_base/](romi_base/): the ROS package. `driver.py` (the node), `a_star.py`
  (I2C to the 32U4), `kinematics.py`, `drive.py` (timed drive command).
  [romi_base/firmware/](romi_base/firmware/): the 32U4 sketch `romi_ros_fw`, its
  built `.hex` (rebuild with `build.sh`, needs Docker) and `romi-flash-firmware`.
- [image/](image/): builds the SD card image.
- [deploy.sh](deploy.sh): push code changes to the running robot.

## Make a card

```sh
image/build-image.sh                 # -> build/romi.img (no sudo)
diskutil list external physical      # find the card
image/flash.sh /dev/disk4            # erases it; asks for sudo
```

The Wi-Fi PSK comes from `busboom-home-network/.env`
(`ROBOT_GARAGE_WIFI_PASSWORD`); the image in `build/` therefore contains it and is
git-ignored.

Put the card in the Pi and power it from the Romi (batteries in, power switch
on). **Never plug USB power into the Pi at the same time.** The first boot
installs ROS 2 and builds the driver, which takes about 15-25 minutes and needs
internet. Watch it:

```sh
ssh jtl@romi.home tail -f /var/log/romi-firstboot.log
```

For the 32U4 firmware to flash, a USB cable must run from a Pi USB port to the
32U4's micro-USB port (the 40-pin header carries only I2C and power). Without
it, first boot warns and carries on; plug it in later and run
`sudo romi-flash-firmware`.

## Drive it

```sh
ssh jtl@romi.home
ros2 run romi_base romi_drive 0.2 0 2      # forward 0.2 m/s for 2 s
ros2 run romi_base romi_drive 0 1.5 1      # spin left
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/romi/cmd_vel
ros2 topic echo /romi/battery
ros2 topic pub --once /romi/play std_msgs/String "data: 'l16ceg>c'"
```

Without a login shell: `ssh jtl@romi.home bash -lc "'ros2 topic list'"`.

The robot stops if `cmd_vel` goes quiet for 0.5 s, and the firmware stops the
motors on its own if the Pi stops talking for 0.5 s.

## Change code

Edit `romi_base/`, then `./deploy.sh` (add `--flash` after changing the
firmware `.hex`).

`max_wheel_speed` (0.5 m/s, in [image/romi-base.service](image/romi-base.service))
is an unmeasured placeholder: drive at a known command, read `/romi/odom`, and
set it.
