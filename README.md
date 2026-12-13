# RC Submarine 4.0 for Raspberry Pi Zero 2 W

[Brick Experiment Channel](https://brickexperimentchannel.wordpress.com/2022/07/14/rc-submarine-4-0-conclusion-10-10/)
created this controller. `submarine_4.py` and `submarine_4.ini.example` are the
unchanged Python script and starter INI from the author's July 2022 release.
The [original download](https://www.dropbox.com/scl/fo/d8meu1ughxgycz7h1jzpe/ACnVkAhUiRg1DUhXfSbLfVM/extras/submarine_4?dl=0&rlkey=o4dyeq6wgchjnxh29xv5yj9cy)
also contains sample logs, plotting tools and build files.

## Set up the Pi once

On Raspberry Pi OS with a network connection, run the following as your normal user.

```sh
sudo apt update
sudo apt install -y git python3 python3-gpiozero python3-lgpio python3-serial python3-smbus
sudo raspi-config
```

Under [Interface Options](https://www.raspberrypi.com/documentation/computers/configuration.html),
enable **I2C**. For **Serial Port**, answer **No** to the login shell and
**Yes** to serial hardware. Leave **SPI disabled** because the radio uses
GPIO 8–11. Reboot after changing these settings.

For a new checkout, run this from your home directory.

```sh
cd ~
git clone https://github.com/derekzhugamer/submarine.git
cd submarine
```

If you already cloned the repository, use the [update commands](#update-an-existing-checkout).

## Check the hardware and saved position

Keep motor power disconnected during setup. Follow the author's
[wiring diagram](https://brickexperimentchannel.wordpress.com/2022/07/13/rc-submarine-4-0-electronics-8-10/).
These are BCM GPIO numbers. The controller opens both sensor interfaces even in manual mode.

| Connection | GPIO or device |
| --- | --- |
| Honeywell SSCMANV030PA2A3 pressure sensor | I2C bus 1, address `0x28` |
| TFMini-S Micro distance sensor | `/dev/serial0`, 115200 baud |
| DRV8833 motor drivers | Forward 22, reverse 27, left 17, right 18, dive 13, surface 12 |
| Radio receiver | Power 25, forward 24, reverse 23, left 9, right 10, dive 11, surface 8 |
| EV3 ballast encoder | Power 20, A 16, B 19 |

The starter count of **0** corresponds to the original build's **3 mL minimum**
position. The software cannot home the syringe. Check the
[ballast calibration](https://brickexperimentchannel.wordpress.com/2022/07/01/rc-submarine-4-0-syringe-ballast-2-10/)
before powering the motors. If the syringe is elsewhere, restore its known
`submarine_4.ini` or calibrate it first.

From the repository directory, copy the starter file once if the syringe is
at the minimum. The `-n` option preserves an existing file.

```sh
cp -n submarine_4.ini.example submarine_4.ini
python3 check_pi.py
```

The check reads the saved count and checks packages and device permissions.
It does not start the controller, move motors or verify sensor readings.

## Run

Start at the water surface. The first pressure reading sets zero depth.
Keep clear of the propellers and ballast gears. Run from the repository
directory so the controller can find its INI file.

```sh
python3 submarine_4.py
```

The controller starts in manual mode. Enter a sequence within 1.5 seconds to change modes.

| Receiver buttons | Result |
| --- | --- |
| Surface → Dive → Surface | Manual ballast control |
| Surface → Dive → Right | Hold depth using pressure |
| Surface → Dive → Left | Hold distance from the bottom using the laser |

**Do not use laser mode without reliable readings.** The original logic can
command a dive when the reading is missing or weak. The radio also resets
periodically to override the original receiver's automatic surfacing behavior.

Press **Ctrl+C** to stop the motors and save the count. Wait for `program ended`
before powering down. Recheck the syringe position after a stall, missed encoder
pulses or a power loss.

## Update an existing checkout

Stop the controller first. The live `submarine_4.ini` and `datalog_*.dat` files
stay local to the Pi.

```sh
cd ~/submarine
git pull --ff-only origin main
```

On first use, finish the [position check](#check-the-hardware-and-saved-position).
On later updates, run `python3 check_pi.py` before restarting the controller.
