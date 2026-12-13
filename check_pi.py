"""Check Raspberry Pi setup without importing the controller or driving GPIO."""

import configparser
import importlib
import os
from pathlib import Path
import sys


def check_setup():
    for module, package in (
        ("gpiozero", "python3-gpiozero"),
        ("lgpio", "python3-lgpio"),
        ("serial", "python3-serial"),
        ("smbus", "python3-smbus"),
    ):
        try:
            importlib.import_module(module)
        except (ImportError, OSError) as exc:
            yield f"Check {package} ({exc})."

    for device, interface, group in (
        ("/dev/gpiochip0", "GPIO", "gpio"),
        ("/dev/i2c-1", "I2C", "i2c"),
        ("/dev/serial0", "serial hardware", "dialout"),
    ):
        if not Path(device).exists():
            yield f"Missing {device}. Check {interface} settings and reboot."
        elif not os.access(device, os.R_OK | os.W_OK):
            yield f"Cannot read and write {device}. Check membership in the {group} group."

    if any(Path("/dev").glob("spidev0.*")):
        yield "Disable SPI in raspi-config. The receiver uses GPIO 8 through 11."

    if not os.access(".", os.W_OK):
        yield "The controller needs write access to this folder for logs."
    state = Path("submarine_4.ini")
    config = configparser.ConfigParser()
    try:
        with state.open("r+") as handle:
            config.read_file(handle)
        count = int(config["default"]["tachocount"])
    except FileNotFoundError:
        yield "Missing submarine_4.ini. See the first-run instructions in README.md."
    except (OSError, configparser.Error, KeyError, ValueError) as exc:
        yield f"Check submarine_4.ini and its permissions ({exc})."
    else:
        print(f"Saved tachometer count = {count}. Verify the physical syringe position.")


if __name__ == "__main__":
    problems = list(check_setup())
    for problem in problems:
        print(problem, file=sys.stderr)
    if problems:
        sys.exit(1)
    print("Setup checks passed. Sensors, wiring and motors have not been tested.")
