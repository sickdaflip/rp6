# RP6

Code repository for the AREXX RP6 Robot System, extended with a browser based uploader.

## RP6 Web Loader

Upload programs to the RP6 straight from the browser using Web Serial. No Java and no
RobotLoader installation needed. The original AREXX bootloader on the robot stays untouched.

**Open it:** https://sickdaflip.github.io/rp6/

- Works in current desktop versions of Chrome, Edge and Opera.
- Connect the RP6 USB interface to the PROG/UART header and switch the robot on.
- All RP6 Robot Base examples, including the self test, are built by GitHub Actions with
  avr-gcc on every push and offered in the loader. Own `.hex` files can be dropped in as well.
- Built-in serial terminal (38400 baud) for the self test and the UART examples.
- Languages: English (US/UK), German, Spanish, French.
- Supported boards for upload: RP6 Robot Base and RP6 Control M32. Other AREXX boards are
  detected but not written to.

The bootloader protocol was reconstructed from the behaviour of the original RobotLoader
(see the notes at the top of [web/js/rp6boot.js](web/js/rp6boot.js)). Uploads run at
38400 baud by default. The 500 kBaud mode of the original loader is available as an
experimental option: browsers have to reopen the serial port to change the baud rate,
which resets the robot on systems that assert RTS when a port is opened.

### RP6 OVERDRIVE

`RP6Base_OVERDRIVE` is a deliberately over-engineered program for the Robot
Base: behaviour arbitration (safety, escape, avoid, modes), modes explore,
moth, shy, TV remote, dance, patrol and home (returns to the start point by
odometry), battery, stall and over-current guards, a command shell (`help`)
and JSON telemetry lines starting with `@`. The web loader turns that
telemetry into a live dashboard with a map of the driven track.

### RP6 LightHunter

`RP6Base_LIGHTHUNTER` uses only the standard Robot Base hardware and needs no
cable: press a bumper briefly and the robot searches for the brightest spot in
the room. It turns on the spot in 12 steps of 30 degrees and measures the
light sensors, faces the brightest direction and drives there, steering with
the left/right difference. When the light drops 15 % below the brightest point
it passed, it backs up to that point and scans again. Two scans in a row
without a clear improvement mean it has arrived; it then rests and restarts
by itself when the light changes by more than 30 %.

Bumpers, ACS, low battery, blocked motors and motor over-current are handled
as in OVERDRIVE. The LEDs show the state: a running light while scanning, the
brighter side while driving, all LEDs pulsing on arrival. When a serial link
is present (cable or the planned ESP32 bridge), the program also prints the
OVERDRIVE telemetry, so the web loader dashboard shows track and light values;
commands: `start`, `stop`, `status`, `speed <30..120>`, `tele <ms|off>`,
`zero`.

### RP6 WiFi Bridge (ESP32-S3)

`esp32/` holds the firmware for a Freenove ESP32-S3 WROOM CAM on the RP6
expansion board (wiring: UART via USRBUS Y1/Y2, reset via XBUS MRESET, I²C and
INT1 via XBUS, all through 3.3 V/5 V level shifters). It is a PlatformIO
project:

```sh
cd esp32 && pio run            # build
pio run -t upload              # flash over USB (ESP removed from the robot)
```

The first installation also works from the browser on the
[installer page](https://sickdaflip.github.io/rp6/esp32.html). Later updates
go over WiFi from the bridge's settings page.

Without a known network the bridge opens the access point `RP6-xxxx`
(password `rp6robot`) with a captive portal at `http://192.168.4.1/`. After
joining your WiFi it is reachable as `http://rp6.local/`. The web app offers:

- live camera (MJPEG on port 81) and a joystick; it sends `drive <left> <right>`
  every 100 ms, which RP6 OVERDRIVE turns into wheel speeds and stops on its own
  when the commands stop (300 ms)
- telemetry tiles, odometry track and mode buttons for OVERDRIVE and LightHunter
- serial terminal with the last 4 KB of output replayed on connect
- program upload over WiFi: the browser parses the .hex file (from the GitHub
  list or a local file), the ESP resets the RP6 and runs the bootloader protocol
- WiFi setup, camera settings, I²C scan and OTA firmware update

The bootloader protocol in `esp32/src/rp6_link.cpp` was tested against the
open bootloader in simavr, at 38400 and 500000 baud.

### ISP programmer

The loader also has an ISP mode for when the bootloader cannot write the flash
any more. It drives an FT232R USB-UART cable in synchronous bit-bang mode via
WebUSB and talks to the ATmega32 over the ISP header (read signature, fuses and
lock bits, back up the flash, chip erase, write and verify a program).

| FT232R pin | Signal | RP6 |
|---|---|---|
| TXD (D0) | SCK | ISP pin 7 |
| RXD (D1) | MISO | ISP pin 9 |
| RTS (D2) | RESET | MRESET (PROG/UART pin 1) |
| CTS (D3) | MOSI | ISP pin 1 |
| GND | GND | ISP pin 10 |

On Windows the cable needs the WinUSB driver (for example via Zadig) while the
ISP mode is used. Note that a chip erase also removes the RP6 bootloader.

### Open bootloader

`bootloader/` contains an open replacement for the AREXX bootloader of the
RP6 Robot Base (ATmega32, boot section at 0x7800). It speaks the same serial
protocol, so the web loader and the original RobotLoader keep working, and it
reports itself as bootloader version 2.0. It is written with the ISP mode
(select "RP6 Base Bootloader (ISP only)" and use "Erase and write program").
The fuses stay as set by AREXX (high fuse 0xCA: 2 KB boot section, boot reset
vector enabled).

### Build locally

```bash
sudo apt-get install gcc-avr avr-libc binutils-avr
scripts/build-site.sh _site
python3 -m http.server -d _site 8000
```

Then open http://localhost:8000 in Chrome.

### Licenses

- Web loader (`web/`, `scripts/`, workflow): MIT, see [web/LICENSE](web/LICENSE).
- RP6 libraries and examples: GPL-2.0, AREXX Engineering, see [LICENSE](LICENSE).

---

## Upstream notes
Modifications of code repository for RP6-code from http://www.arexx.com/rp6

![RP6](http://www.arexx.com/rp6/html/images/rp6/rp6.jpg "picture")

## Updates from original source
- Makefile of examples projects are simplied. See for instance this [makefile](RP6Examples_20120725f/RP6CONTROL_EXAMPLES/Example_01_LCD/makefile) that includes [makefile.control](RP6Examples_20120725f/RP6Lib/RP6control/makefile.control).
- Support for unit testing using unity. Located at [unity](RP6Examples_20120725f/unity) directory.
- Split up [RP6ControlLib.h](RP6Examples_20120725f/RP6Lib/RP6control/RP6ControlLib.h) into a [set](RP6Examples_20120725f/RP6Lib/RP6control) of smaller header files. Same for RP6BaseLib.h.
- Include [RP6control_I2CMasterLib](RP6Examples_20120725f/RP6Lib/RP6control_I2CMasterLib) into RP6Lib directory. 
- Added [unit testing examples](RP6Examples_20120725f/assignments.control_board/c_coding_examples_with_unit_test_on_rp6).

## Tooling
- Added [install script](rp6.install.sh) for Linux systems.
- Added [command line script](RobotLoader_20120924/README.md) to RobotLoader for programming RP6. (Kudos to [@Xesxen](http://github.com/Xesxen) and [@Bramvangemert](http://github.com/Bramvangemert)).


## Additional links

- RP6 Simulator: [rp6simul](http://sourceforge.net/p/rp6simul/wiki/Manual/#rp6simul-manual)
