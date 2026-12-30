# All the badges

An ESP32 sketch that writes one message to every FOSSASIA / Badge Magic LED name badge (44x11 pixels) that comes into Bluetooth range.

It scans all the time. As soon as a badge shows up in Bluetooth mode, the message is written to it and the scan carries on. A control panel built with [espFace](https://espface.manzari.dev) shows the state, a counter and a log, and lets you change the message while it runs.

Control it with [espFace](https://espface.manzari.dev), over the ESP32's own hotspot or over USB.

Only use it on badges you own or are allowed to change. It overwrites whatever is stored on the badge.

## What you need

- An ESP32 with WiFi and Bluetooth LE: ESP32, C3, S3 or C6. The S2 has no Bluetooth and does not work.
- ESP32 Arduino core 3.x
- The [espFace](https://git.hauptstadt.monster/manzari/espFace) library
- ArduinoJson 7.2 or newer

The sketch was built and tested on an ESP32-S3 with 16 MB flash and 8 MB PSRAM.

## Settings

The hotspot and the panel PIN go into `secrets.h`, which is not committed. Copy `secrets.example.h` to `secrets.h` and fill it in:

| Setting | Meaning |
| --- | --- |
| `HOTSPOT_SSID`, `HOTSPOT_PASS` | Name and password of the hotspot the ESP32 opens for the control panel. Empty name = `espFace-<id>`. The password needs 8 characters or more, empty = open hotspot. |
| `UI_PIN` | PIN the control panel asks for. Leave empty for none. |

Without `secrets.h` the sketch still builds. It then opens an unprotected hotspot called `espFace-<id>` and asks for no PIN.

The other settings are at the top of `main.ino`:

| Setting | Meaning |
| --- | --- |
| `DEFAULT_MESSAGE` | Message on first boot. |
| `DEFAULT_SPEED` | Scroll speed, 1 (slow) to 8 (fast). |
| `DEFAULT_MODE` | Animation, 0 = scroll left. |
| `DEFAULT_MIN_RSSI` | Badges with a weaker signal than this are ignored. |
| `RGB_PINS` | Pins of the onboard RGB LED. GPIO48 and GPIO38 are both driven by default. |

## Build and flash

Arduino wants the sketch folder to have the same name as the `.ino` file, so clone the repository into a folder called `main`:

```sh
git clone <repository url> main
```

WiFi plus Bluetooth does not fit the default partition. Pick a scheme with at least 3 MB for the app, for example "Huge APP".

With `arduino-cli`, run from inside the folder, for an ESP32-S3 with 16 MB flash and 8 MB PSRAM:

```sh
arduino-cli core install esp32:esp32
arduino-cli lib install ArduinoJson
arduino-cli compile \
  --fqbn esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi \
  --library /path/to/espFace/firmware \
  .
arduino-cli upload \
  --fqbn esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi \
  --port /dev/ttyACM0 \
  .
```

For another board, change the `--fqbn` value.

## Use

1. Power the ESP32.
2. Put the badges into Bluetooth mode.
3. Each badge in range gets the message. This takes a few seconds per badge.

A badge that is done is left alone for as long as it stays in Bluetooth mode. Once it has been gone for a minute, it is flashed again the next time it shows up. A badge that fails three times is skipped until then.

### Control panel

The ESP32 does not join a WiFi. It opens its own hotspot. Join it, then open the [espFace](https://espface.manzari.dev) app, or `http://192.168.4.1/` in a browser.

The panel has two pages:

- **Status**: current state, number of badges flashed, the last badge, a switch to pause, and the log.
- **Settings**: message, speed, animation, blink, moving border, weakest signal to accept, a switch to accept only badges named "LSLED" or "LED Badge Magic", and a button to flash all badges again.

Settings are kept across restarts. The message takes plain ASCII only, up to 120 characters.

### RGB LED

| LED | Meaning |
| --- | --- |
| Breathing green, dim | Scanning for badges |
| Blinking red, fast and bright | Writing to a badge |
| Off | Paused, or the message is empty |

### Serial

The panel is also served on the serial port at 115200 baud, for an espFace client connected over USB. The log is in the panel, it is no longer printed as plain text.

## Troubleshooting

- **The LED stays dark.** The LED is on a different pin. Set `RGB_PINS` to the pin of your board.
- **"write failed at packet 1".** BLE security or a PIN is switched on in the badge menu. Switch it off.
- **"Badge ... is too far away".** Move the badge closer, or lower "Weakest signal to accept" in the settings.
- **The build fails because the sketch is too big.** Choose a partition scheme with a larger app partition.

## Credits and license

The sketch is under the MIT license, see [LICENSE](LICENSE).

The badge protocol and the font come from [fossasia/badgemagic-firmware](https://github.com/fossasia/badgemagic-firmware) and [fossasia/badgemagic-app](https://github.com/fossasia/badgemagic-app). The font table in `main.ino` is taken from badgemagic-app, which is under the Apache License 2.0.
