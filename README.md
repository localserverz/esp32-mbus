# esp32-mbus Firmware

Wireless M-Bus receiver firmware for an ESP32-C6 with a CC1101 radio. It receives T1 and C1 telegrams at 868.95 MHz, checks and strips the link-layer CRCs, and writes each telegram as one JSON line over USB. It does no meter decoding. Use it with [wmbus2mqtt](https://github.com/localserverz/wmbus2mqtt), which decodes the telegrams with wmbusmeters and publishes them to MQTT, the same split as a Zigbee dongle and zigbee2mqtt.

## Hardware

IMMRMKW ESP32-C6 board with a CC1101 module. Sub-GHz 855-925 MHz Bridge (ESP32-C6 + CC1101), available from [Elecram](https://elecram.com/products/esp32-c6-wifi-zigbee-to-855-925mhz-wireless?variant=52605637099853) and [Tindie](https://www.tindie.com/products/elecram/subghz-855925-mhz-bridge-esp32c6-wifizigbee/). It connects over the C6's native USB-Serial-JTAG and appears as `/dev/ttyACM0` on Linux and as a COM port on Windows.

| CC1101 | SCK | MOSI | MISO | CSN | GDO0 | LED |
|---|---|---|---|---|---|---|
| ESP32-C6 GPIO | 6 | 7 | 2 | 18 | 15 | 19 |

For other ESP32-C6 + CC1101 boards, adjust `RADIO` and `LED_GPIO` in [main/main.c](main/main.c).

## Flash

Flash from Chrome or Edge with the [web installer](https://localserverz.github.io/esp32-mbus/), or download `esp32-mbus-esp32c6.bin` from [Releases](https://github.com/localserverz/esp32-mbus/releases) and flash it with `esptool`:

```sh
pip install esptool
python -m esptool --chip esp32c6 -p /dev/ttyACM0 write-flash 0x0 esp32-mbus-esp32c6.bin
```

## Build from source

Build with the ESP-IDF Docker image, then flash with `esptool`:

```sh
docker run --rm -v "$PWD:/project" -w /project espressif/idf:v5.5.2 idf.py set-target esp32c6 build
cd build && python -m esptool --chip esp32c6 -p /dev/ttyACM0 write-flash @flash_args
```

Run the host unit tests for the frame decoder with:

```sh
docker run --rm -v "$PWD:/project" -w /project alpine:3.22 sh -c "apk add -q gcc musl-dev && sh test/run.sh"
```

## Line protocol

The firmware writes one JSON object per line at 115200 baud:

```json
{"type":"hello","fw":"0.1.0","radio":"cc1101","radio_ok":true,"partnum":0,"version":20,"freq_hz":868950000}
{"type":"frame","mode":"T1","format":"A","rssi":-71,"hex":"2944685078563412..."}
{"type":"stats","ok":1024,"crc_err":254,"dec_err":563,"overflow":0,"timeout":0,"dropped":0,"uptime_s":840}
```

- `hex` starts at the L-field and has the link-layer CRCs removed.
- `stats` is sent every 60 s. `dropped` counts frames lost while nothing was reading the port.
- Send `{"cmd":"hello"}` to get the `hello` line again.

Lines that are not JSON are ESP-IDF log output.

## License

GPL-3.0-or-later, see [LICENSE](LICENSE). The radio code is ported from [SzczepanLeon/esphome-components](https://github.com/SzczepanLeon/esphome-components) and [wmbusmeters](https://github.com/wmbusmeters/wmbusmeters).
