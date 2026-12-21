# ESP32 tank level and pump controller (VL53L1X)

Arduino firmware for an ESP32 that measures the water level in a tank with a VL53L1X time-of-flight sensor and switches a pump, by itself or on MQTT commands. It is built on [esp-framework](https://github.com/ulijoergens/esp-framework) (the `WebUI` library: Wi-Fi setup with a fallback access point, settings, MQTT, OTA updates, web pages).

One firmware covers three roles, chosen on the **Thresholds** page:
- **level sensor**: measures the tank and publishes level and volume;
- **pump controller with its own sensor** (trigger "TOF"): switches the pump from its own measurement;
- **pump controller without a sensor** (trigger "MQTT"): switches the pump from another device's published volume.

## Features

- VL53L1X in long-distance mode on I2C, one measurement per second, a 15-sample moving average; distance → volume from the "full" and "empty" distances and the tank volume (litres).
- **Automatic mode**: the pump goes off when the volume falls below the *suspend* threshold and on again above the *resume* threshold.
- **Dry-run guards**: in automatic mode the pump is switched off when the sensor gives no valid level for 30 s, or when the trigger device's data is older than 5 minutes. Invalid averages are published as read errors, so consumers skip them.
- Sensor recovery: a sensor that stops answering is restarted, optionally through its XSHUT pin (any free output GPIO, a setting), and a stuck I2C bus is cleared.
- Web pages: **Pump** (level, volume, pump switch, automatic mode) and **Thresholds**, plus the esp-framework pages for settings, Wi-Fi, MQTT and firmware updates. The pump relay is on GPIO 33 (active low).

## MQTT

`<id>` is the device's MQTT id from its settings.

| Topic | Direction | Payload |
|---|---|---|
| `actors/<id>-0/status` | from the device | `{'pump':'ON' or 'OFF', 'rawlevel':<cm>, 'level':<cm>, 'vol':<l>, 'automatic':'ON' or 'OFF', 'readerror':<n>, ...}` |
| `actors/<id>-0/switch` | to the device | `{"n": <channel>, "v": <0 or 1>, "t": <auto-off seconds>}` |
| `actors/<id>-0/automatic` | to the device | `1` or `0`: automatic mode |
| `actors/<trigger device>-0/status` | read by a pump controller without sensor | the level sensor's status above (`vol` is used) |

The device publishes only while publishing is enabled, which esp-framework takes from a retained message on `node/<id>-0/config`, for example `{"web":"on","sleep":0,"period":1000,"pactive":1,"setup":"off"}`.

## Building

arduino-cli needs the folder to have the same name as the sketch, so clone it as `ESP32VL53L1XTOF`:

```sh
git clone https://github.com/ulijoergens/esp32tanklevelcontrollervl53l1x ESP32VL53L1XTOF
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs ESP32VL53L1XTOF
```

Libraries: esp-framework (as `WebUI`, including `WebUI_i2c`), ArduinoMqtt, ArduinoJson, StreamUtils, Pololu VL53L1X (1.3.x), ESPAsyncWebServer with AsyncTCP, NTPClient, ESP32Time.

## License
For open source projects, say how it is licensed.

## Project status
If you have run out of energy or time for your project, put a note at the top of the README saying that development has slowed down or stopped completely. Someone may choose to fork your project or volunteer to step in as a maintainer or owner, allowing your project to keep going. You can also make an explicit request for maintainers.

## License

Free for **non-commercial** use; **commercial use needs the author's permission**. Code: PolyForm Noncommercial 1.0.0, documentation: CC BY-NC-SA 4.0; parts of the sketch come from the ArduinoMqtt example (MIT). See [LICENSE.md](LICENSE.md).
