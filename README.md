# esp32-zwift-bridge

ESP32 firmware that combines several Bluetooth fitness sensors into a single device for Zwift on Apple TV,
including Zwift virtual shifting.

## Purpose

Zwift on Apple TV supports only two Bluetooth devices at a time. Setups that combine, for example, a smart trainer,
a separate power meter, a heart rate strap and a Zwift Click exceed that limit.

This firmware presents itself as one Bluetooth trainer, "BLE Bridge". It connects to the individual sensors,
combines their data, and passes Zwift's commands on to the trainer. The Zwift Click connects to the Apple TV directly
and uses the second slot.

```
 Trainer ──────(resistance, virtual shifting)──┐
 Power meter ──(power, cadence)────────────────┼──► ESP32 "BLE Bridge" ──► Apple TV / Zwift
 HR strap ─────(heart rate)────────────────────┘                              ▲
 Zwift Click ─────────────────────────────────────────────────────────────────┘ (direct)
```

## Project status

- Hobby project, developed with AI assistance (Claude Code). Tested on the hardware listed below only.
- The project is considered feature-complete and will receive few or no updates. This is intentional: it only
  uses standard Bluetooth services (FTMS, Cycling Power, Heart Rate) and relays the Zwift trainer service without
  interpreting it, so there is little that can go out of date. A lack of recent commits does not mean the project
  is abandoned or broken.
- No support is provided. Issues and pull requests may not be answered.
- Intended for users with technical background, or with an AI coding assistant to adapt it.
  The source code comments document the design decisions for that purpose.
- Not affiliated with Zwift, Wahoo, Rotor, Amazfit or Apple. All product names are trademarks of their respective owners.

## Comparison with qdomyos-zwift

[qdomyos-zwift](https://github.com/cagnulein/qdomyos-zwift) by Roberto Viola (cagnulein) is a comprehensive app for
phones, tablets and computers, with support for hundreds of trainers, treadmills and bikes. For most setups it is
the more capable solution.

This project has a narrower scope:

| | esp32-zwift-bridge |
|---|---|
| scope | combine standard BLE sensors into one device to work around the Apple TV limit |
| data handling | pass-through wherever possible. Only cadence is derived (from crank revolution data), because Zwift requires it in the FTMS data |
| runtime | standalone ESP32 board, no phone or computer needed during the ride |
| size | about 600 lines of code |
| maintenance | feature-complete; designed to keep working without updates |

## Tested hardware

| role | device |
|---|---|
| bridge | ESP32 dev board (ESP32-D0WD-V3, CP2102 USB-UART), powered by a USB adapter |
| app | Zwift on Apple TV |
| resistance, virtual shifting | Wahoo KICKR CORE (v1), current firmware (FTMS and Zwift trainer service) |
| power, cadence | Rotor INspider |
| heart rate | Amazfit Helio Strap |
| shifting | Zwift Click, paired with the Apple TV directly |

Other hardware requires adjustments. Devices are likely to work if they provide the same standard services:

- trainer: Fitness Machine Service (FTMS);
- virtual shifting: the trainer must expose the Zwift trainer service `00000001-19CA-4651-86E5-FA29DCDD09D1`;
- power meter: Cycling Power Service, with crank revolution data for cadence;
- heart rate: Heart Rate Service.

Other ESP32 variants (S3, C3, …) and other apps have not been tested.

## Functionality

- **Resistance:** FTMS control point commands (simulation, ERG, …) are forwarded to the trainer unchanged.
- **Virtual shifting:** the Zwift trainer service is relayed byte for byte between Zwift and the trainer.
- **Power, cadence, heart rate:** Zwift on Apple TV reads power and cadence only from FTMS Indoor Bike Data, so the
  bridge generates Indoor Bike Data every 500 ms. It contains:
  - speed from the trainer;
  - power from the power meter, unchanged;
  - cadence derived from the power meter's crank revolution data;
  - heart rate from the strap.

  Heart rate is also exposed as a standard Heart Rate Service. If a sensor stops sending, its values are reported as 0
  after 3 s. Cadence is updated with every crank revolution and drops to 0 3 s after the last one.
- **Source selection:** each attribute is assigned to a device by name. For example, power can be taken from the trainer instead.

### Recovery

- Sensors that disconnect or go to sleep are reconnected automatically when they advertise again. Start-up order does not matter.
- Advertising restarts after every disconnect, so Zwift can reconnect at any time.
- After a trainer reconnect, the bridge sends FTMS "request control" and Zwift's last command again. It also replays
  the shifting handshake with the last gear. If the trainer rejects a command with "control not permitted", the
  bridge requests control again and repeats the command once.
- A watchdog restarts the ESP32 if the main loop stalls for 30 s.

## Setup

1. Install [PlatformIO](https://platformio.org/install/cli), e.g. `pip install platformio`.
2. Set the device names in `src/config.h`. A device matches if its Bluetooth name contains the configured text (case-insensitive):
   ```c
   #define BRIDGE_NAME      "BLE Bridge"   // name shown in Zwift
   #define RESISTANCE_NAME  "KICKR CORE"   // trainer controlled by Zwift
   #define POWER_NAME       "INSPIDER"     // power meter or trainer
   #define CADENCE_NAME     "INSPIDER"     // power meter (crank data) or trainer
   #define HR_NAME          "Helio"        // heart rate strap
   ```
   See [Device name matching](#device-name-matching) for details.
3. Connect the ESP32 by USB and run `pio run -t upload`.
4. Disconnect the sensors from other apps (e.g. phone apps, Zwift Companion). Many sensors accept only one connection.
5. In Zwift, select **BLE Bridge** for Power Source, Cadence, Controllable and Heart Rate. Pair the Zwift Click as usual.

The bridge starts advertising once the trainer is connected, because Zwift reads the trainer's features when pairing.

## Device name matching

- A device matches if its advertised Bluetooth name **contains** the configured text, ignoring case.
  `"KICKR CORE"` matches `KICKR CORE 1A2B`.
- While a sensor is missing, the bridge scans and connects to the **first** matching device it sees.
- After connecting, the bridge checks for the required service: FTMS for resistance, Cycling Power or FTMS for power
  and cadence, Heart Rate for heart rate. A device without it is disconnected and ignored until the next restart.
  Scanning then continues.
- The same name can be used for several attributes. That device is then connected once and provides all of them.
- The log lists every device name seen while scanning, so the exact names can be looked up.

**Possible conflicts:**

- Several devices with similar names in range, e.g. a second trainer in the same room, or one device that advertises
  under several names. Whichever matches first is used, and that can be the wrong one.
- To avoid this, use a more specific name, such as the full name including the serial suffix (`"KICKR CORE 1A2B"`).
- A sensor that is still connected to another app or device usually stops advertising, so the bridge cannot find it.

## Status LED (GPIO 2)

| LED | state |
|---|---|
| off | no sensor connected |
| 1–3 short blinks every 2 s | number of connected sensors |
| on | all sensors and Zwift connected |

The pin is set by `LED_PIN` in `src/main.cpp`.

## Troubleshooting

`pio device monitor` (115200 baud) shows the log. On most dev boards, opening the serial port resets the ESP32. The log contains:

- all Bluetooth device names seen while scanning;
- connections and disconnections;
- all commands between Zwift and the trainer;
- a status line every 10 s:
  ```
  [status] zwift on | 82 W  54.0 rpm  106 bpm | KICKR CORE on 10 | INSPIDER on 9 | Helio on 10
  ```
  This lists the values sent to Zwift, then for each sensor its connection state and the number of packets received in the last 10 s.

## Known limitations

- The Zwift Click is not relayed through the bridge. It uses Zwift's own controller handshake (encrypted on older
  firmware, with an unlock step on the Click v2), which is designed for a direct connection to Zwift. It has to be
  paired with the Apple TV directly and takes the second Bluetooth slot, so no further device can be added.
- Virtual shifting works only if the trainer itself supports Zwift virtual shifting (Zwift trainer service). The
  bridge relays that service; it does not implement gearing of its own.
- Only one Zwift device can connect to the bridge at a time.

## Credits and references

No code was copied from other projects.

- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0): BLE stack. It is downloaded by PlatformIO and not included in this repository.
- Bluetooth SIG specifications: Fitness Machine Service, Cycling Power Service, Heart Rate Service.
- Zwift trainer service UUIDs and characteristic roles were taken from
  [BikeControl](https://github.com/OpenBikeControl/bikecontrol) and [zwiftplay](https://github.com/ajchellew/zwiftplay),
  and verified on the trainer. The protocol is relayed, not decoded.
- [qdomyos-zwift](https://github.com/cagnulein/qdomyos-zwift) (GPL-3.0): referenced for comparison only.

## License

[PolyForm Noncommercial 1.0.0](LICENSE.md). Free for non-commercial use. Commercial use requires explicit
permission from the author; contact via a GitHub issue.

Compiled firmware also contains NimBLE-Arduino (Apache-2.0) and the Arduino-ESP32 core / ESP-IDF, each under its own license.
