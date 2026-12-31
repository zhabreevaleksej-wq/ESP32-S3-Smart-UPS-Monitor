# ESP32-S3 Smart UPS Monitor

A local monitoring system for a router and ONU backup supply. In the 3S configuration, a separate ESP32-C3 measures battery taps and sends them to the ESP32-S3 over Wi-Fi.

**v3.11 Wi-Fi Battery Monitor** · [Українська](README.md) · [3S wiring](docs/WIRING_3S_C3.md) · [Getting started](docs/GETTING_STARTED.md) · [Safety](docs/SAFETY.md)

![UPS dashboard v3.11](docs/images/dashboard-v3.11.webp)

The screenshot is from the working bench. Its channel heading still says B1–B6. The 3.11 interface displays B1–B3.

## Features

- Three cell voltages, pack voltage, imbalance and an estimated state of charge.
- INA226 bus voltage, load current and power.
- Adapter presence sensing on GPIO10, event journal, measurement history and analytics.
- Local web dashboard, Telegram notifications and OTA for both controllers.
- C3 exposes cumulative tap voltages at /api/cells. S3 rejects unavailable, stale or invalid readings.

## Wiring

Connect the adapter to UPS IN, the battery to BAT and loads to OUT. INA226 and the load converters are on the OUT side. A separate LM2596 powers C3 from the battery. B1, B2 and B3 connect through individual dividers to C3. **Do not externally connect battery B− to UPS OUT−.** See the [wiring guide](docs/WIRING_3S_C3.md) for connections and precautions.

## Why the UPS module changed

I observed occasional S3 resets during transfer with the YX850. I also found an unwanted voltage on the battery line, which raised concerns about uncontrolled charging. After I installed the 3S / 36 W DC UPS, the S3 stayed running in the observed transfer and charging stopped near 4.20 V per cell in the reported test. Independent cell protection remains unverified.

The S3 provides the dashboard, logging and notifications. A battery-side C3 measures the taps and sends them over Wi-Fi, avoiding a direct connection between battery negative and OUT− through the S3 ground. The [transition record](docs/UPS_MODULE_TRANSITION.md) documents the removed resistors, observations and limitations. See [project history](HISTORY.md).

## Build and upload

Copy include/secrets.example.h to include/secrets.h for S3. Set Wi-Fi, OTA, Telegram, the C3 URL and its Wi-Fi MAC. Open firmware/esp32-c3 as a separate PlatformIO project and copy its include/config.example.h to include/config.h. Enable ADC only after checking the wiring. Keep credentials out of Git.

~~~sh
pio run -e esp32s3
pio run -d firmware/esp32-c3 -e usb
~~~

Use Upload in each project for OTA after initial setup. See the [setup guide](docs/GETTING_STARTED.md).

## Safety

This is an experimental monitor. Observed charge termination near 4.20 V per cell does not establish independent cell protection. Use a compatible charger, independent hardware protection and a fuse. Read [SAFETY](docs/SAFETY.md) before wiring.

[Changelog](CHANGELOG.md) · [Release notes](RELEASE_NOTES_v3.11.md) · [History](HISTORY.md) · [MIT license](LICENSE)

Older v3.9 reports describe the previous YX850 bench.
