# Mibo

A pocket-sized virtual pet keychain built around an ESP32-S3 Super Mini, a 1.3" OLED display, and an MPU6050 IMU.

Mibo reacts to movement, taps, and petting with animated eyes (using [FluxGarage RoboEyes](https://github.com/FluxGarage/RoboEyes)) — it gets happy when petted, annoyed when shaken or hit, and falls asleep when left alone.

> **Status:** Work in progress. The firmware is working in Wokwi simulation and the 3D enclosure is ready to print; waiting for the real hardware parts to arrive for physical assembly and testing.

![Mibo case overview](images/case_assembled.png)

## Parts

- **MCU:** ESP32-S3 Super Mini
- **Display:** 1.3" 128x64 SPI OLED (SH1106, 7-pin)
- **IMU:** MPU6050 (GY-521)
- **Touch:** TTP223 capacitive touch module (or direct copper pad on `GPIO 4`)
- **Battery:** 3.7V 602530 450mAh LiPo
- **Switch:** SS12D00G4 slide switch
- **Fasteners:** Internal `M2x4mm` pan-head screws (4x for OLED + up to 5x internal board/switch clamps); screwless snap-fit outer shell

## Wiring (Real Hardware)

The 7-pin SH1106 SPI display lines up with the right header row on the ESP32-S3 Super Mini:

| Signal | ESP32-S3 Pin | Module |
| --- | --- | --- |
| GND | GND | OLED / MPU6050 / TTP223 |
| VCC | 3V3 | OLED / MPU6050 / TTP223 |
| CLK | GPIO 13 | OLED CLK |
| MOSI | GPIO 12 | OLED MOSI |
| RES | GPIO 11 | OLED RST |
| DC | GPIO 10 | OLED DC |
| CS | GPIO 9 | OLED CS |
| SDA | GPIO 1 | MPU6050 SDA |
| SCL | GPIO 2 | MPU6050 SCL |
| TOUCH | GPIO 4 | TTP223 / Touch pad |

## Firmware

Built with PlatformIO (`platformio.ini` has two environments sharing `src/main.cpp`):

```bash
# Build for Wokwi simulation (I2C SSD1306 + pushbutton)
pio run -e wokwi

# Build & flash for real ESP32-S3 Super Mini (SPI SH1106 + capacitive touch)
pio run -e esp32s3_real -t upload
```

## 3D Printable Case

All CAD files live in [`cad/`](cad/):

- [`cad/mibo.FCStd`](cad/mibo.FCStd) — FreeCAD assembly with internal components and both shell halves
- [`cad/stl/mibo_front.stl`](cad/stl/mibo_front.stl) — Front bezel (prints face-down)
- [`cad/stl/mibo_back.stl`](cad/stl/mibo_back.stl) — Back shell with top keychain loop, USB-C cutout, and switch slot (prints back-down)
- [`cad/step/`](cad/step/) — STEP exports

Outer dimensions are **47.0 x 39.9 x 24.5 mm** (47.9 mm tall including the keyring loop). The two halves align with a perimeter lip (0.28 mm tolerance) and lock together with 4 hidden internal snap-fit clips so the exterior stays completely smooth and screw-free, while the OLED and internal modules fasten inside with common `M2x4mm` screws.

| Front & back shells (interior) | Exploded assembly |
| --- | --- |
| ![Front and back shells](images/case_shells.png) | ![Exploded case assembly](images/case_exploded.png) |

## Next Steps

- [ ] Assemble and test on real hardware once parts arrive
- [ ] Tune MPU6050 shake/hit thresholds and touch baseline in real life
- [ ] Design a single carrier PCB (with onboard LiPo charging) to slim down v2

## License

MIT — see [LICENSE](LICENSE).
