# R27 — AI ball-and-beam control

[Türkçe](README_TR.md) · [Licenses](LICENSING.md)

An ESP32 controls a servo-driven beam to balance a 27 mm ball at 125 mm. A small neural network learned the commands of a predictive PID controller on a Jetson Nano. The team also tested a Sugeno fuzzy controller.

**All 20 field runs reached ±5 mm within 5 seconds. Only 3 met the final holding criterion.** The model reproduced PID commands closely, but the physical system often drifted out of the narrow band.

[Dataset · CC BY 4.0](https://www.kaggle.com/datasets/eypdurmu/ogrenen-top-kiris-dengeleyici-r27) · [Kaggle notebook · v1](https://www.kaggle.com/code/eypdurmu/r27-top-kiris-pid-mlp-ve-bulanik-mantik) · [GitHub](https://github.com/eyupdrms/ai-ball-beam-control)

## Offline inference

Use Python 3.10 or later from the repository root. The inference code uses the standard library. This example prints the predicted pulse offset in µs for zero error, velocity and integral.
```sh
cd python
python -c "from control import MLP; print(MLP('Model_R27_V3_Backlash6_Pilot/weights.json')(0, 0, 0))"
cd ..
```
[Python controllers](python/) include the pilot logic and trained parameters. [Firmware](firmware/ESP32_R27/) contains the field sketch, controller and embedded weights. Use the linked notebook for the original analysis and the dataset for session logs and training scripts.

## Hardware and build

<img src="docs/rig.jpg" width="420" alt="R27 test rig">

```mermaid
flowchart TD
    A[VL53L0X] -->|I2C| B[Calibrated position]
    B --> C[Error, velocity, integral]
    C --> D[ESP32 MLP]
    D --> E[Pulse compensation]
    E -->|PWM| F[Servo and beam]
    F --> G[Ball position]
    G --> A
```

The Jetson Nano handled pilot control and logging over serial. The field firmware uses the same model parameters in [Weights.h](firmware/ESP32_R27/Weights.h).

The VL53L0X measures distance along the beam over I²C. The ESP32 interpolates the rig calibration, estimates velocity and drives the servo with a 20 ms PWM period. In field trials the ESP32 closed the loop locally. The camera supplied observations only.

For the ESP32 Dev Module, the sketch assigns SDA to GPIO 21, SCL to GPIO 22 and servo signal to GPIO 18. The servo used a separate 6 V supply. Verify common ground, sensor board voltage compatibility and mechanical travel before energizing the servo. The calibration and pulse limits are specific to this rig.

**The ESP32 firmware was not rebuilt for this release.** The commands below are for local builds.
```sh
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.12 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install VL53L0X@1.3.1
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/ESP32_R27
```
After flashing the sketch to a compatible test board, open a serial terminal at 115200 baud with newline termination. With servo power disconnected, check sensor readings. The target corresponds to 169 mm raw distance on this rig. In idle mode, send `M,0,0,0` to inspect the model decision without motion.

On a verified rig, `LOCAL` starts the local loop with a valid sensor reading. `STOP` requests neutral braking followed by signal shutdown. Keep an independent power cutoff accessible. The firmware monitors sensor freshness and command timing. A valid distance can also come from an empty beam.

## Control methods

- **PID** uses error e = 125 − x in mm, velocity v in mm/s (positive away from the sensor) and integral J in mm·s. The gains are Kp = 0.33, Ki = 0.012 and Kd = 0.13 before velocity-dependent derivative scaling. The teacher predicts motion over 0.23 s and reduces the prediction horizon to account for derivative action. It limits J to ±24 and blocks accumulation into saturation.
- **MLP** standardizes e, v and J using training statistics. Eight ReLU units feed one linear output, giving 41 parameters. The label is the PID pulse request before clipping minus the session’s logical neutral. Training used 2,503 samples, validation 644 and testing 353, split by session. The ESP32 adds the offset to 1466 µs, clips to 1458–1482 µs and rounds. It then applies 7 µs backlash compensation and center hold at 1470 µs.
- **Fuzzy control** combines negative, zero and positive memberships for error and velocity using nine fixed Sugeno rules. V2 tuned the input scales and gain against PID data. V3 blends back toward the original controller near the target at low speed.

## Results

The held-out command MAE was **0.05483 µs**. Of the 353 test samples, 352 were above 130 mm. This result mainly describes the side farther from the sensor. Python and the ESP32 agreed on all ten rounded virtual pulses. This checks the inference path before mechanical compensation. [Parity data](results/parity.csv)

Jetson pilots on 24 December 2026, mean ± sample standard deviation.

| Controller | Runs | Position MAE (mm) | Time within ±5 mm (%) |
|---|---:|---:|---:|
| PID | 7 | 10.64 ± 1.44 | 37.95 ± 5.74 |
| MLP | 6 | 12.03 ± 2.65 | 36.42 ± 7.73 |
| Initial fuzzy | 7 | 30.53 ± 18.51 | 17.38 ± 29.66 |

The pilots used different starting conditions. They cannot establish a ranking.

On 27 December 2026, the local MLP ran ten trials from each nominal start (100 and 150 mm). The 20 runs yielded 12,215 valid active samples. Mean per-run position MAE over the first 20 s was 9.19 ± 3.40 mm. Success required at least 5 cumulative seconds in band during the final 10 s of each run. The original ±5 mm criterion gave 3/20 successes. Widening the band to ±10 mm on the same records gave 16/20. Three later development trials are excluded.

[Per-run results](results/field.csv) · [Summary](results/summary.csv). The `10_to_20` columns use a fixed window from 10 to 20 s. The primary result uses each run’s own final 10 s.

## Contributors

- **Eyüp Durmuş** — control software, Jetson–ESP32 communication, training, deployment, experiments and analysis.
- **Nevzat Caner Göksu** — mechanical design, fabrication and rig construction.
- **Mustafa Erdinç** — hardware selection, electronics, electromechanical components and assembly.

## Licenses

Original source code is licensed under [MIT](LICENSE). Documentation, the photo, model parameters and experimental results are licensed under [CC BY 4.0](LICENSE-CC-BY-4.0.txt). [Scope and attribution](LICENSING.md)
