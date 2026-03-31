# NTU MDP Autonomous Robot

Fully autonomous maze-navigating robot (NTU CZ3004 Multi-Disciplinary Project). The robot explores a 10×10 grid, identifies image targets, computes the fastest return path, and executes it without human intervention.

**My scope:** Complete STM32F4 firmware (embedded C, FreeRTOS) + Python vision and REST API layer. The broader team built an Android controller, Raspberry Pi path-planning coordinator, and image recognition module.

---

## Demo

> Add a 30-second video here — maze run or alignment sequence

---

## System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│  Raspberry Pi 4  (coordinator)                                   │
│  A* path planning  ·  Image recognition  ·  WiFi bridge          │
└──────────────────┬───────────────────────────────────────────────┘
                   │ UART3 @ 115200 baud, DMA-buffered
                   │ 10-byte framed protocol (docs/uart_protocol.md)
┌──────────────────▼───────────────────────────────────────────────┐
│  STM32F446RE — FreeRTOS, 9 concurrent tasks                      │
│                                                                  │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────────────┐    │
│  │MotorTask │ │ GyroTask │ │UltraTask │ │ EncoderTask ×2   │    │
│  │ PWM+PID  │ │ ICM20948 │ │ HC-SR04  │ │ TIM2(L) TIM5(R)  │    │
│  └──────────┘ └──────────┘ └──────────┘ └──────────────────┘    │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐                         │
│  │  IRTask  │ │ CommTask │ │ OLEDTask │                         │
│  │  GP2Y0A  │ │ UART+DMA │ │  SSD1306 │                         │
│  └──────────┘ └──────────┘ └──────────┘                         │
└──────────────────────────────────────────────────────────────────┘
             │ I2C / ADC / TIM input capture / GPIO
┌────────────▼─────────────────────────────────────────────────────┐
│  ICM20948 (9-DOF)  HC-SR04 (front)  GP2Y0A21 (×2 sides)         │
│  Quadrature encoders ×2  TB6612FNG motor driver  MG996R servo    │
└──────────────────────────────────────────────────────────────────┘
             │ Camera + serial (optional)
┌────────────▼─────────────────────────────────────────────────────┐
│  Python: OpenCV obstacle detection  ·  Flask REST API            │
└──────────────────────────────────────────────────────────────────┘
```

---

## Hardware

| Component | Part | Spec |
|---|---|---|
| MCU | STM32F446RE (Nucleo-64) | 180 MHz Cortex-M4F |
| IMU | ICM20948 | 9-DOF, I2C, ±500 dps gyro, AK09916 mag |
| Ultrasonic | HC-SR04 | TIM12 input capture, 5-sample median filter |
| IR distance | Sharp GP2Y0A21YK0F ×2 | ADC1, 10–80 cm |
| Encoders | Magnetic quadrature ×2 | TIM2 (L), TIM5 (R), 480 CPR |
| Motor driver | TB6612FNG | TIM1, TIM3, TIM4 PWM |
| Servo | MG996R | TIM1 CH1, camera pan |
| Display | SSD1306 OLED | I2C2, debug |

---

## Firmware Engineering Highlights

### 1. Motor EMI protection on I2C (`ICM20948.c`)
Motor switching noise corrupts the I2C bus during high-current bursts. `readGyroscope_Z` silently falls back to `last_valid_gyroZ` on `HAL_ERROR` rather than returning garbage or halting the task. Without this, the robot veers on every hard acceleration.

```c
if (status != HAL_OK) {
    *gyroZ = last_valid_gyroZ;   // use last good physics, ignore EMI
    return;
}
```

### 2. Complementary filter + optional magnetometer fusion (`ICM20948.c`)
Yaw is integrated from the gyro at 100 Hz and optionally fused with the AK09916 magnetometer (α = 0.995). Yaw wrapping uses `while` loops — not `if` — so large noise spikes are continuously folded back into [-180, 180] rather than saturating:

```c
#define ALPHA 0.995f
float fusedYaw = ALPHA * s_integratedYaw + (1.0f - ALPHA) * s_lastMagYaw;
while (fusedYaw > 180.0f)  fusedYaw -= 360.0f;
while (fusedYaw < -180.0f) fusedYaw += 360.0f;
```

### 3. Log-log LUT interpolation for Sharp IR (`adc_utils.c`)
The GP2Y0A21 has a power-law V→d response. Linear interpolation gives ~15% distance error. Interpolating in log(V)→log(d) space across 6 calibrated anchors roughly halves that error:

```c
float t   = (lv - lv0) / (lv1 - lv0);     // fractional position in log-V
float ld  = ld0 + t * (ld1 - ld0);         // log-log interpolation
float d   = expf(ld);                       // back to cm
```

### 4. VDDA compensation via VREFINT (`adc_utils.c`)
ADC readings depend on supply voltage. We read the STM32F4's factory-calibrated VREFINT value (stored at `0x1FFF7A2A`) to compute actual VDDA at runtime — compensating for rail droop when the motor draws surge current:

```c
float vdda = VREFINT_CAL_VREF * ((float)vrefint_cal / (float)vref_raw);
```

### 5. Derivative-on-measurement PID with anti-windup (`pid.c`)
Two standard PID pitfalls both corrected: derivative uses the measurement delta (not error delta) to prevent setpoint kick; anti-windup only integrates when output is not saturated:

```c
float derivative = -(current_value - pid->last_measurement) / dt;  // no kick
if (output > max)       output = max;
else if (output < min)  output = min;
else                    pid->integral_error += error * dt;          // no windup
```

### 6. UART frame guard + automatic resync (`app_parser.c`)
Every 10-byte frame is validated on byte 0 and byte 9. On mismatch the parser sends NACK and calls `UART_Resync()` to flush the DMA receive buffer — one corrupted frame cannot desynchronise the entire receive stream.

### 7. 500-sample gyro bias calibration (`ICM20948.c`)
`IMU_CalibrateGyroZ()` averages 500 readings at 2 ms intervals (1 full second) to estimate in-run bias, then zeroes all integrated yaw state. Called once on startup before any movement.

---

## Python Vision Layer

Real-time obstacle detection using OpenCV background subtraction. Generates motor commands matching the 10-byte UART protocol and sends them to the STM32 via serial.

```bash
cd vision && pip install -r requirements.txt

python obstacle_detector.py                           # webcam, display only
python obstacle_detector.py --port COM5               # webcam + STM32 serial
python obstacle_detector.py --source maze.mp4 --port /dev/ttyUSB0
```

Detection zones divide the frame into left/centre/right thirds:

| Zone | Threshold | Action |
|---|---|---|
| NEAR | Largest contour > 25% of frame | HALT |
| MEDIUM | > 10% | Slow + steer away from obstacle side |
| FAR | > 3% | Warn only, forward normal |
| CLEAR | < 3% | Forward normal |

---

## REST API

Flask server wrapping the UART protocol for network control:

```bash
cd api && pip install -r requirements.txt
python api_server.py --port COM5 --host 0.0.0.0
```

| Method | Endpoint | Payload |
|---|---|---|
| POST | `/move` | `{ "direction": "fwd\|bwd\|left\|right\|halt", "arg": 90 }` |
| POST | `/halt` | — |
| GET | `/sensors` | Returns yaw (deg) + ultrasonic distance (cm) |
| GET | `/status` | Motor busy flag |
| POST | `/calibrate` | Trigger gyro recalibration |

---

## UART Protocol

Full 10-byte frame specification → [`docs/uart_protocol.md`](docs/uart_protocol.md)

---

## Repo Structure

```
mdp-autonomous-robot/
├── Core/Src/
│   ├── main.c          # FreeRTOS task init + 9 sensor tasks
│   ├── motion.c        # PID, arc turns, distance control
│   ├── ICM20948.c      # IMU driver (complementary filter + mag fusion)
│   ├── adc_utils.c     # IR sensor + VDDA calibration
│   ├── app_parser.c    # UART frame parser + command router
│   └── pid.c           # Anti-windup PID controller
├── vision/
│   ├── obstacle_detector.py
│   └── requirements.txt
├── api/
│   ├── api_server.py
│   └── requirements.txt
├── docs/
│   └── uart_protocol.md
└── README.md
```

---

## Related Projects

- [ekf-sensor-fusion](https://github.com/AdvaithK500/ekf-sensor-fusion) — Python EKF simulating this robot's exact sensor suite
- [time-series-classifier](https://github.com/AdvaithK500/time-series-classifier) — On-device activity recognition using the same IMU data format
