# NTU MDP Autonomous Robot

Fully autonomous maze-navigating robot built for the NTU CZ3004 Multi-Disciplinary Project. The robot explores a 10×10 grid maze, identifies image targets, and returns via the fastest path — all without human intervention.

**My role:** STM32 firmware (embedded C, FreeRTOS) + sensor fusion layer. The broader team included an Android controller, a Raspberry Pi coordinator, and an image recognition module.

---

## Demo

> *(Add your video link here — a 30-second clip of the robot navigating the maze is worth more than any description)*

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    Raspberry Pi 4                           │
│  Path planning (A*)  ·  Image recognition  ·  WiFi bridge  │
└───────────────────────────┬─────────────────────────────────┘
                            │ UART (DMA)
┌───────────────────────────▼─────────────────────────────────┐
│                    STM32F4 (this repo)                      │
│                                                             │
│  FreeRTOS — 9 concurrent tasks                              │
│                                                             │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────────┐   │
│  │MotorTask │ │GyroTask  │ │UltraTask │ │ EncoderTask  │   │
│  │ PWM+PID  │ │ICM20948  │ │ HC-SR04  │ │ ×2 TIM2/TIM5 │  │
│  └──────────┘ └──────────┘ └──────────┘ └──────────────┘   │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────────┐   │
│  │  IRTask  │ │ OLEDTask │ │ CommTask │ │ DefaultTask  │   │
│  │ Sharp GP2│ │  SSD1306 │ │UART+DMA  │ │              │   │
│  └──────────┘ └──────────┘ └──────────┘ └──────────────┘   │
└─────────────────────────────────────────────────────────────┘
                            │ I2C / GPIO / ADC
┌───────────────────────────▼─────────────────────────────────┐
│  Sensors & Actuators                                        │
│  ICM20948 (9-DOF IMU)  ·  HC-SR04 (ultrasonic, front)      │
│  Sharp GP2Y (IR, ×2 sides)  ·  Quadrature encoders ×2      │
│  TB6612FNG motor driver  ·  MG996R servo (camera pan)      │
└─────────────────────────────────────────────────────────────┘
```

---

## Firmware Highlights

### Sensor Fusion
- **ICM20948 IMU** (±500 dps gyro, ±4g accel) polled at 100 Hz over I2C
- Complementary filter on gyro z-axis for heading estimation
- Dual quadrature encoders (480 CPR, TIM2/TIM5) for odometry at 100 Hz
- HC-SR04 ultrasonic with 5-sample median filter (`US_MEDIAN_WINDOW = 5`) for obstacle detection
- Sharp GP2Y IR sensors for wall-following and precise alignment

### Motion Control
- PID controller for straight-line distance (`Motion_Move_Distance`)
- Gyro-corrected point turns (`Motion_Turn_Angle`) for precise 90° headings
- Arc turns (`Motion_Turn_Angle_Arc`) for smooth curved manoeuvres
- Approach and park sequences for image target alignment

### Inter-task Communication
- FreeRTOS message queue (`motor_cmd_queue`, depth 10) decouples command parsing from execution
- DMA-buffered UART3 receive for zero-CPU-load RPi ↔ STM32 messaging
- CMSIS-RTOS2 task priorities tuned to prevent gyro starvation under heavy motor load

---

## Hardware

| Component | Part | Notes |
|---|---|---|
| MCU | STM32F446RE (Nucleo-64) | 180 MHz Cortex-M4, FPU |
| IMU | ICM20948 | 9-DOF, I2C, ±500 dps |
| Ultrasonic | HC-SR04 | TIM12 input capture |
| IR distance | Sharp GP2Y0A21 ×2 | ADC1, 10–80 cm |
| Encoders | Magnetic quadrature ×2 | TIM2 (left), TIM5 (right) |
| Motor driver | TB6612FNG | TIM1, TIM3, TIM4 PWM |
| Servo | MG996R | TIM1 CH1, camera pan |
| Display | SSD1306 OLED | I2C2, debug output |

---

## Repo Structure

```
mdp-autonomous-robot/
├── Core/
│   ├── Src/
│   │   ├── main.c          # FreeRTOS task init + sensor task bodies
│   │   ├── motion.c        # PID, arc turns, distance control
│   │   ├── ICM20948.c      # IMU driver
│   │   └── app_parser.c    # UART command parser (RPi ↔ STM32 protocol)
│   └── Inc/
├── README.md
└── .gitignore
```

---

## Build

Developed in STM32CubeIDE. Open the `.ioc` file to regenerate HAL configuration.

```bash
# Or via arm-none-eabi-gcc:
make -C build all
```

---

## Related Projects

- [ekf-sensor-fusion](https://github.com/AdvaithK500/ekf-sensor-fusion) — Python EKF that simulates this robot's exact sensor suite
- [time-series-classifier](https://github.com/AdvaithK500/time-series-classifier) — On-device activity recognition using the same IMU data format
