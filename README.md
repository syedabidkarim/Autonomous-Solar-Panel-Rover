# Autonomous Solar Panel Efficiency Rover

An embedded robotics and renewable-energy prototype built around an **Arduino UNO** that maximizes photovoltaic energy capture through autonomous light-seeking navigation, solar panel elevation tracking, automated surface wiper cleaning, and real-time electrical power telemetry.

## Key Features
- **Four-Quadrant LDR Light Sensing:** Uses a physical light-divider with four Light Dependent Resistors (`A0`–`A3`) and 4-sample smoothing to detect directional illumination imbalances across the chassis and panel elevation.
- **Anti-Hunting Autonomous Positioning:** Translates forward/backward and pivots toward stronger illumination via an **L298N** motor driver (`14%` trigger threshold with hysteresis lockout), then halts the chassis for a `15s` stabilization window while the tilt servo optimizes panel angle.
- **Fast Proportional Panel Tilt Control:** Driven by a **TowerPro S3003** servo (`D6`) operating safely between `40°` and `140°` with dynamic step sizing (`8°` fast step / `3°` fine step) and a deadband guard to prevent servo buzz and stall current.
- **Automated Surface Cleaning:** Uses an **SG90** micro servo (`D12`) driving a wiper arm (`0°` to `155°`) to clear dust accumulation without overlapping chassis or tilt motor current.
- **Real-Time Electrical Telemetry:** Measures solar panel voltage, current, and power (`mW`) via an **INA219** sensor (`A4`/`A5` I2C), cycling live values every `2s` on a **TM1637** 4-digit LED display.
- **Bluetooth Manual Override:** Controlled via a **JDY-31** Bluetooth module (`D10`/`D11`) supporting manual driving (`F/B/L/R/S`) and remote wiper activation (`Z`/`C`), automatically returning to autonomous mode after `3.5s` of inactivity.

## Hardware & Pinout
| Component | Arduino UNO Pin | Function |
| :--- | :--- | :--- |
| L298N (`IN1`–`IN4`) | `D8`, `D7`, `D5`, `D4` | Differential DC motor drive |
| TowerPro S3003 Servo | `D6` | Solar panel elevation tilt actuation |
| SG90 Micro Servo | `D12` | Automated surface cleaning wiper |
| JDY-31 Bluetooth | `D10` (RX), `D11` (TX), `D2` (EN) | Wireless manual override & wiper trigger |
| TM1637 Display | `D9` (CLK), `D13` (DIO) | Cycles Voltage (`V×100`), Current (`mA`), Power (`mW`) |
| 4× LDR Quadrant Array | `A0` (BL), `A1` (BR), `A2` (TR), `A3` (TL) | Directional light sensing (`10kΩ` voltage dividers) |
| INA219 Power Sensor | `A4` (SDA), `A5` (SCL) | Solar panel voltage, current, and power monitoring |

## Repository Contents
- `Autonomous-Solar-Panel-Rover-ArduinoCode.ino` — Complete non-blocking Arduino state-machine firmware.
- `LDR arrangement--Voltage divider.png` — Four-quadrant LDR sensor layout and voltage-divider schematic.
- `Report.pdf` — Project documentation, system architecture, and testing analysis.
