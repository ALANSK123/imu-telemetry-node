# IMU Telemetry Node (Arduino Uno + MPU6050, Wokwi simulation)

Embedded C/C++ node that reads an MPU6050 over **I2C**, samples at **10 Hz** from a
**Timer1 interrupt**, and streams checksummed telemetry over **UART**.

## Features
- Raw I2C register access (no sensor library), WHO_AM_I (0x75) device check
- ISR only sets a `volatile` flag; all work happens in the main loop
- NMEA-style frames: `$IMU,seq,ax_mg,ay_mg,az_mg,gx_dps10,gy_dps10,gz_dps10*CS` (XOR checksum)
- Fault handling: I2C error detection, 500 ms sensor timeout, auto re-init, 1 s watchdog
- `verify_log.py`: recomputes checksums and detects dropped packets from a captured log

## Run it
1. Open https://wokwi.com, create an Arduino Uno project.
2. Paste `sketch.ino` and `diagram.json`.
3. Press Play, click the MPU6050 and change accel/gyro values.
4. Type `f` in the Serial Monitor to inject a 1.5 s sensor fault: you should see
   `SENSOR_TIMEOUT` then `RECOVERED`.
5. Copy the monitor output to `log.txt` and run `python3 verify_log.py log.txt`.

## Limitations (simulation)
No real hardware, noise or brown-out behaviour is modelled. Next step: port to STM32/ESP32
and add SPI logging to an SD card.


## 📚 Study Notes

Detailed revision notes covering the project architecture, MPU6050,
I2C communication, Timer1 interrupts, UART telemetry, checksum
validation, watchdog timer, Python log verification, and interview questions.

📖 [Read the Complete Study Notes](./study_nodes.md)