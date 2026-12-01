# IMU Telemetry Node — Study & Revision Notes

> **Project:** Arduino Uno + MPU6050, simulated in Wokwi  
> **Purpose:** Read motion data, transmit structured telemetry, detect sensor failures, and verify captured packets with Python.

---

## 1. Project in one minute

The MPU6050 provides six motion measurements:

- Accelerometer: `ax`, `ay`, `az`
- Gyroscope: `gx`, `gy`, `gz`

The Arduino Uno reads the sensor over **I2C**, using raw register access. Timer1 generates a sampling trigger every **100 ms (10 Hz)**. Its interrupt service routine (ISR) only sets a flag; the main loop performs I2C reads, conversions, fault handling and UART transmission.

The Arduino sends NMEA-style text packets over **UART/Serial**. Each IMU packet contains a sequence number and an XOR checksum. A Python script checks captured log files for invalid checksums and gaps in packet sequence numbers.

If sensor reads fail for more than **500 ms**, the program reports a sensor timeout and attempts to initialise the MPU6050 again. A **1-second hardware watchdog** resets the microcontroller if the program stops servicing it.

### Architecture

```text
MPU6050
   | I2C: SDA + SCL
   v
Arduino Uno / ATmega328P
   |-- Timer1 interrupt: set sample flag every 100 ms
   |-- Main loop: read, convert, check faults
   |-- UART / Serial: telemetry packets
   v
Wokwi Serial Monitor / captured log.txt
   |
   v
Python verify_log.py
   |-- Recalculate XOR checksum
   |-- Detect sequence-number gaps
   `-- Print events and summary
```

---

## 2. Files in the repository

```text
imu-telemetry-node/
├── sketch.ino          # Arduino firmware
├── diagram.json        # Wokwi components and wiring
├── verify_log.py       # Offline telemetry log checker
├── STUDY_NOTES.md      # These revision notes
├── README.md           # Project overview and run instructions
└── log.txt             # Optional sample captured output
```

Keep the study notes and project README separate:

- `README.md` explains the project to someone visiting the repository.
- `STUDY_NOTES.md` is a deeper revision sheet for learning and interview preparation.

---

## 3. Hardware: Arduino Uno and MPU6050

### Arduino Uno

- Main microcontroller: ATmega328P
- Clock: 16 MHz
- Logic level: 5 V board
- Timer1: 16-bit hardware timer
- I2C pins on Uno: A4 = SDA, A5 = SCL

### MPU6050

An IMU (Inertial Measurement Unit) combining:

| Sensor | Axes | Measurement |
|---|---|---|
| Accelerometer | X, Y, Z | Linear acceleration, including gravity |
| Gyroscope | X, Y, Z | Angular velocity |

Units used by the firmware:

- Acceleration: `mg` (milli-g); 1000 mg = 1 g.
- Gyroscope: tenths of degrees per second; transmitted value 100 means 10.0 °/s.

The MPU6050 is a six-axis IMU; it does not contain a magnetometer.

### Wiring

| Arduino Uno | MPU6050 | Purpose |
|---|---|---|
| 5V | VCC | Power |
| GND | GND | Common ground |
| A4 | SDA | I2C data |
| A5 | SCL | I2C clock |

I2C uses two signal lines:

- **SDA:** Serial Data
- **SCL:** Serial Clock

I2C devices use open-drain/open-collector signalling. Pull-up resistors bring SDA and SCL high when no device pulls them low. A physical circuit needs suitable pull-ups and voltage compatibility; do not assume every breakout board is 5 V tolerant.

---

## 4. I2C and MPU6050 registers

I2C is a synchronous, address-based serial bus. The Arduino acts as controller and the MPU6050 as target/peripheral.

The firmware uses:

```cpp
#define MPU_ADDR          0x68
#define REG_WHO_AM_I      0x75
#define REG_PWR_MGMT_1    0x6B
#define REG_ACCEL_XOUT_H  0x3B
#define WHO_AM_I_EXPECTED 0x68
```

Important registers:

| Register | Address | Purpose |
|---|---:|---|
| `WHO_AM_I` | `0x75` | Device identity check |
| `PWR_MGMT_1` | `0x6B` | Power management / sleep control |
| `ACCEL_XOUT_H` | `0x3B` | Start of the contiguous sensor data block |

### Sensor startup

`mpuInit()`:

1. Reads `WHO_AM_I`.
2. Checks that the returned ID is `0x68`.
3. Writes `0x00` to `PWR_MGMT_1` to wake the sensor.
4. Returns success or failure.

Why check `WHO_AM_I`? It verifies that a device with the expected identity is responding before the firmware trusts its readings.

### Register write

`i2cWriteReg(reg, val)` sends the register address followed by the value, then checks the I2C transmission status.

### Register read

`i2cReadRegs(reg, buf, len)`:

1. Starts an I2C transmission to address `0x68`.
2. Sends the starting register address.
3. Uses `endTransmission(false)` to avoid a STOP condition.
4. Requests `len` bytes from the device.
5. Copies received bytes into the buffer.

The no-STOP operation allows a **repeated START** for the register-read transaction.

### Why 14 bytes?

The MPU6050 data block contains seven 16-bit values:

| Data | Bytes |
|---|---:|
| Accel X | 2 |
| Accel Y | 2 |
| Accel Z | 2 |
| Temperature | 2 |
| Gyro X | 2 |
| Gyro Y | 2 |
| Gyro Z | 2 |
| **Total** | **14** |

Temperature bytes are read as part of the block but ignored by this firmware.

### Combining high and low bytes

The sensor sends each measurement as two bytes, high byte first:

```cpp
value = (int16_t)((high_byte << 8) | low_byte);
```

- `<< 8` moves the high byte into the upper eight bits.
- `|` combines the high and low bytes.
- `int16_t` interprets the 16-bit result as a signed integer.

---

## 5. Raw sensor values and conversion

The firmware assumes the MPU6050 default full-scale ranges:

- Accelerometer: ±2 g
- Gyroscope: ±250 °/s

Corresponding sensitivities:

| Measurement | Sensitivity |
|---|---:|
| Accelerometer | 16384 LSB/g |
| Gyroscope | 131 LSB/(°/s) |

Conversions used:

```cpp
accel_mg = raw_accel * 1000L / 16384L;
gyro_dps10 = raw_gyro * 10L / 131L;
```

Examples:

- Raw acceleration `16384` → `1000 mg` → `1 g`.
- Raw acceleration `8192` → `500 mg` → `0.5 g`.
- Raw gyro `131` → transmitted value `10` → `1.0 °/s`.
- Raw gyro `1310` → transmitted value `100` → `10.0 °/s`.

Integer scaling avoids needing floating-point formatting on the small AVR microcontroller.

**Important:** The code assumes those full-scale settings; it does not explicitly configure the accelerometer and gyroscope range registers. If the ranges are changed, update the conversion constants too.

---

## 6. Timer1, interrupts and sampling frequency

The target sampling interval is 100 ms:

```text
Frequency = 1 / period
          = 1 / 0.1 seconds
          = 10 Hz
```

Arduino Uno clock = 16 MHz.

Timer1 prescaler = 256:

```text
Timer clock = 16,000,000 / 256
            = 62,500 counts/second

Time per timer count = 1 / 62,500
                     = 16 microseconds

Counts for 100 ms = 100,000 / 16
                  = 6,250 counts
```

In CTC mode, the timer counts from 0 through 6249, which is 6250 counts:

```cpp
OCR1A = 6249;
```

Important configuration:

- `WGM12`: selects Timer1 CTC mode.
- `CS12`: selects prescaler 256.
- `OCIE1A`: enables Timer1 compare-match A interrupt.
- `ISR(TIMER1_COMPA_vect)`: runs on compare match.

### Why does the ISR only set a flag?

```cpp
ISR(TIMER1_COMPA_vect) {
    sampleFlag = true;
}
```

An ISR should be short and predictable. Long I2C operations, serial printing, delays or complicated calculations inside an ISR can make interrupt latency worse and interfere with other timing-sensitive work.

The ISR signals the event. The main loop does the slower work.

### Why is `sampleFlag` volatile?

```cpp
volatile bool sampleFlag = false;
```

The ISR can change this variable asynchronously while normal code is running. `volatile` tells the compiler not to assume the value remains unchanged between ordinary accesses.

**Volatile does not make operations atomic and does not provide thread synchronisation.** On the 8-bit AVR, a byte-sized Boolean read/write is normally atomic, but the check-then-clear sequence can still lose an event if an interrupt occurs between those operations.

### Timing limitation to understand

A Boolean flag cannot count multiple timer events. If the main loop is delayed for multiple 100 ms periods, several interrupts may collapse into one `true` flag. A production design could use an atomic counter or a carefully designed scheduler.

Also, `SAMPLE_PERIOD_MS` is defined as 100 but the actual Timer1 interval is configured by the timer register calculations; the macro is not used in the timer setup.

---

## 7. UART telemetry packet format

The firmware starts Serial at 115200 baud:

```cpp
Serial.begin(115200);
```

UART is asynchronous serial communication. In this project, it sends data to the Wokwi Serial Monitor (and, in a physical setup, could send data to a connected computer).

### IMU packet

Format:

```text
$IMU,seq,ax_mg,ay_mg,az_mg,gx_dps10,gy_dps10,gz_dps10*CS
```

Example structure:

```text
$IMU,12,100,-200,980,15,20,-10*AB
```

`AB` above is only an illustrative checksum; use the firmware to calculate the actual checksum.

Fields:

- `$`: start marker
- `IMU`: packet type
- `seq`: packet sequence number
- `ax_mg`, `ay_mg`, `az_mg`: acceleration in milli-g
- `gx_dps10`, `gy_dps10`, `gz_dps10`: gyro in tenths of °/s
- `*CS`: checksum separator and two-digit hexadecimal checksum

This is **NMEA-style framing**, inspired by the `$...*CS` structure. It is not claimed to be a complete standards-compliant NMEA sentence.

### Event packet

Format:

```text
$EVT,timestamp_ms,event_name*CS
```

Examples of event names:

- `BOOT`
- `SENSOR_OK`
- `SENSOR_INIT_FAIL`
- `FAULT_INJECTED`
- `SENSOR_TIMEOUT,errs=...`
- `RECOVERED`

### Sequence numbers

Sequence numbers increase for each transmitted valid IMU packet.

If the receiver sees:

```text
0, 1, 2, 4, 5
```

then packet 3 appears to be missing.

Sequence numbers reveal gaps in the received stream; they do not by themselves explain why a packet was lost.

---

## 8. XOR checksum

The firmware XORs every character in the packet body (between `$` and `*`):

```cpp
uint8_t xorChecksum(const char *s) {
    uint8_t cs = 0;
    while (*s) {
        cs ^= (uint8_t)*s++;
    }
    return cs;
}
```

The result is printed as two hexadecimal digits.

Python independently performs the same calculation using character codes:

```python
def xor_checksum(body: str) -> int:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs
```

### What XOR can and cannot do

- It detects many common transmission errors, including a single-bit change in a character.
- It is lightweight and inexpensive to calculate.
- It does not correct errors.
- It does not detect every multi-bit error.
- Two changes in the same bit position can cancel in the XOR result.
- It is not encryption, authentication or a cryptographic hash.

For stronger integrity checking, a CRC such as CRC-16 is a common next step.

---

## 9. Fault detection and recovery

The firmware tracks:

```cpp
#define SENSOR_TIMEOUT_MS 500
unsigned long lastGoodMs = 0;
State state = STATE_FAULT;
```

When a sensor read succeeds:

- `lastGoodMs` is updated.
- If the previous state was `STATE_FAULT`, the state becomes `STATE_OK`.
- A `RECOVERED` event is sent.

When a sensor read fails:

- The I2C error counter is incremented.
- If `millis() - lastGoodMs > 500`, the firmware declares a timeout.
- It sends a `SENSOR_TIMEOUT` event once when transitioning from OK to FAULT.
- It attempts `mpuInit()` again.

### State machine

```text
            successful read
    +------------------------------+
    |                              v
+-----------+                 +-----------+
| STATE_FAULT|                 | STATE_OK  |
+-----------+                 +-----------+
    ^                              |
    |                              |
    +------ timeout / failures ----+
```

The initial state is `STATE_FAULT` because the sensor has not yet been confirmed as operational.

### Fault injection

Typing `f` in the Serial Monitor sets:

```cpp
faultUntilMs = millis() + 1500;
```

For the next 1.5 seconds, the firmware deliberately skips MPU6050 reads. This is a software simulation of sensor unavailability, not a physical I2C disconnection.

Expected event order:

1. `FAULT_INJECTED`
2. `SENSOR_TIMEOUT`
3. `RECOVERED`

The timeout is 500 ms, while the injected fault lasts 1500 ms, so the timeout should occur before the injected outage ends.

### Hardware watchdog

```cpp
wdt_enable(WDTO_1S);
```

Enables a watchdog timeout of approximately one second.

```cpp
wdt_reset();
```

Resets the watchdog countdown.

If the microcontroller stops executing code that services the watchdog for long enough, the watchdog resets the MCU.

**Difference:**

| Sensor timeout | Hardware watchdog |
|---|---|
| Monitors successful sensor readings | Monitors whether firmware keeps servicing the watchdog |
| Attempts sensor reinitialisation | Resets the microcontroller |
| 500 ms threshold | 1 second watchdog setting |

The watchdog does not prove that the sensor is healthy. It is also important to service it only when the system is genuinely making progress; blindly resetting it in a loop that is otherwise unhealthy can hide a software fault.

---

## 10. Python ground-station verifier

Run:

```bash
python3 verify_log.py log.txt
```

On Windows, this may be:

```powershell
python verify_log.py log.txt
```

The script:

1. Opens the captured log.
2. Ignores lines that do not look like `$...*CS` packets.
3. Splits each packet into body and checksum.
4. Recomputes the XOR checksum.
5. Counts and reports invalid checksums.
6. Parses valid IMU packets.
7. Checks sequence-number gaps.
8. Prints event packets.
9. Prints a summary.

Example of the kind of summary it produces:

```text
GAP: seq 3 -> 5
EVENT t=... ms: SENSOR_TIMEOUT,errs=...
EVENT t=... ms: RECOVERED

valid IMU packets: 20 | corrupt: 0 | missing: 1
```

The values above are illustrative.

### Important limitation of the current verifier

It is an **offline log checker**, not a live serial-port receiver. It processes a text file copied from the Wokwi Serial Monitor.

For a more robust version, add:

- Validation of the exact number of packet fields.
- Validation of numeric fields and checksum format.
- Handling for sequence resets and unsigned sequence wraparound.
- Explicit handling of malformed event packets.
- A context manager (`with open(...)`) for file handling.

The current gap calculation assumes sequence numbers continue increasing without reset or wraparound.

---

## 11. Build and test procedure

### Wokwi setup

1. Open https://wokwi.com/
2. Create a new Arduino Uno project.
3. Add an MPU6050 component.
4. Add the provided `diagram.json`.
5. Wire 5V → VCC, GND → GND, A4 → SDA, A5 → SCL.
6. Paste the firmware into `sketch.ino`.
7. Start the simulation.
8. Open the Serial Monitor at 115200 baud.

### Test plan

| Test | Action | Expected result |
|---|---|---|
| Startup | Press Play | `BOOT`, then `SENSOR_OK` if init succeeds |
| Live readings | Change MPU6050 values | IMU telemetry values change |
| Fault injection | Send `f` | `FAULT_INJECTED` |
| Timeout | Wait during injected outage | `SENSOR_TIMEOUT` |
| Recovery | Wait for outage to end | `RECOVERED` |
| Log verification | Save output to `log.txt` and run Python | Packet and gap summary |

Actual timestamps and measurements will vary.

### Capture a log

Copy Serial Monitor output into `log.txt`, then run the Python verifier from the project directory.

Do not edit packet characters when copying the log, or the checksum test may correctly report corruption.

---

## 12. Interview revision: concise answers

**What is an IMU?**  
An Inertial Measurement Unit measures motion. This MPU6050 combines a three-axis accelerometer and a three-axis gyroscope.

**Why I2C?**  
It provides synchronous, address-based communication using SDA and SCL, so multiple peripherals can share the bus.

**Why WHO_AM_I?**  
To verify the responding device has the expected identity before using its measurements.

**Why raw register access?**  
To understand and demonstrate low-level sensor communication rather than hiding it behind a sensor library.

**Why Timer1?**  
It is a hardware timer that can generate a periodic sampling trigger independently of ordinary loop timing.

**Why CTC mode?**  
The timer resets on compare match, making it convenient to generate a regular interval.

**Why only set a flag in the ISR?**  
To keep interrupt execution short and move slower work into the main loop.

**Why `volatile`?**  
The flag can change asynchronously in the ISR, so the compiler must not assume its value is unchanged.

**What does 10 Hz mean?**  
Ten sampling triggers per second, one every 100 milliseconds.

**Why UART?**  
It provides a simple serial path to transmit telemetry to a computer.

**Why sequence numbers?**  
They allow the receiver to identify gaps in the packet stream.

**Why XOR?**  
It is a lightweight checksum that detects many errors, but it misses some multi-bit error patterns.

**What is the watchdog?**  
A hardware timer that resets the MCU if firmware fails to service it before its timeout.

**Sensor timeout vs watchdog?**  
Sensor timeout detects missing sensor data; watchdog detects failure to service the MCU watchdog.

**How is the fault tested?**  
Sending `f` intentionally suppresses sensor reads for 1.5 seconds so timeout and recovery behavior can be observed.

**What does the Python script do?**  
It checks captured packet checksums, reports malformed/corrupt packets and detects sequence gaps. It does not currently read the serial port live.

---

## 13. Improvements to discuss in an interview

These are sensible future improvements. Do not claim they are already implemented.

1. Use an atomic event counter or safe scheduling mechanism instead of a Boolean flag if every timer tick must be counted.
2. Make the flag check-and-clear operation atomic to avoid losing a timer event at that boundary.
3. Configure and document the MPU6050 full-scale ranges explicitly.
4. Check and report the result of every sensor reinitialisation attempt.
5. Add bounded I2C timeout and bus-recovery handling for real hardware.
6. Service the watchdog based on meaningful system progress, not merely because the loop is running.
7. Upgrade XOR to CRC-16 for stronger error detection.
8. Make the Python parser robust to malformed packets, sequence resets and wraparound.
9. Add live Python serial reception using a serial library if real-time ground-station monitoring is required.
10. Add automated test cases for valid packets, corrupted checksums, missing sequence numbers and event messages.

---

## 14. Quick revision sheet

Memorise these values and associations:

| Item | Remember |
|---|---|
| MCU | ATmega328P |
| Board clock | 16 MHz |
| Sensor | MPU6050 |
| I2C address | `0x68` (AD0 low) |
| WHO_AM_I register | `0x75`, expected `0x68` |
| Power management register | `0x6B` |
| Sensor data start | `0x3B` |
| Sensor data block | 14 bytes |
| I2C pins | A4 SDA, A5 SCL |
| Timer | Timer1 |
| Timer mode | CTC |
| Prescaler | 256 |
| Compare value | 6249 |
| Timer interval | 100 ms |
| Sampling frequency | 10 Hz |
| UART baud rate | 115200 |
| Sensor timeout | 500 ms |
| Injected fault duration | 1500 ms |
| Watchdog | 1 second |
| Accelerometer sensitivity | 16384 LSB/g at ±2 g |
| Gyroscope sensitivity | 131 LSB/(°/s) at ±250 °/s |
| Packet integrity | XOR checksum |
| Packet loss clue | Sequence-number gap |
| Ground-station tool | `verify_log.py` |

### Explain the project in this order

**Sensor → I2C → Register read → Conversion → Timer/ISR → Main loop → UART packet → Checksum/sequence → Fault recovery → Python verification.**

If you can explain that flow without reading the notes, you understand the core project.
