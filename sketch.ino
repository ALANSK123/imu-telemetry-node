/*
 * IMU Telemetry Node  (Arduino Uno / ATmega328P, simulated in Wokwi)
 *
 *  - Reads an MPU6050 over I2C using raw register access (no sensor library)
 *  - Verifies the device with the WHO_AM_I register (0x75, expect 0x68)
 *  - Samples at 10 Hz from a Timer1 interrupt (ISR only sets a flag)
 *  - Sends NMEA-style telemetry over UART with an XOR checksum:
 *        $IMU,seq,ax_mg,ay_mg,az_mg,gx_dps10,gy_dps10,gz_dps10*CS
 *  - Fault handling: I2C error detection, 500 ms sensor-timeout, automatic
 *    re-initialisation, and a 1 s hardware watchdog to recover from lock-ups
 *  - Type 'f' in the Serial Monitor to inject a 1.5 s sensor fault for testing
 */

 #include <Wire.h>
 #include <avr/wdt.h>
 
 // ---------- MPU6050 registers ----------
 #define MPU_ADDR          0x68
 #define REG_WHO_AM_I      0x75
 #define REG_PWR_MGMT_1    0x6B
 #define REG_ACCEL_XOUT_H  0x3B
 #define WHO_AM_I_EXPECTED 0x68
 
 // ---------- Configuration ----------
 #define BAUD_RATE          115200
 #define SAMPLE_PERIOD_MS   100      // 10 Hz (matches Timer1 setup below)
 #define SENSOR_TIMEOUT_MS  500      // no good sample for this long => FAULT
 
 // Default full-scale ranges: +/-2 g and +/-250 deg/s
 #define ACCEL_LSB_PER_G    16384L
 #define GYRO_LSB_PER_DPS   131L
 
 enum State { STATE_OK, STATE_FAULT };
 
 volatile bool sampleFlag = false;   // set in ISR, handled in loop()
 State state = STATE_FAULT;
 unsigned long seq = 0;
 unsigned long lastGoodMs = 0;
 unsigned long i2cErrors = 0;
 unsigned long faultUntilMs = 0;   // fault injection (send 'f' in Serial Monitor)
 
 // ---------- Timer1 ISR: keep it tiny ----------
 ISR(TIMER1_COMPA_vect) {
   sampleFlag = true;
 }
 
 // 16 MHz / 256 prescaler = 62500 Hz -> 6250 counts = 100 ms
 void timer1Init() {
   noInterrupts();
   TCCR1A = 0;
   TCCR1B = (1 << WGM12) | (1 << CS12);   // CTC mode, prescaler 256
   OCR1A  = 6249;
   TIMSK1 = (1 << OCIE1A);
   interrupts();
 }
 
 // ---------- I2C helpers (return false on any bus error) ----------
 bool i2cWriteReg(uint8_t reg, uint8_t val) {
   Wire.beginTransmission(MPU_ADDR);
   Wire.write(reg);
   Wire.write(val);
   return Wire.endTransmission() == 0;
 }
 
 bool i2cReadRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
   Wire.beginTransmission(MPU_ADDR);
   Wire.write(reg);
   if (Wire.endTransmission(false) != 0) return false;   // repeated START
   if (Wire.requestFrom((uint8_t)MPU_ADDR, len) != len) return false;
   for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
   return true;
 }
 
 // ---------- Sensor bring-up ----------
 bool mpuInit() {
   uint8_t id = 0;
   if (!i2cReadRegs(REG_WHO_AM_I, &id, 1)) return false;
   if (id != WHO_AM_I_EXPECTED) return false;
   return i2cWriteReg(REG_PWR_MGMT_1, 0x00);   // wake from sleep
 }
 
 // Reads accel(3) + temp(1) + gyro(3) = 14 bytes, big-endian
 bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
              int16_t &gx, int16_t &gy, int16_t &gz) {
   uint8_t b[14];
   if (!i2cReadRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
   ax = (int16_t)((b[0]  << 8) | b[1]);
   ay = (int16_t)((b[2]  << 8) | b[3]);
   az = (int16_t)((b[4]  << 8) | b[5]);
   // b[6], b[7] = temperature (unused)
   gx = (int16_t)((b[8]  << 8) | b[9]);
   gy = (int16_t)((b[10] << 8) | b[11]);
   gz = (int16_t)((b[12] << 8) | b[13]);
   return true;
 }
 
 // ---------- UART framing ----------
 // XOR of every character between '$' and '*' (same scheme as GPS NMEA)
 uint8_t xorChecksum(const char *s) {
   uint8_t cs = 0;
   while (*s) cs ^= (uint8_t)*s++;
   return cs;
 }
 
 void sendSentence(const char *body) {
   char out[96];
   snprintf(out, sizeof(out), "$%s*%02X", body, xorChecksum(body));
   Serial.println(out);
 }
 
 void sendEvent(const char *msg) {
   char body[48];
   snprintf(body, sizeof(body), "EVT,%lu,%s", millis(), msg);
   sendSentence(body);
 }
 
 // ---------- Setup / loop ----------
 void setup() {
   Serial.begin(BAUD_RATE);
   Wire.begin();
   Wire.setClock(400000);
 #if defined(WIRE_HAS_TIMEOUT)
   Wire.setWireTimeout(3000, true);   // 3 ms: never hang on a stuck bus
 #endif
 
   sendEvent("BOOT");
   if (mpuInit()) {
     state = STATE_OK;
     lastGoodMs = millis();
     sendEvent("SENSOR_OK");
   } else {
     sendEvent("SENSOR_INIT_FAIL");
   }
 
   timer1Init();
   wdt_enable(WDTO_1S);   // reset the MCU if loop() stops running
 }
 
 void loop() {
   wdt_reset();           // "kick" the watchdog
 
   if (!sampleFlag) return;
   sampleFlag = false;    // clear flag set by the ISR
 
   // Test hook: type 'f' in the Serial Monitor to simulate 1.5 s of sensor loss
   while (Serial.available()) {
     if (Serial.read() == 'f') {
       faultUntilMs = millis() + 1500;
       sendEvent("FAULT_INJECTED");
     }
   }
 
   int16_t ax, ay, az, gx, gy, gz;
   bool ok = (millis() >= faultUntilMs) && mpuRead(ax, ay, az, gx, gy, gz);
 
   if (ok) {
     lastGoodMs = millis();
 
     if (state == STATE_FAULT) {            // recovered after a fault
       state = STATE_OK;
       sendEvent("RECOVERED");
     }
 
     // Convert to integers: milli-g and 0.1 deg/s (avoids float printf on AVR)
     int axm = (int)((long)ax * 1000L / ACCEL_LSB_PER_G);
     int aym = (int)((long)ay * 1000L / ACCEL_LSB_PER_G);
     int azm = (int)((long)az * 1000L / ACCEL_LSB_PER_G);
     int gxd = (int)((long)gx * 10L / GYRO_LSB_PER_DPS);
     int gyd = (int)((long)gy * 10L / GYRO_LSB_PER_DPS);
     int gzd = (int)((long)gz * 10L / GYRO_LSB_PER_DPS);
 
     char body[72];
     snprintf(body, sizeof(body), "IMU,%lu,%d,%d,%d,%d,%d,%d",
              seq++, axm, aym, azm, gxd, gyd, gzd);
     sendSentence(body);
   } else {
     i2cErrors++;
 
     // No good sample for too long => declare fault and try to re-init
     if (millis() - lastGoodMs > SENSOR_TIMEOUT_MS) {
       if (state == STATE_OK) {
         state = STATE_FAULT;
         char msg[40];
         snprintf(msg, sizeof(msg), "SENSOR_TIMEOUT,errs=%lu", i2cErrors);
         sendEvent(msg);
       }
       mpuInit();   // keep trying; success is detected on the next read
     }
   }
 }