# Accelerometer Calibration

## How it works

Unlike the gyro (which only needs a single stationary bias measurement),
the accelerometer is calibrated using a **6-position method**. Gravity
(exactly 1 g) is used as a known reference in six different orientations —
each axis pointing straight up, then straight down — which lets the
sketch solve for two error sources per axis instead of one:

- **Offset (bias):** the raw reading isn't perfectly symmetric around 0.
  This is the midpoint between the "axis up" (+1 g) and "axis down" (−1 g)
  readings for that axis:
  ```cpp
  offset = (reading_up + reading_down) / 2.0
  ```
- **Scale (sensitivity error):** manufacturing tolerance means the sensor's
  actual LSB-per-g may not exactly match the datasheet value (16384 LSB/g
  at ±2 g). Scale corrects for this by comparing the *ideal* ±1 g swing to
  the *actual measured* swing:
  ```cpp
  scale = (2.0 * ONE_G) / (reading_up - reading_down)
  ```

Once both are known, any raw reading is corrected with:

```cpp
corrected_g = (raw - offset) * scale
```

A simple 1-position calibration (just holding the board flat) can only
ever solve for the Z-axis offset — it can't touch X, Y, or any scale
error, since those axes never see a strong, known reference in that pose.
Six positions give every axis its own full ±1 g reference.

## Exact steps to run it

1. Upload `mpu6050_accel_calibration.ino` to the Arduino Uno (same wiring
   as in [Tools](../tools.md#mpu6050)).
2. Open the Serial Monitor at **115200 baud**.
3. The sketch walks you through **6 steps**, one per axis-direction. For
   each step:
    1. Physically orient the board as instructed on screen.
    2. Hold it still and flat against a surface.
    3. Type any character into the Serial Monitor input box and hit
       **Send** — this is what tells the sketch "I'm in position, capture now."
    4. While waiting, it prints **live raw readings** every ~1s so you can
       visually confirm you're close to the expected value (e.g. `az ≈
       +16384` and `ax, ay ≈ 0` for the first step) before you send.
4. The 6 orientations, in order:

    | Step | Orientation | Expect (primary axis) |
    |------|-------------|------------------------|
    | 1 | Z axis **up** — board flat, normal orientation | `az ≈ +16384` |
    | 2 | Z axis **down** — flip the board upside down | `az ≈ −16384` |
    | 3 | X axis **up** — stand on its right edge | `ax ≈ +16384` |
    | 4 | X axis **down** — stand on its left edge | `ax ≈ −16384` |
    | 5 | Y axis **up** — stand on its front edge | `ay ≈ +16384` |
    | 6 | Y axis **down** — stand on its back edge | `ay ≈ −16384` |

5. After each *pair* completes (steps 2, 4, and 6), the sketch prints the
   offset computed for that axis so far, so you can sanity-check progress
   as you go instead of waiting until the very end.
6. After step 6, it computes the final offset + scale for all three axes,
   prints the results, and saves them to EEPROM (address `32`) so a real
   flight sketch can just read them back with `EEPROM.get()`.
7. It then drops into **live-verification mode** (`loop()`): it continuously
   applies the correction and prints `Corrected accel (g): ax, ay, az`.
   Set the board flat and confirm you get roughly `0, 0, 1.0`.

## Results

| Axis | Offset (LSB) | Scale   |
|------|---------------|---------|
| X    | 561.50        | -0.99735 |
| Y    | -7187.50      | 0.99408  |
| Z    | -2687.00      | 0.98515  |

All three scale factors are close to `±1.0`, which is expected — it means
the sensor's real sensitivity is within about 1–1.5% of the ±2 g datasheet
spec, so only a small correction is being applied.

!!! warning "Negative X scale — check axis orientation"
    `ax_scale` came out **negative** (`-0.99735`), while Y and Z are
    positive. Scale is only negative when the "X up" reading ended up
    *lower* than the "X down" reading — i.e. the physical orientation used
    for steps 3 and 4 was effectively reversed relative to what the sketch
    expected (or the board's silkscreen +X direction doesn't match the
    edge you stood it on). This isn't necessarily wrong — the math still
    self-corrects, since the formula divides by whatever sign the swing
    actually came out as — but it's worth confirming in the live-verification
    step that a flat, resting board reads `ax ≈ 0`, and that gently tilting
    it in the +X direction makes the corrected `ax` value increase
    (positive), not decrease. If it moves the wrong way, redo steps 3–4
    making sure "X up" and "X down" match the axis arrow printed on your
    specific breakout board.

Also note the Y offset (`-7187.50` LSB, ≈ `-0.44 g`) is notably larger
than X (`561.50` LSB, ≈ `0.03 g`) or Z (`-2687.00` LSB, ≈ `-0.16 g`). Offsets
this size aren't unusual for low-cost MPU6050 breakouts, but if it seems
too large, it's worth re-running the Y-up/Y-down steps (5–6) to confirm
the board was actually level and steady during capture.

## Full Source Code

??? example "Show `mpu6050_accel_calibration.ino` (click to expand)"

    ```cpp
    /*
      MPU6050 - Accelerometer 6-Position Calibration
      Board: Arduino Uno | Library: I2Cdevlib

      Purpose:
        Computes accelerometer bias AND scale-factor correction for X/Y/Z
        by capturing readings with each axis pointing straight up and
        straight down against gravity. This corrects both offset error
        and manufacturing scale error (unlike a simple 1-position calibration).

      You will be prompted to orient the board 6 times and press Enter
      (send any character over Serial) once it is still in that position.

      IMPORTANT: Set DLPF and full-scale range here to MATCH your main sketch.
    */

    #include "I2Cdev.h"
    #include "MPU6050.h"
    #include "Wire.h"
    #include <EEPROM.h>

    MPU6050 mpu;

    // ---- Config: must match your main sketch ----
    const uint8_t ACCEL_RANGE = MPU6050_ACCEL_FS_2;  // ±2g -> 16384 LSB/g
    const uint8_t DLPF_MODE   = MPU6050_DLPF_BW_42;

    const int SAMPLES_PER_POSITION = 500;
    const int16_t ONE_G = 16384; // LSB per g at ±2g range

    const int EEPROM_ADDR_ACCEL = 32; // separate address from gyro sketch (offset 0-15 used there)

    struct AccelCal {
      float ax_offset, ay_offset, az_offset;
      float ax_scale, ay_scale, az_scale;
      uint16_t magic;
    };
    const uint16_t MAGIC_VALUE = 0xBEEF;

    // Tracks offsets/scale as they become known, one axis at a time,
    // so we can print the full picture (computed so far) after every face.
    AccelCal runningCal = {0, 0, 0, 1, 1, 1, 0};
    bool ax_ready = false, ay_ready = false, az_ready = false;

    // Storage for the 6 raw captures
    long capture_ax[6], capture_ay[6], capture_az[6];

    const char* positionNames[6] = {
      "Z axis UP    (board flat, normal orientation)",
      "Z axis DOWN  (flip board upside down)",
      "X axis UP    (stand board on its right edge, X pointing up)",
      "X axis DOWN  (stand board on its left edge, X pointing down)",
      "Y axis UP    (stand board on its front edge, Y pointing up)",
      "Y axis DOWN  (stand board on its back edge, Y pointing down)"
    };

    // What the PRIMARY axis should read at each position (the other two should read ~0)
    const char  expectedAxisLetter[6] = {'Z', 'Z', 'X', 'X', 'Y', 'Y'};
    const int   expectedAxisSign[6]   = {  1,  -1,   1,  -1,   1,  -1};

    void setup() {
      Serial.begin(115200);
      while (!Serial);

      Wire.begin();
      Wire.setClock(400000);

      Serial.println(F("Initializing MPU6050..."));
      mpu.initialize();

      if (!mpu.testConnection()) {
        Serial.println(F("MPU6050 connection FAILED - check wiring/AD0"));
        while (1);
      }
      Serial.println(F("Connected."));

      mpu.setFullScaleAccelRange(ACCEL_RANGE);
      mpu.setDLPFMode(DLPF_MODE);

      Serial.println(F("\n=== ACCELEROMETER 6-POSITION CALIBRATION ==="));
      Serial.println(F("For each step: orient the board as described, hold it"));
      Serial.println(F("still against a flat surface, then send any character"));
      Serial.println(F("(type a letter in Serial Monitor and hit Send/Enter)."));
      Serial.println();

      for (int pos = 0; pos < 6; pos++) {
        Serial.print(F("Step "));
        Serial.print(pos + 1);
        Serial.print(F("/6: "));
        Serial.println(positionNames[pos]);
        Serial.println(F("Send any character when ready and holding still..."));

        waitForSerialInput(pos);

        Serial.println(F("Capturing..."));
        captureAverage(pos);

        printAxisOffsetIfReady(pos); // only prints an OFFSET once its up/down pair is complete

        Serial.println();
      }

      AccelCal cal = computeCalibration();
      printAndSave(cal);
    }

    void loop() {
      // Live verification: prints corrected accel values so you can
      // confirm X/Y read ~0g and Z reads ~1g when flat.
      int16_t ax, ay, az;
      mpu.getAcceleration(&ax, &ay, &az);

      AccelCal cal;
      EEPROM.get(EEPROM_ADDR_ACCEL, cal);

      float ax_g = (ax - cal.ax_offset) * cal.ax_scale;
      float ay_g = (ay - cal.ay_offset) * cal.ay_scale;
      float az_g = (az - cal.az_offset) * cal.az_scale;

      Serial.print(F("Corrected accel (g): "));
      Serial.print(ax_g, 4); Serial.print(F(", "));
      Serial.print(ay_g, 4); Serial.print(F(", "));
      Serial.println(az_g, 4);

      delay(200);
    }

    void waitForSerialInput(int posIndex) {
      while (Serial.available()) Serial.read(); // clear buffer

      // Build the expected-value message once, specific to this position
      int expectedVal = expectedAxisSign[posIndex] * ONE_G;
      char axisLetter = expectedAxisLetter[posIndex];

      Serial.print(F("  Expected: a"));
      Serial.print((char)tolower(axisLetter));
      Serial.print(F(" ~ "));
      Serial.print(expectedVal);
      Serial.println(F("   (other two axes ~ 0)"));

      int16_t ax, ay, az;
      unsigned long lastPrint = 0;
      const unsigned long PRINT_INTERVAL = 400; // ms - keeps output readable, not spammy

      while (!Serial.available()) {
        if (millis() - lastPrint >= PRINT_INTERVAL) {
          mpu.getAcceleration(&ax, &ay, &az);
          Serial.print(F("  live raw -> ax="));
          Serial.print(ax);
          Serial.print(F(" ay="));
          Serial.print(ay);
          Serial.print(F(" az="));
          Serial.println(az);
          delay(1000);
          lastPrint = millis();
        }
      }

      while (Serial.available()) Serial.read(); // clear whatever was sent
    }

    void captureAverage(int posIndex) {
      long sum_ax = 0, sum_ay = 0, sum_az = 0;
      int16_t ax, ay, az;

      // discard a few samples first to let any hand-motion settle
      for (int i = 0; i < 50; i++) {
        mpu.getAcceleration(&ax, &ay, &az);
        delay(2);
      }

      for (int i = 0; i < SAMPLES_PER_POSITION; i++) {
        mpu.getAcceleration(&ax, &ay, &az);
        sum_ax += ax;
        sum_ay += ay;
        sum_az += az;
        delay(2);
      }

      capture_ax[posIndex] = sum_ax / SAMPLES_PER_POSITION;
      capture_ay[posIndex] = sum_ay / SAMPLES_PER_POSITION;
      capture_az[posIndex] = sum_az / SAMPLES_PER_POSITION;
    }

    // Called after each capture. Updates whichever axis just became ready
    // (its up/down pair is complete), then prints the status of ALL 3
    // axes so far - computed value if known, "pending" if not yet.
    void printAxisOffsetIfReady(int posIndex) {
      if (posIndex == 1) { // Z pair complete (0=Zup, 1=Zdown)
        long up = capture_az[0], down = capture_az[1];
        runningCal.az_offset = (up + down) / 2.0;
        runningCal.az_scale  = (2.0 * ONE_G) / (float)(up - down);
        az_ready = true;
      } else if (posIndex == 3) { // X pair complete (2=Xup, 3=Xdown)
        long up = capture_ax[2], down = capture_ax[3];
        runningCal.ax_offset = (up + down) / 2.0;
        runningCal.ax_scale  = (2.0 * ONE_G) / (float)(up - down);
        ax_ready = true;
      } else if (posIndex == 5) { // Y pair complete (4=Yup, 5=Ydown)
        long up = capture_ay[4], down = capture_ay[5];
        runningCal.ay_offset = (up + down) / 2.0;
        runningCal.ay_scale  = (2.0 * ONE_G) / (float)(up - down);
        ay_ready = true;
      }

      Serial.println(F("  --- offsets computed so far ---"));

      Serial.print(F("  ax_offset: "));
      if (ax_ready) Serial.println(runningCal.ax_offset, 2);
      else Serial.println(F("pending (need X-up and X-down)"));

      Serial.print(F("  ay_offset: "));
      if (ay_ready) Serial.println(runningCal.ay_offset, 2);
      else Serial.println(F("pending (need Y-up and Y-down)"));

      Serial.print(F("  az_offset: "));
      if (az_ready) Serial.println(runningCal.az_offset, 2);
      else Serial.println(F("pending (need Z-up and Z-down)"));
    }

    AccelCal computeCalibration() {
      // Index reference:
      // 0 = Z up, 1 = Z down, 2 = X up, 3 = X down, 4 = Y up, 5 = Y down

      // X axis: use readings from positions where X was pointing up/down
      long ax_up   = capture_ax[2];
      long ax_down = capture_ax[3];

      // Y axis: use readings from positions where Y was pointing up/down
      long ay_up   = capture_ay[4];
      long ay_down = capture_ay[5];

      // Z axis: use readings from positions where Z was pointing up/down
      long az_up   = capture_az[0];
      long az_down = capture_az[1];

      AccelCal cal;

      // Bias = midpoint between the +1g and -1g readings
      cal.ax_offset = (ax_up + ax_down) / 2.0;
      cal.ay_offset = (ay_up + ay_down) / 2.0;
      cal.az_offset = (az_up + az_down) / 2.0;

      // Scale correction = ideal range (2g) / actual measured range
      // If sensor reads exactly +16384/-16384, scale = 1.0 (no correction needed)
      cal.ax_scale = (2.0 * ONE_G) / (float)(ax_up - ax_down);
      cal.ay_scale = (2.0 * ONE_G) / (float)(ay_up - ay_down);
      cal.az_scale = (2.0 * ONE_G) / (float)(az_up - az_down);

      cal.magic = MAGIC_VALUE;
      return cal;
    }

    void printAndSave(AccelCal cal) {
      Serial.println(F("=== CALIBRATION RESULTS ==="));
      Serial.print(F("ax_offset: ")); Serial.println(cal.ax_offset, 2);
      Serial.print(F("ay_offset: ")); Serial.println(cal.ay_offset, 2);
      Serial.print(F("az_offset: ")); Serial.println(cal.az_offset, 2);
      Serial.print(F("ax_scale:  ")); Serial.println(cal.ax_scale, 5);
      Serial.print(F("ay_scale:  ")); Serial.println(cal.ay_scale, 5);
      Serial.print(F("az_scale:  ")); Serial.println(cal.az_scale, 5);

      EEPROM.put(EEPROM_ADDR_ACCEL, cal);
      Serial.println(F("Saved to EEPROM."));

      AccelCal check;
      EEPROM.get(EEPROM_ADDR_ACCEL, check);
      if (check.magic == MAGIC_VALUE) {
        Serial.println(F("EEPROM verified OK."));
      } else {
        Serial.println(F("EEPROM verification FAILED - try again."));
      }

      Serial.println(F("\nEntering live-verification mode (see loop output below)."));
      Serial.println(F("Place board flat: expect ~0, ~0, ~1.0 g"));
    }
    ```

## Downloads

<a href="../../assets/code/mpu6050_accel_calibration.ino" download="mpu6050_accel_calibration.ino"> <code>mpu6050_accel_calibration.ino</code></a>