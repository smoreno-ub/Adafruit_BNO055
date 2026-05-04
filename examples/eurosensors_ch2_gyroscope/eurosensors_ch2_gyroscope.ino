/*
 * EUROSENSORS HACKATHON - CHALLENGE 2
 * Gyroscope Offset and Drift
 * ==========================================
 *
 * OBJECTIVE:
 *   Characterise the zero-rate offset (bias) of the gyroscope and observe
 *   how it causes the integrated angle to drift over time.  Then apply a
 *   simple static bias correction and see the improvement.
 *
 * BACKGROUND:
 *   A MEMS gyroscope outputs angular rate (deg/s or rad/s).  Even at
 *   perfect rest the output is not exactly zero – there is a constant
 *   offset called the *zero-rate level* or *bias*.  When the rate is
 *   integrated to compute angle, any residual bias accumulates linearly
 *   with time → drift.
 *
 *   Typical BNO055 gyro: range ±2000 deg/s, noise ~0.014 deg/s/√Hz.
 *   A bias of only 0.1 deg/s causes 6 deg drift in one minute.
 *
 * PROCEDURE:
 *   Phase 1 – CALIBRATION (keep sensor perfectly still):
 *     The sketch collects BIAS_SAMPLES gyroscope readings and computes
 *     the mean for each axis.  This is the static bias estimate.
 *
 *   Phase 2 – INTEGRATION (keep still, then slowly rotate):
 *     The sketch integrates both the RAW rate and the CORRECTED rate in
 *     real time. Compare how quickly the raw angle drifts vs. corrected.
 *
 * TASKS FOR STUDENTS:
 *   1. Complete measureGyroBias()   - average N samples to find offset
 *   2. Complete integrateAngle()    - numerical integration (Euler method)
 *   3. Observe the drift difference in the serial plotter
 *   4. (Bonus) Try a trapezoidal or Verlet integration scheme
 *
 * CONNECTIONS:
 *   SCL -> A5 (or board SCL)
 *   SDA -> A4 (or board SDA)
 *   VIN -> 3.3 V
 *   GND -> GND
 */

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

/* ── Configuration ──────────────────────────────────────────────── */
#define SAMPLE_RATE_MS   50        // loop period in ms
#define BIAS_SAMPLES     200       // samples collected at rest for bias
#define BIAS_SAMPLE_MS   10        // delay between bias samples (ms)
#define DRIFT_AXIS       2         // 0=X, 1=Y, 2=Z — axis to monitor

Adafruit_BNO055 bno = Adafruit_BNO055(-1, 0x28, &Wire);

/* ── Global state ────────────────────────────────────────────────── */
float biasX = 0.0f, biasY = 0.0f, biasZ = 0.0f;  // estimated offsets (deg/s)
float angleRaw = 0.0f;       // angle integrated from raw rate
float angleCorrected = 0.0f; // angle integrated from bias-corrected rate
unsigned long lastTime = 0;  // timestamp of previous sample (ms)

/* ── Basic communication ─────────────────────────────────────────── */

bool initSensor() {
  // GYRONLY mode: only gyroscope active, no fusion.
  // Gives raw angular rate without on-chip processing.
  if (!bno.begin(OPERATION_MODE_GYRONLY)) {
    return false;
  }
  delay(100);
  bno.setExtCrystalUse(true);
  return true;
}

/* ── Acquisition functions ───────────────────────────────────────── */

/**
 * readGyroscope() - Return raw angular rate vector (deg/s).
 *   x = roll  rate  (rotation around sensor X-axis)
 *   y = pitch rate  (rotation around sensor Y-axis)
 *   z = yaw   rate  (rotation around sensor Z-axis)
 *
 *   The BNO055 returns gyro data in deg/s when in GYRONLY mode
 *   with the default unit selection register setting.
 */
imu::Vector<3> readGyroscope() {
  return bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
}

/* ── Fusion / computation functions ─────────────────────────────── */

/**
 * measureGyroBias() - Estimate gyroscope zero-rate offset.
 *
 *   Keep the sensor PERFECTLY STILL during this phase.
 *
 *   TASK 1 ► Complete the function body.
 *
 *   Algorithm:
 *     1. Collect BIAS_SAMPLES readings with BIAS_SAMPLE_MS delay each.
 *     2. Compute the arithmetic mean of each axis independently.
 *     3. Store results in the global variables biasX, biasY, biasZ.
 *
 *   Hint: accumulate x(), y(), z() into float sums, then divide by N.
 */
void measureGyroBias() {
  Serial.println(">>> CALIBRATION PHASE <<<");
  Serial.println("Keep sensor PERFECTLY STILL for bias estimation...");

  // ---- STUDENT CODE START ----

  // float sumX = 0, sumY = 0, sumZ = 0;
  // for (int i = 0; i < BIAS_SAMPLES; i++) {
  //   imu::Vector<3> gyro = readGyroscope();
  //   sumX += ???;
  //   sumY += ???;
  //   sumZ += ???;
  //   delay(BIAS_SAMPLE_MS);
  //   if (i % 20 == 0) { Serial.print('.'); }
  // }
  // biasX = sumX / BIAS_SAMPLES;
  // biasY = ???;
  // biasZ = ???;

  // ---- STUDENT CODE END ----

  Serial.println();
  Serial.print("Bias estimate  X:");
  Serial.print(biasX, 4);
  Serial.print("  Y:");
  Serial.print(biasY, 4);
  Serial.print("  Z:");
  Serial.print(biasZ, 4);
  Serial.println(" deg/s");
}

/**
 * integrateAngle() - Euler integration of angular rate.
 *
 *   TASK 2 ► Complete the function body.
 *
 *   Euler method:
 *     angle_new = angle_old + rate * dt
 *
 *   where dt is the elapsed time in SECONDS since the last call.
 *   Apply this update to BOTH angleRaw and angleCorrected using:
 *     - rateRaw      for angleRaw
 *     - (rateRaw - bias)  for angleCorrected
 *
 * @param rateRaw  Current raw angular rate on the monitored axis (deg/s)
 * @param bias     Estimated bias for the same axis (deg/s)
 * @param dt       Elapsed time since last call (seconds)
 */
void integrateAngle(float rateRaw, float bias, float dt) {
  // ---- STUDENT CODE START ----

  // angleRaw       += ???;
  // angleCorrected += ???;

  // ---- STUDENT CODE END ----

  (void)rateRaw; (void)bias; (void)dt;  // remove once implemented
}

/* ── Helpers ─────────────────────────────────────────────────────── */

/** Return the selected axis value from a vector (0=X, 1=Y, 2=Z). */
float axisValue(imu::Vector<3> v, int axis) {
  switch (axis) {
    case 0: return (float)v.x();
    case 1: return (float)v.y();
    default: return (float)v.z();
  }
}

float axisOfBias(int axis) {
  switch (axis) {
    case 0: return biasX;
    case 1: return biasY;
    default: return biasZ;
  }
}

const char *axisName(int axis) {
  switch (axis) {
    case 0: return "X";
    case 1: return "Y";
    default: return "Z";
  }
}

void printHeader() {
  Serial.println();
  Serial.println("==============================================");
  Serial.println(" EUROSENSORS - Challenge 2: Gyroscope Drift");
  Serial.println("==============================================");
  Serial.print("Monitoring axis: ");
  Serial.println(axisName(DRIFT_AXIS));
  Serial.println();
  Serial.println("Format: Time(s) | RawRate | CorrRate | AngleRaw | AngleCorr");
}

/* ── Arduino entry points ────────────────────────────────────────── */

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  printHeader();

  if (!initSensor()) {
    Serial.println("ERROR: BNO055 not detected. Check wiring / I2C address.");
    while (1) delay(10);
  }

  Serial.println("Sensor initialised in GYRONLY mode.");
  Serial.println();

  // Calibration phase: collect bias while sensor is still
  measureGyroBias();

  Serial.println();
  Serial.println(">>> INTEGRATION PHASE <<<");
  Serial.println("You may now slowly rotate the sensor.");
  Serial.println("Watch how angleRaw drifts vs angleCorrected.");
  Serial.println();

  lastTime = millis();
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f; // elapsed time in seconds
  lastTime = now;

  imu::Vector<3> gyro = readGyroscope();
  float rateRaw  = axisValue(gyro, DRIFT_AXIS);
  float bias     = axisOfBias(DRIFT_AXIS);
  float rateCorr = rateRaw - bias;

  // Integrate angle (Task 2)
  integrateAngle(rateRaw, bias, dt);

  // Output for Serial Monitor and Serial Plotter (CSV style)
  float t = now / 1000.0f;
  Serial.print(t, 2);
  Serial.print('\t');
  Serial.print(rateRaw, 4);
  Serial.print('\t');
  Serial.print(rateCorr, 4);
  Serial.print('\t');
  Serial.print(angleRaw, 2);
  Serial.print('\t');
  Serial.println(angleCorrected, 2);

  delay(SAMPLE_RATE_MS);
}
