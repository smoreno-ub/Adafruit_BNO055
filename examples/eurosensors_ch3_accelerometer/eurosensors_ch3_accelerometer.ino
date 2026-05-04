/*
 * EUROSENSORS HACKATHON - CHALLENGE 3 *
 * Accelerometer Calibration – 6-Pose Method
 * ==========================================
 *
 * OBJECTIVE:
 *   Calibrate all three accelerometer axes using the classical 6-pose
 *   method.  Students will collect data in 6 static orientations, compute
 *   per-axis bias (offset) and sensitivity (scale), then verify the
 *   improvement in a live output.
 *
 * BACKGROUND:
 *   A MEMS accelerometer has two main error sources:
 *     - Bias  (zero-g offset): the output when no force is applied.
 *     - Scale (sensitivity error): the gain relating output to input.
 *
 *   The 6-pose method places the sensor in 6 orientations so that each
 *   axis faces ±g in turn.  From the mean readings in each pose:
 *
 *     offset_i = (mean_plus_i + mean_minus_i) / 2        [remove bias]
 *     scale_i  = g / ((mean_plus_i - mean_minus_i) / 2)  [normalise gain]
 *
 *   Corrected reading:
 *     accel_cal_i = (accel_raw_i - offset_i) * scale_i
 *
 * 6 POSES (hold each for ~3 s, keep sensor STILL):
 *   Pose 0: +X axis pointing UP   (board tilted so X arrow points to sky)
 *   Pose 1: -X axis pointing UP
 *   Pose 2: +Y axis pointing UP
 *   Pose 3: -Y axis pointing UP
 *   Pose 4: +Z axis pointing UP   (board lying flat, component side up)
 *   Pose 5: -Z axis pointing UP   (board lying flat, component side down)
 *
 * TASKS FOR STUDENTS:
 *   1. Complete collectPoseMean()    - average N samples for one pose
 *   2. Complete computeCalibration() - compute offset and scale per axis
 *   3. Complete applyCalibration()   - apply correction to raw reading
 *   4. Observe before/after residuals in the live output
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
#include <math.h>

/* ── Configuration ──────────────────────────────────────────────── */
#define SAMPLE_RATE_MS    100   // live output interval (ms)
#define POSE_SAMPLES      150   // samples averaged per pose
#define POSE_SAMPLE_MS    20    // delay between pose samples (ms)
#define GRAVITY_MS2       9.81f // reference gravitational acceleration (m/s²)
#define POSE_HOLD_SEC     3     // seconds to hold each pose before sampling

Adafruit_BNO055 bno = Adafruit_BNO055(-1, 0x28, &Wire);

/* ── Calibration data ────────────────────────────────────────────── */
// Per-axis means collected in each pose [pose_index][axis: 0=X,1=Y,2=Z]
float poseMean[6][3];

// Derived calibration coefficients
float accelOffsetX = 0.0f, accelOffsetY = 0.0f, accelOffsetZ = 0.0f;
float accelScaleX  = 1.0f, accelScaleY  = 1.0f, accelScaleZ  = 1.0f;

bool calibrationDone = false;

/* ── Pose metadata ───────────────────────────────────────────────── */
const char *poseLabel[6] = {
  "+X UP  (X arrow toward sky)",
  "-X UP  (X arrow toward ground)",
  "+Y UP  (Y arrow toward sky)",
  "-Y UP  (Y arrow toward ground)",
  "+Z UP  (component side up, flat)",
  "-Z UP  (component side down, flat)"
};

/* ── Basic communication ─────────────────────────────────────────── */

bool initSensor() {
  // ACCONLY mode: only accelerometer active, raw output, no fusion.
  if (!bno.begin(OPERATION_MODE_ACCONLY)) {
    return false;
  }
  delay(100);
  bno.setExtCrystalUse(true);
  return true;
}

/* ── Acquisition functions ───────────────────────────────────────── */

/**
 * readAccelerometer() - Return raw accelerometer vector (m/s²).
 */
imu::Vector<3> readAccelerometer() {
  return bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
}

/* ── Calibration functions ───────────────────────────────────────── */

/**
 * collectPoseMean() - Collect mean accelerometer reading for one pose.
 *
 *   TASK 1 ► Complete the function body.
 *
 *   Algorithm:
 *     1. Prompt the user to place the sensor in the correct pose.
 *     2. Wait POSE_HOLD_SEC seconds so the sensor settles.
 *     3. Collect POSE_SAMPLES readings, each POSE_SAMPLE_MS apart.
 *     4. Compute the mean of each axis (X, Y, Z).
 *     5. Store results in poseMean[poseIndex][0..2].
 *
 * @param poseIndex  0..5 indicating which pose is being sampled.
 */
void collectPoseMean(int poseIndex) {
  Serial.print("\n--- Pose ");
  Serial.print(poseIndex + 1);
  Serial.print("/6: ");
  Serial.println(poseLabel[poseIndex]);
  Serial.print("Hold position and press ENTER to start...");

  // Wait for user keypress
  while (Serial.read() != '\n') {
    Serial.read(); // flush
    delay(50);
  }
  Serial.println("OK");

  // Settling countdown
  for (int s = POSE_HOLD_SEC; s > 0; s--) {
    Serial.print("Sampling in ");
    Serial.print(s);
    Serial.println("s...");
    delay(1000);
  }

  Serial.print("Collecting ");
  Serial.print(POSE_SAMPLES);
  Serial.println(" samples...");

  // ---- STUDENT CODE START ----

  // float sumX = 0, sumY = 0, sumZ = 0;
  // for (int i = 0; i < POSE_SAMPLES; i++) {
  //   imu::Vector<3> a = readAccelerometer();
  //   sumX += ???;
  //   sumY += ???;
  //   sumZ += ???;
  //   delay(POSE_SAMPLE_MS);
  //   if (i % 15 == 0) Serial.print('.');
  // }
  // poseMean[poseIndex][0] = sumX / POSE_SAMPLES;
  // poseMean[poseIndex][1] = ???;
  // poseMean[poseIndex][2] = ???;

  // ---- STUDENT CODE END ----

  Serial.println();
  Serial.print("  Mean: X=");
  Serial.print(poseMean[poseIndex][0], 4);
  Serial.print("  Y=");
  Serial.print(poseMean[poseIndex][1], 4);
  Serial.print("  Z=");
  Serial.print(poseMean[poseIndex][2], 4);
  Serial.println(" m/s²");
}

/**
 * computeCalibration() - Derive offset and scale from 6 pose means.
 *
 *   TASK 2 ► Complete the function body.
 *
 *   Pose index mapping:
 *     Pose 0 (+X up) → poseMean[0][0] should be  +g  (≈ +9.81)
 *     Pose 1 (-X up) → poseMean[1][0] should be  -g
 *     Pose 2 (+Y up) → poseMean[2][1] should be  +g
 *     Pose 3 (-Y up) → poseMean[3][1] should be  -g
 *     Pose 4 (+Z up) → poseMean[4][2] should be  +g
 *     Pose 5 (-Z up) → poseMean[5][2] should be  -g
 *
 *   Formulas:
 *     offset_X = (poseMean[0][0] + poseMean[1][0]) / 2
 *     scale_X  = GRAVITY_MS2 / ((poseMean[0][0] - poseMean[1][0]) / 2)
 *     (repeat for Y and Z)
 *
 *   Store results in accelOffsetX/Y/Z and accelScaleX/Y/Z.
 */
void computeCalibration() {
  Serial.println("\n--- Computing calibration coefficients ---");

  // ---- STUDENT CODE START ----

  // X axis (poses 0 and 1)
  // accelOffsetX = ( poseMean[0][0] + poseMean[1][0] ) / 2.0f;
  // accelScaleX  = GRAVITY_MS2 / ( (poseMean[0][0] - poseMean[1][0]) / 2.0f );

  // Y axis (poses 2 and 3)
  // accelOffsetY = ???;
  // accelScaleY  = ???;

  // Z axis (poses 4 and 5)
  // accelOffsetZ = ???;
  // accelScaleZ  = ???;

  // ---- STUDENT CODE END ----

  Serial.print("Offset: X=");
  Serial.print(accelOffsetX, 4);
  Serial.print("  Y=");
  Serial.print(accelOffsetY, 4);
  Serial.print("  Z=");
  Serial.println(accelOffsetZ, 4);

  Serial.print("Scale:  X=");
  Serial.print(accelScaleX, 4);
  Serial.print("  Y=");
  Serial.print(accelScaleY, 4);
  Serial.print("  Z=");
  Serial.println(accelScaleZ, 4);
}

/**
 * applyCalibration() - Apply offset and scale correction to raw reading.
 *
 *   TASK 3 ► Complete the function body.
 *
 *   Formula per axis i:
 *     accel_cal_i = (accel_raw_i - offset_i) * scale_i
 *
 * @param raw  Raw accelerometer reading (m/s²)
 * @return     Calibrated accelerometer reading (m/s²)
 */
imu::Vector<3> applyCalibration(imu::Vector<3> raw) {
  // ---- STUDENT CODE START ----

  // float calX = ( raw.x() - accelOffsetX ) * accelScaleX;
  // float calY = ???;
  // float calZ = ???;
  // return imu::Vector<3>(calX, calY, calZ);

  // ---- STUDENT CODE END ----

  return raw; // remove this return once implemented
}

/* ── Residual / quality metric ───────────────────────────────────── */

/**
 * computeResidual() - RMS deviation from expected gravity magnitude.
 *   A perfectly calibrated sensor at rest gives |a| = GRAVITY_MS2.
 *   The residual is ||a| - g| in m/s².  Lower is better.
 */
float computeResidual(imu::Vector<3> v) {
  float norm = sqrt(v.x()*v.x() + v.y()*v.y() + v.z()*v.z());
  return fabsf(norm - GRAVITY_MS2);
}

/* ── Arduino entry points ────────────────────────────────────────── */

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("==============================================");
  Serial.println(" EUROSENSORS - Challenge 3: Accel Calibration");
  Serial.println("==============================================");

  if (!initSensor()) {
    Serial.println("ERROR: BNO055 not detected. Check wiring / I2C address.");
    while (1) delay(10);
  }

  Serial.println("Sensor initialised in ACCONLY (raw) mode.");
  Serial.println();
  Serial.println("You will be guided through 6 static poses.");
  Serial.println("Keep the sensor perfectly still during each measurement.");
  Serial.println("Press ENTER to begin calibration.");

  while (Serial.read() != '\n') {
    Serial.read();
    delay(50);
  }

  // Collect means for all 6 poses
  for (int pose = 0; pose < 6; pose++) {
    collectPoseMean(pose);
  }

  // Compute calibration coefficients (Task 2)
  computeCalibration();
  calibrationDone = true;

  Serial.println();
  Serial.println("=== CALIBRATION COMPLETE ===");
  Serial.println("Entering live monitoring mode.");
  Serial.println("Format: Raw_X Raw_Y Raw_Z | Cal_X Cal_Y Cal_Z | Res_Raw Res_Cal");
  Serial.println();
}

void loop() {
  imu::Vector<3> raw = readAccelerometer();
  imu::Vector<3> cal = calibrationDone ? applyCalibration(raw) : raw;

  float resRaw = computeResidual(raw);
  float resCal = computeResidual(cal);

  // Raw values
  Serial.print(raw.x(), 3); Serial.print('\t');
  Serial.print(raw.y(), 3); Serial.print('\t');
  Serial.print(raw.z(), 3); Serial.print('\t');

  Serial.print(" | ");

  // Calibrated values
  Serial.print(cal.x(), 3); Serial.print('\t');
  Serial.print(cal.y(), 3); Serial.print('\t');
  Serial.print(cal.z(), 3); Serial.print('\t');

  Serial.print(" | ");

  // Residuals (should decrease after calibration)
  Serial.print("ResRaw:");
  Serial.print(resRaw, 4);
  Serial.print("  ResCal:");
  Serial.println(resCal, 4);

  delay(SAMPLE_RATE_MS);
}
