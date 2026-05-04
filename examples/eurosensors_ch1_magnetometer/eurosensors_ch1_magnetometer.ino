/*
 * EUROSENSORS HACKATHON - CHALLENGE 1
 * Sensor Orientation via Magnetometer Z-axis
 * ==========================================
 *
 * OBJECTIVE:
 *   Understand how the magnetometer measures Earth's magnetic field and
 *   how to derive a heading angle from the X/Y components. Investigate
 *   the role of the Z-axis when the sensor is tilted, and implement
 *   tilt-compensated heading using the accelerometer.
 *
 * BACKGROUND:
 *   The BNO055 magnetometer returns the three components of the ambient
 *   magnetic field in microtesla (uT).  When the board is perfectly flat:
 *     - X and Y components point toward/away from magnetic north.
 *     - Z component is dominated by the vertical field (dip angle).
 *   Tilting the board mixes Z-field into the X/Y plane, corrupting a
 *   naive atan2(Y,X) heading.  Tilt compensation un-mixes them using the
 *   roll and pitch angles measured by the accelerometer.
 *
 * TASKS FOR STUDENTS:
 *   1. Complete computeHeading()           - 2-D heading from mag X/Y
 *   2. Complete computeTiltCompAngles()    - roll & pitch from accelerometer
 *   3. Complete computeTiltCompHeading()   - tilt-compensated heading
 *   4. Observe how the Z component changes as you tilt the board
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
#define SAMPLE_RATE_MS   100      // print interval in milliseconds
#define MAGNETIC_DECLINATION 0.0  // degrees; set for your location
                                  // e.g. +2.5 for Barcelona, Spain

Adafruit_BNO055 bno = Adafruit_BNO055(-1, 0x28, &Wire);

/* ── Basic communication ─────────────────────────────────────────── */

/**
 * initSensor() - Initialize I2C communication and bring up the BNO055.
 * The sensor is placed in MAGONLY mode for this challenge so that the
 * on-board fusion engine does not override our own heading calculation.
 * We also start a second mode that gives us raw accelerometer access.
 */
bool initSensor() {
  // Begin in CONFIG mode, then switch to AMG (all sensors on, no fusion).
  // AMG gives us raw accel + mag + gyro without the on-chip fusion filter.
  if (!bno.begin(OPERATION_MODE_AMG)) {
    return false;
  }
  delay(100);
  bno.setExtCrystalUse(true);
  return true;
}

/* ── Acquisition functions ───────────────────────────────────────── */

/**
 * readMagnetometer() - Return the raw magnetometer vector (uT).
 *   x = East-West component  (positive toward East when flat)
 *   y = North-South component (positive toward North when flat)
 *   z = Vertical component    (sign depends on hemisphere / dip angle)
 */
imu::Vector<3> readMagnetometer() {
  return bno.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
}

/**
 * readAccelerometer() - Return the raw accelerometer vector (m/s²).
 *   At rest the vector equals the gravity vector pointing downward.
 */
imu::Vector<3> readAccelerometer() {
  return bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
}

/* ── Fusion / computation functions ─────────────────────────────── */

/**
 * computeHeading() - Compute 2-D compass heading from magnetometer X/Y.
 *
 *   This is only accurate when the board is held flat (level).
 *
 *   TASK 1 ► Complete the function body.
 *
 *   Hint: use atan2f(y, x) and convert the result to [0, 360) degrees.
 *         Remember to apply MAGNETIC_DECLINATION.
 *         atan2f returns radians in (-PI, PI]; convert with 180/PI.
 *
 * @param mag  Magnetometer reading (uT)
 * @return     Heading in degrees, 0 = magnetic north, clockwise positive.
 */
float computeHeading(imu::Vector<3> mag) {
  // ---- STUDENT CODE START ----

  // Step 1: compute raw angle in radians
  //   float angle_rad = atan2f( ??? , ??? );

  // Step 2: convert to degrees
  //   float heading_deg = angle_rad * (180.0f / M_PI);

  // Step 3: normalise to [0, 360)
  //   if (heading_deg < 0) heading_deg += 360.0f;

  // Step 4: apply declination correction
  //   heading_deg += MAGNETIC_DECLINATION;
  //   if (heading_deg >= 360.0f) heading_deg -= 360.0f;
  //   if (heading_deg <    0.0f) heading_deg += 360.0f;

  // return heading_deg;

  // ---- STUDENT CODE END ----

  // Placeholder - remove once you have implemented above
  (void)mag;
  return -1.0f;
}

/**
 * computeTiltAngles() - Derive roll and pitch from the accelerometer.
 *
 *   TASK 2 ► Complete the function body.
 *
 *   Gravity model (NED frame, board resting flat, Z-axis pointing up):
 *     roll  = atan2f(ay, az)
 *     pitch = atan2f(-ax, sqrt(ay*ay + az*az))
 *
 *   Both results should be in radians for use in computeTiltCompHeading().
 *
 * @param accel  Accelerometer reading (m/s²)
 * @param roll   Output: rotation around X-axis (radians)
 * @param pitch  Output: rotation around Y-axis (radians)
 */
void computeTiltAngles(imu::Vector<3> accel, float &roll, float &pitch) {
  // ---- STUDENT CODE START ----

  // float ax = accel.x();
  // float ay = accel.y();
  // float az = accel.z();

  // roll  = atan2f( ??? , ??? );
  // pitch = atan2f( ??? , sqrt( ??? ) );

  // ---- STUDENT CODE END ----

  // Placeholder
  (void)accel;
  roll  = 0.0f;
  pitch = 0.0f;
}

/**
 * computeTiltCompHeading() - Tilt-compensated compass heading.
 *
 *   TASK 3 ► Complete the function body.
 *
 *   Project the magnetometer vector into a virtual horizontal plane using
 *   the roll and pitch angles from the accelerometer:
 *
 *     mx_h =  mag.x()*cos(pitch)
 *            + mag.y()*sin(roll)*sin(pitch)
 *            - mag.z()*cos(roll)*sin(pitch)
 *
 *     my_h =  mag.y()*cos(roll)
 *            + mag.z()*sin(roll)
 *
 *   Then heading = atan2f(-my_h, mx_h)  (sign convention: CW positive).
 *   Normalise and apply declination as in computeHeading().
 *
 * @param mag    Magnetometer reading (uT)
 * @param roll   Roll angle (radians) from computeTiltAngles()
 * @param pitch  Pitch angle (radians) from computeTiltAngles()
 * @return       Tilt-compensated heading in degrees [0, 360)
 */
float computeTiltCompHeading(imu::Vector<3> mag, float roll, float pitch) {
  // ---- STUDENT CODE START ----

  // float mx_h = ...;
  // float my_h = ...;
  // float heading = atan2f(-my_h, mx_h) * (180.0f / M_PI);
  // ... normalise and apply declination ...
  // return heading;

  // ---- STUDENT CODE END ----

  (void)mag; (void)roll; (void)pitch;
  return -1.0f;
}

/* ── Helpers ─────────────────────────────────────────────────────── */

void printCalibrationStatus() {
  uint8_t sys, gyro, accel, mag;
  sys = gyro = accel = mag = 0;
  bno.getCalibration(&sys, &gyro, &accel, &mag);
  Serial.print(" [Cal Sys:");
  Serial.print(sys);
  Serial.print(" Mag:");
  Serial.print(mag);
  Serial.print("]");
}

/* ── Arduino entry points ────────────────────────────────────────── */

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("==============================================");
  Serial.println(" EUROSENSORS - Challenge 1: Magnetometer");
  Serial.println("==============================================");

  if (!initSensor()) {
    Serial.println("ERROR: BNO055 not detected. Check wiring / I2C address.");
    while (1) delay(10);
  }

  Serial.println("Sensor initialised in AMG (raw) mode.");
  Serial.println("Slowly rotate the sensor in figure-of-8 to calibrate mag.");
  Serial.println();
  Serial.println("Columns: Mag_X  Mag_Y  Mag_Z | Heading_2D | Roll  Pitch | Heading_TC");
}

void loop() {
  imu::Vector<3> mag   = readMagnetometer();
  imu::Vector<3> accel = readAccelerometer();

  // Compute tilt angles
  float roll  = 0.0f;
  float pitch = 0.0f;
  computeTiltAngles(accel, roll, pitch);

  // Compute headings
  float heading2d = computeHeading(mag);
  float headingTC = computeTiltCompHeading(mag, roll, pitch);

  // Print raw magnetometer components
  Serial.print("Mag(uT) X:");
  Serial.print(mag.x(), 2);
  Serial.print("  Y:");
  Serial.print(mag.y(), 2);
  Serial.print("  Z:");
  Serial.print(mag.z(), 2);

  // Separator
  Serial.print("  |  ");

  // 2-D heading
  if (heading2d >= 0.0f) {
    Serial.print("H2D:");
    Serial.print(heading2d, 1);
    Serial.print("deg");
  } else {
    Serial.print("H2D: [implement Task 1]");
  }

  Serial.print("  |  ");

  // Tilt angles (degrees for readability)
  Serial.print("Roll:");
  Serial.print(roll * 180.0f / M_PI, 1);
  Serial.print("deg  Pitch:");
  Serial.print(pitch * 180.0f / M_PI, 1);
  Serial.print("deg");

  Serial.print("  |  ");

  // Tilt-compensated heading
  if (headingTC >= 0.0f) {
    Serial.print("HTC:");
    Serial.print(headingTC, 1);
    Serial.print("deg");
  } else {
    Serial.print("HTC: [implement Task 3]");
  }

  printCalibrationStatus();
  Serial.println();

  delay(SAMPLE_RATE_MS);
}
