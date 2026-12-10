/*
  OUT-AND-BACK MOTION CONTROL

  Maximum wheel velocity: 1320 degrees/second
  Maximum acceleration: 32 in/s^2

  Motor driver: L298N, driven through Arduino pins 5 and 6
    Forward : pin 5 = PWM (high), pin 6 = LOW
    Reverse : pin 5 = LOW,        pin 6 = PWM (high)
    Stop    : pin 5 = LOW,        pin 6 = LOW
  (L298N ENA jumper cap stays ON; ENA is not wired to the Uno.)

  Encoder: Quadrature encoder, one interrupt channel

  Features:
  - Automatic triangular/trapezoidal velocity profile
  - Proportional velocity control
  - Encoder feedback
  - Forward and reverse operation
  - Adjustable test distance
*/


// ==================================================
// 1. USER SETTINGS
// ==================================================

// Change this value for each test.
// 10 ft test or competition distance (5-10 ft).

const float DISTANCE_FT = 20;

const float WHEEL_RADIUS = 5.0;       // inches

const float COUNTS_PER_REV = 300;   // Encoder counts per wheel revolution

// Controller tuning
const float KP = 0.15;
const float KFF = 1.0;

// Turnaround pause (shortened)
const unsigned long PAUSE_MS = 100;

// ==================================================
// 2. MOTOR AND ENCODER PINS
// ==================================================

const int ENC_A = 2;
const int ENC_B = 4;

const int MOTOR_FWD = 5;   // L298N IN1 - PWM pin, high = forward
const int MOTOR_REV = 6;   // L298N IN2 - PWM pin, high = reverse

// Set true if motor direction is reversed
const bool SWAP_DIRECTION = false;


// ==================================================
// 3. MOTION LIMITS
// ==================================================

const float V_MAX_DEG = 1320.0;
const float A_MAX = 22.0;

const float DEG2RAD = PI / 180.0;


// ==================================================
// 4. PROFILE VARIABLES
// ==================================================

float distanceIn;

float maxVelocity;
float peakVelocity;

float accelerationTime;
float cruiseTime;
float legTime;


// ==================================================
// 5. ENCODER VARIABLES
// ==================================================

volatile long encoderCount = 0;

long previousCount = 0;

float measuredSpeed = 0;

unsigned long previousTime = 0;
unsigned long legStart = 0;
unsigned long runStart = 0;


// ==================================================
// 6. RUN STATES
// ==================================================

// 0 = Forward
// 1 = Pause
// 2 = Reverse
// 3 = Finished

int state = 0;


// ==================================================
// 7. ENCODER INTERRUPT
// ==================================================

void encoderISR() {

  if (digitalRead(ENC_B)) {
    encoderCount++;
  }

  else {
    encoderCount--;
  }

}


// ==================================================
// 8. MOTOR CONTROL
// ==================================================

// command: -255 to +255
//   positive -> pin 5 PWM, pin 6 LOW   (forward)
//   negative -> pin 5 LOW,  pin 6 PWM  (reverse)

void setMotor(float command) {

  command = constrain(command, -255, 255);

  // Correct motor direction if necessary
  if (SWAP_DIRECTION) {
    command = -command;
  }

  // Stop motor
  if (fabs(command) < 1.0) {

    analogWrite(MOTOR_FWD, 0);
    analogWrite(MOTOR_REV, 0);

    return;
  }

  int duty = (int)fabs(command);

  // Forward: 5 high, 6 low
  if (command > 0) {

    analogWrite(MOTOR_REV, 0);
    analogWrite(MOTOR_FWD, duty);

  }

  // Reverse: 5 low, 6 high
  else {

    analogWrite(MOTOR_FWD, 0);
    analogWrite(MOTOR_REV, duty);

  }

}


// ==================================================
// 9. MOTOR BRAKING (optional, not used in the run)
// ==================================================

void brakeMotor() {

  digitalWrite(MOTOR_FWD, HIGH);
  digitalWrite(MOTOR_REV, HIGH);

}


// ==================================================
// 10. VELOCITY PROFILE
// ==================================================

float velocityProfile(float t) {

  float velocity;

  // Acceleration
  if (t < accelerationTime) {

    velocity = A_MAX * t;

  }

  // Constant velocity
  else if (t < accelerationTime + cruiseTime) {

    velocity = peakVelocity;

  }

  // Deceleration
  else {

    velocity = peakVelocity -
        A_MAX * (t - accelerationTime - cruiseTime);

  }

  velocity = constrain(velocity, 0, peakVelocity);

  // Convert linear velocity into angular velocity
  float angularVelocity =
      velocity / WHEEL_RADIUS / DEG2RAD;

  return angularVelocity;

}


// ==================================================
// 11. RESET ENCODER MEASUREMENT
// ==================================================

void resetVelocityMeasurement() {

  noInterrupts();

  previousCount = encoderCount;

  interrupts();

  previousTime = millis();

  measuredSpeed = 0;

}


// ==================================================
// 12. SETUP
// ==================================================

void setup() {

  Serial.begin(9600);

  // Configure encoder
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  // Configure motor driver
  pinMode(MOTOR_FWD, OUTPUT);
  pinMode(MOTOR_REV, OUTPUT);

  setMotor(0);

  // Encoder interrupt
  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    RISING
  );


  // ----------------------------------------------
  // CALCULATE MOTION PROFILE
  // ----------------------------------------------

  distanceIn = DISTANCE_FT * 12.0;

  maxVelocity =
      V_MAX_DEG * DEG2RAD * WHEEL_RADIUS;

  float accelerationDistance =
      maxVelocity * maxVelocity / (2.0 * A_MAX);


  // Determine triangular or trapezoidal profile

  if (distanceIn >= 2.0 * accelerationDistance) {

    // TRAPEZOIDAL PROFILE

    peakVelocity = maxVelocity;

    accelerationTime =
        peakVelocity / A_MAX;

    cruiseTime =
        (distanceIn - 2.0 * accelerationDistance)
        / peakVelocity;

  }

  else {

    // TRIANGULAR PROFILE

    peakVelocity = sqrt(A_MAX * distanceIn);

    accelerationTime =
        peakVelocity / A_MAX;

    cruiseTime = 0;

  }

  legTime = 2.0 * accelerationTime + cruiseTime;


  // ----------------------------------------------
  // PRINT PROFILE INFORMATION
  // ----------------------------------------------

  Serial.println();
  Serial.println("MOTION PROFILE");
  Serial.println("------------------------");

  Serial.print("Distance (ft): ");
  Serial.println(DISTANCE_FT);

  Serial.print("Peak velocity (in/s): ");
  Serial.println(peakVelocity);

  Serial.print("Peak angular velocity (deg/s): ");
  Serial.println(
      peakVelocity / WHEEL_RADIUS / DEG2RAD
  );

  Serial.print("Acceleration time (s): ");
  Serial.println(accelerationTime);

  Serial.print("Cruise time (s): ");
  Serial.println(cruiseTime);

  Serial.print("One-way time (s): ");
  Serial.println(legTime);

  Serial.print("Predicted cycle time (s): ");
  Serial.println(
      2.0 * legTime + PAUSE_MS / 1000.0
  );

  Serial.println("------------------------");

  delay(2000);


  // ----------------------------------------------
  // INITIALIZE RUN
  // ----------------------------------------------

  noInterrupts();
  encoderCount = 0;
  interrupts();

  resetVelocityMeasurement();

  legStart = millis();
  runStart = legStart;

  state = 0;

  Serial.println(
    "time,state,target_degps,measured_degps,pwm"
  );

}


// ==================================================
// 13. MAIN LOOP
// ==================================================

void loop() {

  unsigned long now = millis();


  // Run controller at 50 Hz
  if (now - previousTime < 20) {
    return;
  }


  // ----------------------------------------------
  // MEASURE ENCODER VELOCITY
  // ----------------------------------------------

  noInterrupts();

  long currentCount = encoderCount;

  interrupts();

  float dt = (now - previousTime) / 1000.0;

  if (dt <= 0) {
    return;
  }

  float countDifference =
      currentCount - previousCount;

  // Always measure speed as a positive value
  measuredSpeed =
      fabs(countDifference)
      / COUNTS_PER_REV
      * 360.0 / dt;

  previousCount = currentCount;

  previousTime = now;


  // ----------------------------------------------
  // FINISHED
  // ----------------------------------------------

  if (state == 3) {

    setMotor(0);

    return;

  }


  // ----------------------------------------------
  // TURNAROUND PAUSE
  // ----------------------------------------------

  if (state == 1) {

    setMotor(0);

    if (now - legStart >= PAUSE_MS) {

      state = 2;

      legStart = now;

      resetVelocityMeasurement();

      Serial.println("STARTING REVERSE");

    }

    return;

  }


  // ----------------------------------------------
  // TIME INTO CURRENT LEG
  // ----------------------------------------------

  float t = (now - legStart) / 1000.0;


  // ----------------------------------------------
  // END OF CURRENT LEG
  // ----------------------------------------------

  if (t >= legTime) {

    setMotor(0);

    if (state == 0) {

      // Start turnaround pause
      state = 1;

      legStart = now;

      Serial.println("TURNAROUND");

    }

    else {

      // End of complete cycle
      state = 3;

      Serial.print("Actual cycle time (s): ");

      Serial.println(
          (now - runStart) / 1000.0
      );

      Serial.println("RUN COMPLETE");

    }

    return;

  }


  // ----------------------------------------------
  // DETERMINE DIRECTION
  // ----------------------------------------------

  float direction;

  if (state == 0) {
    direction = 1.0;
  }

  else {
    direction = -1.0;
  }


  // ----------------------------------------------
  // CALCULATE TARGET VELOCITY
  // ----------------------------------------------

  float targetSpeed = velocityProfile(t);


  // ----------------------------------------------
  // PROPORTIONAL VELOCITY CONTROL
  // ----------------------------------------------

  float error = targetSpeed - measuredSpeed;

  float feedforward =
      KFF * targetSpeed / V_MAX_DEG * 255.0;

  float proportional =
      KP * error;

  float pwm = feedforward + proportional;

  pwm = constrain(pwm, 0, 255);


  // ----------------------------------------------
  // APPLY MOTOR DIRECTION
  // ----------------------------------------------

  setMotor(direction * pwm);


  // ----------------------------------------------
  // SERIAL OUTPUT
  // ----------------------------------------------

  Serial.print((now - runStart) / 1000.0);
  Serial.print(",");

  Serial.print(state);
  Serial.print(",");

  Serial.print(targetSpeed);
  Serial.print(",");

  Serial.print(measuredSpeed);
  Serial.print(",");

  Serial.println(direction * pwm);

}