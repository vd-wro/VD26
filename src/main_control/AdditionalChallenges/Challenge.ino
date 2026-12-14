/*

VIZDRIVE - WRO 2026

ADDITIONAL CHALLENGE CODE

*/
#include <Wire.h> // I2C connection
#include <Adafruit_MPU6050.h> // MPU-6050
#include <Adafruit_Sensor.h>
#include <Adafruit_TCS34725.h>  // Color sensor
#include <Servo.h>  // Servo motor
#include <NewPing.h>  // Ultrasonic sensors
 
// GLOBAL VARIABLES
 
// 1. Mobility Functionalities
 
// DC motor PWM pins
#define MOTOR_INA_PWM 5
#define MOTOR_INB_PWM 4
float speedBoost = 0.88 ; //0.7 OG, 0.75
int motorSpeed = int(175 * (speedBoost)); //175
int parkingSpeed = int(140 * (speedBoost)); //155
int parkingReverseSpeed = int(80 * (speedBoost)); //155
int backwardSpeed = int(200 * (speedBoost)); //200

int BackSlow1 = 100;
int BackSlow2 = 120;

// Headlight PWM pins
#define LED_HEADLIGHT_PWM 8

// Servomotor pin
#define SERVO_PIN 6
 
// Constant servo angles
const int SERVO_STRAIGHT = 92;
int SERVO_MAX = 45; // maximum angle of servo's rotation
int SERVO_LEFT  = SERVO_STRAIGHT - SERVO_MAX;
int SERVO_RIGHT = SERVO_STRAIGHT + SERVO_MAX;

// Defining the servomotor
Servo steeringServo;

int turnAngle = 64; // Defining a variable to compensate for any constant offset in every turn
bool correctionApplied = false;  // Indicates if a correction was applied
bool forceCorrection = false;
bool distanceFlag = false;
float correctionAmount = 0.0;    // Stores what was the correction (±10.0)
 
// IR encoder pin
#define ENCODER_PIN   2
volatile unsigned long encoderPulseCount = 0; // volatile variable for pulse count
 
const float WHEEL_PERIMETER = 22.0; // cm
const float PULSES_PER_REVOLUTION = 16.0; // PPR
const float PULSES_PER_CM = PULSES_PER_REVOLUTION/WHEEL_PERIMETER;  // Pulses per cm
 
// 2. PID Control and Orientation

// Defining the MPU6050 with Adafruit library
Adafruit_MPU6050 mpu;
float gyroZ_offset = 0.0; // MPU6050 calibrated offset
 
static float yaw = 0.0; // variable for accumulated yaw
static float targetYaw = 0.0; // target yaw for PID correction
const int samples = 250;  // samples for MPU6050 calibration
int sensorFailCount = 0;
const int maxSensorFails = 10;  // Número máximo de fallos antes de actuar
 
static float previousError = 0.0; // previous error for the time derivative correction
 
// PID constants
const float Kp = 1.8; // proportional gain
const float Kd = 1.2; // derivative gain
const float Ki = 0.0; // integral gain (inactive to avoid wind-up and over-correction)
 
// 3. Color Detection
 
// color sensor located at the bottom
/*
const int BLUE_RED_THRESHOLD =   80;   // blue color thresholds. og = 80
const int BLUE_GREEN_THRESHOLD = 86;
const int BLUE_BLUE_THRESHOLD =  80;
const int ORANGE_RED_THRESHOLD =   110; // orange color thresholds
const int ORANGE_GREEN_THRESHOLD = 85;
const int ORANGE_BLUE_THRESHOLD =  70;
*/
// color sensor located at the bottom
const int BLUE_RED_THRESHOLD =   80;   // blue color thresholds. og = 80
const int BLUE_GREEN_THRESHOLD = 86; //---------unused
const int BLUE_BLUE_THRESHOLD =  76;
const int ORANGE_RED_THRESHOLD =   95; // orange color thresholds
const int ORANGE_GREEN_THRESHOLD = 85; //---------unused
const int ORANGE_BLUE_THRESHOLD =  60;

// Defining the i2c color sensor as "floorTcs"
static Adafruit_TCS34725 floorTcs(TCS34725_INTEGRATIONTIME_2_4MS, TCS34725_GAIN_1X);
 
// 4. Ultrasonic Sensor Distance Measurement
 
// Left ultrasonic sensor trigger and echo pins
#define US_LEFT_TRIG 15
#define US_LEFT_ECHO 17
// Right ultrasonic sensor trigger and echo pins
#define US_RIGHT_TRIG 11
#define US_RIGHT_ECHO 13

// Front ultrasonic sensor trigger and echo pins
#define US_FRONT_TRIG 7
#define US_FRONT_ECHO 9
 
// Max detection distance for the definition of the ultrasonic sensors
#define MAX_DISTANCE 200

// Defining the ultrasonic sensors with NewPing library
NewPing sonarFront(US_FRONT_TRIG, US_FRONT_ECHO, MAX_DISTANCE);
NewPing sonarRight(US_LEFT_TRIG, US_LEFT_ECHO, MAX_DISTANCE);
NewPing sonarLeft(US_RIGHT_TRIG, US_RIGHT_ECHO, MAX_DISTANCE);

// Signatures for the OpenMV color recognition
#define SIGNATURE_RED 2 //2
#define SIGNATURE_GREEN 1 //1

/*Configuration of the Region of Interest
Coordinates of the OpenMV's resolution: width: 160, height: 120*/
 
// Y-coordinate threshold for an object to be considered "near" and start evasion.
// Any part of the object below this Y-coordinate will trigger detection.
const int ROI_Y_BOUND = 119/6;
 
const int IMAGE_WIDTH = 159;
// Define sections of the image for evasion completion check
const int LEFT_SECTION_END_X = IMAGE_WIDTH / 4;   // X-coordinate separating left third
const int RIGHT_SECTION_START_X = (3 * IMAGE_WIDTH) / 4; // X-coordinate separating right third

char visionCommand = 'C'; // Estado actual de la cámara

// 6. State Logic

unsigned int lapTurnCount = 0;
int lapFinishedNumber = 12; // variables for lap counting
#define CrashCondition lapTurnCount == 1 || /*lapTurnCount == 2 ||*/ lapTurnCount == 4 || lapTurnCount == 8 || /*lapTurnCount == 10 ||*/ lapTurnCount == 12

bool parkingMode = false, SystemShutdown = false; // variables for parking and shutdown

bool turningInProgress = false; // boolean that indicates when a turn was completed
unsigned long lastTurnTime = 0; // variable to control the turn cooldown
const float TURN_THRESHOLD = 1; // tolerance threshold for turns
unsigned long turnCorrectionTime = 3*1000000; // 4 seconds

bool correctionState = false;  // variable to avoid repetitive ultrasonic corrections in one lap

float turnTargetYaw = 0.0;  // target yaw for turning
float lapTargetYaw = turnTargetYaw;
int direction = 0;  // turn direction → -1: counterclockwise, +1: clockwise
 
int lastSignature = 0;  // last evaded signature for ultrasonic correction
int parkingSignature = 0;

// Miscellaneous
const int buttonPin = 3; // start button pin
const int ledPin = 23; // indicator LED
unsigned long lastUpdateOrientationTime = 0; // for main loop non-blocking delay
unsigned long lastUpdateTime = 0;
unsigned long lastUpdateTimeCorr = 0;
unsigned long lastCentreUpdateTime = 0; // for centring non-blocking while loop

int DR = 1;
 
void setup() {
  Serial.begin(115200); // initializing the serial monitor
  
  // Call all setup functions
  initMovement();
  delay(2000);
  initOrientation();
  delay(1000);
  initColorSensors();
  initUltrasonic();
  initVision();
  //initHeadlights(true, 150);
  initStateLogic();
 
  waitForStartButton(); // wait for button press
  lastUpdateTime = millis();
  exitParking();
  /*
  driveForward(motorSpeed);
  encoderDelayOrientation(100);
  stopBrake();
  delay(1000);
  stopMotors();
  while(1){

  
  
  direction = 1;
  parkingManeuver();*/
  
  
}
 
void loop() {
  unsigned long now = millis(); // updates current time
 
  // Code executed at roughly 33.3 Hz
  if (now - lastUpdateTime < 15) return;  // if 30 ms have not passed, do not execute code //25
 
  //debugging();
 
  driveForward(motorSpeed); // drive forward with a specific speed
 
  updateOrientation();  // PID control and MPU6050 orientation control
  keepOrientation();  
 
 /* if (lapTurnCount > 0) */recentreIfNeeded();  // avoid walls with ultrasonic sensors
  //constrainYaw();
 
  if (detectFloorColor()) handleColorAction();  // detect color lines on the floor for turns
  if (turningInProgress) completedTurn(); // function to detect completed turns

  if (obstacleDetected()) handleEvasion();  // detect obstacles and evade accordingly
  
  if (parkingMode == true) parkingManeuver(); // park after 3 laps

  //Serial.println(1000/(millis()-lastUpdateTime));

  lastUpdateTime = now; // updates the time for next iteration
}
 
// Functions
 
// Function for a non-blocking delay
// Only executes the updateOrientation function
void safeDelay(unsigned long ms) {
  unsigned long startDelay = micros();  // sets the start time
  unsigned long lastUpdateTimeD = 0UL; // para controlar la frecuencia de updateOrientation

  while ((micros() - startDelay) < ms*1000UL) {
    unsigned long nowD = micros(); // updates current time
    if (nowD - lastUpdateTimeD > 25000UL) {
      updateOrientation();  // updates orientation
      Serial.print("Remaining time: "); // debugging
      Serial.print((micros() - startDelay));
      Serial.println(" µs");
      lastUpdateTimeD = nowD; // updates the time for next iteration
    }
  }
  Serial.print("Finnished Delay----------------------------");
}

void safeDelayOrientation(unsigned long ms) {
  unsigned long startDelay = micros();  // sets the start time
  unsigned long lastUpdateTimeA = 0UL; // para controlar la frecuencia de updateOrientation

  while ((micros() - startDelay) < ms*1000UL) {
    unsigned long nowA = micros(); // updates current time
    if (nowA - lastUpdateTimeA > 25000UL) {
      updateOrientation();  // updates orientation
      keepOrientation();
      Serial.print("Remaining time: "); // debugging
      Serial.print((micros() - startDelay));
      Serial.println(" µs");
      lastUpdateTimeA = nowA; // updates the time for next iteration
    }
  }
  Serial.print("Finnished Delay----------------------------");
}

bool safeDelayEvasion(unsigned long ms) {
  unsigned long startDelay = micros();  // tiempo de inicio
  unsigned long lastUpdateTimeDE = 0UL; // para controlar la frecuencia de updateOrientation

  while ((micros() - startDelay) < ms * 1000UL) {
    unsigned long nowDE = micros();

    // Solo actualiza orientación cada 25 ms (25000 µs)
    if (nowDE - lastUpdateTimeDE >= 25000UL) {
      driveForward(motorSpeed);
      updateOrientation();
      lastUpdateTimeDE = nowDE;
    }

    if (obstacleDetected()) {
      handleEvasion();
      return true;  
    }

    delay(3);

    Serial.print("Remaining time: ");
    Serial.print(nowDE - startDelay);
    Serial.println(" µs");
  }

  Serial.println("Finished Delay-------------------- EVASION");
  return false; // si no hubo bloque, devuelve false
}


// Function for a non-blocking delay
bool safeDelayColor(unsigned long ms) {
  unsigned long startDelay = micros();  // tiempo de inicio
  unsigned long lastUpdateTimeDC = 0UL; // para controlar la frecuencia de updateOrientation

  while ((micros() - startDelay) < ms * 1000UL) {
    unsigned long nowDC = micros();

    // Solo actualiza orientación cada 25 ms (25000 µs)
    if (nowDC - lastUpdateTimeDC >= 25000UL) {
      updateOrientation();
      lastUpdateTimeDC = nowDC;
    }

    if (detectFloorColor()) {
      handleColorAction();
      return true;  
    }

    delay(3);

    Serial.print("Remaining time: ");
    Serial.print(nowDC - startDelay);
    Serial.println(" µs");
  }

  Serial.println("Finished Delay-------------------- COLOR");
  return false; // si no hubo color, devuelve false
}

// SETUP FUNCTIONS
 
// Setup for Mobility Functionalities
void initMovement() {
  // DC Motor PWM pins as OUTPUT
  pinMode(MOTOR_INA_PWM, OUTPUT);
  pinMode(MOTOR_INB_PWM, OUTPUT);
  // Attach pin to the servo
  steeringServo.attach(SERVO_PIN);
  setSteeringAngle(SERVO_STRAIGHT); // set steering angle to straight in the setup
  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING); // attach the interruption to the ISR, that counts the pulses
  Serial.println("Movement initialized...");
}
 
// Setup for Orientation Functionalities
void initOrientation() {
  // LIMPIAR I2C
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);

  if (digitalRead(SDA) == LOW) {
    for (int i = 0; i<9; i++) {
      digitalWrite(SCL, HIGH);
      delayMicroseconds(5);
      digitalWrite(SCL, LOW);
      delayMicroseconds(5);
    }
  }
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(SDA, HIGH);

  pinMode(SDA, INPUT);
  pinMode(SDA, INPUT);

  Wire.begin(); // i2c connection to the MPU
  Wire.setWireTimeout(3000, true); // 3 ms timeout, reset bus on timeout
  while (!mpu.begin()) {
   Serial.println("MPU6050 not found, trying again in 3 seconds...");
   delay(3000);
  }
  Serial.println("MPU6050 initialized succesfully.");
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);  // sets the accelerometer's measurement range to ±8g
  mpu.setGyroRange(MPU6050_RANGE_250_DEG); // sets the gyroscope's measurement range to ±500 degrees/second.
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ); // configures the DLPF bandwidth to 94 Hz, to reduce high-frequency noise.
  delay(250); // brief pause for stabilization
 
  // MPU6050 calibration
  float sum = 0.0;
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.z;
    delay(5);
  }
  gyroZ_offset = sum / samples; // gets the average yaw offset in the static robot
  Serial.print("MPU Calibration completed.  Calculated offset: ");
  Serial.println(gyroZ_offset);
  Serial.println("Orientation control fully initialized...");
}
 
// Setup for Color Detection with TCS color sensors
void initColorSensors() {
  Serial.println("Iniciando sensores de color.");
  floorTcs.begin(); // start i2c tcs color sensor
  Serial.println("Color sensors initialized...");
}
 
// Setup for Ultrasonic Sensors
void initUltrasonic() {
  // No setup needed; sonars declared in the header
  Serial.println("Ultrasonic sensor initialized...");
}
 
 // Setup for OpenMV
void initVision() {
  Serial1.begin(115200);
  // while(!Serial1) delay(100);
  while(!Serial1.available()) delay(1000);
  Serial1.flush();
  delay(100);
  Serial.println("Artificial vision initialized...");
}

// Setup for State Logic Functionalities
void initStateLogic() {
  setTargetYaw(0.0);
  Serial.println("State logic initialized...");
}
 
void initHeadlights(int ledBrightness) {
  analogWrite(LED_HEADLIGHT_PWM, ledBrightness);
  delay(100);
  Serial.print("Headlights initialized...");
}

// Start button function.
// Blocks the program until the button is pressed.
void waitForStartButton() {
  pinMode(buttonPin, INPUT);  // configures the button and led pin
  pinMode(ledPin, OUTPUT);
  Serial.println("Ready for initiation. Waiting for button press...");
  digitalWrite(ledPin, HIGH); // turns on the LED indicator
 
  while (!digitalRead(buttonPin)) { // while the button is not pressed
    delay(5);
  }
 
  delay(1000);
  digitalWrite(ledPin, LOW);  // turns off the LED indicator
}
 
// Movement Functions
 
// Drive forwards at a specific speed
void driveForward(int speed) {
  speed = constrain(speed, 0, 210);
  analogWrite(MOTOR_INA_PWM, speed);  // sets the Motor INA to the speed PWM signal
  digitalWrite(MOTOR_INB_PWM, LOW); // sets the Motor INB to LOW (0 PWM)
}
 
// Drive backwards at a specific speed
void driveBackward(int speed) {
  // speed = constrain(speed, 0, 210);
  digitalWrite(MOTOR_INA_PWM, LOW);
  digitalWrite(MOTOR_INB_PWM, speed);
}

void driveBackwardSlow(int speed) {
  speed = constrain(speed, 0, 210);
  digitalWrite(MOTOR_INA_PWM, LOW);
  analogWrite(MOTOR_INB_PWM, speed);
}
 
// Stops motors forcefully
void stopBrake() {
  digitalWrite(MOTOR_INA_PWM, HIGH); // sets both input pins to HIGH, to create a short-circuit braking effect
  digitalWrite(MOTOR_INB_PWM, HIGH);
}

// Stops motors forcefully
void stopMotors() {
  digitalWrite(MOTOR_INA_PWM, LOW); // sets both input pins to HIGH, to create a short-circuit braking effect
  digitalWrite(MOTOR_INB_PWM, LOW);
}
 
// Function for controlling angular position of front steering wheels with attached servomotor
void setSteeringAngle(int angle) {
  angle = constrain(angle, SERVO_LEFT, SERVO_RIGHT);  // constrains the angle to limit the maximum and minimum servo angles
  if (DR == -1) {
    angle = (SERVO_STRAIGHT+90)-angle;
  }
  steeringServo.write(angle); // writes the given angle to the servo motor

  Serial.print("Servo angle set to: "); // debugging
  Serial.print(angle);
  Serial.println("°"); // prints the servo angle to the serial monitor
}
 
// Encoder Interrupt Service Routine to count pulses
void encoderISR() {
  encoderPulseCount++;
}

// Function to move a specific distance (cm) while keeping orientation
void encoderDelayOrientation(unsigned long cm) {
  encoderPulseCount = 0; // Reset encoder pulse count
  int pulsesRequired = PULSES_PER_CM * 3 * cm; // Calculate required pulses
  Serial.print("PULSES REQUIRED ORIENTATION: ");
  Serial.println(pulsesRequired);

  unsigned long lastUpdateTimeEO = 0UL; // Track last orientation update

  while (1) {
    unsigned long nowEO = micros();

    // Update orientation only every 25 ms
    if (nowEO - lastUpdateTimeEO >= 25000UL) {
      updateOrientation();
      lastUpdateTimeEO = nowEO;
    }

    keepOrientation();   // Maintain orientation
    delay(3);            // Small delay to prevent CPU overload

    Serial.print("Missing pulses: ");
    Serial.println((pulsesRequired - encoderPulseCount + 2));

    // Exit loop when required pulses are reached
    if (((pulsesRequired - encoderPulseCount) + 10 <= 10) || ((pulsesRequired - encoderPulseCount) > 30000000UL)) {
      break;
    }
  }
  Serial.println("Finished Encoder Delay Orientation");
}

// Function to move a specific distance (cm) without orientation correction
void encoderDelay(unsigned long cm) {
  encoderPulseCount = 0; // Reset encoder pulse count
  int pulsesRequired = PULSES_PER_CM * 3 * cm; // Calculate required pulses
  Serial.print("PULSES REQUIRED: ");
  Serial.println(pulsesRequired);

  unsigned long lastUpdateTimeE = 0UL; // Track last orientation update

  while (1) {
    unsigned long nowE = micros();

    // Update orientation only every 25 ms
    if (nowE - lastUpdateTimeE >= 25000UL) {
      updateOrientation();
      lastUpdateTimeE = nowE;
    }

    delay(3); // Small delay to prevent CPU overload

    Serial.print("Missing pulses: ");
    Serial.println((pulsesRequired - encoderPulseCount + 2));

    // Exit loop when required pulses are reached
    if (((pulsesRequired - encoderPulseCount) + 10 <= 10) || ((pulsesRequired - encoderPulseCount) > 30000000UL)) {
      break;
    }
  }
  Serial.println("Finished Encoder Delay");
}

// Function for movement with obstacle detection and evasion
bool safeDelayEvasionEncoder(unsigned long cm) {
  encoderPulseCount = 0;  // Reset encoder pulse count
  int pulsesRequired = PULSES_PER_CM * 3 * cm; // Calculate required pulses
  Serial.print("PULSES REQUIRED: ");
  Serial.println(pulsesRequired);

  bool obstacleFound = false;
  unsigned long lastUpdateTimeEE = 0UL; // Track last orientation update

  while (1) {
    unsigned long nowEE = micros();

    // Update orientation only every 25 ms
    if (nowEE - lastUpdateTimeEE >= 25000UL) {
      updateOrientation();
      lastUpdateTimeEE = nowEE;
    }

    keepOrientation(); // Maintain orientation
    delay(5);

    // If obstacle detected, handle evasion
    if (obstacleDetected()) {
      Serial.print("An obstacle was detected during evasionDelay");
      handleEvasion();
      obstacleFound = true;
      Serial.println("obstacleFound = TRUE");
    }

    Serial.print("Remaining steps: ");
    Serial.print((pulsesRequired - encoderPulseCount + 2));
    Serial.println(" pulses");

    delay(5);

    // Exit loop when required pulses are reached
    if (((pulsesRequired - encoderPulseCount) + 10 <= 10) || ((pulsesRequired - encoderPulseCount) > 30000000UL)) {
      break;
    }
  }

  Serial.println("Finished Delay Encoder");
  return obstacleFound;
}

// Parallel parking maneuver
void parkingManeuver() {
  setSteeringAngle(SERVO_STRAIGHT);
  delay(1000);

  if (parkingManeuverBlockDetection()) {
    setSteeringAngle(SERVO_STRAIGHT);
    digitalWrite(ledPin, HIGH);
    delay(1000);
    driveBackward(parkingSpeed);
    DR = -1;
    safeDelayOrientation(4000);
    stopBrake();
    DR = 1;
    delay(700);
    yaw = turnTargetYaw;  // resets the yaw
    delay(500);

    if (direction == +1) { //NEAR =======================================================================================================PP1
        int distance = sonarLeft.convert_cm(sonarLeft.ping_median(5));
        int a_cm = (distance - 72);
        int b_cm = 75;
        int c_cm;
        int angle;
        int turnDirection;

        delay(100);
        driveForward(parkingSpeed);

        Serial.print(a_cm);
        Serial.println(" - Step1Done (a_cm)...");
        // Checking turn direction
        if  (a_cm > 0) { // Close to wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = 1;
        }
        else if (a_cm < 0){ // Far from wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = -1;
        } else { 
          c_cm = b_cm; // No amount of diagonal movement
          turnDirection = 0;
        }
        Serial.print("TurnDirection: ");
        Serial.print(turnDirection);
        Serial.print(" --- c_cm: ");
        Serial.print(c_cm);
        Serial.println(" - Step2Done");

        if (turnDirection != 0) { // If diagonal movement is required
          float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
          Serial.print("Tan: ");
          Serial.print(tangent);
          angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
          Serial.print(" --- TanAngle: ");
          Serial.print(angle);
          turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to the required angle, according to direction required to turn
          setTargetYaw(turnTargetYaw); // Applies the target yaw
          Serial.print("TargetYaw: ");
          Serial.print(turnTargetYaw);
        } else { // No angle was required
          Serial.print(" - No angle required - ");
        }

        Serial.println(" --- Step3Done");
        // Parking
        driveForward(parkingSpeed);
        Serial.println("Accelerating");

        encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
        stopBrake();  // Stops the motors

        if (turnDirection != 0) { // Resets angles when distance is complete
          turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // Resets the target yaw
          setTargetYaw(turnTargetYaw); // Applies the target yaw
        }
          
        driveForward(parkingSpeed);

        encoderDelayOrientation(38); // Waits until the defined distance is complete
        stopBrake();  // Stops the motors

        setSteeringAngle(SERVO_STRAIGHT); // Resets Servo Angle
        
        //Defining math variables
        distance = sonarRight.convert_cm(sonarRight.ping_median(5));
        a_cm = (distance - 59);
        b_cm = 34;
        c_cm;
        angle;
        turnDirection;

        Serial.print(a_cm);
        Serial.println(" - Step1Done (a_cm)...");
        // Checking turn direction
        if  (a_cm > 0) { // Close to wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = -1;
        }
        else if (a_cm < 0){ // Far from wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = 1;
        } else { 
          c_cm = b_cm; // No amount of diagonal movement
          turnDirection = 0;
        }
        Serial.print("TurnDirection: ");
        Serial.print(turnDirection);
        Serial.print(" --- c_cm: ");
        Serial.print(c_cm);
        Serial.println(" - Step2Done");

        if (turnDirection != 0) { // If diagonal movement is required
          float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
          Serial.print("Tan: ");
          Serial.print(tangent);
          angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
          Serial.print(" --- TanAngle: ");
          Serial.print(angle);
          turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to the required angle, according to direction required to turn
          setTargetYaw(turnTargetYaw); // Applies the target yaw
          Serial.print("TargetYaw: ");
          Serial.print(turnTargetYaw);
        } else { // No angle was required
          Serial.print(" - No angle required - ");
        }

        Serial.println(" --- Step3Done");
        // Parking
        driveForward(parkingSpeed);
        Serial.println("Accelerating");

        encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
        stopBrake();  // Stops the motors

        if (turnDirection != 0) { // Resets angles when distance is complete
          turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // Resets the target yaw
          setTargetYaw(turnTargetYaw); // Applies the target yaw
        }
          
        driveForward(parkingSpeed);
        
        encoderDelayOrientation(35); // Waits until the defined distance is complete
        stopBrake();
        safeDelay(500);
        setSteeringAngle(SERVO_STRAIGHT-3); // Resets Servo Angle
        safeDelay(500);
        driveBackwardSlow(BackSlow1);
        DR = -1;           
        encoderDelayOrientation(62); // Waits until the defined distance is complete (antes era 54)
        DR = 1;  
        stopBrake();  // stops the motors
        safeDelay(500);

        // Al movimiento de aquí arriba, eliminar unos 5 pulsos.
        stopBrake();  // stops the motors
        safeDelay(800);

        distance = sonarLeft.convert_cm(sonarLeft.ping_median(5));
        safeDelay(200);

        int dif = 0;
        int difDis = 0;

        if (distance >= 21 && distance <= 24) {
          dif = distance - 24;
          delay(200);
          // difDis = 0;
        } else if (distance > 24 && distance < 27) {
          difDis = 2;
          // dif = 0;
        } else if (distance >= 27) {
          dif = 2;
          difDis = 2;
        } else if (distance >= 29) {
          dif = 3;
          difDis = 2;
        } else {
          difDis = -2;
          // dif = 0;
        }

        Serial.println(dif);
        Serial.println(difDis);
        safeDelay(350);

        // Misma maniobra, con correcciones:
        // Avanza hacia adelante con una corrección (si está cerca, no avanza tanto (o avanza menos); si está lejos, avanza más pulsos)
        driveForward(80);
        encoderDelayOrientation(10+difDis); // 13 es 7 + los 5 que se eliminaron arriba
        stopBrake();
        safeDelay(500);

        // Se mete al parking
        steeringServo.write(SERVO_STRAIGHT-55);
        safeDelay(500);
        driveBackwardSlow(BackSlow1);
        encoderDelay(23+dif);
        stopBrake();
        safeDelay(500);

        steeringServo.write(SERVO_STRAIGHT+55);
        safeDelay(500);
        driveBackwardSlow(BackSlow2);
        while (getAbsoluteYawError() > 22) {
          safeDelay(20);
        }
        driveBackwardSlow(BackSlow1);
        while(getAbsoluteYawError() > 5) {
          safeDelay(20);
        }

        delay(50);
        stopBrake();
        delay(300);
        setSteeringAngle(SERVO_STRAIGHT);
        while (1);


    } else if (direction == -1) { //far ==========================================================================================pp2
        int distance = sonarRight.convert_cm(sonarRight.ping_median(5));
      
        int a_cm = (distance - 76);
        int b_cm = 77;
        int c_cm;
        int angle;
        int turnDirection;

        delay(100);
        driveForward(parkingSpeed);

        Serial.print(a_cm);
        Serial.println(" - Step1Done (a_cm)...");
        // Checking turn direction
        if  (a_cm > 0) { // Close to wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = 1;
        }
        else if (a_cm < 0){ // Far from wall
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
          turnDirection = -1;
        } else { 
          c_cm = b_cm; // No amount of diagonal movement
          turnDirection = 0;
        }
        Serial.print("TurnDirection: ");
        Serial.print(turnDirection);
        Serial.print(" --- c_cm: ");
        Serial.print(c_cm);
        Serial.println(" - Step2Done");

        if (turnDirection != 0) { // If diagonal movement is required
          float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
          Serial.print("Tan: ");
          Serial.print(tangent);
          angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
          Serial.print(" --- TanAngle: ");
          Serial.print(angle);
          turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to the required angle, according to direction required to turn
          setTargetYaw(turnTargetYaw); // Applies the target yaw
          Serial.print("TargetYaw: ");
          Serial.print(turnTargetYaw);
        } else { // No angle was required
          Serial.print(" - No angle required - ");
        }

        Serial.println(" --- Step3Done");
        // Parking
        driveForward(parkingSpeed);
        Serial.println("Accelerating");

        encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
        stopBrake();  // Stops the motors

        if (turnDirection != 0) { // Resets angles when distance is complete
          turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // Resets the target yaw
          setTargetYaw(turnTargetYaw); // Applies the target yaw
        }
          
        driveForward(parkingSpeed);

        encoderDelayOrientation(31); // Waits until the defined distance is complete
        stopBrake();  // Stops the motors

        delay(100);
        setSteeringAngle(SERVO_STRAIGHT);
        
        // Defines math variables
        distance = sonarLeft.convert_cm(sonarLeft.ping_median(5));
        a_cm = distance - 56;
        b_cm = 43;
        c_cm;
        angle;
        turnDirection;
        
        Serial.print(a_cm);
        Serial.println(" - Step1Done");

        if  (a_cm > 0) { // Far from parking
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculating diagonal distance
          turnDirection = -1;
        }
        else if (a_cm < 0){ // Near to parking
          c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculating diagonal distance
          turnDirection = 1;
        } else { // Perfect distance
          c_cm = b_cm; // No diagonal distance
          turnDirection = 0;
        }
        Serial.print("TurnDirection: ");
        Serial.print(turnDirection);
        Serial.print(" --- c_cm: ");
        Serial.print(c_cm);
        Serial.println(" - Step2Done");

        if (turnDirection != 0) { // If diagonal movement is required
          float tangent = ((float)abs(a_cm)/b_cm); // Calculates tanglent
          Serial.print("Tan: ");
          Serial.print(tangent);
          angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculates required steering angle
          Serial.print(" --- TanAngle: ");
          Serial.print(angle);
          turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to required angle, according to direction
          setTargetYaw(turnTargetYaw); // Applies target yaw
          Serial.print(" - TargetYaw: ");
          Serial.print(turnTargetYaw);
        } else { // No angle was required
          Serial.print(" - No angle required - ");
        }
        Serial.println(" --- Step3Done");
        // Parking
        driveForward(parkingSpeed);
        Serial.print("accelerating"); 

        encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
        //digitalWrite(ledPin, LOW);
        stopBrake();  // stops the motors

        if (turnDirection != 0) {
          turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // sets the target yaw to ± 90°, according to direction
          setTargetYaw(turnTargetYaw);
        }
        // Distance to travel for block signature

        driveForward(parkingSpeed);
        encoderDelayOrientation(31); // Waits until the defined distance is complete (antes 34 igual que arriba)

        //encoderDelayOrientation(requiredDistanceForSignature); // Waits until the defined distance is complete
        stopBrake();  // stops the motors
        delay(500);
      
        // Al movimiento de aquí arriba, eliminar unos 5 pulsos.

        stopBrake();  // stops the motors
        delay(800);

        distance = sonarRight.convert_cm(sonarRight.ping_median(5));
        safeDelay(200);

        int dif = 0;
        int difDis = 0;

        if (distance >= 21 && distance <= 24) {
          dif = distance - 24;
          safeDelay(200);
          // difDis = 0;
        } else if (distance > 24 && distance < 27) {
          difDis = 2;
          // dif = 0;
        } else if (distance >= 27) {
          dif = 2;
          difDis = 2;
        } else if (distance >= 29) {
          dif = 3;
          difDis = 2;
        } else {
          difDis = -2;
          // dif = 0;
        }

        Serial.println(dif);
        Serial.println(difDis);
        safeDelay(350);

        // Misma maniobra, con correcciones:
        // Avanza hacia adelante con una corrección (si está cerca, no avanza tanto (o avanza menos); si está lejos, avanza más pulsos)
        driveForward(80);
        encoderDelayOrientation(10+difDis); // 13 es 7 + los 5 que se eliminaron arriba
        stopBrake();
        safeDelay(500);

        // Se mete al parking
        steeringServo.write(SERVO_STRAIGHT+55);
        safeDelay(500);
        driveBackwardSlow(BackSlow1);
        encoderDelay(21+dif);
        stopBrake();
        safeDelay(500);

        steeringServo.write(SERVO_STRAIGHT-55);
        safeDelay(500);
        driveBackwardSlow(BackSlow2);
        while (getAbsoluteYawError() > 22) {
          safeDelay(20);
        }
        driveBackwardSlow(BackSlow1);
        while(getAbsoluteYawError() > 5) {
          safeDelay(20);
        }

        delay(50);
        stopBrake();
        delay(300);
        setSteeringAngle(SERVO_STRAIGHT);
        while (1);
    }
  }
  
  setSteeringAngle(SERVO_STRAIGHT);
  delay(700);
  DR = -1;    
  driveBackward(parkingSpeed);
  safeDelayOrientation(4000);
  stopBrake();
  DR = 1; 
  setSteeringAngle(SERVO_STRAIGHT);   
  delay(1000);
  turnTargetYaw = 0;
  yaw = turnTargetYaw;
  delay(300);

  // The parking is near =======================================================================================================================pp3
  if (direction == 1) {
    setSteeringAngle(SERVO_STRAIGHT); // Resets Servo Angle
    //Defining math variables
    int distance = sonarLeft.convert_cm(sonarLeft.ping_median(5));
    int a_cm = distance - 24;
    int b_cm = 75;
    int c_cm;
    int angle;
    int turnDirection;

    Serial.print(a_cm);
    Serial.println(" - Step1Done (a_cm)...");
    // Checking turn direction
    if  (a_cm > 0) { // Close to wall
      c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
      turnDirection = 1;
    }
    else if (a_cm < 0){ // Far from wall
      c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
      turnDirection = -1;
    } else { 
      c_cm = b_cm; // No amount of diagonal movement
      turnDirection = 0;
    }
    Serial.print("TurnDirection: ");
    Serial.print(turnDirection);
    Serial.print(" --- c_cm: ");
    Serial.print(c_cm);
    Serial.println(" - Step2Done");

    if (turnDirection != 0) { // If diagonal movement is required
      float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
      Serial.print("Tan: ");
      Serial.print(tangent);
      angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
      Serial.print(" --- TanAngle: ");
      Serial.print(angle);
      turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to the required angle, according to direction required to turn
      setTargetYaw(turnTargetYaw); // Applies the target yaw
      Serial.print("TargetYaw: ");
      Serial.print(turnTargetYaw);
    } else { // No angle was required
      Serial.print(" - No angle required - ");
    }

    Serial.println(" --- Step3Done");
    // Parking
    driveForward(parkingSpeed);
    Serial.println("Accelerating");

    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
    stopBrake();  // Stops the motors

    if (turnDirection != 0) { // Resets angles when distance is complete
      turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // Resets the target yaw
      setTargetYaw(turnTargetYaw); // Applies the target yaw
    }
      
    driveForward(parkingSpeed);
    encoderDelayOrientation(45); // Waits until the defined distance is complete (antes 57)
    stopBrake();  // stops the motors
    safeDelay(100);

    // Al movimiento de aquí arriba, eliminar unos 5 pulsos.
    stopBrake();  // stops the motors
    safeDelay(800);

    distance = sonarLeft.convert_cm(sonarLeft.ping_median(5));
    safeDelay(200);

    int dif = 0;
    int difDis = 0;

    if (distance >= 21 && distance <= 24) {
      dif = distance - 24;
      safeDelay(200);
      // difDis = 0;
    } else if (distance > 24 && distance < 27) {
      difDis = 2;
      // dif = 0;
    } else if (distance >= 27) {
      dif = 2;
      difDis = 2;
    } else if (distance >= 29) {
      dif = 3;
      difDis = 2;
    } else {
      difDis = -2;
      // dif = 0;
    }

    Serial.println(dif);
    Serial.println(difDis);
    safeDelay(350);

    // Misma maniobra, con correcciones:
    // Avanza hacia adelante con una corrección (si está cerca, no avanza tanto (o avanza menos); si está lejos, avanza más pulsos)
    driveForward(80);
    encoderDelayOrientation(13+difDis); // 13 es 7 + los 5 que se eliminaron arriba
    stopBrake();
    safeDelay(500);

    // Se mete al parking
    steeringServo.write(SERVO_STRAIGHT-55);
    safeDelay(500);
    driveBackwardSlow(BackSlow1);
    encoderDelay(25+dif);
    stopBrake();
    safeDelay(500);

    steeringServo.write(SERVO_STRAIGHT+55);
    safeDelay(500);
    driveBackwardSlow(BackSlow2);
    while (getAbsoluteYawError() > 22) {
      safeDelay(20);
    }
    driveBackwardSlow(BackSlow1);
    while(getAbsoluteYawError() > 4) {
      safeDelay(20);
    }

    delay(50);
    stopBrake();
    delay(300);
    setSteeringAngle(SERVO_STRAIGHT);
    while (1);

  }
  // Parking is far =======================================================================================================================pp4
  if (direction == -1) {
    delay(400);
    setSteeringAngle(SERVO_STRAIGHT);
    // Defines math variables
    int distance = sonarRight.convert_cm(sonarRight.ping_median(5));
    int a_cm = distance - 29;
    int b_cm = 42;
    int c_cm;
    int angle;
    int turnDirection;
    
    Serial.print(a_cm);
    Serial.println(" - Step1Done");

    if  (a_cm > 0) { // Far from parking
      c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculating diagonal distance
      turnDirection = 1;
    }
    else if (a_cm < 0){ // Near to parking
      c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculating diagonal distance
      turnDirection = -1;
    } else { // Perfect distance
      c_cm = b_cm; // No diagonal distance
      turnDirection = 0;
    }
    Serial.print("TurnDirection: ");
    Serial.print(turnDirection);
    Serial.print(" --- c_cm: ");
    Serial.print(c_cm);
    Serial.println(" - Step2Done");

    if (turnDirection != 0) { // If diagonal movement is required
      float tangent = ((float)abs(a_cm)/b_cm); // Calculates tanglent
      Serial.print("Tan: ");
      Serial.print(tangent);
      angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculates required steering angle
      Serial.print(" --- TanAngle: ");
      Serial.print(angle);
      turnTargetYaw = (turnTargetYaw + (angle*direction*turnDirection));  // Sets the target yaw to required angle, according to direction
      setTargetYaw(turnTargetYaw); // Applies target yaw
      Serial.print(" - TargetYaw: ");
      Serial.print(turnTargetYaw);
    } else { // No angle was required
      Serial.print(" - No angle required - ");
    }
    Serial.println(" --- Step3Done");
    // Parking
    driveForward(parkingSpeed);
    Serial.print("accelerating"); 

    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete
    //digitalWrite(ledPin, LOW);
    stopBrake();  // stops the motors

    if (turnDirection != 0) {
      turnTargetYaw = (turnTargetYaw - (angle*direction*turnDirection));  // sets the target yaw to ± 90°, according to direction
      setTargetYaw(turnTargetYaw);
    }
    // Distance to travel for block signature

    driveForward(parkingSpeed);
    encoderDelayOrientation(140); // antes 147

    //encoderDelayOrientation(requiredDistanceForSignature); // Waits until the defined distance is complete
    stopBrake();  // stops the motors
    safeDelay(500);

    // Al movimiento de aquí arriba, eliminar unos 5 pulsos.

    stopBrake();  // stops the motors
    safeDelay(800);

    distance = sonarRight.convert_cm(sonarRight.ping_median(5));
    safeDelay(200);

    int dif = 0;
    int difDis = 0;

    if (distance >= 21 && distance <= 24) {
      dif = distance - 24;
      safeDelay(200);
      // difDis = 0;
    } else if (distance > 24 && distance < 27) {
      difDis = 2;
      // dif = 0;
    } else if (distance >= 27) {
      dif = 2;
      difDis = 2;
    } else if (distance >= 29) {
      dif = 3;
      difDis = 2;
    } else {
      difDis = -2;
      // dif = 0;
    }

    Serial.println(dif);
    Serial.println(difDis);
    safeDelay(350);

    // Misma maniobra, con correcciones:
    // Avanza hacia adelante con una corrección (si está cerca, no avanza tanto (o avanza menos); si está lejos, avanza más pulsos)
    driveForward(80);
    encoderDelayOrientation(11+difDis); // 13 es 7 + los 5 que se eliminaron arriba
    stopBrake();
    safeDelay(500);

    // Se mete al parking
    steeringServo.write(SERVO_STRAIGHT+55); 
    safeDelay(500);
    driveBackwardSlow(BackSlow1);
    encoderDelay(22+dif);
    stopBrake();
    safeDelay(500);

    steeringServo.write(SERVO_STRAIGHT-55);
    safeDelay(500);
    driveBackwardSlow(BackSlow2);
    while (getAbsoluteYawError() > 22) {
      safeDelay(20);
    }
    driveBackwardSlow(BackSlow1);
    while(getAbsoluteYawError() > 3) {
      safeDelay(20);
    }

    delay(50);
    stopBrake();
    delay(300);
    setSteeringAngle(SERVO_STRAIGHT);
    while (1);
  }
}

bool parkingManeuverBlockDetection() {
  delay(100);  
  yaw = turnTargetYaw;
  delay(100);  
  
  NewPing sonar = (direction < 0) ? sonarRight : sonarLeft; // according to the direction, decides which ultrasonic sensor to use
  int distance = getDistance(sonar);  // gets the distance to the wall, and acts accordingly

  if(distance < 45 && distance != 0) {
    int a_cm = 50 - distance;
    int b_cm = 20;
    int c_cm;
    int angle;
    
    delay(100);
    
    c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
    
    float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
    angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
    turnTargetYaw = (turnTargetYaw + (angle*-direction));  // Sets the target yaw to the required angle, according to direction required to turn
    setTargetYaw(turnTargetYaw); // Applies the target yaw

    driveForward(motorSpeed);
    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete

    turnTargetYaw = (turnTargetYaw - (angle*-direction));  // Resets the target yaw
    setTargetYaw(turnTargetYaw); // Applies the target yaw
    Serial.println("Done");
    encoderDelayOrientation(30); // avanzado 55 cm.
  } else {
    driveForward(parkingSpeed);
    encoderDelayOrientation(53); // avanzado 55 cm.
  }
  stopBrake();
  delay(1000);

  // 1. Indicar a la cámara que desactive el filtro y_threshold para aparcamiento
  // Serial2.print("P"); 
  delay(50); // Pequeña pausa para asegurar la recepción por UART

  // 2. Descartar lecturas viejas del buffer serial antes de leer
  while(Serial2.available() > 0) Serial2.read(); 

  // 3. Tomar lecturas con el nuevo modo activo
  readVision();
  delay(500);
  readVision();

  // 4. Restaurar el modo normal con y_threshold para el resto del circuito
  // Serial2.print("N");

  // 5. Evaluación de la lógica de detección
  if (visionCommand != 'R' && visionCommand != 'G') {
    return false; // Sin bloques detectados
  }
  
  if (direction == +1 && visionCommand == 'R') {
    return true;
  } else if (direction == -1 && visionCommand == 'G') {
    return true;
  } else {
    return false;
  }
}

// Orientation Functions
 
// Function to get the accumulated yaw angle
void updateOrientation() {
  unsigned long now = micros();
  float dt = (now - lastUpdateOrientationTime) / 1000000.0;  // segundos

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);  // Obtener los datos del sensor

  float gyroZ = g.gyro.z;

  // Validar que la lectura del giroscopio Z sea válida
  if (!isnan(gyroZ) && abs(gyroZ) < 10.0) {  // Filtra valores absurdos
    sensorFailCount = 0;  // Resetear contador de fallos

    float gyroZ_deg = (gyroZ - gyroZ_offset) * 57.295779513;

    if (abs(gyroZ_deg) > 0.1) {  
      yaw += gyroZ_deg * dt;  
    }

  } else {
    sensorFailCount++;
    Serial.print("Lectura inválida del giroscopio (Z): ");
    Serial.println(gyroZ, 6);

    if (sensorFailCount >= maxSensorFails) {
      Serial.println("Demasiados fallos consecutivos del MPU. Verifica conexión o reinicia.");
      mpu.begin();
      sensorFailCount = 0;
    }
  }

  lastUpdateOrientationTime = now;  // Siempre actualizar el tiempo
}
/*
// Function to apply the PID control for orientation correction
void keepOrientation() {
  float error = targetYaw - yaw;  // calculates the error in orientation
  float derivative = error - previousError; // error change over time
  int correction = SERVO_STRAIGHT - (int)(Kp * error + Kd * derivative);  // correction applying PID control
  setSteeringAngle(correction); // sets the servo angle to correct the error
  previousError = error;  // updates previous error
}
*/

bool suavizadoActivo = false;
const float MAX_STEP_PER_CALL = 2.0;   // Máximo cambio de ángulo por ciclo mientras el flag está activo

// Llama a esta función cuando quieras iniciar un giro suave (ej. al detectar línea o cambiar objetivo)
void activateSoftCorrection() {
  suavizadoActivo = true;
}

// Revisa si ya venció el tiempo del flag y lo apaga
void updateSoftCorrectionFlag() {
  if (suavizadoActivo && (getAbsoluteYawError() < 3.0)) {
    suavizadoActivo = false;
  }
}

// Function to apply the PID control for orientation correction
void keepOrientation() {
  static float prevCorrection = SERVO_STRAIGHT;

  updateSoftCorrectionFlag();

  float error = targetYaw - yaw;                    // calculates the error in orientation
  float derivative = error - previousError;         // error change over time
  float targetCorrection = (float)SERVO_STRAIGHT - (Kp * error + Kd * derivative);

  int correction;
  if (suavizadoActivo) {
    // Suaviza el movimiento del servo mientras el flag está encendido
    float delta = constrain(targetCorrection - prevCorrection, -MAX_STEP_PER_CALL, MAX_STEP_PER_CALL);
    correction = (int)roundf(prevCorrection + delta);
  } else {
    // Respuesta directa del PID una vez que se apaga el flag
    correction = (int)roundf(targetCorrection);
  }

  setSteeringAngle(correction); // sets the servo angle to correct the error

  prevCorrection = (float)correction;
  previousError = error;
}
 
// Function to change the target orientation for PID correction
void setTargetYaw(float angle_deg) {
  targetYaw = angle_deg;
}
 
// Function that returns the current accumulated yaw
float getCurrentYaw() {
  return yaw;
}
 
// Function that returns the absolute value of the difference between the target yaw and yaw.
float getAbsoluteYawError() {
  return abs(abs(targetYaw)-abs(yaw));
}
 
// Color Functions
 
// Function for orange and blue floor lines detection
bool detectFloorColor() {
  if (lapTurnCount == lapFinishedNumber) return false;
  uint16_t r,g,b,c;
  floorTcs.getRawData(&r,&g,&b,&c); // gets raw rgbc data from the sensor
  if (!c) return false; // avoid dividing by 0
  int rn=r*255/c, gn=g*255/c, bn=b*255/c; // normalizes values with the total light (c), for different light levels adaptability
 
  // Debugging for color sensor
  /*Serial.print("R: ");  Serial.println(rn);
  Serial.print("    G: ");  Serial.print(gn);
  Serial.print("    B: ");  Serial.println(bn);
  Serial.println("-------------------------------");*/
 
  // For the first lap turn, the first detected color defines the direction:
  if (lapTurnCount == 0 && bn>BLUE_BLUE_THRESHOLD && rn < BLUE_RED_THRESHOLD) {  // if blue color is detected
    direction = -1; // blue: counter-clockwise (-1)
    /*Serial.print("Direction set to: ");  // debugging
    Serial.println(direction);*/
    return true;
  } else if (lapTurnCount == 0 && rn>ORANGE_RED_THRESHOLD && gn<ORANGE_GREEN_THRESHOLD) { // if orange color is detected
    direction = +1; // orange: clockwise (+1)
    /*Serial.print("Direction set to: ");  // debugging
    Serial.println(direction);*/
    return true;
  }

  if (direction<0 && bn>BLUE_BLUE_THRESHOLD && rn < BLUE_RED_THRESHOLD ) {
    // Serial.println("BLUE color detected");
    return true;
    } // returns true if a color detection matches the threshold
  if (direction>0 && rn>ORANGE_RED_THRESHOLD && gn<ORANGE_GREEN_THRESHOLD) {
    // Serial.println("ORANGE color detected");
    return true;
    }
  return false;
}

void findCenter() {
  NewPing sonar = (direction < 0) ? sonarRight : sonarLeft; // according to the direction, decides which ultrasonic sensor to use
  int distance = getDistance(sonar);  // gets the distance to the wall, and acts accordingly
  int center = 44;

  if(abs(distance - center) > 3 && distance != 0) {
    int a_cm = center - distance;
    int b_cm = 10;
    int c_cm;
    int angle;

    suavizadoActivo = false;
    
    delay(75);
    
    c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
    float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
    angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
    if (a_cm < 0) {
      angle = -angle;
    }
    turnTargetYaw = (turnTargetYaw + (angle*-direction));  // Sets the target yaw to the required angle, according to direction required to turn
    setTargetYaw(turnTargetYaw); // Applies the target yaw

    driveForward(motorSpeed);
    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete

    turnTargetYaw = (turnTargetYaw - (angle*-direction));  // Resets the target yaw
    setTargetYaw(turnTargetYaw); // Applies the target yaw
    Serial.println("Done");
  }
}
 
// Function for turns when a color is detected
void handleColorAction() { 
  if (turnCooldown() && !turningInProgress) { // if a color is detected at the bottom, and there's no turning in progress...
    lapTurnCount++; // lap turn counting
    turningInProgress = true;
    digitalWrite(ledPin, HIGH); // turns on the LED for visualization of states
    forceRecentre();
    //constrainYaw();
    encoderDelayOrientation(20);
    resetYawCorrection();
    encoderDelayOrientation(15);    
    activateSoftCorrection();
    // Drives forward until the robot is near to the wall
    setSteeringAngle(SERVO_STRAIGHT);
    int df = sonarFront.ping_cm();
    safeDelay(10);
 
    while (df > 22 || df == 0) {  //25 OG
      df = getDistance(sonarFront); // updates the front distance
      keepOrientation();  // keeps the orientation
      safeDelay(10);  // brief delay
 
      Serial.print("Distance to the wall: ");  // debugging
      Serial.println(df);
    }
    stopBrake();  // stops the motors
   
    NewPing sonar = (direction < 0) ? sonarRight : sonarLeft; // according to the direction, decides which ultrasonic sensor to use
    int distance = getDistance(sonar);  // gets the distance to the wall, and acts accordingly

        // Si el primer intento falla (es 0), reintenta hasta 2 veces más
    if (distance == 0) {
      // Bucle para los reintentos (se ejecuta un máximo de 2 veces)
      for (int i = 0; i < 2; i++) {
        distance = getDistance(sonar); // Reintenta la medición
        if (distance != 0) {
          break; // Si se obtiene una medida válida, sale del bucle
        }
      }
    }
    safeDelay(50);

    if (distance < 19 && distance != 0) {  // if the distance to the wall is short,
      int correction;
      if(CrashCondition){
        correction = 22;
      } else {
        correction = 25;
      }
      turnTargetYaw = (turnTargetYaw + ((turnAngle + correction) * -direction));  // sets the target yaw to ± 90°, according to direction
      setTargetYaw(turnTargetYaw);
      lapTargetYaw = turnTargetYaw;

      setSteeringAngle(SERVO_STRAIGHT);
      safeDelay(50);
      driveBackward(motorSpeed);  // drives backwards in a calculated maneuver
      safeDelay(1000);
      stopBrake();
      safeDelay(200);
      driveForward(200);  // drives forward until it completes the turn
      int angle = (direction < 0) ? SERVO_LEFT-10 : SERVO_RIGHT+10; // sets the servo angle according to the direction
      steeringServo.write(angle);

      while(turningInProgress) {  // while the robot is turning,
        // keepOrientation();  // updates the orientation
        completedTurn();  // verifies if the turn was completed
        safeDelay(5);   // safeDelay updates the orientation
      }
      safeDelayOrientation(75);
      NewPing sonar = (direction < 0) ? sonarRight : sonarLeft; // according to the direction, decides which ultrasonic sensor to use
      int distance = getDistance(sonar);  // gets the distance to the wall, and acts accordingly
      bool needRecentre = false;
      if(abs(distance - 45) > 3 && distance != 0) {
        needRecentre = true;
      }
      if(CrashCondition || forceCorrection || needRecentre)   {
        driveBackward(250); // drives backwards to collide against the wall
        setSteeringAngle(SERVO_STRAIGHT);
        DR = -1;
        safeDelayOrientation(2000);
        DR = 1;
        stopMotors();
        forceCorrection = false;
        yaw = turnTargetYaw;  // resets the yaw
        setSteeringAngle(SERVO_STRAIGHT);      
        if (lapTurnCount == lapFinishedNumber) {
          safeDelay(750);
          stopMotors();
          delay(500);
          yaw = turnTargetYaw;
          parkingMode = true;
          digitalWrite(ledPin, LOW);
          parkingManeuver();
          return;
        } else {
          //safeDelayOrientation(500);
          Serial1.flush();
          lastTurnTime = micros();
          digitalWrite(ledPin, LOW); // turns off the LED for visualization of states
          //lapTargetYaw = turnTargetYaw;
          findCenter();
          driveForward(motorSpeed); // continues to drive forward
          return;
        }
      }
      lastTurnTime = micros();
      digitalWrite(ledPin, LOW); // turns off the LED for visualization of states
      Serial1.flush();
      //lapTargetYaw = turnTargetYaw;
      //findCenter();
      return;

    } else {  // if the robot is far from the wall
      int correction;
      if(CrashCondition){
        correction = 10; ////
      } else {
        correction = 8;
      }
      turnTargetYaw = (turnTargetYaw + ((turnAngle + correction) * -direction));  // sets the target yaw to ± 90°, according to direction
      setTargetYaw(turnTargetYaw);
      lapTargetYaw = turnTargetYaw;

      int angle = (direction < 0) ? SERVO_RIGHT+10 : SERVO_LEFT-10; // sets the servo angle according to the direction
      setSteeringAngle(SERVO_STRAIGHT); // drives backwards for 500 ms
      safeDelay(50);
      stopBrake();
      safeDelay(250);
      steeringServo.write(angle); // sets the servo to the modified sharper angle
      safeDelay(150);
      driveBackward(backwardSpeed); // drive backwards until the robot corrects its orientation

      while(turningInProgress) {  // while the robot is turning,
        // keepOrientation();  // updates the orientation
        completedTurn();  // verifies if the turn was completed
        safeDelay(5);   // safeDelay updates the orientation
      }
      Serial1.flush();
      NewPing sonar = (direction < 0) ? sonarRight : sonarLeft; // according to the direction, decides which ultrasonic sensor to use
      int distance = getDistance(sonar);  // gets the distance to the wall, and acts accordingly
      bool needRecentre = false;
      if(abs(distance - 45) > 3 && distance != 0) {
        needRecentre = true;
      }
      if(CrashCondition || forceCorrection || needRecentre) {
        setSteeringAngle(SERVO_STRAIGHT);
        driveBackward(250);
        safeDelay(1800);  // drives backwards to collide against the wall
        yaw = turnTargetYaw;  // and resets the yaw
        forceCorrection = false;
        if (lapTurnCount == lapFinishedNumber) {
          safeDelay(750);
          stopMotors();
          delay(500);
          yaw = turnTargetYaw;  // and resets the yaw
          parkingMode = true;
          digitalWrite(ledPin, LOW);
          parkingManeuver();
          return;
        } else {
          lastTurnTime = micros();
          digitalWrite(ledPin, LOW); // turns off the LED for visualization of states
          Serial1.flush();
          //lapTargetYaw = turnTargetYaw;
          findCenter();
          return;
        }
      } else if (distance > 35) { 
        setSteeringAngle(SERVO_STRAIGHT);
        driveBackward(backwardSpeed);
        safeDelay(500);
        if(distance > 60) safeDelay(200);
        stopBrake();
        safeDelay(500);
        turnTargetYaw = (turnTargetYaw + ((15) * -direction));  // sets the target yaw to ± 90°, according to direction
        setTargetYaw(turnTargetYaw);
        lastTurnTime = micros();
        digitalWrite(ledPin, LOW); // turns off the LED for visualization of states
        Serial1.flush();
        //lapTargetYaw = turnTargetYaw;
        //findCenter();
        return;
      } else {
        stopBrake();
        safeDelay(500);
        turnTargetYaw = (turnTargetYaw + ((15) * -direction));  // sets the target yaw to ± 90°, according to direction
        setTargetYaw(turnTargetYaw);
        lastTurnTime = micros();
        digitalWrite(ledPin, LOW); // turns off the LED for visualization of states
        Serial1.flush();
        //lapTargetYaw = turnTargetYaw;
        //findCenter();
        return;
      }
    }
   
  } else {
      return;
  }
}

void forceRecentre() {
  unsigned long now = millis(); 
  if (correctionAmount || correctionApplied || forceCorrection) return;
  // Aplicar la dirección del Yaw según el obstáculo
  if (lastSignature == SIGNATURE_GREEN && direction == -1) {
    setTargetYaw(lapTargetYaw - 16.0);
    activateSoftCorrection();
    forceCorrection = true;
    return;
  } else if (lastSignature == SIGNATURE_RED && direction == +1) {
    setTargetYaw(lapTargetYaw + 16.0);
        activateSoftCorrection();
    forceCorrection = true;
    return;
  } else if (lastSignature == SIGNATURE_GREEN && lapTurnCount == 0) {
    setTargetYaw(lapTargetYaw - 16.0);
    activateSoftCorrection();
    forceCorrection = true;
    return;
  } else if (lastSignature == SIGNATURE_RED && lapTurnCount == 0) {
    setTargetYaw(lapTargetYaw + 16.0);
    activateSoftCorrection();
    forceCorrection = true;
    return;  
  } else {
    return;
  }
  //lastUpdateTimeCorr = now;
}

void recentreIfNeeded() {
  unsigned long now = millis(); 
 
  if (now - lastUpdateTimeCorr < 500) return;  // Ejecuta cada medio segundo para evitar drift del MPU
 
    if (correctionApplied || forceCorrection) {
      // digitalWrite(ledPin, HIGH);
      return;  // Ya se aplicó corrección
    }

    int distanceWall = 0;

    if (lastSignature == SIGNATURE_RED) {
      distanceWall = sonarRight.ping_cm();
    } 
    else if (lastSignature == SIGNATURE_GREEN) {
      distanceWall = sonarLeft.ping_cm();
    } 
    else {
      return; // Si no es ni RED ni GREEN, no hace nada
    }

    if (lapTurnCount == 0) {
      if (lastSignature == SIGNATURE_GREEN) {
        setTargetYaw(-16);
      } else {
        setTargetYaw(16);
      }
      activateSoftCorrection();
      // digitalWrite(ledPin, HIGH);
      correctionApplied = true;
      lastUpdateTimeCorr = now;
      return;
    }
    if (lapTurnCount == 4 || lapTurnCount == 8) {
      correctionAmount = 16.0;

      // Aplicar la dirección del Yaw según el obstáculo
      if (lastSignature == SIGNATURE_GREEN) {
        correctionAmount = -correctionAmount;
      } 
      setTargetYaw(targetYaw + correctionAmount);
      activateSoftCorrection();
      // digitalWrite(ledPin, HIGH);
      correctionApplied = true;
      lastUpdateTimeCorr = now;
      return;
    }
    // Verificar lectura válida del sonar (ping_cm devuelve 0 si no detecta eco o está fuera de rango)
    if (distanceWall > 0 && distanceWall <= 28) {
      if (distanceFlag) {
        
        // Proporción lineal: a 10cm o menos -> factor 1.0 (12° max). A 50cm -> factor 0.0 (0°).
        float factor = (20.0 - distanceWall) / 15.0;
        factor = constrain((factor), 0.0, 1.0);

        // Calcular la magnitud
        correctionAmount = (11.0 * factor)+20.0;
        
        //correctionAmount = 26.0;
        if (correctionAmount > 26.0) {
          correctionAmount = 26.0;
        }

        // Aplicar la dirección del Yaw según el obstáculo
        if (lastSignature == SIGNATURE_GREEN) {
          correctionAmount = -correctionAmount;
        } 
        setTargetYaw(targetYaw + correctionAmount);
        activateSoftCorrection();
        // digitalWrite(ledPin, HIGH);
        correctionApplied = true;
      }
      distanceFlag = true;

    /*
    Serial.print("Distancia pared: ");
    Serial.print(distanceWall);
    Serial.print(" cm | Yaw ajustado: ");
    Serial.println(correctionAmount);
    */
  } 
  else if (distanceWall > 28 && distanceWall != 0 && distanceWall < 50) {
    if (distanceFlag) {
      correctionAmount = 8.0;

      // Aplicar la dirección del Yaw según el obstáculo
      if (lastSignature == SIGNATURE_GREEN) {
        correctionAmount = -correctionAmount;
      } 
      setTargetYaw(targetYaw + correctionAmount);
      activateSoftCorrection();
      // digitalWrite(ledPin, HIGH);
      correctionApplied = true;
    }
    distanceFlag = true;
  }

  lastUpdateTimeCorr = now;
}
/*
void constrainYaw() {
  if ((turnTargetYaw - lapTargetYaw) > 26) {
    turnTargetYaw = lapTargetYaw + 26;
    forceCorrection = true;
    return;
  } else if ((turnTargetYaw - lapTargetYaw) < -26) {
    turnTargetYaw = lapTargetYaw - 26;
    forceCorrection = true;
    return;
  }
} */

void resetYawCorrection() {
  if (targetYaw == 16 || targetYaw == -16) {
    setTargetYaw(0);
    correctionApplied = false;
    distanceFlag = false;
    correctionAmount = 0.0;
    return;
  }
  if (forceCorrection) {
    if (direction == 1) {
      turnTargetYaw = lapTargetYaw + 4;
    } else if (direction == -1) {
      turnTargetYaw = lapTargetYaw - 2;
    }

    setTargetYaw(turnTargetYaw);
    activateSoftCorrection();
    // forceCorrection = false;
    return;
  }
  if (!correctionApplied) return;

  setTargetYaw(targetYaw - correctionAmount);  // Reverts the correction
  /*Serial.print("Yaw correction reverted: ");
  Serial.println(-correctionAmount);*/
  correctionApplied = false;
  distanceFlag = false;
  correctionAmount = 0.0;
}

void exitParking() {
  int distanceR = getDistance(sonarRight);
  int distanceL = getDistance(sonarLeft);

  if (distanceR < 30 && distanceR != 0) { // if the right ultrasonic sensor is close to the wall,
    steeringServo.write(SERVO_STRAIGHT-40); // steers sharply to the left side
    driveForward(motorSpeed);
    encoderDelay(28);
  } 
  else if (distanceL < 30 && distanceL != 0) { // if the left ultrasonic sensor is close to the wall,
    steeringServo.write(SERVO_STRAIGHT+40); // steers sharply to the right side
    driveForward(motorSpeed);
    encoderDelay(28);
  } else {
    return;
  }
}
 

void completedTurn() {
  if (turningInProgress && getAbsoluteYawError() < TURN_THRESHOLD) {
    turningInProgress = false;
    lastSignature = 0;

    Serial.println("Turn completed...");
 
    if (lapTurnCount == lapFinishedNumber) { // if 3 laps are completed (4 lap turns = 1 lap) manages the shutdown
      parkingMode = true;
    }
  }
}

// Function for a cooldown between turns, to avoid repetitions
bool turnCooldown() {
  if ((micros() - lastTurnTime) > turnCorrectionTime || lapTurnCount == 0) {
    return true;
  }
  return false;
}

// Ultrasonic Sensors Functions
 
// Function to get distance, with a median filter for precision
int getDistance(NewPing& sonar) { // uses the original sonar object
  const int NUM_SAMPLES = 5;  // number of readings
  const int MAX_VALID_DISTANCE = 100;  // maximum distance in cm
  const int MIN_VALID_DISTANCE = 2; // minimum distance in cm
  const int STABILITY_THRESHOLD = 10; // disregards values outside the average range
 
  int samples[NUM_SAMPLES]; // defines an array to store readings
  int validCount = 0; // counts valid readings
  int sum = 0;  // variable to sum the three the valid readings
 
  for (int i = 0; i < NUM_SAMPLES; i++) {
    int d = sonar.ping_cm();  // takes three readings
    safeDelay(5); // brief delay to avoid interferences
   
    // Only accepts readings in the desired range
    if (d >= MIN_VALID_DISTANCE && d <= MAX_VALID_DISTANCE) {
      samples[validCount++] = d;  
      sum += d;
    }
  }
 
  if (validCount == 0) return 0;  // if no valid readings
 
  // Calculates the average readings
  int avg = sum / validCount;
 
  // Second filter: discards outliners
  sum = 0;  // restarts the sum to 0, to calculate a new average
  int filteredCount = 0;  // counts the readings that pass the second filter
  for (int i = 0; i < validCount; i++) {  // considers only the valid readings in the first filter
    if (abs(samples[i] - avg) <= STABILITY_THRESHOLD) { // calculates the absolute difference between the reading and the average
      sum += samples[i];  // if the difference is less than the STABILITY_THRESHOLD, it passes the second filter
      filteredCount++;
    }
  }
 
  if (filteredCount == 0) return 0; // if no readings passed the seconds filter, return 0
 
  return sum / filteredCount; // if there are many readings that passed the filter, returns the average
}

// Checks if any part of any detected block is within the crucial lower region (below ROI_Y_BOUND).
bool obstacleDetected() {
  readVision();
  //if (lapTurnCount == 0 && visionCommand == 'G') return false;
  return (visionCommand == 'R' || visionCommand == 'G');
}

void readVision() {
  while (Serial1.available() > 0) {
    char c = Serial1.read();
    if (c == 'R' || c == 'G' || c == 'D' || c == 'C') {
      visionCommand = c;
    }
  }
}
 
// Manages the obstacle evasion process with persistent state.
void handleEvasion() {
  if (!obstacleDetected()) return; // Valida que haya un obstáculo

  Serial.println("--- EVASION PROTOCOL INITIATED ---");
  int activeSignature = 0; 

  while (true) {
    driveForward(motorSpeed);
    readVision(); // Descarga el buffer Serial en microsegundos y actualiza 'visionCommand'
    updateOrientation();

    if (detectFloorColor()) {
      handleColorAction();
      break;
    }

    // 1. Fijar firma y dirección la primera vez
    if (activeSignature == 0) {
      if (visionCommand == 'R') {
        activeSignature = SIGNATURE_RED;
        setSteeringAngle(SERVO_RIGHT); // Evade red to the right
        Serial.println("Obstacle is RED. Evading RIGHT.");
      } else if (visionCommand == 'G') {
        activeSignature = SIGNATURE_GREEN;
        setSteeringAngle(SERVO_LEFT); // Evade green to the left
        Serial.println("Obstacle is GREEN. Evading LEFT.");
      } else {
        setSteeringAngle(SERVO_STRAIGHT);
        lastSignature = 0;
        Serial.println("Unknown signature. Aborting evasion.");
        break; 
      }
    }
    /*
    // EMERGENCY SIG CHANGE
    if (activeSignature == SIGNATURE_RED && visionCommand == 'G') {
      activeSignature = SIGNATURE_GREEN;
      setSteeringAngle(SERVO_LEFT); // Evade green to the left
      Serial.println("Obstacle is GREEN. Evading LEFT.");
    }
    if (activeSignature == SIGNATURE_GREEN && visionCommand == 'R') {
      activeSignature = SIGNATURE_RED;
      setSteeringAngle(SERVO_RIGHT); // Evade green to the left
      Serial.println("Obstacle is RED. Evading RIGHT.");
    }
      */
    // 2. Condición de salida calculada directamente por la OpenMV
    if (visionCommand == 'D' || visionCommand == 'C') { 
      // 'D' significa que el bloque cruzó la zona segura. 
      // 'C' significa que ya no se ve nada en cámara (por si se pierde temporalmente).
      
      if (activeSignature == SIGNATURE_RED) {
        if (lastSignature != 0) resetYawCorrection();
        Serial.println("Evasion successful. Red block is safe.");
        lastSignature = SIGNATURE_RED;
        if (safeDelayColor(270)) break; // 300
        //if (getAbsoluteYawError() < 40) {if (safeDelayColor(200)) break;}

        setSteeringAngle(SERVO_LEFT-5);
        while (getAbsoluteYawError() < 5) {
          if (safeDelayColor(25)) break;
        }
        if (safeDelayColor(250)) break;
        break; 

      } else if (activeSignature == SIGNATURE_GREEN) {
        if (lastSignature != 0) resetYawCorrection();
        Serial.println("Evasion successful. Green block is safe.");
        lastSignature = SIGNATURE_GREEN;
        if (safeDelayColor(270)) break; // 300
        //if (getAbsoluteYawError() < 40) {if (safeDelayColor(200)) break;}

        setSteeringAngle(SERVO_RIGHT);
        while (getAbsoluteYawError() < 5) {
          if (safeDelayColor(25)) break;
        }
        if (safeDelayColor(250)) break;
        break; 
      }
    }
  }

  visionCommand = 'C'; // Reiniciamos el estado por seguridad
  Serial.println("Evasion Completed");
}

void setVisionMode(char mode) {
  if (mode == 'W' || mode == 'T') {
    Serial2.print(mode);
    delay(50);
  } 
}

// State Logic Functions
 
void debugging() {
  Serial.print("Target yaw: ");   Serial.print(targetYaw);
  Serial.print("    Current Yaw: ");  Serial.println(yaw);
  Serial.print("Lap turns: ");  Serial.println(lapTurnCount);
  Serial.print("Motor speed: ");  Serial.println(motorSpeed);
  Serial.print("Turning in progress: "); Serial.print(turningInProgress);
  Serial.print("    Correction state: "); Serial.println(correctionState);
}

void sonarDebugging() {
  Serial.print("                    Delantero: ");
  Serial.println(sonarFront.ping_cm());

  Serial.print("Izquierda: ");
  Serial.print(sonarLeft.ping_cm());

  Serial.print("                                   Derecha: ");
  Serial.println(sonarRight.ping_cm());

  Serial.println("--------------------------------------------------------------------");
}
