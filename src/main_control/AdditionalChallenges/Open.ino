#include <Wire.h>              // i2c connection
#include <Adafruit_MPU6050.h>  // mpu6050
#include <Adafruit_Sensor.h>
#include <Adafruit_TCS34725.h>  // color sensor
#include <Servo.h>              // servomotor
#include <NewPing.h>            // ultrasonic sensors

// GLOBAL VARIABLES

// 1. Mobility Functionalities

// DC motor PWM pins
#define MOTOR_INA_PWM 5
#define MOTOR_INB_PWM 4
int motorSpeedOrigin = 130;
int motorSpeed = motorSpeedOrigin;  // motor PWM value for velocity
int backwardSpeed = 60;
// Servomotor pin
#define SERVO_PIN 6

// Constant servo angles
const int SERVO_STRAIGHT = 92;
int SERVO_MAX = 15;  // maximum angle of servo's rotation
int SERVO_LEFT = SERVO_STRAIGHT - SERVO_MAX;
int SERVO_RIGHT = SERVO_STRAIGHT + SERVO_MAX;

// Defining the servomotor
Servo steeringServo;

int correctionFarCount = 0;
int correctionCloseCount = 0;

// IR encoder pin
#define ENCODER_PIN 2
volatile unsigned long encoderPulseCount = 0;  // volatile variable for pulse count

const float WHEEL_PERIMETER = 22.0;        // cm
const float PULSES_PER_REVOLUTION = 16.0;  // PPR
const float PULSES_PER_CM = PULSES_PER_REVOLUTION / WHEEL_PERIMETER;

// 2. PID Control and Orientation

// Defining the MPU6050 with Adafruit library
Adafruit_MPU6050 mpu;
float gyroZ_offset = 0.0;  // MPU6050 calibrated offset

static float yaw = 0.0;        // variable for accumulated yaw
static float targetYaw = 0.0;  // target yaw for PID correction
const int samples = 250;       // samples for MPU6050 calibration
int sensorFailCount = 0;
const int maxSensorFails = 10;  // Número máximo de fallos antes de actuar

static float previousError = 0.0;    // previous error for the time derivative correction
static float S_previousError = 0.0;  // previous error for the time derivative correction

// PID constants
const float Kp = 1.8;  // proportional gain
const float Kd = 1.2;  // derivative gain
const float Ki = 0.0;  // integral gain (inactive to avoid wind-up and over-correction)

// Sideways PID constants
const float S_Kp = 0.85;  // proportional gain
const float S_Kd = 0.75;  // derivative gain
const float S_Ki = 0.0;  // integral gain (inactive to avoid wind-up and over-correction)
int lastCorrection;
int currentCorrectionAmount;

// 3. Color Detection

// Color detection thresholds
const int MAGENTA_RED_THRESHOLD = 150;  // side-mounted color sensors for magenta walls detection
const int MAGENTA_GREEN_THRESHOLD = 120;
const int MAGENTA_BLUE_THRESHOLD = 150;

// STRUCTS
struct RGB {  // struct to store side-mounted color sensors' reads.
  int red;
  int green;
  int blue;
};

// color sensor located at the bottom
const int BLUE_RED_THRESHOLD = 70;  // blue color thresholds. og = 80
const int BLUE_GREEN_THRESHOLD = 86;
const int BLUE_BLUE_THRESHOLD = 78;
const int ORANGE_RED_THRESHOLD = 95;  // orange color thresholds
const int ORANGE_GREEN_THRESHOLD = 80;
const int ORANGE_BLUE_THRESHOLD = 54;

// Defining the i2c color sensor as "floorTcs"
static Adafruit_TCS34725 floorTcs(TCS34725_INTEGRATIONTIME_2_4MS, TCS34725_GAIN_1X);

// Defining the digital pins for the side-mounted sensors
const int S0_L = 10;
const int S1_L = 12;
const int S2_L = 16;
const int S3_L = 18;
const int OUT_L = 48;  // left
const int S0_R = 51;
const int S1_R = 49;
const int S2_R = 50;
const int S3_R = 52;
const int OUT_R = 53;  // right

// 4. Ultrasonic Sensor Distance Measurement

// Left ultrasonic sensor trigger and echo pins
#define US_LEFT_TRIG 15
#define US_LEFT_ECHO 17
// Right ultrasonic sensor trigger and echo pins
#define US_RIGHT_TRIG 11
#define US_RIGHT_ECHO 13

#define US_FRONT_TRIG 7
#define US_FRONT_ECHO 9

// Max detection distance for the definition of the ultrasonic sensors
#define MAX_DISTANCE 200

// Defining the ultrasonic sensors with NewPing library
NewPing sonarRight(US_LEFT_TRIG, US_LEFT_ECHO, MAX_DISTANCE);
NewPing sonarLeft(US_RIGHT_TRIG, US_RIGHT_ECHO, MAX_DISTANCE);
NewPing sonarFront(US_FRONT_TRIG, US_FRONT_ECHO, MAX_DISTANCE);

const int avoidance_amount = 8;
int distanceToWall;

// 5. State Logic
unsigned int lapTurnCount = 0;   // variable for counting the completed laps
bool turningInProgress = false;  // variable to avoid duplicate color detections

bool correctionState = false;                // variable to avoid repetitive ultrasonic corrections in one lap
unsigned long lastCorrectionTime = 0;        // variables for a correction cooldown
const long correctionCooldownMillis = 8000;  // time between each correction

float turnTargetYaw = 0.0;         // target yaw for turning
const float TURN_THRESHOLD = 5.0;  // tolerance threshold for turns
int direction = 0;                 // turn direction → -1: counterclockwise, +1: clockwise


// Miscellaneous
const int buttonPin = 3;
const int ledPin = 23;                   // indicator LED
unsigned long lastUpdateTime = 0;        // for main loop non-blocking delay
unsigned long lastCentreUpdateTime = 0;  // for centring non-blocking while loop
unsigned long lastUpdateOrientationTime = 0; // for main loop non-blocking delay

unsigned long lastWallPIDUpdate = 0;
unsigned long wallPIDInterval = 500;  // ajustable
bool Palacios = false;
bool duringEmergency = false;

int DR = 1;

void setup() {
  Serial.begin(115200);  // initializing the serial monitor (115200 bauds is the Pixycam requirement)

  // Call all setup functions
  initMovement();
  delay(2000);
  initOrientation();
  delay(1000);
  initColorSensors();
  initUltrasonic();
  initStateLogic();

  waitForStartButton();  // wait for button press
  lastUpdateTime = millis();
  centreOnStart();
}

void loop() {
  unsigned long now = millis();  // updates current time

  // Code executed at 20 Hz
  if (now - lastUpdateTime < 15) return;  // if 25 ms have not passed, do not execute code

  lastUpdateTime = now;                        // updates loop's last update time
  // debugging();

  driveForward(motorSpeed);  // drive forward with a specific speed

  updateOrientation();  // PID control and MPU6050 orientation control
  keepOrientation();

  if (!Palacios){
    avoidWall(avoidance_amount);  // avoid walls with ultrasonic sensors
    avoidWallPID();
  }

  correctionCooldown();

  if (detectFloorColor()) handleColorAction();
 
  emergencyTurnDetection();
  
  if (turningInProgress) completedTurn();
}

// Functions

void centreOnStart() {
  int distanceLeft = sonarLeft.convert_cm(sonarLeft.ping_median(5));
  int distanceRight = sonarRight.convert_cm(sonarRight.ping_median(5));
  int directionCentre;

  if (distanceLeft == 0 || distanceRight == 0) return;

  int amount = distanceLeft - distanceRight;

  Serial.print("Left: ");
  Serial.print(distanceLeft);
  Serial.print(" ---- Right: ");
  Serial.println(distanceRight);

  if (amount <= -10){
    directionCentre = -1; 
    Serial.println("Direction Centre IZ");     
  }
  else if(amount >= 10) {
    directionCentre = 1;  
    Serial.println("Direction Centre DE");      
  } else {
    return;
  }

  if (directionCentre != 0){
    SERVO_LEFT = SERVO_STRAIGHT - 45;
    SERVO_RIGHT = SERVO_STRAIGHT + 45;
    Serial.println("servo 45");
    Serial.println(SERVO_LEFT);
    Serial.println(SERVO_RIGHT);
  }

  if (directionCentre == 1) { // TURNLEFT (distance left is greater than distance right and error is > 10 cm)
    Serial.println("GoingLeft");
    int a_cm = (abs(amount))/2;
    int b_cm = 20;
    int c_cm;
    int angle;
    
    delay(100);
    
    c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
    
    float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
    angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
    turnTargetYaw = (turnTargetYaw + angle);  // Sets the target yaw to the required angle, according to direction required to turn
    setTargetYaw(turnTargetYaw); // Applies the target yaw

    driveForward(motorSpeed);
    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete

    turnTargetYaw = (turnTargetYaw - angle);  // Resets the target yaw
    setTargetYaw(turnTargetYaw); // Applies the target yaw
    Serial.println("Done");
  }
  else if (directionCentre == -1) { // TURNRIGHT (distance right is greater than distance left and error is > 10 cm)
    Serial.println("GoingRight");
    int a_cm = (abs(amount))/2;
    int b_cm = 20;
    int c_cm;
    int angle;
    
    delay(100);
    
    c_cm = sqrt(pow(a_cm, 2) + pow(b_cm, 2)); // Calculates the amount of pulses for diagonal movement
    
    float tangent = ((float)abs(a_cm)/b_cm); // Calculate tangent
    angle = (int)(atan(tangent) * (180.0 / M_PI)); // Calculate required turn angle
    turnTargetYaw = (turnTargetYaw - angle);  // Sets the target yaw to the required angle, according to direction required to turn
    setTargetYaw(turnTargetYaw); // Applies the target yaw

    driveForward(motorSpeed);
    encoderDelayOrientation(c_cm); // Waits until the defined distance is complete

    turnTargetYaw = (turnTargetYaw + angle);  // Resets the target yaw
    setTargetYaw(turnTargetYaw); // Applies the target yaw
    Serial.println("Done");
  } else {
    Serial.println("No Correction Applied");
    return;
  }
}


void avoidWallPID() {
  // Se ejecuta sólo si no hay giro en progreso y no estamos en la primera vuelta
  if (!turningInProgress && lapTurnCount != 0) {

    // --- Control de tiempo ---
    unsigned long now = millis();
    if (now - lastWallPIDUpdate < wallPIDInterval) return;  // espera al próximo intervalo
    lastWallPIDUpdate = now;                                // se actualiza el tiempo de ejecución

    // Selección del sensor según dirección
    NewPing sonar = (direction < 0) ? sonarRight : sonarLeft;

    int distance = getDistance(sonar);

    Serial.print(distance);
    Serial.print(" cm -----    ");

    if (distance == 0) return;
    // PID lateral
    float error = distance - distanceToWall;  // queremos mantener 20 cm de distancia
    float derivative = error - S_previousError;
    int correction = constrain((int)(S_Kp * error + S_Kd * derivative), -10, 10);

    // Actualización del historial de error
    S_previousError = error;
    Serial.println(error);

    if (lastCorrection != correction) {
      int err = currentCorrectionAmount - correction;
      turnTargetYaw = (turnTargetYaw - (err * direction));  // Ajuste al yaw objetivo
      Serial.println("Ajustando yaw");
      lastCorrection = correction;
      currentCorrectionAmount = currentCorrectionAmount - err;
    }

    setTargetYaw(turnTargetYaw);

    // Para debug
    // Serial.print("Side Distance: "); Serial.print(distance);
    // Serial.print(" | Correction: "); Serial.println(correction);
  }
}

// Function for a non-blocking delay
void safeDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    // updateOrientation((millis() - lastUpdateTime)/1000.0);  // updates orientation
    // keepOrientation();
    if (detectFloorColor()) handleColorAction();  // checks for colors in the delay
  }
}

void encoderDelay(unsigned long cm) {
  encoderPulseCount = 0; // Reset encoder pulse count
  int pulsesRequired = PULSES_PER_CM * 5 * cm; // Calculate required pulses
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

// SETUP FUNCTIONS

// Setup for Mobility Functionalities
void initMovement() {
  // DC Motor PWM pins as OUTPUT
  pinMode(MOTOR_INA_PWM, OUTPUT);
  pinMode(MOTOR_INB_PWM, OUTPUT);
  // Attach pin to the servo
  steeringServo.attach(SERVO_PIN);
  setSteeringAngle(SERVO_STRAIGHT);  // set steering angle to straight in the setup
  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), encoderISR, RISING);  // attach the interruption to the ISR, that counts the pulses
  Serial.println("Movement initialized...");
}

// Setup for Orientation Functionalities
void initOrientation() {
  Wire.begin();                     // i2c connection to the MPU
  Wire.setWireTimeout(3000, true);  // 3 ms timeout, reset bus
  while (!mpu.begin()) {
    Serial.println("MPU6050 not found, trying again in 3 seconds...");
    delay(3000);
  }
  Serial.println("MPU6050 initialized succesfully.");
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);  // sets the accelerometer's measurement range to ±8g
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);       // sets the gyroscope's measurement range to ±500 degrees/second.
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);    // configures the DLPF bandwidth to 21 Hz, to reduce high-frequency noise.
  delay(250);                                    // brief pause for stabilization

  // MPU6050 calibration
  float sum = 0.0;
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.z;
    delay(5);
  }
  gyroZ_offset = sum / samples;  // gets the average yaw offset in the static robot
  Serial.print("MPU Calibration completed.  Calculated offset: ");
  Serial.println(gyroZ_offset);
  Serial.println("Orientation control fully initialized...");
}

// Setup for Color Detection with TCS color sensors
void initColorSensors() {
  floorTcs.begin();  // start i2c tcs color sensor

  Serial.println("Color sensors initialized...");
}

// Setup for Ultrasonic Sensors
void initUltrasonic() {
  // No setup needed; sonars declared in the header
  Serial.println("Ultrasonic sensors initialized...");
}

// Setup for State Logic Functionalities
void initStateLogic() {
  direction = 0;
  setTargetYaw(0.0);
  Serial.println("State logic initialized...");
}

// Start button function.
// Blocks the program until the button is pressed.
void waitForStartButton() {
  pinMode(buttonPin, INPUT);  // configures the button and led pin
  pinMode(ledPin, OUTPUT);
  Serial.println("Ready for initiation. Waiting for button press...");
  digitalWrite(ledPin, HIGH);  // turns on the LED indicator

  while (!digitalRead(buttonPin)) {  // while the button is not pressed
    delay(5);
  }

  delay(500);
  digitalWrite(ledPin, LOW);  // turns off the LED indicator
}

// Movement Functions

// Drive forwards at a specific speed
void driveForward(int speed) {
  speed = constrain(speed, 0, 210);
  analogWrite(MOTOR_INA_PWM, speed);  // sets the Motor INA to the speed PWM signal
  digitalWrite(MOTOR_INB_PWM, LOW);   // sets the Motor INB to LOW (0 PWM)
}

// Drive backwards at a specific speed
void driveBackward(int speed) {
  speed = constrain(speed, 0, 210);
  analogWrite(MOTOR_INA_PWM, LOW);
  digitalWrite(MOTOR_INB_PWM, speed);
}

// Decelerates motors naturally
void stopMotors() {
  digitalWrite(MOTOR_INA_PWM, LOW);  // sets both motor input pin to LOW (0)
  digitalWrite(MOTOR_INB_PWM, LOW);
}

// Stops motors forcefully
void stopBrake() {
  digitalWrite(MOTOR_INA_PWM, HIGH);  // sets both input pins to HIGH, to create a short-circuit braking effect
  digitalWrite(MOTOR_INB_PWM, HIGH);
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

// Orientation Functions

// Function to get the accumulated yaw angle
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

// Function to apply the PID control for orientation correction
void keepOrientation() {
  float error = targetYaw - yaw;                                          // calculates the error in orientation
  float derivative = error - previousError;                               // error change over time
  int correction = SERVO_STRAIGHT - (int)(Kp * error + Kd * derivative);  // correction applying PID control
  setSteeringAngle(correction);                                           // sets the servo angle to correct the error
  previousError = error;                                                  // updates previous error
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
  return abs(abs(targetYaw) - abs(yaw));
}

// Color Functions

// Function for orange and blue floor lines detection
bool detectFloorColor() {
  uint16_t r, g, b, c;
  floorTcs.getRawData(&r, &g, &b, &c);                       // gets raw rgbc data from the sensor
  if (!c) return false;                                      // avoid dividing by 0
  int rn = r * 255 / c, gn = g * 255 / c, bn = b * 255 / c;  // normalizes values with the total light (c), for different light levels adaptability

  // Debugging for color sensor
  /* Serial.print("R: ");  Serial.println(rn);
  Serial.print("G: ");  Serial.println(gn);
  Serial.print("B: ");  Serial.println(bn); */

  // For the first lap turn, defines direction:
  if (lapTurnCount == 0 && bn > BLUE_BLUE_THRESHOLD) {  // if blue color is detected
    direction = -1;                                                                // blue: left direction (-1)
    SERVO_MAX = 30;
    SERVO_LEFT = SERVO_STRAIGHT - SERVO_MAX;
    SERVO_RIGHT = SERVO_STRAIGHT + SERVO_MAX;
    distanceToWall = 28;
    // Serial.print("Dirección establecida a: ");  // debugging
    // Serial.println(direction);
    return true;
  } else if (lapTurnCount == 0 && rn > ORANGE_RED_THRESHOLD) {  // if orange color is detected
    direction = +1;                                                                            // orange: right direction (+1)
    SERVO_MAX = 30;
    SERVO_LEFT = SERVO_STRAIGHT - SERVO_MAX;
    SERVO_RIGHT = SERVO_STRAIGHT + SERVO_MAX;
    distanceToWall = 25;
    // Serial.print("Dirección establecida a: ");  // debugging
    // Serial.println(direction);
    return true;
  }

  if (direction < 0 && bn > BLUE_BLUE_THRESHOLD) return true;  // returns true if a color detection matches the threshold
  if (direction > 0 && rn > ORANGE_RED_THRESHOLD) return true;
  return false;
}

void emergencyTurnDetection() {
  int distance = sonarFront.ping_cm();
  if(distance < 15 && distance != 0) {
    duringEmergency = true;
    stopBrake();
    delay(200);
    digitalWrite(ledPin, HIGH);  // turns on the LED for visualization of states

    setSteeringAngle(SERVO_STRAIGHT);
    DR = -1;
    driveBackward(backwardSpeed);

    encoderDelayOrientation(74);
    
    stopMotors();
    delay(200);
    DR = 1;
    yaw = turnTargetYaw;
    Palacios = true;
    duringEmergency = false;
    return;
  } else {
    return;
  }
}


// Function for turns when a color is detected
void handleColorAction() {
  if ((detectFloorColor()) && !turningInProgress && !duringEmergency) {  // if the a color is detected at the bottom, and there's no turning in progress...
    if (lapTurnCount == 0) {
      lapTurnCount++;            // lap turn counting
      digitalWrite(ledPin, HIGH);  // turns on the LED for visualization of states
      delay(300);

      turnTargetYaw = (turnTargetYaw + (90.0 * -direction));  // sets the target yaw to ± 90°, according to direction
      setTargetYaw(turnTargetYaw);

      turningInProgress = true;  // flag for turning in progress, avoids color detection repetition
      Palacios = false;
      motorSpeed = 250;          // accelerates during turns

      return;
    } else {

    lapTurnCount++;              // lap turn counting
    digitalWrite(ledPin, HIGH);  // turns on the LED for visualization of states

    turnTargetYaw = (turnTargetYaw + (90.0 * -direction));  // sets the target yaw to ± 90°, according to direction
    setTargetYaw(turnTargetYaw);

    turningInProgress = true;  // flag for turning in progress, avoids color detection repetition
    Palacios = false;
    motorSpeed = 250;          // accelerates during turns

    // Serial.println("Turning... "); // serial print for debugging
    }
  } else {
    // Serial.println("No color detected...");
    return;
  }
}

void completedTurn() {
  if (turningInProgress && getAbsoluteYawError() < TURN_THRESHOLD) {
    digitalWrite(ledPin, LOW);  // turns off the LED for visualization of states
    turningInProgress = false;
    correctionState = false;

    correctionFarCount = 0;
    correctionCloseCount = 0;

    motorSpeed = motorSpeedOrigin;  // slows down for color detection
    SERVO_MAX = 30;
    Serial.println("Turn completed...");

    if (lapTurnCount == 12) {  // if 3 laps are completed (4 lap turns = 1 lap)
      setSteeringAngle(SERVO_STRAIGHT);
      driveForward(240);
      encoderDelay(40);  // waits to arrive to the defined stopping area
      stopBrake();      // stops the motors
      while (1);  // stops the program
    }
  }
}

void avoidWall(int correctionAmount) {
  // A correction is made only if there is no turn in progress and no correction was made in a cooldown time
  // A correction will not be made in the first lap turn, it is already placed in a straight orientation
  if (!turningInProgress && !correctionState && lapTurnCount != 0) {
    NewPing sonar = (direction < 0) ? sonarRight : sonarLeft;

    // Debugging for ultrasonic use
    /* if (direction < 0) {
      Serial.println("Usando el sensor ultrasónico derecho.");
    } else {
      Serial.println("Usando el sensor ultrasónico izquierdo.");
    }*/

    int distance = getDistance(sonar);
    delay(5);

    if (distance == 0) {
      return;
    } else if (distance >= 100) {
      return;
    }

    // Debugging of ultrasonic distance data
    Serial.print("Distance to wall: ");
    Serial.println(distance);

    if (distance < 12 && distance != 0 && correctionFarCount < 2) {       // if it is too close to he wall
      turnTargetYaw = (turnTargetYaw + (correctionAmount * -direction));  // adjusts the target yaw to the left to correct deviations
      correctionState = true;
      setTargetYaw(turnTargetYaw);
      Serial.println("Correcting trajectory, too close to the wall.");
      correctionFarCount += 1;
      lastCorrectionTime = millis();  // Registers the last correction time
    }
    
    else if (distance > 42 && distance != 0 && correctionCloseCount < 2) {
      turnTargetYaw = (turnTargetYaw + (correctionAmount * direction));  // adjusts the target yaw to the right to correct deviations
      correctionState = true;
      setTargetYaw(turnTargetYaw);
      correctionCloseCount += 1;
      lastCorrectionTime = millis();  // Registers the last correction time
      Serial.println("Correcting trajectory, too far from the wall.");
    }
    
  } else {
    // Debugging for correction
    // if (turningInProgress) Serial.println("No correction: Turn in progress.");
    // if (correctionState) Serial.println("No correction: Correction already active.");
    // if (lapTurnCount == 0) Serial.println("No correction: First lap turn.");
  }
}

void correctionCooldown() {
  if (millis() - lastCorrectionTime > correctionCooldownMillis) {
    correctionState = false;
    // Serial.println("Correction cooldown passed... Correction state = false."); // debugging
  } else {
    // Serial.println("Correction cooldown...");
  }
}

// Ultrasonic Sensors Functions

// Function to get distance, with a median filter for precision
int getDistance(NewPing& sonar) {      // uses the original sonar object
  const int NUM_SAMPLES = 5;           // number of readings
  const int MAX_VALID_DISTANCE = 100;  // maximum distance in cm
  const int MIN_VALID_DISTANCE = 2;    // minimum distance in cm
  const int STABILITY_THRESHOLD = 10;  // disregards values outside the average range

  int samples[NUM_SAMPLES];  // defines an array to store readings
  int validCount = 0;        // counts valid readings
  int sum = 0;               // variable to sum the three the valid readings

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int d = sonar.ping_cm();  // takes three readings
    delay(3);                 // brief delay to avoid interferences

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
  sum = 0;                                               // restarts the sum to 0, to calculate a new average
  int filteredCount = 0;                                 // counts the readings that pass the second filter
  for (int i = 0; i < validCount; i++) {                 // considers only the valid readings in the first filter
    if (abs(samples[i] - avg) <= STABILITY_THRESHOLD) {  // calculates the absolute difference between the reading and the average
      sum += samples[i];                                 // if the difference is less than the STABILITY_THRESHOLD, it passes the second filter
      filteredCount++;
    }
  }

  if (filteredCount == 0) return 0;  // if no readings passed the seconds filter, return 0

  return sum / filteredCount;  // if there are many readings that passed the filter, returns the average
}

// State Logic Functions

void debugging() {
  Serial.print("Target yaw: ");
  Serial.print(targetYaw);
  Serial.print("    Current Yaw: ");
  Serial.println(yaw);
  Serial.print("Lap turns: ");
  Serial.println(lapTurnCount);
  Serial.print("Motor speed: ");
  Serial.println(motorSpeed);
  Serial.print("Turning in progress: ");
  Serial.print(turningInProgress);
  Serial.print("    Correction state: ");
  Serial.println(correctionState);
}
