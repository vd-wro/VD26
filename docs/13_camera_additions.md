# 13. Camera Additions

This document's main objective is to document recent modifications made to the robot in response to the surprise rule challenge. This year's surprise rule was focused on **obstacle height detection**, requiring the robot to identify an obstacle that is either 5 cm taller or 5 cm shorter than standard. While these functions are still under development, our current changes are explained below.

## 13.1 Hardware Changes (Lens)

To expand the camera's coverage, the stock lens on the OpenMV Cam H7 Plus ($f_1 = 2.8\text{ mm}$) was replaced with the OpenMV $1.7\text{ mm}$ lens ($f_2 = 1.7\text{ mm}$) on the M12 mount.

### Field of View (FOV) Calculation

Using the pinhole camera relation $\text{FOV} = 2 \arctan\!\left(\frac{d}{2f}\right)$, where $d$ is the active sensor dimension along the horizontal, vertical, or diagonal axis and $f$ is the focal length, switching from $2.8\text{ mm}$ to $1.7\text{ mm}$ scales the tangent of the half-angle by:

$$\frac{f_1}{f_2} = \frac{2.8\text{ mm}}{1.7\text{ mm}} \approx 1.65\times$$

Starting from the OpenMV Cam H7 Plus stock lens specifications ($\text{HFOV}_1 = 65.9^\circ$, $\text{VFOV}_1 = 51.8^\circ$) to obtain updated fields of view:

$$\text{HFOV}_2 = 2 \arctan\!\left(\frac{2.8}{1.7} \tan\!\left(\frac{65.9^\circ}{2}\right)\right) \approx 93.6^\circ \quad (+27.7^\circ)$$

$$\text{VFOV}_2 = 2 \arctan\!\left(\frac{2.8}{1.7} \tan\!\left(\frac{51.8^\circ}{2}\right)\right) \approx 77.6^\circ \quad (+25.8^\circ)$$

At a given distance $D$ from the camera, the linear width ($W$) and height ($H$) captured in the frame are defined by $W = 2D\tan(\text{HFOV}/2)$ and $H = 2D\tan(\text{VFOV}/2)$, increasing the covered linear span by roughly $1.65\times$ across both axes before accounting for wide-angle barrel distortion.

In the following illustration, the blue box represents the previous view of the camera; the area outside the bounding box represents the additional area covered by the camera with the new wide lens.

<img src="./../assets/animations_graphics/WideCamera1.png" width="500">

### Usage

* **Complete Block Dimension Capture:** The expanded vertical and horizontal fields of view keep both the top and bottom edges of taller obstacles, as well as the full width of nearby blocks, within the frame earlier on approach, reducing clipped bounding boxes that would distort height estimation.

* **Preserving Existing Tracking Logic:** Increasing optical field of view widens the observable scene without forcing a drastic change to the core tracking logic, allowing existing target tracking behavior to remain intact while adding spatial margin for block dimension measurement.

## 13.2 Vision & Detection Pipeline

### Aspect-Ratio and Lens Correction
  * **Initial Width-to-Height Ratio:** At first, the detection pipeline computed a ratio between blob width and height to distinguish obstacle heights; however, in practice, this metric was highly unstable due to wide-angle lens curvature.

  * **Four-Point Spatial Calibration:** To compensate for geometric distortion across the frame, two linear correction functions were implemented from a four-point reference grid measuring expected dimensions and positions at middle-center, middle-edge, middle-bottom, and corner locations.

### Height-Only Pipeline
  * **Width Factor Elimination:** Even after geometric distortion compensation, blocks could tilt or rotate along their vertical axis, making apparent width unreliable for consistent sizing.

  * **Horizontal Consistency at Fixed Y:** Obstacle height remains relatively consistent across detections when the vertical image coordinate (corresponding to distance from the camera) is held constant while horizontal position shifts across X.

  * **Distance Normalization Along Y:** As vertical position changes when a block moves closer or farther away, a linear correction is applied so the resulting normalized size metric stays consistent across distances without exposing exact thresholds or routing rules.

### Vertical Threshold Update
  * **Bottom-Edge Reference:** Previously, obstacle position was tracked using the blob's center to filter out distant objects. Because obstacle height now varies, center coordinates shift with block height rather than reflecting distance accurately.

  * **Lowered Y Threshold:** The pipeline now tracks the bottom of the block instead of its center and lowers the vertical threshold accordingly, keeping distance filtering predictable across varying obstacle heights.

## 13.3 Driving Logic

The core driving logic remains unchanged: whenever the camera detects an obstacle that differs in size, the signal `R` or `G` is inverted to the opposite color, evading the obstacle through the opposite direction.

In the following table, you can observe the different obstacles and their ratios.

|5 cm obstacle|10 cm obstacle (normal)|15 cm obstacle|
|:---:|:---:|:---:|
|Aprox. ratio after correction: 10.0|Aprox. ratio after correction: 20.0|Aprox. ratio after correction: 30.0|
|<img src="./../assets/animations_graphics/WideCamera2.png" width="250">|<img src="./../assets/animations_graphics/WideCamera3.png" width="250">|<img src="./../assets/animations_graphics/WideCamera4.png" width="250">|

However, some additional driving functions/modifications were added to improve driving stability and consistency

### `void setSteeringAngle(int angle)`

This function was modified to drive backwards using the existing PID control, without creating an additional one, this approach inverts the steering output whenever `DR == -1`, which means the vehicle is driving backwards, this variable is switched again to `DR = 1` when driving forward.

```cpp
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
```

### `void activateSoftCorrection()`

This function activates soft steering whenever it is needed, the error value from keepOrientation is then constrained to the `MAX_STEP_PER_CALL` value.

```cpp
bool suavizadoActivo = false;
const float MAX_STEP_PER_CALL = 2.0;  


void activateSoftCorrection() {
  suavizadoActivo = true;
}
```
```cpp
// Fragment from keepOrientation();
if (suavizadoActivo) {
    // Suaviza el movimiento del servo mientras el flag está encendido
    float delta = constrain(targetCorrection - prevCorrection, -MAX_STEP_PER_CALL, MAX_STEP_PER_CALL);
    correction = (int)roundf(prevCorrection + delta);
  } else {
    // Respuesta directa del PID una vez que se apaga el flag
    correction = (int)roundf(targetCorrection);
  }
```

### `void updateSoftCorrectionFlag()`

This function updates the soft correction flag, which is switched off when the robot has finnished reaching it's target yaw.

```cpp
void updateSoftCorrectionFlag() {
  if (suavizadoActivo && (getAbsoluteYawError() < 3.0)) {
    suavizadoActivo = false;
  }
}
```

### `void findCenter()`

Similar to the parking maneuver, this function utilizes triangle based driving; this function works in conjunction with `handleColorAction()` and executes whenever the robot is not near the center of the track after crashing to align itself with the outer wall. It prevents the robot from mistakenly merging a 10 cm front obstacle with a 15 cm rear obstacle into a single large block. By centering the robot and viewing the obstacles from an angle, the system can better differentiate between aligned obstacles of different sizes.

```cpp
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
```

### `void forceRecentre()`

If a robot detects a line after evading an obstacle, and it's close to the inner wall, there are high chances the robot does not get a chance to detect the wall to execute `recentreIfNeeded()`, so `forceRecentre()` is executed so that the robot avoids colliding with the obstacle of the next lane during the turn maneuver.

```cpp
void forceRecentre() {
  unsigned long now = millis(); 
  if (correctionAmount || correctionApplied || forceCorrection) return;
  // Aplicar la dirección del Yaw según el obstáculo
  if (lastSignature == SIGNATURE_GREEN && direction == -1) {
    setTargetYaw(lapTargetYaw - 16.0);
  } else if (lastSignature == SIGNATURE_RED && direction == +1) {
    setTargetYaw(lapTargetYaw + 16.0);
  } else if (lastSignature == SIGNATURE_GREEN && lapTurnCount == 0) {
    setTargetYaw(lapTargetYaw - 16.0);
  } else if (lastSignature == SIGNATURE_RED && lapTurnCount == 0) {
    setTargetYaw(lapTargetYaw + 16.0);    
  } else {
    return;
  }
  activateSoftCorrection();
  forceCorrection = true;
}
```
You can find additional challenge codes here:
* [Autonomous Driving (Obstacle Avoidance)](./../src/main_control/AdditionalChallenges/Challenge.ino)
* [Autonomous Driving (No Obstacle Avoidance)](./../src/main_control/AdditionalChallenges/Open.ino)
* [Camera Program](./../src/computer_vision/AdditionalChallenges/main.py)

And a demonstration video:

[![Additional Challenge Video](https://img.youtube.com/vi/EVXwt-c362g/0.jpg)](https://www.youtube.com/watch?v=EVXwt-c362g)
