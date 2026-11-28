
/ =========================================================
// 1. ULTRASONIC SENSOR
// =========================================================

#define TRIG_PIN 13
#define ECHO_PIN 39


// =========================================================
// 2. CAMERA SERVO
// =========================================================

#define SERVO_PIN 17
const int SERVO_CHANNEL = 8;          // separate LEDC group from the motors
const int SERVO_FREQ = 50;
const int SERVO_RESOLUTION = 16;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;
const int SERVO_HOME = 90;


// =========================================================
// 3. MOTOR CONFIGURATION
// =========================================================

const int PWM_FREQUENCY = 20000;
const int PWM_RESOLUTION = 8;

const float SPEED_SCALE = 1.0;

const unsigned long CMD_TIMEOUT_MS = 500;
const unsigned long DIST_EVERY_MS = 100;


struct Motor {
    uint8_t a;
    uint8_t b;
    uint8_t pwmPin;
    uint8_t channel;
    bool fwdA;
};


// motor pin config

Motor motors[4] = {
    {25, 26, 33, 0, true},   // M1
    {32, 27, 14, 1, false},  // M2
    {21, 18, 5, 2, true},    // M3
    {23, 22, 19, 3, true}    // M4
};


// =========================================================
// 4. VARIABLES
// =========================================================

String rx = "";

int leftSpeed = 0;
int rightSpeed = 0;

bool moving = false;

unsigned long lastCmdTime = 0;
unsigned long lastDistTime = 0;


// =========================================================
// 5. SERVO CONTROL
// =========================================================

void setServo(int angle) {

    angle = constrain(angle, 0, 180);

    int pulseUs = SERVO_MIN_US +
        (SERVO_MAX_US - SERVO_MIN_US) * angle / 180;

    // duty = pulse / period * 2^resolution  (period = 20000 us at 50 Hz)
    uint32_t duty = (uint32_t)pulseUs * 65535UL / 20000UL;

    ledcWrite(SERVO_CHANNEL, duty);
}

Puthinarak:

// =========================================================
// 6. MOTOR CONTROL
// =========================================================

void setMotor(int index, int speedValue) {

    Motor &m = motors[index];

    speedValue = constrain(speedValue, -255, 255);

    if (speedValue == 0) {

        digitalWrite(m.a, LOW);
        digitalWrite(m.b, LOW);

        ledcWrite(m.channel, 0);

        return;
    }

    int direction = speedValue > 0 ? 1 : -1;

    bool aHigh = ((direction > 0) == m.fwdA);

    digitalWrite(m.a, aHigh ? HIGH : LOW);
    digitalWrite(m.b, aHigh ? LOW : HIGH);

    ledcWrite(m.channel, abs(speedValue));
}


// Left and right motor pairs

void driveSides(int left, int right) {

    left = constrain(left, -255, 255);
    right = constrain(right, -255, 255);

    leftSpeed = left;
    rightSpeed = right;

    setMotor(0, left);
    setMotor(1, left);

    setMotor(2, right);
    setMotor(3, right);

    moving = (left != 0 || right != 0);
}


// =========================================================
// 7. BASIC MOVEMENT
// =========================================================

void MoveForward(int speed)  { driveSides(speed, speed); }
void MoveBackward(int speed) { driveSides(-speed, -speed); }
void TurnRight(int speed)    { driveSides(speed, -speed); }
void TurnLeft(int speed)     { driveSides(-speed, speed); }
void Stop()                  { driveSides(0, 0); }


// =========================================================
// 8. SERIAL COMMAND HANDLER
// =========================================================

void handleCommand(String line) {

    line.trim();

    if (line.length() == 0) return;

    int firstComma = line.indexOf(',');

    if (firstComma < 0) return;

    String command = line.substring(0, firstComma);

    command.toUpperCase();

    // -----------------------------------------------------
    // CAMERA SERVO (does not refresh the motor timeout)
    // -----------------------------------------------------

    if (command == "SERVO") {

        setServo(line.substring(firstComma + 1).toInt());

        return;
    }

    // -----------------------------------------------------
    // DIFFERENTIAL DRIVE COMMAND
    // -----------------------------------------------------

    if (command == "DRIVE") {

        int secondComma = line.indexOf(',', firstComma + 1);

        if (secondComma < 0) return;

        int left = line.substring(firstComma + 1, secondComma).toInt();

        int right = line.substring(secondComma + 1).toInt();

        left = constrain(left, -255, 255);
        right = constrain(right, -255, 255);

        driveSides(left, right);

        lastCmdTime = millis();

        return;
    }

    // -----------------------------------------------------
    // LEGACY COMMAND SUPPORT
    // -----------------------------------------------------

    int speed = line.substring(firstComma + 1).toInt();

    speed = constrain((int)(speed * SPEED_SCALE), 0, 255);

    if (command == "FORWARD")       MoveForward(speed);
    else if (command == "BACKWARD") MoveBackward(speed);
    else if (command == "LEFT")     TurnLeft(speed);
    else if (command == "RIGHT")    TurnRight(speed);
    else if (command == "STOP")     Stop();
    else return;

    lastCmdTime = millis();
}


// =========================================================
// 9. ULTRASONIC DISTANCE
// =========================================================

float readDistanceCm() {

    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 8000);

    if (duration == 0) {
        return -1.0;
    }

    return (duration * 0.0343) / 2.0;
}


// =========================================================
// 10. SETUP
// =========================================================

void setup() {

    Serial.begin(115200);

    // Motor pins (forced LOW first so nothing twitches at boot)

    for (int i = 0; i < 4; i++) {

        pinMode(motors[i].a, OUTPUT);
        pinMode(motors[i].b, OUTPUT);

        digitalWrite(motors[i].a, LOW);
        digitalWrite(motors[i].b, LOW);

        ledcSetup(motors[i].channel, PWM_FREQUENCY, PWM_RESOLUTION);
        ledcAttachPin(motors[i].pwmPin, motors[i].channel);
        ledcWrite(motors[i].channel, 0);
    }

    // Camera servo

    ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_RESOLUTION);
    ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
    setServo(SERVO_HOME);

    // Ultrasonic pins

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    digitalWrite(TRIG_PIN, LOW);

    Stop();

    lastCmdTime = millis();

    Serial.println("ROBOT_READY");
}


// =========================================================
// 11. MAIN LOOP
// =========================================================

void loop() {

    // -----------------------------------------------------
    // Receive commands from Raspberry Pi
    // -----------------------------------------------------

    while (Serial.available()) {

        char c = Serial.read();

        if (c == '\n') {

            handleCommand(rx);

            rx = "";
        }

        else if (c != '\r') {

            if (rx.length() < 40) {
                rx += c;
            }
            else {
                rx = "";
            }
        }
    }


    // -----------------------------------------------------
    // Safety timeout
    // -----------------------------------------------------

    if (moving && millis() - lastCmdTime > CMD_TIMEOUT_MS) {

        Stop();
    }


    // -----------------------------------------------------
    // Ultrasonic telemetry
    // -----------------------------------------------------

    if (millis() - lastDistTime >= DIST_EVERY_MS) {

        lastDistTime = millis();

        float distance = readDistanceCm();

        Serial.print("DIST,");
        Serial.println(distance, 1);
    }
}