// ===== MOTOR CONFIG =====

const int PWM_FREQUENCY = 20000;
const int PWM_RESOLUTION = 8;
const float SPEED_SCALE = 1.0;
const unsigned long CMD_TIMEOUT_MS = 500;  

struct Motor {
    uint8_t a;
    uint8_t b;
    uint8_t pwmPin;
    uint8_t channel;
    bool fwdA;
};

// left: M1, M2   right: M3, M4
Motor motors[4] = {
    {25, 26, 33, 0, true},   // M1
    {32, 27, 14, 1, false},  // M2
    {21, 18, 5, 2, true},    // M3
    {23, 22, 19, 3, true}    // M4
};

// ===== STATE =====

String rx = "";
bool moving = false;
unsigned long lastCmdTime = 0;

// ===== MOTOR CONTROL =====

void setMotor(int index, int speedValue) {
    Motor &m = motors[index];
    speedValue = constrain(speedValue, -255, 255);

    if (speedValue == 0) {
        digitalWrite(m.a, LOW);
        digitalWrite(m.b, LOW);
        ledcWrite(m.channel, 0);
        return;
    }

    bool aHigh = ((speedValue > 0) == m.fwdA);
    digitalWrite(m.a, aHigh ? HIGH : LOW);
    digitalWrite(m.b, aHigh ? LOW : HIGH);
    ledcWrite(m.channel, abs(speedValue));
}

void driveSides(int left, int right) {
    left = constrain(left, -255, 255);
    right = constrain(right, -255, 255);

    setMotor(0, left);
    setMotor(1, left);
    setMotor(2, right);
    setMotor(3, right);

    moving = (left != 0 || right != 0);
}

void MoveForward(int speed)  { driveSides(speed, speed); }
void MoveBackward(int speed) { driveSides(-speed, -speed); }
void TurnRight(int speed)    { driveSides(speed, -speed); }
void TurnLeft(int speed)     { driveSides(-speed, speed); }
void Stop()                  { driveSides(0, 0); }

// ===== SERIAL COMMANDS =====

void handleCommand(String line) {
    line.trim();
    if (line.length() == 0) return;

    int firstComma = line.indexOf(',');
    if (firstComma < 0) return;

    String command = line.substring(0, firstComma);
    command.toUpperCase();

    // DRIVE,left,right
    if (command == "DRIVE") {
        int secondComma = line.indexOf(',', firstComma + 1);
        if (secondComma < 0) return;

        int left = line.substring(firstComma + 1, secondComma).toInt();
        int right = line.substring(secondComma + 1).toInt();

        driveSides(left, right);
        lastCmdTime = millis();
        return;
    }

    // FORWARD / BACKWARD / LEFT / RIGHT / STOP,speed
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

// ===== SETUP =====

void setup() {
    Serial.begin(115200);

    // pins LOW first so nothing twitches at boot
    for (int i = 0; i < 4; i++) {
        pinMode(motors[i].a, OUTPUT);
        pinMode(motors[i].b, OUTPUT);
        digitalWrite(motors[i].a, LOW);
        digitalWrite(motors[i].b, LOW);

        ledcSetup(motors[i].channel, PWM_FREQUENCY, PWM_RESOLUTION);
        ledcAttachPin(motors[i].pwmPin, motors[i].channel);
        ledcWrite(motors[i].channel, 0);
    }

    Stop();
    lastCmdTime = millis();
    Serial.println("ROBOT_READY");
}

// ===== LOOP =====

void loop() {
    // read commands from the Pi
    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n') {
            handleCommand(rx);
            rx = "";
        } else if (c != '\r') {
            if (rx.length() < 40) rx += c;
            else rx = "";
        }
    }

    // safety stop
    if (moving && millis() - lastCmdTime > CMD_TIMEOUT_MS) {
        Stop();
    }
}