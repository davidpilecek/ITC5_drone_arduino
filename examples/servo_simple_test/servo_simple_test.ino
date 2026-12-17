#include <Servo.h>

Servo servo[2];

const int servoPins[2] = {36, 37};
const int minPWM = 600;
const int maxPWM = 2200;

int pwm[2] = {1500, 1500};

int posA[2] = {1500, 1500};
int posB[2] = {1500, 1500};

void updateServos() {
    for (int i = 0; i < 2; i++) {
        servo[i].writeMicroseconds(pwm[i]);
    }
}

void printPosition(const char* name, int pos[]) {
    Serial.print(name);
    Serial.print(": Servo 1 = ");
    Serial.print(pos[0]);
    Serial.print(" us, Servo 2 = ");
    Serial.print(pos[1]);
    Serial.println(" us");
}

void setup() {
    Serial.begin(115200);
    Serial.setTimeout(100);

    for (int i = 0; i < 2; i++) {
        servo[i].attach(servoPins[i], minPWM, maxPWM);
    }

    updateServos();
    Serial.println("Servo calibration ready.");
}

void loop() {
    if (!Serial.available()) return;

    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "a") {
        // Save position A
        memcpy(posA, pwm, sizeof(pwm));
        printPosition("Saved A", posA);
    }
    else if (cmd == "b") {
        // Save position B
        memcpy(posB, pwm, sizeof(pwm));
        printPosition("Saved B", posB);
    }
    else if (cmd == "A") {
        // Recall position A
        memcpy(pwm, posA, sizeof(pwm));
    }
    else if (cmd == "B") {
        // Recall position B
        memcpy(pwm, posB, sizeof(pwm));
    }
    else if (cmd == "p") {
        printPosition("Position A", posA);
        printPosition("Position B", posB);
    }
    else {
        int id, value;

        if (sscanf(cmd.c_str(), "%d %d", &id, &value) == 2) {
            if (id >= 1 && id <= 2) {
                pwm[id - 1] = constrain(value, minPWM, maxPWM);
            }
        }
    }

    updateServos();
    printPosition("Current", pwm);
}