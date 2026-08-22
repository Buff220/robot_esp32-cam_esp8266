#include <ESP8266WiFi.h>
#include <Servo.h>

#define SERVO1_PIN D3
#define SERVO2_PIN D4

static const int STOP_PULSE    = 1500;
static const int MAX_OFFSET    = 500;
static const unsigned long IDLE_STOP_MS = 1000;

Servo servo1, servo2;

char rxBuf[32];
uint8_t rxIdx = 0;
int lastS1 = 0, lastS2 = 0;
unsigned long lastRxMs = 0;

#define CLAMP(v, lo, hi) ((v)<(lo)?(lo):((v)>(hi)?(hi):(v)))

inline void applySpeed(int s1, int s2) {
    s1 = CLAMP(s1, -MAX_OFFSET, MAX_OFFSET);
    s2 = CLAMP(s2, -MAX_OFFSET, MAX_OFFSET);
    servo1.writeMicroseconds(STOP_PULSE + s1);
    servo2.writeMicroseconds(STOP_PULSE - s2);
}

inline void stopMotors() {
    servo1.writeMicroseconds(STOP_PULSE);
    servo2.writeMicroseconds(STOP_PULSE);
    lastS1 = 0;
    lastS2 = 0;
}

void dispatchLine() {
    char* sep = strchr(rxBuf, 'x');
    if (!sep) return;
    *sep = '\0';
    int s1 = atoi(rxBuf);
    int s2 = atoi(sep + 1);
    if (s1 != lastS1 || s2 != lastS2) {
        lastS1 = s1; 
        lastS2 = s2;
        applySpeed(s1, s2);
    }
}

void setup() {
    // Completely power down WiFi module to save power and free CPU cycles
    WiFi.mode(WIFI_OFF);
    WiFi.forceSleepBegin();
    delay(1);

    // Initialize hardware serial for RX only
    Serial.begin(115200);
    
    // Disable active TX driving on GPIO 1
    pinMode(1, INPUT);

    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
    stopMotors();

    lastRxMs = millis();
}

void loop() {
    // Process incoming command bytes directly from ESP32-CAM
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        lastRxMs = millis();

        if (c == '\n' || c == '\r') {
            if (rxIdx > 0) {
                rxBuf[rxIdx] = '\0';
                dispatchLine();
                rxIdx = 0;
            }
        } else if (rxIdx < (uint8_t)(sizeof(rxBuf) - 1)) {
            rxBuf[rxIdx++] = c;
        } else {
            rxIdx = 0;
        }
    }

    // Safety timeout: stop continuous rotation servos if connection is cut
    if (millis() - lastRxMs > IDLE_STOP_MS) {
        if (lastS1 != 0 || lastS2 != 0) {
            stopMotors();
        }
    }

    yield();
}
