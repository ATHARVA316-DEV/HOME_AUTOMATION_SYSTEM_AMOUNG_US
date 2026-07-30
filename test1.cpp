#include <Arduino.h>

const int trigPin = 9;
const int echoPin = 10;
const int ledPin = 6;   // LED connected to D6

const int threshold = 20; // Detection distance in cm

float getDistance() {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    long duration = pulseIn(echoPin, HIGH, 30000); // 30 ms timeout

    if (duration == 0) {
        return -1; // No echo received
    }

    return duration * 0.0343 / 2.0;
}

void setup() {
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    pinMode(ledPin, OUTPUT);

    Serial.begin(9600);
    Serial.println("Ultrasonic Obstacle Detection");
}

void loop() {
    float distance = getDistance();

    Serial.print("Distance: ");
    Serial.print(distance);
    Serial.println(" cm");

    if (distance > 0 && distance <= threshold) {
        digitalWrite(ledPin, HIGH);  // Turn LED ON
    } else {
        digitalWrite(ledPin, LOW);   // Turn LED OFF
    }

    delay(100);
}