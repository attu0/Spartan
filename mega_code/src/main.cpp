#include <Arduino.h>

const int LED_PIN = LED_BUILTIN;  // Pin 13 on Arduino Mega 2560
unsigned long counter = 0;

int addNumbers(int a, int b);

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  while (!Serial) {
    ;  // Wait for Serial port on boards that require it
  }

  delay(200);
  Serial.println("=== Arduino Mega 2560 PlatformIO Test ===");
  Serial.print("2 + 3 = ");
  Serial.println(addNumbers(2, 3));
}

void loop() {
  counter++;

  digitalWrite(LED_PIN, HIGH);
  Serial.print("[Tick ");
  Serial.print(counter);
  Serial.println("] LED ON");
  delay(500);

  digitalWrite(LED_PIN, LOW);
  Serial.print("[Tick ");
  Serial.print(counter);
  Serial.println("] LED OFF");
  delay(500);
}

int addNumbers(int a, int b) {
  return a + b;
}