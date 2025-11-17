#include <Servo.h>

Servo ESC;
int PotInput;
int Speed;

void setup() {
  // put your setup code here, to run once:
  ESC.attach(9, 1000, 2000);
  Serial.begin(9600);
}

void loop() {
  // put your main code here, to run repeatedly:
  PotInput = analogRead(A0);
  Serial.print(PotInput);
  Speed = map(PotInput, 0, 1023, 0, 180);
  ESC.write(Speed);
  Serial.print("  ");
  Serial.println(Speed);
}
