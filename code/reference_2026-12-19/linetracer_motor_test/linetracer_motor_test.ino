void setup() {
  pinMode(5, OUTPUT); // PWM L PIN
  pinMode(6, OUTPUT); // PWM R PIN
  pinMode(8, OUTPUT); // DIR L PIN
  pinMode(9, OUTPUT); // DIR R PIN

  digitalWrite(8, 0);
  digitalWrite(9, 0);

  Serial.begin(115200);
}

void loop() {
  analogWrite(5, 255);
  analogWrite(6, 255);
  digitalWrite(8, 0);
  digitalWrite(9, 0);
  Serial.println("1");
  delay(100);
  analogWrite(5, 255);
  analogWrite(6, 255);
  digitalWrite(8, 1);
  digitalWrite(9, 1);
  Serial.println("2");
  delay(100);
  analogWrite(5, 128);
  analogWrite(6, 128);
  digitalWrite(8, 0);
  digitalWrite(9, 0);
  Serial.println("3");
  delay(100);
  analogWrite(5, 128);
  analogWrite(6, 128);
  digitalWrite(8, 1);
  digitalWrite(9, 1);
  Serial.println("4");
  delay(100);
  analogWrite(5, 0);
  analogWrite(6, 0);
  digitalWrite(8, 0);
  digitalWrite(9, 0);
  Serial.println("done");
  delay(100);
}
