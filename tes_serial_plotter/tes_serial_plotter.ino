void setup() {
  Serial.begin(9600);
}

void loop() {
  Serial.print(200); // To freeze the lower limit
  Serial.print(" ");
  Serial.print(700); // To freeze the upper limit
  Serial.print(" ");
  int sensorValue = analogRead(A0);
  Serial.println(sensorValue);
}
