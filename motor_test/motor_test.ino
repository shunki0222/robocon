const int dir1=3;
const int dir2=4;
const int pwm=A0;

void setup() {
  pinMode(dir1,OUTPUT);
  pinMode(dir2,OUTPUT);
  pinMode(pwm,OUTPUT);

}

void loop() {
  digitalWrite(dir1,HIGH);
  digitalWrite(dir2,LOW);
  analogWrite(pwm,127);
  delay(1000);
  
  digitalWrite(dir1,LOW);
  digitalWrite(dir2,HIGH);
  analogWrite(pwm,255);
  delay(1000);

  analogWrite(pwm,0);
  delay(1000);


}
