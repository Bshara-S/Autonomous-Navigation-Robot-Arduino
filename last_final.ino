#include <SteeringDualH.h>
#include "Ultrasonic.h"
#include <math.h>

SteeringDualH robot;
Ultrasonic us1(2, 3); //(trig, echo) rotation
Ultrasonic usr(6, 7); //(trig, echo) right
Ultrasonic usl(4, 5); //(trig, echo) left

int bias = -2;

// servo pin
const int pin = 8;

// Motor pins 
int dir1PinA  = 48;
int dir2PinA  = 46;
int speedPinA = 44;

int dir1PinB  = 49;
int dir2PinB  = 47;
int speedPinB = 45;

// parameters
int slow =-25;
int fast =-40;
int R, F, L; //rotating us
int distr, distl; // left and right us
int totaldistance;
float sing;
float har;
int kp = 2;
int kd = 4;
int flag1 = 1;
int flag3 =1;
int flag5 =1;
int flags = 1;

float accelerate_x;
float accelerate_y;
float accelerate_z;

int ax_ADC;
int ay_ADC;
int az_ADC;

float ax_voltage;
float ay_voltage;
float az_voltage;

const float reference_voltage = 5.0;
const int max_ADC = 1023;

const float sensetivity = 0.3; // v/g
const float x_bias_voltage = 1.63;
const float y_bias_voltage = 1.64;
const float z_bias_voltage = 1.71;

float ax_g;
float ay_g;
float az_g;

float ax_ms2;
float ay_ms2;
float az_ms2;

const float earth_gravity = 9.81;


const bool DEBUG_PRINTS = true;              
unsigned long lastPrint = 0;
const unsigned long PRINT_EVERY_MS = 400;

const int START_FORWARD_MS = 50;
const int TURN_PULSE_MS    = 150;
const int FORWARD_PULSE_MS = 30;



const float DEADBAND_XY = 6.0;          

const float SENSOR_GAIN_XY = 1.05;     

const float IN_RANGE_XY = 3.0;          

const float EMA_ALPHA = 0.35;          

float fmap(float x, float in_min, float in_max, float out_min, float out_max) {
  if (in_max == in_min) return out_min;
  float t = (x - in_min) / (in_max - in_min);
  return out_min + t * (out_max - out_min);
}

float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

float applyDeadband(float v, float db) {
  if (fabs(v) < db) return 0;
  return v;
}

//LDR
int pin1=A8; //left
int pin2=A9; //right
int speed;

void setup() {
  Serial.begin(9600);
  pinMode(pin, OUTPUT);

  robot.attach(46, 48, 44, 49, 47, 45);
  robot.setBias(bias);
  delay(2000);

}

void loop() {

scanAndMeasure();
delay(30);
measureAndPrint();
delay(30);

//loop1
while ((distr>=80 || distl >=80) && (flag1 == 1)){// && F < 200) {
  robot.straight(fast);
  delay(500);
  Serial.println("loop1");
  scanAndMeasure();
  delay(30);
  measureAndPrint();
  delay(30);
  flag1 = 0;
}
//robot.stop();
//delay(300);
scanAndMeasure();
delay(30);
measureAndPrint();
delay(30);
int counter = 0;
//loop2
while ((distl < 60 || distr < 60) && (flags == 1)){// && (L < 120 || R < 150)){
    totaldistance = distr+distl+20;
    sing = ((distl-distr)/abs((distl-distr)));
    har = sing*50;
      robot.stop();
      delay(200);
      robot.turn(har);
      delay(1000);
      robot.stop();
      delay(200);
      scanAndMeasure();
      delay(30);
      int last_F = 150;
      while (F > ((totaldistance / 2.0)-3))
      {
        robot.straight(fast);
        frontscanAndMeasure();
        delay(30);
        if (last_F < F){
          break;
        }
        else if (F > 100){
          break;
        }
        last_F = F;
      }
      robot.stop();
      delay(200);
      robot.turn(-har);
      delay(1000);
      robot.stop();
      delay(200);
      robot.straight(slow);
      delay(1000);
      robot.stop();
      delay(200);
      unsigned long t = millis();
      while (millis()-t< 4000){
        robot.straight(1.1 * fast);
        measureAndPrint();
        if (distr > 100 || distl > 100){
          break;
        }
        else if ((abs(distr - distl))>10){
          break;
        }
      }
    Serial.println("loop2:");
    scanAndMeasure();
    delay(30);
    measureAndPrint();
    delay(30);
    if (R > 200 && distr > 200){
      robot.stop();
      delay(200);
      robot.turn(-50);
      delay(350);
      unsigned long t0 = millis();
      while (millis()-t0 < 5000){
      robot.straight(slow);
      scanAndMeasure();
      delay(30);
      measureAndPrint();
      delay(30);
      if (distr < 50 || R < 50){
        break;
      }
      }
      robot.stop();
      delay(200);
      scanAndMeasure();
      delay(30);
      measureAndPrint();
      delay(30);
      flags=0;
    }
    else {
      counter = counter +1;
    }
  if (counter == 2)
  {
    flags = 0;
    }
}


//loop3
scanAndMeasure();
delay(30);
measureAndPrint();
delay(30);
int last_e = 0;
 if ((distl>70 || L > 70) )
 {
  while (R < 70 || distr < 70){
    flag3=0;
    int mindist = min(distr , (R-10));
    int e;
    if (distr < R)
    {
      e = 20 - mindist;
    }
    else
    {
      e = 35 - mindist;
    }
    int de = e - last_e;
    //(-)right (+)left
    float u = kp*e + kd*de;
    u = constrain(u, -70, 70);
    robot.turn(u);
    delay(300);
    robot.straight(fast);
    delay(300);
    last_e = e;
    rightscanAndMeasure();
    delay(30);
    measureAndPrint();
    delay(30);
  }
  Serial.println("loop3:");
  scanAndMeasure();
  delay(30);
  measureAndPrint();
  delay(30);  
 }
 if (flag3==0)
 {
  robot.turn(-30);
  delay(500);
 }


//loop 4
int go_right = 0;
int go_left = 0;
while (flag3==0){
gmeasure();
delay(10);
robot.straight(fast);
delay(START_FORWARD_MS);

  int last_ex = 0;
  int last_ey = 0;

  while (abs(accelerate_x) > 0 || abs(accelerate_y) > 0) {

    int ex = (int)accelerate_x;
    int ey = (int)accelerate_y;

    int ux = kp * ex;
    int uy = kp * ey;

    int u = (int)sqrt((float)(ux * ux) + (float)(uy * uy));

    // (+)left (-)right
    unsigned long ct = millis;
    if (accelerate_x > 0 && accelerate_y > 0) {
      robot.turn(40);
      delay(200);
      robot.straight(fast);
      delay(FORWARD_PULSE_MS);
      gmeasure();
      delay(5);
    }
    else if (accelerate_x < 0 && accelerate_y > 0) {
      robot.turn(-40);
      delay(200);
      robot.straight(fast);
      delay(FORWARD_PULSE_MS);
      gmeasure();
      delay(5);
    }
    else if (accelerate_x < 0 && accelerate_y > 10){
      while (millis-ct<1500){
        robot.turn(-40);
        robot.straight(fast);
        gmeasure();
        delay(5);
        if (accelerate_x < 0 && accelerate_y > 0){
          robot.straight(-fast);
          delay(1500);
          robot.turn(-40);
          delay(200);
          robot.straight(fast);
          break;
        } 
      
      }
    }
    else if  (accelerate_x > 0 && accelerate_y > 10){
      while (millis-ct<1500){
        robot.turn(40);
        robot.straight(fast);
        gmeasure();
        delay(5);
        if (accelerate_x > 0 && accelerate_y > 0){
          robot.straight(-fast);
          delay(1500);
          robot.turn(40);
          delay(200);
          robot.straight(fast);
          break;
        } 
      
      }
    }
    else if (accelerate_x > 0 && accelerate_y < 0) {
      robot.turn(-40);
      delay(200);
      robot.straight(fast);
      delay(FORWARD_PULSE_MS);
      gmeasure();
      delay(5);
    }
    else if (accelerate_x < 0 && accelerate_y < 0) {
      robot.turn(40);
      delay(200);
      robot.straight(fast);
      delay(FORWARD_PULSE_MS);
      gmeasure();
      delay(5);
    }
    /*
    else if (accelerate_x = 0 && accelerate_y > 0 && (go_left = 1)) {
    robot.straight(-fast);
    delay(1500);
    robot.turn(30);
    delay(200);
    gmeasure();
    delay(5);
    }
    else if (accelerate_x = 0 && accelerate_y > 0 && (go_right=1)) {
    robot.straight(-fast);
    delay(1500);
    robot.turn(-30);
    delay(200);
    gmeasure();
    delay(5);
    }
    */
    last_ex = ex;
    last_ey = ey;

    robot.straight(fast);
    delay(FORWARD_PULSE_MS);
    gmeasure();
    delay(5);

    if (DEBUG_PRINTS && millis() - lastPrint >= PRINT_EVERY_MS) {
      lastPrint = millis();
      Serial.print("u\t");
      Serial.println(u);
    }
    int LLDR=analogRead(pin1);
    int speedl=map(LLDR,0,1023,0,200);  //speed left

    //right LDR
    int RLDR=analogRead(pin2);
    int speedr=map(RLDR,0,1023,0,200);  //speed left

    if (LLDR > 16 || RLDR > 16){
     flag5 = 0;
     break;
    }
  
  }
/*
  if ((go_right==1)){
    unsigned long time = millis();
    while ((millis()-time)<2000){
      robot.straight(slow);
      robot.turn(20);
      int LLDR=analogRead(pin1);
      //int speedl=map(LLDR,0,1023,0,200);  //speed left

      //right LDR
      int RLDR=analogRead(pin2);
      //int speedr=map(RLDR,0,1023,0,200);  //speed left
      if (LLDR < 20 || RLDR < 20){
        break;
      }
    }
  
  }
 */
  int LLDR=analogRead(pin1);
    //int speedl=map(LLDR,0,1023,0,200);  //speed left

    //right LDR
    int RLDR=analogRead(pin2);
    //int speedr=map(RLDR,0,1023,0,200);  //speed left

    if (LLDR > 15 || RLDR > 15){
     flag5 = 0;
     break;
    }

}

flag5=0;
//loop5
while (flag5==0){


 int LLDR=analogRead(pin1);
 int speedl=100 * map(LLDR,0,1023,0,200);  //speed left
 speedl = constrain( speedl, 0, 60);
 Serial.print(LLDR);
Serial.print('\t');
//Serial.print(speedl);
Serial.print('\t');
 //right LDR
 int RLDR=analogRead(pin2);
 int speedr=100 * map(RLDR,0,1023,0,200);  //speed left
 speedr = constrain( speedr, 0, 60);
Serial.print(RLDR);
Serial.print('\t');
//Serial.print(speedr);
Serial.println('\t');

 //turn left/right
 int turn=LLDR-RLDR;

 if ((LLDR > 170) && (RLDR > 170))
 {
  digitalWrite(dir2PinA, HIGH);
  digitalWrite(dir1PinA, LOW);
  analogWrite(speedPinA, 0);
  digitalWrite(dir1PinB, HIGH);
  digitalWrite(dir2PinB, LOW);
  analogWrite(speedPinB, 0);
  delay(5000);
}
else if (LLDR > 260 || RLDR > 260){
  digitalWrite(dir2PinA, HIGH);
  digitalWrite(dir1PinA, LOW);
  analogWrite(speedPinA, 0);
  digitalWrite(dir1PinB, HIGH);
  digitalWrite(dir2PinB, LOW);
  analogWrite(speedPinB, 0);
  delay(5000);
}
  else if (turn<=-25) { 
  digitalWrite(dir2PinA, HIGH);
  digitalWrite(dir1PinA, LOW);
  analogWrite(speedPinA, speedl);
  digitalWrite(dir1PinB, HIGH);
  digitalWrite(dir2PinB, LOW);
  analogWrite(speedPinB, 1.8 * speedr);
}
 
 else if (turn>=20)
  { 
  digitalWrite(dir2PinA, HIGH);
  digitalWrite(dir1PinA, LOW);
  analogWrite(speedPinA, 1.8 * speedl);
  digitalWrite(dir1PinB, HIGH);
  digitalWrite(dir2PinB, LOW);
  analogWrite(speedPinB, speedr);
}
else if (turn <20 && turn > -25)
 { 
  digitalWrite(dir2PinA, HIGH);
  digitalWrite(dir1PinA, LOW);
  analogWrite(speedPinA, speedr);
  digitalWrite(dir1PinB, HIGH);
  digitalWrite(dir2PinB, LOW);
  analogWrite(speedPinB, speedr);
}

}
}



// --- Servo control WITHOUT Servo.h ---
// send one 20ms period pulse, width in microseconds (usually 1000-2000)
void servoPulseUS(int us) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(us);
  digitalWrite(pin, LOW);
  delayMicroseconds(20000 - us); // complete 20ms frame
}

// move servo to angle by sending pulses for some time so it reaches position
void servoWriteAngle(int angle) {
  angle = constrain(angle, 0, 180);

  // map angle to pulse width (SG90 typical)
  int us = map(angle, 0, 180, 1000, 2000);

  // keep sending pulses ~0.5s so the servo reaches/stabilizes
  for (int i = 0; i < 25; i++) {   // 25 * 20ms = 500ms
    servoPulseUS(us);
  }
}

void scanAndMeasure() {
  // Right
  servoWriteAngle(0);
  delay(300);
  R = us1.ranging(CM);
  delay(50);

  // Front
  servoWriteAngle(80);
  delay(300);
  F = us1.ranging(CM);
  delay(50);

  // Left
  servoWriteAngle(180);
  delay(300);
  L = us1.ranging(CM);
  delay(50);

  Serial.print("\tL="); Serial.print(L);
  Serial.print("\tF="); Serial.print(F);
  Serial.print("\tR="); Serial.println(R);
}

void rightscanAndMeasure() {
  // Right
  servoWriteAngle(0);
  delay(150);
  R = us1.ranging(CM);
  delay(30);

  Serial.print("\tL="); Serial.print(L);
  Serial.print("\tF="); Serial.print(F);
  Serial.print("\tR="); Serial.println(R);
  Serial.print("\tdistl="); Serial.print(distl);
  Serial.print("\tdistr="); Serial.println(distr);
}

void frontscanAndMeasure() {
  // Right
  servoWriteAngle(80);
  delay(300);
  F = us1.ranging(CM);
  delay(30);

  Serial.print("\tL="); Serial.print(L);
  Serial.print("\tF="); Serial.print(F);
  Serial.print("\tR="); Serial.println(R);
  Serial.print("\tdistl="); Serial.print(distl);
  Serial.print("\tdistr="); Serial.println(distr);
}

void measureAndPrint() {

  // Measure Right
  distr = usr.ranging(CM);
  delay(80);

  // Measure Left
  distl = usl.ranging(CM);
  delay(80);


  // Print results
  Serial.print("distll: ");
  Serial.print(distl);
  Serial.print(" cm\t");

  Serial.print("distr: ");
  Serial.print(distr);
  Serial.println(" cm\t");
}

void gmeasure() {
  ax_ADC = analogRead(A0);
  ay_ADC = analogRead(A1);
  az_ADC = analogRead(A3);

  ax_voltage = reference_voltage * ax_ADC / max_ADC;
  ay_voltage = reference_voltage * ay_ADC / max_ADC;
  az_voltage = reference_voltage * az_ADC / max_ADC;

  ax_g = (ax_voltage - x_bias_voltage) / sensetivity;
  ay_g = (ay_voltage - y_bias_voltage) / sensetivity;
  az_g = (az_voltage - z_bias_voltage) / sensetivity;

  ax_ms2 = ax_g * earth_gravity;
  ay_ms2 = ay_g * earth_gravity;
  az_ms2 = az_g * earth_gravity;

 
  static float ax_f = 0, ay_f = 0, az_f = 0;
  ax_f = EMA_ALPHA * ax_ms2 + (1.0 - EMA_ALPHA) * ax_f;
  ay_f = EMA_ALPHA * ay_ms2 + (1.0 - EMA_ALPHA) * ay_f;
  az_f = EMA_ALPHA * az_ms2 + (1.0 - EMA_ALPHA) * az_f;

  
  float ax_in = clampf(ax_f * SENSOR_GAIN_XY, -IN_RANGE_XY, IN_RANGE_XY);
  float ay_in = clampf(ay_f * SENSOR_GAIN_XY, -IN_RANGE_XY, IN_RANGE_XY);

  accelerate_x = fmap(ax_in,  IN_RANGE_XY, -IN_RANGE_XY,  50, -50);
  accelerate_y = fmap(ay_in,  IN_RANGE_XY, -IN_RANGE_XY,  50, -50);

  float az_in = clampf(az_f, -10.0, 10.0);
  accelerate_z = fmap(az_in, 10, -10, 90, -90);

  accelerate_x = applyDeadband(accelerate_x, DEADBAND_XY);
  accelerate_y = applyDeadband(accelerate_y, DEADBAND_XY);

  if (DEBUG_PRINTS && millis() - lastPrint >= PRINT_EVERY_MS) {
    Serial.print("voltage\t");
    Serial.print(ax_voltage);
    Serial.print('\t');
    Serial.print(ay_voltage);
    Serial.print('\t');
    Serial.println(az_voltage);

    Serial.print("g\t");
    Serial.print(ax_g);
    Serial.print('\t');
    Serial.print(ay_g);
    Serial.print('\t');
    Serial.println(az_g);

    Serial.print("ms2\t");
    Serial.print(ax_ms2);
    Serial.print('\t');
    Serial.print(ay_ms2);
    Serial.print('\t');
    Serial.println(az_ms2);

    Serial.print("accelerate\t");
    Serial.print(accelerate_x);
    Serial.print('\t');
    Serial.print(accelerate_y);
    Serial.print('\t');
    Serial.println(accelerate_z);
  }
}
