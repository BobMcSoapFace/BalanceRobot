#include <Wire.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_Sensor.h>

/*
 * 
 */

#define m1dir 2
#define m1step 3
#define m2dir 4
#define m2step 5
#define M_PI 3.14159265358979323846

const int ACCEL_OUTPUT_INTERVAL = 500; //millis - how often free-fall acceleration should be outputted
const int FULL_STEP_ROTATION = 240; //steps per rotation
const int MIN_DELAY = 600; //600 microseconds per step (around 8 rps)
const double CONTROL_ANGLE = -0.05; //reference angle for pid error
const double kp = -120.0; //proportional coefficient
const double ki = 4.0; //integral coefficient
const double kd = -5.0; //derivative coefficient
const double ROUND_THRESHOLD = 0.0;

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified();
double lastAngle = M_PI; //for pid
unsigned long lastTime = millis(); //for pid
int accel_output_timer = ACCEL_OUTPUT_INTERVAL; //for ACCEL_OUTPUT_INTERVAL

void setup() {
  //pin definitions
  // accelerometer initialization
  Serial.begin(9600); 
  Serial.println("Beginning serial print");
  pinMode(m1step, OUTPUT);
  pinMode(m2step, OUTPUT);
  pinMode(m1dir, OUTPUT);
  pinMode(m2dir, OUTPUT);
  digitalWrite(m1dir, HIGH);
  if(!accel.begin())
   {
      Serial.println("No ADXL345 sensor detected.");
      while(1);
   }
}
int getMotorDelay(double rps){
  int delayTime = 1000000.0/(FULL_STEP_ROTATION*rps); //returns rps to microsecond delay between steps
  return delayTime <= MIN_DELAY ? MIN_DELAY : delayTime;
}
double getMotorSpeed(double a_y, double a_z){
  //getting time
  unsigned long currentTime = millis();
  //getting angle of robot
  double currentAngle = atan(a_y/a_z) - CONTROL_ANGLE;
  double area = (currentAngle-lastAngle)*(currentTime-lastTime);
  double change = (currentAngle-lastAngle)/(currentTime-lastTime);
  double proportional = currentAngle;
  
  if(proportional<ROUND_THRESHOLD){
    proportional/=2.0;
  }

  Serial.println(currentAngle);

  lastAngle = currentAngle;
  lastTime = currentTime;
  //pid control algorithm
  return (kp * proportional) + (ki * area) + (kd * change);
}
void loop() {
  //get accel info 
  sensors_event_t event; 
  accel.getEvent(&event);
  
  double a_x = event.acceleration.x;
  double a_y = event.acceleration.y;
  double a_z = event.acceleration.z;
  // if(accel_output_timer <= 0){
  //   accel_output_timer = ACCEL_OUTPUT_INTERVAL;
  //   //reading acceleration
  //   //print accel info
  //   Serial.print("X: "); Serial.print(a_x); Serial.print("  ");
  //   Serial.print("Y: "); Serial.print(a_y); Serial.print("  ");
  //   Serial.print("Z: "); Serial.print(a_z); Serial.print("  ");
  //   Serial.print("m/s^2 ");
  // }
  //getting speed and time
  double speed = getMotorSpeed(a_y, a_z);
  int time = getMotorDelay(abs(speed));
  //direction control
  if(speed < 0){
    digitalWrite(m1dir, LOW);
    digitalWrite(m2dir, HIGH);
  } else {    
    digitalWrite(m1dir, HIGH);
    digitalWrite(m2dir, LOW);
  }
  //stepping motor
  digitalWrite(m1step, HIGH);
  digitalWrite(m2step, HIGH);
  delayMicroseconds(time/2.0);
  
  digitalWrite(m1step, LOW);
  digitalWrite(m2step, LOW);
  delayMicroseconds(time/2.0);
  
  accel_output_timer-=time;
   
}
