#include "main.h"
#include "motor.h"
#include "encoders/calibrated/CalibratedSensor.h"
#include "com.h"
#include "config.h"

#define SENSOR1_ID 1
#define SENSOR2_ID 3
#define SENSOR3_ID 2
#define SENSOR4_ID 0
    
#pragma region mot declaration

BLDCMotor motor1 = BLDCMotor(11,11.1);
BLDCMotor motor2 = BLDCMotor(11,11.1);
BLDCMotor motor3 = BLDCMotor(11,11.1);
BLDCMotor motor4 = BLDCMotor(11,11.1);


BLDCDriver3PWM driver1 = BLDCDriver3PWM(4,5,6);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(7,8,9);
BLDCDriver3PWM driver3 = BLDCDriver3PWM(10,11,12);
BLDCDriver3PWM driver4 = BLDCDriver3PWM(13,14,15);

MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor2 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor3 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor4 = MagneticSensorI2C(AS5600_I2C);

CalibratedSensor calibratedSensor1 = CalibratedSensor(sensor1, LUT_NUM, motor_1_lut);
CalibratedSensor calibratedSensor2 = CalibratedSensor(sensor2, LUT_NUM, motor_2_lut);
CalibratedSensor calibratedSensor3 = CalibratedSensor(sensor3, LUT_NUM, motor_3_lut);
CalibratedSensor calibratedSensor4 = CalibratedSensor(sensor4, LUT_NUM, motor_4_lut);

Motmot mot1{
  .motor=&motor1,
  .driver=&driver1,
  .sensor=&sensor1,
  .addr=1,
  .calibratedSensor=&calibratedSensor1,
};
Motmot mot2{
  .motor=&motor2,
  .driver=&driver2,
  .sensor=&sensor2,
  .addr=2,
  .calibratedSensor=&calibratedSensor2
};
Motmot mot3{
  .motor=&motor3,
  .driver=&driver3,
  .sensor=&sensor3,
  .addr=0,
  .calibratedSensor=&calibratedSensor3
};
Motmot mot4{
  .motor=&motor4,
  .driver=&driver4,
  .sensor=&sensor4,
  .addr=3,
  .calibratedSensor=&calibratedSensor4
};

#pragma endregion


bool step = true;
unsigned long timer = millis();
float speeds[] = {0.0, 0.0, 0.0, 0.0};
int16_t rpmspeeds[]={0,0,0,0};


i2cmux mux = i2cmux(&Wire1);

//Com pico = Com(4, 4, 115200, &Serial1);

void setup() { 
  Serial.begin(115200);
  Serial1.begin(115200);
  //pico.init();
  
  #ifdef CALIBRATION || DEBUG
  while(!Serial.available());
  Serial.read();
  #endif

  Wire1.setSDA(2);
  Wire1.setSCL(3);

  Wire1.begin();
  mux.init();
  
  
  motor1.useMonitoring(Serial);
  motor2.useMonitoring(Serial);
  motor3.useMonitoring(Serial);
  motor4.useMonitoring(Serial);
  
  #pragma region Motors Init
  driver1.voltage_power_supply = 10;
  driver1.pwm_frequency = 20000;
  driver1.init();

  driver2.voltage_power_supply = 10;
  driver2.pwm_frequency = 20000;
  driver2.init();

  driver3.voltage_power_supply = 10;
  driver3.pwm_frequency = 20000;
  driver3.init();

  driver4.voltage_power_supply = 10;
  driver4.pwm_frequency = 20000;
  driver4.init();

  // link the motor and the driver
  motor1.linkDriver(&driver1);
  motor2.linkDriver(&driver2);
  motor3.linkDriver(&driver3);
  motor4.linkDriver(&driver4);

  sensor1.init(&Wire1);
  sensor2.init(&Wire1);
  sensor3.init(&Wire1);
  sensor4.init(&Wire1);

  #ifdef CALIBRATION
  mux.setPort(SENSOR1_ID);
  calibratedSensor1.calibrate(motor1);  
  //Serial.println("Primeiro Sensor");
  mux.setPort(SENSOR2_ID);
  calibratedSensor2.calibrate(motor2);

  mux.setPort(SENSOR3_ID);
  calibratedSensor3.calibrate(motor3);  

  mux.setPort(SENSOR4_ID);
  calibratedSensor4.calibrate(motor4);  
  #endif

  motor1.linkSensor(&calibratedSensor1);
  motor2.linkSensor(&calibratedSensor2);
  motor3.linkSensor(&calibratedSensor3);
  motor4.linkSensor(&calibratedSensor4);

  // aligning voltage [V]
  motor1.voltage_sensor_align = 5;
  motor2.voltage_sensor_align = 5;
  motor3.voltage_sensor_align = 5;
  motor4.voltage_sensor_align = 5;

  // set motion control loop to be used
  motor1.controller = MotionControlType::velocity;
  motor2.controller = MotionControlType::velocity;
  motor3.controller = MotionControlType::velocity;
  motor4.controller = MotionControlType::velocity;
  
  motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor2.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor3.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor4.foc_modulation = FOCModulationType::SpaceVectorPWM;
  
  float kp, ki, kd, tf;
  kp = 0.6;
  ki = 3.0;
  kd = 0.0;
  tf = 0.05;


  motor1.PID_velocity.P = kp;
  motor1.PID_velocity.I = ki;
  motor1.PID_velocity.D = kd;
  
  motor2.PID_velocity.P = kp;
  motor2.PID_velocity.I = ki;
  motor2.PID_velocity.D = kd;

  motor3.PID_velocity.P = kp;
  motor3.PID_velocity.I = ki;
  motor3.PID_velocity.D = kd;

  motor4.PID_velocity.P = kp;
  motor4.PID_velocity.I = ki;
  motor4.PID_velocity.D = kd;
  
  // default voltage_power_supply
  motor1.voltage_limit = 10;
  motor2.voltage_limit = 10;
  motor3.voltage_limit = 10;
  motor4.voltage_limit = 10;

  // velocity low pass filtering time constant
  
  motor1.LPF_velocity.Tf = tf;
  motor2.LPF_velocity.Tf = tf;
  motor3.LPF_velocity.Tf = tf;
  motor4.LPF_velocity.Tf = tf;

  // initialize motor
  motor1.init();
  motor2.init();
  motor3.init();
  motor4.init();

  // align encoder and start FOC
  mux.setPort(SENSOR1_ID);
  Serial.println(motor1.initFOC());
  
  mux.setPort(SENSOR2_ID);
  Serial.println(motor2.initFOC());
  
  mux.setPort(SENSOR3_ID);
  Serial.println(motor3.initFOC());
  
  mux.setPort(SENSOR4_ID);
  Serial.println(motor4.initFOC());

  #pragma endregion

  #ifdef CALIBRATION
  while(1);
  #endif

  #ifdef DEBUG
  Serial.println(F("Motor ready."));
  Serial.println(F("Set the target velocity using serial terminal:"));
  
  Serial.println("Target velocity: 1 rad/s");
  Serial.println("Voltage limit 2V");
  #endif

  delay(20);
  Serial1.print('v');
}

void loop() {

  //pico.receive();

  receive_data(speeds);
  
  mux.setPort(SENSOR1_ID);
  motor1.move(speeds[0]);
  motor1.loopFOC();
  
  mux.setPort(SENSOR2_ID);
  motor2.move(speeds[1]);
  motor2.loopFOC();
  
  mux.setPort(SENSOR3_ID);
  motor3.move(speeds[2]);
  motor3.loopFOC();
  
  mux.setPort(SENSOR4_ID);
  motor4.move(speeds[3]);
  motor4.loopFOC();
  
}

float rpm2rad(int16_t a){
  return (float)(a)*0.104;
}




