 /**
 * Torque control example using voltage control loop.
 * 
 * Most of the low-end BLDC driver boards doesn't have current measurement therefore SimpleFOC offers 
 * you a way to control motor torque by setting the voltage to the motor instead hte current. 
 * 
 * This makes the BLDC motor effectively a DC motor, and you can use it in a same way.
 */
#include <SimpleFOC.h>

// magnetic sensor instance - SPI
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Czero = TwoWire(0); //M0
//TwoWire I2Czero = TwoWire(1); //M1
// magnetic sensor instance - I2C
// MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
// magnetic sensor instance - analog output
// MagneticSensorAnalog sensor = MagneticSensorAnalog(A1, 14, 1020);

// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(11);
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22); //M0
//BLDCDriver3PWM driver = BLDCDriver3PWM(26,27,14,12); //M1


// voltage set point variable
float target_voltage = 0;
// instantiate the commander
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_voltage, cmd); }

int flag;
float startTime;
float currentTime;

void setup() {

  // use monitoring with serial 
  Serial.begin(115200);
  // enable more verbose output for debugging
  // comment out if not needed
  SimpleFOCDebug::enable(&Serial);

  // initialise magnetic sensor hardware
  I2Czero.begin(19,18, 400000UL);   //SDA0, SCL0
  //I2Czero.begin(23,5, 400000UL);   //SDA1, SCL1
  sensor.init(&I2Czero);
  // link the motor to the sensor
  motor.linkSensor(&sensor);

  // power supply voltage
  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);

  // aligning voltage 
  motor.voltage_sensor_align = 5;
  // choose FOC modulation (optional)
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  // set motion control loop to be used
  motor.controller = MotionControlType::torque;

  // comment out if not needed
  motor.useMonitoring(Serial);

  // initialize motor
  motor.init();
  // align sensor and start FOC
  motor.initFOC();

  // add target command T
  command.add('T', doTarget, "target voltage");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set the target voltage using serial terminal:"));
  flag = 0;
  _delay(1000);
}

void loop() {
  int current_angle = sensor.getAngle();
  Serial.println(current_angle);
  // main FOC algorithm function
  // the faster you run this function the better
  // Arduino UNO loop  ~1kHz
  // Bluepill loop ~10kHz
  motor.loopFOC();

  // Motion control function
  // velocity, position or voltage (defined in motor.controller)
  // this function can be run at much lower frequency than loopFOC() function
  // You can also use motor.move() and set the motor.target in the code

  switch(flag){
    case 0:
      motor.move(target_voltage); //Move to 110degs

      if(current_angle >= 10*(110*PI/180)){
        motor.move(0);
        flag = 1;
      }
    break;
    case 1:
      startTime = micros(); //Pause 1s
      flag = 2;
    break;
    case 2:
      currentTime = micros();
      if(currentTime-startTime >= 10000){
        flag = 3;
      }
    break;
    case 3:
      motor.move(-target_voltage); //Move back to 45

      if(current_angle <= 10*(45*PI/180)){
        flag = 0;
      }
    break;
  }
  
  
  // if (current_angle < 10*(PI/4)){ //10*pi/4 as we have gearbox on
  //   motor.move(target_voltage);
  // }else{
  //   motor.move(0);
  // }
  
  
  // user communication
  command.run();
}