/*
Code for calculating Position, Velocity And Torque characteristics of our Actuator
We enter our desired Output Angle, program calculates Input Angle, then returns output position, velocity and torque
*/

#include <SimpleFOC.h>

float outputStart;

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Czero = TwoWire(0);
TwoWire I2Cone = TwoWire(1);

//Motor Parameters
BLDCMotor motor = BLDCMotor(11);                        //Our motor is GM5208-24, with 22 pole-pairs
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22);


//Command Settings
//Enter "T+Position" in the serial monitor to make the motor rotate in closed loop
  //For example, input the radian system "T3.14" to let the motor rotate 180°
//NOTE: With the gearbox attached, output motion is reduced by a factor of 10.
  //I.e. Enter "T31.4" to let the ACTUATOR rotate 180°
float target_pos = 0.0;
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_pos, cmd); }

void setup() {
  // Serial.begin(115200);
  // _delay(750);

  I2Czero.begin(19,18, 400000);   //SDA0,SCL0
  I2Cone.begin(23,5, 400000);
  sensor.init(&I2Czero);
  sensor1.init(&I2Cone);
  //Connect the Motor Object with the Sensor Object
  motor.linkSensor(&sensor);

  //Supply Voltage Setting [V]
  driver.voltage_power_supply = 12;                   //According to the supply voltage, modify the value of voltage_power_supply here
  driver.init();

  //Connect the Motor and Driver Objects
  motor.linkDriver(&driver);
  
  //FOC Model Selection
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  //Motion Control Mode Settings
  motor.controller = MotionControlType::angle;

  //Speed PID Setting                                     
  motor.PID_velocity.P = 0.3;             //According to the selected motor, modify the PID parameters here to achieve better results
  motor.PID_velocity.I = 20;              //Vales shown here are for GM5208-24
  //Angle PID Setting 
  motor.P_angle.P = 20;
  //Motor Maximum Limit Voltage
  motor.voltage_limit = 12;                //According to the supply voltage, modify the value of voltage_limit here
  
  //Speed Low-pass Filter Time Constant
  motor.LPF_velocity.Tf = 0.01;

  //Maximum Velocity Limit Setting
  motor.velocity_limit = 40;

  Serial.begin(115200);
  motor.useMonitoring(Serial);

  
  //Initialize the Motor
  motor.init();
  //Initialize FOC
  motor.initFOC();
  command.add('T', doTarget, "target position");

  sensor.update(); // If the simplefoc library version is 2.20 and above, uncomment these two lines
  sensor1.update();
  outputStart = sensor1.getAngle(); //Output usually has a starting offset, so we need to zero it

  Serial.println(F("Test ready."));
  Serial.println(F("Set the target position using serial terminal:"));
  
}



void loop() {
  sensor.update();
  sensor1.update();
  
  Serial.print(" Motor: "); 
  Serial.print(sensor.getAngle()); 
  Serial.print(" , "); 
  Serial.print(sensor1.getAngle());
  Serial.println();
  motor.loopFOC();

  motor.move(target_pos);
  
  command.run();
}
