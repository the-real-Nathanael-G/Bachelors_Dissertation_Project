/**
 * ESP32 position motion control example with magnetic sensor
 */
#include <SimpleFOC.h>


//Create Magnetic Encoder sensor object
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Czero = TwoWire(0);

//Motor instance
BLDCMotor motor = BLDCMotor(11);
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22);


//Variable to contain target angle
float target_angle = 0;
//Instantiate the commander. This will allow us to change the target angle using serial commands
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.scalar(&target_angle, cmd); }

void setup() {

  Serial.begin(115200);
  //Enable more verbose output for debugging. Comment out if not needed
  //SimpleFOCDebug::enable(&Serial);

  //Initialise magnetic sensor hardware
  I2Czero.begin(19, 18, 400000UL);   //SDA0,SCL0
  sensor.init(&I2Czero);
  //Link the motor to the sensor
  motor.linkSensor(&sensor);

  //Driver config
  driver.voltage_power_supply = 12;
  driver.init();
  //Link the motor and the driver
  motor.linkDriver(&driver);

  //Choose FOC modulation
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;

  //Set motion control loop to be used
  motor.controller = MotionControlType::angle;

  //Contoller configuration
  //(default parameters in defaults.h)

  //Velocity PI controller parameters
  motor.PID_velocity.P = 0.3f;
  motor.PID_velocity.I = 20;
  //Maximal voltage to be set to the motor
  motor.voltage_limit = 12;

  //Velocity low pass filtering time constant. The lower the less filtered
  motor.LPF_velocity.Tf = 0.01f;

  //Angle P controller
  motor.P_angle.P = 20;
  //Maximal velocity of the position control
  motor.velocity_limit = 70;

  //Comment out if not needed
  motor.useMonitoring(Serial);


  // initialize motor
  motor.init();
  // align sensor and start FOC
  motor.initFOC();

  // add target command T
  command.add('T', doTarget, "target angle");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set the target angle using serial terminal:"));
  _delay(1000);
}

void loop() {

  // main FOC algorithm function
  // the faster you run this function the better
  // Arduino UNO loop  ~1kHz
  // Bluepill loop ~10kHz
  motor.loopFOC();

  // Motion control function
  // velocity, position or voltage (defined in motor.controller)
  // this function can be run at much lower frequency than loopFOC() function
  // You can also use motor.move() and set the motor.target in the code
  motor.move(target_angle*10);
  
  //motor.move()

  // function intended to be used with serial plotter to monitor motor variables
  // significantly slowing the execution down!!!!
  // motor.monitor();

  // user communication
  command.run();
}