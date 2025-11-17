/*
Code written for Plymouth Uni PROJ300 Module by Nathanael Georges

Code for calculating and displaying Position, Velocity, and Acceleration of our Actuator.
We enter our desired Output Angle via Serial (using "T<angle>").
During motion, the code prints the current output position, velocity, and acceleration at 10 ms intervals.
When the motion finishes, it prints the final position error.
*/


#include <SimpleFOC.h>

#define MAX_SAMPLES 2000
#define GEAR_RATIO -10.0  //Gearbox ratio (10:1), Output is reversed

//Global measurement variables
float outputStart;               //Position at start of motion
float pos;                       //(rad)
float disp;                      //(rad)
float vel;                       //(rad/s)
float acc;                       //(rad/s^2)

//Data arrays
unsigned long timeSamples[MAX_SAMPLES];
float dispSamples[MAX_SAMPLES];
float velSamples[MAX_SAMPLES];
float accSamples[MAX_SAMPLES];
int sampleCount = 0;

//Sampling helpers
unsigned long lastSampleTime = 0;
float lastPosSample = 0;
float lastVelSample = 0;
unsigned long motionStartTime = 0;
unsigned long motionEndTime = 0;
float outputOffset;

//Encoder instances
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); //Motor shaft
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C); //Output
TwoWire I2Czero = TwoWire(0);
TwoWire I2Cone = TwoWire(1);

//Motor and driver objects
BLDCMotor motor = BLDCMotor(11);            //Our motor has 11 pole-pairs
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22);

//Command settings
float target_pos = 0.0;
Commander command = Commander(Serial);

//Motion tracking state machine
enum MotionState {WAITING, MOVING, REPORTING};
MotionState state = WAITING;


//Called when a new target position is entered via Serial ("T<angle>")
void doTarget(char* cmd) {
  command.scalar(&target_pos, cmd);
  outputStart = sensor1.getAngle() - outputOffset;
  motionStartTime = millis();

  //Reset variables
  lastSampleTime = motionStartTime;
  lastPosSample = 0;
  lastVelSample = 0;

  //Begin sampling
  state = MOVING;
  Serial.print("New target: ");
  Serial.println(target_pos);
}

void setup() {
  Serial.begin(115200);

  //I2C busses
  I2Czero.begin(19, 18, 400000);
  I2Cone.begin(23, 5, 400000);

  //Init sensors
  sensor.init(&I2Czero);
  sensor1.init(&I2Cone);

  //Link motor sensor
  motor.linkSensor(&sensor);

  //Driver init
  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);

  //FOC & angle control
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::angle;

  //PID & other parameters
  motor.PID_velocity.P = 0.3;
  motor.PID_velocity.I = 20;
  motor.P_angle.P = 20;
  motor.voltage_limit = 12;
  motor.LPF_velocity.Tf = 0.01;
  motor.velocity_limit = 70;

  //motor.useMonitoring(Serial);
  motor.init();
  motor.initFOC();

  //Add "T" command
  command.add('T', doTarget, "target position");
  command.run();

  //Zero motor
  motor.move(0.0);
  outputOffset = sensor1.getAngle();
  Serial.println(outputOffset);

  Serial.println(F("Ready to start Testing. Enter T<angle> to start motion."));
}

void loop() {
  
  //Update sensors
  sensor.update();
  sensor1.update();

  //Serial.println(sensor.getAngle());
  //Serial.println(sensor1.getAngle());

  motor.loopFOC();
  //Execute motor commands (even when waiting, it holds last command)
  motor.move(target_pos * GEAR_RATIO);

  //Handle commands
  command.run();

  unsigned long now = millis(); //Take current time
  switch(state) {
    case WAITING:
    {
      //Do nothing until a new target is set
      break;
    }

    case MOVING:
    {
      //Sample every 10 ms
      if(now - lastSampleTime >= 10) {
        pos = sensor1.getAngle() - outputStart; //We only calculate data over this motion
        float dt = (now-lastSampleTime) / 1000.0; //Convert to seconds
        disp = (pos-lastPosSample);
        vel = (disp) / dt;
        acc = (vel-lastVelSample) / dt;

        //Print sample data
        Serial.print("t=");
        Serial.print(now - motionStartTime);
        Serial.print("ms  pos = ");
        Serial.print(pos, 4);
        Serial.print("  disp = ");
        Serial.print(disp, 4);
        Serial.print("  vel = ");
        Serial.print(vel, 4);
        Serial.print("  acc = ");
        Serial.println(acc, 4);

        //Store sample data into arrays
        // timeSamples[sampleCount] = now - motionStartTime;
        // dispSamples[sampleCount] = disp;
        // velSamples[sampleCount] = vel;
        // accSamples[sampleCount] = acc;
        // sampleCount++;

        //Update samples
        lastSampleTime = now;
        lastPosSample = pos;
        lastVelSample = vel;
      }
      
      float motorTarget = target_pos * GEAR_RATIO;
      if(fabs(sensor.getAngle() - motorTarget) < 0.05) {
        motionEndTime = now;
        state = REPORTING;
      }
      break;
    }
    case REPORTING:
    {
      float finalPos = sensor1.getAngle() - outputOffset; //Display absolute position
      float error = target_pos - finalPos;
      Serial.println(F("=== Motion Complete ==="));
      Serial.print("Final Position: ");
      Serial.println(finalPos, 4);
      Serial.print("Position Error: ");
      Serial.println(error, 4);
      Serial.print("Total Time: ");
      Serial.print(motionEndTime - motionStartTime);
      Serial.println(" ms");
      Serial.println(F("======================="));

      //Dump Sampling Data
      // Serial.println(F("=== Time Samples (ms) ==="));
      // for (int i = 0; i < sampleCount; i++) {
      //   Serial.println(timeSamples[i]);
      //   if (i%20 == 0){
      //     Serial.println();
      //   }
      // }
      // Serial.println(F("=== Displacement Samples (rad) ==="));
      // for (int i = 0; i < sampleCount; i++) {
      //   Serial.println(dispSamples[i], 6);
      //   if (i%20 == 0){
      //     Serial.println();
      //   }
      // }
      // Serial.println(F("=== Velocity Samples (rad/s) ==="));
      // for (int i = 0; i < sampleCount; i++) {
      //   Serial.println(velSamples[i], 6);
      //   if (i%20 == 0){
      //     Serial.println();
      //   }
      // }
      // Serial.println(F("=== Acceleration Samples (rad/s^2) ==="));
      // for (int i = 0; i < sampleCount; i++) {
      //   Serial.println(accSamples[i], 6);
      //   if (i%20 == 0){
      //     Serial.println();
      //   }
      // }
      // Serial.println(F("=== End of Data ==="));
      

      state = WAITING;
      break;
    }
  }
}
