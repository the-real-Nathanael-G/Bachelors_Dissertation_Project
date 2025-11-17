/*
Written by Nathanael Georges 2025
Year 3 Dissertation (University of Plymouth PROJ300)
Micro-Controller Code for Horizontal Actuators
*/

#include <SimpleFOC.h>
#include <esp_now.h>
#include <WiFi.h>

#define GEAR_RATIO 10.0

//Message Template
 //x2 angles (as we have maximum x2 motors per board)
 //Flag for collision detections
typedef struct Message {
  float ang1;
  float ang2;
  //bool collision;
};

uint8_t MAC[] = {0x14, 0x2B, 0x2F, 0xC2, 0x1F, 0xEC}; //Leg Master Board
//uint8_t MAC[] = {0x3C, 0x8A, 0x1F, 0x5D, 0x96, 0x88}; //Prototype Master Board

Message receivedData;
Message sentData;

//Sensor Parameters
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Czero = TwoWire(0);
TwoWire I2Cone = TwoWire(1);

//Motor Parameters
BLDCMotor motor = BLDCMotor(11); //Pole Pairs
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22); //Pinout
BLDCMotor motor1 = BLDCMotor(11);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(26,27,14,12);

float targetAngle1 = 0;//GEAR_RATIO*0.64; //Start with Motors at resting position
float targetAngle2 = 0;//GEAR_RATIO*-2.05+0.64;

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  //motor.useMonitoring(Serial);

  //ESP-NOW SETUP
  //Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  //Attach message transfering functions
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  //Add main board
  esp_now_peer_info_t mInfo = {};
  memcpy(mInfo.peer_addr, MAC, 6);
  mInfo.channel = 0;
  mInfo.encrypt = false;
  if (esp_now_add_peer(&mInfo) != ESP_OK) {
    Serial.println("Failed to add Main Board");
    return;
  }else{
    Serial.println("Main Added Succesfully");
  }

  //MOTOR SETUP
  //Connect the Motor Object with the Sensor Object
  I2Czero.begin(19,18, 400000); //SDA0, SCL0
  I2Cone.begin(23,5, 400000); //SDA1, SCL1
  sensor.init(&I2Czero);
  sensor1.init(&I2Cone);
  motor.linkSensor(&sensor);
  motor1.linkSensor(&sensor1);

  //Connect the Motor and Driver Objects
  driver.voltage_power_supply = 24; //Supply Voltage Setting [V]
  driver1.voltage_power_supply = 24;
  driver.init();
  driver1.init();
  motor.linkDriver(&driver);
  motor1.linkDriver(&driver1);
  
  //FOC Model Selection
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor1.foc_modulation = FOCModulationType::SpaceVectorPWM;
  //Motion Control Mode Settings
  motor.controller = MotionControlType::angle;
  motor1.controller = MotionControlType::angle;

  //Speed PI Parameters
  motor.PID_velocity.P = 0.3;
  motor.PID_velocity.I = 1;
  motor1.PID_velocity.P = 0.3;
  motor1.PID_velocity.I = 1;
  //Angle PID Parameters
  motor.P_angle.P = 20;
  motor1.P_angle.P = 20;
  
  //Motor Maximum Limit Current
  motor.voltage_limit = 12;
  motor1.voltage_limit = 12;
  //motor.current_limit = 1.5;
  //motor1.current_limit = 1.5;

  //Speed Low-pass Filter Time Constant
  motor.LPF_velocity.Tf = 0.01;
  motor1.LPF_velocity.Tf = 0.01;

  //Maximum Velocity Limit Setting
  motor.velocity_limit = 30;
  motor1.velocity_limit = 30;

  
  //Initialize the Motor
  motor.init();
  motor1.init();
  //Initialize FOC
  motor.initFOC();
  motor1.initFOC();

  //Serial for debugging aid
  motor.useMonitoring(Serial);
  motor1.useMonitoring(Serial);
  Serial.println(F("Motors ready."));
  
  // motor.move(10*0.64); //Home the Actuators
  // motor1.move(10*-2.05);
  motor.move(0);
  motor1.move(0);
}



void loop() {
  // Serial.print(sensor.getAngle());
  // Serial.print(" - ");
  // Serial.println(sensor1.getAngle());
  motor.loopFOC();
  motor1.loopFOC();

  motor.move(-targetAngle1); //Act. face eachother. This one needs to go opposite direction
  motor1.move(targetAngle2);
}


//Callback when data is sent
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

//Callback when data is received
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  memcpy(&receivedData, data, sizeof(receivedData));
  
  //Display data received on Serial
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           info->src_addr[0], info->src_addr[1], info->src_addr[2],
           info->src_addr[3], info->src_addr[4], info->src_addr[5]);
  Serial.print("Received data from ");
  Serial.print(macStr);
  Serial.print(" - Data: ");
  Serial.print(receivedData.ang1);
  Serial.print(" , ");
  Serial.println(receivedData.ang2);

  //Set the target angle (Gearbox has 10:1 ratio, so we multiply angle by 10 to get the correct actuator output)
  //targetAngle2 = receivedData.ang2 * 10; //Joint 2
  //targetAngle1 = (receivedData.ang1 * 10) + targetAngle2; //Joint 3: moves its own angle + compensation for J2 motion, due to physical design
  targetAngle1 = receivedData.ang1 * GEAR_RATIO;
  targetAngle2 = receivedData.ang2 * GEAR_RATIO;
  
}
