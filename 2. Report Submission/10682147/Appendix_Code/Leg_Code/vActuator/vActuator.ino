/*
Written by Nathanael Georges 2025
Year 3 Dissertation (University of Plymouth PROJ300)
Micro-Controller Code for Vertical Actuator
*/

#include <SimpleFOC.h>
#include <esp_now.h>
#include <WiFi.h>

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
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); //M0
TwoWire I2Czero = TwoWire(0);

//Motor Parameters
BLDCMotor motor = BLDCMotor(11); //Pole Pairs
BLDCDriver3PWM driver = BLDCDriver3PWM(32,33,25,22); //Pinout

float targetAngle = 0.0; //Start with Motor at zero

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
  I2Czero.begin(19,18, 400000);   //SDA0,SCL0
  sensor.init(&I2Czero);
  motor.linkSensor(&sensor);

  //Connect the Motor and Driver Objects
  driver.voltage_power_supply = 12; //Supply Voltage Setting [V]
  driver.init();
  motor.linkDriver(&driver);
  
  //FOC Model Selection
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  //Motion Control Mode Settings
  motor.controller = MotionControlType::angle;

  //Speed PI Parameters
  motor.PID_velocity.P = 0.3;
  motor.PID_velocity.I = 1;
  //Angle PID Parameters
  motor.P_angle.P = 20;
  
  //Motor Maximum Limit Current
  motor.voltage_limit = 12;
  //motor.current_limit = 1.5;
  
  //Speed Low-pass Filter Time Constant
  motor.LPF_velocity.Tf = 0.01;

  //Maximum Velocity Limit Setting
  motor.velocity_limit = 70;

  
  //Initialize the Motor
  motor.init();
  //Initialize FOC
  motor.initFOC();
  Serial.println(F("Motor ready."));
  
  //motor.move(0.0); //Zero the Actuator
}



void loop() {
  //Serial.println(sensor.getAngle()); 
  motor.loopFOC();

  motor.move(targetAngle);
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
  // char macStr[18];
  // snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
  //          info->src_addr[0], info->src_addr[1], info->src_addr[2],
  //          info->src_addr[3], info->src_addr[4], info->src_addr[5]);
  // Serial.print("Received data from ");
  // Serial.print(macStr);
  // Serial.print(" - Data: ");
  // Serial.println(receivedData.ang1);

  //Set the target angle (Gearbox has 10:1 ratio, so we multiply angle by 10 to get the correct actuator output)
  targetAngle = receivedData.ang1 * 10;
}
