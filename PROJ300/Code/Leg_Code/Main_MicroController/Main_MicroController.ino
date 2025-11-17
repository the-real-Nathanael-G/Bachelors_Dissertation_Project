/*
Written by Nathanael Georges 2025
Year 3 Dissertation (University of Plymouth PROJ300)
Master Micro-Controller Code

TODO:
-Horizontal Actuators
-Use Acc to calc torque input
*/

//#include <SimpleFOC.h>
#include <Matrix.h>
#include <DHTable.h>
#include <PlotPath.h>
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

//MAC Adresses
uint8_t vMAC[] = {0xC8, 0xF0, 0x9E, 0xC0, 0x50, 0x44}; //Leg Vertical Actuator Board
uint8_t hMAC[] = {0x30, 0xC9, 0x22, 0xCE, 0x62, 0xB8}; //Leg Horizontal Actuators Board
//uint8_t vMAC[] = {0xD8, 0xBC, 0x38, 0x68, 0x81, 0xCC}; //Prototype Actuator Board (Replaces v-actuator when in use)

//Global Variables
int stepSize; //Stride length
float direction; //Direction of travel (rads)
int stepCount; //No. of Steps to be performed
int inputState; //States for step parameter inputs
const float L[3] = {78.30, 283, 250}; //Link Lengths
const float rest[3] = {0, 0.64, -2.05}; //Joint angles when at rest (rads)
Matrix restingFootPos(3, 1);
Message sentDatav;
Message sentDatah;
Message receivedDatav;
Message receivedDatah;

void setup() {
  //Initialise Serial Communication
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  //Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  //Attach message transfering functions
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  //Add sub boards
  esp_now_peer_info_t hInfo = {}; //Horizontal Actuators
  memcpy(hInfo.peer_addr, hMAC, 6);
  hInfo.channel = 0;
  hInfo.encrypt = false;
  if (esp_now_add_peer(&hInfo) != ESP_OK) {
    Serial.println("Failed to add Horizontal Actuators");
    return;
  }else{
    Serial.println("Horizontal Actuators Added Succesfully");
  }
  
  esp_now_peer_info_t vInfo = {}; //Vertical Actuator
  memcpy(vInfo.peer_addr, vMAC, 6);
  vInfo.channel = 0;
  vInfo.encrypt = false;
  if (esp_now_add_peer(&vInfo) != ESP_OK) {
    Serial.println("Failed to add Vertical Actuator");
    return;
  }else{
    Serial.println("Vertical Actuator Added Succesfully");
  }

  Serial.println("Setup Complete");
  Serial.println("Enter stepSize (int, 0-60):");
}

void loop() {
  if (Serial.available() > 0) {
    //Read the full line until the return key is pressed.
    String inputString = Serial.readStringUntil('\n');
    inputString.trim(); // Remove any leading/trailing whitespace

    if (inputString.length() > 0) {
      switch (inputState){
      case 0: //Read stepSize as integer
        stepSize = inputString.toInt();
        Serial.print("stepSize received: ");
        Serial.println(stepSize);
        inputState = 1;
        Serial.println("Enter direction in rads (-PI to PI):");
        break;
      case 1: //Read direction as float
        direction = inputString.toFloat();
        Serial.print("direction received: ");
        Serial.println(direction);
        inputState = 2;
        Serial.println("Enter stepCount (int only):");
        break;
      case 2: //Read stepCount as integer
        stepCount = inputString.toInt();
        Serial.print("stepCount received: ");
        Serial.println(stepCount);

        calculateMotion();
        
        //Reset the state
        inputState = 0;
        Serial.println("\nEnter stepSize (int, 0-60):");
        break;
      }
    }
  }
}


//Calculate Forward Kinematics, returns coordinates for given angles
Matrix calcFK(Matrix &tAngles){
  int n = tAngles.getCols(); //tAngles is always a 3xn Matrix
  Matrix pathCoords(3, 1);
  float vals[4] = {0, 0, 0, 1};
  Matrix coordIsolator(4, 1, vals);

  //Initialise the DH Table
  DHTable Leg(L, tAngles);

  //Loop through all sets of angles
  for(int i = 0; i < n; i++){
    // Calculate HT matrix.
    Matrix T0_4 = Leg.calcHT(i);

    //Isolate Foot Coordinates
    Matrix temp = T0_4*coordIsolator;
    
    //'Trim' unnecesary value from bottom of vector
    temp.deleteRow(3);
    
    //Compile Coords
    if(i == 0){
      pathCoords = temp;
    }else{
      pathCoords.joinHorizontal(temp);
    }
    
  }

  return pathCoords;
}

//Calculate Inverse Kinematics for a given trajectory
Matrix calcIK_Geometric(Matrix &pathData){
  int n = pathData.getCols();
  //Pre-allocate a 3xn matrix to hold the joint angles:
  Matrix tAngles(3, n);

  for (int i = 0; i < n; i++) {
    //Extract the desired foot coordinates
    float x = pathData(0, i);
    float y = pathData(1, i);
    float z = pathData(2, i);

    //Calculate theta1: rotation about the vertical axis
    float theta1 = atan2(y, x);

    //Check if the target is reachable
    /*if (theta1 > PI/4 || theta1 < -PI/4) {
      Serial.println("Target out of Physical Reach for Joint 1");
      
      if(i != 0){
        theta1 = tAngles(0, i-1);
      }else{
        theta1 = 0;
      }
    }*/

    //Calculate horizontal distance from the origin
    float r = sqrt(x*x + y*y);

    //Calculate vertical distance relative to the hip (which is at z = L[0])
    float z_rel = z - L[0];

    //Distance from the hip joint to the foot
    float D = sqrt(r*r + z_rel*z_rel);

    //Angle of the target in the leg's plane
    float phi = atan2(z_rel, r);

    //Calculate beta
    float cos_beta = (L[1]*L[1] + D*D - L[2]*L[2]) / (2*L[1]*D);
    //Clamp cos_beta to the range [-1, 1] to prevent domain errors in acos
    (cos_beta > 1)? cos_beta = 1 : cos_beta;
    (cos_beta < -1)? cos_beta = -1: cos_beta;
    float beta = acos(cos_beta);

    //Calculate theta2
    float theta2 = phi + beta;

    //Check if the target is reachable
    /*if (theta2 > 40*(PI/180) || theta2 < -20*(PI/180)) {
      Serial.println("Target out of Physical Reach for Joint 2");
      
      if(i != 0){
        //Keep previous angle
        theta2 = tAngles(1, i-1);
      }else{
        theta2 = 0;
      }
    }*/

    //Calculate gamma for the knee
    float cos_gamma = (L[1]*L[1] + L[2]*L[2] - D*D) / (2*L[1]*L[2]);
    if (cos_gamma > 1) cos_gamma = 1;
    if (cos_gamma < -1) cos_gamma = -1;
    float gamma = acos(cos_gamma);

    //Calculate theta3
    float theta3 = PI + gamma;

    //Check if the target is reachable
    /*if (theta3 > 40*(PI/180) || theta3 < -20*(PI/180)) {
      Serial.println("Target out of Physical Reach for Joint 3");
      
      if(i != 0){
        //Keep previous angle
        theta3 = tAngles(2, i-1);
      }else{
        theta3 = 0;
      }
    }*/

    //Store the calculated joint angles into the appropriate column
    tAngles(0, i) = theta1;
    tAngles(1, i) = theta2;
    tAngles(2, i) = theta3;
  }

  return tAngles;
}

//Send angles to relevant driver boards
void executeMotion(){
  //Send the message to the Actuator Boards
  esp_now_send(vMAC, (uint8_t *)&sentDatav, sizeof(sentDatav));
  esp_now_send(hMAC, (uint8_t *)&sentDatah, sizeof(sentDatah));
  // Serial.print("J1: ");
  // Serial.println(sentDatav.ang1);
  // Serial.print("J2: ");
  // Serial.println(sentDatah.ang1);
  // Serial.print("J3: ");
  // Serial.println(sentDatah.ang2);
  // Serial.println("");
}

//Use step parameters and calculate IK
void calculateMotion(){
  //Find the resting foot position
  Matrix startingAngles(3, 1, rest);
  restingFootPos = calcFK(startingAngles);
  // float restCoords[3] = {266, 0, 0};
  // Matrix pos(3, 1, restCoords);
  // pos.print();
  // Serial.println("");

  //Calculate trajectory of one step
  PlotPath footStep(restingFootPos, stepSize, direction);
  Matrix startCoords = footStep.getStartData();
  Matrix pathCoords = footStep.getStepData();
  // path.print();
  // Serial.println("");

  //Calculate IK of trajectory
  Matrix startAngles = calcIK_Geometric(startCoords);
  Matrix trajAngles = calcIK_Geometric(pathCoords);

  //Travel from resting position to the start of the step trajectory
  // Serial.println("Starting");
  // for(int i = 0; i < startAngles.getCols(); i++){
  //   sentDatav.ang1 = startAngles(0, i);
  //   sentDatav.ang2 = 0.0; //Doesn't actually exist
  //   sentDatah.ang1 = startAngles(1, i);
  //   sentDatah.ang2 = startAngles(2, i) + startAngles(1, i);

  //   executeMotion();
  //   delay(100);
  // }

  for(int i = 0; i < stepCount; i++){ //Loop for all required steps
    Serial.print("Step: ");
    Serial.println(i+1);
    for(int j = 0; j < trajAngles.getCols(); j++){ //Loop through all points on step trajectory
        sentDatav.ang1 = trajAngles(0, j);
        sentDatav.ang2 = 0.0;
        sentDatah.ang1 = trajAngles(1, j);
        sentDatah.ang2 = trajAngles(2, j) + trajAngles(1, j);

        executeMotion();
        delay(100);
    }
  }

  // Serial.println("Returning to Start");
  // for(int i = startAngles.getCols(); i > 0; i--){
  //   sentDatav.ang1 = startAngles(0, i);
  //   sentDatav.ang2 = 0.0;
  //   sentDatah.ang1 = startAngles(1, i);
  //   sentDatah.ang2 = startAngles(2, i) + startAngles(1, i);

  //   executeMotion();
  //   delay(100);
  // }
}

//Callback when data is sent
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  //Serial.print("Send Status: ");
  //Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

//Callback when data is received
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  //Convert the sender's MAC address to a string for logging
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X", info->src_addr[0], info->src_addr[1], info->src_addr[2], info->src_addr[3], info->src_addr[4], info->src_addr[5]);
  
  Serial.print("Received data from ");
  Serial.print(macStr);
  Serial.print(" - Data: ");
  
  //Check MAC address to see which board sent the data
  if (memcmp(info->src_addr, hMAC, 6) == 0) {
    memcpy(&receivedDatah, data, sizeof(receivedDatah));
    Serial.print(receivedDatah.ang1);
    Serial.print(" , ");
    Serial.println(receivedDatah.ang2);
  }else if (memcmp(info->src_addr, vMAC, 6) == 0) {
    memcpy(&receivedDatav, data, sizeof(receivedDatav));
    Serial.print(receivedDatav.ang1);
    Serial.print(" , ");
    Serial.println(receivedDatav.ang2);
  }else{
    //Unknown sender
    Serial.println("Message received from unknown source");
  }
}

  // //FK Test
  // Matrix startingAngles(3, 1, rest);
  // restingFootPos = calcFK(startingAngles);
  // restingFootPos.print();
  // Serial.println("");

  // //IK Test
  // float restCoords[3] = {266, 0, 0};
  // Matrix pos(3, 1, restCoords);
  // Matrix restingFootAngles = calcIK_Geometric(pos);
  // restingFootAngles.print();
  // Serial.println("");

  // Matrix restingFootPos2 = calcFK(restingFootAngles);
  // restingFootPos2.print();
  // Serial.println("");


  // //Step Path Test
  // int stepSize = 60; //Stride length
  // int theta = 0; //Direction of travel
  // //Calculate steps
  // PlotPath footStep(restingFootPos, stepSize, theta);
  // Matrix path = footStep.getStepData();
  // path.print();
  // Serial.println("");


  //ESPNow connection test
  // delay(5000);
  // sentDatav.ang1 = 2*PI;
  // sentDatav.ang2 = 3*PI;
  // //Send the message to the Actuator Boards
  // esp_now_send(vMAC, (uint8_t *)&sentDatav, sizeof(sentDatav));
  // esp_now_send(hMAC, (uint8_t *)&sentDatah, sizeof(sentDatah));
