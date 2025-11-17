/*
  Rui Santos & Sara Santos - Random Nerd Tutorials
  Complete project details at https://RandomNerdTutorials.com/esp-now-two-way-communication-esp32/
  Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files.
  The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
*/
#include <esp_now.h>
#include <WiFi.h>


//Reciever MAC Address
uint8_t broadcastAddress[] = {0x14, 0x2b, 0x2f, 0xc2, 0x1f, 0xec}; //Main Leg
//uint8_t broadcastAddress[] = {0xc8, 0xf0, 0x9e, 0xc0, 0x50, 0x44}; //Vertical Actuator


//Define variables to store data to be sent
float ourAngle1;
float ourAngle2;


//Define variables to store incoming readings
float incomingAngle1;
float incomingAngle2;


//Variable to store if sending data was successful
String success;

//Structure to send data
//Must match the receiver structure
typedef struct struct_message {
    float ang1;
    float ang2;
};

//Create a struct_message called OurData to hold sensor readings
struct_message OurData;

//Create a struct_message to hold incoming sensor readings
struct_message incomingData;

esp_now_peer_info_t peerInfo;

//Callback when data is sent
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("\r\nLast Packet Send Status:\t");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
  if (status ==0){
    success = "Delivery Success";
  }
  else{
    success = "Delivery Fail";
  }
}

//Callback when data is received
void OnDataRecv(const uint8_t * mac, const uint8_t *a, int len) {
  memcpy(&incomingData, a, sizeof(incomingData));
  Serial.print("Bytes received: ");
  Serial.println(len);
  incomingAngle1 = incomingData.ang1;
  incomingAngle2 = incomingData.ang2;
}

void setup() {
  //Init Serial Monitor
  Serial.begin(115200);


  //Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);

  //Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  //Once ESPNow is successfully Init, we will register for Send CB to
  //get the status of Trasnmitted packet
  esp_now_register_send_cb(OnDataSent);

  //Register peer
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  //Add peer        
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  }
  //Register for a callback function that will be called when data is received
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));


  ourAngle1 = 2*PI;
  ourAngle2 = PI/4;
}

void loop() {
  delay(5000);
  //Set values to send
  OurData.ang1 = ourAngle1;
  OurData.ang2 = ourAngle2;

  //Send message via ESP-NOW
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &OurData, sizeof(OurData));

  if (result == ESP_OK) {
    Serial.println("Sent with success");
  }
  else {
    Serial.println("Error sending the data");
  }
  updateDisplay();
  delay(10000);
}

void updateDisplay(){

  //Display Readings in Serial Monitor
  Serial.println("INCOMING READINGS");
  Serial.print("angle 1: ");
  Serial.print(incomingData.ang1);
  Serial.println(" rads");
  Serial.print("angle 2: ");
  Serial.print(incomingData.ang2);
  Serial.println(" rads");
  Serial.println();
}