#include <esp_now.h>
#include <WiFi.h>

// Define the same message structure.
typedef struct struct_message {
  float value1;
  float value2;
} struct_message;

struct_message myData;  // Data to send

// Device B starts waiting (not its turn yet).
bool isMyTurn = false;

// Replace with Device A's MAC address.
uint8_t peerMAC[] = {0x3C, 0x8A, 0x1F, 0x5D, 0x96, 0x88}; //Prototype Master Board

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
  Serial.println(ESP_NOW_SEND_SUCCESS);
}

// Updated callback with new signature.
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  struct_message receivedData;
  memcpy(&receivedData, data, sizeof(receivedData));
  
  // Print sender MAC address from the info structure.
  char macStr[18];
  snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           info->src_addr[0], info->src_addr[1], info->src_addr[2],
           info->src_addr[3], info->src_addr[4], info->src_addr[5]);
  Serial.print("Received data from ");
  Serial.print(macStr);
  Serial.print(" - Data: ");
  Serial.print(receivedData.value1);
  Serial.print(" , ");
  Serial.println(receivedData.value2);
  
  // Once data is received, it's now our turn.
  isMyTurn = true;
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  // Set up peer information.
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, peerMAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }else{
    Serial.println("Peer Added");
  }
  
  randomSeed(analogRead(0));
}

void loop() {
  Serial.println("My Turn?");
  // If it's our turn, send a message with random numbers.
  if (isMyTurn) {
    myData.value1 = random(0, 100);
    myData.value2 = random(0, 100);
    
    Serial.print("Sending data: ");
    Serial.print(myData.value1);
    Serial.print(" , ");
    Serial.println(myData.value2);
    
    esp_now_send(peerMAC, (uint8_t *)&myData, sizeof(myData));
    
    // After sending, wait for the next incoming message.
    isMyTurn = false;
  }
  delay(1000);
}
