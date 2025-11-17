#include <esp_now.h>
#include <WiFi.h>

// Define a message structure with two float values.
typedef struct struct_message {
  float value1;
  float value2;
} struct_message;

struct_message myData;  // Data to send

// Device A starts with the turn.
bool isMyTurn = true;

// Replace with Device B's MAC address.
uint8_t peerMAC[] = {0x30, 0xC9, 0x22, 0xCE, 0x62, 0xB8}; //Prototype Actuator

// Callback when data is sent.
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
  Serial.println(ESP_NOW_SEND_SUCCESS);
}

// Updated callback when data is received using the new signature.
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
  
  // Once data is received, it becomes our turn to send.
  isMyTurn = true;
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  Serial.println("Here");

  // Initialize ESP-NOW.
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  // Add peer information.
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
  
  // Seed the random generator.
  randomSeed(analogRead(0));
}

void loop() {
  // If it's our turn, send a message with two random numbers.
  if (isMyTurn) {
    myData.value1 = random(0, 100);  // Generate a random number between 0 and 99
    myData.value2 = random(0, 100);
    
    Serial.print("Sending data: ");
    Serial.print(myData.value1);
    Serial.print(" , ");
    Serial.println(myData.value2);
    
    esp_now_send(peerMAC, (uint8_t *)&myData, sizeof(myData));
    
    // After sending, wait for a reply.
    isMyTurn = false;
  }
  delay(1000);  // Short delay to avoid flooding the network
}
