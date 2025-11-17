//Code written for Plymouth Uni PROJ300 Module by Nathanael Georges

#include <esp_now.h>
#include <WiFi.h>

typedef struct {
  uint32_t sequence;
  uint32_t sentTime; //Timestamp in microseconds
} LatencyMessage;

uint8_t deviceAMAC[] = {0x14, 0x2B, 0x2F, 0xC2, 0x1F, 0xEC}; //Leg Master Board

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

//Echo callback - return received data back to Device A
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  LatencyMessage msg;
  memcpy(&msg, data, sizeof(msg));
  Serial.print("Received sequence: ");
  Serial.println(msg.sequence);
  
  //Echo the message back to Device A using its MAC address
  esp_now_send(deviceAMAC, data, len);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  
  //Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  //Register callback functions
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  //Add Device A as a peer
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, deviceAMAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer Device A");
    return;
  }
  
  Serial.println("Device B (Echo) is ready.");
}

void loop() {
  //Do nothing - echoing is handled in callbacks
  delay(100);
}
