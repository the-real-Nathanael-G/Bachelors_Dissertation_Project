//Code written for Plymouth Uni PROJ300 Module by Nathanael Georges

#include <esp_now.h>
#include <WiFi.h>

typedef struct {
  uint32_t sequence;
  uint32_t sentTime; //Timestamp in µs
} LatencyMessage;

LatencyMessage latencyMsg;
uint32_t currentSequence;

//Replace with Device B MAC address (the echo board)
uint8_t peerMAC[] = {0x30, 0xC9, 0x22, 0xCE, 0x62, 0xB8};

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  //Serial.print("Send Status: ");
  //Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  //Copy incoming data
  LatencyMessage reply;
  memcpy(&reply, data, sizeof(reply));
  //Verify sequence number matches our sent message
  if (reply.sequence == currentSequence) {
    uint32_t now = micros();
    uint32_t latency = now - reply.sentTime;
    //Serial.print("Round-Trip Latency (µs): ");
    Serial.println(latency);
  } else {
    Serial.println("Received mismatched sequence number!");
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  
  //Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  //Register callbacks
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
  
  //Add the echo board as a peer
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, peerMAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }

  currentSequence = 0;
  
  Serial.println("Device A (Latency Tester) is ready.");
}

void loop() {
  //Send a latency test every second
  delay(1000);
  
  currentSequence++;
  latencyMsg.sequence = currentSequence;
  latencyMsg.sentTime = micros();
  
  //Serial.print("Sending test sequence: ");
  //Serial.println(latencyMsg.sequence);
  
  //Send the latency message to echo board
  esp_now_send(peerMAC, (uint8_t *)&latencyMsg, sizeof(latencyMsg));

  if(currentSequence%10 == 0){
    Serial.print("Sending test sequence: ");
    Serial.println(latencyMsg.sequence);
  }
}
