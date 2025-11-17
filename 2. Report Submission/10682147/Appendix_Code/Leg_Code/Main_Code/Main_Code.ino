#include <esp_now.h>
#include <WiFi.h>

typedef struct Message {
  float ang1;
  float ang2;
} Message;

//Vertical driver (board 1)
uint8_t vMAC[] = {0xC8, 0xF0, 0x9E, 0xC0, 0x50, 0x44};
//Horizontal driver (board 2)
uint8_t hMAC[] = {0x30, 0xC9, 0x22, 0xCE, 0x62, 0xB8};

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}                                                                           

void setup() {
  Serial.begin(115200);
  while(!Serial) { delay(10); }

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    while(true) { delay(1000); }
  }
  esp_now_register_send_cb(OnDataSent);

  //Add vertical driver as peer (vMAC)
    esp_now_peer_info_t peerInfoV = {};
    memcpy(peerInfoV.peer_addr, vMAC, 6);
    peerInfoV.channel = 0;
    peerInfoV.encrypt = false;
    if (esp_now_add_peer(&peerInfoV) != ESP_OK) {
      Serial.println("Failed to add vMAC peer");
      while(true) { delay(1000); }
    }

  //Add horizontal driver as peer (hMAC)
    esp_now_peer_info_t peerInfoH = {};
    memcpy(peerInfoH.peer_addr, hMAC, 6);
    peerInfoH.channel = 0;
    peerInfoH.encrypt = false;
    if (esp_now_add_peer(&peerInfoH) != ESP_OK) {
      Serial.println("Failed to add hMAC peer");
      while(true) { delay(1000); }
    }

  Serial.println("Master board ready. Will prompt for three angles...");
}

void loop() {
  sendThreeAngles();
  delay(500);
}

void sendThreeAngles() {
  Message msg1, msg2;

  //Joint 1 (Vertical Actuator 1)
  Serial.println("\nEnter angle 1 (radians), then press RETURN:");
  while (!Serial.available()) { delay(10); }
  msg1.ang1 = Serial.parseFloat();
  Serial.readStringUntil('\n');
  Serial.print("angle1 = "); Serial.println(msg1.ang1, 6);
  msg1.ang2 = 0; //Unused for vMAC

  //Joint 2 (Horizontal Actuator 1)
  Serial.println("Enter angle 2 (radians), then press RETURN:");
  while (!Serial.available()) { delay(10); }
  msg2.ang1 = Serial.parseFloat();
  Serial.readStringUntil('\n');
  Serial.print("angle2 = "); Serial.println(msg2.ang1, 6);

  //Joint 3 (Horizontal Actuator 2)
  Serial.println("Enter angle 3 (radians), then press RETURN:");
  while (!Serial.available()) { delay(10); }
  msg2.ang2 = Serial.parseFloat();
  Serial.readStringUntil('\n');
  Serial.print("angle3 = "); Serial.println(msg2.ang2, 6);

  //Send to vMAC
  Serial.println("Sending angle1 to vertical driver...");
  esp_err_t result1 = esp_now_send(vMAC, (uint8_t*)&msg1, sizeof(msg1));
  if (result1 != ESP_OK) {
    Serial.print("Send to vertical failed, err=");
    Serial.println(result1);
  }

  //Send to hMAC
  Serial.println("Sending angle2 & angle3 to horizontal driver...");
  esp_err_t result2 = esp_now_send(hMAC, (uint8_t*)&msg2, sizeof(msg2));
  if (result2 != ESP_OK) {
    Serial.print("Send to horizontal failed, err=");
    Serial.println(result2);
  }
}
