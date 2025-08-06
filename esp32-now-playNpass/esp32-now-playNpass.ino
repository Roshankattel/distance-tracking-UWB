#include <esp_now.h>
#include <WiFi.h>

// Message types
enum MessageType {
  TOKEN = 1,
  ACK = 2
};

// Structure for messages
typedef struct struct_message {
  uint8_t senderID;
  MessageType type;
} struct_message;

struct_message incomingMessage;

// Token order (replace these with your 5 MACs)
uint8_t peerMacs[5][6] = {
  { 0xD8, 0x3B, 0xDA, 0x49, 0xEE, 0x20 },  // Device 1
  { 0xE4, 0xB0, 0x63, 0xBA, 0xB3, 0x38 },  // Device 2
  { 0x34, 0xCD, 0xB0, 0x0C, 0x87, 0x98 },  // Device 3
  { 0x34, 0xCD, 0xB0, 0x0D, 0x26, 0xA4 },  // Device 4
  { 0xE4, 0xB0, 0x63, 0xBB, 0x1B, 0xB8 }   // Device 5
};

uint8_t myID = 1;  // Set this to 1-5 per device
bool haveToken = false;
bool ackReceived = false;
unsigned long tokenTimeout = 2000;
unsigned long taskTimeout = 15000;  // Max time to hold token and complete task


void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  memcpy(&incomingMessage, data, sizeof(incomingMessage));
  
  char macStr[18];
  snprintf(macStr, sizeof(macStr),
           "%02X:%02X:%02X:%02X:%02X:%02X",
           recv_info->src_addr[0], recv_info->src_addr[1], recv_info->src_addr[2],
           recv_info->src_addr[3], recv_info->src_addr[4], recv_info->src_addr[5]);
  
  Serial.print("Received from ");
  Serial.print(macStr);
  Serial.print(" -> ");

  if (incomingMessage.type == TOKEN) {
    Serial.println("TOKEN");
    haveToken = true;

    // Send ACK back
    struct_message ackMsg;
    ackMsg.senderID = myID;
    ackMsg.type = ACK;
    esp_now_send(recv_info->src_addr, (uint8_t *)&ackMsg, sizeof(ackMsg));
  } 
  else if (incomingMessage.type == ACK) {
    Serial.println("ACK");
    ackReceived = true;
  }
}


void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  // Add all 5 peers
  esp_now_peer_info_t peerInfo = {};
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  for (int i = 0; i < 5; i++) {
    memcpy(peerInfo.peer_addr, peerMacs[i], 6);
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("Failed to add peer");
    }
  }

  // Print own MAC
  uint8_t mac[6];
  WiFi.macAddress(mac);
  Serial.print("My MAC: ");
  for (int i = 0; i < 6; i++) {
    Serial.print(mac[i], HEX);
    if (i < 5) Serial.print(":");
  }
  Serial.println();

  // Manually assign the device ID based on MAC
  for (int i = 0; i < 5; i++) {
    if (memcmp(mac, peerMacs[i], 6) == 0) {
      myID = i + 1;
      Serial.print("Assigned ID: ");
      Serial.println(myID);
      break;
    }
  }

  // The first device starts with the token
  if (myID == 1) {
    haveToken = true;
  }
}

void loop() {
  if (haveToken) {
    Serial.printf("\nI have the TOKEN (ID %d). Doing special task...\n", myID);

    // ---- 🧠 Special task here ----
    delay(10000);
    // ---- 🧠 End special task ----

    Serial.println("Special task complete. Trying to pass token...");

    // Try to pass token to the next available device
    for (int offset = 1; offset <= 5; offset++) {
      int nextIndex = (myID - 1 + offset) % 5;
      ackReceived = false;

      struct_message tokenMsg;
      tokenMsg.senderID = myID;
      tokenMsg.type = TOKEN;

      esp_err_t result = esp_now_send(peerMacs[nextIndex], (uint8_t*)&tokenMsg, sizeof(tokenMsg));
      if (result != ESP_OK) {
        Serial.printf("Error sending to Device %d\n", nextIndex + 1);
        continue;
      }

      unsigned long startTime = millis();
      while (millis() - startTime < tokenTimeout) {
        if (ackReceived) break;
      }

      if (ackReceived) {
        Serial.printf("Token accepted by Device %d\n", nextIndex + 1);
        haveToken = false;
        break;
      } else {
        Serial.printf("Device %d did not ACK. Trying next...\n", nextIndex + 1);
      }
    }

    if (haveToken) {
      Serial.println("No device accepted the token. Will retry in 5 seconds.");
      delay(5000);  // wait before retrying
    }
  }
  else {
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 2000) {
      Serial.println("Waiting for my turn...");
      lastPrint = millis();
    }
    delay(10);  // keep CPU cool while idle
  }
}

