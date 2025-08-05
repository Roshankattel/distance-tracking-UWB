/*
 * UWB Proximity Monitor with ESP-NOW Communication
 * 5-Device Cyclic Anchor System
 *
 * Features:
 * - ESP-NOW token passing for coordination (exact mechanism as provided)
 * - Cyclic anchor switching (each device becomes anchor in turn)
 * - Real-time distance measurement between all devices
 * - Proximity alert when any two devices are < 3 meters
 * - Buzzer alerts for proximity warnings
 *
 * Hardware Requirements:
 * - ESP32-S3 with UWB module
 * - Buzzer on GPIO pin (defined below)
 * - Display (optional, for debugging)
 */

#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Hardware pins for UWB communication
#define IO_RXD2 18
#define IO_TXD2 17
#define RESET 16

// Display pins
#define I2C_SDA 39
#define I2C_SCL 38

// Buzzer pin
#define BUZZER_PIN 21

// Battery pin
#define BAT_PIN 4

// UWB Configuration
#define PAN_INDEX 0
#define UWB_TAG_COUNT 5
#define FREQ_6800K 1 // Use 6.8MHz frequency

// Distance threshold in centimeters (3 meters = 300 cm)
#define PROXIMITY_THRESHOLD_CM 300

// Total number of devices
#define NUM_DEVICES 5

// UWB Serial interface
HardwareSerial SERIAL_AT(2);
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// Message types (exact same as provided code)
enum MessageType
{
    TOKEN = 1,
    ACK = 2
};

// Structure for messages (exact same as provided code)
typedef struct struct_message
{
    uint8_t senderID;
    MessageType type;
} struct_message;

struct_message incomingMessage;

// Token order (replace these with your 5 MACs) - exact same as provided code
uint8_t peerMacs[5][6] = {
    {0xD8, 0x3B, 0xDA, 0x49, 0xEE, 0x20}, // Device 1
    {0xE4, 0xB0, 0x63, 0xBA, 0xB3, 0x38}, // Device 2
    {0x34, 0xCD, 0xB0, 0x0C, 0x87, 0x98}, // Device 3
    {0x34, 0xCD, 0xB0, 0x0D, 0x26, 0xA4}, // Device 4
    {0xE4, 0xB0, 0x63, 0xBB, 0x1B, 0xB8}  // Device 5
};

uint8_t myID = 3; // Set this to 1-5 per device (exact same as provided code)
bool haveToken = false;
bool ackReceived = false;
unsigned long tokenTimeout = 2000;
unsigned long taskTimeout = 15000; // Max time to hold token and complete task

// System state variables
bool isCurrentlyAnchor = false;
unsigned long lastAnchorStart = 0;

// Distance data storage
float deviceDistances[NUM_DEVICES + 1][NUM_DEVICES + 1]; // distances[from][to] (1-indexed)
unsigned long lastDistanceUpdate[NUM_DEVICES + 1];       // 1-indexed
bool proximityAlert = false;
String alertMessage = "";

// Battery voltage
float bat_vol = 0.0;

// UWB AT command response parsing
String response = "";
String rec_head = "AT+RANGE";

void setup()
{
    Serial.begin(115200);

    // Initialize hardware
    pinMode(RESET, OUTPUT);
    digitalWrite(RESET, HIGH);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    // Initialize UWB serial
    SERIAL_AT.begin(115200, SERIAL_8N1, IO_RXD2, IO_TXD2);
    delay(1000);

    // Initialize display
    Wire.begin(I2C_SDA, I2C_SCL);
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
    {
        Serial.println(F("SSD1306 allocation failed"));
    }
    display.clearDisplay();

    // Initialize WiFi and ESP-NOW (exact same as provided code)
    WiFi.mode(WIFI_STA);

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW init failed");
        return;
    }
    esp_now_register_send_cb(OnDataSent);
    esp_now_register_recv_cb(OnDataRecv);

    // Add all 5 peers (exact same as provided code)
    esp_now_peer_info_t peerInfo = {};
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    for (int i = 0; i < 5; i++)
    {
        memcpy(peerInfo.peer_addr, peerMacs[i], 6);
        if (esp_now_add_peer(&peerInfo) != ESP_OK)
        {
            Serial.println("Failed to add peer");
        }
    }

    // Print own MAC (exact same as provided code)
    uint8_t mac[6];
    WiFi.macAddress(mac);
    Serial.print("My MAC: ");
    for (int i = 0; i < 6; i++)
    {
        Serial.print(mac[i], HEX);
        if (i < 5)
            Serial.print(":");
    }
    Serial.println();

    // Manually assign the device ID based on MAC (exact same as provided code)
    for (int i = 0; i < 5; i++)
    {
        if (memcmp(mac, peerMacs[i], 6) == 0)
        {
            myID = i + 1; // Device IDs are 1-5
            Serial.print("Assigned ID: ");
            Serial.println(myID);
            break;
        }
    }

    // The first device starts with the token (exact same as provided code)
    if (myID == 1)
    {
        haveToken = true;
    }

    // Initialize UWB module
    initializeUWB();

    // Initialize distance matrix (1-indexed to match device IDs)
    for (int i = 0; i <= NUM_DEVICES; i++)
    {
        for (int j = 0; j <= NUM_DEVICES; j++)
        {
            deviceDistances[i][j] = -1; // -1 indicates no data
        }
        if (i <= NUM_DEVICES)
            lastDistanceUpdate[i] = 0;
    }

    updateDisplay();
}

void loop()
{
    // Process UWB data continuously (simultaneous with token passing)
    processUWBData();

    // Check for proximity alerts continuously
    checkProximityAlerts();

    // Token passing logic (exact same as provided code)
    if (haveToken)
    {
        Serial.printf("\nI have the TOKEN (ID %d). Doing special task...\n", myID);

        // ---- 🧠 Special task: UWB anchor operation ----
        if (!isCurrentlyAnchor)
        {
            becomeAnchor();
        }

        // Hold anchor role for the task duration
        unsigned long anchorStart = millis();
        while (millis() - anchorStart < taskTimeout)
        {
            processUWBData();       // Continue processing UWB data
            checkProximityAlerts(); // Continue checking alerts
            updateDisplay();        // Update display
            delay(100);
        }
        // ---- 🧠 End special task ----

        Serial.println("Special task complete. Trying to pass token...");

        // Become tag before passing token
        becomeTag();

        // Try to pass token to the next available device (exact same logic as provided code)
        for (int offset = 1; offset <= 5; offset++)
        {
            int nextIndex = (myID - 1 + offset) % 5;
            ackReceived = false;

            struct_message tokenMsg;
            tokenMsg.senderID = myID;
            tokenMsg.type = TOKEN;

            esp_err_t result = esp_now_send(peerMacs[nextIndex], (uint8_t *)&tokenMsg, sizeof(tokenMsg));
            if (result != ESP_OK)
            {
                Serial.printf("Error sending to Device %d\n", nextIndex + 1);
                continue;
            }

            unsigned long startTime = millis();
            while (millis() - startTime < tokenTimeout)
            {
                if (ackReceived)
                    break;
                processUWBData(); // Continue processing while waiting for ACK
            }

            if (ackReceived)
            {
                Serial.printf("Token accepted by Device %d\n", nextIndex + 1);
                haveToken = false;
                break;
            }
            else
            {
                Serial.printf("Device %d did not ACK. Trying next...\n", nextIndex + 1);
            }
        }

        if (haveToken)
        {
            Serial.println("No device accepted the token. Will retry in 5 seconds.");
            delay(5000); // wait before retrying
        }
    }
    else
    {
        static unsigned long lastPrint = 0;
        if (millis() - lastPrint > 2000)
        {
            Serial.println("Waiting for my turn...");
            lastPrint = millis();
        }

        // Continue UWB operations as tag
        if (isCurrentlyAnchor)
        {
            becomeTag();
        }

        delay(10); // keep CPU cool while idle
    }

    // Update display periodically
    static unsigned long lastDisplayUpdate = 0;
    if (millis() - lastDisplayUpdate > 1000)
    {
        updateDisplay();
        lastDisplayUpdate = millis();
    }
}

// ESP-NOW callback functions (exact same as provided code)
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    memcpy(&incomingMessage, data, sizeof(incomingMessage));

    char macStr[18];
    snprintf(macStr, sizeof(macStr),
             "%02X:%02X:%02X:%02X:%02X:%02X",
             recv_info->src_addr[0], recv_info->src_addr[1], recv_info->src_addr[2],
             recv_info->src_addr[3], recv_info->src_addr[4], recv_info->src_addr[5]);

    Serial.print("Received from ");
    Serial.print(macStr);
    Serial.print(" -> ");

    if (incomingMessage.type == TOKEN)
    {
        Serial.println("TOKEN");
        haveToken = true;

        // Send ACK back
        struct_message ackMsg;
        ackMsg.senderID = myID;
        ackMsg.type = ACK;
        esp_now_send(recv_info->src_addr, (uint8_t *)&ackMsg, sizeof(ackMsg));
    }
    else if (incomingMessage.type == ACK)
    {
        Serial.println("ACK");
        ackReceived = true;
    }
}

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    Serial.print("Send Status: ");
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

void becomeAnchor()
{
    Serial.printf("Device %d becoming ANCHOR\n", myID);
    isCurrentlyAnchor = true;
    lastAnchorStart = millis();

    // Configure UWB as anchor
    sendUWBCommand("AT+RESTORE", 3000);
    sendUWBCommand(getConfigCommand(true), 2000); // true = anchor mode
    sendUWBCommand(getCapacityCommand(), 2000);
    sendUWBCommand("AT+SETRPT=1", 2000);
    sendUWBCommand(getPanCommand(), 2000);
    sendUWBCommand("AT+SAVE", 2000);
    sendUWBCommand("AT+RESTART", 3000);
}

void becomeTag()
{
    Serial.printf("Device %d becoming TAG\n", myID);
    isCurrentlyAnchor = false;

    // Configure UWB as tag
    sendUWBCommand("AT+RESTORE", 3000);
    sendUWBCommand(getConfigCommand(false), 2000); // false = tag mode
    sendUWBCommand(getCapacityCommand(), 2000);
    sendUWBCommand("AT+SETRPT=1", 2000);
    sendUWBCommand(getPanCommand(), 2000);
    sendUWBCommand("AT+SAVE", 2000);
    sendUWBCommand("AT+RESTART", 3000);
}

void initializeUWB()
{
    Serial.println("Initializing UWB module...");
    SERIAL_AT.println("AT");
    delay(1000);
}

String sendUWBCommand(String command, unsigned long timeout)
{
    String response = "";
    Serial.println("UWB CMD: " + command);
    SERIAL_AT.println(command);

    unsigned long startTime = millis();
    while (millis() - startTime < timeout)
    {
        while (SERIAL_AT.available())
        {
            char c = SERIAL_AT.read();
            response += c;
        }
    }

    if (response.length() > 0)
    {
        Serial.println("UWB RSP: " + response);
    }
    return response;
}

String getConfigCommand(bool isAnchor)
{
    String temp = "AT+SETCFG=";
    temp += (myID - 1);             // Convert to 0-based for UWB module
    temp += isAnchor ? ",1" : ",0"; // Role: 1=Anchor, 0=Tag
    temp += ",1";                   // Frequency: 6.8MHz
    temp += ",1";                   // Range filter enabled
    return temp;
}

String getCapacityCommand()
{
    String temp = "AT+SETCAP=";
    temp += UWB_TAG_COUNT; // Tag capacity
    temp += ",10";         // Time slot for 6.8MHz
    temp += ",1";          // Extended mode
    return temp;
}

String getPanCommand()
{
    String temp = "AT+SETPAN=";
    temp += PAN_INDEX;
    return temp;
}

void processUWBData()
{
    while (SERIAL_AT.available() > 0)
    {
        char c = SERIAL_AT.read();

        if (c == '\r')
        {
            continue;
        }
        else if (c == '\n')
        {
            if (response.indexOf(rec_head) != -1)
            {
                parseRangeData(response);
            }
            response = "";
        }
        else
        {
            response += c;
        }
    }
}

void parseRangeData(String data)
{
    // Parse: AT+RANGE=tid:1,mask:04,seq:63,range:(0,0,30,0,0,0,0,0),rssi:(0.00,0.00,-77.93,0.00,0.00,0.00,0.00,0.00)

    int tidStart = data.indexOf("tid:") + 4;
    int tidEnd = data.indexOf(",mask:");
    if (tidStart < 4 || tidEnd < 0)
        return;

    String tagIdStr = data.substring(tidStart, tidEnd);
    int tagId = tagIdStr.toInt() + 1; // Convert to 1-based device ID

    int rangeStart = data.indexOf("range:(") + 7;
    int rangeEnd = data.indexOf(",rssi:");
    if (rangeStart < 7 || rangeEnd < 0)
        return;

    String rangeStr = data.substring(rangeStart, rangeEnd - 1); // Remove closing parenthesis

    // Parse range values
    int ranges[8];
    int count = sscanf(rangeStr.c_str(), "%d,%d,%d,%d,%d,%d,%d,%d",
                       &ranges[0], &ranges[1], &ranges[2], &ranges[3],
                       &ranges[4], &ranges[5], &ranges[6], &ranges[7]);

    if (count >= NUM_DEVICES)
    {
        if (isCurrentlyAnchor)
        {
            // ANCHOR: Store distance from this tag to current anchor (me)
            if (tagId >= 1 && tagId <= NUM_DEVICES)
            {
                int uwbAnchorIndex = myID - 1; // Convert to 0-based for UWB array indexing
                if (uwbAnchorIndex < count)
                {
                    deviceDistances[tagId][myID] = ranges[uwbAnchorIndex];
                    deviceDistances[myID][tagId] = ranges[uwbAnchorIndex]; // Symmetric
                    lastDistanceUpdate[tagId] = millis();

                    Serial.printf("ANCHOR Distance: Device %d <-> Device %d = %d cm\n", tagId, myID, ranges[uwbAnchorIndex]);
                }
            }
        }
        else
        {
            // TAG: Process distance data and update matrix
            // When operating as a tag, we receive distance measurements to various anchors
            if (tagId >= 1 && tagId <= NUM_DEVICES && tagId == myID)
            {
                // This ranging data is about me (this tag) to various anchors
                for (int anchorIndex = 0; anchorIndex < NUM_DEVICES && anchorIndex < count; anchorIndex++)
                {
                    int anchorDeviceId = anchorIndex + 1; // Convert to 1-based device ID
                    if (ranges[anchorIndex] > 0 && anchorDeviceId != myID)
                    {
                        // Update distance from me to this anchor
                        deviceDistances[myID][anchorDeviceId] = ranges[anchorIndex];
                        deviceDistances[anchorDeviceId][myID] = ranges[anchorIndex]; // Symmetric
                        lastDistanceUpdate[myID] = millis();
                        lastDistanceUpdate[anchorDeviceId] = millis();

                        Serial.printf("TAG Distance: Device %d <-> Device %d = %d cm\n", myID, anchorDeviceId, ranges[anchorIndex]);
                    }
                }
            }
            else if (tagId >= 1 && tagId <= NUM_DEVICES && tagId != myID)
            {
                // This ranging data is about another tag to various anchors
                // We can use this to update our distance matrix with indirect measurements
                for (int anchorIndex = 0; anchorIndex < NUM_DEVICES && anchorIndex < count; anchorIndex++)
                {
                    int anchorDeviceId = anchorIndex + 1; // Convert to 1-based device ID
                    if (ranges[anchorIndex] > 0 && anchorDeviceId != tagId)
                    {
                        // Update distance from the other tag to this anchor
                        deviceDistances[tagId][anchorDeviceId] = ranges[anchorIndex];
                        deviceDistances[anchorDeviceId][tagId] = ranges[anchorIndex]; // Symmetric
                        lastDistanceUpdate[tagId] = millis();
                        lastDistanceUpdate[anchorDeviceId] = millis();

                        Serial.printf("INDIRECT Distance: Device %d <-> Device %d = %d cm\n", tagId, anchorDeviceId, ranges[anchorIndex]);
                    }
                }
            }
        }
    }
}

void checkProximityAlerts()
{
    bool alertFound = false;
    alertMessage = "";

    for (int i = 1; i <= NUM_DEVICES; i++)
    {
        for (int j = i + 1; j <= NUM_DEVICES; j++)
        {
            if (deviceDistances[i][j] > 0 && deviceDistances[i][j] < PROXIMITY_THRESHOLD_CM)
            {
                // Check if distance data is recent (within last 10 seconds)
                if (millis() - lastDistanceUpdate[i] < 10000 || millis() - lastDistanceUpdate[j] < 10000)
                {
                    alertFound = true;
                    alertMessage += "D" + String(i) + "-D" + String(j) + ":" + String(deviceDistances[i][j] / 100.0, 1) + "m ";
                    Serial.printf("PROXIMITY ALERT: Device %d and %d are %.1f meters apart!\n",
                                  i, j, deviceDistances[i][j] / 100.0);
                }
            }
        }
    }

    if (alertFound && !proximityAlert)
    {
        // Start buzzer
        digitalWrite(BUZZER_PIN, HIGH);
        proximityAlert = true;
    }
    else if (!alertFound && proximityAlert)
    {
        // Stop buzzer
        digitalWrite(BUZZER_PIN, LOW);
        proximityAlert = false;
    }

    // Buzzer pattern for ongoing alerts
    if (proximityAlert)
    {
        static unsigned long lastBuzz = 0;
        if (millis() - lastBuzz > 500)
        {
            digitalWrite(BUZZER_PIN, !digitalRead(BUZZER_PIN));
            lastBuzz = millis();
        }
    }
}

void updateDisplay()
{
    // Read battery voltage
    bat_vol = 3.3 * analogRead(BAT_PIN) / 4096 * 2;

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    display.printf("D%d %s T:%s", myID,
                   isCurrentlyAnchor ? "ANC" : "TAG",
                   haveToken ? "Y" : "N");

    // Display battery voltage on top right
    display.setCursor(88, 0);
    display.printf("%.1fV", bat_vol);
    display.setCursor(0, 8);

    if (proximityAlert)
    {
        display.setTextSize(1);
        display.println("ALERT!");
        display.println(alertMessage);
        display.setTextSize(1);
    }

    display.println("Distances (cm):");
    int lineCount = 0;
    for (int i = 1; i <= NUM_DEVICES && lineCount < 4; i++)
    {
        if (i != myID)
        {
            float dist = deviceDistances[myID][i];
            if (dist > 0)
            {
                display.printf("D%d:%.0f ", i, dist);
            }
            else
            {
                display.printf("D%d:--- ", i);
            }
            if ((lineCount + 1) % 2 == 0)
                display.println();
            lineCount++;
        }
    }

    display.display();
}