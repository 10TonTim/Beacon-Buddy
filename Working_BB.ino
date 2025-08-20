#include "LoRaBoards.h"

//-----------------------
// ESP-NOW & Message Setup
//-----------------------

// Define message types
#define MSG_TYPE_PING 1

// Structure for sending/receiving data
typedef struct message_struct {
  uint8_t type;         // 1 = ping
  uint8_t mac_addr[6];  // MAC address of the sender
  float lat;            // Latitude
  float lon;            // Longitude
  char message[32];     // Message string

} message_struct;

// Global variable to hold the last received message (if needed)
message_struct myData;

// Flags to track peer status.
bool peerReceived = false;  // true if any peer message has been received
bool peerValid = false;     // true if the received peer message contained valid GNSS data

// Last calculated peer distance (from a received message), or -1 if none yet.
double peerDistance = -1;

//-----------------------
// GNSS & Display Setup
//-----------------------
TinyGPSPlus gps;

// Global variables to hold our current GPS coordinates
double currentLat = 0;
double currentLon = 0;

Bounce debouncer = Bounce();

// Screen state variables
uint8_t currentScreen = 0;
const uint8_t numScreens = 3;  // Number of screens (expandable later)

//-----------------------
// Utility Functions
//-----------------------

void formatMacAddress(const uint8_t *macAddr, char *buffer, int maxLength) {
  if (macAddr == NULL || buffer == NULL || maxLength < 18) {
    if (buffer != NULL && maxLength > 0) {
      buffer[0] = '\0';
    }
    return;
  }
  snprintf(buffer, maxLength, "%02x:%02x:%02x:%02x:%02x:%02x",
           macAddr[0], macAddr[1], macAddr[2], macAddr[3], macAddr[4], macAddr[5]);
}

// Adds a peer if it doesn't exist already.
bool addPeerIfNeeded(const uint8_t *mac_addr) {
  if (mac_addr == NULL) {
    return false;
  }

  if (esp_now_is_peer_exist(mac_addr)) {
    return true;
  }

  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, mac_addr, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  esp_err_t result = esp_now_add_peer(&peerInfo);
  if (result != ESP_OK) {
    char macStr[18];
    formatMacAddress(mac_addr, macStr, sizeof(macStr));
    Serial.print("Failed to add peer: ");
    Serial.println(macStr);
    return false;
  }

  char macStr[18];
  formatMacAddress(mac_addr, macStr, sizeof(macStr));
  Serial.print("Added new peer: ");
  Serial.println(macStr);
  return true;
}

//-----------------------
// ESP-NOW Callbacks and Send Functions
//-----------------------

// Callback when data is sent.
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (mac_addr == NULL) {
    Serial.println("Invalid MAC address in send callback");
    return;
  }

  char macStr[18];
  formatMacAddress(mac_addr, macStr, sizeof(macStr));
  if (status != ESP_NOW_SEND_SUCCESS) {
    Serial.println("Failed");
  }
}

// Callback when data is received.
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len) {
  if (recv_info == NULL || data == NULL || data_len != sizeof(message_struct)) {
    Serial.println("Invalid data received");
    return;
  }

  const uint8_t *mac_addr = recv_info->src_addr;
  if (mac_addr == NULL) {
    Serial.println("Invalid MAC address");
    return;
  }

  // Add sender as a peer if needed.
  addPeerIfNeeded(mac_addr);

  message_struct tempData;
  memcpy(&tempData, data, sizeof(tempData));
  tempData.message[sizeof(tempData.message) - 1] = '\0';  // ensure null termination

  // Update our received data copy.
  memcpy(&myData, &tempData, sizeof(myData));

  peerReceived = true;

  char macStr[18];
  formatMacAddress(mac_addr, macStr, sizeof(macStr));

  if (myData.type == MSG_TYPE_PING) {

    // Check if the peer's GNSS data is valid.
    if ((myData.lat == 0.0 && myData.lon == 0.0)) {
      peerValid = false;
      Serial.println("Received invalid GNSS fix from peer.");
    } else {
      peerValid = true;
      // Calculate distance from our current location to the sender's location.
      peerDistance = TinyGPSPlus::distanceBetween(currentLat, currentLon, myData.lat, myData.lon);
    }
  }
}

// Sends a ping broadcast using the current GNSS data.
void sendPingBroadcast() {
  message_struct msg;
  memset(&msg, 0, sizeof(msg));

  msg.type = MSG_TYPE_PING;
  WiFi.macAddress(msg.mac_addr);
  msg.lat = currentLat;
  msg.lon = currentLon;
  strncpy(msg.message, "GPS update", sizeof(msg.message) - 1);
  msg.message[sizeof(msg.message) - 1] = '\0';

  uint8_t broadcastAddress[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)&msg, sizeof(msg));
  if (result == ESP_OK) {

  } else {
    Serial.println("Error sending ping broadcast");
  }
}

//-----------------------
// Setup
//-----------------------
void setup() {
  // Call the extra setup files (e.g., for display and boards).
  setupBoards();
  // WiFi setup in station mode.
  WiFi.mode(WIFI_STA);
  Serial.print("MAC Address: ");
  Serial.println(WiFi.macAddress());

  // Initialize ESP-NOW.
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  // Add broadcast peer.
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  for (int i = 0; i < 6; i++) {
    peerInfo.peer_addr[i] = 0xff;
  }
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add broadcast peer");
    return;
  }

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  debouncer.attach(BUTTON_PIN);
  debouncer.interval(25);  // Debounce interval in ms
  u8g2->clearBuffer();
}

// Function to draw the battery icon with percentage inside and rounded edges
// Function to draw battery icon with adaptive text color per character
void drawBatteryIcon(int x, int y, int width, int height) {
  // Teken de batterijomtrek met afgeronde hoeken
  u8g2->drawRFrame(x, y, width, height, 5);                 // Afgeronde rechthoek voor betere uitstraling
  u8g2->drawBox(x + width, y + height / 4, 3, height / 2);  // Batterijuitsteeksel

  if (PMU->isBatteryConnect()) {
    int percentage = PMU->getBatteryPercent();

    // Bereken de vulbreedte op basis van het percentage
    int fillWidth = (width - 4) * percentage / 100;

    // Teken het gevulde deel van de batterij
    u8g2->drawRBox(x + 2, y + 2, fillWidth, height - 4, 3);  // Afgeronde vulling

    // Stel het lettertype in voor de tekst
    u8g2->setFont(u8g2_font_fub11_tf);  // Klein en duidelijk lettertype

    // Bereid de percentage-tekst voor
    char percentText[6];
    snprintf(percentText, sizeof(percentText), "%d%%", percentage);

    // Bereken de horizontale positie voor centreren van de tekst
    int textX = x + (width - u8g2->getStrWidth(percentText)) / 2;

    // Bereken de verticale positie van de tekst voor betere uitlijning binnen de batterij
    int textY = y + height / 2 + 3;  // Aangepast voor verticale centrering (iets naar beneden)

    // Render elk karakter met adaptieve kleur
    int charX = textX;  // Positie voor elk karakter
    for (const char *p = percentText; *p != '\0'; p++) {
      // Maak een karakterbuffer voor het enkele karakter
      char charBuffer[2] = { *p, '\0' };

      // Meet de breedte van het huidige karakter
      int charWidth = u8g2->getStrWidth(charBuffer);

      // Bepaal of het karakter over het gevulde gedeelte valt
      bool isOverFill = (charX + charWidth / 2) < (x + 2 + fillWidth);

      // Stel de tekenkleur in: zwart voor over het gevulde deel, wit anders
      u8g2->setDrawColor(isOverFill ? 0 : 1);
      u8g2->setCursor(charX + 1, textY + 3);
      u8g2->print(*p);

      // Ga naar de volgende karakterpositie
      charX += charWidth;
    }
  }

  // Restore the default drawing color
  u8g2->setDrawColor(1);

  // Controleer of de batterij aan het opladen is
  if (PMU->isCharging()) {
    // Stel het lettertype in dat het gewenste symbool bevat
    u8g2->setFont(u8g2_font_open_iconic_other_2x_t);

    // Teken het oplaadsymbool (bijvoorbeeld een bliksemschicht) links van de batterij
    u8g2->drawGlyph(x + width, y + 4, 0x0040);
  }
}

//-----------------------
// Loop
//-----------------------
void loop() {

  debouncer.update();
  if (debouncer.fell()) {

    // Advance to the next screen, wrapping around if needed
    currentScreen = (currentScreen + 1) % numScreens;
    Serial.print("Switched to screen: ");
    Serial.println(currentScreen);
    u8g2->clearBuffer();
    delay(50);  // Small delay to prevent accidental multiple triggers
  }

  while (SerialGPS.available() > 0) {
    char c = SerialGPS.read();
    gps.encode(c);  // Zorgt ervoor dat TinyGPS++ elke update verwerkt
  }
  if (gps.time.isUpdated() && gps.location.isValid()) {
    currentLat = gps.location.lat();
    currentLon = gps.location.lng();
    sendPingBroadcast();
  }

  // Draw the battery icon and percentage in the bottom-left corner

  switch (currentScreen) {
    case 0:

      // Only trigger actions if we have a new valid GPS update.
      if (gps.time.isUpdated() && gps.location.isValid()) {
        currentLat = gps.location.lat();
        currentLon = gps.location.lng();
        int sats = gps.satellites.value();

        // Display peer information.
        u8g2->clearBuffer();
        u8g2->setFont(u8g2_font_fub11_tf);
        u8g2->setCursor(0, 35);
        if (!peerReceived) {
          u8g2->print("No peer.");
        } else if (!peerValid) {
          u8g2->print("Invalid fix");
        } else {
          u8g2->setFont(u8g2_font_fub30_tf);
          // u8g2->print(110);
          u8g2->print(peerDistance, 0);
          u8g2->print(" m");
        }

        u8g2->setFont(u8g2_font_open_iconic_www_2x_t);
        u8g2->drawGlyph(0, 60, 0x0051);
        u8g2->setCursor(20, 58);
        u8g2->setFont(u8g2_font_fub14_tf);  // Smaller, cleaner font
        u8g2->print(gps.satellites.value());
      }
      break;
    case 1:
      if (gps.speed.isUpdated()) {

        // Display peer information.
        u8g2->clearBuffer();
        u8g2->setFont(u8g2_font_fub30_tf);
        u8g2->setCursor(0, 35);
        u8g2->print(gps.speed.kmph(), 1);
        u8g2->setCursor(0, 60);
        u8g2->setFont(u8g2_font_fub14_tf);  // Smaller, cleaner font
        u8g2->print("Km/h");
      } 
      break;

    case 2:
      if (gps.hdop.isUpdated()) {
        u8g2->clearBuffer();
        u8g2->setFont(u8g2_font_fub30_tf);
        u8g2->setCursor(0, 35);
        u8g2->print(gps.hdop.hdop(), 2);
        u8g2->setCursor(0, 60);
        u8g2->setFont(u8g2_font_fub14_tf);  // Smaller, cleaner font
        u8g2->print("Hdop");
      }
      break;
  }
  u8g2->setFont(u8g2_font_squeezed_b7_tn);                      // Smaller, cleaner font
  char pageNumStr[10];                                          // Declare a character array to hold the formatted string (adjust size if needed)
  sprintf(pageNumStr, "%d/%d", currentScreen + 1, numScreens);  // Format the string
  u8g2->setCursor(120 - u8g2->getStrWidth(pageNumStr), 9);      // Use the formatted string in getStrWidth
  u8g2->print(currentScreen + 1);
  u8g2->print("/");
  u8g2->print(numScreens);

  drawBatteryIcon(70, 40, 47, 24);

  u8g2->sendBuffer();
}
