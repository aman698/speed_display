#include <SPI.h>
#include <EEPROM.h>
#include <Ethernet.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "config.h"
#include "bitmap.h"

#include "DMD_RGB.h"
#include <stdio.h>

#include "fonts/FONT8.h"
#include "fonts/FONT10.h"
#include "fonts/FONT12.h"
#include "fonts/FONT14.h"
#include "fonts/FONT16.h"
#include "fonts/FONT18.h"
#include "fonts/FONT20.h"
#include "fonts/FONT22.h"
#include "fonts/FONT24.h"
#include "fonts/FONT26.h"
#include "fonts/FONT28.h"
#include "fonts/FONT30.h"
#include "fonts/FONT32.h"
#include "fonts/FONT34.h"
#include "fonts/FONT36.h"
#include "fonts/FONT38.h"
#include "fonts/FONT40.h"
#include "fonts/FONT42.h"
#include "fonts/FONT44.h"
#include "fonts/FONT46.h"
#include "fonts/FONT48.h"
#include "fonts/FONT50.h"
#include "fonts/FONT52.h"
#include "fonts/FONT54.h"
#include "fonts/FONT56.h"
#include "fonts/FONT58.h"
#include "fonts/FONT60.h"
#include "fonts/FONT62.h"
#include "fonts/FONT64.h"
#include "fonts/FONT66.h"
#include "fonts/FONT68.h"
#include "fonts/FONT70.h"
#include "fonts/FONT86.h"
#include "fonts/FONT95.h"

#include "fonts/Bahnschrift_Condensed30_b_033_126.h"
#include "fonts/Bahnschrift_Condensed36_b_037_057.h"
#include "fonts/Microsoft_Sans_Serif84_033_126.h"
#include "gfx_fonts/GlametrixBold12pt7b.h"
#include "st_fonts/SystemFont5x7.h"
#include "fonts/Microsoft_Sans_Serif100_033_126.h"

int lightInit;  // initial value
int lightVal;   // light reading;

struct adc {
  volatile uint32_t CS, RESULT,
    FCS, FIFO, DIV, INTR, INTE, INTF,
    INTS;
};
#define ADC ((struct adc*)0x4004C000)

EthernetClient client;
// Constructed in setup() once the EEPROM-stored port (if any) is known -
// EthernetServer's listen port can only be set at construction time, and a
// global object here would be built before EEPROM.begin()/EEPROM.read() can
// run, which is why the SETS command never actually changed the port before.
EthernetServer* server = nullptr;
String AliveN = "START,ALIVE,";

// Bottom-left corner counter - NOT wall-clock time (there's no way to fetch
// real time automatically here: the RP2040 has no RTC, and a raw ping can't
// be seen by our code at all - the W5500 answers ICMP in hardware, invisible
// to the sketch). Instead this is a "time since last message" counter: it
// resets to 00:00:00 the instant any command/data arrives from a connected
// client, then free-runs upward until the next one arrives. At a glance it
// tells you how long it's been since the sign last heard from its controller.
bool clockSynced = false;
uint8_t clockBaseH = 0, clockBaseM = 0, clockBaseS = 0;
unsigned long clockBaseMillis = 0;
int8_t clockLastDrawnSecond = -1;

DMD_RGB<PANELTYPE, PANELCOLORMODE> PANEL(
  addressMuxList,
  PIN_nOE,
  PIN_SCLK,
  RGBPinsList,
  DISPLAYS_ACROSS,
  DISPLAYS_DOWN,
  ENABLE_DUAL_BUFFER);

DMD_Standard_Font font1(FONT8);
DMD_Standard_Font font2(FONT10);
DMD_Standard_Font font3(FONT12);
DMD_Standard_Font font4(FONT14);
DMD_Standard_Font font5(FONT16);
DMD_Standard_Font font6(FONT18);
DMD_Standard_Font font7(FONT20);
DMD_Standard_Font font8(FONT22);
DMD_Standard_Font font9(FONT24);
DMD_Standard_Font font10(FONT26);
DMD_Standard_Font font11(FONT28);
DMD_Standard_Font font12(FONT30);
DMD_Standard_Font font13(FONT32);
DMD_Standard_Font font14(FONT34);
DMD_Standard_Font font15(FONT36);
DMD_Standard_Font font16(FONT38);
DMD_Standard_Font font17(FONT40);
DMD_Standard_Font font18(FONT42);
DMD_Standard_Font font19(FONT44);
DMD_Standard_Font font20(FONT46);
DMD_Standard_Font font21(FONT48);
DMD_Standard_Font font22(FONT50);
DMD_Standard_Font font23(FONT52);
DMD_Standard_Font font24(FONT54);
DMD_Standard_Font font25(FONT56);
DMD_Standard_Font font26(FONT58);
DMD_Standard_Font font27(FONT60);
DMD_Standard_Font font28(FONT62);
DMD_Standard_Font font29(FONT64);
DMD_Standard_Font font30(FONT66);
DMD_Standard_Font font31(FONT68);
DMD_Standard_Font font32(FONT70);
DMD_Standard_Font font33(FONT86);
DMD_Standard_Font font34(FONT95);


DMD_Standard_Font fontHeadline(Bahnschrift_Condensed30_b_033_126);
DMD_Standard_Font font36(Bahnschrift_Condensed36_b_037_057);
DMD_Standard_Font font84(Microsoft_Sans_Serif84_033_126);
DMD_Standard_Font font100(Microsoft_Sans_Serif100_033_126);
DMD_Standard_Font fontStatus(System5x7);  // tiny 5x7 font for the UNDERSPEED/OVERSPEED line

//float getTemperature();
void HeartBeat();
void checkHardReset();
String getMessageEthernetk();
int parseCommand(String str);
void printAlive();
void writeToDisplay();
void clearDisplay(int x1, int x2, int y1, int y2);

void clearDisplay(int x1, int y1, int x2, int y2) {
  int i = x1;
  while (y1 < y2) {
    while (i < x2) {
      PANEL.drawPixel(i, y1, BLACK);
      i++;
    }
    y1++;
    i = x1;
  }
}
// Shared colour-code table used by both TEXT (fontColour) and SPEED
// (colourCode): 1=BLACK 2=BLUE 3=RED 4=GREEN 5=CYAN 6=MAGENTA 7=YELLOW
// 8=WHITE 9=ORANGE. Any other value is passed through as a raw RGB565 color.
uint16_t colourFromCode(int code) {
  switch (code) {
    case 1: return BLACK;
    case 2: return BLUE;
    case 3: return RED;
    case 4: return GREEN;
    case 5: return CYAN;
    case 6: return MAGENTA;
    case 7: return YELLOW;
    case 8: return WHITE;
    case 9: return ORANGE;
    default: return code;
  }
}

void setClock(int h, int m, int s) {
  clockBaseH = h;
  clockBaseM = m;
  clockBaseS = s;
  clockBaseMillis = millis();
  clockSynced = true;
  clockLastDrawnSecond = -1;  // force an immediate redraw
}

// Draws HH:MM:SS in the bottom-left corner. Cheap to call every loop() -
// it only actually redraws when the second has changed (or force=true,
// used right after something else has cleared the screen).
void drawClock(bool force) {
  if (!clockSynced) return;

  unsigned long elapsedSec = (millis() - clockBaseMillis) / 1000;
  unsigned long total = (unsigned long)clockBaseH * 3600UL + clockBaseM * 60UL + clockBaseS + elapsedSec;
  total %= 86400UL;
  int h = total / 3600UL;
  int m = (total % 3600UL) / 60UL;
  int s = total % 60UL;

  if (!force && s == clockLastDrawnSecond) return;
  clockLastDrawnSecond = s;

  char buf[9];
  sprintf(buf, "%02d:%02d:%02d", h, m, s);

  PANEL.selectFont(&fontStatus, 0);
  int y = PANEL.height() - fontStatus.get_height();
  PANEL.setTextColor(WHITE, BLACK);
  PANEL.drawStringX(0, y, buf, WHITE, 0);
  PANEL.swapBuffers(true);
}

void writeToDisplay(int x, int y, String text, int fontColour, int fontSize) {
  switch (fontSize) {
    case 1: PANEL.selectFont(&font1); break;
    case 2: PANEL.selectFont(&font2); break;
    case 3: PANEL.selectFont(&font3); break;
    case 4: PANEL.selectFont(&font4); break;
    case 5: PANEL.selectFont(&font5); break;
    case 6: PANEL.selectFont(&font6); break;
    case 7: PANEL.selectFont(&font7); break;
    case 8: PANEL.selectFont(&font8); break;
    case 9: PANEL.selectFont(&font9); break;
    case 10: PANEL.selectFont(&font10); break;
    case 11: PANEL.selectFont(&font11); break;
    case 12: PANEL.selectFont(&font12); break;
    case 13: PANEL.selectFont(&font13); break;
    case 14: PANEL.selectFont(&font14); break;
    case 15: PANEL.selectFont(&font15); break;
    case 16: PANEL.selectFont(&font16); break;
    case 17: PANEL.selectFont(&font17); break;
    case 18: PANEL.selectFont(&font18); break;
    case 19: PANEL.selectFont(&font19); break;
    case 20: PANEL.selectFont(&font20); break;
    case 21: PANEL.selectFont(&font21); break;
    case 22: PANEL.selectFont(&font22); break;
    case 23: PANEL.selectFont(&font23); break;
    case 24: PANEL.selectFont(&font24); break;
    case 25: PANEL.selectFont(&font25); break;
    case 26: PANEL.selectFont(&font26); break;
    case 27: PANEL.selectFont(&font27); break;
    case 28: PANEL.selectFont(&font28); break;
    case 29: PANEL.selectFont(&font29); break;
    case 30: PANEL.selectFont(&font30); break;
    case 31: PANEL.selectFont(&font31); break;
    case 32: PANEL.selectFont(&font32); break;
    case 33: PANEL.selectFont(&font84); break;
    case 34: PANEL.selectFont(&font34); break;
    case 35: PANEL.selectFont(&font36); break;
    case 36: PANEL.selectFont(&font100); break;

  }

  char buf[100];
  text.toCharArray(buf, text.length() + 1);
  uint16_t fclr = colourFromCode(fontColour);

  PANEL.setTextColor(fclr, BLACK);
  PANEL.drawStringX(x, y, buf, fclr, 0);
}

void Headline() {
  PANEL.selectFont(&fontHeadline);
  PANEL.setTextColor(YELLOW, BLACK);
  PANEL.drawStringX(6, 2, "SPEED-KMph", YELLOW, 0);
  PANEL.swapBuffers(true);
}



void displaySpeed(int vehicleSpeed, int colourCode) {
  PANEL.clearScreen(true);

  char sp[10] = "";
  sprintf(sp, "%d", vehicleSpeed);

  // Same font for every value - sized to fill the panel for 1-2 digit speeds
  // (the common case). NOTE: a 3-digit value (100-999) will get its 3rd
  // digit clipped at the panel edge at this size - there is no font size
  // that is both "fills the display" for 2 digits AND fits 3 digits on a
  // 64px-wide panel. Tell me if 100+ needs to display uncut and I'll trade
  // some size back for that.
  DMD_Standard_Font* speedFont = &font13;  // FONT32

  PANEL.selectFont(speedFont, 0);
  int textWidth = PANEL.stringWidth(sp);
  int textHeight = speedFont->get_height();

  bool overspeed = vehicleSpeed > 100;
  const char* status = overspeed ? "OVER SPEED" : "Y0UR SPEED";
  // Status colour is always decided by the speed value alone (never
  // overridden by colourCode): WHITE for UNDERSPEED (<=100), RED for
  // OVERSPEED (>100).
  uint16_t statusColour = overspeed ? RED : WHITE;
  // colourCode only affects the speed NUMBER's colour. When not given (0),
  // the number matches the same default as the status colour.
  uint16_t numberColour = (colourCode > 0) ? colourFromCode(colourCode) : statusColour;

  PANEL.selectFont(&fontStatus, 0);
  int statusWidth = PANEL.stringWidth(status);
  int statusHeight = fontStatus.get_height();

  int gap = 2;
  int blockHeight = textHeight + gap + statusHeight;
  int startY = (PANEL.height() - blockHeight) / 2;
  if (startY < 0) startY = 0;

  int statusX = (PANEL.width() - statusWidth) / 2;
  if (statusX < 0) statusX = 0;
  int statusY = startY;

  int numX = (PANEL.width() - textWidth) / 2;
  if (numX < 0) numX = 0;
  int numY = statusY + statusHeight + gap;

  PANEL.selectFont(speedFont, 0);
  PANEL.setTextColor(numberColour, BLACK);
  PANEL.drawStringX(numX, numY, sp, numberColour, 0);

  PANEL.selectFont(&fontStatus, 0);
  PANEL.setTextColor(statusColour, BLACK);
  PANEL.drawStringX(statusX, statusY, status, statusColour, 0);

  drawClock(true);  // redraw it now - the clearScreen() above just erased it

  PANEL.swapBuffers(true);
}

void checkHardReset() {
  static unsigned long st_time = millis();
  if (digitalRead(HARDRST) == LOW) {
    if (millis() - st_time > 10000) {
      if (digitalRead(HARDRST) == LOW) {
        // Erase the stored IP/port back to 0xFF so setup() falls back to
        // ip_array/SERVER_PORT from config.h. Writing a hardcoded IP here
        // used to drift out of sync with ip_array (192,168,2,125 vs
        // 192,168,0,125) - always restoring the config.h default avoids that.
        EEPROM.write(0, 255);
        EEPROM.commit();
        EEPROM.write(1, 255);
        EEPROM.commit();
        EEPROM.write(2, 255);
        EEPROM.commit();
        EEPROM.write(3, 255);
        EEPROM.commit();
        EEPROM.write(5, 255);
        EEPROM.commit();
      }
    }
  }
}

String getMessageEthernet() {
  // Read into a fixed buffer instead of repeatedly concatenating a String
  // (str = str + String(ch)) - that pattern reallocates/copies on every
  // single byte and fragments the RP2040's small heap over long uptimes,
  // eventually causing random crashes/hangs.
  static char buf[128];
  size_t len = 0;

  client = server->available();
  while (client.available() > 0 && len < sizeof(buf) - 1) {
    buf[len++] = client.read();
  }
  buf[len] = '\0';

  return String(buf);
}

int parseCommand(String str) {
  if (str == "") return -1;

  int commaIndex1 = str.indexOf(',');
  String firstValue = str.substring(0, commaIndex1);

  if (firstValue == "SET") {
    // SET,<ip1>,<ip2>,<ip3>,<ip4> - stores a static IP in EEPROM, applied after reboot
    int secondCommaIndex1 = str.indexOf(',', commaIndex1 + 1);
    int thirdCommaIndex1 = str.indexOf(',', secondCommaIndex1 + 1);
    int fourthCommaIndex1 = str.indexOf(',', thirdCommaIndex1 + 1);
    if (secondCommaIndex1 == -1 || thirdCommaIndex1 == -1 || fourthCommaIndex1 == -1) return -1;  // malformed - ignore

    String secondValue1 = str.substring(commaIndex1 + 1, secondCommaIndex1);
    String thirdValue1 = str.substring(secondCommaIndex1 + 1, thirdCommaIndex1);
    String fourthValue1 = str.substring(thirdCommaIndex1 + 1, fourthCommaIndex1);
    String fifthValue1 = str.substring(fourthCommaIndex1 + 1);

    EEPROM.write(0, secondValue1.toInt());
    EEPROM.write(1, thirdValue1.toInt());
    EEPROM.write(2, fourthValue1.toInt());
    EEPROM.write(3, fifthValue1.toInt());
    EEPROM.commit();

  } else if (firstValue == "SETS") {
    // SETS,<port> - stores the TCP listen port in EEPROM, applied after reboot
    if (commaIndex1 == -1) return -1;
    String secondValue1 = str.substring(commaIndex1 + 1);
    EEPROM.write(5, secondValue1.toInt());
    EEPROM.commit();

  } else if (firstValue == "SPEED") {
    // SPEED,<speed>[,<colourCode>] - colourCode is optional: 1=BLACK 2=BLUE
    // 3=RED 4=GREEN 5=CYAN 6=MAGENTA 7=YELLOW 8=WHITE 9=ORANGE (same table as
    // TEXT's colour). If omitted, defaults to RED (OVERSPEED) / WHITE (UNDERSPEED).
    if (commaIndex1 == -1) return -1;
    int secondCommaIndex1 = str.indexOf(',', commaIndex1 + 1);

    String secondValue1;
    int colourCode = 0;
    if (secondCommaIndex1 == -1) {
      secondValue1 = str.substring(commaIndex1 + 1);
    } else {
      secondValue1 = str.substring(commaIndex1 + 1, secondCommaIndex1);
      String thirdValue1 = str.substring(secondCommaIndex1 + 1);
      colourCode = thirdValue1.toInt();
    }

    int vehicle_speed = secondValue1.toInt();

    displaySpeed(vehicle_speed, colourCode);

    server->print(vehicle_speed);
    server->print(" ");
    server->print(colourCode);

  } else if (firstValue == "TEXT") {
    // TEXT,<x>,<y>,<message>,<colour>,<fontSize>
    int packetIndex2 = str.indexOf(',', commaIndex1 + 1);
    int packetIndex3 = str.indexOf(',', packetIndex2 + 1);
    int packetIndex4 = str.indexOf(',', packetIndex3 + 1);
    int packetIndex5 = str.indexOf(',', packetIndex4 + 1);
    if (packetIndex2 == -1 || packetIndex3 == -1 || packetIndex4 == -1 || packetIndex5 == -1) return -1;

    String packetValue2 = str.substring(commaIndex1 + 1, packetIndex2);
    String packetValue3 = str.substring(packetIndex2 + 1, packetIndex3);
    String packetValue4 = str.substring(packetIndex3 + 1, packetIndex4);
    String packetValue5 = str.substring(packetIndex4 + 1, packetIndex5);
    String packetValue6 = str.substring(packetIndex5 + 1);

    int xCoord = packetValue2.toInt();
    int yCoord = packetValue3.toInt();
    String usrMessage = packetValue4;
    int fontColour = packetValue5.toInt();
    int fontSize = packetValue6.toInt();

    writeToDisplay(xCoord, yCoord, usrMessage, fontColour, fontSize);

  } else if (firstValue == "CLEAR") {
    // CLEAR,<x1>,<y1>,<x2>,<y2>
    int packetIndex2 = str.indexOf(',', commaIndex1 + 1);
    int packetIndex3 = str.indexOf(',', packetIndex2 + 1);
    int packetIndex4 = str.indexOf(',', packetIndex3 + 1);
    if (packetIndex2 == -1 || packetIndex3 == -1 || packetIndex4 == -1) return -1;

    String packetValue2 = str.substring(commaIndex1 + 1, packetIndex2);
    String packetValue3 = str.substring(packetIndex2 + 1, packetIndex3);
    String packetValue4 = str.substring(packetIndex3 + 1, packetIndex4);
    String packetValue5 = str.substring(packetIndex4 + 1);

    int x1 = packetValue2.toInt();
    int y1 = packetValue3.toInt();
    int x2 = packetValue4.toInt();
    int y2 = packetValue5.toInt();

    int i = x1;
    while (y1 < y2) {
      while (i < x2) {
        PANEL.drawPixel(i, y1, BLACK);
        i++;
      }
      y1++;
      i = x1;
    }
  }

  return -1;
}

void printAlive() {
  delay(50);
  AliveN = AliveN + ",";
  AliveN = AliveN + "E";
  AliveN = AliveN + "N";
  AliveN = AliveN + "D";
  AliveN = AliveN + "\0";

  server->println(AliveN);
  Serial.println(AliveN);
  AliveN = "START,ALIVE,";
}

void HeartBeat() {
  digitalWrite(HeartBeatLed, HIGH);
  delay(50);
  digitalWrite(HeartBeatLed, LOW);
  delay(50);
}

void setup() {
  Serial.begin(115200);
  EEPROM.begin(64);
  PANEL.init();

  // Boot splash - show the logo for 3 seconds, then clear before Ethernet/panel setup continues.
  PANEL.drawRGBBitmap(0, 0, artistic, 64, 64);
  PANEL.swapBuffers(true);
  delay(3000);
  PANEL.clearScreen(true);

  // Pulse the W5500's RSTn line low->high before talking to it over SPI.
  // Without this the chip can power up in a bad state and never answer
  // ARP/ping even though the SPI wiring itself is correct.
  pinMode(ETHERNET_RST_PIN, OUTPUT);
  digitalWrite(ETHERNET_RST_PIN, LOW);
  delay(5);
  digitalWrite(ETHERNET_RST_PIN, HIGH);
  delay(150);

  Ethernet.init(ETHERNET_SS_PIN);

  Serial.print("PORT:");
  int port = SERVER_PORT;
  if (EEPROM.read(5) < 254) {
    port = EEPROM.read(5);
  }
  Serial.println(port);
  server = new EthernetServer(port);

  if (EEPROM.read(0) != 255 && EEPROM.read(1) != 255 && EEPROM.read(2) != 255 && EEPROM.read(3) != 255) {
    IPAddress SERVER_IP(EEPROM.read(0), EEPROM.read(1), EEPROM.read(2), EEPROM.read(3));
    Ethernet.begin(SERVER_MAC, SERVER_IP);
  } else {
    IPAddress SERVER_IP(ip_array[0], ip_array[1], ip_array[2], ip_array[3]);
    Ethernet.begin(SERVER_MAC, SERVER_IP);
  }
  server->begin();

  // W5500 SPI wiring uses the RP2040's default SPI0 pins: MISO=16, SCK=18,
  // MOSI=19, CS/SS=17 (ETHERNET_SS_PIN in config.h). If ping still fails,
  // one of these two messages tells you whether it's a wiring/chip problem
  // or just a cable/link problem.
  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    Serial.println("ETHERNET: W5500 not detected - check SPI wiring (MISO=16, SCK=18, MOSI=19, CS=17) and module power");
  } else if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println("ETHERNET: W5500 found but link is OFF - check the Ethernet cable/switch port");
  } else {
    Serial.println("ETHERNET: link is up");
  }

  Serial.print("My IP:");
  server->println(Ethernet.localIP());
  Serial.println(Ethernet.localIP());

  pinMode(HeartBeatLed, OUTPUT);
  pinMode(HARDRST, INPUT_PULLUP);

  PANEL.clearScreen(true);
}


void loop() {
  HeartBeat();
  //commented by NC - start
  String str = getMessageEthernet();
  if (str != "") {
    server->println(str);
    setClock(0, 0, 0);  // reset the "time since last message" counter
    parseCommand(str);
  }

  drawClock(false);
  checkHardReset();
}
