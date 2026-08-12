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

// EEPROM layout - dedicated configured-flags instead of reusing data-byte values
// (255, or <254) as "unset" sentinels, which collided with legitimate IP octets/ports.
#define EEPROM_ADDR_IP0 0
#define EEPROM_ADDR_IP1 1
#define EEPROM_ADDR_IP2 2
#define EEPROM_ADDR_IP3 3
#define EEPROM_ADDR_IP_FLAG 4
#define EEPROM_ADDR_PORT_LO 5
#define EEPROM_ADDR_PORT_HI 6
#define EEPROM_ADDR_PORT_FLAG 7
#define EEPROM_FLAG_SET 0xA5

EthernetClient client;
// Constructed in setup() once the EEPROM-stored port (if any) is known -
// EthernetServer's listen port can only be set at construction time, and a
// global object here would be built before EEPROM.begin()/EEPROM.read() can
// run, which is why the SETS command never actually changed the port before.
EthernetServer* server = nullptr;

// Bottom-right connection timer - NOT wall-clock time (there's no way to
// fetch real time automatically here: the RP2040 has no RTC, and a raw ping
// can't be seen by our code at all - the W5500 answers ICMP in hardware,
// invisible to the sketch). It starts at 00:00:00 the moment a client IP is
// first seen (or a *different* client IP starts talking to it), then just
// free-runs upward - it does NOT reset on every message from the SAME
// client, so it reads as a continuously-counting "connected for" timer
// rather than a "time since last message" counter.
bool connTimerSynced = false;
uint8_t connTimerBaseH = 0, connTimerBaseM = 0, connTimerBaseS = 0;
unsigned long connTimerBaseMillis = 0;
int8_t connTimerLastDrawnSecond = -1;
IPAddress lastClientIP(0, 0, 0, 0);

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
int parseCommand(String str);
void writeToDisplay();
void clearDisplay(int x1, int y1, int x2, int y2);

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

void setConnTimer(int h, int m, int s) {
  connTimerBaseH = h;
  connTimerBaseM = m;
  connTimerBaseS = s;
  connTimerBaseMillis = millis();
  connTimerSynced = true;
  connTimerLastDrawnSecond = -1;  // force an immediate redraw
}

// Draws HH:MM:SS in the bottom-right corner. Cheap to call every loop() -
// it only actually redraws when the second has changed (or force=true,
// used right after something else has cleared the screen).
void drawConnTimer(bool force) {
  if (!connTimerSynced) return;

  unsigned long elapsedSec = (millis() - connTimerBaseMillis) / 1000;
  unsigned long total = (unsigned long)connTimerBaseH * 3600UL + connTimerBaseM * 60UL + connTimerBaseS + elapsedSec;
  total %= 86400UL;
  int h = total / 3600UL;
  int m = (total % 3600UL) / 60UL;
  int s = total % 60UL;

  if (!force && s == connTimerLastDrawnSecond) return;
  connTimerLastDrawnSecond = s;

  char buf[9];
  sprintf(buf, "%02d:%02d:%02d", h, m, s);

  PANEL.selectFont(&fontStatus, 0);
  int w = PANEL.stringWidth(buf);
  int x = PANEL.width() - w;
  if (x < 0) x = 0;
  int y = PANEL.height() - fontStatus.get_height();
  PANEL.setTextColor(WHITE, BLACK);
  PANEL.drawStringX(x, y, buf, WHITE, 0);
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
  size_t copyLen = text.length();
  if (copyLen > sizeof(buf) - 1) copyLen = sizeof(buf) - 1;  // clamp - text.length()+1 used to overflow buf for messages >=100 chars
  text.toCharArray(buf, copyLen + 1);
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

  // Sized for the 128x96 (4x3) panel - big enough to read the speed at a
  // glance while still leaving headroom above for the status line and
  // below for the bottom-right connection timer.
  DMD_Standard_Font* speedFont = &font21;   // FONT48
  DMD_Standard_Font* statusFont = &font7;   // FONT20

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

  PANEL.selectFont(statusFont, 0);
  int statusWidth = PANEL.stringWidth(status);

  // Status pinned to the top-middle, independent of the speed number below.
  int statusX = (PANEL.width() - statusWidth) / 2;
  if (statusX < 0) statusX = 0;
  int statusY = 2;

  // Speed number vertically AND horizontally centred in the full panel.
  int numX = (PANEL.width() - textWidth) / 2;
  if (numX < 0) numX = 0;
  int numY = (PANEL.height() - textHeight) / 2;
  if (numY < 0) numY = 0;

  PANEL.selectFont(speedFont, 0);
  PANEL.setTextColor(numberColour, BLACK);
  PANEL.drawStringX(numX, numY, sp, numberColour, 0);

  PANEL.selectFont(statusFont, 0);
  PANEL.setTextColor(statusColour, BLACK);
  PANEL.drawStringX(statusX, statusY, status, statusColour, 0);

  drawConnTimer(true);  // redraw it now - clearScreen() above just erased it

  PANEL.swapBuffers(true);
}

void checkHardReset() {
  // st_time used to be set once (at the static's first initialization near
  // boot) and never re-armed, so 10s after boot ANY momentary LOW glitch on
  // HARDRST (bounce/noise, not an actual held button) wiped the EEPROM
  // config. Now the LOW-since timestamp restarts every time the pin goes
  // HIGH, so a genuine unbroken 10s hold is required, and it fires only once
  // per hold (won't re-erase every loop() for as long as the button stays down).
  static unsigned long lowSince = 0;
  static bool wasLow = false;
  static bool triggered = false;

  bool isLow = (digitalRead(HARDRST) == LOW);

  if (!isLow) {
    wasLow = false;
    triggered = false;
    return;
  }

  if (!wasLow) {
    wasLow = true;
    lowSince = millis();
    return;
  }

  if (triggered) return;

  if (millis() - lowSince > 10000) {
    triggered = true;
    // Clear the configured-flags (not the data bytes) so setup() falls back
    // to ip_array/SERVER_PORT from config.h.
    EEPROM.write(EEPROM_ADDR_IP_FLAG, 0xFF);
    EEPROM.commit();
    EEPROM.write(EEPROM_ADDR_PORT_FLAG, 0xFF);
    EEPROM.commit();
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
  if (!client) return "";

  // A single client.available() snapshot can catch only part of a message
  // if the sender's write landed across more than one TCP segment. Keep
  // draining for a short settling window after the last byte instead of
  // stopping the instant the buffer momentarily looks empty - this waits
  // out same-message segments without requiring the sender to add a
  // delimiter (the wire format stays unchanged).
  unsigned long lastByteMillis = millis();
  while (len < sizeof(buf) - 1) {
    if (client.available() > 0) {
      buf[len++] = client.read();
      lastByteMillis = millis();
    } else if (millis() - lastByteMillis > 5) {
      break;
    }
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

    EEPROM.write(EEPROM_ADDR_IP0, secondValue1.toInt());
    EEPROM.write(EEPROM_ADDR_IP1, thirdValue1.toInt());
    EEPROM.write(EEPROM_ADDR_IP2, fourthValue1.toInt());
    EEPROM.write(EEPROM_ADDR_IP3, fifthValue1.toInt());
    EEPROM.write(EEPROM_ADDR_IP_FLAG, EEPROM_FLAG_SET);  // dedicated flag - an IP octet legitimately being 255 no longer looks "unset"
    EEPROM.commit();

  } else if (firstValue == "SETS") {
    // SETS,<port> - stores the TCP listen port in EEPROM, applied after reboot
    if (commaIndex1 == -1) return -1;
    String secondValue1 = str.substring(commaIndex1 + 1);
    long portVal = secondValue1.toInt();
    if (portVal < 0) portVal = 0;
    if (portVal > 65535) portVal = 65535;
    EEPROM.write(EEPROM_ADDR_PORT_LO, portVal & 0xFF);        // port stored as 2 bytes - a single byte can't hold ports above 255 (e.g. the sketch's own default of 1000)
    EEPROM.write(EEPROM_ADDR_PORT_HI, (portVal >> 8) & 0xFF);
    EEPROM.write(EEPROM_ADDR_PORT_FLAG, EEPROM_FLAG_SET);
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
    if (vehicle_speed > 9999) vehicle_speed = 9999;    // clamp - sprintf target is char sp[10], unclamped network input could overflow it
    if (vehicle_speed < -999) vehicle_speed = -999;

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

    clearDisplay(x1, y1, x2, y2);
  }

  return -1;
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
  PANEL.drawRGBBitmap(0, 0, artistic, 128, 96);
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
  if (EEPROM.read(EEPROM_ADDR_PORT_FLAG) == EEPROM_FLAG_SET) {
    port = EEPROM.read(EEPROM_ADDR_PORT_LO) | (EEPROM.read(EEPROM_ADDR_PORT_HI) << 8);
  }
  Serial.println(port);
  server = new EthernetServer(port);

  if (EEPROM.read(EEPROM_ADDR_IP_FLAG) == EEPROM_FLAG_SET) {
    IPAddress SERVER_IP(EEPROM.read(EEPROM_ADDR_IP0), EEPROM.read(EEPROM_ADDR_IP1), EEPROM.read(EEPROM_ADDR_IP2), EEPROM.read(EEPROM_ADDR_IP3));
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
    // Start (or restart) the connection timer only when a *new* client IP
    // shows up - repeated traffic from the same client just lets it keep
    // counting up instead of resetting back to 00:00:00 every message.
    IPAddress currentClientIP = client.remoteIP();
    if (!connTimerSynced || currentClientIP != lastClientIP) {
      setConnTimer(0, 0, 0);
      lastClientIP = currentClientIP;
    }

    server->println(str);
    parseCommand(str);
  }

  drawConnTimer(false);
  checkHardReset();
}
