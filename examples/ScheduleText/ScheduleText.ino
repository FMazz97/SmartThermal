/*
 * SmartThermal - ScheduleText
 *
 * Edit the weekly program as text from the Serial Monitor (115200, newline ending).
 * This is what a remote front-end (Telegram bot, MQTT, web page) would do: forward
 * the text lines to parseLine() and show printProgram().
 *
 *   L Comfort 21.0                       create or modify a level
 *   D Mon-Fri 06:30=Comfort 22:30=Eco    replace days (Mon..Sun, 1..7, ranges, lists, All)
 *   D Sat -                              clear a day
 *   ?                                    print the program
 *   !                                    print the binary program size and CRC
 *
 * The program can be saved with getProgram() (EEPROM, NVS, file) and restored with
 * setProgram(): the CRC protects it.
 */
#include <Arduino.h>
#include <SmartThermal.h>

SmartThermal room;

static void printLine(const char* line) {
  Serial.println(line);
}

static const char* errName(SMART_THERMAL_Err e) {
  switch (e) {
    case SMART_THERMAL_OK: return "OK";
    case SMART_THERMAL_ERR_LEVEL: return "unknown or invalid level";
    case SMART_THERMAL_ERR_TEMP_RANGE: return "temperature out of 5..30";
    case SMART_THERMAL_ERR_ORDER: return "duplicated time";
    case SMART_THERMAL_ERR_COUNT: return "too many levels or points";
    case SMART_THERMAL_ERR_SYNTAX: return "syntax";
    default: return "error";
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }
  room.begin();
  room.parseLine("L Comfort 21.0");
  room.parseLine("L Eco 17.0");
  room.parseLine("D All 07:00=Comfort 22:30=Eco");
  Serial.println(F("SmartThermal program editor. Type a line, '?' to print."));
  room.printProgram(printLine);
}

void loop() {
  static char buf[160];
  static uint8_t len = 0;
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c != '\n') {
      if (len + 1U < sizeof(buf)) buf[len++] = c;
      continue;
    }
    buf[len] = '\0';
    len = 0;
    if (strcmp(buf, "?") == 0) {
      room.printProgram(printLine);
    } else if (strcmp(buf, "!") == 0) {
      SMART_THERMAL_Program p;
      room.getProgram(&p);
      Serial.print(F("program "));
      Serial.print(static_cast<unsigned>(sizeof(p)));
      Serial.print(F(" bytes, crc 0x"));
      Serial.println(p.crc, HEX);
    } else {
      uint8_t col = 0;
      SMART_THERMAL_Err e = room.parseLine(buf, &col);
      if (e == SMART_THERMAL_OK) {
        Serial.println(F("ok"));
      } else {
        Serial.println(buf);
        for (uint8_t i = 0; i < col; i++) Serial.print(' ');
        Serial.print(F("^ "));
        Serial.println(errName(e));
      }
    }
  }
}
