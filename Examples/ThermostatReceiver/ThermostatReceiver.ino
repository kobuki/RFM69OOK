/*
Receiver for 868 MHz OOK room thermostats sending 40-bit pulse-width frames
(seen from Computherm Q7RF thermostats), using the RFM69 in packet mode.

Signal (one burst, about 390 ms, sent on every state change and repeated every 8 minutes):
  preamble  about 44 pulses of 220 us high / 220 us low
  4 frames, each:
    sync    2000 us high, 2000 us low
    40 bits 0 = 400 us high + 800 us low, 1 = 800 us high + 400 us low (1200 us per bit)
    the last bit's low part is about 500 us longer
  postamble short pulses

Frame: ID (2 bytes), 0x80, command, check byte (XOR of the first four bytes).

The radio samples the signal in 200 us chips (5000 bps). Its sync word detector finds the
first frame's sync (10 chips high, then low); the sketch reads the rest of the burst from the
FIFO and decodes every frame from the high/low run lengths. Only DIO0-free polling over SPI
is used, no interrupt pin.

Output lines (115200 baud):
  F <ms> <frame hex> <state> <copies> <rssi>
                                   one line per distinct valid frame in a burst: board time (millis)
                                   at the burst's sync, frame, ON (command 0x80), OFF (0x00) or ?,
                                   copies received, RSSI (dBm): median of up to 5 reads taken while the
                                   carrier is on; 0 if none was taken
  H <ms> <syncs> <frames> <bad>    heartbeat every 60 s: board time (millis), counters since start
  # ...                            banner, settings and command replies
  E ..., R ...                     decoder detail and raw chips in verbose mode
  S <run>:<rssi> ...               verbose 3, after each burst: every RSSI read with the high run
                                   (chips) it was taken in

LED (D9 on Moteinos): once per burst, a long flash for ON, a short one for OFF and a medium
one for any other command.

Commands (end with CR or LF; settings take effect at once, e saves them to EEPROM):
  i<hex>  own thermostat ID, 4 hex digits (e.g. i6C83); 0 = none
  l<0|1>  LED flashes for 0 all IDs, 1 the own ID only
  s<0|1>  F lines for 0 all IDs, 1 the own ID only
  x<raw>  RSSI threshold, raw (200 = -100 dBm); lower signals are ignored
  f<Hz>   frequency correction in Hz, added to the nominal frequency (e.g. f-7500)
  o<dB>   OOK fixed threshold floor (REG_OOKFIX)
  v<n>    verbose: 0 off, 1 decoder detail, 2 also raw chips in hex, 3 also RSSI reads (not saved)
  e       save settings to EEPROM
  d       load the defaults (not saved)
  r       reset
  ?       show settings
*/

#include <RFM69OOK.h>
#include <SPI.h>
#include <RFM69OOKregisters.h>
#include <EEPROM.h>
#include <avr/wdt.h>

#define VERSION        "v2026121004"
#define FREQ_HZ        868291000UL  // nominal carrier
#define BITRATE        5000         // 200 us chips
#define CHIP_SYNC_H    8            // a high run at least this long is a sync
#define CHIP_SYNC_L    7            // and the low run after it at least this long
#define CHIP_IDLE      25           // a low run this long ends the burst (5 ms)
#define CHIP_MAX       4000         // hard limit for one burst (800 ms)
#define CHIP_NOFRAME   300          // give up when no frame has started for this long (a frame is ~263 chips)
#define HEARTBEAT_MS   60000UL
#define RSSI_SAMPLES   5            // RSSI reads per burst, median reported
#define RSSI_DIAG      24           // reads kept per burst for the S line (verbose 3)
#define MAX_DISTINCT   4            // distinct valid frames kept per burst
#define LED            9            // Moteinos have the LED on D9; -1 for none
#define LED_OFF_MS     80           // flash for an OFF frame
#define LED_ON_MS      800          // flash for an ON frame
#define LED_OTHER_MS   300          // flash for any other command
#define CMD_OFF        0x00
#define CMD_ON         0x80
#define CFG_MAGIC      0x5453       // change when Config changes

// Access to the protected setMode() of the library
class PacketRadio : public RFM69OOK {
  public:
    void rx() { setMode(RF69OOK_MODE_RX); }
    void standby() { setMode(RF69OOK_MODE_STANDBY); }
};

PacketRadio radio;

struct Config {
  uint16_t magic;
  uint16_t ownId;       // own thermostat ID, 0 = none
  byte ledOwn;          // LED for 0 all IDs, 1 own ID only
  byte logOwn;          // F lines for 0 all IDs, 1 own ID only
  int32_t freqCorr;     // Hz
  byte ookFix;          // dB
  byte rssiThresh;      // raw, -dBm * 2
} cfg;

byte verbose = 0;

// burst decoder state
byte level;             // level of the current run
uint16_t run;           // length of the current run in chips
byte lastH;             // length of the previous high run (capped at 255)
bool inFrame;
byte nbits;
byte frame[5];
uint16_t chips;         // chips read in this burst
uint16_t lastStart;     // chip count at the last frame start or end
int8_t burstRssi;
int8_t rssiSample[RSSI_SAMPLES];
byte nRssi;
byte diagRun[RSSI_DIAG];
int8_t diagRssi[RSSI_DIAG];
byte nDiag;
uint32_t burstMs;       // millis() at the burst's sync

byte distinct[MAX_DISTINCT][5];
byte copies[MAX_DISTINCT];
byte ndistinct;

// counters
uint32_t nSyncs = 0, nFrames = 0, nBad = 0;
uint32_t lastBeat = 0;

uint32_t ledStart = 0;
uint16_t ledMs = 0;

char cmd[16];
byte cmdLen = 0;

void setup() {
  MCUSR = 0;
  wdt_disable();        // after an r reset
  Serial.begin(115200);
  if (LED >= 0) pinMode(LED, OUTPUT);
  EEPROM.get(0, cfg);
  bool loaded = cfg.magic == CFG_MAGIC;
  if (!loaded) setDefaults();
  radio.initialize();
  configure();
  Serial.print(F("# ThermostatReceiver " VERSION));
  Serial.println(loaded ? F(" settings from EEPROM") : F(" default settings"));
  showSettings();
  startRx();
}

void loop() {
  pollRadio();
  readCommands();
  if (ledMs && millis() - ledStart >= ledMs) {
    digitalWrite(LED, LOW);
    ledMs = 0;
  }
  if (millis() - lastBeat >= HEARTBEAT_MS) {
    lastBeat += HEARTBEAT_MS;
    Serial.print(F("H "));
    Serial.print(millis());
    Serial.print(' ');
    Serial.print(nSyncs);
    Serial.print(' ');
    Serial.print(nFrames);
    Serial.print(' ');
    Serial.println(nBad);
  }
}

void setDefaults() {
  cfg.magic = CFG_MAGIC;
  cfg.ownId = 0;
  cfg.ledOwn = 0;
  cfg.logOwn = 0;
  cfg.freqCorr = 0;
  cfg.ookFix = 6;
  cfg.rssiThresh = 200;
}

void configure() {
  radio.standby();
  radio.writeReg(REG_DATAMODUL, RF_DATAMODUL_DATAMODE_PACKET | RF_DATAMODUL_MODULATIONTYPE_OOK | RF_DATAMODUL_MODULATIONSHAPING_00);
  radio.setBitrate(BITRATE);
  radio.writeReg(REG_RXBW, RF_RXBW_DCCFREQ_010 | RF_RXBW_MANT_16 | RF_RXBW_EXP_2); // 62.5 kHz in OOK
  radio.writeReg(REG_OOKPEAK, RF_OOKPEAK_THRESHTYPE_PEAK | RF_OOKPEAK_PEAKTHRESHSTEP_000 | RF_OOKPEAK_PEAKTHRESHDEC_000);
  radio.writeReg(REG_OOKFIX, cfg.ookFix);
  radio.writeReg(REG_RSSITHRESH, cfg.rssiThresh);
  // sync: last 8 of the 10 high chips, 2 high + 6 low chips; one chip error allowed
  // (a sync word byte must not be 0x00, so it can't be all low chips)
  radio.writeReg(REG_SYNCCONFIG, RF_SYNC_ON | RF_SYNC_FIFOFILL_AUTO | RF_SYNC_SIZE_2 | RF_SYNC_TOL_1);
  radio.writeReg(REG_SYNCVALUE1, 0xFF);
  radio.writeReg(REG_SYNCVALUE2, 0xC0);
  // fixed format with length 0 = unlimited: the FIFO keeps filling until RX is restarted
  radio.writeReg(REG_PACKETCONFIG1, RF_PACKET1_FORMAT_FIXED | RF_PACKET1_DCFREE_OFF | RF_PACKET1_CRC_OFF | RF_PACKET1_ADRSFILTERING_OFF);
  radio.writeReg(REG_PAYLOADLENGTH, 0);
  radio.writeReg(REG_PACKETCONFIG2, RF_PACKET2_AUTORXRESTART_OFF);
  radio.setFrequency(FREQ_HZ + cfg.freqCorr);
}

// Clear the FIFO and start looking for the next sync
void startRx() {
  // restart first (the FIFO then stops filling until the next sync), then clear the FIFO
  radio.writeReg(REG_PACKETCONFIG2, radio.readReg(REG_PACKETCONFIG2) | RF_PACKET2_RXRESTART);
  radio.rx();
  radio.writeReg(REG_IRQFLAGS2, RF_IRQFLAGS2_FIFOOVERRUN); // clears the FIFO
  chips = 0;
  nRssi = 0;
  nDiag = 0;
  ndistinct = 0;
}

void pollRadio() {
  if (chips == 0) {
    if (!(radio.readReg(REG_IRQFLAGS1) & RF_IRQFLAGS1_SYNCADDRESSMATCH)) return;
    // sync found: we are 6 chips into the low part of a frame sync
    burstMs = millis();
    nSyncs++;
    level = 0;
    run = 6;
    lastH = 10;
    inFrame = false;
    chips = 6;
    lastStart = 0;
    if (verbose >= 2) Serial.print(F("R "));
  }
  while (radio.readReg(REG_IRQFLAGS2) & RF_IRQFLAGS2_FIFONOTEMPTY) {
    byte b = radio.readReg(REG_FIFO);
    if (verbose >= 2) {
      if (b < 0x10) Serial.print('0');
      Serial.print(b, HEX);
    }
    for (byte m = 0x80; m; m >>= 1) {
      if (chip(b & m ? 1 : 0)) {
        endBurst();
        return;
      }
    }
    // RSSI: read only while the carrier is surely on. The FIFO lags the air by about a chip, so the
    // high run seen at a FIFO byte end needs 2 more chips of carrier: 3 chips into a 1 bit (4 chips
    // high) or 5..8 into a sync (10 chips high). Reads at the end of a high run caught the carrier
    // going off. A read weaker than the RSSI threshold is dropped. Verbose 3 also reads in high
    // runs of 3..12 chips and lists every read in an S line.
    if (level == 1 && run >= 3 && run <= 12) {
      bool use = (run == 3 || (run >= 5 && run <= 8)) && nRssi < RSSI_SAMPLES;
      bool diag = verbose >= 3 && nDiag < RSSI_DIAG;
      if ((use || diag) && !(radio.readReg(REG_IRQFLAGS2) & RF_IRQFLAGS2_FIFONOTEMPTY)) {
        int8_t r = radio.readRSSI();
        if (diag) {
          diagRun[nDiag] = run;
          diagRssi[nDiag++] = r;
        }
        if (use && r < 0 && r >= -(int16_t)(cfg.rssiThresh / 2)) rssiSample[nRssi++] = r;
      }
    }
  }
}

// Feed one chip; returns true when the burst is over
bool chip(byte c) {
  chips++;
  if (!inFrame && chips - lastStart > CHIP_NOFRAME) return true; // false sync, noise or the postamble
  if (c == level) {
    if (run < 0xFFFF) run++;
    if (level == 0 && run >= CHIP_IDLE) return true;
    return chips >= CHIP_MAX;
  }
  // a run ended
  if (level == 1) {
    highEnded(run);
  } else {
    lowEnded(run);
  }
  level = c;
  run = 1;
  return chips >= CHIP_MAX;
}

void highEnded(uint16_t h) {
  lastH = h > 255 ? 255 : h;
  // the 40th bit is decided from its high part alone: its low part is longer
  if (inFrame && nbits == 39) {
    if (h <= 2) addBit(0);
    else if (h >= 4 && h <= 5) addBit(1);
    else badFrame(F("last"), h, 0);
  }
}

void lowEnded(uint16_t l) {
  if (lastH >= CHIP_SYNC_H) {
    if (l >= CHIP_SYNC_L) {
      if (inFrame) badFrame(F("cut"), lastH, l);
      inFrame = true;
      lastStart = chips;
      nbits = 0;
      memset(frame, 0, sizeof(frame));
    } else if (inFrame) {
      badFrame(F("sync"), lastH, l);
    }
    return;
  }
  if (!inFrame) return;
  byte h = lastH;
  // a bit is 6 chips: 2 high + 4 low (0) or 4 high + 2 low (1)
  if (h + l >= 5 && h + l <= 7 && h != l) {
    addBit(h > l ? 1 : 0);
  } else {
    badFrame(F("bit"), h, l);
  }
}

void addBit(byte v) {
  if (v) frame[nbits >> 3] |= 0x80 >> (nbits & 7);
  if (++nbits < 40) return;
  inFrame = false;
  lastStart = chips;
  byte x = frame[0] ^ frame[1] ^ frame[2] ^ frame[3];
  if (x != frame[4]) {
    badFrame(F("check"), x, frame[4]);
    return;
  }
  nFrames++;
  for (byte i = 0; i < ndistinct; i++) {
    if (memcmp(distinct[i], frame, 5) == 0) {
      copies[i]++;
      return;
    }
  }
  if (ndistinct < MAX_DISTINCT) {
    memcpy(distinct[ndistinct], frame, 5);
    copies[ndistinct++] = 1;
  }
}

void badFrame(const __FlashStringHelper *why, uint16_t a, uint16_t b) {
  inFrame = false;
  nBad++;
  if (verbose < 1) return;
  if (verbose >= 2) Serial.println();
  Serial.print(F("E "));
  Serial.print(why);
  Serial.print(F(" bit "));
  Serial.print(nbits);
  Serial.print(' ');
  Serial.print(a);
  Serial.print(' ');
  Serial.println(b);
}

// Median of the burst's RSSI reads (of an even count the mean of the middle two); 0 if none
int8_t medianRssi() {
  int8_t *a = rssiSample;
  if (nRssi == 0) return 0;
  for (uint8_t i = 1; i < nRssi; i++)   // insertion sort, at most RSSI_SAMPLES values
    for (uint8_t j = i; j > 0 && a[j - 1] > a[j]; j--) {
      int8_t t = a[j];
      a[j] = a[j - 1];
      a[j - 1] = t;
    }
  uint8_t m = nRssi / 2;
  return nRssi & 1 ? a[m] : (a[m - 1] + a[m]) / 2;
}

void endBurst() {
  if (verbose >= 2) Serial.println();
  burstRssi = medianRssi();
  if (inFrame) badFrame(F("end"), nbits, 0);
  for (byte i = 0; i < ndistinct; i++) {
    uint16_t id = (uint16_t)distinct[i][0] << 8 | distinct[i][1];
    bool own = cfg.ownId != 0 && id == cfg.ownId;
    if (LED >= 0 && (!cfg.ledOwn || own)) {
      digitalWrite(LED, HIGH);
      ledStart = millis();
      ledMs = distinct[i][3] == CMD_ON ? LED_ON_MS : distinct[i][3] == CMD_OFF ? LED_OFF_MS : LED_OTHER_MS;
    }
    if (cfg.logOwn && !own) continue;
    Serial.print(F("F "));
    Serial.print(burstMs);
    Serial.print(' ');
    for (byte k = 0; k < 5; k++) {
      if (distinct[i][k] < 0x10) Serial.print('0');
      Serial.print(distinct[i][k], HEX);
    }
    Serial.print(distinct[i][3] == CMD_ON ? F(" ON ") : distinct[i][3] == CMD_OFF ? F(" OFF ") : F(" ? "));
    Serial.print(copies[i]);
    Serial.print(' ');
    Serial.println(burstRssi);
  }
  if (verbose >= 3 && nDiag > 0) {
    Serial.print(F("S"));
    for (byte i = 0; i < nDiag; i++) {
      Serial.print(' ');
      Serial.print(diagRun[i]);
      Serial.print(':');
      Serial.print(diagRssi[i]);
    }
    Serial.println();
  }
  if (ndistinct == 0 && verbose >= 1) {
    Serial.print(F("E nothing "));
    Serial.print(chips);
    Serial.print(' ');
    Serial.println(burstRssi);
  }
  startRx();
}

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      cmd[cmdLen] = 0;
      if (cmdLen) runCommand();
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmd) - 1) {
      cmd[cmdLen++] = c;
    }
  }
}

void runCommand() {
  char *a = cmd + 1;
  bool num = isdigit(a[0]) || (a[0] == '-' && isdigit(a[1]));
  int32_t v = atol(a);
  switch (cmd[0]) {
    case 'i': {
      char *end;
      uint32_t id = strtoul(a, &end, 16);
      if (end == a || *end || id > 0xFFFF) break;
      cfg.ownId = id;
      showSettings();
      return;
    }
    case 'l':
    case 's':
      if (!num || v < 0 || v > 1) break;
      if (cmd[0] == 'l') cfg.ledOwn = v; else cfg.logOwn = v;
      showSettings();
      return;
    case 'f':
      if (!num || v < -100000 || v > 100000) break;
      cfg.freqCorr = v;
      restartRadio();
      return;
    case 'x':
      if (!num || v < 100 || v > 255) break;
      cfg.rssiThresh = v;
      restartRadio();
      return;
    case 'o':
      if (!num || v < 0 || v > 255) break;
      cfg.ookFix = v;
      restartRadio();
      return;
    case 'v':
      if (!num || v < 0 || v > 3) break;
      verbose = v;
      showSettings();
      return;
    case 'e':
      EEPROM.put(0, cfg);
      Serial.println(F("# OK saved"));
      return;
    case 'd':
      setDefaults();
      restartRadio();
      return;
    case 'r':
      Serial.println(F("# OK resetting"));
      Serial.flush();
      wdt_enable(WDTO_15MS);
      for (;;) {}
    case '?':
      showSettings();
      return;
  }
  Serial.println(F("# ERR bad command"));
}

void restartRadio() {
  configure();
  startRx();
  showSettings();
}

// # OK i6C83 l1 s0 x200 f0 o6 v0 (868291000 Hz)
void showSettings() {
  Serial.print(F("# OK i"));
  char id[5];
  sprintf(id, "%04X", cfg.ownId);
  Serial.print(id);
  Serial.print(F(" l"));
  Serial.print(cfg.ledOwn);
  Serial.print(F(" s"));
  Serial.print(cfg.logOwn);
  Serial.print(F(" x"));
  Serial.print(cfg.rssiThresh);
  Serial.print(F(" f"));
  Serial.print(cfg.freqCorr);
  Serial.print(F(" o"));
  Serial.print(cfg.ookFix);
  Serial.print(F(" v"));
  Serial.print(verbose);
  Serial.print(F(" ("));
  Serial.print(FREQ_HZ + cfg.freqCorr);
  Serial.println(F(" Hz)"));
}
