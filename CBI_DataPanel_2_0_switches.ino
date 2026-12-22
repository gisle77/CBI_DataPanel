#include <LedControl.h>
#include <EEPROM.h> 
#ifdef __AVR__
#include <avr/boot.h>
#endif

//////////////////////////////////////////////////////////
// 10/21/2026 - Merged with the separate v2.7.4 / v2.8.0 line (v2.8.1):
//              - WDP device announce as "CBI DataPanel 2.0" every 25-30 s (not silenced by REPLIES:OFF);
//                random generator seeded from A7, so the animation differs at each power-up
//              - Battery input defined as A0 instead of 0 (pinMode(0) meant D0, the RX pin)
//              - Battery LEDs: read every 250 ms, averaged, 0.2 V hysteresis so they no longer flicker near a threshold
//              - Standby patterns fixed for the 6-LED rows: yellow/green checkerboard and white closing dots
//                no longer use the missing column 6
//              - Serial command buffer 24 -> 32 characters: long set commands with ranges
//                (setBOTTOMLEDSPEED:100-400) were rejected as "line too long"
//              - Wrong and outdated comments corrected (chain order, divider voltage, r1 cause, ...)
// 10/21/2026 - SHORT also turns both panels on if they were off, like the four modes; the D4/D2 switches still win (v2.7.3)
// 10/21/2026 - Choosing a mode also turns both panels on if they were off (a running SHORT is cancelled); the D4/D2 switches still win (v2.7.2)
// 10/21/2026 - Mode commands also work without the MODE: prefix (STANDBY, ACTIVE, FOCUS, DEFAULT) (v2.7.1)
// 10/19/2026 - New SHORT effect (EMP hit, 8.5 s, no time argument); Standby: blue dots close in then wait 1-45 s, bargraph = bottom green LED only; Focus speeds slower; CBI default speed 100 ms (v2.7.0)
// 10/19/2026 - Fixed SHORT effect LED columns (the masks used the wrong bit order; columns 0-2 on the CBI and column 0 on the DPL never lit) (v2.6.1)
// 10/19/2026 - Modes: MODE:STANDBY / ACTIVE / FOCUS / DEFAULT, new slow Standby pattern, Mode line in INFO (v2.6.0)
// 10/19/2026 - Replies are ON by default again (WCB broadcast was the cause of the flashing); REPLIES:OFF still available and saved (v2.5.1)
// 10/19/2026 - REBOOT command restarts the board (v2.5.0)
// 10/19/2026 - Red threshold 20.46 V = minimum 19.52 V + 10% of the 19.52-28.93 V range (v2.4.6)
// 10/19/2026 - Battery monitor thresholds from pack range 19.52-28.93 V: LEDs 25.5 / 23.5 / 21.5 (min + 10% reserve) (v2.4.5)
// 10/19/2026 - Battery monitor: 29 V settings are the default (R2 8.2k), 12 V settings kept commented (v2.4.4)
// 10/19/2026 - VERSION command removed (INFO shows the version) (v2.4.3)
// 10/19/2026 - Plain REPLIES query removed; only REPLIES:ON / REPLIES:OFF remain (v2.4.2)
// 10/19/2026 - REPLIES:ON / REPLIES:OFF command, replies default to OFF; the setting is saved in EEPROM (v2.4.1)
// 10/18/2026 - Speed range now 20 to 60000 ms (was 1 to 65535); blue low end 20 (v2.3.0)
// 10/18/2026 - Signature read fixed: interrupts off, 2-digit hex, identity check (v2.2.10)
// 10/18/2026 - Number parsing builds x10 from additions (no multiply); SELFTEST command; trace compares both (v2.2.9)
// 10/18/2026 - Zero-register guard: detects and repairs a corrupted r1 (made number parsing fail on one board) (v2.2.8)
// 10/18/2026 - Number parser uses 16-bit arithmetic only; bad-number ERR adds a per-character trace (v2.2.7)
// 10/18/2026 - Number parser rewritten as one simple pass; bad-number ERR adds a debug line (v2.2.6)
// 10/18/2026 - "bad number" ERR also lists the received bytes in hex (v2.2.5)
// 10/18/2026 - ERR replies now say what was wrong and echo what was received (v2.2.4)
// 10/18/2026 - Blank line before the speed Names in SHOW COMMANDS (v2.2.3)
// 10/18/2026 - SHOW COMMANDS speeds order: temporary, saved, clear, reset (v2.2.2)
// 10/18/2026 - SHOW COMMANDS order: Info, Panel power, Speeds, Effects (v2.2.1)
// 10/17/2026 - SHOW COMMANDS lists every serial command (v2.2.0); INFO points to it
// 10/17/2026 - INFO layout: speeds as a table (now / saved), uptime as Nd HH:MM:SS, no pin list
// 10/17/2026 - Version banner at power-up plus INFO / VERSION serial commands (v2.1.0)
// 10/17/2026 - Pins set for the Pro Mini breakout (D=10,C=11,L=12, switches D4/D2); onboard LED (D13) blinks on each serial command
// 10/15/2026 - Random speed ranges (CBISPEED:40-120, setCBISPEED:40-120)
// 10/15/2026 - Temporary speed syntax documented as CBISPEED:80 to match setCBISPEED:80
// 10/15/2026 - Serial replies are now descriptive confirmations ("CBI turned on", "CBISPEED set to 80")
// 10/15/2026 - Short circuit effect (serial command SHORT)
// 10/15/2026 - Individual speeds can be saved to EEPROM (setCBISPEED:80 etc.)
// 10/15/2026 - Animation speeds can now be changed over serial (CBISPEED 40 etc.)
// 10/14/2026 - Added serial commands (CBION/CBIOFF/DPLON/DPLOFF/ALLON/ALLOFF/STATUS)
//              and D4 (CBI, RD jumper) / D2 (DPL, LD jumper) on/off switch support
// 5/31/2014 - Renamed to CBI_DataPanel_2_0 - VAShadow 
// 5/30/2014 - Added CBI Support - VAShadow 
//
// 
// 12/05/2013 - CuriousMarc DataPort sketch v1.0
// Alternate sketch for Michael's Erwin DataPort 
// with a more organic feel
// This is just a sketch for the data panel, and it assumes
// it is first in the chain.
// There is no code for the CBI yet (I don't have one!)
// so someone that has it should write that part...
// (CBI support was added in 2014 by VAShadow, see above; in this version the
//  CBI is first in the chain and the data panel second.)
//
///////////////////////////////////////////////////////////

// change this to match which Arduino pins you connect your panel to,
// which can be any 3 digital pins you have available. 
// Pinout for the Arduino Pro Mini breakout board (verified by continuity test): D=10, C=11, L=12
#define DATAIN_PIN 10 // D on the "PSI Rear | CBI -> DPL" header (was 13 / 2 in older versions)
#define CLOCK_PIN  11 // C on the header (was 12 / 4)
#define LOAD_PIN   12 // L on the header (was 11 / 8)

// ---- Panel on/off control -------------------------------------------------
// A panel is lit only if BOTH its serial state and its switch say "on".
//
// Hardware switches (comment out USE_SWITCHES if you have none wired):
// wired between the pin and GND, internal pull-up used.
//   Switch CLOSED (pin LOW)  = that panel's LEDs OFF
//   Switch OPEN   (pin HIGH) = that panel's LEDs ON  (also the state with nothing wired)
#define USE_SWITCHES
#define CBI_SWITCH_PIN 4   // D4 controls the CBI (RD jumper on the breakout board)
#define DPL_SWITCH_PIN 2   // D2 controls the DPL (LD jumper on the breakout board)
#define SWITCH_DEBOUNCE 25 // ms a reading must be stable before it is accepted

// ---- Serial activity LED ----------------------------------------------------
// The Pro Mini's onboard LED (D13) blinks briefly every time a serial command
// line is received (valid or not). Comment out ACTIVITY_LED to disable.
#define ACTIVITY_LED
#define ACTIVITY_LED_PIN 13   // onboard LED on the Arduino Pro Mini
#define ACTIVITY_BLINK_MS 80  // how long the LED stays on per command

// ---- Version (shown by the power-up banner, and INFO) --------------
#define FW_NAME    "CBI/DPL Data Panel"
#define FW_VERSION "2.8.1"       // bump this whenever you change the sketch
#define FW_DATE    "2026-10-21"
#define BOOT_INFO                // print the full INFO report at power-up / when the serial monitor resets the board
                                 // (comment out if the TX line feeds another device that should not see it)

// ---- WDP device announce ---------------------------------------------------
// Tells the WCB on the other end of TX what this board is (WCB 7.0.1 or later).
// Sent on Serial directly, NOT through Reply, so REPLIES:OFF does not silence it.
// Spec: https://github.com/greghulette/Wireless_Communication_Board-WCB/blob/main/docs/WDP_DEVICE_ANNOUNCE.md
#define WDP_TYPE "CBI DataPanel 2.0"   // 24 characters max; no " , or ]
unsigned long wdpNextMs = 0;

void wdpAnnounce()
{
  Serial.print(F("@WDP1 {\"type\":\""));
  Serial.print(F(WDP_TYPE));
  Serial.print(F("\",\"fw\":\""));
  Serial.print(F(FW_VERSION));
  Serial.println(F("\",\"caps\":[\"panel.data\"]}"));
}

void wdpTick()
{
  if ((long)(millis() - wdpNextMs) < 0) return;    // not time yet (rollover-safe)
  wdpAnnounce();
  wdpNextMs = millis() + random(25000, 30001);     // next one in 25-30 s
}

// Serial commands, received on the hardware serial port (RX = D0, the Pro Mini RXI pin).
// Text lines ended with CR and/or LF. Not case sensitive, spaces are ignored:
//   CBION   CBIOFF     turn the CBI on / off
//   DPLON   DPLOFF     turn the DPL (data port) on / off
//   ALLON   ALLOFF     both panels
//   STATUS             reply with the current state of both panels
//   INFO               full report: version, uptime, panel and switch state, and a table of
//                      current and saved speeds (also printed at power-up)
//   REBOOT             restart the board (like a power-up; saved settings are kept)
//   REPLIES:ON         the sketch sends replies (confirmations, errors, reports). Saved in EEPROM.
//                      This is the setting on a board where it has never been turned off.
//   REPLIES:OFF        the sketch stops sending anything except the WDP announce (use it if
//                      whatever the TX line feeds echoes the text back, e.g. a WCB). Saved in EEPROM.
//   SHOW COMMANDS      list every serial command (grouped, with examples)
// Modes (how R2 looks; both panels change together, temporary, power-up is DEFAULT):
//   MODE:STANDBY       R2 at rest: slow, calm blinking (a slow pattern, see the update functions)
//   MODE:ACTIVE        moderate blinking with some randomness
//   MODE:FOCUS         high concentration: everything moves quickly
//   MODE:DEFAULT       the original behaviour: the speeds you saved, or the built-in defaults
//                      (SPEEDRESET and CLEARSPEEDS also go back to DEFAULT)
//   Choosing a mode also turns both panels on if they were off (like ALLON); a closed D4 / D2
//   switch still keeps its panel off. A running SHORT is cancelled.
//   A mode sets all six speeds (see the mode tables below). Speed commands still work after
//   it, so you can adjust one speed while staying in the mode.
// Animation speeds (milliseconds between updates, so LOWER = FASTER), 20 to 60000:
//   CBISPEED:40        use that speed now (temporary). Same pattern for every name below.
//                      "CBISPEED 40" and "CBISPEED=40" work too.
//   CBISPEED:40-120    RANDOM speed: after every update the next delay is picked at random
//                      between 40 and 120 ms (either order). Saving works the same way:
//                      setCBISPEED:40-120 stores the range.
//   CBISPEED           with no number: reply with the current value (e.g. CBISPEED=40-120)
//   Names: CBISPEED  BARGRAPHSPEED  BLUELEDSPEED  REDLEDSPEED (or REDSPEED)
//          BOTTOMLEDSPEED  TOPBLOCKSPEED
//   A single number is a fixed delay, except BLUELEDSPEED:N, which keeps its original
//   meaning "random between 20 and N". Use BLUELEDSPEED:200-200 for a fixed blue delay.
//   SPEEDS             reply with all six current speeds
//   SPEEDRESET         undo temporary changes: back to the power-up values
//                      (the saved EEPROM value if there is one, else the default)
// Saving a speed so it survives power-off (kept in the Pro Mini's EEPROM):
//   setCBISPEED:80     same as CBISPEED:80 but ALSO stores it. Same pattern for every name:
//                      setBARGRAPHSPEED:150  setBLUELEDSPEED:500  setREDLEDSPEED:450
//                      setBOTTOMLEDSPEED:250  setTOPBLOCKSPEED:125
//   clearCBISPEED      erase that one stored speed; it goes back to its default (also now)
//   CLEARSPEEDS        erase all six stored speeds; all go back to their defaults
//   STORED             reply with the stored value of each speed ("-" = nothing stored)
// Short circuit effect:
//   SHORT              R2 is hit by an EMP blast, about 8.5 seconds: a held flash and three quick
//                      flashes, then both panels misfire and seize up, the stuck LEDs go out one by
//                      one at random until three are left, which stay on for half a second
//   Like a mode, SHORT turns both panels on first if they were off (a closed D4 / D2 switch
//   still keeps its panel off).
//   When it finishes both panels stay OFF (same as ALLOFF); ALLON or any mode brings them back.
//   Sending ALLON, ALLOFF, CBION, CBIOFF, DPLON or DPLOFF while it runs cancels it.
// Without "set" a speed change is temporary and is lost at power-off. Each stored
// speed is its own EEPROM slot, so saving one never touches the others.
// EEPROM cells are good for roughly 100,000 writes, so store a value when you are
// happy with it rather than from a script that repeats it.
// Serial on/off state is remembered until changed; both panels are ON at power-up.
#define SERIAL_BAUD 57600  // match this to whatever is sending the commands
#define SERIAL_REPLIES     // comment out to stop most replies (confirmations, ERR, STATUS...); "Rebooting" and
                           // "Replies are now OFF" are still sent. Use REPLIES:OFF to silence everything but the WDP announce.

// Replies are ON unless REPLIES:OFF has been sent. REPLIES:ON / REPLIES:OFF are saved in EEPROM, so the
// setting survives power-off. Every message the sketch sends goes through "Reply", which stays
// silent while repliesOn is false. The one exception is the WDP announce, which always goes out. This keeps the TX line quiet when it feeds a WCB or another
// board that could echo the text back and be read as commands.
bool repliesOn = true;
class ReplyGate : public Print
{
public:
  using Print::write;
  size_t write(uint8_t c)                    { return repliesOn ? Serial.write(c) : 1; }
  size_t write(const uint8_t* b, size_t n)   { return repliesOn ? Serial.write(b, n) : n; }
};
ReplyGate Reply;

//Set this to which Analog Pin you use for the voltage in.
#define analoginput A0   // A0, not 0: pinMode(0) would mean D0 (the serial RX pin)

// ---- Battery voltage monitor: choose ONE of the two settings below -------------------
// The R1 / R2 divider drops the battery voltage so the analog pin never sees more than 5 V.
// Use the measured resistor values if you can (1% resistors are best).
//
// IF YOU HAVE A 12 VOLT BATTERY (reads up to about 15 V): use these settings.
// Comment out the 29 VOLT block underneath and remove the // from these five lines.
//#define greenVCC 12.5    // Green LED on if above this voltage
//#define yellowVCC 8.0    // Yellow LED on if above this voltage
//#define redVCC 0         // Red LED on if above this voltage
//#define R1 47000.0       // >> resistance of R1 in ohms << the more accurate these values are
//#define R2 24000.0       // >> resistance of R2 in ohms << the more accurate the measurement will be
//
// IF YOU HAVE A 29 VOLT BATTERY (7-cell lithium-ion pack, 28.93 V fully charged, 19.52 V minimum;
// the divider reads up to about 33 V): use these settings. This is the default.
// The red threshold is the minimum plus 10% of the usable range (28.93 - 19.52 = 9.41 V, 10% = 0.94 V,
// so 19.52 + 0.94 = 20.46 V), kept as reserve power for getting the droid stowed.
// Below it all three LEDs go out.
// Add a 0.1 uF capacitor from the analog pin to ground to smooth the reading.
// The old values (R1 = 47k, R2 = 24k) would put about 8.8 V on the pin from a 26 V battery,
// which is too high for the Pro Mini, so these settings use R2 = 8.2k instead.
// Each LED goes out below its voltage; once out it comes back on only above voltage + VCC_HYST (below).
#define greenVCC 25.5    // Green LED on at or above this voltage
#define yellowVCC 23.5   // Yellow LED on at or above this voltage
#define redVCC 20.46     // Red LED on at or above this voltage (minimum 19.52 V + 10% of the range)
#define R1 47000.0       // >> resistance of R1 in ohms <<
#define R2 8200.0        // >> resistance of R2 in ohms <<

// Battery reading (5 V Pro Mini: the analog pin reads 0 to 5 V)
#define VCC_INTERVAL 250  // ms between battery readings
#define VCC_HYST     0.2  // V: an LED that went out comes back on only above its threshold + this,
                          // so a voltage sitting right on a threshold does not make the LED flicker


// Position of each panel's Maxim chip in the chain (device 0 = the chip wired to the Arduino).
// Here the CBI is first and the data panel second ("CBI -> DPL" on the header).
// Swap the 1 and the 0 if you have them in the other order
#define DATAPORT 1 // the dataport is second in the chain (device 1)
#define CBI      0 // the CBI is first in the chain (device 0)

// Number of Maxim chips that are connected
#define NUMDEV 2   // One for the dataport, one for the CBI (which includes the battery LEDs)

// the dataport is quite dim, so I put it to the maximum
#define DATAPORTINTENSITY 15  // 15 is max
#define CBIINTENSITY 15  // 15 is max

// uncomment this to test the LEDS one after the other at startup
//#define TEST
// This will revert to the old style block animation for comparison
//#define LEGACY
// If you are using the voltage monitor uncomment this
#define monitorVCC

// the timing values below control the various effects. Tweak to your liking.
// values are in ms. The lower the faster.
// These are the POWER-UP DEFAULTS. They can be changed while running with the
// serial commands (CBISPEED:40 etc., see the top of this file).
#define TOPBLOCKSPEED   125
#define BOTTOMLEDSPEED  250
#define REDLEDSPEED     450
#define BLUELEDSPEED    500
#define BARGRAPHSPEED   150
#define CBISPEED        100

// Short circuit effect (serial command SHORT): R2 has just been hit by an EMP blast. All times in ms.
//   0 to 915       the hit: every LED holds on for 600 ms, then three quick flashes
//   915 to 3500    haywire: each LED group misfires out of step; LEDs seize up one by one from 1600 ms
//   3500 to 8000   the seized LEDs go out one at a time at random until SHORT_KEEP are left
//   8000 to 8500   those last LEDs stay on, then both panels go dark
#define SHORT_TOTAL_MS     8500UL
#define SHORT_IMPACT_MS    915UL
#define SHORT_SEIZE_START  1600UL
#define SHORT_HAYWIRE_END  3500UL
#define SHORT_BURN_END     8000UL
#define SHORT_KEEP         3        // LEDs left on at the very end

// Allowed range for every animation speed, in ms. Faster than 20 ms (50 updates a second)
// is past what the eye can see as separate changes; 60000 ms is one minute.
#define SPEED_MIN 20
#define SPEED_MAX 60000

// Uncomment this if you want an alternate effect for the blue LEDs, where it moves
// in sync with the bar graph
// #define BLUELEDTRACKGRAPH

//============================================================================

float vout = 0.0;       // for voltage out measured analog input
int value = 0;          // used to hold the analog value coming out of the voltage divider
float vin = 0.0;        // battery voltage calculated from the divider (reads up to about 33 V)

// ---- Zero-register guard ------------------------------------------------------
// avr-gcc assumes register r1 always holds 0 (it uses it for "= 0" and for carries).
// On one board something left r1 = 8, which made every number parse wrong
// (total of "200" came out as 30920). CHECK_R1 looks at r1 at a known point in the
// main loop, repairs it, and remembers the value and the step that was running;
// CLEAR_R1 just makes sure it is zero. Both are harmless when r1 is already 0.
#if defined(__AVR__)
  #define ZEROREG_GUARD
#endif
#ifdef ZEROREG_GUARD
  #define CLEAR_R1() asm volatile("clr r1")
  #define CHECK_R1(stage) do { byte z_; asm volatile("mov %0, r1" : "=r" (z_)); \
                               if (z_ != 0) { asm volatile("clr r1"); r1Value = z_; r1Stage = (stage); r1Faults++; } } while (0)
#else
  #define CLEAR_R1() do {} while (0)
  #define CHECK_R1(stage) do {} while (0)
#endif
volatile byte r1Value = 0;            // last bad value found in r1
volatile byte r1Stage = 0;            // main-loop step that was running when it was found
volatile unsigned int r1Faults = 0;   // how many times r1 had to be repaired

// Instantiate LedControl driver
LedControl lc=LedControl(DATAIN_PIN,CLOCK_PIN,LOAD_PIN,NUMDEV);   // D10 / D11 / D12 on the Pro Mini header

// Panel on/off state. Index 0 = CBI, index 1 = DPL.
bool serialOn[2] = {true, true};            // set by serial commands
byte switchStable[2]  = {HIGH, HIGH};       // debounced switch state (HIGH = open = on)
byte switchPending[2] = {HIGH, HIGH};       // last raw switch reading
unsigned long switchSince[2] = {0, 0};      // when the raw reading last changed

// Live animation speeds in ms (start at the defaults above, changed by serial commands)
unsigned int topBlockSpeed  = TOPBLOCKSPEED;
unsigned int bottomLEDSpeed = BOTTOMLEDSPEED;
unsigned int redLEDSpeed    = REDLEDSPEED;
unsigned int blueLEDSpeed   = BLUELEDSPEED;
unsigned int barGraphSpeed  = BARGRAPHSPEED;
unsigned int cbiSpeed       = CBISPEED;

// EEPROM storage for individual speeds. Six slots of 3 bytes each starting at EEPROM_BASE:
// marker (0xA5), low byte, high byte = the single value, or the LOW end of a random range.
// A second set of six slots follows (marker 0xA6) holding the HIGH end, only for ranges.
// No marker (erased EEPROM reads 0xFF) = nothing stored, use the default.
#define NUMSPEEDS    6
#define EEPROM_BASE  0      // uses addresses 0 to 36; change if you already use that EEPROM space
#define EEPROM_MARK  0xA5   // marks a stored single value / low end
#define EEPROM_MARK_HI 0xA6 // marks a stored high end of a random range
#define EEPROM_REPLIES_ADDR (EEPROM_BASE + NUMSPEEDS * 6)   // address 36: the REPLIES setting (one byte)
#define EEPROM_REPLIES_ON   0xA7                            // written by REPLIES:ON
#define EEPROM_REPLIES_OFF  0xA8                            // written by REPLIES:OFF; only this value turns replies off, anything else (erased 0xFF, 0xA7, old 0x00) = ON
// Slot order: 0 CBI, 1 BARGRAPH, 2 BLUELED, 3 REDLED, 4 BOTTOMLED, 5 TOPBLOCK
#define SLOT_CBI     0
#define SLOT_BAR     1
#define SLOT_BLUE    2
#define SLOT_RED     3
#define SLOT_BOTTOM  4
#define SLOT_TOP     5

// ---- Modes ---------------------------------------------------------------------------
#define MODE_DEFAULT 0     // original behaviour (saved speeds or defaults)
#define MODE_ACTIVE  1
#define MODE_FOCUS   2
#define MODE_STANDBY 3
byte panelMode = MODE_DEFAULT;

// Speed ranges in ms for each mode. Each table is lo, hi for CBI, BARGRAPH, BLUE, RED, BOTTOM, TOP
// (the order of the SLOT_ numbers above). A delay is picked at random between lo and hi after
// every update. Allowed values are 20 to 60000. Tweak these to taste.
//                                       CBI        BAR        BLUE       RED         BOTTOM      TOP
const unsigned int activeSpeeds[12]  = {60,180,    100,300,   60,250,    200,700,    120,400,    80,300};
const unsigned int focusSpeeds[12]   = {40,90,     70,210,    40,175,    140,490,    85,280,     55,210};
const unsigned int standbySpeeds[12] = {500,1200,  400,700,   700,1200,  1200,2200,  900,1500,   1500,2500};
const char* const speedNames[NUMSPEEDS] =
  {"CBISPEED", "BARGRAPHSPEED", "BLUELEDSPEED", "REDLEDSPEED", "BOTTOMLEDSPEED", "TOPBLOCKSPEED"};

// Each speed is a fixed delay (low == high) or a random one between low and high.
// The six variables above (cbiSpeed ...) always hold the delay currently being waited out.
unsigned int speedLo[NUMSPEEDS];
unsigned int speedHi[NUMSPEEDS];

// Standby blue LEDs: two dots close in from both ends, then everything waits 1 to 45 seconds
byte standbyBlueStep = 0;
unsigned long standbyBlueWait = 0;          // millis() time when the next run may start (0 = not waiting)

// Short circuit effect state
bool shortActive = false;                   // true while the effect is running
unsigned long shortStart = 0;               // when it started
unsigned long shortLast = 0;                // when the last effect frame was drawn
unsigned int shortGap = 0;                  // ms to wait before the next frame
byte shortState[NUMDEV][8];                 // what the effect last drew (one bit per column)
byte shortFreeze[72];                       // per LED: when it seizes up, in 10 ms steps after SHORT_SEIZE_START
bool shortBurnInit = false;                 // true once the burn-out phase has counted its LEDs
byte shortLitNow = 0;                       // LEDs still lit in the burn-out phase
unsigned int shortKillGap = 0;              // ms between burn-outs
unsigned long shortNextKill = 0;            // effect time of the next burn-out
byte shortCbiStyle = 0;                     // current CBI glitch style

void setup() 
{
  Serial.begin(SERIAL_BAUD);
  randomSeed(analogRead(A7));                      // a pin with nothing on it (A0 is the battery monitor)
  wdpNextMs = millis() + random(500, 3000);        // first announce shortly after power-up
  repliesOn = (EEPROM.read(EEPROM_REPLIES_ADDR) != EEPROM_REPLIES_OFF);   // saved REPLIES setting, ON unless REPLIES:OFF was sent

#ifdef ACTIVITY_LED
  pinMode(ACTIVITY_LED_PIN, OUTPUT);
  digitalWrite(ACTIVITY_LED_PIN, LOW);
#endif

#ifdef USE_SWITCHES
  // on/off switches: closed to GND = LOW = panel off
  pinMode(CBI_SWITCH_PIN, INPUT_PULLUP);
  pinMode(DPL_SWITCH_PIN, INPUT_PULLUP);
  switchStable[0] = switchPending[0] = digitalRead(CBI_SWITCH_PIN);
  switchStable[1] = switchPending[1] = digitalRead(DPL_SWITCH_PIN);
#endif

  loadSpeeds();                                 // saved EEPROM speeds, or the defaults

  // initialize Maxim driver chips
  lc.shutdown(DATAPORT,false);                  // take out of shutdown
  lc.clearDisplay(DATAPORT);                    // clear
  lc.setIntensity(DATAPORT,DATAPORTINTENSITY);  // set intensity
  
  lc.shutdown(CBI,false);                       // take out of shutdown
  lc.clearDisplay(CBI);                         // clear
  lc.setIntensity(CBI,CBIINTENSITY);            // set intensity
  
#ifdef  TEST// test LEDs
  singleTest(); 
  delay(2000);
#endif


#ifndef monitorVCC
  pinMode(analoginput, INPUT);
#endif

#ifdef BOOT_INFO
  printInfo();       // version and settings, visible as soon as the serial monitor connects
#endif
}


void loop() 
{ 

 // serial commands and D4 / D2 switches decide which panels are lit
 CLEAR_R1();
 readSerialCommands();
 CHECK_R1(1);
#ifdef ACTIVITY_LED
 updateActivityLed();
 CHECK_R1(2);
#endif
 updatePanelPower();
 CHECK_R1(3);
 wdpTick();                // WDP announce every 25-30 s, also while SHORT runs
 CHECK_R1(11);

 // while the short circuit effect runs it takes over the LEDs from the normal animation
 if (shortActive)
 {
   updateShortCircuit();
   CHECK_R1(4);
   return;
 }

// this is the legacy algorythm. Super simple, but very blocky.
#ifdef LEGACY

 for (int row=0; row<6; row++) lc.setRow(DATAPORT,row,random(0,256));
 #ifdef monitorVCC
   for (int row=0; row<4; row++) lc.setRow(CBI,row,random(0,256));
   getVCC();
 #else
   for (int row=0; row<7; row++) lc.setRow(CBI,row,random(0,256));
 #endif
 delay(1000);
 
#else
// this is the new code. Every block of LEDs is handled independently
 updateTopBlocks();
 CHECK_R1(5);
 bargraphDisplay(0);
 CHECK_R1(6);
 updatebottomLEDs();
 CHECK_R1(7);
 updateRedLEDs();
 CHECK_R1(8);
 updateCBILEDs();
 CHECK_R1(9);
 #ifdef monitorVCC
   getVCC();
 #endif
 #ifndef BLUELEDTRACKGRAPH
   updateBlueLEDs();
   CHECK_R1(10);
 #endif
 
#endif
}


///////////////////////////////////////////////////
// Decides whether each panel is lit and applies it to the Maxim chips.
// A panel is on only if its serial state is on AND its switch is open
// (or no switches are in use). Off = lc.shutdown(device, true).
// The animation keeps running while a panel is shut down, so it
// resumes with current data the moment the panel is turned back on.
// A switch reading must stay stable for SWITCH_DEBOUNCE ms to count.
//
void updatePanelPower()
{
  static byte applied[2] = {2, 2};          // last state applied (2 = none yet)
  const byte devices[2] = {CBI, DATAPORT};

#ifdef USE_SWITCHES
  const byte pins[2] = {CBI_SWITCH_PIN, DPL_SWITCH_PIN};
  for (byte i = 0; i < 2; i++)
  {
    byte reading = digitalRead(pins[i]);
    if (reading != switchPending[i])
    {
      switchPending[i] = reading;
      switchSince[i] = millis();
    }
    if (switchPending[i] != switchStable[i] && (millis() - switchSince[i]) >= SWITCH_DEBOUNCE)
      switchStable[i] = switchPending[i];
  }
#endif

  for (byte i = 0; i < 2; i++)
  {
    bool on = serialOn[i];
#ifdef USE_SWITCHES
    if (switchStable[i] == LOW) on = false;   // closed switch forces the panel off
#endif
    if (applied[i] != (byte)on)
    {
      applied[i] = (byte)on;
      lc.shutdown(devices[i], !on);
    }
  }
}

///////////////////////////////////////////////////
// Collects serial characters into a line and runs it when CR/LF arrives.
// Spaces are dropped and letters are upper-cased, so "cbi off" == "CBIOFF".
//
// Serial activity LED: flashActivityLed() starts a blink, updateActivityLed()
// (called every loop) ends it. Non-blocking, so the animation is not delayed.
#ifdef ACTIVITY_LED
unsigned long activityStart = 0;
bool activityOn = false;

void flashActivityLed()
{
  digitalWrite(ACTIVITY_LED_PIN, HIGH);
  activityStart = millis();
  activityOn = true;
}

void updateActivityLed()
{
  if (activityOn && (millis() - activityStart >= ACTIVITY_BLINK_MS))
  {
    digitalWrite(ACTIVITY_LED_PIN, LOW);
    activityOn = false;
  }
}
#endif

void readSerialCommands()
{
  static char buf[32];   // longest command is SETBOTTOMLEDSPEED60000-60000 (28 characters)
  static byte len = 0;
  static bool overflow = false;

  while (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == '\r' || c == '\n')
    {
#ifdef ACTIVITY_LED
      if (len > 0 || overflow) flashActivityLed();   // a command line arrived
#endif
      if (overflow)
      {
        replyErr(F("line too long"), NULL);
      }
      else if (len > 0)
      {
        buf[len] = 0;
        runCommand(buf);
      }
      len = 0;
      overflow = false;
    }
    else if (c != ' ' && c != '\t' && c != '=' && c != ':' && !overflow)
    {
      if (len < sizeof(buf) - 1)
      {
        if (c >= 'a' && c <= 'z') c -= 32;
        buf[len++] = c;
      }
      else
      {
        overflow = true;       // too long to be a command, ignore until end of line
      }
    }
  }
}

// Restarts the sketch from the very beginning, like a power-up: all variables are cleared, saved
// speeds and the REPLIES setting are read from EEPROM again, and setup() re-initializes the panels.
// It jumps to address 0 instead of using the watchdog because some Pro Mini bootloaders leave the
// watchdog running and then reset forever.
void rebootBoard()
{
  cli();                  // no interrupts while shutting down
  UCSR0B = 0;             // serial port off (it is started again by Serial.begin)
  TIMSK0 = 0;             // timer interrupt off (it is started again at startup)
  asm volatile("jmp 0");
}

void runCommand(const char* cmd)
{
  CLEAR_R1();
  // turning a panel on or off by hand cancels a running short circuit effect
  if (shortActive && (strcmp(cmd, "CBION") == 0 || strcmp(cmd, "CBIOFF") == 0 ||
                      strcmp(cmd, "DPLON") == 0 || strcmp(cmd, "DPLOFF") == 0 ||
                      strcmp(cmd, "ALLON") == 0 || strcmp(cmd, "ALLOFF") == 0))
    abortShortCircuit();

  const __FlashStringHelper* msg = NULL;     // confirmation sent back when the command succeeds
  if      (strcmp(cmd, "CBION")  == 0) { serialOn[0] = true;  msg = F("CBI turned on"); }
  else if (strcmp(cmd, "CBIOFF") == 0) { serialOn[0] = false; msg = F("CBI turned off"); }
  else if (strcmp(cmd, "DPLON")  == 0) { serialOn[1] = true;  msg = F("DPL turned on"); }
  else if (strcmp(cmd, "DPLOFF") == 0) { serialOn[1] = false; msg = F("DPL turned off"); }
  else if (strcmp(cmd, "ALLON")  == 0) { serialOn[0] = true;  serialOn[1] = true;  msg = F("CBI and DPL turned on"); }
  else if (strcmp(cmd, "ALLOFF") == 0) { serialOn[0] = false; serialOn[1] = false; msg = F("CBI and DPL turned off"); }
  else if (strcmp(cmd, "REPLIESON") == 0)
  {
    repliesOn = true;
    EEPROM.update(EEPROM_REPLIES_ADDR, EEPROM_REPLIES_ON);   // saved: survives power-off
    msg = F("Replies are now ON (saved)");
  }
  else if (strcmp(cmd, "REPLIESOFF") == 0)
  {
    Reply.println(F("Replies are now OFF (saved)"));    // last message before going quiet
    repliesOn = false;
    EEPROM.update(EEPROM_REPLIES_ADDR, EEPROM_REPLIES_OFF);   // saved: survives power-off
  }
  else if (strcmp(cmd, "REBOOT") == 0)
  {
    Reply.println(F("Rebooting"));
    Serial.flush();                    // let the message finish sending
    rebootBoard();
  }
  else if (strcmp(cmd, "STATUS") == 0)
  {
#ifdef SERIAL_REPLIES
    Reply.print(F("CBI:"));
    Reply.print(serialOn[0] ? F("ON") : F("OFF"));
  #ifdef USE_SWITCHES
    Reply.print(switchStable[0] == LOW ? F(" (switch off)") : F(""));
  #endif
    Reply.print(F(" DPL:"));
    Reply.print(serialOn[1] ? F("ON") : F("OFF"));
  #ifdef USE_SWITCHES
    Reply.print(switchStable[1] == LOW ? F(" (switch off)") : F(""));
  #endif
    Reply.println();
#endif
    return;
  }
  else if (strcmp(cmd, "INFO") == 0)
  {
    printInfo();
    return;
  }
  else if (strcmp(cmd, "SELFTEST") == 0)
  {
    printSelfTest();
    return;
  }
  else if (strcmp(cmd, "SHOWCOMMANDS") == 0)
  {
    printCommands();
    return;
  }
  else if (strcmp(cmd, "SPEEDS") == 0)
  {
    printSpeeds();
    return;
  }
  else if (strcmp(cmd, "SHORT") == 0)
  {
    serialOn[0] = true;                // like a mode: SHORT turns both panels on if they were off
    serialOn[1] = true;                // (a closed D4 / D2 switch still keeps its panel off)
    startShortCircuit();
#ifdef SERIAL_REPLIES
    Reply.println(F("Short circuit started (8.5 seconds)"));
#endif
    return;
  }
  else if (strcmp(cmd, "STORED") == 0)
  {
    printStoredSpeeds();
    return;
  }
  else if (strcmp(cmd, "MODESTANDBY") == 0 || strcmp(cmd, "STANDBY") == 0) { modeCommand(MODE_STANDBY); msg = F("Mode set to STANDBY"); }
  else if (strcmp(cmd, "MODEACTIVE") == 0 || strcmp(cmd, "ACTIVE") == 0)  { modeCommand(MODE_ACTIVE);  msg = F("Mode set to ACTIVE"); }
  else if (strcmp(cmd, "MODEFOCUS") == 0 || strcmp(cmd, "FOCUS") == 0)   { modeCommand(MODE_FOCUS);   msg = F("Mode set to FOCUS"); }
  else if (strcmp(cmd, "MODEDEFAULT") == 0 || strcmp(cmd, "DEFAULT") == 0) { modeCommand(MODE_DEFAULT); msg = F("Mode set to DEFAULT"); }
  else if (strcmp(cmd, "SPEEDRESET") == 0)
  {
    applyMode(MODE_DEFAULT);           // back to what power-up would give
    msg = F("Speeds reset to power-up values");
  }
  else if (strcmp(cmd, "CLEARSPEEDS") == 0)
  {
    for (byte i = 0; i < NUMSPEEDS; i++) clearStoredSpeed(i);
    applyMode(MODE_DEFAULT);           // nothing stored now, so these are the defaults
    msg = F("All stored speeds cleared, defaults restored");
  }
  else
  {
    handleSpeedCommand(cmd);   // NAME<number>, or a bare NAME to read the value
    return;
  }
  if (msg != NULL) replyText(msg);
}

// ---- speed helpers -----------------------------------------------------------
//
// Every speed is a delay in ms. It is either FIXED (CBISPEED:80) or RANDOM between two
// values (CBISPEED:40-120): after every update the next delay is picked at random from
// the range. speedLo / speedHi hold the setting; the six named variables (cbiSpeed ...)
// hold the delay currently being waited out.

// Pointer to the current-delay variable for a slot (0 to 5, see speedNames above).
unsigned int* speedPtr(byte slot)
{
  switch (slot)
  {
    case SLOT_CBI:    return &cbiSpeed;
    case SLOT_BAR:    return &barGraphSpeed;
    case SLOT_BLUE:   return &blueLEDSpeed;
    case SLOT_RED:    return &redLEDSpeed;
    case SLOT_BOTTOM: return &bottomLEDSpeed;
    default:          return &topBlockSpeed;
  }
}

// The built-in default for a slot (the #defines near the top of the file).
unsigned int speedDefault(byte slot)
{
  switch (slot)
  {
    case SLOT_CBI:    return CBISPEED;
    case SLOT_BAR:    return BARGRAPHSPEED;
    case SLOT_BLUE:   return BLUELEDSPEED;
    case SLOT_RED:    return REDLEDSPEED;
    case SLOT_BOTTOM: return BOTTOMLEDSPEED;
    default:          return TOPBLOCKSPEED;
  }
}

// Picks the next delay for a slot: the fixed value, or a new random one from its range.
void rollDelay(byte slot)
{
  unsigned int lo = speedLo[slot];
  unsigned int hi = speedHi[slot];
  *speedPtr(slot) = (lo >= hi) ? lo : (unsigned int)random(lo, (long)hi + 1);
}

void applySpeed(byte slot, unsigned int lo, unsigned int hi)
{
  speedLo[slot] = lo;
  speedHi[slot] = hi;
  rollDelay(slot);
}

// A single number: a fixed delay, except BLUELEDSPEED where it keeps its original
// meaning "random between 20 and this value" (so older saved values behave as before).
void applySingle(byte slot, unsigned int v)
{
  if (slot == SLOT_BLUE && v > SPEED_MIN) applySpeed(slot, SPEED_MIN, v);
  else applySpeed(slot, v, v);
}

// Slot number for a speed name, or -1. REDSPEED is accepted as a short form of REDLEDSPEED.
int speedSlotByName(const char* name)
{
  if (strcmp(name, "REDSPEED") == 0) return SLOT_RED;
  for (byte i = 0; i < NUMSPEEDS; i++)
    if (strcmp(name, speedNames[i]) == 0) return i;
  return -1;
}

// ---- EEPROM storage ----------------------------------------------------------
// EEPROM.update() only writes a byte if it actually changed, which spares the EEPROM.

int speedAddr(byte slot)   { return EEPROM_BASE + slot * 3; }                    // single value / low end
int speedHiAddr(byte slot) { return EEPROM_BASE + NUMSPEEDS * 3 + slot * 3; }   // high end (ranges only)

// True and fills *value if the 3 bytes at address a hold this marker and a valid value.
bool readStored(int a, byte mark, unsigned int* value)
{
  if (EEPROM.read(a) != mark) return false;
  unsigned int v = EEPROM.read(a + 1) | ((unsigned int)EEPROM.read(a + 2) << 8);
  if (v < SPEED_MIN || v > SPEED_MAX) return false;   // outside 20-60000 (e.g. saved by an older version): ignore it, use the default
  *value = v;
  return true;
}

void writeStored(int a, byte mark, unsigned int value)
{
  EEPROM.update(a,     mark);
  EEPROM.update(a + 1, value & 0xFF);
  EEPROM.update(a + 2, value >> 8);
}

void eraseStored(int a)                  // back to the erased state (0xFF)
{
  EEPROM.update(a,     0xFF);
  EEPROM.update(a + 1, 0xFF);
  EEPROM.update(a + 2, 0xFF);
}

// True if this slot holds a stored speed. *isRange says whether it is lo-hi or one number.
bool speedStored(byte slot, unsigned int* lo, unsigned int* hi, bool* isRange)
{
  if (!readStored(speedAddr(slot), EEPROM_MARK, lo)) return false;
  *isRange = readStored(speedHiAddr(slot), EEPROM_MARK_HI, hi);
  if (!*isRange) *hi = *lo;
  return true;
}

void storeSpeed(byte slot, unsigned int lo, unsigned int hi, bool isRange)
{
  writeStored(speedAddr(slot), EEPROM_MARK, lo);
  if (isRange) writeStored(speedHiAddr(slot), EEPROM_MARK_HI, hi);
  else         eraseStored(speedHiAddr(slot));
}

void clearStoredSpeed(byte slot)
{
  eraseStored(speedAddr(slot));
  eraseStored(speedHiAddr(slot));
}

// Power-up values: each speed is its stored EEPROM value (or range) if there is one, else its default.
void loadSpeeds()
{
  for (byte i = 0; i < NUMSPEEDS; i++)
  {
    unsigned int lo, hi;
    bool isRange;
    if (!speedStored(i, &lo, &hi, &isRange)) applySingle(i, speedDefault(i));
    else if (isRange)                        applySpeed(i, lo, hi);
    else                                     applySingle(i, lo);
  }
}

// Switches the whole look. DEFAULT = what power-up gives; the others load a speed table.
// Standby also changes the pattern (see the update functions); the displays are cleared so
// no leftovers from the previous mode stay lit.
// A mode command also switches both panels on (like ALLON) and cancels a running SHORT.
// The D4 / D2 switches still win: a closed switch keeps its panel off.
void modeCommand(byte m)
{
  if (shortActive) abortShortCircuit();
  serialOn[0] = true;
  serialOn[1] = true;
  applyMode(m);
}

void applyMode(byte m)
{
  panelMode = m;
  const unsigned int* t = NULL;
  if      (m == MODE_ACTIVE)  t = activeSpeeds;
  else if (m == MODE_FOCUS)   t = focusSpeeds;
  else if (m == MODE_STANDBY) t = standbySpeeds;
  if (t == NULL) loadSpeeds();
  else
    for (byte i = 0; i < NUMSPEEDS; i++)
      applySpeed(i, t[i << 1], t[(i << 1) + 1]);      // shifts instead of "* 2": avoids the multiply instruction
  standbyBlueStep = 0;                                 // Standby blue run starts afresh
  standbyBlueWait = 0;
  lc.clearDisplay(DATAPORT);
  lc.clearDisplay(CBI);
}

// Reads digits only, 20 to 60000. Returns false if the text is not a valid speed.
// v * 10 + d using additions only. Written when one board parsed "200" as 30920; the cause
// turned out to be a corrupted r1 register (see the zero-register guard), not the multiply,
// and this code still relies on r1 = 0. The caller keeps v small enough not to overflow.
unsigned int timesTenPlus(unsigned int v, byte d)
{
  volatile unsigned int t = 0;               // volatile: stops the compiler turning the loop back into a multiply
  for (byte i = 0; i < 10; i++) t += v;
  return (unsigned int)t + d;
}

bool parseSpeed(const char* p, unsigned int* out)
{
  CLEAR_R1();
  // 16-bit arithmetic only (no 32-bit multiply or compare)
  unsigned int v = 0;
  byte digits = 0;
  for (; *p; p++)
  {
    byte d = (byte)*p - (byte)'0';                      // 0..9 for a digit, bigger for anything else
    if (d > 9) return false;
    if (++digits > 5) return false;
    if (v > 6553 || (v == 6553 && d > 5)) return false; // would be more than 65535
    v = timesTenPlus(v, d);
  }
  if (digits == 0 || v < SPEED_MIN || v > SPEED_MAX) return false;
  *out = v;
  return true;
}

// Reads "N" or "N-M" (each 20 to 60000). A range is accepted in either order.
bool parseSpeedRange(const char* p, unsigned int* lo, unsigned int* hi, bool* isRange)
{
  CLEAR_R1();
  // One pass: digits, optionally one '-' followed by more digits. 16-bit arithmetic only.
  unsigned int val[2] = {0, 0};
  byte nd[2] = {0, 0};
  byte part = 0;
  for (; *p; p++)
  {
    if (*p == '-')
    {
      if (part == 1 || nd[0] == 0) return false;        // second '-' or nothing before it
      part = 1;
      continue;
    }
    byte d = (byte)*p - (byte)'0';
    if (d > 9) return false;                            // not a digit
    if (++nd[part] > 5) return false;
    if (val[part] > 6553 || (val[part] == 6553 && d > 5)) return false;   // more than 65535
    val[part] = timesTenPlus(val[part], d);
  }
  if (nd[0] == 0 || val[0] < SPEED_MIN || val[0] > SPEED_MAX) return false;
  *lo = val[0];
  if (part == 0)
  {
    *isRange = false;
    *hi = *lo;
    return true;
  }
  if (nd[1] == 0 || val[1] < SPEED_MIN || val[1] > SPEED_MAX) return false;
  *hi = val[1];
  if (*lo > *hi) { unsigned int t = *lo; *lo = *hi; *hi = t; }
  *isRange = true;
  return true;
}

// Prints the current setting of a slot: "80" or "40-120".
void printSpeedValue(byte slot)
{
#ifdef SERIAL_REPLIES
  Reply.print(speedLo[slot]);
  if (speedHi[slot] != speedLo[slot])
  {
    Reply.print('-');
    Reply.print(speedHi[slot]);
  }
#endif
}

// Handles, after spaces, '=' and ':' were removed and the text was upper-cased:
//   <NAME><number>       use that speed now (temporary)              CBISPEED80
//   <NAME><lo>-<hi>      use a random speed between lo and hi        CBISPEED40-120
//   <NAME>               reply with the current value                CBISPEED
//   SET<NAME><...>       use it now AND store it in EEPROM           SETCBISPEED80  (setCBISPEED:80)
//   CLEAR<NAME>          erase the stored value, back to default     CLEARCBISPEED
void handleSpeedCommand(const char* cmd)
{
  CLEAR_R1();
  const char* p = cmd;
  byte mode = 0;                                   // 0 = temporary, 1 = SET (store), 2 = CLEAR
  if      (strncmp(p, "SET",   3) == 0) { mode = 1; p += 3; }
  else if (strncmp(p, "CLEAR", 5) == 0) { mode = 2; p += 5; }

  char name[20];
  byte n = 0;
  while (*p && (*p < '0' || *p > '9') && n < sizeof(name) - 1) name[n++] = *p++;
  name[n] = 0;

  int slot = speedSlotByName(name);
  if (slot < 0) { replyErr(F("unknown command or speed name"), cmd); return; }

  if (mode == 2)                                   // CLEAR<NAME>
  {
    if (*p != 0) { replyErr(F("CLEAR takes no number"), cmd); return; }
    clearStoredSpeed(slot);
    applySingle(slot, speedDefault(slot));
#ifdef SERIAL_REPLIES
    Reply.print(speedNames[slot]);
    Reply.print(F(" cleared, reset to default "));
    printSpeedValue(slot);
    Reply.println();
#endif
    return;
  }

  if (*p == 0)                                     // no number
  {
    if (mode == 1) { replyErr(F("SET needs a number, e.g. setCBISPEED:80"), cmd); return; }
#ifdef SERIAL_REPLIES
    Reply.print(name);
    Reply.print('=');
    printSpeedValue(slot);
    Reply.println();
#endif
    return;
  }

  unsigned int lo, hi;
  bool isRange;
  if (!parseSpeedRange(p, &lo, &hi, &isRange))
  {
    replyErr(F("bad number, use 20-60000 or low-high"), cmd);
#ifdef SERIAL_REPLIES
    Reply.print(F("  bytes (hex):"));            // exact characters received, to catch look-alikes (letter O vs zero)
    for (const char* q = cmd; *q; q++)
    {
      Reply.print(' ');
      if ((byte)*q < 16) Reply.print('0');
      Reply.print((byte)*q, HEX);
    }
    Reply.println();
    {
      unsigned int dv = 0;                        // which step fails? (parseSpeed on the number part alone)
      bool pv = parseSpeed(p, &dv);
      Reply.print(F("  debug: name="));
      Reply.print(name);
      Reply.print(F(" number="));
      Reply.print(p);
      Reply.print(F(" parseSpeed="));
      Reply.print(pv ? F("ok") : F("fail"));
      Reply.print(F(" value="));
      Reply.println(dv);
      Reply.print(F("  trace (digit value per character, 255=not a digit):"));
      unsigned int tv = 0, tw = 0;
      for (const char* q = p; *q; q++)
      {
        byte d = (byte)*q - (byte)'0';
        Reply.print(' ');
        Reply.print(d > 9 ? 255 : d);
        if (d <= 9) { tv = tv * 10 + d; tw = timesTenPlus(tw, d); }
      }
      Reply.print(F(" sum(multiply)="));
      Reply.print(tv);
      Reply.print(F(" sum(additions)="));
      Reply.println(tw);
      Reply.print(F("  r1 faults="));
      Reply.print(r1Faults);
      Reply.print(F(" last value="));
      Reply.print(r1Value);
      Reply.print(F(" step="));
      Reply.println(r1Stage);
    }
#endif
    return;
  }

  if (isRange) applySpeed(slot, lo, hi);           // takes effect immediately
  else         applySingle(slot, lo);
  if (mode == 1) storeSpeed(slot, lo, hi, isRange);   // and survives power-off

#ifdef SERIAL_REPLIES
  Reply.print(speedNames[slot]);                  // full name, even if REDSPEED was typed
  Reply.print(F(" set to "));
  Reply.print(lo);
  if (isRange)
  {
    Reply.print('-');
    Reply.print(hi);
    if (lo == hi) Reply.println(mode == 1 ? F(" (fixed)")  : F(" (fixed, temporary)"));
    else          Reply.println(mode == 1 ? F(" (random)") : F(" (random, temporary)"));
  }
  else
  {
    Reply.println(mode == 1 ? F("") : F(" (temporary)"));
  }
#endif
}

void printStoredSpeeds()
{
#ifdef SERIAL_REPLIES
  for (byte i = 0; i < NUMSPEEDS; i++)
  {
    unsigned int lo, hi;
    bool isRange;
    if (i > 0) Reply.print(' ');
    Reply.print(speedNames[i]);
    Reply.print('=');
    if (speedStored(i, &lo, &hi, &isRange))
    {
      Reply.print(lo);
      if (isRange)
      {
        Reply.print('-');
        Reply.print(hi);
      }
    }
    else Reply.print('-');
  }
  Reply.println();
#endif
}

void printSpeeds()
{
#ifdef SERIAL_REPLIES
  for (byte i = 0; i < NUMSPEEDS; i++)
  {
    if (i > 0) Reply.print(' ');
    Reply.print(speedNames[i]);
    Reply.print('=');
    printSpeedValue(i);
  }
  Reply.println();
#endif
}

// ---- SELFTEST: checks the chip's arithmetic one kind at a time ------------------
volatile byte stA = 10, stB = 20;
volatile unsigned int stX = 20;
volatile unsigned long stL = 12345UL;
volatile byte stD[3] = {2, 0, 0};

void selfTestLine(const __FlashStringHelper* name, long got, long expected)
{
#ifdef SERIAL_REPLIES
  Reply.print(F("  "));
  Reply.print(name);
  Reply.print(F(" = "));
  Reply.print(got);
  if (got == expected) Reply.println(F("  ok"));
  else { Reply.print(F("  WRONG, expected ")); Reply.println(expected); }
#endif
}

#ifdef __AVR__
// Reads one byte of the chip's signature row (address 0, 2, 4 = signature bytes).
// Interrupts are off for the read: the SPMCSR enable only lasts 3 cycles, and a timer
// interrupt landing between the two instructions makes lpm read plain flash instead.
byte readSignatureRow(byte addr)
{
  byte sreg = SREG;
  cli();
  byte r;
  asm volatile("sts %1, %2 \n lpm %0, Z" : "=&r" (r)
               : "i" (_SFR_MEM_ADDR(SPMCSR)), "r" ((byte)0x21), "z" ((unsigned int)addr));
  SREG = sreg;
  return r;
}

void printHex2(byte v)
{
  if (v < 16) Reply.print('0');
  Reply.print(v, HEX);
}

void printSignature()
{
  byte sig[3];
  boolean sameAsFlash = true;
  for (byte i = 0; i < 3; i++)
  {
    sig[i] = readSignatureRow(i * 2);
    if (sig[i] != pgm_read_byte((const uint8_t *)(i * 2))) sameAsFlash = false;
  }
  Reply.print(F("  chip signature (read 1)      = "));
  printHex2(sig[0]); Reply.print(' '); printHex2(sig[1]); Reply.print(' '); printHex2(sig[2]);
  Reply.println(F("   (ATmega328P = 1E 95 0F)"));
  if (sig[0] == 0x1E && sig[1] == 0x95 && sig[2] == 0x0F) Reply.println(F("  chip identity               = ATmega328P  ok"));
  else if (sig[0] == 0x1E && sig[1] == 0x95 && sig[2] == 0x14) Reply.println(F("  chip identity               = ATmega328 (not the P version)"));
  else if (sig[0] == 0x1E && sig[1] == 0x95 && sig[2] == 0x16) Reply.println(F("  chip identity               = ATmega328PB"));
  else if (sameAsFlash) Reply.println(F("  chip identity               = could not read: the signature read returned program flash bytes (chip ignores it)"));
  else Reply.println(F("  chip identity               = UNEXPECTED signature, not a standard ATmega328P"));
}
#endif

void printSelfTest()
{
#ifdef SERIAL_REPLIES
  Reply.println();
  Reply.println(F("== SELFTEST (every line should end in ok)"));
  unsigned int r;
  r = (unsigned int)stA * stB;                       selfTestLine(F("8x8 multiply 10*20          "), r, 200);
  r = stX * 10;                                      selfTestLine(F("16-bit multiply 20*10       "), r, 200);
  r = 0; for (byte i = 0; i < 3; i++) r = r * 10 + stD[i];
                                                     selfTestLine(F("digits 2,0,0 with multiply  "), r, 200);
  r = 0; for (byte i = 0; i < 3; i++) r = (r << 3) + (r << 1) + stD[i];
                                                     selfTestLine(F("digits 2,0,0 with shifts    "), r, 200);
  r = 0; for (byte i = 0; i < 3; i++) r = timesTenPlus(r, stD[i]);
                                                     selfTestLine(F("digits 2,0,0 with additions "), r, 200);
  unsigned long q = stL * 10UL;                      selfTestLine(F("32-bit multiply 12345*10    "), (long)q, 123450L);
#ifdef __AVR__
  unsigned int m = 0, w = 0;
  asm volatile("ldi r16, 10 \n ldi r17, 20 \n mul r16, r17 \n movw %0, r0 \n clr r1" : "=r" (m) : : "r16", "r17");
                                                     selfTestLine(F("raw MUL instruction 10*20   "), m, 200);
  asm volatile("ldi r16, 0x12 \n ldi r17, 0x34 \n movw %0, r16" : "=r" (w) : : "r16", "r17");
                                                     selfTestLine(F("raw MOVW instruction        "), w, 0x3412);
  printSignature();
#endif
#endif
}

void printVersion()
{
#ifdef SERIAL_REPLIES
  Reply.print(F(FW_NAME));
  Reply.print(F(" v"));
  Reply.print(F(FW_VERSION));
  Reply.print(F(" ("));
  Reply.print(F(FW_DATE));
  Reply.println(F(")"));
#endif
}

// "CBI: ON" or "CBI: OFF (serial)" / "OFF (switch closed)" / both reasons
void printPanelState(byte i)
{
#ifdef SERIAL_REPLIES
  bool switchOpen = true;
#ifdef USE_SWITCHES
  switchOpen = (switchStable[i] == HIGH);
#endif
  Reply.print(i == 0 ? F("CBI: ") : F("DPL: "));
  if (serialOn[i] && switchOpen)
  {
    Reply.print(F("ON"));
  }
  else
  {
    Reply.print(F("OFF"));
    if (!serialOn[i]) Reply.print(F(" (serial)"));
    if (!switchOpen)  Reply.print(F(" (switch closed)"));
  }
#endif
}

// helpers for the INFO table
void printColumn(const char* text, byte width)          // text padded with spaces to width
{
#ifdef SERIAL_REPLIES
  Reply.print(text);
  for (byte n = strlen(text); n < width; n++) Reply.print(' ');
#endif
}

void rangeText(char* out, unsigned int lo, unsigned int hi)   // "40" or "40-120"
{
  if (hi != lo) sprintf(out, "%u-%u", lo, hi);
  else          sprintf(out, "%u", lo);
}

void print2(unsigned long v)                             // two digits, e.g. 07
{
#ifdef SERIAL_REPLIES
  if (v < 10) Reply.print('0');
  Reply.print(v);
#endif
}

void printCommands()
{
#ifdef SERIAL_REPLIES
  Reply.println();
  Reply.print(F("== "));
  printVersion();
  Reply.println(F("(not case sensitive, spaces are ignored)"));
  Reply.println();
  Reply.println(F("Info"));
  Reply.println(F("  INFO                      version, uptime, panel state, speeds table"));
  Reply.println(F("  STATUS                    one-line panel state"));
  Reply.println(F("  SPEEDS                    current speeds, one line"));
  Reply.println(F("  STORED                    saved speeds, one line"));
  Reply.println(F("  REPLIES:ON / REPLIES:OFF  turn replies on / off (saved)"));
  Reply.println(F("  REBOOT                    restart the board"));
  Reply.println(F("  SHOW COMMANDS             this list"));
  Reply.println();
  Reply.println(F("Panel power"));
  Reply.println(F("  CBION / CBIOFF            CBI on / off"));
  Reply.println(F("  DPLON / DPLOFF            DPL on / off"));
  Reply.println(F("  ALLON / ALLOFF            both panels on / off"));
  Reply.println();
  Reply.println(F("Modes (both panels, temporary, also turn the panels on; MODE: is optional)"));
  Reply.println(F("  MODE:STANDBY              R2 at rest, slow calm blinking"));
  Reply.println(F("  MODE:ACTIVE               moderate blinking with some randomness"));
  Reply.println(F("  MODE:FOCUS                high concentration, everything fast"));
  Reply.println(F("  MODE:DEFAULT              original behaviour (power-up state)"));
  Reply.println();
  Reply.println(F("Speeds (ms between updates, lower = faster)"));
  Reply.println(F("  CBISPEED:80               use 80 now (temporary)"));
  Reply.println(F("  CBISPEED:40-120           random between 40 and 120 (temporary)"));
  Reply.println(F("  CBISPEED                  read the current value"));
  Reply.println(F("  setCBISPEED:80            save 80 to EEPROM"));
  Reply.println(F("  setCBISPEED:40-120        save the random range to EEPROM"));
  Reply.println(F("  clearCBISPEED             remove the saved value, back to default"));
  Reply.println(F("  CLEARSPEEDS               erase every saved speed"));
  Reply.println(F("  SPEEDRESET                back to saved/default speeds"));
  Reply.println();
  Reply.println(F("  Names: CBISPEED BARGRAPHSPEED BLUELEDSPEED"));
  Reply.println(F("         REDLEDSPEED (or REDSPEED) BOTTOMLEDSPEED TOPBLOCKSPEED"));
  Reply.println();
  Reply.println(F("Effects"));
  Reply.println(F("  SHORT                     short circuit (EMP hit), about 8.5 seconds"));
#endif
}

void printInfo()
{
#ifdef SERIAL_REPLIES
  Reply.println();
  Reply.print(F("== "));
  printVersion();
  Reply.print(F("Serial: "));
  Reply.print(SERIAL_BAUD);
  Reply.println(F(" baud"));
  Reply.println(F("Type INFO for this report, SHOW COMMANDS for the list of commands"));

  unsigned long up = millis() / 1000UL;                  // uptime as Nd HH:MM:SS
  Reply.print(F("Uptime: "));
  Reply.print(up / 86400UL);
  Reply.print(F("d "));
  print2((up / 3600UL) % 24);
  Reply.print(':');
  print2((up / 60UL) % 60);
  Reply.print(':');
  print2(up % 60);
  Reply.println();

  printPanelState(0);
  Reply.print(F("    "));
  printPanelState(1);
  Reply.println();
  Reply.print(F("Mode: "));
  if      (panelMode == MODE_ACTIVE)  Reply.println(F("ACTIVE"));
  else if (panelMode == MODE_FOCUS)   Reply.println(F("FOCUS"));
  else if (panelMode == MODE_STANDBY) Reply.println(F("STANDBY"));
  else                                Reply.println(F("DEFAULT"));
  if (shortActive) Reply.println(F("Short circuit: running"));

  Reply.println();
  printColumn("Speeds (ms, lower = faster)", 32);
  printColumn("now", 9);
  Reply.println(F("saved"));
  for (byte i = 0; i < NUMSPEEDS; i++)
  {
    char text[14];
    unsigned int lo, hi;
    bool isRange;
    Reply.print(F("  "));
    printColumn(speedNames[i], 30);
    rangeText(text, speedLo[i], speedHi[i]);
    printColumn(text, 9);
    if (speedStored(i, &lo, &hi, &isRange))
    {
      rangeText(text, lo, isRange ? hi : lo);
      Reply.println(text);
    }
    else Reply.println(F("-"));
  }
  Reply.println(F("(- = nothing saved in EEPROM, default in use)"));
  if (r1Faults > 0)
  {
    Reply.print(F("NOTE: zero register repaired "));
    Reply.print(r1Faults);
    Reply.print(F("x (last value "));
    Reply.print(r1Value);
    Reply.print(F(", loop step "));
    Reply.print(r1Stage);
    Reply.println(F(")"));
  }
#endif
}

// ERR reply: says what was wrong and echoes what the board received
// (upper-cased, spaces and : = removed), so typing mistakes are easy to spot.
void replyErr(const __FlashStringHelper* why, const char* got)
{
#ifdef SERIAL_REPLIES
  Reply.print(F("ERR: "));
  Reply.print(why);
  if (got != NULL)
  {
    Reply.print(F(" (received \""));
    Reply.print(got);
    Reply.print(F("\")"));
  }
  Reply.println();
#endif
}

void replyText(const __FlashStringHelper* text)
{
#ifdef SERIAL_REPLIES
  Reply.println(text);
#endif
}


///////////////////////////////////////////////////
// Test LEDs, each Maxim driver row in turn
// Each LED blinks according to the col number
// Col 0 is just on
// Col 1 blinks twice
// col 2 blinks 3 times, etc...
//

#define TESTDELAY 30
void singleTest() 
{
  for(int row=0;row<6;row++) 
  {
    for(int col=0;col<7;col++) 
    {
      delay(TESTDELAY);
      lc.setLed(DATAPORT,row,col,true);
      delay(TESTDELAY);
      for(int i=0;i<col;i++) 
      {
        lc.setLed(DATAPORT,row,col,false);
        delay(TESTDELAY);
        lc.setLed(DATAPORT,row,col,true);
        delay(TESTDELAY);
      }
    }
  }
 
 
 for(int row=0;row<4;row++) 
  {
    for(int col=0;col<5;col++) 
    {
      delay(TESTDELAY);
      lc.setLed(CBI,row,col,true);
      delay(TESTDELAY);
      for(int i=0;i<col;i++) 
      {
        lc.setLed(CBI,row,col,false);
        delay(TESTDELAY);
        lc.setLed(CBI,row,col,true);
        delay(TESTDELAY);
      }
    }
  }
 
 lc.setLed(CBI,4,5,true);
 delay(TESTDELAY);
 lc.setLed(CBI,5,5,true);
 delay(TESTDELAY);
 lc.setLed(CBI,6,5,true);
 delay(TESTDELAY);
}

///////////////////////////////////
// animates the two top left blocks
// (green and yellow blocks)
void updateTopBlocks()
{
  static unsigned long timeLast=0;
  unsigned long elapsed;
  elapsed=millis();
  if ((elapsed - timeLast) < topBlockSpeed) return;
  rollDelay(SLOT_TOP);                  // pick the next delay (random if a range is set)
  timeLast = elapsed; 

  if (panelMode == MODE_STANDBY)
  {
    // Standby: the yellow and green blocks swap places, a slow checkerboard.
    // (LedControl counts columns from the high bit: column 0 = 0x80, column 5 = 0x04.
    //  Each row has 6 LEDs: 0xA8 = columns 0,2,4; 0x54 = columns 1,3,5.)
    static bool phase = false;
    phase = !phase;
    lc.setRow(DATAPORT,4, phase ? 0xA8 : 0x54);
    lc.setRow(DATAPORT,5, phase ? 0x54 : 0xA8);
    return;
  }
  lc.setRow(DATAPORT,4,randomRow(4)); // top yellow blocks
  lc.setRow(DATAPORT,5,randomRow(4)); // top green blocks

}

///////////////////////////////////
// animates the CBI
//
void updateCBILEDs()
{
  static unsigned long timeLast=0;
  unsigned long elapsed;
  elapsed=millis();
  if ((elapsed - timeLast) < cbiSpeed) return;
  rollDelay(SLOT_CBI);
  timeLast = elapsed; 

  if (panelMode == MODE_STANDBY)
  {
    // Standby: a sparse, sleepy twinkle. Each update one row either goes dark (one time in
    // three) or shows a single lit LED (columns 0 to 4 = 0x80 down to 0x08), so only a few
    // of the 20 LEDs are on at any moment.
    #ifdef monitorVCC
      byte row = random(4);
    #else
      byte row = random(7);
    #endif
    lc.setRow(CBI, row, (random(3) == 0) ? 0 : (byte)(0x80 >> random(5)));
    return;
  }

  #ifdef monitorVCC
    lc.setRow(CBI,random(4),randomRow(random(4)));
  #else
    lc.setRow(CBI,random(7),randomRow(random(4)));
  #endif
}

////////////////////////////////////
// Utility to generate random LED patterns
// Only modes 4 and 5 are active (the most organic feel; 5 lights more LEDs than 4).
// Modes 0-3 and 6 are commented out below, so any other value gives plain random(256),
// which is what the CBI's randomRow(random(4)) always gets.
byte randomRow(byte randomMode)
{
  switch(randomMode)
  {
   // case 0:  // stage -3
   //   return (random(256)&random(256)&random(256)&random(256));
   //   break;
  //  case 1:  // stage -2
   //   return (random(256)&random(256)&random(256));
   //   break;
   // case 2:  // stage -1
   //   return (random(256)&random(256));
  //    break;
  //  case 3: // legacy "blocky" mode
  //    return random(256);
  //    break;
    case 4:  // stage 1
      return (random(256)|random(256));
      break;
    case 5:  // stage 2
      return (random(256)|random(256)|random(256));
      break;
  //  case 6:  // stage 3
  //    return (random(256)|random(256)|random(256)|random(256));
  //    break;
    default:
      return random(256);
      break;
  }
}

//////////////////////
// bargraph for the right column
// Only disp 0 is used: it drives rows 2 and 3 together, columns 5 (bottom) to 0.
// Column 6 of those rows is the red LEDs, which updateRedLEDs() handles.

#define MAXGRAPH 2

void bargraphDisplay(byte disp)
{ 
  static byte bargraphdata[MAXGRAPH]; // status of bars
  
  if(disp>=MAXGRAPH) return;
  
  // speed control
  static unsigned long previousDisplayUpdate[MAXGRAPH]={0,0};

  unsigned long currentMillis = millis();
  if(currentMillis - previousDisplayUpdate[disp] < barGraphSpeed) return;
  rollDelay(SLOT_BAR);
  previousDisplayUpdate[disp] = currentMillis;
  
  // adjust to max numbers of LED available per bargraph
  byte maxcol;
  if(disp==0 || disp==1) maxcol=6;
  else maxcol=3;  // for smaller graph bars, not defined yet
  
  // use utility to update the value of the bargraph  from it's previous value
  byte value;
  if (panelMode == MODE_STANDBY)
  {
    // Standby: only the first (bottom) green LED of the bargraph, switching on and off at random
    value = random(2);
    bargraphdata[disp] = value;
  }
  else value = updatebar(disp, &bargraphdata[disp], maxcol);
  byte data=0;
  // transform value into byte representing of illuminated LEDs
  // start at 1 so it can go all the way to no illuminated LED
  for(int i=1; i<=value; i++) 
  {
    data |= 0x01<<i-1;
  }
  // transfer the byte column wise to the video grid
  fillBar(disp, data, value, maxcol);   
}

/////////////////////////////////
// helper for updating bargraph values, to imitate bargraph movement
byte updatebar(byte disp, byte* bargraphdata, byte maxcol)
{
  // bargraph values go up or down one pixel at a time
  int variation = random(0,3);            // 0= move down, 1= stay, 2= move up
  int value=(int)(*bargraphdata);         // get the previous value
  //if (value==maxcol) value=maxcol-2; else      // special case, staying stuck at maximum does not look realistic, knock it down
  value += (variation-1);                 // grow or shring it by one step
#ifndef BLUELEDTRACKGRAPH
  if (value<=0) value=0;                  // can't be lower than 0
#else
  if (value<=1) value=1;                  // if blue LED tracks, OK to keep lower LED always on
#endif
  if (value>maxcol) value=maxcol;         // can't be higher than max
  (*bargraphdata)=(byte)value;            // store new value, use byte type to save RAM
  return (byte)value;                     // return new value
}

/////////////////////////////////////////
// helper for lighting up a bar of LEDs based on a value
void fillBar(byte disp, byte data, byte value, byte maxcol)
{
  byte row;
  
  // find the row of the bargraph
  switch(disp)
  {
    case 0:
      row = 2;
      break;
    case 1:
      row = 3;
      break;
    default:
      return;
      break;
  }
  
  for(byte col=0; col<maxcol; col++)
  {
    // test state of LED
    byte LEDon=(data & 1<<col);
    if(LEDon)
    {
      //lc.setLed(DATAPORT,row,maxcol-col-1,true);  // set column bit
      lc.setLed(DATAPORT,2,maxcol-col-1,true);      // set column bit
      lc.setLed(DATAPORT,3,maxcol-col-1,true);      // set column bit
      //lc.setLed(DATAPORT,0,maxcol-col-1,true);      // set blue column bit
    }
    else
    {
      //lc.setLed(DATAPORT,row,maxcol-col-1,false); // reset column bit
      lc.setLed(DATAPORT,2,maxcol-col-1,false);     // reset column bit
      lc.setLed(DATAPORT,3,maxcol-col-1,false);     // reset column bit
      //lc.setLed(DATAPORT,0,maxcol-col-1,false);     // set blue column bit
    }
  }
#ifdef BLUELEDTRACKGRAPH
  // do blue tracking LED
  byte blueLEDrow=B00000010;
  blueLEDrow=blueLEDrow<<value;
  lc.setRow(DATAPORT,0,blueLEDrow);
#endif
}

/////////////////////////////////
// This animates the bottom white LEDs
void updatebottomLEDs()
{
  static unsigned long timeLast=0;
  unsigned long elapsed=millis();
  if ((elapsed - timeLast) < bottomLEDSpeed) return;
  rollDelay(SLOT_BOTTOM);
  timeLast = elapsed;  
  
  // bottom LEDs are row 1, 
  if (panelMode == MODE_STANDBY)
  {
    // Standby: two dots slowly close in from both ends to the middle and open out again
    // (6 LEDs, columns 0 to 5: the dots meet on columns 2 and 3)
    static byte pos = 0;
    static bool closing = true;
    lc.setRow(DATAPORT, 1, (byte)((0x80 >> pos) | (0x80 >> (5 - pos))));   // columns pos and 5-pos
    if (closing) { pos++; if (pos >= 2) closing = false; }
    else         { pos--; if (pos == 0) closing = true; }
    return;
  }
  lc.setRow(DATAPORT,1,randomRow(4));
}

////////////////////////////////
// This is for the two red LEDs
void updateRedLEDs()
{
  static unsigned long timeLast=0;
  unsigned long elapsed=millis();
  if ((elapsed - timeLast) < redLEDSpeed) return;
  rollDelay(SLOT_RED);
  timeLast = elapsed;  
  
  // red LEDs are row 2 and 3, col 6, 
  if (panelMode == MODE_STANDBY)
  {
    // Standby: the two red LEDs take turns, like a slow pulse
    static bool first = false;
    first = !first;
    lc.setLed(DATAPORT,2,6,first);
    lc.setLed(DATAPORT,3,6,!first);
    return;
  }
  lc.setLed(DATAPORT,2,6,random(0,2));
  lc.setLed(DATAPORT,3,6,random(0,2));
}

//////////////////////////////////
// This animates the blue LEDs
// Uses the blue speed setting (by default random between 20 and BLUELEDSPEED ms;
// modes and ranges can set other values)
void updateBlueLEDs()
{
  static unsigned long timeLast=0;
  unsigned long elapsed=millis();
  if ((elapsed - timeLast) < blueLEDSpeed) return;
  rollDelay(SLOT_BLUE);                 // default range is 20 to BLUELEDSPEED ms
  timeLast = elapsed;  
  
  /*********experimental, moving dots animation
  static byte stage=0;
  stage++;
  if (stage>7) stage=0;
  byte LEDstate=B00000011;
  // blue LEDs are row 0 col 0-5 
  lc.setRow(DATAPORT,0,LEDstate<<stage);
  *********************/
  
  if (panelMode == MODE_STANDBY)
  {
    // Standby: two blue dots start at the two ends, close in step by step and meet in the middle,
    // then everything goes dark and waits a random 1 to 45 seconds before it starts again.
    // (LedControl columns count from the high bit: column 0 = 0x80, column 5 = 0x04.)
    if (standbyBlueWait != 0 && (long)(millis() - standbyBlueWait) < 0) return;
    standbyBlueWait = 0;
    if (standbyBlueStep <= 2)
    {
      lc.setRow(DATAPORT, 0, (byte)((0x80 >> standbyBlueStep) | (0x80 >> (5 - standbyBlueStep))));
      standbyBlueStep++;
    }
    else
    {
      lc.setRow(DATAPORT, 0, 0);
      standbyBlueStep = 0;
      standbyBlueWait = millis() + 1000UL + (unsigned long)random(44001);
      if (standbyBlueWait == 0) standbyBlueWait = 1;
    }
    return;
  }

  // random
  lc.setRow(DATAPORT,0,randomRow(4));   
}


///////////////////////////////////////////////////
// Short circuit effect (serial command SHORT)
//
// R2 has just been hit by an EMP blast. The timeline (see SHORT_ defines at the top):
//   1. The hit: every LED holds on for 0.6 s, then three quick flashes.
//   2. Haywire: each LED group misfires on its own, out of step with the others. LEDs seize up
//      one by one at random moments (1.6 s to 3.5 s) and then keep their last state.
//   3. The seized LEDs go out one at a time at random until SHORT_KEEP are left.
//   4. Those last LEDs stay on for half a second, then both panels are switched off like ALLOFF.
// No multiplications are used anywhere in this effect (shifts, additions and compares only).

// Which LEDs physically exist on a panel: one bit per column for each row (0 to 7)
byte shortLedMask(byte dev, byte row)
{
  // LedControl counts columns from the high bit: column 0 = 0x80 ... column 6 = 0x02, column 7 = 0x01
  if (dev == DATAPORT)
  {
    if (row == 2 || row == 3) return 0xFE;                         // bargraph (columns 0 to 5) and the red LED (column 6)
    if (row == 0 || row == 1 || row == 4 || row == 5) return 0xFC; // blue, white, yellow, green: columns 0 to 5
    return 0;
  }
  return (row < 4) ? 0xF8 : ((row < 7) ? 0x04 : 0);                // CBI: 4 x 5 (columns 0 to 4), plus 3 voltage LEDs in column 5
}

// A unique number for every LED, used to give each its own seize-up time (shifts and additions only)
byte shortIndex(byte dev, byte row, byte col)
{
  if (dev == DATAPORT) return 23 + (row << 3) + col;               // 23 to 68
  if (row < 4) return (row << 2) + row + col;                      // CBI grid: row * 5 + col = 0 to 19
  return 16 + row;                                                 // CBI voltage LEDs: 20 to 22
}

// Has this LED seized up yet? (from SHORT_SEIZE_START on, each LED has its own moment)
bool shortSeized(byte dev, byte row, byte col, unsigned long elapsed)
{
  if (elapsed < SHORT_SEIZE_START) return false;
  unsigned int steps = (unsigned int)((elapsed - SHORT_SEIZE_START) / 10UL);
  return steps >= shortFreeze[shortIndex(dev, row, col)];
}

// Panel brightness in percent (0 to 100) -> MAX72xx intensity 0 to 15
void shortBrightness(byte dev, byte pct)
{
  byte level = (pct >> 3) + (pct >> 5);                            // about pct * 15 / 100 (0 to 15) using shifts: 100 -> 12 + 3, 50 -> 6 + 1
  if (level > 15) level = 15;
  lc.setIntensity(dev, level);
}

byte shortCountLit()
{
  byte n = 0;
  for (byte dev = 0; dev < NUMDEV; dev++)
    for (byte row = 0; row < 8; row++)
      for (byte b = shortState[dev][row]; b; b >>= 1) n += b & 1;
  return n;
}

// Puts out one of the lit LEDs, chosen at random
void shortKillOne()
{
  byte n = shortCountLit();
  if (n == 0) return;
  byte pick = random(n);
  for (byte dev = 0; dev < NUMDEV; dev++)
    for (byte row = 0; row < 8; row++)
      for (byte bit = 0x80; bit; bit >>= 1)
        if (shortState[dev][row] & bit)
        {
          if (pick == 0) { shortState[dev][row] &= ~bit; return; }
          pick--;
        }
}

void shortDraw()
{
  for (byte dev = 0; dev < NUMDEV; dev++)
    for (byte row = 0; row < 8; row++)
      if (shortLedMask(dev, row) != 0) lc.setRow(dev, row, shortState[dev][row]);
}

void startShortCircuit()
{
  for (byte i = 0; i < 72; i++) shortFreeze[i] = random(190);      // seize-up moments spread over 1.6 s to 3.5 s
  for (byte dev = 0; dev < NUMDEV; dev++)
    for (byte row = 0; row < 8; row++)
      shortState[dev][row] = 0;
  shortBurnInit = false;
  shortCbiStyle = 0;
  shortGap = 0;
  shortStart = shortLast = millis();
  shortActive = true;
}

void restorePanelBrightness()
{
  lc.setIntensity(DATAPORT, DATAPORTINTENSITY);
  lc.setIntensity(CBI, CBIINTENSITY);
}

// Effect finished: blank both panels and leave them off until ALLON
void endShortCircuit()
{
  shortActive = false;
  lc.clearDisplay(DATAPORT);
  lc.clearDisplay(CBI);
  restorePanelBrightness();
  serialOn[0] = false;
  serialOn[1] = false;
}

// Effect cancelled by ALLON/ALLOFF/CBION/...: normal animation takes over again
void abortShortCircuit()
{
  shortActive = false;
  lc.clearDisplay(DATAPORT);
  lc.clearDisplay(CBI);
  restorePanelBrightness();
}

// Called from loop() while the effect runs; draws one frame every 15 to 60 ms
void updateShortCircuit()
{
  static const unsigned int impactSeq[7] = {600, 60, 45, 60, 45, 60, 45};   // ms: on (held), off, on, off, on, off, on

  unsigned long now = millis();
  unsigned long elapsed = now - shortStart;
  if (elapsed >= SHORT_TOTAL_MS)
  {
    endShortCircuit();
    return;
  }
  if (now - shortLast < shortGap) return;
  shortLast = now;
  shortGap = random(15, 60);                                       // irregular timing looks electrical

  // ---- 1. the hit ----
  if (elapsed < SHORT_IMPACT_MS)
  {
    shortGap = 10;
    unsigned int acc = 0;
    byte on = 1;
    for (byte i = 0; i < 7; i++)
    {
      acc += impactSeq[i];
      if (elapsed < acc) { on = ((i & 1) == 0); break; }
    }
    for (byte dev = 0; dev < NUMDEV; dev++)
      for (byte row = 0; row < 8; row++)
        shortState[dev][row] = on ? shortLedMask(dev, row) : 0;
    shortDraw();
    shortBrightness(CBI, 100);
    shortBrightness(DATAPORT, 100);
    return;
  }

  // ---- 2. haywire ----
  if (elapsed < SHORT_HAYWIRE_END)
  {
    byte next[NUMDEV][8];
    for (byte dev = 0; dev < NUMDEV; dev++)
      for (byte row = 0; row < 8; row++)
        next[dev][row] = shortState[dev][row];

    // CBI grid: now and then a new glitch style (random, stuck row, stuck column, checker flip)
    if (random(10) >= 3)                                           // otherwise the group keeps its last frame
    {
      if (random(100) < 35) shortCbiStyle = random(4);
      byte stuckRow = random(4), stuckCol = random(5);
      for (byte r = 0; r < 4; r++)
      {
        byte bits = 0;
        for (byte c = 0; c < 5; c++)
        {
          bool v;
          switch (shortCbiStyle)
          {
            case 0:  v = random(2); break;
            case 1:  v = (r == stuckRow) || (random(100) < 15); break;
            case 2:  v = (c == stuckCol) || (random(100) < 15); break;
            default: v = ((r + c + random(2)) & 1); break;
          }
          if (v) bits |= (0x80 >> c);
        }
        next[CBI][r] = bits;
      }
      for (byte r = 4; r < 7; r++) next[CBI][r] = random(2) ? 0x04 : 0;   // the voltage LEDs go wild
    }
    // DPL bargraph jumps to random levels (rows 2 and 3 together, red LED bit left alone)
    if (random(10) >= 3)
    {
      byte level = random(7), b = 0;
      for (byte c = 6 - level; c < 6; c++) b |= (0x80 >> c);
      next[DATAPORT][2] = (next[DATAPORT][2] & 0x02) | b;
      next[DATAPORT][3] = (next[DATAPORT][3] & 0x02) | b;
    }
    // the two red LEDs
    if (random(10) >= 3)
    {
      next[DATAPORT][2] = (next[DATAPORT][2] & 0xFC) | (random(2) ? 0x02 : 0);
      next[DATAPORT][3] = (next[DATAPORT][3] & 0xFC) | (random(2) ? 0x02 : 0);
    }
    // blue: one dot, all on, or random
    if (random(10) >= 3)
    {
      byte m = random(3), pos = random(6);
      next[DATAPORT][0] = (m == 0) ? (byte)(0x80 >> pos) : ((m == 1) ? 0xFC : (random(256) & 0xFC));
    }
    if (random(10) >= 3) next[DATAPORT][4] = random(256) & 0xFC;   // yellow
    if (random(10) >= 3) next[DATAPORT][5] = random(256) & 0xFC;   // green
    if (random(10) >= 3) next[DATAPORT][1] = random(256) & 0xFC;   // white

    // LEDs that have seized up keep their previous state
    for (byte dev = 0; dev < NUMDEV; dev++)
      for (byte row = 0; row < 8; row++)
      {
        byte mask = shortLedMask(dev, row);
        if (mask == 0) continue;
        byte out = next[dev][row];
        for (byte col = 0; col < 8; col++)
        {
          byte bit = 0x80 >> col;
          if ((mask & bit) && shortSeized(dev, row, col, elapsed))
            out = (out & ~bit) | (shortState[dev][row] & bit);
        }
        shortState[dev][row] = out & mask;
      }
    shortDraw();

    // brightness flickers (with dropouts) and settles to a steady glow as the panels seize up
    unsigned int steps = (elapsed >= SHORT_SEIZE_START) ? (unsigned int)((elapsed - SHORT_SEIZE_START) / 10UL) : 0;
    byte seized = (steps >= 190) ? 100 : (byte)(steps >> 1);       // 0 to 100
    for (byte dev = 0; dev < NUMDEV; dev++)
    {
      byte pct;
      if (random(100) < seized) pct = 85 + random(16);             // steady
      else pct = (random(100) < 10) ? 0 : (35 + random(66));       // flicker or dropout
      shortBrightness(dev, pct);
    }
    return;
  }

  // ---- 3. burn-out and 4. the last LEDs hold ----
  if (!shortBurnInit)
  {
    shortLitNow = shortCountLit();
    shortKillGap = (shortLitNow > SHORT_KEEP) ? (unsigned int)((SHORT_BURN_END - SHORT_HAYWIRE_END) / (shortLitNow - SHORT_KEEP)) : 0;
    shortNextKill = SHORT_HAYWIRE_END + shortKillGap;
    shortBurnInit = true;
  }
  while (shortLitNow > SHORT_KEEP && shortKillGap != 0 && elapsed >= shortNextKill)
  {
    shortKillOne();
    shortLitNow--;
    shortNextKill += shortKillGap;
  }
  if (elapsed >= SHORT_BURN_END)
    while (shortLitNow > SHORT_KEEP) { shortKillOne(); shortLitNow--; }
  shortDraw();
  shortBrightness(CBI, 85 + random(16));
  shortBrightness(DATAPORT, 85 + random(16));
}

///////////////////////////////////
// Battery monitor: the three voltage LEDs in CBI column 5.
// Reads every VCC_INTERVAL ms: 8 readings averaged, then a slow running average (about 2 s)
// so a short sag under motor load does not blink the LEDs. An LED goes out when the voltage
// drops below its threshold and comes back only above threshold + VCC_HYST.
// The battery LEDs are on the CBI's Maxim chip, so anything that turns the CBI off (CBIOFF,
// ALLOFF, the D4 switch, the end of SHORT) turns them off too. That is on purpose, not an
// oversight. The reading keeps running while the CBI is off, so the LEDs show the current
// level as soon as it comes back on.
void getVCC()
{
  static unsigned long timeLast = 0;
  static bool started = false;               // false until the first reading
  static float vinAvg = 0.0;
  static bool ledOn[3] = {false, false, false};   // red, yellow, green
  const float thresholds[3] = {redVCC, yellowVCC, greenVCC};

  unsigned long now = millis();
  if (started && (now - timeLast) < VCC_INTERVAL) return;
  timeLast = now;

  unsigned int sum = 0;
  for (byte i = 0; i < 8; i++) sum += analogRead(analoginput);   // this must be between 0.0 and 5.0 - otherwise you'll let the blue smoke out of your Arduino
  value = sum >> 3;
  vout= (value * 5.0)/1024.0;  //voltage coming out of the voltage divider
  vin = vout / (R2/(R1+R2)); //voltage to display

  if (!started) vinAvg = vin;                // first reading: no history to average with
  else          vinAvg += (vin - vinAvg) * 0.125;

  for (byte i = 0; i < 3; i++)
  {
    if (!started)   ledOn[i] = (vinAvg >= thresholds[i]);
    else if (ledOn[i]) { if (vinAvg < thresholds[i]) ledOn[i] = false; }
    else if (vinAvg >= thresholds[i] + VCC_HYST) ledOn[i] = true;
  }
  started = true;

  lc.setLed(CBI,6,5,ledOn[2]);   // green
  lc.setLed(CBI,5,5,ledOn[1]);   // yellow
  lc.setLed(CBI,4,5,ledOn[0]);   // red
  //Reply.print("Volt Out = ");                                  // DEBUG CODE
  //Reply.print(vout, 1);   //Print float "vin" with 1 decimal   // DEBUG CODE
  //Reply.print("\tVolts Calc = ");                             // DEBUG CODE
  //Reply.println(vin, 1);   //Print float "vin" with 1 decimal   // DEBUG CODE
}
