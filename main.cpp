// JetOBD2 Smart Gauge - ESP32 CYD (ESP32-2432S028R), 320x240 landscape
// v1.0.16: sync icon while the Jet Honda APP is linked; all screen data goes to the app over USB (PIDS, TRIP, INFO, CODES, GRAPH).
// v1.3.0: wired only. OBD-II straight from a CAN module (the ESP32 CAN controller) and a K-line module (UART2): ISO 15765 CAN (11 / 29 bit, 500 / 250 kbit/s), ISO 9141-2 and ISO 14230 KWP2000 (both starts), found automatically;
//         no Bluetooth, no adapter. Faster reading (hardware ID filter, direct ECU requests, up to 6 PIDs per request) and a screen that draws the moment RPM / speed arrive.
// v1.3.1: the start-up logo is the still logo again (as before the app clip of v1.2.1; no intro_clip.h, about 0.9 MB of flash less).
// v1.3.2: faster USB link to the Jet Honda APP: MFB-LINK command BAUD 0x28 (the app asks for 460800 after connecting at 115200; the port goes back to 115200 after 2 s without a frame), app-link task polls every 1 ms.
// v1.3.3: cars / bikes that list only a few PIDs: vehicle speed is asked only when the car lists it (it starved every other value on CAN and slowed the K-line about 4x),
//         PIDs the car lists but never answers are tried again ever more rarely (one retry per 12 rounds at most), a missing PID in a combined CAN request no longer shrinks the request.
// v1.3.4: no lambda from the car: the AFR comes from the narrow band O2 voltage (PID 14, else 15) as an estimate, marked ~O2 on the screens.
// v1.3.5: the petrol AFR log opens on a zoom view: a small map of the whole table and a lens of 5 x 5 cells with the average AFR written in big figures (follows the car, tap to pick); the chip next to REC switches to the whole map.
// v1.3.6: the Jet Honda APP button is always on the top bar (dim = no app on the USB port, accent = linked, the icon turns while the app asks); a tap opens the new APP page: status, USB speed, last command, commands received, how to connect (USB only).
// v1.4.0: the Jet Honda APP link is Bluetooth LE again: the gauge is the Nordic UART server "Jet Smart Gauge" (MFB-LINK frames, no pairing code; the USB port still answers the same frames). The APP page shows the Bluetooth status and has the BT on/off chip (saved).
// v1.4.1: the Grid (Data, Main) shows every value the signal gives, 16 tiles a page with a page chip (tap = next page). CAN: the usual set, then every other reading the car lists (the metric list, then 27 more OBD-II readings: trims B2, EGR, purge, absolute load, cat B1S2, torque ...). K-line (Honda): the ECU readings and the trip / peak tiles, then boost / vacuum, fuel rate, fuel used, economy and more peaks worked out on the gauge. The page on screen is read at screen rate, the next page in the background.
// v1.5.12: SETUP: the Screen row (Normal / Flipped: the picture and the touch turned 180 degrees, for a gauge fitted upside down) is back as in v1.5.3: 5 rows of 28 px (Language, Shift, Colors, Screen, SPD CAL); saved as before (NVS "flip", default Normal). Nothing else changed.
// v1.5.11: Honda bikes: the automatic search (OBD-II mode) also asks for a Honda K-line ECU, once a sweep, when no CAN frame flies and no OBD-II start was answered; found = the Honda mode for this run (not saved), 30 s without an answer = back to the search.
//         A Honda motorcycle picked on the VEHICLE page switches to Honda K-line (saved), a car switches it back. A saved "lmode" wins over a leftover "conn". The table scan asks the known live tables (17, 20, 67, 70, D0, D1) even after 16 silent ones. Honda K-line speed is shown unfiltered.
// v1.5.10: SETUP: the BUS page and the VEHICLE page (brand, then model, or Auto from the VIN) are back as in v1.5.3; the CONNECT page of v1.5.4 .. v1.5.9 is gone, with its entries OBD2 K-line, OBD2 CAN bus and Honda CAN bus (all OBD-II automatic now). A saved "conn" becomes "lmode" once; the picked model is NVS "veh", its name is on the top bar; a CAN-only model (D-MAX 1.9 / MU-X 1.9) keeps the K-line wire silent.
// v1.5.9: Honda K-line page: "Set O2" + a tap on a raw byte marks the byte of the O2 sensor (NVS o2t / o2i; "Clear O2" clears it): volts = byte x 5 / 256 (an assumption) feed the narrow band estimate, so AFR "~O2" shows on the Dash, the Data page and in the AFR log; the picked table has its own place in the polling. No pick: the K wire timing is that of v1.5.8.
// v1.5.8: Honda K-line, table 0x17 (EXPERIMENTAL): battery, injector pulse and ignition advance are decoded too (guessed scales); K-line Data page: every live reading first, then trip / peaks; Dash: the ring centre steps speed -> trip km (K-line) / CRP volts -> AFR only (the "any reading" centre of v1.5.7 is gone), the 6 tiles stay free.
// v1.5.7: Dash: a tap on the ring steps the centre through every reading the vehicle reports (speed, CRP volts / trip km, AFR, then the list of the tiles), with its name and unit under it; wide numbers take a smaller font. A Honda ECU gives no lambda, so no AFR there. The app is told speed for the new readings.
// v1.5.6: Honda K-line (EXPERIMENTAL): table 0x11 empty but the scan found table 0x17 with 19+ bytes: RPM, coolant and throttle are read live from table 0x17 (the rest stays "--"); the K-line page says "table 11 is empty" instead of "check K wire" when the ECU does answer.
// v1.5.5: AFR FUEL (More page): AFR = lambda x the ratio of the chosen fuel (petrol 14.7, E10, E20, E85, LPG, CNG); another fuel starts a new AFR log. Less delay: a real step of the speed / lambda shows after two readings, the throttle and the lambda on
//         screen are asked more often on slow buses, only the changed 20 x 20 px cells go to the panel, a finger ends the frame being drawn, flash writes wait for a finished frame. A value that arrives during the snapshot never shows as "--".
// v1.5.4: SETUP: the Screen (upside down) row is gone, 4 taller rows; a saved upside-down setting is still applied. Less waste, nothing else changed on the gauge screens, in the app frames or on the bus: the large Thai bitmaps that are never drawn stay out of both images (about 260 KB of flash), a page only prepares what lies in the band being drawn,
//         one text buffer for all OBD-II answers instead of a heap block per request, the settings write only the keys that changed, smaller tables (about 2.7 KB of RAM), leftovers of the old adapter layer removed.
// v1.5.3: speed: SPD CAL on SETUP (-10 .. +10 %, to match a GPS) and a filter (one ECU sample at a time: spikes out, the 1 km/h steps smoothed, a standstill reads 0 at once); AFR: a measured lambda first (PID 24, else 34, else 28),
//         then the O2 voltage (~O2), the commanded lambda (PID 44) only as the last resort, marked CMD and never logged; the measured lambda is filtered per sample and read more often while an AFR is on screen; the log counts new samples only.
// v1.5.2: the AFR / CRP log is remembered: kept in flash (NVS "afrlog", saved every 90 s while it grows), back after a power cut, no longer wiped by a reconnect / the VIN being read again, only by CLEAR or another vehicle;
//         the petrol AFR log page is the whole map again (as v1.2.0 .. v1.3.4), the zoom view of v1.3.5 is gone.
// v1.5.1: two experimental bench modes on the Bus page: YAMAHA K-LINE (Y-DIS / KWP2000 / listen-only starts tried in turn, the raw bytes on screen, a provisional decode on that page only) and
//         YAMAHA CAN (listen-only sniffer, 500k / 250k / 1M / 125k, every ID with its bytes). Unverified on a real Yamaha: nothing from them reaches the gauge screens or the app.
// v1.5.0: the black-red theme is gone (black-blue only, no theme cards on SETUP); the manual bus picker (SETUP 2 PROTOCOL row) is gone: the bus is always found automatically (CAN / K-line).
// v1.4.9: Honda K-line: table 0x11 empty but the scan found tables with data: the gauge keeps the ECU awake and reads those tables round-robin, live; the K-line page shows the bytes of one table (tap = next table, changed bytes in colour; raw, not decoded).
// v1.4.8: Honda K-line: when the ECU answers table 0x11 with no data (n=0) the other tables 01..FF are scanned once (at most once a minute) and the K-line page shows which tables have data and the first bytes of the largest one (raw, not decoded).
// v1.4.7: K-line is searched every sweep again when no CAN frame flies (as in v1.4.5); no learning requests on K-line; Honda K-line asks the live table up to 3 times and shows why it failed (none / n=<len>).
// v1.4.6: the gauge learns which PIDs the ECU really answers (not only the ones it lists) in the background, remembers them per car (VIN) and shows them at once next time.
// v1.4.5: CRP (rail pressure) is shown in volts everywhere (Grid, ALL PIDS, dash tile); the CRP page keeps MPa as a reference.
// v1.4.4: PIDs an ECU answers without listing them (battery volts 42, rail pressure 23 / 59 on a diesel) are found by asking once; the support list is read past an early "no more" bit.
// v1.4.3: a car picked as CAN-only (Isuzu D-MAX 1.9 / MU-X 1.9) is searched on CAN only: the K-line start-up pulses are never sent on its OBD-II plug.
// v1.4.2: new logo (JetSmartGauge by Preaw Tuner): the start-up splash, the small logo on the SETUP, UPDATE pages (200 x 200 artwork in ui_assets.h, LOGO_PX).
// v1.0.15: Honda K-line board on the OBD2 / 6-pin plug (table protocol); AFR log (petrol), CRP log (diesel); USB link to the Jet Honda APP (MFB-LINK).
// OBD-II for Toyota / Honda / Isuzu / Mitsubishi / Nissan / Mazda (and any OBD-II car),
// demo mode, Thai/English UI, black-blue theme, boot logo.   Needs ui_assets.h next to this file.
#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <Preferences.h>
#if __has_include(<freertos/semphr.h>)
#include <freertos/semphr.h>
#endif
#include <esp_ota_ops.h>
#include <esp_partition.h>
#ifdef UPD_BUILD
// Updater image: Wi-Fi + TLS. (The gauge image has only the Bluetooth LE link to the Jet Honda APP since v1.4.0: OBD-II comes straight from the CAN / K-line modules.)
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "mbedtls/version.h"
#include "mbedtls/sha256.h"
#include <map>
#else
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#endif
#include <string>
#include "ui_assets.h"

#define FW_VERSION "v1.5.12"

TFT_eSPI tft;
SPIClass tsSPI(VSPI);
XPT2046_Touchscreen ts(33, 36);
Preferences prefs;


// ---------- settings ----------
static volatile bool demoMode = false;            // DEMO (SETUP 2): a simulated car for the bench. Never saved: after a restart the gauge is back on the real car
static bool warnOn = true, parkOn = true;

static bool afrRec = true;                       // REC of the petrol AFR map (the rpm tables always log)
static bool appBleOn = true;                     // the phone link over Bluetooth LE (Jet Honda APP, Nordic UART): off = no BLE advertising at all (APP page)
static bool colorful = true;                     // each reading in its own colour, rainbow tacho (off = the old white / blue look)
enum { D_TRIP = 300, D_AVGS, D_DRIVE, D_PKRPM, D_PKSPD, D_PKCOOL, D_MINB, D_TFUEL, D_ECOAVG, D_ECONOW, D_PKINT, D_MAXB };       // K-line mode: derived readings on the data page (trip, fuel, this drive's peaks)
static int shiftRpm = 6500, bright = 80, tankL = 44, fuelCal = 100;
static int spdCal = 1000;                              // v1.5.3: speed factor, % x10 (900 .. 1100): the ECU speed x this = the speed on the gauge (set against a GPS)
enum { FU_N = 6 };                               // v1.5.5: the fuel the AFR is shown for: AFR = lambda x its stoichiometric ratio ("fuel" in NVS, 0 = petrol). Diesel cars: always 14.7, as before
static const float FU_ST[FU_N] = {14.7f, 14.1f, 13.5f, 9.8f, 15.5f, 17.2f};
static const char* const FU_NM[FU_N] = {"Petrol 14.7", "E10 14.1", "E20 13.5", "E85 9.8", "LPG 15.5", "CNG 17.2"};
static uint8_t fuelSel = 0; static uint32_t fuelAt = 0;      // fuelAt: when it was last changed (the log waits until the choice stands)
static bool invScreen = false;                   // panel colour polarity (runtime INVON / INVOFF)
static uint8_t dashMain = 0;                      // dash centre: 0 speed, 1 CRP volts (K-line mode: trip km), 2 AFR ("dmain" in NVS; read it through dashSel())
static uint8_t slots[6] = {0, 1, 2, 3, 4, 5};
static bool firstRun = true;                     // nothing saved yet (every re-flash starts here)
static bool engineRan = false, screenOff = false;   // park screen: the engine has run since connecting / the backlight is off
static uint32_t rpmZeroAt = 0;

// ---------- vehicles (Thai market) ----------
enum { VF_D = 1, VF_H = 2, VF_T = 4, VF_M = 8, VF_C = 16 };    // diesel, hybrid, turbo, motorcycle, CAN-only car (v1.4.3: the K-line is never tried)
struct Model { uint8_t brand; const char* name; uint8_t flags; uint8_t tank; uint16_t cc; uint8_t redline; };   // redline in 100 rpm
static const char* const BRANDS[7] = {"TOYOTA", "HONDA", "ISUZU", "MITSUBISHI", "NISSAN", "MAZDA", "HONDA BIKE"};
static const int NBRAND = 7;
static const Model MODELS[] = {
  {0, "VIOS", 0, 42, 1496, 66}, {0, "YARIS", 0, 42, 1197, 66}, {0, "YARIS ATIV", 0, 42, 1197, 66}, {0, "ALTIS", 0, 55, 1798, 66},
  {0, "ALTIS HYBRID", VF_H, 43, 1798, 60}, {0, "CAMRY", 0, 60, 2494, 66}, {0, "CAMRY HYBRID", VF_H, 50, 2487, 60}, {0, "COROLLA CROSS", 0, 47, 1798, 66},
  {0, "FORTUNER", VF_D | VF_T, 80, 2393, 47}, {0, "HILUX REVO", VF_D | VF_T, 80, 2393, 47}, {0, "INNOVA", VF_D | VF_T, 55, 2393, 47}, {0, "COMMUTER", VF_D | VF_T, 70, 2755, 46},
  {1, "CITY", 0, 40, 1497, 68}, {1, "CITY TURBO", VF_T, 40, 998, 62}, {1, "CITY HEV", VF_H, 40, 1498, 62}, {1, "CIVIC", 0, 47, 1799, 68},
  {1, "CIVIC TURBO", VF_T, 47, 1498, 62}, {1, "JAZZ", 0, 40, 1497, 68}, {1, "BRIO", 0, 35, 1199, 66}, {1, "MOBILIO", 0, 42, 1497, 66},
  {1, "BR-V", 0, 42, 1497, 66}, {1, "HR-V", 0, 50, 1799, 66}, {1, "CR-V", 0, 58, 2356, 66}, {1, "ACCORD", 0, 56, 1998, 66},
  {2, "D-MAX 1.9", VF_D | VF_T | VF_C, 76, 1898, 48}, {2, "D-MAX 3.0", VF_D | VF_T, 76, 2999, 46}, {2, "D-MAX 2.5", VF_D | VF_T, 76, 2499, 46},
  {2, "MU-X 1.9", VF_D | VF_T | VF_C, 80, 1898, 48}, {2, "MU-X 3.0", VF_D | VF_T, 80, 2999, 46}, {2, "MU-7", VF_D | VF_T, 65, 2999, 46},
  {3, "TRITON 2.4", VF_D | VF_T, 75, 2442, 46}, {3, "TRITON 2.5", VF_D | VF_T, 75, 2477, 46}, {3, "PAJERO SPORT", VF_D | VF_T, 68, 2442, 46},
  {3, "PAJERO 3.2", VF_D | VF_T, 88, 3200, 45}, {3, "MIRAGE", 0, 35, 1193, 66}, {3, "ATTRAGE", 0, 42, 1193, 66},
  {3, "XPANDER", 0, 45, 1499, 66}, {3, "LANCER EX", 0, 59, 1998, 68}, {3, "OUTLANDER PHEV", VF_H, 45, 2360, 58},
  {4, "ALMERA 1.0T", VF_T, 41, 999, 62}, {4, "ALMERA 1.2", 0, 41, 1198, 66}, {4, "MARCH", 0, 41, 1198, 66}, {4, "NOTE", 0, 41, 1198, 66},
  {4, "NOTE E-POWER", VF_H, 41, 1198, 60}, {4, "KICKS E-POWER", VF_H, 41, 1198, 60}, {4, "SYLPHY", 0, 52, 1598, 66}, {4, "TEANA", 0, 68, 1997, 66},
  {4, "X-TRAIL", 0, 60, 1997, 66}, {4, "NAVARA", VF_D | VF_T, 80, 2488, 45}, {4, "TERRA", VF_D | VF_T, 80, 2298, 45},
  {5, "MAZDA 2", 0, 44, 1496, 66}, {5, "MAZDA 2 DIESEL", VF_D | VF_T, 44, 1498, 52}, {5, "MAZDA 3", 0, 51, 1998, 66}, {5, "CX-3", 0, 48, 1998, 66},
  {5, "CX-30", 0, 51, 1998, 66}, {5, "CX-5", 0, 56, 1998, 66}, {5, "CX-5 DIESEL", VF_D | VF_T, 58, 2191, 52}, {5, "CX-8", VF_D | VF_T, 74, 2191, 52},
  {5, "MAZDA 6", 0, 62, 1998, 66}, {5, "BT-50 1.9", VF_D | VF_T, 80, 1898, 48}, {5, "BT-50 3.2", VF_D | VF_T, 80, 3198, 46}, {5, "MX-5", 0, 45, 1998, 72},
  {6, "WAVE 110", VF_M, 4, 109, 90},
  {6, "WAVE 110i", VF_M, 4, 109, 90},
  {6, "WAVE 125i", VF_M, 4, 125, 90},
  {6, "SUPER CUB", VF_M, 4, 109, 90},
  {6, "C125", VF_M, 4, 125, 90},
  {6, "SCOOPY i", VF_M, 4, 110, 90},
  {6, "LEAD 125", VF_M, 6, 125, 90},
  {6, "CLICK 125", VF_M, 5, 125, 90},
  {6, "CLICK 160", VF_M, 6, 157, 95},
  {6, "GIORNO+", VF_M, 5, 125, 90},
  {6, "PCX 160", VF_M, 8, 157, 95},
  {6, "ADV 160", VF_M, 8, 157, 95},
  {6, "ADV 350", VF_M, 12, 330, 85},
  {6, "FORZA 350", VF_M, 12, 330, 85},
  {6, "GROM", VF_M, 6, 125, 95},
  {6, "MONKEY", VF_M, 6, 125, 95},
  {6, "CB150R", VF_M, 12, 149, 110},
  {6, "CBR150R", VF_M, 12, 149, 115},
  {6, "CBR250RR", VF_M, 15, 249, 140},
  {6, "CB300R", VF_M, 10, 286, 105},
  {6, "CBR300R", VF_M, 13, 286, 105},
  {6, "CB500X", VF_M, 18, 471, 95},
  {6, "CBR500R", VF_M, 17, 471, 95},
  {6, "NX500", VF_M, 18, 471, 95},
  {6, "CB650R", VF_M, 15, 649, 120},
  {6, "CBR650R", VF_M, 15, 649, 120},
  {6, "CBR600RR", VF_M, 18, 599, 150},
  {6, "CBR1000RR-R", VF_M, 16, 999, 150},
  {6, "CB1000R", VF_M, 16, 998, 115},
  {6, "CB1100RS", VF_M, 17, 1140, 85},
  {6, "CB1300 SUPER 4", VF_M, 21, 1284, 90},
  {6, "CB1300 BOL D'OR", VF_M, 21, 1284, 90},
  {6, "CT125", VF_M, 5, 125, 90},
  {6, "CRF300L", VF_M, 8, 286, 95},
  {6, "CRF300 RALLY", VF_M, 13, 286, 95},
  {6, "CRF450RL", VF_M, 8, 449, 95},
  {6, "NC750X", VF_M, 14, 745, 70},
  {6, "X-ADV 750", VF_M, 13, 745, 70},
  {6, "AFRICA TWIN", VF_M, 19, 1084, 75},
  {6, "AFRICA TWIN AS", VF_M, 25, 1084, 75},
  {6, "REBEL 300", VF_M, 11, 286, 105},
  {6, "REBEL 500", VF_M, 11, 471, 85},
  {6, "REBEL 1100", VF_M, 12, 1084, 75},
  {6, "GB350C", VF_M, 15, 348, 65},
  {6, "NT1100", VF_M, 20, 1084, 75},
  {6, "GOLD WING", VF_M, 21, 1833, 65},
};
static const int NMODEL = sizeof(MODELS) / sizeof(MODELS[0]);
static int vehModel = -1;                        // chosen model (index into MODELS) or -1 = automatic (VIN)

// ---- v1.0.4: screen flip, motorcycle auto detection ----
static int autoModel = -1;                       // bike model taught by an earlier pick for this VIN code (-1 = none)
static bool autoBike = false;                    // the VIN says this is a motorcycle (saved, so the scale is right before the car answers)
static bool flipScr = false;                     // screen turned 180 degrees (gauge fitted upside down): the Screen row on SETUP; applied by applyFlip(), at boot (initPanel) and to the touch
struct VMap { char c[6]; uint8_t m; };            // VIN characters 4-8 (model / type code) -> model the owner picked for them
static VMap vmap[8]; static int nvmap = 0, vmapNext = 0;
static volatile bool vinNew = false;             // a VIN was read: loop() applies it
static int effModel() { return vehModel >= 0 ? vehModel : autoModel; }
static bool canOnlyCar() { return vehModel >= 0 && (MODELS[vehModel].flags & VF_C) != 0; }   // the owner picked a car that has CAN only (Isuzu 1.9): the K-line wire is never driven, so no start-up pulse can reach the ECUs

// VIN world-manufacturer codes -> brand (0..5 = a brand above, 100+ = another make that is only named)
struct Wmi { const char* w; uint8_t brand; };
static const char* const OTHER[] = {"FORD", "SUZUKI", "MG", "CHEVROLET", "SUBARU", "BMW", "HINO", "GWM", "BENZ", "VOLVO", "KIA", "HYUNDAI"};
static const Wmi WMIS[] = {
  {"MR0", 0}, {"MR1", 0}, {"MR2", 0}, {"JT", 0}, {"4T1", 0}, {"2T1", 0}, {"5TD", 0}, {"MHF", 0}, {"SB1", 0},
  {"MLH", 6}, {"JH2", 6}, {"ME4", 6}, {"MRH", 1}, {"JHM", 1}, {"JH1", 1}, {"1HG", 1}, {"2HG", 1}, {"19X", 1}, {"SHH", 1}, {"MHR", 1}, {"LHG", 1},
  {"MPA", 2}, {"MP1", 2}, {"JAA", 2}, {"JAB", 2}, {"JAL", 2}, {"JAC", 2},
  {"MMA", 3}, {"MMB", 3}, {"MMC", 3}, {"MMD", 3}, {"MMT", 3}, {"ML3", 3}, {"JA3", 3}, {"JA4", 3}, {"JA7", 3}, {"JMB", 3}, {"JMY", 3}, {"JMA", 3},
  {"MNT", 4}, {"MDH", 4}, {"JN1", 4}, {"JN6", 4}, {"JN8", 4}, {"SJN", 4}, {"3N1", 4}, {"1N4", 4},
  {"MM0", 5}, {"MM6", 5}, {"MM7", 5}, {"MM8", 5}, {"MP2", 5}, {"JM1", 5}, {"JM2", 5}, {"JM6", 5}, {"JM7", 5}, {"JMZ", 5}, {"JM0", 5}, {"3MZ", 5}, {"3MV", 5},
  {"MNA", 100}, {"MNB", 100}, {"MNC", 100}, {"MPB", 100}, {"MMS", 101}, {"MML", 102}, {"MMM", 103}, {"MMR", 104}, {"MMF", 105}, {"WBA", 105},
  {"MNK", 106}, {"MNU", 107}, {"WDB", 108}, {"WDD", 108}, {"YV1", 109}, {"KNA", 110}, {"KMH", 111},
};
static int brandFromVin(const char* vin) {
  if (strlen(vin) < 3) return -1;
  for (const Wmi& w : WMIS) { if (!strncmp(vin, w.w, strlen(w.w))) return w.brand; }
  return -1;
}
static const char* brandName(int b) { return b >= 0 && b < 7 ? BRANDS[b] : (b >= 100 && b - 100 < (int)(sizeof(OTHER) / sizeof(OTHER[0])) ? OTHER[b - 100] : ""); }
// model name from the VIN where the code is known (Mazda Thailand: characters 4-5)
static const char* modelFromVin(int brand, const char* vin) {
  if (brand != 5 || strlen(vin) < 11) return "";
  char a = vin[3], b = vin[4];
  if (a == 'D' && (b == 'J' || b == 'E' || b == 'W')) return "MAZDA 2";
  if (a == 'B' && strchr("MNPLK", b)) return "MAZDA 3";
  if (a == 'G' && (b == 'J' || b == 'H' || b == 'L')) return "MAZDA 6";
  if (a == 'K' && (b == 'E' || b == 'F')) return "CX-5";
  if (a == 'D' && b == 'K') return "CX-3";
  if (a == 'D' && b == 'M') return "CX-30";
  if (a == 'N' && b == 'D') return "MX-5";
  return "";
}

// ---------- PID table (Mode 01) ----------
struct Pid { uint8_t id; const char* name; const char* unit; uint8_t dec; float mn, mx; char drv; };
static const Pid PIDS[] = {
  {0x03, "Fuel system status", "", 0, 2, 2, 'c'}, {0x04, "Calculated engine load", "%", 0, 0, 100, 'l'},
  {0x05, "Coolant temperature", "C", 0, 40, 88, 't'}, {0x06, "Short fuel trim B1", "%", 1, -6, 6, 'o'},
  {0x07, "Long fuel trim B1", "%", 1, 1, 3, 'c'}, {0x08, "Short fuel trim B2", "%", 1, -6, 6, 'o'},
  {0x09, "Long fuel trim B2", "%", 1, 1, 3, 'c'}, {0x0A, "Fuel pressure", "kPa", 0, 250, 380, 'l'},
  {0x0B, "Intake manifold pressure", "kPa", 0, 32, 98, 'l'}, {0x0C, "Engine speed", "rpm", 0, 0, 7000, 'r'},
  {0x0D, "Vehicle speed", "km/h", 0, 0, 110, 's'}, {0x0E, "Timing advance", "deg", 0, 8, 34, 'l'},
  {0x0F, "Intake air temp", "C", 0, 30, 38, 't'}, {0x10, "Mass air flow", "g/s", 1, 2, 24, 'l'},
  {0x11, "Throttle position", "%", 0, 8, 50, 'l'}, {0x14, "O2 B1S1 voltage", "V", 2, 0.1f, 0.9f, 'o'},
  {0x15, "O2 B1S2 voltage", "V", 2, 0.55f, 0.75f, 'c'}, {0x18, "O2 B2S1 voltage", "V", 2, 0.1f, 0.9f, 'o'},
  {0x19, "O2 B2S2 voltage", "V", 2, 0.55f, 0.75f, 'c'}, {0x1F, "Run time since start", "s", 0, 0, 3600, 'k'},
  {0x21, "Distance with MIL on", "km", 0, 0, 0, 'c'}, {0x22, "Fuel rail pressure (rel)", "kPa", 0, 300, 420, 'c'},
  {0x23, "CRP (rail pressure, gauge)", "kPa", 0, 6000, 6500, 'c'}, {0x24, "O2 B1S1 lambda", "", 2, 0.97f, 1.03f, 'o'},
  {0x25, "O2 B1S2 lambda", "", 2, 0.97f, 1.03f, 'o'}, {0x28, "O2 B2S1 lambda", "", 2, 0.97f, 1.03f, 'o'},
  {0x2C, "Commanded EGR", "%", 0, 0, 18, 'l'}, {0x2D, "EGR error", "%", 1, -3, 3, 'o'},
  {0x2E, "Commanded evap purge", "%", 0, 0, 40, 'l'}, {0x2F, "Fuel tank level", "%", 0, 62, 62, 'c'},
  {0x30, "Warm-ups since clear", "", 0, 41, 41, 'c'}, {0x31, "Distance since clear", "km", 0, 312, 312, 'c'},
  {0x32, "Evap vapor pressure", "Pa", 0, -300, 300, 'o'}, {0x33, "Barometric pressure", "kPa", 0, 100, 100, 'c'},
  {0x34, "O2 B1S1 current", "mA", 2, -2, 2, 'o'}, {0x3C, "Catalyst temp B1S1", "C", 0, 200, 612, 't'},
  {0x3D, "Catalyst temp B2S1", "C", 0, 200, 612, 't'}, {0x3E, "Catalyst temp B1S2", "C", 0, 180, 540, 't'},
  {0x3F, "Catalyst temp B2S2", "C", 0, 180, 540, 't'}, {0x42, "Control module voltage", "V", 1, 13.8f, 14.3f, 'o'},
  {0x43, "Absolute load", "%", 0, 15, 85, 'l'}, {0x44, "Commanded lambda", "", 2, 0.97f, 1.03f, 'o'},
  {0x45, "Relative throttle", "%", 0, 0, 45, 'l'}, {0x46, "Ambient air temp", "C", 0, 32, 32, 'c'},
  {0x47, "Absolute throttle B", "%", 0, 8, 50, 'l'}, {0x48, "Absolute throttle C", "%", 0, 8, 50, 'l'},
  {0x49, "Accelerator pedal D", "%", 0, 5, 55, 'l'}, {0x4A, "Accelerator pedal E", "%", 0, 5, 55, 'l'},
  {0x4B, "Accelerator pedal F", "%", 0, 5, 55, 'l'}, {0x4C, "Commanded throttle", "%", 0, 8, 50, 'l'},
  {0x4D, "Time with MIL on", "min", 0, 0, 0, 'c'}, {0x4E, "Time since codes cleared", "min", 0, 420, 420, 'c'},
  {0x51, "Fuel type", "", 0, 1, 1, 'c'}, {0x52, "Ethanol fuel", "%", 0, 0, 0, 'c'},
  {0x53, "Evap vapor pressure (abs)", "kPa", 1, 99, 101, 'o'}, {0x54, "Evap vapor pressure (alt)", "Pa", 0, -300, 300, 'o'},
  {0x55, "Short 2nd O2 trim B1", "%", 1, -6, 6, 'o'}, {0x56, "Long 2nd O2 trim B1", "%", 1, 1, 3, 'c'},
  {0x57, "Short 2nd O2 trim B2", "%", 1, -6, 6, 'o'}, {0x58, "Long 2nd O2 trim B2", "%", 1, 1, 3, 'c'},
  {0x59, "CRP (rail pressure, abs)", "kPa", 0, 6000, 6500, 'c'}, {0x5A, "Relative accel pedal", "%", 0, 5, 55, 'l'},
  {0x5B, "Hybrid battery life", "%", 0, 60, 60, 'c'}, {0x5C, "Engine oil temp", "C", 0, 35, 92, 't'},
  {0x5D, "Fuel injection timing", "deg", 1, -2, 8, 'l'}, {0x5E, "Engine fuel rate", "L/h", 1, 0.8f, 9, 'l'},
  {0x61, "Driver demand torque", "%", 0, 5, 60, 'l'}, {0x62, "Actual engine torque", "%", 0, 5, 60, 'l'},
  {0x63, "Engine reference torque", "Nm", 0, 130, 130, 'c'}, {0x74, "Turbo speed", "rpm", 0, 0, 90000, 'r'},
  {0x78, "Exhaust gas temp B1S1", "C", 0, 120, 480, 't'}, {0x79, "Exhaust gas temp B2S1", "C", 0, 120, 480, 't'},
  {0xA6, "Odometer", "km", 1, 123456, 123456, 'c'},
};
static const int NPID = sizeof(PIDS) / sizeof(PIDS[0]);

static float pv[256];
static volatile uint32_t dataSeq = 0;                // counts new readings of RPM, speed and everything on screen: the screen loop draws a frame at once when it moves
static bool psup[256]; static uint8_t want[256];     // want: 0 no, 1 background, 2 on screen
static volatile bool wantsDirty = false;             // the PID list of the car is known (or changed): the screen loop makes the want list again
static uint32_t page[256];
static const uint8_t V_LAM = 0xF2, V_SPD0 = 0xF3;      // v1.5.3: gauge-only readings next to 0xF1 (no OBD-II PIDs): the measured lambda, filtered / the speed exactly as the ECU sent it (pv[0x0D] is the calibrated, filtered one)
static volatile bool klAuto = false;      // v1.5.11: linkMode 1 was chosen by the automatic search: this run only, "lmode" stays 0 in NVS
static volatile bool hkFound = false, hkGone = false;     // v1.5.11: obdTask -> loop(): the search met a Honda K-line ECU / that ECU has been silent for a while
static volatile uint8_t linkMode = 0;     // 0 = OBD-II over the CAN / K-line modules (v1.3.0), 1 = Honda K-line table protocol on the UART pins (v1.0.13), 2 = YAMAHA K-LINE, 3 = YAMAHA CAN (v1.5.1: experimental bench modes, raw bytes on the Bus page only)
static volatile int linkState = 0;        // 0 demo, 1 searching for a bus / connecting, 2 connected
static volatile bool mil = false;
static volatile int dtcCount = 0;
static volatile int protoNum = 0;         // bus in use: 3 ISO 9141-2, 4 / 5 KWP2000, 6..9 CAN (0 = not connected)
static volatile bool ecuDiesel = false, ecuDieselKnown = false, ecuHybrid = false;
static char vinBuf[20] = "";
static int vinBrand = -1;
static char carBuf[28] = "";              // short name for the header (auto: from VIN)
static char ecuName[24] = "", calId[20] = "";

// fault codes shared between UI and OBD task
struct DtcRec { char code[6]; uint8_t pend; };
static DtcRec codeList[24];
static volatile int codeCount = 0, codeState = 0, req = 0;
// readiness monitors (PID 01): bit set = supported / bit set = not complete (see updateMonitors)
static volatile uint32_t monRaw = 0; static volatile bool monValid = false;
// freeze frame (Mode 02)
static char frzCode[6] = ""; static float frzVal[12]; static bool frzOk[12]; static volatile int frzState = 0;   // 0 none, 1 reading, 2 done, 3 no data
// ---------- wired buses (v1.3.0): OBD-II straight from the board, no adapter, no Bluetooth ----------
// CAN: the ESP32's own CAN controller (TWAI) + a CAN transceiver module on CAN_TX / CAN_RX (the module's RX / TX pins).
// K-line: UART2 + a K-line module on KL_TX / KL_RX (the pins the Honda K-line mode uses too).
// The OBD-II code further down still works with request / answer text, so elmQuery() runs the request on the bus and answers in the ELM327 layout
// (hex without spaces, one line per message, "NO DATA" when the bus is alive but silent), and parseMsgs() reads it as before.
#include "driver/twai.h"
#include "driver/gpio.h"
#ifndef CAN_TX
#define CAN_TX 17                                    // here -> CAN module RX   (GPIO17, one of the RGB-LED pads of the CYD)
#endif
#ifndef CAN_RX
#define CAN_RX 16                                    // CAN module TX -> here   (GPIO16)
#endif
#ifndef KL_RX
#define KL_RX 22                                     // K-line module TX -> here (the module's 3.3 V logic output; GPIO22 = CN1 yellow/blue wire)
#endif
#ifndef KL_TX
#define KL_TX 27                                     // here -> K-line module RX
#endif
static uint8_t canPinSel = 0;                        // 0: the CAN module sits on CAN_TX / CAN_RX, 1: on the CN1 plug (GPIO27 / 22, as in the supplier's wiring sheet; then the K-line is not available)
static int canTxPin() { return canPinSel ? KL_TX : CAN_TX; }
static int canRxPin() { return canPinSel ? KL_RX : CAN_RX; }
static volatile bool reconnectReq = false;           // Setup changed the bus / protocol / demo: the link is made again
static bool lReq = false;                            // v1.4.6: a background learning request is on the bus (its silence says nothing about the link: no fast-timing / direct-request bookkeeping)
static void klOpen(uint32_t baud = 10400); static void klClose();
static uint8_t pidLen(uint8_t id);
static inline int wh(char c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; }
static void wHex(String& o, const uint8_t* p, int n) { static const char* H = "0123456789ABCDEF"; for (int i = 0; i < n; i++) { o += H[p[i] >> 4]; o += H[p[i] & 15]; } o += '\r'; }

static bool wUp = false;                             // a bus is up and the car answered 0100
static uint8_t wProto = 0;                           // 3 ISO 9141-2, 4 KWP2000 (5 baud start), 5 KWP2000 (fast start), 6..9 CAN 11 / 29 bit at 500 / 250 kbit/s
static uint32_t wLastRx = 0;                         // time of the last good answer from the car
static volatile uint16_t wRtt = 0;                   // round trip of the last request (ms x 10): request out -> answer complete
static volatile uint32_t wEcuId = 0;                 // CAN: response ID of the engine ECU (0x7E8 ...), K-line: its address

// ---- CAN ----
static bool canWatching = false, kWoke = false;                // canWatching: the CAN controller listens (nothing sent) while the K-line is tried; kWoke: it saw a frame, the car is awake
static bool canUp = false, canExt = false, canPhys = true; static uint32_t canEcu = 0; static uint8_t canPhysMiss = 0;
static int canTxUsed = -1, canRxUsed = -1;                       // the pins the controller was started on (the pin choice may change while it runs)
static void canPinsIdle() {                                      // TX rests high (recessive: the transceiver must never be held dominant), RX is an input; the pins are plain GPIO again
  int tx = canTxUsed >= 0 ? canTxUsed : canTxPin(), rx = canRxUsed >= 0 ? canRxUsed : canRxPin();
  gpio_reset_pin((gpio_num_t)tx); pinMode(tx, OUTPUT); digitalWrite(tx, HIGH);
  gpio_reset_pin((gpio_num_t)rx); pinMode(rx, INPUT_PULLUP);
  canTxUsed = canRxUsed = -1;
}
static void canStop() { canWatching = false; if (canUp) { twai_stop(); twai_driver_uninstall(); canUp = false; canPinsIdle(); } }
static bool canStart(bool k250, bool ext, bool listenOnly, bool filter) {
  canStop();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)canTxPin(), (gpio_num_t)canRxPin(), listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.tx_queue_len = 4; g.rx_queue_len = 48;
  twai_timing_config_t t500 = TWAI_TIMING_CONFIG_500KBITS(), t250 = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (filter) {                                                  // the hardware only lets the ECU answers in (0x7E8..0x7EF, or 0x18DAF1xx): the car's busy broadcast traffic never reaches the CPU
    f.single_filter = true;
    if (!ext) { f.acceptance_code = (uint32_t)0x7E8 << 21; f.acceptance_mask = ~((uint32_t)0x7F8 << 21); }
    else { f.acceptance_code = (uint32_t)0x18DAF100u << 3; f.acceptance_mask = (uint32_t)0x7FF; }
  }
  canTxUsed = canTxPin(); canRxUsed = canRxPin();
  if (twai_driver_install(&g, k250 ? &t250 : &t500, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
  canUp = true; canExt = ext; return true;
}
static bool canAlive() {
  if ((uint32_t)(millis() - wLastRx) < 4000) return true;
  twai_status_info_t s;
  return canUp && twai_get_status_info(&s) == ESP_OK && s.state == TWAI_STATE_RUNNING && s.tx_error_counter < 64 && s.rx_error_counter < 64;
}
static void canHeal() {                                          // a lonely transmit (nobody acknowledges) can end in bus-off: start the controller again
  twai_status_info_t s;
  if (!canUp || twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
    for (int i = 0; i < 40; i++) { vTaskDelay(2); if (twai_get_status_info(&s) == ESP_OK && s.state == TWAI_STATE_STOPPED) break; }
    twai_start();
  } else if (s.state == TWAI_STATE_STOPPED) twai_start();
}
static bool canTx(uint32_t id, bool ext, const uint8_t* d, int n) {
  twai_message_t m; memset(&m, 0, sizeof m);
  m.identifier = id; m.extd = ext ? 1 : 0; m.data_length_code = 8;
  memcpy(m.data, d, n > 8 ? 8 : n);
  return twai_transmit(&m, pdMS_TO_TICKS(15)) == ESP_OK;
}
static bool canIsResp(uint32_t id, bool ext) { return ext ? (id & 0x1FFFFF00u) == 0x18DAF100u : (id >= 0x7E8 && id <= 0x7EF); }
static uint32_t canReqFor(uint32_t respId, bool ext) { return ext ? (0x18DA0000u | ((respId & 0xFF) << 8) | 0xF1u) : respId - 8; }   // physical request ID of the ECU that answered with respId
struct TpSlot { uint32_t id; uint16_t total, got; uint8_t sn; bool act; uint8_t b[46]; };
static TpSlot tpS[4];
// One request on CAN: rq = service + data (up to 7 bytes), sent as a single frame. Returns the number of complete answers (ISO 15765-2 frames put together), the answers as text lines in o.
// maxMsgs: 0 = take everything that comes (stop after a short silence), n = stop at the n-th answer (the ELM327's "count" digit). firstTmo = how long to wait for the first answer (ms).
// The engine ECU is asked directly (its own request ID) once it is known and one answer is wanted; everything else goes to all ECUs (0x7DF / 0x18DB33F1).
static int canExec(const uint8_t* rq, int rn, int maxMsgs, uint32_t firstTmo, String& o) {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {}                       // frames that are left from before
  bool phys = canPhys && canEcu && maxMsgs == 1 && (rq[0] == 0x01 || rq[0] == 0x02);
  uint32_t rid = phys ? canReqFor(canEcu, canExt) : (canExt ? 0x18DB33F1u : 0x7DFu);
  uint8_t f[8]; memset(f, 0, sizeof f); f[0] = (uint8_t)rn; memcpy(f + 1, rq, rn);
  uint32_t tSent = millis();
  if (!canTx(rid, canExt, f, 8)) { canHeal(); if (!canTx(rid, canExt, f, 8)) return 0; }
  memset(tpS, 0, sizeof tpS);
  uint32_t deadline = tSent + firstTmo, lastAct = tSent, best = 0; int nm = 0; bool anyAct = false;
  for (;;) {
    uint32_t now = millis();
    int32_t left = (int32_t)(deadline - now);
    if (nm > 0 && !anyAct) { int32_t q = (int32_t)(lastAct + 18 - now); if (q < left) left = q; }          // answers are in: wait for stragglers (other ECUs) for 18 ms only
    if (left <= 0) break;
    esp_err_t re = twai_receive(&m, pdMS_TO_TICKS(left));
    if (re != ESP_OK) { if (re != ESP_ERR_TIMEOUT) vTaskDelay(1); continue; }                              // a timeout re-checks the clock above
    if (m.rtr || (bool)m.extd != canExt || m.data_length_code < 1 || !canIsResp(m.identifier, canExt)) continue;
    now = millis(); lastAct = now;
    int si = -1; for (int i = 0; i < 4; i++) if (tpS[i].act && tpS[i].id == m.identifier) si = i;
    uint8_t pci = m.data[0] >> 4; const uint8_t* pd = nullptr; int pl = 0; uint8_t msgBuf[46]; bool done = false;
    if (pci == 0) { pl = m.data[0] & 15; if (pl == 0 || pl > m.data_length_code - 1 || pl > 7) continue; pd = m.data + 1; done = true; }
    else if (pci == 1) {
      if (m.data_length_code < 8) continue;
      if (si < 0) for (int i = 0; i < 4; i++) if (!tpS[i].act) { si = i; break; }
      if (si < 0) continue;
      TpSlot& s = tpS[si]; s.act = true; s.id = m.identifier; s.total = (uint16_t)(((m.data[0] & 15) << 8) | m.data[1]); s.got = 6; s.sn = 1;
      memcpy(s.b, m.data + 2, 6);
      uint8_t fc[8] = {0x30, 0, 0, 0, 0, 0, 0, 0};                                                         // flow control: send everything, no pause
      canTx(canReqFor(m.identifier, canExt), canExt, fc, 8);
    } else if (pci == 2) {
      if (si < 0) continue;
      TpSlot& s = tpS[si];
      if ((m.data[0] & 15) != s.sn) { s.act = false; continue; }                                           // a frame was lost
      s.sn = (uint8_t)((s.sn + 1) & 15);
      int take = m.data_length_code - 1; if (take > s.total - s.got) take = s.total - s.got;
      for (int i = 0; i < take; i++) { int at = s.got + i; if (at < (int)sizeof s.b) s.b[at] = m.data[1 + i]; }
      s.got = (uint16_t)(s.got + take);
      if (s.got >= s.total) { pl = s.total > sizeof s.b ? (int)sizeof s.b : s.total; memcpy(msgBuf, s.b, pl); pd = msgBuf; done = true; s.act = false; }
    } else continue;
    anyAct = false; for (int i = 0; i < 4; i++) if (tpS[i].act) anyAct = true;
    if (!done) continue;
    if (pl >= 3 && pd[0] == 0x7F && pd[2] == 0x78) { if ((int32_t)(deadline - now) < 1500) deadline = now + 1500; continue; }   // "response pending": the ECU is busy, wait for the real answer
    wHex(o, pd, pl); nm++;
    if (pd[0] == (uint8_t)(rq[0] + 0x40) && (best == 0 || m.identifier < best)) best = m.identifier;
    if (maxMsgs && nm >= maxMsgs) break;
  }
  if (nm) {
    wLastRx = millis(); wRtt = (uint16_t)((wLastRx - tSent) * 10);
    if (!canEcu && best) { canEcu = best; wEcuId = best; }
    if (phys) canPhysMiss = 0;
  } else if (phys && !lReq && ++canPhysMiss >= 3) { canPhys = false; }     // the engine ECU does not take direct requests: all ECUs are asked from now on
  return nm;
}

// ---- K-line (ISO 9141-2 and ISO 14230-4 / KWP2000) ----
#define K_P3_STD 60                                              // pause between an answer and the next request: the standard says 55 ms from the END of the ECU's last byte; a little margin on top
static bool kGarbled = false;                                    // the last K-line request got a complete frame that did not add up (the caller may simply ask again)
static uint8_t kProto = 0, kEcuAddr = 0x10; static uint32_t kLast = 0; static uint16_t kP3 = K_P3_STD, kP3Ok = 0; static bool kP3Lock = false; static uint8_t kP3Miss = 0;
static void kNote(bool ok) {                                     // time between an answer and the next request (P3): the standard is 55 ms; most ECUs take 30 and then 12 ms.
  if (kP3Lock) return;                                           // two misses while the pause was shortened: back one step, and it stays there
  if (ok) { if (kP3 > 12 && ++kP3Ok >= 24) { kP3 = kP3 > 30 ? 30 : 12; kP3Ok = 0; kP3Miss = 0; } }
  else { kP3Ok = 0; if (kP3 < K_P3_STD && ++kP3Miss >= 2) { kP3 = kP3 <= 12 ? 30 : K_P3_STD; kP3Lock = true; } }       // (a miss is followed by a late, successful request: only the sum of misses counts, not a run of them)
}
static int kFrame(const uint8_t* d, int dn, uint8_t* f) {         // header + data + checksum
  int n = 0;
  if (kProto == 3) { f[n++] = 0x68; f[n++] = 0x6A; f[n++] = 0xF1; } else { f[n++] = (uint8_t)(0xC0 | dn); f[n++] = 0x33; f[n++] = 0xF1; }
  memcpy(f + n, d, dn); n += dn;
  uint8_t s = 0; for (int i = 0; i < n; i++) s = (uint8_t)(s + f[i]);
  f[n++] = s; return n;
}
static int kExpect(const uint8_t* rq, int rn) {                  // ISO 9141-2 frames have no length byte: for a PID we know the length of the answer, so it is complete at once (-1 = the pause after the last byte ends it)
  if (rq[0] != 0x01 || rn != 2) return -1;
  uint8_t p = rq[1];
  if ((p & 0x1F) == 0 || p == 0x01) return 6;
  uint8_t l = pidLen(p); return l ? 2 + l : -1;
}
static bool abortWait();
// One request on the K-line. The reply frames are cut out of the byte stream (the board repeats our own bytes first: skipped), checked and written to o as text lines.
static int kExec(const uint8_t* rq, int rn, int maxMsgs, uint32_t firstTmo, String& o) {
  uint32_t el = (uint32_t)(millis() - kLast); if (el < kP3) { vTaskDelay(kP3 - el); if (abortWait()) return 0; }      // (v1.5.5: another connection was picked during the pause: nothing more is sent)
  klOpen();
  uint8_t f[72]; int fn = kFrame(rq, rn, f);
  uint32_t tSent = millis();
  Serial2.write(f, fn);
  static uint8_t a[200]; int k = 0, pos = -1, nm = 0, expd = kExpect(rq, rn); bool garbled = false;
  uint32_t deadline = tSent + firstTmo + (uint32_t)fn, tLast = tSent;
  int want = maxMsgs ? maxMsgs : 1; uint32_t settle = maxMsgs ? (rn > 2 ? 30u : 0u) : 60u;
  int need = 0, have = 0; if (maxMsgs && rn > 2 && rq[0] == 0x01) for (int i = 1; i < rn; i++) need += 1 + pidLen(rq[i]);      // v1.5.5: a combined request is complete when every PID is in: no 30 ms of listening for more
  for (;;) {
    bool got = false;
    while (Serial2.available() && k < (int)sizeof a) { a[k++] = (uint8_t)Serial2.read(); got = true; }
    uint32_t now = millis(); if (got) tLast = now;
    if (pos < 0 && k >= 1) { if (a[0] != f[0]) pos = 0; else if (k >= fn) pos = memcmp(a, f, fn) ? 0 : fn; }
    while (pos >= 0 && pos < k) {
      int avail = k - pos, L, hdr = 3;
      if (kProto != 3) {
        if (avail < 2) break;                                                                           // the second byte (target address) has not arrived yet
        if (a[pos + 1] != 0xF1) { pos++; continue; }                                                    // not the start of a reply frame: look further
        int ln = a[pos] & 0x3F; if (!ln) { if (avail < 4) break; ln = a[pos + 3]; hdr = 4; } L = hdr + ln + 1;
      } else {
        if (a[pos] != 0x48) { pos++; continue; }
        if (nm == 0 && expd > 0) L = 3 + expd + 1;
        else { if ((uint32_t)(now - tLast) < 6) break; L = avail; }
      }
      if (L > avail) break;
      uint8_t s = 0; for (int i = 0; i < L - 1; i++) s = (uint8_t)(s + a[pos + i]);
      if (s != a[pos + L - 1]) garbled = true;                                                           // a whole frame came, but it does not add up: waiting longer will not help
      if (s == a[pos + L - 1] && L > hdr + 1) {
        const uint8_t* d = a + pos + hdr; int dl = L - hdr - 1; kEcuAddr = a[pos + 2];
        if (dl >= 3 && d[0] == 0x7F && d[2] == 0x78) { if ((int32_t)(deadline - now) < 1500) deadline = now + 1500; }
        else { wHex(o, d, dl > 46 ? 46 : dl); nm++; if (need && d[0] == 0x41 && (have += dl - 1) >= need) settle = 0; }
      }
      pos += L;
    }
    now = millis();
    if (nm >= want && (settle == 0 || (uint32_t)(now - tLast) >= settle)) break;
    if (nm == 0 && (garbled || (int32_t)(now - deadline) >= 0)) break;
    if (nm > 0 && (uint32_t)(now - tLast) >= 90) break;
    if (!got) vTaskDelay(1);
  }
  if (nm || !lReq) kNote(nm > 0);                                                                   // a PID the ECU does not have (learning) must not stretch the pause between requests
  kGarbled = nm == 0 && garbled;
  if (nm) { kLast = wLastRx = millis(); wRtt = (uint16_t)((kLast - tSent) * 10); wEcuId = kEcuAddr; } else kLast = millis();
  return nm;
}
static void canWatchStart(bool k250) { if (canPinSel || canWatching || canUp) return; canWatching = canStart(k250, false, true, false); }      // listen only: the K-line search goes on, and ends at once when the car's CAN bus wakes up
static bool kWake() { if (!canWatching) return false; twai_message_t m; if (twai_receive(&m, 0) == ESP_OK) kWoke = true; return kWoke; }
static int kReadByte(uint32_t tmo) { uint32_t t0 = millis(); while ((uint32_t)(millis() - t0) < tmo) { if (Serial2.available()) return Serial2.read(); if (kWake()) return -1; vTaskDelay(1); } return -1; }
static void kPrep() { klClose(); pinMode(KL_TX, OUTPUT); digitalWrite(KL_TX, HIGH); for (int i = 0; i < 11 && !kWake(); i++) vTaskDelay(30); }        // the line rests high for 300 ms before a start (W0)
static bool kInitFast() {                                        // ISO 14230-4 fast start: K low 25 ms, high 25 ms, then StartCommunication
  kPrep(); if (kWake() || canOnlyCar()) return false;
  digitalWrite(KL_TX, LOW); delayMicroseconds(25000); digitalWrite(KL_TX, HIGH); delayMicroseconds(25000);
  klOpen(); kProto = 5; kP3 = K_P3_STD; kP3Ok = 0; kP3Miss = 0; kP3Lock = false; kLast = millis() - 100;
  static const uint8_t sc[1] = {0x81};
  String o; if (!kExec(sc, 1, 1, 350, o)) return false;
  return o.length() >= 2 && o[0] == 'C' && o[1] == '1';
}
static bool kInitSlow(int force) {                               // 5 baud start with address 0x33: the key bytes tell ISO 9141-2 from KWP2000
  kPrep(); if (kWake() || canOnlyCar()) return false;
  const uint8_t addr = 0x33;
  digitalWrite(KL_TX, LOW); vTaskDelay(200);                     // start bit
  for (int i = 0; i < 8; i++) { digitalWrite(KL_TX, ((addr >> i) & 1) ? HIGH : LOW); vTaskDelay(200); if (kWake() || canOnlyCar()) { digitalWrite(KL_TX, HIGH); return false; } }      // (a CAN-only car was picked meanwhile: the wire is let go at once)
  digitalWrite(KL_TX, HIGH); vTaskDelay(200);                    // stop bit
  klOpen();
  if (kReadByte(700) != 0x55) return false;
  int k1 = kReadByte(120), k2 = kReadByte(120);
  if (k1 < 0 || k2 < 0) return false;
  vTaskDelay(30);
  Serial2.write((uint8_t)(~k2 & 0xFF));
  int e = kReadByte(200);
  if (e == (~k2 & 0xFF)) e = kReadByte(200);                     // the board repeated our byte: the ECU's answer is the next one
  if (e != 0xCC) return false;                                   // the address, inverted
  bool kwp = k2 == 0x8F || k1 == 0x6B || k1 == 0xEF || k1 == 0xE9;
  kProto = force ? (uint8_t)force : (kwp ? 4 : 3);
  kP3 = K_P3_STD; kP3Ok = 0; kP3Miss = 0; kP3Lock = false; kLast = millis();
  return true;
}

// ---- the link, as the OBD-II code sees it ----
static bool abortWait() { return reconnectReq || demoMode || linkMode != 0; }                  // the user asked for something else
static bool linkIsUp() { return wUp; }
static void linkDown() { canStop(); klClose(); wUp = false; wProto = 0; canEcu = 0; canPhys = true; canPhysMiss = 0; kProto = 0; wEcuId = 0; }
static String wAns;                                             // the answer text (OBD task only): one buffer kept for all requests, valid until the next one
static const String& elmQuery(const char* cmd, uint32_t tmo = 1500) {   // "010C1" = service 01, PID 0C, one answer wanted; "0100" = all ECUs; "03" ...
  String& r = wAns; r = ""; if (!wUp) return r;
  uint8_t rq[8]; int rn = 0, len = (int)strlen(cmd), dig = 0;
  if (len & 1) { dig = wh(cmd[len - 1]); len--; }
  for (int i = 0; i + 1 < len && rn < 7; i += 2) rq[rn++] = (uint8_t)((wh(cmd[i]) << 4) | wh(cmd[i + 1]));
  if (!rn) return r;
  if (tmo > 1500) tmo = 1500;
  r.reserve(96);
  int nm = wProto >= 6 ? canExec(rq, rn, dig, tmo, r) : kExec(rq, rn, dig, tmo, r);
  if (!nm && (wProto >= 6 ? canAlive() : (uint32_t)(millis() - wLastRx) < 4000)) r += "NO DATA\r";
  return r;
}

static float decodePid(uint8_t id, const uint8_t* b, int n) {
  float A = b[0], B = n > 1 ? b[1] : 0, Cc = n > 2 ? b[2] : 0, D = n > 3 ? b[3] : 0, AB = A * 256 + B;
  switch (id) {
    case 0x04: case 0x11: case 0x2C: case 0x2E: case 0x2F: case 0x45: case 0x47: case 0x49: case 0x4A:
    case 0x4C: case 0x52: case 0x5A: case 0x5B: case 0x48: case 0x4B: return A * 100 / 255;
    case 0x05: case 0x0F: case 0x46: case 0x5C: return A - 40;
    case 0x06: case 0x07: case 0x08: case 0x09: case 0x55: case 0x56: case 0x57: case 0x58: return (A - 128) * 100 / 128;      // fuel trims, and the secondary (after the catalyst) O2 trims of bank 1 / 2
    case 0x0A: return A * 3;
    case 0x0C: return AB / 4;
    case 0x0E: return A / 2 - 64;
    case 0x10: return AB / 100;
    case 0x14: case 0x15: case 0x18: case 0x19: return A / 200;
    case 0x1F: case 0x21: case 0x31: case 0x4D: case 0x4E: case 0x63: return AB;
    case 0x22: return AB * 0.079f;
    case 0x23: case 0x59: return AB * 10;
    case 0x24: case 0x44: case 0x25: case 0x28: return AB * 2 / 65536;
    case 0x2D: return A * 100 / 128 - 100;
    case 0x32: return (float)(int16_t)(uint16_t)AB / 4;
    case 0x34: return (Cc * 256 + D) / 256 - 128;
    case 0x3C: case 0x3E: case 0x3D: case 0x3F: return AB / 10 - 40;
    case 0x42: return AB / 1000;
    case 0x43: return AB * 100 / 255;
    case 0x5D: return AB / 128 - 210;
    case 0x5E: return AB * 0.05f;
    case 0x61: case 0x62: return A - 125;
    case 0x78: case 0x79: return (n >= 3 ? (B * 256 + Cc) : 0) / 10 - 40;     // exhaust gas temperature, sensor 1 of bank 1 / 2
    case 0x53: return AB / 200;                                       // absolute evap vapour pressure (kPa)
    case 0x54: return AB - 32767;                                      // evap vapour pressure (Pa, signed)
    case 0x74: return (n >= 3 ? (B * 256 + Cc) : 0) * 10;              // turbocharger A speed (rpm)
    case 0xA6: return (n >= 4 ? (A * 16777216.0f + B * 65536.0f + Cc * 256.0f + D) : 0) / 10;     // odometer (km)
    default: return A;
  }
}

static bool snapOn = false; static uint32_t snapNow = 0; static float pvS[256]; static bool psupS[256]; static uint32_t pageS[256];   // data snapshot taken once per frame
static inline bool notOld(uint32_t age, uint32_t lim) { return age < lim || age > 0xFFFFFFFFu - 2000u; }      // v1.5.5: the OBD task (other core) may store a reading just after "now" was taken: its age is then a little below 0, not 49 days (it showed "--" / 0 rpm for one frame)
static float getVal(uint8_t pid, bool& ok) {
  uint32_t now = snapOn ? snapNow : millis();
  if (demoMode) { ok = true; return snapOn ? pvS[pid] : pv[pid]; }
  ok = (linkState == 2) && (snapOn ? psupS[pid] : psup[pid]) && notOld(now - (snapOn ? pageS[pid] : page[pid]), (pid == 0x0C || pid == 0x0D || pid == V_SPD0) ? 3000u : 8000u);
  return snapOn ? pvS[pid] : pv[pid];
}

// ---------- OBD-II requests (runs in obdTask): the answers are ELM327-style text lines, see elmQuery() ----------
// One reply = a list of messages (one per ECU / frame group). Handles the CAN multi-frame layout
// ("014" then "0: ..." "1: ...") and the K-line layout (one short line per frame).
struct Msg { uint8_t b[48]; uint8_t n; };
static bool isHexStr(const char* s, int n) { for (int i = 0; i < n; i++) if (!isxdigit((unsigned char)s[i])) return false; return n > 0; }
static int parseMsgs(const String& raw, Msg* out, int maxm) {
  int nm = 0, i = 0, len = (int)raw.length(), mf = -1, expect = 0;
  while (i < len) {
    int e = i;
    while (e < len && raw[e] != '\r' && raw[e] != '\n') e++;
    char ln[96]; int k = 0;
    for (int j = i; j < e && k < 94; j++) if (raw[j] != ' ') ln[k++] = raw[j];
    ln[k] = 0; i = e + 1;
    if (!k) continue;
    const char* p = ln; int pl = k; bool frame = false;
    if (pl >= 2 && ln[1] == ':') { frame = true; p = ln + 2; pl = k - 2; }       // "0:" ... "F:" continuation lines
    if (!isHexStr(p, pl)) continue;                                              // SEARCHING..., NO DATA, BUS INIT, echoes ...
    if (frame) {
      if (mf < 0) { if (nm >= maxm) continue; mf = nm++; out[mf].n = 0; expect = 255; }
      Msg& m = out[mf];
      for (int j = 0; j + 1 < pl && m.n < (int)sizeof m.b; j += 2) m.b[m.n++] = (uint8_t)((wh(p[j]) << 4) | wh(p[j + 1]));
      if (m.n >= expect) { m.n = (uint8_t)expect; mf = -1; }
      continue;
    }
    mf = -1;
    if (pl == 3) { if (nm < maxm) { mf = nm++; out[mf].n = 0; expect = (int)strtol(ln, nullptr, 16); if (expect > (int)sizeof out[mf].b) expect = (int)sizeof out[mf].b; } continue; }
    if ((pl & 1) || nm >= maxm) continue;
    Msg& m = out[nm++]; m.n = 0;
    for (int j = 0; j + 1 < pl && m.n < (int)sizeof m.b; j += 2) m.b[m.n++] = (uint8_t)((wh(p[j]) << 4) | wh(p[j + 1]));
  }
  return nm;
}
static const int MAXM = 8;
static Msg msgs[MAXM];                                  // used by the OBD task only

// ---- poll speed (v1.0.3) ----
static bool multiOk = false;                                // several PIDs in one request (CAN only); switched off by itself when the car does not answer them
static uint8_t multiBad = 0, multiShort = 0;
static bool kMulti = false;                                 // K-line: RPM + speed in ONE request (J1979 only promises this on CAN, so it is tried and dropped by itself when the car does not answer both)
static uint8_t pfail[256], pback[256]; static uint32_t pskip[256];      // a PID that keeps answering nothing is skipped for a while, so it cannot slow the others down (pback: how many times a PID that never answered was tried and missed - the pause doubles)
static uint32_t iterNow = 0;                                // poll round counter
static bool vinPending = false;                             // the VIN is read a few rounds after the link came up, so the first values show at once
static volatile uint16_t obdRpmMs = 0;                      // measured time between two RPM updates (shown on the ECU page)
static void resetPollState() { memset(pfail, 0, sizeof pfail); memset(pback, 0, sizeof pback); memset(pskip, 0, sizeof pskip); multiBad = 0; multiShort = 0; }
static uint8_t multiMax = 6;                                 // PIDs per combined CAN request (J1979 allows 6; some ECUs take fewer)
static void multiOff() { multiOk = false; kMulti = false; multiMax = 6; resetPollState(); }
static void multiShrink() { if (multiMax > 4) multiMax = 4; else if (multiMax > 2) multiMax = 2; else { multiOff(); return; } multiBad = 0; multiShort = 0; }       // the car does not take combined requests: one PID per request from now on
static uint32_t pollTmo() { return protoNum >= 6 ? 150 : 350; }    // CAN answers in 5-30 ms, K-line in 25-60 ms: a silent car is noticed quickly
static bool queryPid(uint8_t pid, uint8_t* b, int& n, uint32_t tmo = 1200, int mode = 1, int frame = -1) {
  char cmd[12];
  if (mode == 2) snprintf(cmd, sizeof cmd, "02%02X%02X", pid, frame < 0 ? 0 : frame); else snprintf(cmd, sizeof cmd, "%02X%02X%s", mode, pid, mode == 1 ? "1" : "");
  const String& raw = elmQuery(cmd, tmo);
  int nm = parseMsgs(raw, msgs, MAXM);
  for (int i = 0; i < nm; i++) {
    const Msg& m = msgs[i];
    int off = mode == 2 ? 3 : 2;
    if (m.n > off && m.b[0] == 0x40 + mode && m.b[1] == pid) { n = m.n - off; if (n > 9) n = 9; memcpy(b, m.b + off, n); return n > 0; }
  }
  return false;
}
// support bitmaps: every ECU that answers is OR-ed together (engine + gearbox ECU...)
static bool queryBitmap(uint8_t pid, uint8_t* b4, uint32_t tmo) {
  char cmd[8]; snprintf(cmd, sizeof cmd, "01%02X", pid);
  int nm = parseMsgs(elmQuery(cmd, tmo), msgs, MAXM); bool any = false;
  memset(b4, 0, 4);
  for (int i = 0; i < nm; i++) {
    const Msg& m = msgs[i];
    if (m.n >= 6 && m.b[0] == 0x41 && m.b[1] == pid) { for (int k = 0; k < 4; k++) b4[k] |= m.b[2 + k]; any = true; }
  }
  return any;
}

static void discoverPids() {
  memset(psup, 0, sizeof psup);
  bool chain = true;                                                   // false once a bitmap says "no further bitmap"
  for (int base = 0; base < 0xE0; base += 0x20) {
    uint8_t b[4];
    if (!chain && base > 0x60) break;
    if (!queryBitmap((uint8_t)base, b, base == 0 ? 8000 : chain ? 2000 : 300)) { if (base == 0) break; else continue; }
    for (int i = 0; i < 32; i++) if (b[i / 8] & (0x80 >> (i % 8))) psup[base + i + 1] = true;
    if (!(b[3] & 1)) { if (base >= 0x40) break; chain = false; }     // v1.4.4: a list that ends before PID 40 is checked on (0x20, 0x40, 0x60 with a short wait): some ECUs (Isuzu 1.9) clear the "more" bit but answer PIDs 21..60 - the rail pressure, the battery volts
  }
}
static bool vehDiesel();
static void probeHidden() {                                            // v1.4.4: PIDs the car answers without listing them: asked once after the link is up. Battery volts (42) for every car; rail pressure (23, 59) for a diesel
  static const uint8_t P[3] = {0x42, 0x23, 0x59};
  bool dsl = vehDiesel();
  for (int i = 0; i < 3 && !abortWait(); i++) {
    uint8_t pid = P[i];
    if (psup[pid]) continue;
    if (i > 0 && (!dsl || psup[0x23] || psup[0x59])) continue;
    char cmd[8]; snprintf(cmd, sizeof cmd, "01%02X", pid);
    int nm = parseMsgs(elmQuery(cmd, 350), msgs, MAXM);
    for (int k = 0; k < nm; k++) if (msgs[k].n >= 4 && msgs[k].b[0] == 0x41 && msgs[k].b[1] == pid) { psup[pid] = true; break; }
  }
}

static int lastProto = 0;                    // bus that worked last time (saved), tried first
static volatile bool protoDirty = false;
static bool replyIs0100(const String& r) {
  int nm = parseMsgs(r, msgs, MAXM);
  for (int i = 0; i < nm; i++) if (msgs[i].n >= 2 && msgs[i].b[0] == 0x41 && msgs[i].b[1] == 0x00) return true;
  return false;
}
static bool canListen(bool k250) {           // CAN, listen only, one speed: is anybody talking? Nothing is sent, so a sleeping or a different bus is left alone
  if (!canStart(k250, false, true, false)) return false;
  twai_message_t m; bool seen = false; uint32_t t0 = millis();
  while (!seen && (uint32_t)(millis() - t0) < 350 && !abortWait()) {
    esp_err_t e = twai_receive(&m, pdMS_TO_TICKS(10));
    seen = e == ESP_OK; if (e != ESP_OK && e != ESP_ERR_TIMEOUT) vTaskDelay(1);
  }
  canStop(); return seen;
}
static bool wTryCan(int p) {                 // 6 / 7 = 11 / 29 bit at 500 kbit/s, 8 / 9 = at 250 kbit/s
  bool k250 = p == 8 || p == 9, ext = p == 7 || p == 9;
  if (!canStart(k250, ext, false, true)) return false;
  wProto = (uint8_t)p; wUp = true; canEcu = 0; canPhys = true; canPhysMiss = 0;
  for (int a = 0; a < 2 && !abortWait(); a++) if (replyIs0100(elmQuery("0100", 300))) return true;
  linkDown(); return false;
}
static bool wTryK(int p) {                   // 5 = ISO 14230-4 fast start; 4 / 3 = 5 baud start with that header; 0 = 5 baud start, the key bytes decide (the other header is tried when the first stays silent)
  if (canPinSel || canOnlyCar() || abortWait()) return false;                              // (canOnlyCar: also when the model is picked in the middle of a search)
  bool ok = p == 5 ? kInitFast() : kInitSlow(p == 3 || p == 4 ? p : 0);
  if (!ok) { linkDown(); return false; }
  wUp = true; wProto = kProto;
  if (p == 5) { for (int a = 0; a < 2; a++) { if (replyIs0100(elmQuery("0100", 600))) return true; if (!kGarbled) break; } }       // a garbled answer (bad checksum): just ask again
  else {
    uint8_t first = kProto;
    for (int i = 0; i < ((p == 3 || p == 4) ? 1 : 2) && !abortWait(); i++) {
      kProto = i ? (first == 3 ? 4 : 3) : first; wProto = kProto;
      for (int a = 0; a < 2; a++) { if (replyIs0100(elmQuery("0100", 700))) return true; if (!kGarbled) break; }
    }
  }
  linkDown(); return false;
}
static void canWatchStop() { if (canWatching) canStop(); }
static uint8_t sweepNo = 0, kSweep = 0;                  // 0 = the first sweep since the link was lost / asked for: the bus that worked last time goes first
static uint32_t kTryAt = 0, kSearchAt = 0;              // v1.4.6: last K-line start of an automatic search / start of the present search (a car that linked on CAN before gets no K-line pulse while CAN frames fly; only used then)
static void hkProbe();
static bool elmInit() {                      // brings a bus up: the one that worked last time, then CAN (only where frames are flying), then the K-line
  linkDown(); protoNum = 0;
  bool ok = false;
  int lp = lastProto; bool seen = false; if (lp < 6 && canOnlyCar()) lp = 0;                 // a CAN-only car: never the K-line of last time
  if (sweepNo == 0) kSearchAt = millis();
  if (sweepNo++ == 0 && lp >= 3 && lp <= 9 && !abortWait()) ok = lp >= 6 ? (canListen(lp == 8 || lp == 9) && wTryCan(lp)) : wTryK(lp);
  for (int round = 0; round < 3 && !ok && !abortWait(); round++) {
    kWoke = false; bool s250first = lp == 8 || lp == 9;
    for (int i = 0; i < 2 && !ok && !abortWait(); i++) {                                   // CAN: listen first (nothing is sent to a sleeping bus), the speed that worked last time first
      bool s250 = i == 0 ? s250first : !s250first;
      if (!canListen(s250)) continue;
      seen = true;
      int a = s250 ? 8 : 6, b = s250 ? 9 : 7; if (lp == b) { int t = a; a = b; b = t; }    // 29-bit first when that is what worked last time
      ok = wTryCan(a) || wTryCan(b);
    }
    if (ok || abortWait()) break;
    if (canOnlyCar()) break;                                                            // CAN-only car: not found yet (ignition off / CAN module not wired): report it, the caller waits and sweeps CAN again, the K-line stays untouched
    if (lp >= 6) {                                                                           // v1.4.6: the car linked on CAN last time: while CAN frames fly the K-line stays quiet (after 3 minutes of searching one start per 3 minutes, in case it is another car);
      uint32_t nw = millis();                                                                //         v1.4.7: no CAN frame at all: the K-line is tried in every sweep, as in v1.4.5
      if (seen && ((uint32_t)(nw - kSearchAt) < 180000u || (kTryAt && (uint32_t)(nw - kTryAt) < 180000u))) break;
    } else if (seen && (kSweep++ % 3) != 2) break;                                          // frames fly but the engine ECU is not answering (ignition off?): the K-line (a long search) only every 3rd sweep, so a waking ECU is found fast
    kTryAt = millis() | 1;
    // K-line. When no CAN frame flies at all, a listener on the CAN pins runs meanwhile: the search ends the moment the car's bus wakes up
    if (!seen) canWatchStart(s250first);
    ok = wTryK(5);
    if (!ok && !kWoke && !abortWait()) { if (!seen) canWatchStart(s250first); ok = wTryK(0); }
    if (!ok && !kWoke && !seen && !abortWait()) { canWatchStart(s250first); hkProbe(); }     // v1.5.11: a silent plug: a Honda motorcycle's own protocol, once a sweep
    canWatchStop();
    if (!kWoke) break;                                                                      // nothing woke up: report "not found", the caller waits and sweeps again
  }
  canWatchStop();
  if (!ok) return false;
  sweepNo = 0; kSweep = 0;
  int p = wProto; protoNum = p;
  multiOk = p >= 6; multiMax = 6; resetPollState(); kMulti = p >= 3 && p <= 5; obdRpmMs = 0;       // CAN: combined requests are tried first and dropped by themselves if the car does not take them
  if (p != lastProto) { lastProto = p; protoDirty = true; }
  return true;
}
// ---------- vehicle identification ----------
static void collectAscii(int nm, uint8_t pid, char* dst, size_t cap, bool vinOnly) {
  size_t k = 0; dst[0] = 0;
  for (int i = 0; i < nm; i++) {
    const Msg& m = msgs[i];
    if (m.n < 4 || m.b[0] != 0x49 || m.b[1] != pid) continue;
    for (int j = 3; j < m.n && k + 1 < cap; j++) {
      uint8_t c = m.b[j];
      bool ok = vinOnly ? ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z')) : (c >= 0x20 && c < 0x7F);
      if (ok) dst[k++] = (char)c;
    }
  }
  dst[k] = 0;
}
static void readVin() {
  vinBuf[0] = 0; vinBrand = -1; carBuf[0] = 0;
  int nm = parseMsgs(elmQuery("0902", 5000), msgs, MAXM);
  collectAscii(nm, 0x02, vinBuf, sizeof vinBuf, true);
  if (strlen(vinBuf) < 11) { vinBuf[0] = 0; return; }
  vinBrand = brandFromVin(vinBuf);
  const char* mdl = modelFromVin(vinBrand, vinBuf);
  const char* br = brandName(vinBrand);
  if (mdl[0]) snprintf(carBuf, sizeof carBuf, "%s", mdl);
  else if (br[0]) snprintf(carBuf, sizeof carBuf, "%s", br);
  else snprintf(carBuf, sizeof carBuf, "VIN %.3s", vinBuf);
  vinNew = true;
}
static void doEcuInfo() {
  int nm = parseMsgs(elmQuery("090A", 4000), msgs, MAXM);
  collectAscii(nm, 0x0A, ecuName, sizeof ecuName, false);
  nm = parseMsgs(elmQuery("0904", 4000), msgs, MAXM);
  collectAscii(nm, 0x04, calId, sizeof calId, false);
}

// ---------- trouble codes ----------
static void addCode(uint8_t hi, uint8_t lo, bool pend) {
  if (!hi && !lo) return;
  char c[6]; snprintf(c, sizeof c, "%c%u%X%02X", "PCBU"[hi >> 6], (hi >> 4) & 3, hi & 0xF, lo);
  for (int i = 0; i < codeCount; i++) if (!strcmp(codeList[i].code, c)) return;
  if (codeCount < 24) { strcpy(codeList[codeCount].code, c); codeList[codeCount].pend = pend; codeCount = codeCount + 1; }
}
static bool parseCodeMsgs(int nm, uint8_t rsp, bool pend) {     // true if at least one ECU answered with a code list
  bool got = false;
  for (int i = 0; i < nm; i++) {
    const Msg& m = msgs[i];
    if (m.n < 1 || m.b[0] != rsp) continue;
    got = true;
    int off = ((m.n - 1) & 1) ? 2 : 1;                           // CAN replies start with a count byte (odd length), K-line frames do not
    for (int k = off; k + 1 < m.n; k += 2) addCode(m.b[k], m.b[k + 1], pend);
  }
  return got;
}
static void doReadCodes() {
  codeState = 1; codeCount = 0;
  const String& r = elmQuery("03", 4500);
  int nm = parseMsgs(r, msgs, MAXM);
  bool got = parseCodeMsgs(nm, 0x43, false);
  if (!got && r.indexOf("NO DATA") < 0) { codeState = 4; return; }   // "NO DATA" = nothing stored (some ECUs); silence = no link
  nm = parseMsgs(elmQuery("07", 4500), msgs, MAXM);
  parseCodeMsgs(nm, 0x47, true);
  codeState = 2;
}
static void doClearCodes() {
  int nm = parseMsgs(elmQuery("04", 4500), msgs, MAXM); bool ok = false;
  for (int i = 0; i < nm; i++) if (msgs[i].n >= 1 && msgs[i].b[0] == 0x44) ok = true;
  if (ok) { codeCount = 0; codeState = 3; mil = false; monValid = false; } else codeState = 4;
}
static const uint8_t FRZ_PID[12] = {0x0C, 0x0D, 0x05, 0x04, 0x06, 0x07, 0x0B, 0x0F, 0x11, 0x10, 0x0E, 0x42};
static void doFreeze() {
  frzState = 1; frzCode[0] = 0;
  for (int i = 0; i < 12; i++) frzOk[i] = false;
  uint8_t b[9]; int n = 0;
  if (!queryPid(0x02, b, n, 3000, 2, 0) || n < 2 || (b[0] == 0 && b[1] == 0)) { frzState = 3; return; }
  snprintf(frzCode, sizeof frzCode, "%c%u%X%02X", "PCBU"[b[0] >> 6], (b[0] >> 4) & 3, b[0] & 0xF, b[1]);
  for (int i = 0; i < 12; i++) {
    if (abortWait()) return;
    if (queryPid(FRZ_PID[i], b, n, 2500, 2, 0)) { frzVal[i] = decodePid(FRZ_PID[i], b, n); frzOk[i] = true; }
  }
  frzState = 2;
}

static bool pollPid(uint8_t pid, int& fails);
static uint8_t pidLen(uint8_t id) {                                  // data bytes (SAE J1979) of the PIDs that may be asked together; 0 = ask alone
  switch (id) {
    case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0D: case 0x0E: case 0x0F: case 0x11:
    case 0x2C: case 0x2D: case 0x2E: case 0x2F: case 0x30: case 0x33: case 0x45: case 0x46: case 0x47: case 0x49: case 0x4A: case 0x4C:
    case 0x51: case 0x52: case 0x5A: case 0x5B: case 0x5C: case 0x61: case 0x62: return 1;
    case 0x0C: case 0x10: case 0x14: case 0x15: case 0x1F: case 0x21: case 0x22: case 0x23: case 0x31: case 0x32: case 0x3C: case 0x3E:
    case 0x42: case 0x43: case 0x44: case 0x4D: case 0x4E: case 0x59: case 0x5D: case 0x5E: case 0x63: return 2;
    case 0x24: case 0x28: case 0x34: return 4;
  }
  return 0;
}
static void notePidFail(uint8_t pid) {
  bool known = page[pid] != 0;                                      // it has answered before
  if (pfail[pid] < 3) pfail[pid]++;
  if (known) { if (pfail[pid] >= 3) pskip[pid] = iterNow + (pid == 0x0D && protoNum < 6 ? 12 : 30); }          // 3 misses in a row: leave it alone for 30 rounds (speed on the K-line: 12, it is the PID people watch)
  else { pskip[pid] = iterNow + (30u << pback[pid]); if (pback[pid] < 3) pback[pid]++; if (pid == 0x24 || pid == 0x34 || pid == 0x28) wantsDirty = true; }                       // the car lists it but never answered (a sloppy support list): the first miss counts, and the pause doubles every time (30, 60, 120, 240 rounds)
}
static bool spdAsk() { return psup[0x0D] && (int32_t)(iterNow - pskip[0x0D]) >= 0; }     // vehicle speed is asked only when the car lists it (a bike / scooter ECU often does not): asking for a PID that is never answered costs a time-out every round on the K-line and starves the other PIDs on CAN
static void noteRpm() {
  static uint32_t last = 0; uint32_t t = millis();
  if (last && t - last < 3000) obdRpmMs = obdRpmMs ? (uint16_t)((obdRpmMs * 3 + (t - last)) / 4) : (uint16_t)(t - last);
  last = t;
}
static bool plausible(uint8_t pid, float v) {                        // "not available" answers (0xFF..) must never reach the screen as numbers
  switch (pid) {
    case 0x0C: return v < 16000; case 0x10: return v < 650; case 0x42: return v < 40; case 0x5E: return v < 3000;
    case 0x24: case 0x44: case 0x25: case 0x28: return v < 1.9999f;
    case 0xA6: return v < 4000000.0f;
  }
  return true;
}
// ---- v1.5.3: speed and lambda are filtered here, once per reading from the car (OBD task only), so every screen, the trip, the log and the app get the same value ----
struct Flt { float a, b, f; uint32_t t; bool on; };                 // the last two raw readings, the filtered value, time of the last reading
static void fltStep(Flt& s, float x, uint32_t t, float tau, float lo, float hi, float fast) {
  uint32_t dt = t - s.t; s.t = t;
  if (!s.on || dt > 3000) { s.a = s.b = s.f = x; s.on = true; return; }                       // the first reading, or a gap: start again from it
  float m = dt < 400 ? fmaxf(fminf(s.a, s.b), fminf(fmaxf(s.a, s.b), x)) : x;                 // the middle one of the last three: a single wild reading never shows (slow K-line: old readings say nothing about this one)
  const bool same = fabsf(x - s.b) <= lo;                                                     // the last two readings say the same
  s.a = s.b; s.b = x;
  float e = m - s.f, k = dt / (dt + tau), q = fminf(1, (fabsf(e) - lo) / (hi - lo));           // k comes from the time between the readings (the same steadiness on a fast and a slow bus);
  if (dt < 400) fast = 1;                                                                     // v1.5.5: m beyond hi means that two of the last three readings are out there: a real step, taken over at once (a single wild one is already out)
  else if (same && q > 0) k = 1;                                                              // the same on a slow bus: two readings that agree
  if (q > 0) k = fmaxf(k, k + (fast - k) * q);                                                // a difference beyond the noise (lo .. hi) is a real change: followed quickly
  s.f += k * e;                                                                               // (never past the readings: no overshoot)
}
static float spdFeed(float v, uint32_t t) {                         // the ECU speed -> calibrated, smooth speed
  static Flt s;
  if (linkMode == 1) { s.a = s.b = s.f = v; s.t = t; s.on = true; }  // v1.5.11: Honda K-line: about 30 checked readings a second: shown as they come, no delay
  else {
    if (v == 0 && s.b == 0) { s.a = s.f = 0; }                      // two zeros in a row: standing, at once
    fltStep(s, v, t, 450, 1.5f, 4, 0.7f);
  }
  pv[V_SPD0] = v; page[V_SPD0] = t; psup[V_SPD0] = true;
  return s.f * spdCal / 1000.0f;
}
static const uint8_t WBP[3] = {0x24, 0x34, 0x28};                   // PIDs that measure lambda, best first: B1S1 ratio + voltage, B1S1 ratio + current, B2S1. (0x25 sits behind the catalyst: not the mixture)
static uint8_t lamPid() { for (uint8_t p : WBP) if (psup[p] && (page[p] || !pback[p])) return p; return 0; }     // the one this car gives (listed, and not found silent)
static void lamFeed(uint8_t pid, float l, uint32_t t) {
  static Flt s; static uint8_t src = 0;
  if (!(l > 0.4f && l < 1.9999f)) return;                           // sensor cold / not available
  if (pid != src) {
    if (s.on && t - s.t <= 3000) for (uint8_t p : WBP) { if (p == src) return; if (p == pid) break; }         // a better one is alive
    src = pid; s.on = false;
  }
  fltStep(s, l, t, 350, 0.025f, 0.05f, 0.6f);
  if (!psup[V_LAM]) wantsDirty = true;
  pv[V_LAM] = s.f; page[V_LAM] = t; psup[V_LAM] = true;
}
static void putVal(uint8_t pid, float v, uint32_t t) {
  if (!plausible(pid, v)) return;
  pv[pid] = pid == 0x0D ? spdFeed(v, t) : v; page[pid] = t; if (pid == 0x0C || pid == 0x0D || want[pid] == 2) dataSeq = dataSeq + 1;
}
static void storePid(uint8_t pid, const uint8_t* b, int n, uint32_t t) {
  putVal(pid, decodePid(pid, b, n), t);
  if (n >= 2 && (pid == 0x24 || pid == 0x34 || pid == 0x28)) lamFeed(pid, (b[0] * 256 + b[1]) / 32768.0f, t);
}
static int queryMulti(const uint8_t* ids, int cnt, uint8_t* got) {  // one request for several PIDs; got[i] = 1 when ids[i] was decoded; returns how many
  char cmd[24]; int k = snprintf(cmd, sizeof cmd, "01");
  for (int i = 0; i < cnt; i++) k += snprintf(cmd + k, sizeof cmd - k, "%02X", ids[i]);
  snprintf(cmd + k, sizeof cmd - k, "1");                              // one answer is enough
  const String& r = elmQuery(cmd, pollTmo());
  int nm = parseMsgs(r, msgs, MAXM), ok = 0; uint32_t t = millis();
  for (int i = 0; i < nm; i++) {
    const Msg& m = msgs[i];
    if (m.n < 3 || m.b[0] != 0x41) continue;
    int j = 1;
    while (j < m.n) {
      uint8_t pid = m.b[j]; int len = pidLen(pid);
      if (!len || j + 1 + len > m.n) break;
      for (int q = 0; q < cnt; q++) if (ids[q] == pid && !got[q]) { storePid(pid, m.b + j + 1, len, t); got[q] = 1; ok++; }
      j += 1 + len;
    }
  }
  return ok;
}
static int pollGroup(const uint8_t* ids, int cnt, int& fails) {      // returns how many PIDs the car answered
  uint8_t got[6] = {0, 0, 0, 0, 0, 0};
  int ok = queryMulti(ids, cnt, got);
  if (ok == 0) {                                                     // nothing decoded: the car is silent, or it does not take combined requests - one plain RPM query tells which
    int f2 = 0;
    if (pollPid(0x0C, f2)) { fails = 0; if (++multiBad >= 2) { if (protoNum >= 6) multiShrink(); else multiOff(); } }
    else fails++;
    return 0;
  }
  fails = 0; multiBad = 0;
  if (got[0]) noteRpm();
  bool all = true;
  int lim = 0;                                                       // misses that look like the car's limit per request, not like a PID it does not have
  for (int q = 0; q < cnt; q++) {
    if (got[q]) { pfail[ids[q]] = 0; pskip[ids[q]] = 0; pback[ids[q]] = 0; continue; }
    all = false;
    if (protoNum >= 6 && ids[q] != 0x0C && !page[ids[q]]) { int f2 = 0; if (pollPid(ids[q], f2)) lim++; }   // never answered: asked alone - it answers alone, so the request was too long; it does not, so the car simply does not have it (pollPid puts it on the skip list)
    else { notePidFail(ids[q]); lim++; }
  }
  if (all) multiShort = 0; else if (lim && ++multiShort >= 6) { if (protoNum >= 6 && ok >= 2) { multiMax = (uint8_t)ok; multiShort = 0; } else multiOff(); }   // the car only answers part of a combined request: so many PIDs from now on, then one at a time
  return ok;
}
static bool pollPid(uint8_t pid, int& fails) {
  uint8_t b[9]; int n = 0;
  if (queryPid(pid, b, n, pollTmo())) {
    storePid(pid, b, n, millis()); fails = 0; pfail[pid] = 0; pskip[pid] = 0; pback[pid] = 0;
    if (pid == 0x0C) noteRpm();
    if (pid == 0x01 && n >= 4) {
      mil = (b[0] & 0x80) != 0; dtcCount = b[0] & 0x7F;
      monRaw = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3]; monValid = true;
      ecuDiesel = (b[1] & 0x08) != 0; ecuDieselKnown = true;            // SAE J1979: PID 01 byte B bit 3 = compression ignition
    }
    if (pid == 0x51) { int f = b[0]; if (f >= 0x10 && f <= 0x15) ecuHybrid = true; if (f == 4 || f == 0x12) { ecuDiesel = true; ecuDieselKnown = true; } }
  } else { fails++; notePidFail(pid); return false; }
  return true;
}

// ---------- v1.4.6: the gauge learns which PIDs the ECU really answers ----------
// Some ECUs (Isuzu 1.9) answer PIDs they do not list in their support bitmaps: after the link is up every known PID that is not on the list is asked once in the background
// (short wait, under 8% of the bus time), a valid answer puts it on the screens. What was learned is kept per car (VIN) in NVS, 3 cars, and shown at once next time.
struct LProf { uint32_t vin; uint8_t proto, flags; int8_t model; uint8_t rsv; uint8_t ans[32], tried[32]; };   // vin: hash of the VIN (0 = no VIN); flags: 1 used, 2 diesel known, 4 diesel; ans: answered, tried: asked twice without an answer (or answered)
struct LStore { uint8_t ver, next, last, rsv; LProf p[3]; };
static LStore lps;                                                  // the learned cars (saved as one blob, "lprof")
static volatile bool lpDirty = false; static volatile uint32_t lpDirtyAt = 0;
static int8_t lpCur = -1;                                           // profile of the car on this link (OBD task only)
static uint8_t lAsk[256];                                           // learning requests per PID on this link
static uint8_t lFrom[32];                                           // PIDs that are on the screens only because the profile says so (not listed, not answered on this link yet)
static uint32_t lUpAt = 0, lNextAt = 0, lNextIter = 0; static uint8_t lPass = 0; static bool lDone = false; static uint16_t lLearned = 0, lAsked = 0;
static inline bool lBit(const uint8_t* b, int i) { return (b[i >> 3] >> (i & 7)) & 1; }
static inline void lSet(uint8_t* b, int i) { b[i >> 3] |= (uint8_t)(1 << (i & 7)); }
static inline void lClr(uint8_t* b, int i) { b[i >> 3] &= (uint8_t)~(1 << (i & 7)); }
static void lpTouch() { if (!lpDirty) lpDirtyAt = millis(); lpDirty = true; }
static uint32_t lpVinHash() {                                       // FNV-1a of the VIN; 0 = no VIN
  if (strlen(vinBuf) < 11) return 0;
  uint32_t h = 2166136261u; for (const char* c = vinBuf; *c; c++) { h ^= (uint8_t)*c; h *= 16777619u; }
  return h ? h : 1;
}
static bool lAnsweredHere(uint8_t id) { return page[id] && (int32_t)(page[id] - lUpAt) >= 0; }
static void lpUse(int i) {                                          // the profile's answered PIDs go on the screens at once (they are checked by the normal polling: one that stays silent is handled like any listed PID that never answers)
  lpCur = (int8_t)i; bool any = false;
  for (int k = 0; k < NPID; k++) { uint8_t id = PIDS[k].id; if (lBit(lps.p[i].ans, id) && !psup[id]) { psup[id] = true; lSet(lFrom, id); any = true; } }
  if (any) wantsDirty = true;
}
static void lpDrop() {                                              // the profile was another car's: what it put on the screens and has not answered here goes again
  for (int id = 1; id < 256; id++) if (lBit(lFrom, id) && !lAnsweredHere((uint8_t)id)) psup[id] = false;
  memset(lFrom, 0, sizeof lFrom); lpCur = -1; wantsDirty = true;
}
static void learnLinkUp() {                                         // the link is up: the car that was here last time (same bus) is assumed until the VIN says otherwise
  memset(lAsk, 0, sizeof lAsk); memset(lFrom, 0, sizeof lFrom);
  lUpAt = millis(); lNextAt = lUpAt + 1000; lNextIter = 0; lPass = 0; lDone = false; lLearned = 0; lAsked = 0; lpCur = -1; lReq = false;
  if (protoNum < 6) { lDone = true; return; }                        // v1.4.7: K-line (ISO 9141 / KWP): no learning, no profile PIDs: the support lists + probeHidden() as in v1.4.5
  int i = lps.last;
  if (i < 3 && (lps.p[i].flags & 1) && lps.p[i].proto == protoNum) lpUse(i);
}
static void learnVin() {                                            // the VIN was read (or not): the profile of this car, a new one when it is not known (round robin over 3)
  if (protoNum < 6) return;                                         // v1.4.7: K-line: no profiles
  uint32_t h = lpVinHash(); int f = -1;
  for (int i = 0; i < 3; i++) if ((lps.p[i].flags & 1) && lps.p[i].vin == h) f = i;
  if (f < 0 && h && lpCur >= 0 && lps.p[lpCur].vin == 0) f = lpCur;  // learned without a VIN on this bus before: it is this car
  if (lpCur >= 0 && f != lpCur) lpDrop();
  if (f < 0) {
    for (int i = 0; i < 3 && f < 0; i++) if (!(lps.p[i].flags & 1)) f = i;
    if (f < 0) { f = lps.next % 3; lps.next = (uint8_t)((f + 1) % 3); }
    memset(&lps.p[f], 0, sizeof(LProf)); lps.p[f].model = -1;
  } else if (f != lpCur) lpUse(f);
  LProf& P = lps.p[f];
  P.vin = h; P.flags |= 1; P.proto = (uint8_t)protoNum; P.model = (int8_t)vehModel;
  if (ecuDieselKnown) { P.flags |= 2; if (ecuDiesel) P.flags |= 4; else P.flags &= (uint8_t)~4; }
  lpCur = (int8_t)f; lps.last = (uint8_t)f; lpTouch();
}
static const uint8_t LFIRST[] = {0x0C, 0x0D, 0x05, 0x04, 0x11, 0x0B, 0x0F, 0x10, 0x06, 0x07, 0x08, 0x09, 0x0E, 0x2F, 0x33, 0x46, 0x5C, 0x5E, 0x42, 0x23, 0x59, 0x62, 0x63, 0x51};
static uint8_t lOrd[sizeof LFIRST + NPID]; static int lOrdN = 0;
static uint8_t lOrder(int k) {                                      // RPM and speed first (an ECU may list nothing at all), then the common ones, then the rest of PIDS[] in order
  if (!lOrdN) {
    for (unsigned j = 0; j < sizeof LFIRST; j++) lOrd[lOrdN++] = LFIRST[j];
    for (int i = 0; i < NPID; i++) { uint8_t id = PIDS[i].id; bool f = false; for (unsigned j = 0; j < sizeof LFIRST; j++) if (LFIRST[j] == id) f = true; if (!f) lOrd[lOrdN++] = id; }
  }
  return k < lOrdN ? lOrd[k] : 0;
}
static void learnTick() {                                           // at most one learning request, between two polling rounds
  if (protoNum < 6 || linkMode == 1 || demoMode) return;            // v1.4.7: CAN only: K-line traffic and timing stay exactly as in v1.4.5
  if (lDone || vinPending || lpCur < 0 || lpCur > 2 || req || abortWait() || !linkIsUp()) return;
  uint32_t now = millis();
  if ((int32_t)(now - lNextAt) < 0 || (int32_t)(iterNow - lNextIter) < 0) return;
  LProf& P = lps.p[lpCur];
  for (int id = 1; id < 256; id++) if (lBit(lFrom, id) && !lAnsweredHere((uint8_t)id) && pback[id] >= 3) { lClr(P.ans, id); lClr(P.tried, id); lClr(lFrom, id); lpTouch(); }   // the profile said so but it never answers here: forgotten (it is asked again next time)
  int pid = -1; bool dsl = vehDiesel();
  for (int k = 0; pid < 0; k++) {
    uint8_t id = lOrder(k); if (!id) break;
    if (psup[id] || lBit(P.tried, id) || lAsk[id] != lPass) continue;
    if ((id == 0x23 || id == 0x59) && !dsl) continue;                // rail pressure: a diesel's (as in v1.4.4)
    if (lAnsweredHere(id)) { psup[id] = true; lSet(P.ans, id); lSet(P.tried, id); lpTouch(); wantsDirty = true; continue; }    // answered already (RPM is always asked)
    pid = id;
  }
  if (pid < 0) {
    if (lPass == 0) { if ((uint32_t)(now - lUpAt) >= 60000u) lPass = 1; else lNextAt = lUpAt + 60000u; return; }   // once more after a minute: some ECUs wake up slowly
    lDone = true; lpTouch(); return;
  }
  uint8_t b[9]; int n = 0; uint32_t t0 = millis();
  lAsk[pid]++; lAsked++; lReq = true;
  bool got = queryPid((uint8_t)pid, b, n, protoNum >= 6 ? 80 : 300);     // CAN: ISO 15765-4 allows the ECU 50 ms (longer = "response pending", which is waited for); K-line: 300 ms
  lReq = false;
  uint32_t t1 = millis(), d = t1 - t0;
  int need = pidLen((uint8_t)pid); if (need < 1) need = 1;
  float v = got && n >= need ? decodePid((uint8_t)pid, b, n) : NAN;
  if (got && n >= need && v == v && plausible((uint8_t)pid, v)) {
    storePid((uint8_t)pid, b, n, t1); psup[pid] = true; lSet(P.ans, pid); lSet(P.tried, pid); lLearned++; lpTouch(); wantsDirty = true;
  } else if (lAsk[pid] >= 2) { lSet(P.tried, pid); lpTouch(); }
  if (d < 5) d = 5;
  lNextAt = t1 + d * 12; lNextIter = iterNow + 3;                   // the request's own time x 12 of polling in between: under 8% of the bus time, and never two in a row
}

// ---------- CAN listen (v1.0.12) ----------
struct LsRow { uint16_t id; uint16_t n; uint8_t d[8]; uint8_t dn; };
static const int LS_MAX = 40;                                        // distinct IDs followed in "all IDs" mode
static volatile bool listenWant = false;                             // the CAN listen page is open (set by the UI)
static volatile uint8_t listenMode = 0, listenGen = 0, listenSt = 0; // mode 0 = ID 202 only, 1 = all IDs; state 0 off, 1 starting, 2 listening, 4 cannot (no CAN 11-bit)
static volatile uint32_t lsTotal = 0, lsStart = 0; static volatile uint16_t lsRate = 0; static volatile uint8_t lsBuf = 0, lsDistinct = 0;
static LsRow lsLast, lsTop[5]; static volatile uint8_t lsTopN = 0;  // the last frame of the filtered ID; the five busiest IDs of the last second
static LsRow lsTab[LS_MAX]; static uint8_t lsTabN = 0; static uint16_t lsWin = 0;
static void lsFrame(uint32_t id32, const uint8_t* d, int dn) {       // one CAN frame (11-bit ID) from the bus
  uint16_t id = (uint16_t)id32;
  if (listenMode == 0 && id != 0x202) return;
  if (dn > 8) dn = 8;
  lsTotal = lsTotal + 1; lsWin++;
  if (listenMode == 0) { lsLast.id = id; lsLast.dn = (uint8_t)dn; memcpy(lsLast.d, d, dn); lsLast.n = 1; return; }
  int i = 0; while (i < lsTabN && lsTab[i].id != id) i++;
  if (i == lsTabN) { if (lsTabN >= LS_MAX) return; lsTab[i].id = id; lsTab[i].n = 0; lsTabN++; }
  lsTab[i].n++; lsTab[i].dn = (uint8_t)dn; memcpy(lsTab[i].d, d, dn);
}
static void lsSecond() {                                             // once per second: the rate, and the five busiest IDs
  lsRate = lsWin; lsWin = 0;
  LsRow top[5]; int nt = 0;
  for (int i = 0; i < lsTabN; i++) {
    if (!lsTab[i].n) continue;
    int pos;
    if (nt < 5) pos = nt++; else if (lsTab[i].n > top[4].n) pos = 4; else continue;
    while (pos > 0 && top[pos - 1].n < lsTab[i].n) { top[pos] = top[pos - 1]; pos--; }
    top[pos] = lsTab[i];
  }
  for (int i = 0; i < nt; i++) lsTop[i] = top[i];
  lsTopN = (uint8_t)nt; lsDistinct = (uint8_t)lsTabN;
  for (int i = 0; i < lsTabN; i++) lsTab[i].n = 0;
}
static void doListen() {
  uint8_t g = listenGen;
  listenSt = 1; lsTotal = 0; lsRate = 0; lsWin = 0; lsTabN = 0; lsTopN = 0; lsDistinct = 0; lsBuf = 0; lsLast.n = 0; lsLast.dn = 0; lsStart = millis();
  bool k250 = protoNum == 8;
  if (!canStart(k250, false, false, false)) { listenSt = 4; return; }   // every frame of the bus, no filter
  listenSt = 2;
  uint32_t tWin = millis(), miss0 = 0; twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) miss0 = st.rx_missed_count + st.rx_overrun_count;
  while (listenWant && g == listenGen && !abortWait()) {
    twai_message_t m; esp_err_t e = twai_receive(&m, pdMS_TO_TICKS(5));
    if (e == ESP_OK) { if (!m.extd && !m.rtr) lsFrame(m.identifier, m.data, m.data_length_code); }
    else if (e != ESP_ERR_TIMEOUT) vTaskDelay(1);
    uint32_t t = millis();
    if (t - tWin >= 1000) {
      tWin = t; lsSecond();
      if (twai_get_status_info(&st) == ESP_OK && st.rx_missed_count + st.rx_overrun_count > miss0) lsBuf = 1;     // the controller dropped frames: busy bus
    }
  }
  canStart(k250, false, false, true);                                // back to what the polling expects (only the ECU answers in)
  listenSt = 0;
}

// ---------- Honda K-line, UART straight to a K-line board (v1.0.13) ----------
static uint8_t klT11[24]; static volatile uint8_t klT11n = 0;        // the last live table (bytes after "71 11"), as the ECU sent it
static volatile int16_t klLastN = -2;                               // v1.4.7: data length of the last table 0x11 request: -1 = no answer, >= 0 = bytes after "71 11", -2 = not asked yet (K-line page diagnostics)
static uint8_t klId[10]; static volatile uint8_t klIdN = 0;          // ECU id (table 0x00)
static int8_t klScanLen[256];                                        // v1.4.8: table scan (table 0x11 empty): data length per table, -1 no answer, -2 not scanned
static uint8_t klScanB[6][12], klScanT[6], klScanBn = 0;             // up to 6 tables with data: number and first 12 bytes (the largest ones kept)
static volatile bool klScanDone = false, klScanInc = false;          // a scan finished (shown on the K-line page) / it stopped after 16 silent tables in a row
static volatile uint16_t klScanCnt = 0; static volatile int16_t klScanCur = -1;   // tables with data / the table being asked now (-1 no scan running)
static uint32_t klScanAt = 0; static bool klScanHad = false;         // start of the last scan (one a minute at most)
static void klScanReset() { klScanDone = false; klScanInc = false; klScanCnt = 0; klScanBn = 0; klScanCur = -1; klScanHad = false; for (int i = 0; i < 256; i++) klScanLen[i] = -2; }
static uint8_t klVw[8][36]; static uint8_t klVwT[8]; static uint8_t klVwN[8]; static volatile uint8_t klVwCnt = 0;   // v1.4.9: viewer: the first 8 tables with data (scan order), their latest bytes
static volatile uint8_t klVwSel = 0, klVwPg = 0;                     // the table on screen / its page (bytes 33.. of a longer table)
static uint8_t klVwPrev[36]; static volatile uint8_t klVwPS = 0xFF;  // the selected table one round before (klVwPS: its index, 0xFF none): changed bytes in colour
static volatile uint32_t klVwRounds = 0; static volatile uint16_t klVwRate = 0; static volatile bool klVwOn = false;   // rounds done / rounds in the last second / the viewer polls now
static bool klE0 = false;                                            // klConnect failed on an empty table 0x11 (the ECU is awake)
static bool klVw17 = false;                                          // the viewer was put on table 0x17 (once)
static void klVwReset() { klVw17 = false; klVwCnt = 0; klVwSel = 0; klVwPg = 0; klVwPS = 0xFF; klVwRounds = 0; klVwRate = 0; klVwOn = false; klE0 = false; }
static void klVwPut(int i, const uint8_t* o, int n) {               // the latest reply of viewer table i (n data bytes)
  if (n > 36) n = 36;
  if (i == klVwSel) { if (klVwPS == i) memcpy(klVwPrev, klVw[i], 36); else { memset(klVwPrev, 0, 36); memcpy(klVwPrev, o, n); } klVwPS = (uint8_t)i; }   // a newly selected table starts with nothing changed
  memset(klVw[i], 0, 36); memcpy(klVw[i], o, n); klVwN[i] = (uint8_t)n;
}
static volatile uint32_t klOk = 0, klBad = 0;                        // tables answered / requests without a usable answer
static volatile uint16_t klRate = 0;                                 // tables answered in the last second
static volatile uint8_t klSt = 0;                                    // 0 off, 1 waking the ECU, 2 linked, 3 no answer, 4 live from table 0x17 (EXPERIMENTAL: table 0x11 is empty on this ECU)
static bool klUp = false;
struct KlLive { int rpm, spd, ect, iat, map; float tps, batt, inj, ign; bool injOk, ignOk; };
static bool mfbActive();
static bool klAbort() { return linkMode != 1 || demoMode || reconnectReq || mfbActive() || Serial.available() > 0; }       // the Jet Honda APP wants the line (or its first bytes are waiting): the gauge steps back
static uint32_t klBaud = 10400;                                      // v1.5.1: the speed the UART was opened at (the YAMAHA K-LINE mode may try 9600; everything else is 10400 as before)
static void klOpen(uint32_t baud) { if (!klUp || klBaud != baud) { if (klUp) Serial2.end(); Serial2.begin(baud, SERIAL_8N1, KL_RX, KL_TX); klUp = true; klBaud = baud; } while (Serial2.available()) Serial2.read(); }
static void klClose() { if (klUp) { Serial2.end(); klUp = false; } pinMode(KL_TX, OUTPUT); digitalWrite(KL_TX, HIGH); }     // the TX pin rests high: a floating pin must not pull the K line down
static void klWake(uint16_t lo = 70, uint16_t hi = 130, uint32_t baud = 10400, bool (*ab)() = nullptr) {   // K line low for 70 ms, then high for 130 ms: the ECU starts to listen (v1.5.1: YAMAHA K-LINE 25 / 25 ms; ab: no pulse once it says stop)
  klClose();
  pinMode(KL_TX, OUTPUT); digitalWrite(KL_TX, HIGH); vTaskDelay(5);
  if (ab && ab()) return;
  digitalWrite(KL_TX, LOW); vTaskDelay(lo);
  digitalWrite(KL_TX, HIGH); vTaskDelay(hi);
  klOpen(baud);
}
// one request: frame = type, length (whole frame), data, checksum (the frame adds up to 0). Returns the reply length (0 = no usable answer), the reply in r.
// A single-wire board repeats every byte we send: that echo is recognised by itself (the reply type never equals the request type) and skipped.
// klRaw: the frame f goes out; the reply is collected into r: the bytes up to and including the length byte (index ml), then the rest of the frame.
// Returns the reply length, 0 = no answer. Checksum and type are the caller's business (the gauge checks them in klSend, the app does it itself).
static int klRaw(const uint8_t* f, int fn, int ml, uint32_t tmo, uint8_t* r, int cap) {
  klOpen();
  while (Serial2.available()) Serial2.read();
  Serial2.write(f, fn);
  static uint8_t b[300]; int k = 0, off = -1; uint32_t t0 = millis(), lim = tmo + (uint32_t)fn * 2;
  while ((uint32_t)(millis() - t0) < lim) {
    bool got = false;
    while (Serial2.available() && k < (int)sizeof b) { b[k++] = (uint8_t)Serial2.read(); got = true; }
    if (off < 0 && k >= 1) { if (b[0] != f[0]) off = 0; else if (k >= fn) off = memcmp(b, f, fn) ? 0 : fn; }
    if (off >= 0 && k - off > ml) {
      int len = b[off + ml];
      if (len < ml + 2 || len > cap) break;                           // not a frame
      if (k - off >= len) { memcpy(r, b + off, len); return len; }
    }
    if (!got) vTaskDelay(1);
  }
  return 0;
}
static int klSend(uint8_t mt, const uint8_t* d, int dl, uint8_t* r, uint32_t tmo = 350) {
  uint8_t f[12]; int n = 0; f[n++] = mt; f[n++] = (uint8_t)(dl + 3);
  for (int i = 0; i < dl && n < 10; i++) f[n++] = d[i];
  uint8_t s = 0; for (int i = 0; i < n; i++) s = (uint8_t)(s + f[i]);
  f[n++] = (uint8_t)(0x100 - s);
  int len = klRaw(f, n, 1, tmo, r, 40);
  if (len < 4) return 0;
  uint8_t sum = 0; for (int i = 0; i < len; i++) sum = (uint8_t)(sum + r[i]);
  if (sum || r[0] != (mt & 0x0F)) return 0;                          // checksum or reply type wrong
  return len;
}
// v1.5.9: the O2 sensor byte, picked by the owner on the K-line page (no Honda table layout names it): its volts go where the narrow band sensor of an OBD-II car goes (PID 14), so the AFR estimate
// (AK_O2, "~O2") works everywhere. Scale: byte x 5 / 256 V, as the other sensor voltages of these tables (an assumption for this one).
static volatile uint16_t klO2 = 0;                                   // table << 8 | byte index (one word: both cores use it), 0 = not picked (NVS: o2t, o2i)
static volatile bool klO2Pick = false;                               // the page waits for a tap on a byte
static volatile uint32_t klO2At = 0, klO2Ask = 0; static volatile float klO2V = 0;   // the last valid reading: when (0 = none) / volts; the last look at the table
static volatile uint8_t klO2Miss = 0;                                // looks in a row without that byte (no answer / a short table)
static void klO2Set(uint16_t w) { klO2 = w; klO2At = 0; klO2Miss = 0; psup[0x14] = false; }
static bool klO2Fresh() { return klO2 && klO2At && notOld(millis() - klO2At, 2000); }
static uint8_t klO2Tab() {                                           // the table that has its own place in the polling (0 = none): the picked one; while the owner is looking for the byte, the one on screen
  if (klO2Pick) { uint8_t c = klVwCnt; return c && klSt != 2 ? klVwT[klVwSel % c] : 0; }
  return (uint8_t)(klO2 >> 8);
}
static bool klO2Due() { return klO2Tab() && millis() - klO2Ask >= (klO2Miss >= 4 ? 3000u : 160u); }      // about 5 times a second; an ECU without this table: every 3 s
static void klO2Feed(uint8_t t, const uint8_t* d, int n) {           // every table answer (n < 0: none) passes here
  if (t != klO2Tab()) return;
  const uint32_t now = millis(); const uint16_t w = klO2; klO2Ask = now;
  if (klO2Pick || demoMode || linkMode != 1) return;
  const int i = w & 255; if (i >= n) { if (klO2Miss < 255) klO2Miss = klO2Miss + 1; return; }      // no answer, or a table too short
  klO2Miss = 0; const float v = d[i] * 5 / 256.0f; if (v > 1.5f) return;      // FF = not available; more than a narrow band sensor gives
  if (klO2At && now - klO2At < 150) return;                          // (table 0x11 / 0x17 come faster: the smoothing of the estimate counts readings)
  klO2V = v; klO2At = now ? now : 1;
  if (linkState == 2) { putVal(0x14, v, now); psup[0x14] = true; }
}
static void klO2Age() { if (!demoMode && psup[0x14] && !klO2Fresh()) psup[0x14] = false; }      // nothing valid for 2 s, or the pick was cleared: not available
static volatile uint32_t klSeenAt = 0;                               // v1.5.11: the last table answer (any table)
static int klTable(uint8_t t, uint8_t* out, int cap, uint32_t tmo = 350) {   // the data bytes of one table (after "71 tt"); -1 = no answer
  uint8_t d[2] = {0x71, t}, r[44];
  int n = klSend(0x72, d, 2, r, tmo);
  if (n < 5 || r[2] != 0x71 || r[3] != t) { klO2Feed(t, r, -1); return -1; }
  klSeenAt = millis();
  int m = n - 5; klO2Feed(t, r + 4, m); if (m > cap) m = cap;
  memcpy(out, r + 4, m); return m;
}
static bool klDecode(const uint8_t* v, int n, KlLive& o) {           // table 0x11 (community layout, as in the Jet_HONDA_APP); unconfirmed on most models
  if (n < 14) return false;
  o.rpm = (v[0] << 8) | v[1]; o.tps = v[3] / 1.6f; o.ect = (int)v[5] - 40; o.iat = (int)v[7] - 40; o.map = v[9]; o.batt = v[12] / 10.0f; o.spd = v[13];
  o.injOk = n >= 16; o.inj = o.injOk ? (float)((v[14] << 8) | v[15]) / 250.0f : 0;
  o.ignOk = n >= 17; o.ign = o.ignOk ? v[16] / 2.0f - 64.0f : 0;
  return true;
}
static void klStore(const KlLive& o) {                               // the gauge's own PIDs: the same screens as on an OBD-II car
  uint32_t t = millis();
  putVal(0x0C, (float)o.rpm, t); putVal(0x0D, (float)o.spd, t); putVal(0x05, (float)o.ect, t); putVal(0x0F, (float)o.iat, t);
  putVal(0x0B, (float)o.map, t); putVal(0x11, fminf(o.tps, 100.0f), t); putVal(0x42, o.batt, t);
  if (o.ignOk) { putVal(0x0E, o.ign, t); psup[0x0E] = true; }
  if (o.injOk) { pv[0xF1] = o.inj; page[0xF1] = t; psup[0xF1] = true; }         // injector pulse, ms (a gauge-only reading, no OBD-II PID)
  noteRpm();
}
// EXPERIMENTAL: an ECU that leaves table 0x11 empty but fills table 0x17 with 19+ bytes (seen on ONE bike, id 01 04 7B 0D 01 00 00 00). Bytes 0..5 look like those of table 0x11
// (coolant 47 -> 58 C while its sensor volts fell 2.07 -> 1.66 V, TPS 0.41 V = 0 %). Bytes 10.. are a GUESS from two videos of that bike, scales as in table 0x11, never checked with a meter:
// 10 = battery x10 (0x70 at idle, up to 0x85 revved), 11-12 = injector pulse, ms x250 (follows the throttle, 0000 with the throttle shut at high rpm = fuel cut), 13 = ignition advance, deg = v/2 - 64
// (rises with rpm, falls with load, 0x93 at idle; the scale is the weakest guess: up to 60 deg at 5500 rpm). 6..9 = FF: no intake temperature, no MAP; no speed either: these stay "not available".
static const int KL17_MIN = 19;                                      // a shorter table 0x17 (the first test bike: 10 bytes) is another layout: raw viewer only
struct Kl17 { int rpm, ect; float tps, batt, inj, ign; bool rpmOk, ectOk, tpsOk, battOk, injOk, ignOk; };  // ..Ok = the ECU gives it (FF = not available)
static bool klDecodeT17(const uint8_t* v, int n, Kl17& o) {
  if (n < KL17_MIN) return false;
  o.rpm = (v[0] << 8) | v[1]; o.rpmOk = plausible(0x0C, (float)o.rpm);
  o.tps = fminf(v[3] / 1.6f, 100.0f); o.tpsOk = v[3] != 0xFF;
  o.ect = (int)v[5] - 40; o.ectOk = v[5] != 0xFF;
  o.batt = v[10] / 10.0f; o.battOk = v[10] >= 60 && v[10] <= 200;    // 6.0 .. 20.0 V
  const int ij = (v[11] << 8) | v[12]; o.inj = ij / 250.0f; o.injOk = ij != 0xFFFF;      // 0 is a reading: fuel cut
  o.ign = v[13] / 2.0f - 64.0f; o.ignOk = v[13] != 0xFF;
  return true;
}
static void klStoreT17(const Kl17& o) {
  uint32_t t = millis();
  if (o.rpmOk) { putVal(0x0C, (float)o.rpm, t); noteRpm(); }
  if (o.ectOk) putVal(0x05, (float)o.ect, t);
  if (o.tpsOk) putVal(0x11, o.tps, t);
  if (o.battOk) putVal(0x42, o.batt, t);
  if (o.ignOk) putVal(0x0E, o.ign, t);
  if (o.injOk) { pv[0xF1] = o.inj; page[0xF1] = t; }                 // (as klStore)
}
// ---------- Jet Honda APP link: MFB-LINK over USB serial ----------
// Frames: 55 AA | type | lenL lenH | payload | xor(type, lenL, lenH, payload). The answer is type|0x80 with payload[0] = 0 ok, 1 no answer from the ECU, 2 refused.
// K wire: PING, WAKE (K low 70 ms, high 130 ms), SENSE (K level) and TXRX (a Honda frame goes out, the ECU's frame comes back, echo removed). While the app uses the wire the
// gauge in the K-line mode keeps its own hands off it, and shows what the app reads (a table 0x11 answer passing through).
// Gauge data (no wire, any mode): SENSORS 0x20 (afr, oil temp, O2 volts, CRP volts), LIVE 0x21 (all live readings), LOG_GET 0x22 (the AFR / CRP log tables), and from v1.0.16 everything
// else the screens show: PIDS 0x23 (all PIDs), TRIP 0x24 (trip, per-minute history, peaks), INFO 0x25 (link, settings, tiles, VIN / ECU / monitors), CODES 0x26 (DTCs + freeze frame), GRAPH 0x27.
enum { MFB_PING = 1, MFB_WAKE = 2, MFB_TXRX = 3, MFB_SENSE = 4, MFB_FLIST = 0x13, MFB_SENSORS = 0x20, MFB_LIVE = 0x21, MFB_LOGGET = 0x22, MFB_PIDS = 0x23, MFB_TRIP = 0x24, MFB_INFO = 0x25, MFB_CODES = 0x26, MFB_GRAPH = 0x27, MFB_BAUD = 0x28 };
#define MFB_ID "JET SMART GAUGE " FW_VERSION
static uint8_t mfbB[300]; static uint16_t mfbN = 0;
static uint8_t mfbB2[300]; static uint16_t mfbN2 = 0;                  // the Bluetooth frame buffer (its own: the two links never mix their bytes)
static volatile uint8_t mfbVia = 0;                                  // the link of the frame being answered: 0 = USB, 1 = Bluetooth LE
static volatile bool appConn = false;                                // a phone is connected over Bluetooth LE
static void appBleSend(const uint8_t* b, uint16_t n);
static volatile uint32_t mfbAt = 0, mfbHold = 0, mfbSeenAt = 0, mfbFrames = 0; static volatile uint16_t mfbRn = 0; static volatile bool mfbSeen = false;
static uint32_t mfbBaud = 115200;                                      // speed of the USB port right now: it always starts at 115200; the app may ask for a faster one (BAUD 0x28), a silent port goes back
static void mfbSetBaud(uint32_t b) { if (b == mfbBaud) return; Serial.flush(); Serial.updateBaudRate(b); mfbBaud = b; }     // flush: the answer that is still on its way leaves at the old speed
static SemaphoreHandle_t mfbMx = nullptr;                              // one reader of the USB port at a time (obdTask in the K-line mode, mfbTask otherwise)
static bool mfbActive() { return linkMode == 1 && mfbSeen && (uint32_t)(millis() - mfbAt) < mfbHold; }     // the app has the K wire (K-line mode: the gauge keeps off it)
static bool mfbLinked() { return mfbSeen && (uint32_t)(millis() - mfbSeenAt) < 8000; }                     // the app talked to the gauge within the last 8 s
static bool mfbBusy() { return mfbSeen && (uint32_t)(millis() - mfbSeenAt) < 1500; }                       // ... and it is asking right now: the sync icon turns
static bool appLinked() { return mfbLinked() || appConn; }                                                 // the Jet Honda APP is there: on the USB port or connected over Bluetooth LE
static void mfbReply(uint8_t type, uint8_t st, const uint8_t* d = nullptr, uint16_t n = 0) {
  uint8_t h[6]; uint16_t L = (uint16_t)(n + 1);
  h[0] = 0x55; h[1] = 0xAA; h[2] = (uint8_t)(type | 0x80); h[3] = (uint8_t)(L & 255); h[4] = (uint8_t)(L >> 8); h[5] = st;
  uint8_t x = h[2] ^ h[3] ^ h[4] ^ h[5]; for (uint16_t i = 0; i < n; i++) x ^= d[i];
  if (mfbVia == 1) {                                                  // asked over Bluetooth LE: the whole frame goes back the same way (cut into notifications there)
    static uint8_t ob[300];
    if (n <= sizeof ob - 7) { memcpy(ob, h, 6); if (n) memcpy(ob + 6, d, n); ob[6 + n] = x; appBleSend(ob, (uint16_t)(7 + n)); return; }
    uint8_t* fb = (uint8_t*)malloc(7 + (size_t)n); if (!fb) return;                      // a big answer (the AFR map): a buffer for this one frame
    memcpy(fb, h, 6); memcpy(fb + 6, d, n); fb[6 + n] = x; appBleSend(fb, (uint16_t)(7 + n)); free(fb); return;
  }
  Serial.write(h, 6); if (n) Serial.write(d, n); Serial.write(x);
}
static void mfbWatch(const uint8_t* r, int L) {                      // an ECU answer on its way to the app: table 0x11 feeds the gauge's screens, table 0x00 the ECU id (K-line mode only)
  if (linkMode != 1 || demoMode) return;                              // (DEMO: the simulated readings are the only ones the screens see)
  uint8_t sum = 0; for (int i = 0; i < L; i++) sum = (uint8_t)(sum + r[i]);
  if (sum || L < 6 || r[0] != 0x02 || r[2] != 0x71) return;
  int m = L - 5; if (m > 24) m = 24;
  if (r[3] == 0x11) {
    KlLive lv;
    if (m >= 14 && klDecode(r + 4, m, lv)) { memcpy(klT11, r + 4, m); klT11n = (uint8_t)m; klStore(lv); klOk = klOk + 1; mfbRn = mfbRn + 1; klSt = 2; linkState = 2; }
  } else if (r[3] == 0x00) { klIdN = (uint8_t)(m > 10 ? 10 : m); memcpy(klId, r + 4, klIdN); }
}
static void mfbSync(uint8_t type, const uint8_t* p, uint16_t n);       // SENSORS / LIVE / LOG_GET / PIDS / TRIP / INFO / CODES / GRAPH: defined with the data log, further down
static void mfbHandle(uint8_t type, const uint8_t* p, uint16_t n) {
  uint32_t now = millis(); mfbSeenAt = now; mfbSeen = true; mfbFrames = mfbFrames + 1;
  if (type == MFB_PING || type == MFB_WAKE || type == MFB_SENSE || type == MFB_TXRX) { mfbAt = now; mfbHold = 8000; }       // the K wire is the app's for a while
  switch (type) {
    case MFB_PING: mfbReply(type, 0, (const uint8_t*)MFB_ID, (uint16_t)strlen(MFB_ID)); break;
    case MFB_WAKE: klWake(); mfbReply(type, 0); break;
    case MFB_SENSE: { klClose(); pinMode(KL_RX, INPUT); vTaskDelay(2); uint8_t v = digitalRead(KL_RX) ? 1 : 0; klOpen(); mfbReply(type, 0, &v, 1); } break;
    case MFB_TXRX: {
      if (n < 4) { mfbReply(type, 2); break; }
      uint8_t ml = p[0]; uint32_t tmo = (uint32_t)p[1] | ((uint32_t)p[2] << 8); static uint8_t rx[256];
      if (ml > 4) { mfbReply(type, 2); break; }
      if (p[3] != 0x72 && p[3] != 0xFE) mfbHold = 60000;             // anything but a ping or a table / DTC request (flash, EEPROM): the line stays the app's for a minute
      int L = klRaw(p + 3, n - 3, ml, tmo, rx, (int)sizeof rx);
      if (L) { mfbReply(type, 0, rx, (uint16_t)L); mfbWatch(rx, L); } else mfbReply(type, 1);
    } break;
    case MFB_FLIST: mfbReply(type, 0); break;                         // no file store on this gauge
    case MFB_BAUD: {                                                  // BAUD: payload = speed (u32, little endian): 230400 / 460800 / 921600, or 115200 to go back. The answer still leaves at the old speed, then the port changes; the app does the same when it has read it
      uint32_t b = n >= 4 ? ((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)) : 0;
      if (mfbVia == 1 || (b != 115200 && b != 230400 && b != 460800 && b != 921600)) { mfbReply(type, 2); break; }       // (asked over Bluetooth: refused, that link has no speed to change)
      mfbReply(type, 0, p, 4); mfbSetBaud(b);
    } break;
    case MFB_SENSORS: case MFB_LIVE: case MFB_LOGGET: case MFB_PIDS: case MFB_TRIP: case MFB_INFO: case MFB_CODES: case MFB_GRAPH: mfbSync(type, p, n); break;
    default: mfbReply(type, 2);                                       // files: not on this gauge
  }
}
static void mfbParse(uint8_t* B, uint16_t& N, uint8_t v) {
  if (N == 0) { if (v == 0x55) B[N++] = v; return; }
  if (N == 1) { if (v == 0xAA) B[N++] = v; else if (v != 0x55) N = 0; return; }
  if (N >= 300) { N = 0; return; }
  B[N++] = v;
  if (N >= 5) {
    uint16_t L = (uint16_t)(B[3] | (B[4] << 8));
    if (L > 300 - 6) { N = 0; return; }
    if (N == 6 + L) {
      uint8_t x = B[2] ^ B[3] ^ B[4]; for (uint16_t i = 0; i < L; i++) x ^= B[5 + i];
      if (x == B[5 + L]) mfbHandle(B[2], B + 5, L);
      N = 0;
    }
  }
}
static void mfbFeed(uint8_t v) { mfbVia = 0; mfbParse(mfbB, mfbN, v); }

// ---------- Jet Honda APP over Bluetooth LE (Nordic UART service: the app already knows it as a Smart Gauge) ----------
// The gauge is the BLE peripheral "Jet Smart Gauge"; the phone writes MFB-LINK frames to the RX characteristic and gets the answers as notifications on TX (no pairing code).
// The phone never touches the car or the K wire by itself: it asks the gauge. The USB port keeps answering the same frames, so a cable still works as before.
#define APP_BLE_NAME "Jet Smart Gauge"                                    // the name the Jet Honda APP looks for
#ifndef UPD_BUILD
#define APP_NUS_SVC "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define APP_NUS_RX  "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define APP_NUS_TX  "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
#define APP_BLE_MIN_HEAP 90000                                            // free heap needed before the BLE stack is started
static bool bleReady = false;
static BLEServer* appSrv = nullptr; static BLECharacteristic* appTx = nullptr;
static volatile uint16_t appMtu = 23, appConnId = 0; static bool appAdv = false;
static uint8_t appRx[768]; static volatile uint16_t appH = 0, appT = 0;     // what the phone wrote (BLE task) -> mfbPoll
static portMUX_TYPE appMux = portMUX_INITIALIZER_UNLOCKED;
static void appRxClear() { portENTER_CRITICAL(&appMux); appH = 0; appT = 0; portEXIT_CRITICAL(&appMux); mfbN2 = 0; }
static uint32_t appTryAt = 0;                                            // when the BLE server was last tried (a failed try waits 20 s)
class AppSrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    appConn = true; appMtu = 23; appConnId = p->connect.conn_id; appAdv = false; appRxClear();
    s->updateConnParams(p->connect.remote_bda, 12, 24, 0, 500);          // 15-30 ms between connection events: quick answers, air time to spare
  }
  void onDisconnect(BLEServer*) override { appConn = false; appMtu = 23; appAdv = false; appRxClear(); }                 // appBleTick advertises again
  void onMtuChanged(BLEServer*, esp_ble_gatts_cb_param_t* p) override { appMtu = p->mtu.mtu; }
};
class AppRxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {                           // BLE task: only store the bytes, mfbPoll answers them
    std::string v = c->getValue();
    portENTER_CRITICAL(&appMux);
    for (size_t i = 0; i < v.size(); i++) { uint16_t nx = (uint16_t)((appH + 1) % sizeof appRx); if (nx == appT) break; appRx[appH] = (uint8_t)v[i]; appH = nx; }
    portEXIT_CRITICAL(&appMux);
  }
};
static void appBlePump() {                                                // inside mfbPoll: the bytes of the phone go through the BLE frame buffer
  for (;;) {
    uint8_t t[32]; int n = 0;
    portENTER_CRITICAL(&appMux); while (n < 32 && appT != appH) { t[n++] = appRx[appT]; appT = (uint16_t)((appT + 1) % sizeof appRx); } portEXIT_CRITICAL(&appMux);
    if (!n) break;
    for (int i = 0; i < n; i++) { mfbVia = 1; mfbParse(mfbB2, mfbN2, t[i]); }
  }
  mfbVia = 0;
}
static void appBleSend(const uint8_t* b, uint16_t n) {                   // one frame = a few notifications (at most MTU - 3 bytes each, 20 until the phone asks for more)
  if (!appConn || !appTx) return;
  uint16_t chunk = appMtu > 23 ? (uint16_t)(appMtu - 3) : 20; if (chunk > 180) chunk = 180;
  for (uint16_t o = 0; o < n && appConn; o = (uint16_t)(o + chunk)) { uint16_t c = (uint16_t)min<int>(chunk, n - o); appTx->setValue((uint8_t*)(b + o), c); appTx->notify(); vTaskDelay(n > 400 ? 12 : 3); }
}
static bool appBleUp() {                                                  // the BLE stack + the Nordic UART server (once)
  if (appSrv) return true;
  if (!bleReady && ESP.getFreeHeap() < APP_BLE_MIN_HEAP) return false;   // not enough memory for the BLE stack: tried again in 20 s
  if (!bleReady) { BLEDevice::init(APP_BLE_NAME); BLEDevice::setMTU(185); bleReady = true; }
  appSrv = BLEDevice::createServer(); appSrv->setCallbacks(new AppSrvCb());
  BLEService* sv = appSrv->createService(APP_NUS_SVC);
  appTx = sv->createCharacteristic(APP_NUS_TX, BLECharacteristic::PROPERTY_NOTIFY); appTx->addDescriptor(new BLE2902());
  BLECharacteristic* rx = sv->createCharacteristic(APP_NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR); rx->setCallbacks(new AppRxCb());
  sv->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising(); adv->addServiceUUID(APP_NUS_SVC); adv->setScanResponse(true);
  appAdv = false;
  return true;
}
static void appBleTick() {                                                // appBleTask: starts / stops the phone link, keeps it advertising while nobody is connected
  if (!appBleOn) {                                                        // switched off: no advertising, a connected phone is let go (the BLE stack itself stays as it is)
    if (appSrv && appAdv) { BLEDevice::getAdvertising()->stop(); appAdv = false; }
    if (appSrv && appConn) appSrv->disconnect(appConnId);
    return;
  }
  if (!appSrv) {
    uint32_t now = millis(); if (appTryAt && now - appTryAt < 20000) return;
    appTryAt = now ? now : 1;
    if (!appBleUp()) return;
  }
  if (!appConn && !appAdv) { BLEDevice::getAdvertising()->start(); appAdv = true; }
}
static bool appBleStarted() { return appSrv != nullptr; }
#else
static bool appBleStarted() { return false; }                             // the updater image has no Bluetooth: tiny stand-ins
static void appBlePump() {}
static void appBleSend(const uint8_t*, uint16_t) {}
static void appBleTick() {}
#endif
static void appBleTask(void*) { vTaskDelay(1500); for (;;) { appBleTick(); vTaskDelay(250); } }

static void mfbPoll() {
  bool lk = mfbMx && xSemaphoreTake(mfbMx, 0) == pdTRUE;
  if (mfbMx && !lk) return;                                           // the other task is serving the app right now
  if (mfbBaud != 115200 && (uint32_t)(millis() - mfbSeenAt) > 2000) mfbSetBaud(115200);     // the app is gone (closed, crashed, cable pulled): back to the speed every start begins with
  while (Serial.available()) mfbFeed((uint8_t)Serial.read());
  appBlePump();                                                       // ... and what the phone wrote over Bluetooth LE
  if (lk) xSemaphoreGive(mfbMx);
}
static void mfbTask(void*) { for (;;) { if (linkMode != 1) mfbPoll(); vTaskDelay(1); } }       // car mode: obdTask is busy with the car, so the app link has its own little task

static void klScan() {                                               // v1.4.8: every other table once, right after an empty table 0x11 (the ECU is awake): what has data, raw
  uint8_t o[40]; int silent = 0; bool ab = false;                   // (a table is at most sizeof o bytes here: klScanLen[] is int8_t)
  klScanDone = false; klScanInc = false; klScanCnt = 0; klScanBn = 0; klScanHad = true; klScanAt = millis();
  uint8_t pc = klVwCnt, ps = pc ? klVwT[klVwSel % pc] : 0; klVwCnt = 0; klVwPS = 0xFF;   // v1.4.9: the viewer list is built again (the table on screen stays selected)
  for (int i = 0; i < 256; i++) klScanLen[i] = -2;
  klScanLen[0x11] = 0;
  static const uint8_t KT[] = {0x17, 0x20, 0x67, 0x70, 0xD0, 0xD1}; unsigned kx = 0;      // v1.5.11: the tables seen with live data on real bikes: asked even when the scan is cut short
  for (int t = 1; t < 256; t++) {
    if (t == 0x11) continue;
    if (klAbort()) { ab = true; break; }
    if (klScanInc) {                                                 // cut: only what is left of that list
      while (kx < sizeof KT && klScanLen[KT[kx]] != -2) kx++;
      if (kx >= sizeof KT) break;
      t = KT[kx];
    }
    klScanCur = (int16_t)t;
    int n = klTable((uint8_t)t, o, sizeof o, 120); klScanLen[t] = (int8_t)n;
    if (n < 0) {
      if (klScanInc || ++silent < 16) continue;
      klScanInc = true;                                              // 16 silent in a row: asleep, or the range is not served
      if (t >= KT[sizeof KT - 1]) break;                             // (the whole list was asked already)
      uint8_t p = 0x72, r[44];
      if (!klAbort() && !klSend(0xFE, &p, 1, r) && !klAbort()) { klWake(); if (!klSend(0xFE, &p, 1, r)) break; }      // v1.5.11: still awake? else woken once more; no answer at all: the end
      continue;
    }
    silent = 0;
    if (n > 0) {
      klScanCnt = klScanCnt + 1; int k = klScanBn;
      if (k >= 6) { k = 0; for (int j = 1; j < 6; j++) if (klScanLen[klScanT[j]] < klScanLen[klScanT[k]]) k = j; if (klScanLen[klScanT[k]] >= n) k = -1; }   // full: the smallest kept table makes room
      if (k >= 0) { klScanT[k] = (uint8_t)t; memset(klScanB[k], 0, 12); memcpy(klScanB[k], o, n > 12 ? 12 : n); if (k == klScanBn) klScanBn++; }
      if (klVwCnt < 8 || (t == 0x17 && n >= KL17_MIN)) { uint8_t c = klVwCnt < 8 ? klVwCnt : 7; klVwT[c] = (uint8_t)t; memset(klVw[c], 0, 36); memcpy(klVw[c], o, n > 36 ? 36 : n); klVwN[c] = (uint8_t)(n > 36 ? 36 : n); klVwCnt = c + 1; }   // v1.4.9
    }
    vTaskDelay(15);                                                  // the next request at once: the ECU must not fall asleep
  }
  klScanCur = -1; klScanDone = !ab;                                  // stopped for the app / a mode change: nothing shown, the next try a minute later
  { uint8_t s = 0; for (uint8_t j = 0; j < klVwCnt; j++) if (klVwT[j] == ps) s = j; klVwSel = s; }
}
static bool klConnect() {                                            // wake, ping, ECU id (the live table is accepted too): all within a few seconds, or the ECU goes back to sleep
  uint8_t r[44], p = 0x72, o[24]; bool e0 = false;                   // e0: the last thing the ECU said was an empty table 0x11 (it is awake)
  for (int a = 0; a < 2 && !klAbort(); a++) {
    klSt = 1; klWake(); e0 = false;
    if (!klSend(0xFE, &p, 1, r)) continue;
    int n = klTable(0x00, o, sizeof o);
    if (n < 0 && !klAbort()) n = klTable(0x00, o, sizeof o);
    if (n >= 0) { klIdN = (uint8_t)(n > 10 ? 10 : n); memcpy(klId, o, klIdN); } else klIdN = 0;   // an ECU without table 0 may still give the live table
    if (klAbort()) break;
    KlLive lv;
    for (int t = 0; t < 3 && !klAbort(); t++) {                      // v1.4.7: the live table up to 3 times (a slow ECU after the id table)
      if (t) { vTaskDelay(40); if (klAbort()) break; }
      n = klTable(0x11, o, sizeof o); klLastN = (int16_t)n; e0 = n == 0;
      if (n >= 14 && klDecode(o, n, lv)) { memcpy(klT11, o, n); klT11n = (uint8_t)n; klStore(lv); klOk = klOk + 1; klScanDone = false; return true; }   // linked only when the live table really comes
    }
  }
  klE0 = e0;
  if (e0 && !klAbort() && (!klScanHad || millis() - klScanAt >= 60000)) klScan();   // v1.4.8: awake but no data in 0x11: which tables have data?
  return false;
}
// v1.5.11: the automatic search (elmInit, OBD-II mode): one wake pulse, ping, ECU id and live table with the timing of klConnect(). Nothing else is sent; the Honda mode itself is switched on by loop() (hkStep).
static bool hkCar() { return vehModel >= 0 && !(MODELS[vehModel].flags & VF_M); }      // the owner picked a car (a CAN-only one too): never a Honda motorcycle's pulse on its plug
static bool yAppWire();
static bool hkStop() { return abortWait() || canPinSel || hkCar() || kWake() || yAppWire() || Serial.available() > 0; }      // (kWake: a CAN frame flies: the car woke up)
static void hkProbe() {
  if (hkStop()) return;
  uint8_t r[44], p = 0x72, o[24]; int n = -1;
  klWake(70, 130, 10400, hkStop);
  if (!hkStop() && klSend(0xFE, &p, 1, r) && !hkStop()) {
    klTable(0x00, o, sizeof o);
    for (int t = 0; t < 3 && n < 0 && !hkStop(); t++) { if (t) vTaskDelay(40); n = klTable(0x11, o, sizeof o); }
  }
  klClose(); kWake();                                                // (a CAN frame meanwhile: the sweep goes on with the CAN bus at once)
  if (n == 0 || n >= 14) hkFound = true;                             // the live table, or an empty one (klRun() then looks at the others, table 0x17 first of all)
}
static void hexBytes(char* d, size_t cap, const uint8_t* b, int n) { size_t k = 0; d[0] = 0; for (int i = 0; i < n && k + 3 < cap; i++) k += snprintf(d + k, cap - k, i ? " %02X" : "%02X", b[i]); }
static void klLinkInit(const uint8_t* pids, unsigned np) {          // a live link starts: only these readings exist
  memset(psup, 0, sizeof psup);
  for (unsigned i = 0; i < np; i++) psup[pids[i]] = true;
  protoNum = 0; multiOk = false; kMulti = false; resetPollState(); obdRpmMs = 0;
  ecuHybrid = false; ecuDieselKnown = true; ecuDiesel = false; mil = false; dtcCount = 0; monValid = false; vinPending = false; klRate = 0;
}
static void klServeReq() {                                           // the code / freeze / ECU info pages: only the ECU info is available on this link
  if (req) {
    int q = req; req = 0;
    if (q == 1 || q == 2) codeState = 4;
    else if (q == 3) frzState = 3;
    else if (q == 4) { strcpy(ecuName, "HONDA K-LINE"); hexBytes(calId, sizeof calId, klId, klIdN > 6 ? 6 : klIdN); }
  }
  if (listenWant) listenSt = 4;                                      // the CAN listen page has nothing to listen to here
}
static void klO2Poll() {                                             // the extra read of the O2 table between the live ones; its misses never count for the link
  uint8_t o[40]; const uint8_t t = klO2Tab(); int m = t ? klTable(t, o, sizeof o, 120) : -1;
  if (m >= 0) for (int i = 0; i < klVwCnt; i++) if (klVwT[i] == t) klVwPut(i, o, m);
}
static void klRun() {                                                // obdTask: this is the whole link while the K-line mode is on
  linkDown(); reconnectReq = false; klSt = 0; linkState = 1;
  bool linked = false; int misses = 0; uint16_t rn = 0; uint32_t tRate = millis();
  bool vw = false, vUp = false, vHad = false; int vi = 0, vMiss = 0; uint16_t vRn = 0; klVwOn = false;   // v1.4.9: the raw table viewer (table 0x11 empty, the scan found data)
  klSeenAt = millis();
  bool t17 = false; int tMiss = 0; uint32_t tN = 0, t11At = 0;       // EXPERIMENTAL: live from table 0x17 / misses in a row / reads done / the last look at table 0x11
  while (linkMode == 1 && !reconnectReq) {
    mfbPoll(); klO2Age();
    uint32_t now = millis();
    if (mfbActive() || demoMode) klSeenAt = now;                     // (nobody asks the ECU meanwhile)
    if (t17 && (mfbActive() || demoMode)) { t17 = false; klRate = 0; if (klSt == 4) { klSt = 3; linkState = 1; } }   // the app / DEMO: out of the table 0x17 state (klSt 2: the app just read a live table 0x11 through us)
    if (mfbActive()) {                                               // the Jet Honda APP has the line: answer it, keep off the K wire, count what it reads
      linked = false; vw = false; vUp = false; klVwOn = false; klVwRate = 0;
      if (now - tRate >= 1000) { klRate = mfbRn; mfbRn = 0; tRate = now; }
      vTaskDelay(1); continue;
    }
    if (demoMode) { linked = false; vw = false; vUp = false; klVwOn = false; klVwRate = 0; klSt = 0; klRate = 0; linkState = 0; vTaskDelay(5); continue; }     // DEMO: no wake-ups on the K line, the app link above is still served
    if (t17) {                                                       // EXPERIMENTAL: table 0x17 back to back; every 10th time another viewer table, every 5 s table 0x11
      klServeReq();
      uint8_t o[40]; Kl17 g; int n = klTable(0x17, o, sizeof o);
      if (demoMode || linkMode != 1) continue;                       // switched while we waited for the answer: not stored
      if (klDecodeT17(o, n, g)) {
        klStoreT17(g); klOk = klOk + 1; rn++; tMiss = 0;
        if (tN++ % 4 == 0) for (int i = 0; i < klVwCnt; i++) if (klVwT[i] == 0x17) klVwPut(i, o, n);     // the page: a few times a second is enough (changed bytes stay readable)
      } else {
        klBad = klBad + 1;
        if (++tMiss >= 4) {                                          // like the normal link: 4 in a row, wake the ECU again
          if (n >= 0) klScanLen[0x17] = (int8_t)n;                   // (it answers, but too short: the raw viewer next)
          t17 = false; linkState = 1; klSt = 3; klRate = 0; continue;
        }
      }
      now = millis(); if (now - tRate >= 1000) { klRate = rn; rn = 0; tRate = now; }
      vTaskDelay(15);
      if (tMiss || klAbort()) continue;
      if (klO2Due()) { klO2Poll(); vTaskDelay(15); if (klAbort()) continue; }      // v1.5.9: the O2 table has its own place
      if (now - t11At >= 5000) {                                     // a table 0x11 with data always wins
        uint8_t t[24]; KlLive lv; int m = klTable(0x11, t, sizeof t); klLastN = (int16_t)m; t11At = millis();
        if (demoMode || linkMode != 1) continue;
        if (m >= 14 && klDecode(t, m, lv)) { memcpy(klT11, t, m); klT11n = (uint8_t)m; klStore(lv); klOk = klOk + 1; klScanDone = false; t17 = false; vUp = true; continue; }
        vTaskDelay(15);
      } else if (tN % 10 == 0 && klVwCnt > 1) {
        if (++vi >= klVwCnt) vi = 0;
        if (klVwT[vi] == 0x17 && ++vi >= klVwCnt) vi = 0;
        int m = klTable(klVwT[vi], o, sizeof o, 120); if (m >= 0) klVwPut(vi, o, m);
        vTaskDelay(15);
      }
      continue;
    }
    if (vw) {                                                        // v1.4.9: the data tables round-robin, one request each pass (the ECU stays awake), the latest bytes kept
      if (klO2Due()) { klO2Poll(); vTaskDelay(15); if (klAbort()) continue; }
      uint8_t o[40]; int c = klVwCnt; if (vi >= c) vi = 0;
      int n = c ? klTable(klVwT[vi], o, sizeof o) : -1;
      if (n >= 0) { klVwPut(vi, o, n); vHad = true; }
      if (++vi >= c) {                                               // a round done: table 0x11 once (data there -> the normal link), then the 4-miss rule
        vi = 0; klVwRounds = klVwRounds + 1; vRn++;
        if (!klAbort()) {
          uint8_t t[24]; KlLive lv; vTaskDelay(15); int m = klTable(0x11, t, sizeof t); klLastN = (int16_t)m;
          if (m >= 14 && klDecode(t, m, lv)) { memcpy(klT11, t, m); klT11n = (uint8_t)m; klStore(lv); klOk = klOk + 1; klScanDone = false; vw = false; vUp = true; klVwOn = false; continue; }
        }
        if (vHad) vMiss = 0;
        else if (++vMiss >= 4) { vw = false; klVwOn = false; klVwRate = 0; continue; }   // 4 rounds without any answer: wake the ECU again (a new scan only after 60 s)
        vHad = false;
      }
      now = millis(); if (now - tRate >= 1000) { klVwRate = vRn; vRn = 0; tRate = now; }
      vTaskDelay(15);
      continue;
    }
    if (!linked) {
      bool ok = vUp || klConnect(); vUp = false;                     // vUp: the viewer just got the live table
      if (!ok) {
        if (klE0 && klScanDone && klScanLen[0x17] >= KL17_MIN && !klAbort()) {     // EXPERIMENTAL: awake, 0x11 empty, a long table 0x17: live from there
          static const uint8_t KP17[] = {0x0C, 0x05, 0x11, 0x42, 0x0E, 0xF1}; for (uint8_t p : KP17) page[p] = 0;      // (nothing older than this link)
          klLinkInit(KP17, sizeof KP17);
          t17 = true; tMiss = 0; tN = 0; vi = 0; rn = 0; tRate = t11At = millis(); klVwRate = 0;
          if (!klVw17) { klVw17 = true; for (uint8_t i = 0; i < klVwCnt; i++) if (klVwT[i] == 0x17) { klVwSel = i; klVwPg = 0; } }     // the page opens on that table (once: later the owner's choice stays)
          klSt = 4; linkState = 2; continue;
        }
        if (klE0 && klScanDone && klVwCnt && !klAbort()) { vw = true; klVwOn = true; vi = 0; vMiss = 0; vHad = false; vRn = 0; klVwRate = 0; tRate = millis(); linkState = 1; klSt = 3; klRate = 0; continue; }   // v1.4.9: awake, 0x11 empty, data elsewhere: the viewer instead of a new wake
        if (!klAbort()) { linkState = 1; klSt = 3; klRate = 0; }
        if (klAuto && !klAbort() && millis() - klSeenAt >= 30000) hkGone = true;      // v1.5.11: found by the search and silent for 30 s: loop() goes back to the search (it may be a car now)
        for (int i = 0; i < 240 && !klAbort(); i++) vTaskDelay(5);   // the next wake in about a second, but the app is served meanwhile
        continue;
      }
      { static const uint8_t KP[] = {0x0C, 0x0D, 0x05, 0x0F, 0x0B, 0x11, 0x42}; klLinkInit(KP, sizeof KP); }
      klSt = 2; linkState = 2; linked = true; misses = 0; rn = 0; tRate = now;
    }
    klServeReq();
    uint8_t t[24]; int n = klTable(0x11, t, sizeof t); KlLive lv;
    bool good = n >= 14 && klDecode(t, n, lv);
    if (!good && !klAbort()) { vTaskDelay(30); if (!klAbort()) { n = klTable(0x11, t, sizeof t); good = n >= 14 && klDecode(t, n, lv); } }   // v1.4.7: a miss is asked once more before it counts
    klLastN = (int16_t)n;
    if (good) {
      memcpy(klT11, t, n); klT11n = (uint8_t)n; klStore(lv); klOk = klOk + 1; rn++; misses = 0;
    } else {
      klBad = klBad + 1;
      if (++misses >= 4) { linked = false; linkState = 1; klSt = 3; klRate = 0; continue; }   // 4 requests in a row without a usable answer: wake the ECU again
      vTaskDelay(20);
    }
    if (good && klO2Due() && !klAbort()) { vTaskDelay(15); klO2Poll(); }        // v1.5.9 (never due when the byte is in table 0x11 itself)
    now = millis(); if (now - tRate >= 1000) { klRate = rn; rn = 0; tRate = now; }
    vTaskDelay(1);
  }
  klClose(); klSt = 0; klVwOn = false;
}

// ---------- v1.5.1: YAMAHA K-LINE (experimental): Y-DIS / KWP2000 / listen-only starts, the raw bytes on the Bus page ----------
// No verified Yamaha documentation exists: the gauge tries the starts hobbyists describe (Mio GT 115 Y-DIS: fast init 25 / 25 ms, 12 len cmd .. sum; plain ISO 14230 KWP2000;
// a wake pulse and listen) and shows every byte it gets. Nothing reaches pv[] / psup[] / the app frames: the decode below the bytes is drawn on that page only, as a guess.
enum { Y_IDLE, Y_WAKE, Y_TX, Y_OK, Y_NOANS, Y_BADCK, Y_NEG, Y_BYTES, Y_OTHER, Y_LISTEN, Y_HEARD, Y_LOST, Y_APP, Y_DEMO };
static volatile uint8_t yCombo = 0, yCur = 0;                        // start variant + speed: 0..2 = V1 / V2 / V3 at 10400, 3..5 the same at 9600 (yCur: the one of the attempt on screen)
static volatile bool yPin = false;                                   // the owner pinned the variant (else the next one after every failed attempt)
static volatile uint8_t ySt = Y_IDLE, yStep = 0, yStage = 0, yNeg = 0; // status / 0 init, 1 live, 2 DTC / 0 -, 1 wake, 2 init, 3 live / the code of a 7F answer
static volatile uint32_t yAtt = 0, yOkN = 0; static volatile uint16_t yRate = 0;
static uint8_t yTx[20], yRx[24], yRxP[24], yLive[20], yDtc[16]; static volatile uint8_t yTxN = 0, yRxN = 0, yRxPN = 0, yLiveN = 0, yDtcN = 0;
static volatile bool yDtcHad = false;
static void yKReset() { ySt = Y_IDLE; yStep = 0; yStage = 0; yNeg = 0; yAtt = 0; yOkN = 0; yRate = 0; yTxN = 0; yRxN = 0; yRxPN = 0; yLiveN = 0; yDtcN = 0; yDtcHad = false; }
static bool yAppWire() { return mfbSeen && (uint32_t)(millis() - mfbAt) < mfbHold; }          // the Jet Honda APP used the K wire (PING / WAKE / SENSE / TXRX) lately: the gauge keeps off it
static bool yAbort() { return linkMode != 2 || demoMode || reconnectReq || yAppWire(); }
static void yNoReq() {                                               // the code / freeze / ECU pages: nothing on this link (they ask only when linked; never, here)
  int q = req; req = 0;
  if (q == 1 || q == 2) codeState = 4; else if (q == 3) frzState = 3;
}
static int yFrameLen(const uint8_t* b, int n, bool kwp) {            // the length of the frame at b (0 = not known yet / not a frame start)
  if (!kwp) return (b[0] == 0x80 && n >= 2) ? 2 + b[1] : 0;           // Y-DIS: 80 len cmd data.. sum (len = the bytes after it)
  if ((b[0] & 0xC0) != 0x80 && (b[0] & 0xC0) != 0xC0) return 0;       // KWP2000 with addresses: fmt tgt src [len] data.. sum
  int L = b[0] & 0x3F; if (L) return 3 + L + 1;
  return n >= 4 ? 4 + b[3] + 1 : 0;
}
// one frame out, the answer in: the board's echo of our bytes is skipped, the bytes are collected until a whole frame (by its header) or 30 ms of silence or tmo without a byte
static int yXfer(const uint8_t* f, int fn, uint32_t tmo, bool kwp, uint8_t* r, int cap) {
  if (fn > (int)sizeof yTx) fn = sizeof yTx;
  memcpy(yTx, f, fn); yTxN = (uint8_t)fn;
  while (Serial2.available()) Serial2.read();
  Serial2.write(f, fn);
  uint8_t b[64]; int k = 0, off = -1; uint32_t t0 = millis(), tl = t0;
  for (;;) {
    bool got = false;
    while (Serial2.available() && k < (int)sizeof b) { b[k++] = (uint8_t)Serial2.read(); got = true; }
    uint32_t now = millis(); if (got) tl = now;
    if (off < 0 && k >= 1) { if (b[0] != f[0]) off = 0; else if (k >= fn) off = memcmp(b, f, fn) ? 0 : fn; }
    if (off >= 0 && k > off) { int L = yFrameLen(b + off, k - off, kwp); if (L && k - off >= L) break; }
    if (k > (off < 0 ? 0 : off) && now - tl >= 30) break;           // bytes came, then silence
    if (yAbort() || now - t0 >= tmo + (uint32_t)fn * 2 || k >= (int)sizeof b) break;
    if (!got) vTaskDelay(1);
  }
  if (off < 0) off = 0;                                              // a part of our echo only (or an answer that starts like it): shown as it is
  int n = k - off; if (n > cap) n = cap;
  memcpy(r, b + off, n);
  if (yAbort()) return 0;                                            // cut short by a stop: not shown as an answer
  if (n) { memcpy(yRxP, yRx, sizeof yRx); yRxPN = yRxN; memcpy(yRx, r, n > (int)sizeof yRx ? sizeof yRx : n); yRxN = (uint8_t)(n > (int)sizeof yRx ? sizeof yRx : n); }
  return n;
}
// the answer of yXfer: Y_OK (*d / *dn = the data after the command byte), Y_NOANS, Y_BADCK, Y_NEG, Y_OTHER (a frame, another command), Y_BYTES (no frame)
static uint8_t yCheck(const uint8_t* r, int n, bool kwp, uint8_t want, const uint8_t** d, int* dn) {
  if (!n) return Y_NOANS;
  int L = yFrameLen(r, n, kwp); if (!L || L > n || L < (kwp ? 5 : 4)) return Y_BYTES;
  uint8_t s = 0; for (int i = 0; i < L - 1; i++) s = (uint8_t)(s + r[i]);
  if (s != r[L - 1]) return Y_BADCK;
  int h = kwp ? ((r[0] & 0x3F) ? 3 : 4) : 2;
  if (r[h] == 0x7F) { yNeg = L - 1 > h + 2 ? r[h + 2] : L - 1 > h + 1 ? r[h + 1] : 0; return Y_NEG; }    // 7F sid code (KWP) / 7F code (Y-DIS)
  if (r[h] != want) return Y_OTHER;
  *d = r + h + 1; *dn = L - 1 - (h + 1); return Y_OK;
}
static int yMake(uint8_t* f, bool kwp, const uint8_t* d, int dn) {   // Y-DIS 12 len data.. sum / KWP2000 (C0 | n) 33 F1 data.. sum
  int n = 0;
  if (kwp) { f[n++] = (uint8_t)(0xC0 | dn); f[n++] = 0x33; f[n++] = 0xF1; } else { f[n++] = 0x12; f[n++] = (uint8_t)(dn + 1); }
  memcpy(f + n, d, dn); n += dn;
  uint8_t s = 0; for (int i = 0; i < n; i++) s = (uint8_t)(s + f[i]);
  f[n++] = s; return n;
}
static void yWait(uint32_t ms) { uint32_t t0 = millis(); while (millis() - t0 < ms && !yAbort()) vTaskDelay(5); }
static void yAttempt() {                                             // one wake + start; when the ECU answers: the live request every ~120 ms until 3 in a row are missing
  uint8_t c = yCombo % 6, v = c % 3; uint32_t baud = c < 3 ? 10400 : 9600; bool kwp = v == 1;
  yCur = c; yAtt = yAtt + 1; yStep = 0; yStage = 1; ySt = Y_WAKE;
  klWake(25, 25, baud, yAbort);                                      // ISO 14230 fast init timing (Y-DIS uses the same)
  if (yAbort()) return;
  uint8_t r[40], f[12]; const uint8_t* d = nullptr; int dn = 0;
  if (v == 2) {                                                      // V3: listen only, 2 s, nothing sent
    yStage = 2; ySt = Y_LISTEN; yTxN = 0;
    uint8_t b[24]; int k = 0; uint32_t t0 = millis();
    while (millis() - t0 < 2000 && !yAbort()) { bool got = false; while (Serial2.available() && k < (int)sizeof b) { b[k++] = (uint8_t)Serial2.read(); got = true; } if (!got) vTaskDelay(1); }
    if (k) { memcpy(yRxP, yRx, sizeof yRx); yRxPN = yRxN; memcpy(yRx, b, k); yRxN = (uint8_t)k; }
    if (!yAbort()) ySt = k ? Y_HEARD : Y_NOANS;
    if (!yPin && !yAbort()) yCombo = (uint8_t)((c + 1) % 6);
    return;
  }
  yStage = 2; ySt = Y_TX;
  static const uint8_t INIT[1] = {0x81};
  int fn = yMake(f, kwp, INIT, 1), n = yXfer(f, fn, 1200, kwp, r, sizeof r);
  if (yAbort()) return;
  uint8_t st = yCheck(r, n, kwp, 0xC1, &d, &dn); ySt = st;
  if (st != Y_OK) { if (!yPin) yCombo = (uint8_t)((c + 1) % 6); return; }
  yOkN = yOkN + 1; yStage = 3;
  if (!kwp) {                                                        // Y-DIS: the stored codes once, raw (13 = read DTC)
    static const uint8_t DTC[1] = {0x13};
    vTaskDelay(30); if (yAbort()) return;
    yStep = 2; fn = yMake(f, false, DTC, 1); n = yXfer(f, fn, 600, false, r, sizeof r);
    if (yAbort()) return;
    int m = n > (int)sizeof yDtc ? (int)sizeof yDtc : n; memcpy(yDtc, r, m); yDtcN = (uint8_t)m; yDtcHad = true;
    ySt = n ? yCheck(r, n, false, 0x53, &d, &dn) : (uint8_t)Y_NOANS;
  }
  static const uint8_t LV1[1] = {0x21}, LV2[2] = {0x21, 0x01};
  int miss = 0; uint16_t rn = 0; uint32_t tR = millis();
  while (!yAbort() && yCombo % 6 == c) {                             // (a tap on the variant chip ends the session)
    uint32_t t0 = millis(); yStep = 1;
    fn = kwp ? yMake(f, true, LV2, 2) : yMake(f, false, LV1, 1); n = yXfer(f, fn, 400, kwp, r, sizeof r);
    if (yAbort()) return;
    st = yCheck(r, n, kwp, 0x61, &d, &dn);
    if (st == Y_OK) {
      miss = 0; yOkN = yOkN + 1; rn++; ySt = Y_OK;
      if (!kwp) { int m = dn > (int)sizeof yLive ? (int)sizeof yLive : dn; memcpy(yLive, d, m); yLiveN = (uint8_t)m; }   // the provisional decode reads these (on the Bus page only)
    } else { ySt = st; if (++miss >= 3) { ySt = Y_LOST; break; } }
    uint32_t now = millis(); if (now - tR >= 1000) { yRate = rn; rn = 0; tR = now; }
    uint32_t el = millis() - t0; if (el < 120) yWait(120 - el);
  }
  yRate = 0;
}
static void yamahaRun() {                                            // obdTask: the whole link while the YAMAHA K-LINE mode is on
  linkDown(); reconnectReq = false; linkState = 1; yStage = 0; ySt = Y_IDLE; bool dm = false;
  while (linkMode == 2 && !reconnectReq) {
    if (req) yNoReq();
    if (listenWant) listenSt = 4;                                    // the CAN listen page has nothing to listen to here
    if (demoMode) { if (!dm) klClose(); dm = true; linkState = 0; ySt = Y_DEMO; yStage = 0; vTaskDelay(5); continue; }     // DEMO: no pulses on the K line (the UART is closed once)
    dm = false; linkState = 1;
    if (yAppWire()) { ySt = Y_APP; yStage = 0; vTaskDelay(5); continue; }   // the app has the wire: hands off (its WAKE / TXRX run in mfbTask; klOpen() puts the UART back to 10400 if this mode left it at 9600)
    yAttempt();
    yStage = 0;
    yWait(1500);                                                     // never hammer the ECU: 1.5 s between attempts
  }
  klClose(); yStage = 0; yRate = 0;
}

// ---------- v1.5.1: YAMAHA CAN: listen only (no ACK, nothing sent), every ID with its latest bytes ----------
struct YCan { uint32_t id, cnt, tChg; uint8_t ext, dlc, chg, d[8]; uint16_t rate, rc; };
static const int YC_MAX = 32;
static YCan yC[YC_MAX]; static volatile uint8_t yCN = 0;            // the IDs in the order they came (the page sorts them)
static volatile uint8_t yCRate = 0, yCPg = 0, yCSt = 0;              // bit rate 0 500k, 1 250k, 2 1M, 3 125k / table page / 0 starting, 1 frames, 2 no frames, 3 driver failed, 4 DEMO
static volatile bool yCClr = false; static volatile uint16_t yCFps = 0; static volatile uint32_t yCDrop = 0, yCLast = 0;
static const char* const YC_RN[4] = {"500k", "250k", "1M", "125k"};
static void yCReset() { yCN = 0; yCPg = 0; yCSt = 0; yCClr = false; yCFps = 0; yCDrop = 0; yCLast = millis(); }
static bool yCanStart(uint8_t rate) {                                // the CAN module's pins (canPinSel as on OBD-II), LISTEN ONLY: the controller never acknowledges and never sends
  canStop();
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)canTxPin(), (gpio_num_t)canRxPin(), TWAI_MODE_LISTEN_ONLY);
  g.tx_queue_len = 0; g.rx_queue_len = 48;
  twai_timing_config_t t500 = TWAI_TIMING_CONFIG_500KBITS(), t250 = TWAI_TIMING_CONFIG_250KBITS(), t1m = TWAI_TIMING_CONFIG_1MBITS(), t125 = TWAI_TIMING_CONFIG_125KBITS();
  const twai_timing_config_t* t = rate == 1 ? &t250 : rate == 2 ? &t1m : rate == 3 ? &t125 : &t500;
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canTxUsed = canTxPin(); canRxUsed = canRxPin();
  if (twai_driver_install(&g, t, &f) != ESP_OK) { canTxUsed = canRxUsed = -1; return false; }
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); canPinsIdle(); return false; }
  canUp = true; canExt = false; return true;
}
static void yCanPut(const twai_message_t& m, uint32_t now) {
  uint8_t ext = m.extd ? 1 : 0, dl = m.data_length_code > 8 ? 8 : m.data_length_code; int i = 0, n = yCN;
  while (i < n && !(yC[i].id == m.identifier && yC[i].ext == ext)) i++;
  if (i == n) {
    if (n >= YC_MAX) { yCDrop = yCDrop + 1; return; }
    YCan& e = yC[i]; memset(&e, 0, sizeof e); e.id = m.identifier; e.ext = ext; e.dlc = dl; if (!m.rtr) memcpy(e.d, m.data, dl); e.cnt = 1; e.rc = 1; e.tChg = now;
    yCN = (uint8_t)(n + 1); return;
  }
  YCan& e = yC[i]; uint8_t c = 0;
  if (!m.rtr) { for (int j = 0; j < 8; j++) { uint8_t v = j < dl ? m.data[j] : 0; if (v != e.d[j]) c |= (uint8_t)(1 << j); e.d[j] = v; } }
  if (c) { e.chg = c; e.tChg = now; }
  e.dlc = dl; e.cnt++; e.rc++;
}
static void yamahaCanRun() {                                         // obdTask: the whole link while the YAMAHA CAN mode is on
  linkDown(); reconnectReq = false; linkState = 1;
  bool on = false; uint8_t rate = 0xFF; uint32_t tW = millis(), tTry = 0; uint16_t fr = 0; uint8_t burst = 0;
  while (linkMode == 3 && !reconnectReq) {
    if (req) yNoReq();
    if (listenWant) listenSt = 4;
    uint32_t now = millis();
    if (demoMode) { if (on) { canStop(); on = false; } rate = 0xFF; linkState = 0; yCSt = 4; vTaskDelay(5); continue; }
    linkState = 1;
    if (yCClr) { yCClr = false; yCN = 0; yCPg = 0; yCDrop = 0; }
    if (!on || rate != yCRate) {
      if (on && rate != yCRate) { yCN = 0; yCPg = 0; yCDrop = 0; }   // another bit rate: the old table means nothing
      if (on) { canStop(); on = false; }
      if (tTry && now - tTry < 500) { vTaskDelay(5); continue; }
      rate = yCRate; tTry = now; yCSt = 0; yCLast = now; tW = now; fr = 0;
      on = yCanStart(rate);
      if (!on) { yCSt = 3; continue; }
      tTry = 0;
    }
    twai_message_t m; esp_err_t e = twai_receive(&m, pdMS_TO_TICKS(5));
    now = millis();
    if (linkMode != 3 || reconnectReq) break;                         // (a frame that came with the stop: the table was reset for the next mode)
    if (e == ESP_OK) { yCanPut(m, now); fr++; yCLast = now; yCSt = 1; if (++burst >= 64) { burst = 0; vTaskDelay(1); } }   // a busy bus: a 1 ms breath every 64 frames (the queue holds 48)
    else if (e != ESP_ERR_TIMEOUT) vTaskDelay(1);
    if (now - tW >= 1000) {
      tW = now; yCFps = fr; fr = 0;
      for (int i = 0; i < yCN; i++) { yC[i].rate = yC[i].rc; yC[i].rc = 0; }
      twai_status_info_t s;
      if (twai_get_status_info(&s) == ESP_OK && s.state != TWAI_STATE_RUNNING) { canStop(); on = false; }    // stopped / bus-off: started again (twai_start of a fresh driver)
    }
    if (now - yCLast >= 3000) yCSt = 2;                               // 3 s without a frame: wiring or bit rate
  }
  canStop(); yCFps = 0;
}

static void detectVehicle() {
  ecuHybrid = psup[0x5B]; ecuDieselKnown = false; ecuDiesel = false;
  int f = 0;
  pollPid(0x01, f);
  if (psup[0x51]) pollPid(0x51, f);
  vinPending = true;                                   // the VIN follows a few rounds later (obdTask), after the first values are on the screen
}

// CRP: rail pressure from the ECU -> sensor volts through a line  V = V0 + (4.50 - V0) x MPa / full scale  (set on the CRP calibration page)
static int crpFs = 180;                               // rail pressure (MPa) at 4.50 V (a 1800 bar sensor)
static int crpV0 = 50;                                // sensor volts x100 at 0 MPa
static const int CRP_VTOP = 450;                      // sensor volts x100 at full scale (5 V sensor: 0.5 - 4.5 V)
static int crpMeter = 125; static uint8_t crpMsg = 0; static uint32_t crpMsgAt = 0;   // calibration page: the volts the owner measured with a meter, and the message after Match
static int crpTrim = 100;                             // % factor on the ECU pressure, to match another tool
static uint8_t crpSrc = 0;                            // 0 = auto (PID 23, else 59), 1 = PID 23 only, 2 = PID 59 only
static uint8_t crpFastPid = 0;                        // the rail PID while it is on screen: asked in every request group instead of once per rotation
static bool crpHave() { return crpSrc == 1 ? psup[0x23] : crpSrc == 2 ? psup[0x59] : (psup[0x23] || psup[0x59]); }
static uint8_t crpPid() { return crpSrc == 1 ? 0x23 : crpSrc == 2 ? 0x59 : psup[0x23] ? 0x23 : psup[0x59] ? 0x59 : 0; }
static uint8_t thrFast = 0;                           // the pedal / throttle PID on screen (CAN groups): asked in every request instead of once per rotation
static volatile bool lamScr = false;                 // v1.5.3: an AFR / lambda figure is on screen
static volatile bool thrScr = false;                 // v1.5.5: the throttle bar (Dash) / the throttle axis of the log is on screen
static uint32_t lamAskAt = 0; static uint8_t lamFast = 0;                           // the lambda PID meanwhile: asked out of turn
static uint16_t pidEvery(uint8_t pid, int tier) {          // shortest time between two requests of one PID (ms): fast movers every round, slow ones on a timer
  uint16_t e;
  switch (pid) {
    case 0x5E: e = 300; break;                                                       // fuel rate
    case 0x78: case 0x79: case 0x7A: case 0x7B: e = 250; break;                      // exhaust gas temperatures
    case 0x06: case 0x07: case 0x08: case 0x09: e = 400; break;                      // fuel trims
    case 0x0F: case 0x42: e = 600; break;                                            // intake air temperature, battery volts
    case 0x05: case 0x5C: case 0x1F: case 0x3C: case 0x3D: case 0x3E: case 0x3F: case 0x5B: e = 1000; break;   // coolant, oil, run time, catalyst, hybrid battery
    case 0x2F: case 0x33: case 0x46: e = 2500; break;                                // fuel level, barometer, ambient (the screen calls a value old after 8 s)
    default: e = 0;                                                                  // load, MAP, MAF, throttle, pedal, lambda, rail pressure, torque, timing: as often as the car answers
  }
  if (tier == 1 && e < 400) e = 400;                                                 // background PIDs (alerts, trip, graphs) never need more
  return e;
}
static bool pidDue(uint8_t pid, int tier) { uint32_t p = page[pid]; if (!p) return true; uint16_t e = pidEvery(pid, tier); return !e || (uint32_t)(millis() - p) >= e; }
static uint32_t liarAt = 0;                                          // round of the last retry of a PID the car lists but never answered: at most one such retry per 12 rounds, so they never come in a burst
static int nextWanted(int& rr, int tier) {
  for (int i = 0; i < 255; i++) {
    rr = (rr % 255) + 1;
    if (psup[rr] && want[rr] == tier && rr != 0x0C && rr != 0x0D && rr != 0x01 && rr != crpFastPid && rr != thrFast && rr != lamFast && (int32_t)(iterNow - pskip[rr]) >= 0 && pidDue((uint8_t)rr, tier)) {
      if (pback[rr] && !page[rr]) { if ((int32_t)(iterNow - liarAt) < 12) continue; liarAt = iterNow; }
      return rr;
    }
  }
  return -1;
}

static void pollOther(int& rrFg, int& rrBg, bool bg, int& fails) {   // one PID that is not RPM/speed: the ones on screen first, background ones (alerts, trip, graphs) in between
  int p = nextWanted(bg ? rrBg : rrFg, bg ? 1 : 2);
  if (p < 0) p = nextWanted(bg ? rrFg : rrBg, bg ? 2 : 1);
  if (p >= 0) pollPid((uint8_t)p, fails);
}
void obdTask(void*) {
  int rrFg = 0, rrBg = 0, fails = 0, iter = 0; uint32_t lastMil = 0;
  for (;;) {
    if (linkMode == 1) { klRun(); continue; }                       // Honda K-line board: the table protocol
    if (linkMode == 2) { yamahaRun(); continue; }                   // v1.5.1: YAMAHA K-LINE (experimental, raw bytes on the Bus page only)
    if (linkMode == 3) { yamahaCanRun(); continue; }                // v1.5.1: YAMAHA CAN (listen only)
    if (demoMode) { linkDown(); linkState = 0; vTaskDelay(200); continue; }
    if (reconnectReq) { reconnectReq = false; linkDown(); }
    if (!linkIsUp()) {
      linkState = 1;
      if (!elmInit()) { linkDown(); if (!reconnectReq && !demoMode) vTaskDelay(300); continue; }            // nothing found yet: the sweep is repeated (ignition off, bus asleep)
      discoverPids(); learnLinkUp(); detectVehicle(); probeHidden(); fails = 0; iter = 0; linkState = 2; lastMil = millis(); wantsDirty = true;
    }
    while (!demoMode && linkIsUp() && fails < 8 && !reconnectReq && linkMode == 0) {
      if (req == 1) { req = 0; doReadCodes(); }
      else if (req == 2) { req = 0; doClearCodes(); }
      else if (req == 3) { req = 0; doFreeze(); }
      else if (req == 4) { req = 0; doEcuInfo(); }
      if (listenWant && !demoMode) {
        if (protoNum == 6 || protoNum == 8) { doListen(); fails = 0; lastMil = millis(); continue; }      // 11-bit CAN: the polling waits while the page listens (every frame of the bus is counted)
        listenSt = 4;                                                                                    // anything else: nothing to listen to, the polling goes on
      }
      iter++; iterNow = (uint32_t)iter;
      { uint8_t cp = crpPid(); crpFastPid = (cp && psup[cp] && want[cp] == 2 && (int32_t)(iterNow - pskip[cp]) >= 0) ? cp : 0; }
      thrFast = 0;
      if (multiOk && protoNum >= 6) {                                                       // CAN: the pedal (else the throttle) on screen travels with RPM in every request; K-line has no room for it
        static const uint8_t TP[2] = {0x49, 0x11};                                          // accelerator pedal D first, then throttle position (they follow each other)
        for (int i = 0; i < 2 && !thrFast; i++) if (psup[TP[i]] && want[TP[i]] == 2 && (int32_t)(iterNow - pskip[TP[i]]) >= 0) thrFast = TP[i];
      } else if (thrScr && psup[0x11] && (int32_t)(iterNow - pskip[0x11]) >= 0) thrFast = 0x11;     // v1.5.5: one PID per request: the throttle bar gets its own place (see "extra" below)
      lamFast = 0;
      if (lamScr) { uint8_t lp = lamPid(); if (lp && (int32_t)(iterNow - pskip[lp]) >= 0) lamFast = lp; }
      // v1.5.5: one PID per request: an extra request per round for what moves with the pedal: throttle and lambda in turn (one of them alone: every 2nd round). On top of the usual round, so the other values keep their places
      const bool lamX = lamFast && protoNum < 6; const uint8_t extra = thrFast && lamX ? (iter & 1 ? thrFast : lamFast) : iter & 1 ? 0 : thrFast ? thrFast : lamX ? lamFast : 0;
      if (vinPending && iter >= 6) { vinPending = false; readVin(); learnVin(); }
      if (multiOk && protoNum >= 6) {
        // CAN: RPM, speed and up to 4 more PIDs travel in ONE request (the last place rotates the background PIDs: alerts, trip, graphs)
        uint8_t ids[6]; int cnt = 0, single = -1;
        ids[cnt++] = 0x0C; if (spdAsk()) ids[cnt++] = 0x0D;
        if (crpFastPid && pidLen(crpFastPid)) ids[cnt++] = crpFastPid;                      // the rail pressure on screen: in every request
        if (thrFast) ids[cnt++] = thrFast;                                                  // so is the pedal / throttle (at most 2 pinned in all: 2 places stay for the rotation)
        bool lamAlone = false;                                                              // lambda on screen: every 45 ms at most (about 20 readings a second), in a request that keeps 2 places for the rotation, else in every 2nd one
        if (lamFast && (uint32_t)(millis() - lamAskAt) >= 45 && (cnt + 3 <= multiMax || (iter & 1))) { lamAskAt = millis(); if (cnt < multiMax) ids[cnt++] = lamFast; else lamAlone = true; }
        int nOther = (int)multiMax - cnt; if (nOther < 0) nOther = 0;
        for (int k = 0; k < nOther; k++) {
          bool bg = (k == nOther - 1);
          int p = nextWanted(bg ? rrBg : rrFg, bg ? 1 : 2);
          if (p < 0) p = nextWanted(bg ? rrFg : rrBg, bg ? 2 : 1);
          if (p < 0) continue;
          bool dup = false; for (int q = 0; q < cnt; q++) if (ids[q] == p) dup = true;
          if (dup) continue;
          if (pidLen((uint8_t)p)) ids[cnt++] = (uint8_t)p; else if (single < 0) single = p;
        }
        if (lamAlone) single = lamFast;
        else if (nOther == 0 && single < 0) { int p = nextWanted(rrFg, 2); if (p < 0) p = nextWanted(rrBg, 1); if (p >= 0) single = p; }       // the car takes so few PIDs per request that nothing is left for the rotation: one more request, so no PID starves
        pollGroup(ids, cnt, fails);
        if (single >= 0 && multiOk) pollPid((uint8_t)single, fails);
      } else if (kMulti && protoNum >= 3 && protoNum <= 5) {
        // K-line, pair mode: RPM + speed in ONE request, then one ordinary PID, twice per round -> RPM every 2nd request
        static const uint8_t RS[2] = {0x0C, 0x0D};
        for (int h = 0; h < 2 && kMulti && fails < 8 && !abortWait(); h++) {
          if (!spdAsk()) pollPid(0x0C, fails);                                           // no speed on this car: RPM alone
          else if (pollGroup(RS, 2, fails) < 2 && !abortWait()) pollPid(0x0D, fails);   // the car gave only one of them: speed is asked alone
          if (crpFastPid && h == 0) pollPid(crpFastPid, fails);                         // rail pressure on screen: once per round
          else pollOther(rrFg, rrBg, iter % 4 == 3 && h == (crpFastPid ? 1 : 0), fails);
          if (h == 0 && extra && fails < 8 && !abortWait()) pollPid(extra, fails);
        }
      } else {
        // one PID per request: RPM twice per round (the gauge people watch), speed once, then the others (K-line: 1, CAN fallback: 2)
        bool sa = spdAsk();
        auto ask = [&](uint8_t p) { if (!abortWait()) pollPid(p, fails); };          // (another connection was picked: not one request more)
        ask(0x0C); if (sa) { ask(0x0D); if (extra) ask(extra); ask(0x0C); }          // the extra one between speed and the 2nd RPM: the RPM readings stay evenly spaced
        int others = (protoNum >= 6 || protoNum == 0 || !sa) ? 2 : 1;                  // no speed to ask: its place goes to the other PIDs
        int bgk = (crpFastPid && others > 1) ? 1 : 0;
        for (int k = 0; k < others; k++) {
          if (!sa && k == 1) ask(0x0C);                                     // RPM twice per round, as with speed
          if (lamFast && protoNum >= 6 && k == 1 && (crpFastPid ? iter % 3 == 1 : iter % 3 != 0)) ask(lamFast);     // lambda on screen: 2 rounds of 3
          else if (crpFastPid && ((others > 1 && k == 0) || (others == 1 && (iter & 1) == 0))) ask(crpFastPid);   // rail pressure on screen: every round (CAN fallback) / every 2nd round (K-line)
          else if (!abortWait()) pollOther(rrFg, rrBg, iter % 4 == 3 && k == bgk, fails);                // on-screen PIDs 3 rounds out of 4, background ones in between
        }
        if (!sa && extra) ask(extra);
      }
      if (fails < 8) learnTick();                                     // v1.4.6: one PID the car did not list, now and then
      if (millis() - lastMil > (protoNum >= 6 ? 2000u : 4000u) && !abortWait()) { pollPid(0x01, fails); lastMil = millis(); }   // warning lamp / readiness bits (K-line: every request counts, so less often)
      if ((iter & 7) == 0) vTaskDelay(1); else taskYIELD();           // the bus calls wait for the car themselves; a breath for the idle task now and then
    }
    linkDown();
    linkState = 1; if (!reconnectReq) vTaskDelay(300);
  }
}

// ---------- DEMO: a simulated car (a petrol hatchback; pick a diesel model on the vehicle page for the rail pressure log) ----------
static float simT = 0;
static void simStep(float dt) {
  simT += dt;
  float ph = sinf(simT / 4) * .5f + .5f, spd = roundf(ph * 110);
  int g = spd < 15 ? 1 : spd < 35 ? 2 : spd < 55 ? 3 : spd < 80 ? 4 : 5;
  static const float K[6] = {0, 90, 55, 40, 32, 27};
  float rpm = fmaxf(850, spd * K[g]) + 700 * fabsf(sinf(simT * 1.3f)), q = spd / 110, w = fminf(1, simT / 60);
  float cyc = fmodf(simT, 40.0f);                                                  // every 40 s a 4 s pull to the shift point: the shift strip and the alert can be tested
  if (cyc >= 34 && cyc < 38) rpm += sinf((cyc - 34) * 0.785398f) * (fmaxf((float)shiftRpm + 300.0f, 4000.0f) - rpm);
  uint32_t t = millis();
  for (int i = 0; i < NPID; i++) {
    const Pid& p = PIDS[i]; float f;
    switch (p.drv) {
      case 'l': f = q * .8f + .1f * fabsf(sinf(simT)); break;
      case 's': f = q; break;
      case 'r': f = fminf(rpm / 7000, 1); break;
      case 't': f = w; break;
      case 'o': f = .5f + .5f * sinf(simT * 3 + p.id); break;
      case 'k': f = simT / 3600; break;
      default: f = .5f;
    }
    pv[p.id] = p.mn + (p.mx - p.mn) * f; page[p.id] = t; psup[p.id] = true;
  }
  pv[0x0C] = rpm; pv[0x0D] = spd; pv[0x44] = 1.0f + 0.03f * sinf(simT * 3); pv[0x24] = pv[0x44]; pv[V_LAM] = pv[0x24]; page[V_LAM] = t; pv[V_SPD0] = spd; pv[0x5C] = 35 + 57 * w;
  pv[0x51] = 1; psup[0x5B] = false; psup[0x78] = false; psup[0x59] = false;
  pv[0x42] = 13.9f + 0.4f * sinf(simT * 0.7f);
  pv[0x23] = (32.0f + 88.0f * fminf(rpm / 4500.0f, 1.0f) * (.45f + .55f * fminf(1.0f, q + .25f)) + 6.0f * sinf(simT * 5)) * 1000.0f;       // rail pressure (kPa): ~35 MPa idle, up to ~125 MPa
  pv[0xF1] = 1.6f + 5.4f * q + 0.3f * sinf(simT * 4); page[0xF1] = t; psup[0xF1] = true;                                                   // injector pulse (the K-line tile)
}
static float crpMn = 1e9f, crpMx = -1e9f;             // lowest / highest rail pressure (MPa) seen since the CRP page was opened or reset

// =====================================================================================
//  Graphics core (V4).  The screen is composed in horizontal bands of BAND_H rows inside tPix and pushed band by band, so every
//  pixel is written exactly once per frame (no flicker, no stale pixels) and shapes can be anti-aliased and blended freely.
//  Every drawing call below clips itself to the band that is being composed.
// =====================================================================================
enum FontId : uint8_t { F_NXL, F_NHL, F_NL, F_NM, F_NS, F_UL, F_UM, F_US, F_LS, F_LM, F_NXM, F_NFONT };
static const FontRec* const FNT[F_NFONT] = {&FONT_NXL, &FONT_NHL, &FONT_NL, &FONT_NM, &FONT_NS, &FONT_UL, &FONT_UM, &FONT_US, &FONT_LS, &FONT_LM, &FONT_NXM};
enum { AL_L = 0, AL_C = 1, AL_R = 2 };
#define DEGC "\x7F" "C"
#define DEG "\x7F"

static const int SCR_W = 320, SCR_H = 240, BAND_H = 20, NBAND = SCR_H / BAND_H;
alignas(4) static uint16_t tPix[SCR_W * BAND_H];            // the band being composed (12.8 KB)
static int bandY0 = 0, bandY1 = BAND_H;
static uint32_t uiNow = 0;                                    // time of the frame being drawn
static float rpmUi = 0;                                       // the RPM the dash shows this frame (rpmFollow)

static inline uint16_t* rowPtr(int y) { return tPix + (y - bandY0) * SCR_W; }
static inline bool offBand(int y0, int y1) { return y1 <= bandY0 || y0 >= bandY1; }      // rows y0 .. y1-1 are not in the band being composed: nothing to prepare
static inline int clampi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }

// ---------- colours ----------
struct Rgb { uint8_t r, g, b; };
static inline uint16_t c565(Rgb c) { return (uint16_t)(((c.r & 0xF8) << 8) | ((c.g & 0xFC) << 3) | (c.b >> 3)); }
constexpr uint16_t C(uint8_t r, uint8_t g, uint8_t b) { return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)); }
struct Theme { Rgb bg, panel, panel2, line, dark, acc, accL, acc2, accD, dim, text, hot, good, warn, track, disc, discLine, tabbg, tabline, sep, chartbg, grid, onacc; };
struct Pal { uint16_t bg, panel, panel2, line, dark, acc, accL, acc2, accD, dim, text, hot, good, warn, track, disc, discLine, tabbg, tabline, sep, chartbg, grid, onacc; };
static const int NTHEME = 1;                  // v1.5.0: black-blue only (the black-red theme is gone)
static const Theme THEMES[NTHEME] = {
  // 0 = black-blue
  {{6, 13, 27}, {10, 20, 38}, {14, 28, 53}, {23, 49, 92}, {18, 36, 74}, {47, 140, 255}, {155, 216, 255}, {74, 163, 255}, {27, 95, 216}, {111, 136, 179}, {232, 241, 255},
   {255, 77, 94}, {53, 224, 176}, {255, 176, 32}, {16, 33, 63}, {6, 15, 32}, {20, 41, 79}, {5, 13, 28}, {15, 33, 64}, {17, 36, 68}, {6, 16, 31}, {18, 38, 74}, {2, 16, 36}},
};
static const Theme& TA = THEMES[0];                 // current theme as RGB888 ...
static Pal T;                                 // ... and as RGB565
static int theme = 0;                         // always 0 since v1.5.0 (one theme; the INFO frame sends 0 in byte 13)
static void applyTheme(int t) {
  static_assert(sizeof(Theme) == 23 * 3 && sizeof(Pal) == 23 * 2, "theme layout");
  if (t < 0 || t >= NTHEME) t = 0;
  theme = t;
  const Rgb* s = &TA.bg; uint16_t* d = &T.bg;
  for (int i = 0; i < 23; i++) d[i] = c565(s[i]);
}
static const uint16_t RED_AL = C(255, 77, 94), ALBG = C(16, 5, 10), ALTXT = C(255, 179, 187), WHITE = C(255, 255, 255), VIOLET = C(168, 130, 255), ALCARD = C(26, 8, 16);

// blend src over dst with alpha a (0..255)
static inline uint16_t blendA(uint16_t d, uint16_t s, uint32_t a) {
  if (a == 0) return d;
  if (a >= 255) return s;
  a += a >> 7; uint32_t ia = 256 - a;
  uint32_t r = (((d >> 11) & 31) * ia + ((s >> 11) & 31) * a + 128) >> 8;
  uint32_t g = (((d >> 5) & 63) * ia + ((s >> 5) & 63) * a + 128) >> 8;
  uint32_t b = ((d & 31) * ia + (s & 31) * a + 128) >> 8;
  return (uint16_t)((r << 11) | (g << 5) | b);
}
static uint16_t mixRgb(Rgb a, Rgb b, int t256) {          // t = 0..256 : a -> b, as RGB565
  return C((uint8_t)(a.r + ((b.r - a.r) * t256 + 128) / 256), (uint8_t)(a.g + ((b.g - a.g) * t256 + 128) / 256), (uint8_t)(a.b + ((b.b - a.b) * t256 + 128) / 256));
}

// ---------- plain fills ----------
static inline void fill16(uint16_t* p, int n, uint16_t c) {      // v1.5.5: n pixels of one colour, two at a time
  if (n <= 0) return;
  if ((uintptr_t)p & 2) { *p++ = c; n--; }
  uint32_t cc = (uint32_t)c | ((uint32_t)c << 16); uint32_t* q = (uint32_t*)p; int k = n >> 1;
  for (; k >= 8; k -= 8, q += 8) { q[0] = cc; q[1] = cc; q[2] = cc; q[3] = cc; q[4] = cc; q[5] = cc; q[6] = cc; q[7] = cc; }
  while (k-- > 0) *q++ = cc;
  if (n & 1) *(uint16_t*)q = c;
}
static void fillBand(uint16_t c) { fill16(tPix, SCR_W * BAND_H, c); }
static void fr(int x, int y, int w, int h, uint16_t c) {
  int x0 = max(x, 0), x1 = min(x + w, SCR_W), y0 = max(y, bandY0), y1 = min(y + h, bandY1);
  if (x1 <= x0 || y1 <= y0) return;
  for (int yy = y0; yy < y1; yy++) fill16(rowPtr(yy) + x0, x1 - x0, c);
}
static void frA(int x, int y, int w, int h, uint16_t c, uint32_t a) {
  int x0 = max(x, 0), x1 = min(x + w, SCR_W), y0 = max(y, bandY0), y1 = min(y + h, bandY1);
  if (x1 <= x0 || y1 <= y0) return;
  for (int yy = y0; yy < y1; yy++) { uint16_t* p = rowPtr(yy); for (int i = x0; i < x1; i++) p[i] = blendA(p[i], c, a); }
}
static inline void hl(int x, int y, int w, uint16_t c) { fr(x, y, w, 1, c); }
static inline void plotA(int x, int y, uint16_t c, uint32_t a) {
  if (x < 0 || x >= SCR_W || y < bandY0 || y >= bandY1 || a == 0) return;
  uint16_t* p = rowPtr(y) + x; *p = blendA(*p, c, a);
}

// ---------- rounded rectangles ----------
static uint8_t cvTab[1015]; static bool cvInit[15];          // coverage of the corner pixels of a circle of radius r (index = pixel counted from the outermost one)
static const uint16_t CV_AT[15] = {0, 0, 1, 5, 14, 30, 55, 91, 140, 204, 285, 385, 506, 650, 819};      // the r x r tables of r = 1 .. 14 stand one after the other (sum of r^2 = 1015)
static inline uint8_t* cvRow(int r, int k) { return cvTab + CV_AT[r] + k * r; }
static void cvBuild(int r) {
  for (int k = 0; k < r; k++) for (int j = 0; j < r; j++) {
    float dx = j + 0.5f - r, dy = k + 0.5f - r, d = sqrtf(dx * dx + dy * dy);
    cvRow(r, k)[j] = (uint8_t)(clampf(r - d + 0.5f, 0, 1) * 255 + 0.5f);
  }
  cvInit[r] = true;
}
// Rounded rectangle.  Fill: solid (top == nullptr) or a vertical gradient top -> bot.  bc: 1 px border colour inside the box, or -1.
static void rrImpl(int x, int y, int w, int h, int r, const Rgb* top, const Rgb* bot, uint16_t solid, int bc) {
  if (w <= 0 || h <= 0) return;
  int y0 = max(y, bandY0), y1 = min(y + h, bandY1);
  if (y1 <= y0 || x >= SCR_W || x + w <= 0) return;
  r = min(r, min(w / 2, h / 2)); if (r > 14) r = 14; if (r < 0) r = 0;
  if (r > 0 && !cvInit[r]) cvBuild(r);
  if (r > 1 && bc >= 0 && !cvInit[r - 1]) cvBuild(r - 1);
  for (int yy = y0; yy < y1; yy++) {
    int kt = yy - y, kb = y + h - 1 - yy, k = min(kt, kb);
    uint16_t fc = top ? mixRgb(*top, *bot, ((2 * kt + 1) * 256) / (2 * h)) : solid;
    uint16_t* p = rowPtr(yy);
    if (k >= r && k >= 1) {                                   // straight rows
      int xa = max(x, 0), xb = min(x + w, SCR_W);
      if (bc < 0) fill16(p + xa, xb - xa, fc);
      else {
        { int a = max(x + 1, 0); fill16(p + a, min(x + w - 1, SCR_W) - a, fc); }
        if (x >= 0 && x < SCR_W) p[x] = (uint16_t)bc;
        if (x + w - 1 >= 0 && x + w - 1 < SCR_W) p[x + w - 1] = (uint16_t)bc;
      }
      continue;
    }
    // rows in the rounded zone, or the first / last row (border line)
    const uint8_t* ro = r > 0 ? cvRow(r, k) : nullptr, *ri = k > 0 && bc >= 0 ? cvRow(r - 1, k - 1) : nullptr;     // coverage of this row of the corner (k < r here), and of the shape inset by 1 px (radius r - 1)
    for (int zone = 0; zone < 2; zone++) {                     // 0 = left corner, 1 = right corner
      for (int j = 0; j < r; j++) {
        int px = zone == 0 ? x + j : x + w - 1 - j;
        if (px < 0 || px >= SCR_W) continue;
        uint32_t o = ro[j], in = ri && j ? ri[j - 1] : 0;
        if (o == 0) continue;
        if (in == 255) { p[px] = fc; continue; }               // well inside (o is 255 there too)
        uint16_t d = p[px];
        d = blendA(d, fc, o);
        if (bc >= 0 && o > in) d = blendA(d, (uint16_t)bc, o - in);
        p[px] = d;
      }
    }
    int sa = max(x + r, 0), sb = min(x + w - r, SCR_W);        // straight part of this row
    uint16_t sc = fc;
    if (bc >= 0 && k < 1) sc = (uint16_t)bc;
    fill16(p + sa, sb - sa, sc);
  }
}
static void rr(int x, int y, int w, int h, int r, uint16_t fill, int bc = -1) { rrImpl(x, y, w, h, r, nullptr, nullptr, fill, bc); }
static void rrG(int x, int y, int w, int h, int r, const Rgb& top, const Rgb& bot, int bc = -1) { rrImpl(x, y, w, h, r, &top, &bot, 0, bc); }
static void tile(int x, int y, int w, int h, int r = 9) { rrG(x, y, w, h, r, TA.panel2, TA.panel, T.line); }

// signed distance (px) of a pixel centre to a rounded rectangle; negative inside
static inline float sdfRR(float px, float py, float x, float y, float w, float h, float r) {
  float qx = fabsf(px - (x + w * 0.5f)) - (w * 0.5f - r), qy = fabsf(py - (y + h * 0.5f)) - (h * 0.5f - r);
  float mx = qx > 0 ? qx : 0, my = qy > 0 ? qy : 0;
  return sqrtf(mx * mx + my * my) + fminf(fmaxf(qx, qy), 0.0f) - r;
}
static inline float covD(float d) { float c = 0.5f - d; return c < 0 ? 0 : c > 1 ? 1 : c; }
static const uint8_t HALO_A[4] = {87, 51, 26, 12};          // alpha of the 1 px rings around a shape: .34 .20 .10 .045
// soft glow: n one-pixel rings around a rounded rectangle
static void halo(int x, int y, int w, int h, int r, uint16_t col, int n) {
  r = min(r, min(w / 2, h / 2));
  int ya = max(y - n, bandY0), yb = min(y + h + n, bandY1);
  for (int yy = ya; yy < yb; yy++) {
    uint16_t* p = rowPtr(yy);
    bool mid = yy >= y + r && yy < y + h - r;
    for (int i = 1; i <= n && mid; i++) {                      // straight sides: ring i is exactly the i-th pixel
      int xl = x - i, xr = x + w - 1 + i;
      if (xl >= 0 && xl < SCR_W) p[xl] = blendA(p[xl], col, HALO_A[i - 1]);
      if (xr >= 0 && xr < SCR_W) p[xr] = blendA(p[xr], col, HALO_A[i - 1]);
    }
    if (mid) continue;
    int irow = yy < y ? y - yy : yy >= y + h ? yy - (y + h) + 1 : 0;
    for (int px = x - n; px < x + w + n; px++) {
      if (px < 0 || px >= SCR_W) continue;
      bool straight = px >= x + r && px < x + w - r;
      if (straight) { if (irow > 0) p[px] = blendA(p[px], col, HALO_A[irow - 1]); continue; }
      float d0 = sdfRR(px + 0.5f, yy + 0.5f, (float)x, (float)y, (float)w, (float)h, (float)r);
      if (d0 < -0.5f || d0 > n + 0.5f) continue;
      for (int i = 1; i <= n; i++) {
        float cv = covD(d0 - i) - covD(d0 - i + 1);
        if (cv > 0.004f) p[px] = blendA(p[px], col, (uint32_t)(HALO_A[i - 1] * cv + 0.5f));
      }
    }
  }
}
// border of a rounded rectangle with a stroke thickness t (px) drawn inside the box
static void rrBorder(int x, int y, int w, int h, int r, float t, uint16_t col) {
  int ti = (int)ceilf(t), ya = max(y, bandY0), yb = min(y + h, bandY1);
  for (int yy = ya; yy < yb; yy++) {
    uint16_t* p = rowPtr(yy);
    int kd = min(yy - y, y + h - 1 - yy);                       // rows from the nearest horizontal edge
    if (kd >= r + ti) {                                         // straight sides
      for (int i = 0; i < ti; i++) {
        uint32_t a = (uint32_t)(clampf(t - i, 0, 1) * 255 + 0.5f);
        int xl = x + i, xr = x + w - 1 - i;
        if (xl >= 0 && xl < SCR_W) p[xl] = blendA(p[xl], col, a);
        if (xr >= 0 && xr < SCR_W) p[xr] = blendA(p[xr], col, a);
      }
      continue;
    }
    float din = kd + 0.5f; uint32_t as = kd < ti ? (uint32_t)((covD(-din) - covD(-din + t)) * 255 + 0.5f) : 0;
    for (int px = max(x, 0); px < min(x + w, SCR_W); px++) {
      bool corner = px < x + r + ti || px >= x + w - r - ti;
      if (!corner) { if (as) p[px] = blendA(p[px], col, as); continue; }
      float d0 = sdfRR(px + 0.5f, yy + 0.5f, (float)x, (float)y, (float)w, (float)h, (float)r);
      float cv = covD(d0) - covD(d0 + t);
      if (cv > 0.004f) p[px] = blendA(p[px], col, (uint32_t)(cv * 255 + 0.5f));
    }
  }
}

// ---------- discs and strokes ----------
static void discA(float cx, float cy, float r, uint16_t col, uint32_t a) {
  int x0 = (int)floorf(cx - r - 1), x1 = (int)ceilf(cx + r + 1), y0 = max((int)floorf(cy - r - 1), bandY0), y1 = min((int)ceilf(cy + r + 1), bandY1 - 1);
  for (int py = y0; py <= y1; py++) for (int px = x0; px <= x1; px++) {
    if (px < 0 || px >= SCR_W) continue;
    float dx = px - cx, dy = py - cy, cv = clampf(r - sqrtf(dx * dx + dy * dy) + 0.5f, 0, 1);
    if (cv > 0.004f) { uint16_t* p = rowPtr(py) + px; *p = blendA(*p, col, (uint32_t)(cv * a + 0.5f)); }
  }
}
static inline void disc(float cx, float cy, float r, uint16_t col) { discA(cx, cy, r, col, 255); }
static inline float segDist(float px, float py, float x0, float y0, float x1, float y1, float* tt = nullptr) {
  float vx = x1 - x0, vy = y1 - y0, wx = px - x0, wy = py - y0, L = vx * vx + vy * vy, t = L > 0 ? (wx * vx + wy * vy) / L : 0;
  if (tt) *tt = t;
  t = clampf(t, 0, 1);
  float dx = wx - vx * t, dy = wy - vy * t;
  return sqrtf(dx * dx + dy * dy);
}
// straight line of width wd between pixel centres (x0,y0) and (x1,y1); butt ends unless round
static void strokeSeg(float x0, float y0, float x1, float y1, float wd, uint16_t col, bool round) {
  float hw = wd * 0.5f;
  int ax = (int)floorf(fminf(x0, x1) - hw - 1), bx = (int)ceilf(fmaxf(x0, x1) + hw + 1), ay = max((int)floorf(fminf(y0, y1) - hw - 1), bandY0), by = min((int)ceilf(fmaxf(y0, y1) + hw + 1), bandY1 - 1);
  for (int py = ay; py <= by; py++) for (int px = ax; px <= bx; px++) {
    if (px < 0 || px >= SCR_W) continue;
    float t, d = segDist((float)px, (float)py, x0, y0, x1, y1, &t);
    if (!round && (t < 0 || t > 1)) { float e = t < 0 ? -t : t - 1; float L = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)); if (e * L > 0.5f) continue; }
    float cv = clampf(hw - d + 0.5f, 0, 1);
    if (cv > 0.004f) { uint16_t* p = rowPtr(py) + px; *p = blendA(*p, col, (uint32_t)(cv * 255 + 0.5f)); }
  }
}
static inline void ln(int x0, int y0, int x1, int y1, uint16_t col) { strokeSeg((float)x0, (float)y0, (float)x1, (float)y1, 1.0f, col, false); }
// two circular arrows (the sync icon): rotated by ph (radians), radius 5.2, with an arrow head at the end of each half
static void syncIcon(float cx, float cy, uint16_t col, float ph) {
  const float R = 5.2f, SW = 2.35f;
  for (int k = 0; k < 2; k++) {
    float a0 = ph + k * 3.14159265f;
    for (int i = 0; i < 6; i++) {
      float s0 = a0 + SW * i / 6, s1 = a0 + SW * (i + 1) / 6;
      strokeSeg(cx + R * cosf(s0), cy + R * sinf(s0), cx + R * cosf(s1), cy + R * sinf(s1), 1.7f, col, true);
    }
    float e = a0 + SW, ex = cx + R * cosf(e), ey = cy + R * sinf(e), tx = -sinf(e), ty = cosf(e), nx = cosf(e), ny = sinf(e);
    strokeSeg(ex, ey, ex - tx * 3.4f + nx * 2.5f, ey - ty * 3.4f + ny * 2.5f, 1.7f, col, true);
    strokeSeg(ex, ey, ex - tx * 3.4f - nx * 2.5f, ey - ty * 3.4f - ny * 2.5f, 1.7f, col, true);
  }
}
// the app link mark: turns (bright) while the app is asking, still (dim) while it is only linked
static void appSyncMark(float cx, float cy) {
  bool busy = mfbBusy();
  syncIcon(cx, cy, busy ? T.accL : T.dim, busy ? (float)(uiNow % 1200) * (6.2831853f / 1200.0f) : 0.6f);
}
// "<" or ">" arrow head used on the pager chips (two round-capped strokes, width 1.6)
static void chevron(int cx, int cy, int dir, uint16_t col) {
  float x0 = (float)(cx - dir * 2), y0 = (float)(cy - 4), x1 = (float)(cx + dir * 2), y1 = (float)cy, x2 = x0, y2 = (float)(cy + 4);
  int ay = max(cy - 6, bandY0), by = min(cy + 6, bandY1 - 1);
  for (int py = ay; py <= by; py++) for (int px = cx - 6; px <= cx + 6; px++) {
    if (px < 0 || px >= SCR_W) continue;
    float d = fminf(segDist((float)px, (float)py, x0, y0, x1, y1), segDist((float)px, (float)py, x1, y1, x2, y2));
    float cv = clampf(0.8f - d + 0.5f, 0, 1);
    if (cv > 0.004f) { uint16_t* p = rowPtr(py) + px; *p = blendA(*p, col, (uint32_t)(cv * 255 + 0.5f)); }
  }
}
static void tri(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t col) {      // small filled triangle, 4x4 supersampled
  int ax = min(x0, min(x1, x2)) - 1, bx = max(x0, max(x1, x2)) + 1, ay = max(min(y0, min(y1, y2)) - 1, bandY0), by = min(max(y0, max(y1, y2)) + 1, bandY1 - 1);
  float den = (float)((y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2));
  if (den == 0) return;
  for (int py = ay; py <= by; py++) for (int px = ax; px <= bx; px++) {
    if (px < 0 || px >= SCR_W) continue;
    int hits = 0;
    for (int sy = 0; sy < 4; sy++) for (int sx = 0; sx < 4; sx++) {
      float fx = px + (sx + 0.5f) / 4 - 0.5f, fy = py + (sy + 0.5f) / 4 - 0.5f;
      float a = ((y1 - y2) * (fx - x2) + (x2 - x1) * (fy - y2)) / den, b = ((y2 - y0) * (fx - x2) + (x0 - x2) * (fy - y2)) / den, c = 1 - a - b;
      if (a >= 0 && b >= 0 && c >= 0) hits++;
    }
    if (hits) plotA(px, py, col, (uint32_t)(hits * 255 / 16));
  }
}

// ---------- text: Poppins bitmaps with 1/8 px advances; the small text fonts have four sub-pixel phases ----------
static inline const GlyphRec* glyphAt(const FontRec* f, unsigned char ch, int phase) {
  if (ch < 32 || ch > 127) return nullptr;
  uint8_t gi = pgm_read_byte(&f->map[ch - 32]);
  if (gi == 255) return nullptr;
  return &f->g[((int)gi << f->ph) + phase];
}
static int textW(FontId fid, const char* s) {
  const FontRec* f = FNT[fid]; int w8 = 0;
  for (const char* p = s; *p; p++) { const GlyphRec* g = glyphAt(f, (unsigned char)*p, 0); w8 += g ? g->adv : 32; }
  return (w8 + 4) >> 3;
}
static void blit4(const uint8_t* bm, int w, int h, int px, int py, uint16_t fg) {
  int r0 = max(0, bandY0 - py), r1 = min(h, bandY1 - py), c0 = max(0, -px), c1 = min(w, SCR_W - px);
  for (int r = r0; r < r1; r++) {
    uint16_t* d = rowPtr(py + r) + px;
    for (int c = c0, idx = r * w + c0; c < c1; c++, idx++) {
      uint8_t v = pgm_read_byte(&bm[idx >> 1]);
      if (!(idx & 1)) { if (!v) { c++; idx++; continue; } v >>= 4; } else v &= 15;       // (an empty byte: two empty pixels)
      if (v) d[c] = v == 15 ? fg : blendA(d[c], fg, (uint32_t)v * 17);
    }
  }
}
static inline bool offText(FontId fid, int by) { const FontRec* f = FNT[fid]; return offBand(by - (int)f->asc, by + ((int)f->line - (int)f->asc)); }
static void drawStr(FontId fid, const char* s, int x, int by, uint16_t fg) {
  const FontRec* f = FNT[fid];
  if (offText(fid, by)) return;
  int pen = 0;
  for (const char* p = s; *p; p++) {
    unsigned char ch = (unsigned char)*p;
    const GlyphRec* g0 = glyphAt(f, ch, 0);
    if (!g0) { pen += 32; continue; }
    if (ch != ' ') {
      int q = pen & 7, gx, ph;
      if (f->ph) { ph = q >> 1; gx = x + (pen >> 3); } else { ph = 0; gx = x + ((pen + 4) >> 3); }
      const GlyphRec* g = glyphAt(f, ch, ph);
      if (g->w) blit4(&f->bm[g->off], g->w, g->h, gx + g->dx, by + g->dy, fg);
    }
    pen += g0->adv;
  }
}
static inline int anchorX(int x, int w, int al) { return al == AL_C ? x - w / 2 : al == AL_R ? x - w : x; }
static void txt(FontId f, const char* s, int x, int by, uint16_t fg, int al = AL_L) { if (offText(f, by)) return; drawStr(f, s, anchorX(x, textW(f, s), al), by, fg); }
static void txtVU(FontId f, const char* v, FontId uf, const char* u, int x, int by, uint16_t fg, uint16_t ufg, int al) {      // value and a small unit on one baseline
  if (offText(f, by) && offText(uf, by)) return;
  int w1 = textW(f, v); bool has = u && u[0]; int tot = w1 + (has ? 2 + textW(uf, u) : 0), ox = anchorX(x, tot, al);
  drawStr(f, v, ox, by, fg); if (has) drawStr(uf, u, ox + w1 + 2, by, ufg);
}

// ---------- fixed labels by string id: English in the Poppins fonts, Thai from the Loma bitmaps ----------
struct LabKind { FontId en; uint8_t th, off; };            // th: 0 small / 1 large Thai bitmaps; off: how far callers move a baseline down for Thai (taken off again for English-only strings)
static const LabKind LB_TILE = {F_LS, 0, 3}, LB_ROW = {F_US, 0, 1}, LB_BTN = {F_UM, 0, 1}, LB_BTNM = {F_UM, 0, 1}, LB_SM = {F_LM, 0, 1}, LB_TAB = {F_LM, 0, 2}, LB_TTL = {F_UL, 1, 2};
static bool thai = false;
static inline int tby(int by) { return thai ? by + 3 : by; }
// v1.5.4: the large Thai bitmaps are only drawn as page titles (subHeader: LB_TTL), so only these ones go into the image; the table THL[] of ui_assets.h (every string once more in the large size, 260 KB) is not used.
// A new page title must be added here, or it shows in English. The width follows from the size (4 bits a pixel, THL_H rows).
struct TtlBmp { StrId id; ThBmp b; };
#define TTL_TH(n) {S_##n, {THL_##n, (uint8_t)(sizeof THL_##n * 2 / THL_H)}}
static const TtlBmp TTLS[] = {TTL_TH(BUSTITLE), TTL_TH(VEHICLE), TTL_TH(CRPCAL), TTL_TH(CRPCALT), TTL_TH(LISTEN), TTL_TH(SETUP2), TTL_TH(UPDTITLE)};
static const ThBmp* thOf(StrId id, int sz) {
  if (sz) { for (const TtlBmp& t : TTLS) if (t.id == id) return &t.b; return nullptr; }
  const ThBmp* t = THS + id; return pgm_read_ptr(&t->d) ? t : nullptr;
}
static bool thaiOn(StrId id, int sz) { return thai && thOf(id, sz); }
static int labW(StrId id, LabKind k, int maxW = 0) {
  if (!thaiOn(id, k.th)) return textW(k.en, EN[id]);
  int w = pgm_read_byte(&thOf(id, k.th)->w); return maxW && w > maxW ? maxW : w;
}
static void blit4Scaled(const uint8_t* bm, int w, int h, int sw, int px, int py, uint16_t fg) {     // Thai bitmap squeezed horizontally to sw px (box filter)
  int r0 = max(0, bandY0 - py), r1 = min(h, bandY1 - py);
  for (int r = r0; r < r1; r++) {
    uint16_t* d = rowPtr(py + r);
    for (int dc = 0; dc < sw; dc++) {
      int xx = px + dc; if (xx < 0 || xx >= SCR_W) continue;
      int s0 = dc * w / sw, s1 = ((dc + 1) * w + sw - 1) / sw; if (s1 <= s0) s1 = s0 + 1; if (s1 > w) s1 = w;
      int acc = 0;
      for (int sc = s0; sc < s1; sc++) { int idx = r * w + sc; uint8_t v = pgm_read_byte(&bm[idx >> 1]); acc += (idx & 1) ? (v & 15) : (v >> 4); }
      int a = acc * 17 / (s1 - s0);
      if (a > 0) d[xx] = blendA(d[xx], fg, (uint32_t)(a > 255 ? 255 : a));
    }
  }
}
static void lab(StrId id, LabKind k, int x, int by, uint16_t fg, int al = AL_L, int maxW = 0) {
  const ThBmp* t = thai ? thOf(id, k.th) : nullptr;
  if (!t) { txt(k.en, EN[id], x, thai ? by - k.off : by, fg, al); return; }
  int H = k.th ? THL_H : THS_H, BASE = k.th ? THL_BASE : THS_BASE; if (offBand(by - BASE, by - BASE + H)) return;
  int w = pgm_read_byte(&t->w);
  const uint8_t* bm = (const uint8_t*)pgm_read_ptr(&t->d);
  int sw = (maxW && w > maxW) ? maxW : w, ox = anchorX(x, sw, al);
  if (sw == w) blit4(bm, w, H, ox, by - BASE, fg); else blit4Scaled(bm, w, H, sw, ox, by - BASE, fg);
}
static void fmtv(char* b, size_t n, float v, int dec) { if (v < 0 && v > -0.5f * powf(10, -dec)) v = 0; snprintf(b, n, "%.*f", dec, v); }
static void fmtThou(char* b, size_t n, int v) { if (v >= 1000) snprintf(b, n, "%d,%03d", v / 1000, v % 1000); else snprintf(b, n, "%d", v); }
static void fitText(char* d, size_t n, const char* s, FontId f, int maxw) {   // shortens with ".." to fit
  strncpy(d, s, n - 1); d[n - 1] = 0;
  if (textW(f, d) <= maxw) return;
  int L = (int)strlen(d);
  while (L > 1) { L--; char t[48]; snprintf(t, sizeof t, "%.*s..", L, d); if (textW(f, t) <= maxw) { strncpy(d, t, n - 1); d[n - 1] = 0; return; } }
}
static bool hit(int x, int y, int rx, int ry, int rw, int rh) { return x >= rx && x < rx + rw && y >= ry && y < ry + rh; }

// ---------- chips, tab bar, headers ----------
static void chipBox(int x, int y, int w, int h, bool on) { rr(x, y, w, h, min(8, h >> 1), on ? T.acc : T.panel, on ? T.acc : T.line); }
static inline int chipBy(int y, int h) { return y + (h >> 1) + (thai ? 5 : 4); }
static void chipId(StrId id, int x, int y, int w, int h, bool on, LabKind k = LB_BTNM) { chipBox(x, y, w, h, on); lab(id, k, x + (w >> 1), chipBy(y, h), on ? T.onacc : T.text, AL_C, w - 6); }
static void chipS(const char* s, int x, int y, int w, int h, bool on, FontId f = F_UM) { chipBox(x, y, w, h, on); txt(f, s, x + (w >> 1), y + (h >> 1) + 4, on ? T.onacc : T.text, AL_C); }
static void chipArrow(int x, int y, int w, int h, int dir, bool on) { chipBox(x, y, w, h, on); chevron(x + (w >> 1), y + (h >> 1), dir, on ? T.onacc : T.text); }
static const int TABX[6] = {6, 58, 109, 161, 213, 264};
static const StrId TABS[6] = {S_DASH, S_DATA, S_GRAPH, S_TRIP, S_CODES, S_SETUP};
static void tabBar(int active) {
  if (offBand(200, 240)) return;
  fr(0, 200, 320, 40, T.tabbg); hl(0, 200, 320, T.tabline);
  for (int i = 0; i < 6; i++) {
    int x = TABX[i]; bool on = i == active;
    if (on) { halo(x, 206, 50, 26, 8, T.acc, 3); rr(x, 206, 50, 26, 8, T.panel2, T.acc); }
    lab(TABS[i], LB_TAB, x + 25, thai ? 224 : 222, on ? T.text : T.dim, AL_C, 46);
  }
}
static int tabOf(int x) { for (int i = 0; i < 6; i++) if (x >= TABX[i] - 3 && x < TABX[i] + 53) return i; return -1; }
static void subHeader(StrId title, StrId rightId, bool hasRight) {
  if (offBand(0, 32)) return;
  chipBox(9, 4, 64, 20, false); chevron(22, 14, -1, T.text); lab(S_BACK, LB_BTNM, 46, chipBy(4, 20), T.text, AL_C, 44);
  lab(title, LB_TTL, 160, thai ? 22 : 20, T.text, AL_C, 150);
  if (hasRight) chipId(rightId, 247, 4, 64, 20, false);
  if (appLinked() && title != S_APPTTL) {                              // the Jet Honda APP is there (USB / Bluetooth): the mark sits left of the right chip, or of the version text on the setup pages (the APP page has its own)
    bool ver = title == S_CRPCAL || title == S_CRPCALT;
    appSyncMark(hasRight || title == S_SETUP2 ? 232.0f : ver ? 311.0f - textW(F_LM, FW_VERSION) - 14.0f : 299.0f, 14.0f);
  }
}
static bool hitBack(int x, int y) { return hit(x, y, 9, 4, 64, 20); }

// ---------- band loop ----------
static const int NCELL = 16, CELL_W = SCR_W / NCELL;          // v1.5.5: a band is compared in 16 cells of 20 x 20 px: only the changed ones go to the panel (a moving needle or digit: about 1/6 of the bytes)
static uint32_t cellHash[NBAND][NCELL]; static bool bandHashOk[NBAND]; static uint8_t bandKey[NBAND];      // bandKey: != 0: the band shows only the tab bar (see tabKey)
static void presentBand(int b) {                              // push the cells that differ from what is already on the panel
  uint32_t h[NCELL]; const uint32_t* p = (const uint32_t*)tPix;
  for (int c = 0; c < NCELL; c++) h[c] = 2166136261u;
  for (int y = 0; y < BAND_H; y++) for (int c = 0; c < NCELL; c++) { uint32_t v = h[c]; for (int i = 0; i < CELL_W / 2; i++) v = ((v << 5 | v >> 27) ^ *p++) * 0x9E3779B1u; h[c] = v; }
  const bool all = !bandHashOk[b]; bandHashOk[b] = true;
  for (int c = 0; c < NCELL;) {
    if (!all && cellHash[b][c] == h[c]) { c++; continue; }
    const int c0 = c; while (c < NCELL && (all || cellHash[b][c] != h[c])) { cellHash[b][c] = h[c]; c++; }       // a run of changed cells
    const int x = c0 * CELL_W, w = (c - c0) * CELL_W;
    if (w == SCR_W) { tft.pushImage(0, b * BAND_H, SCR_W, BAND_H, tPix); break; }
    tft.startWrite(); tft.setAddrWindow(x, b * BAND_H, w, BAND_H);
    for (int y = 0; y < BAND_H; y++) tft.pushPixels(tPix + y * SCR_W + x, w);
    tft.endWrite();
  }
}
static void invalidatePanel() { for (int i = 0; i < NBAND; i++) bandHashOk[i] = false; }

static bool vehDiesel() { if (ecuDieselKnown) return ecuDiesel; int m = effModel(); return m >= 0 && (MODELS[m].flags & VF_D); }
static float afrSt() { return vehDiesel() ? FU_ST[0] : FU_ST[fuelSel]; }      // v1.5.5: the stoichiometric AFR of the fuel in use
static float afrEq() { return FU_ST[0] / afrSt(); }            // an AFR x this = the petrol AFR of the same lambda (colour scale, limits)
static bool vehFromEcu() { return ecuDieselKnown; }           // true when petrol / diesel was read from the car itself
static bool vehHybrid() { int m = effModel(); return (ecuHybrid && !demoMode) || (m >= 0 && (MODELS[m].flags & VF_H)); }
static bool vehBike() { int m = effModel(); return m >= 0 ? (MODELS[m].flags & VF_M) != 0 : (vehModel < 0 && autoBike); }   // a car picked by the owner always wins
static int ringMaxK() { if (vehBike()) { int m = effModel(); return m >= 0 ? constrain((MODELS[m].redline + 9) / 10, 6, 16) : 12; } return vehDiesel() ? 6 : 8; }          // tacho scale in 1000 rpm
static int shiftMax() { return vehBike() ? 16000 : 9000; }
static int vehCc() { int m = effModel(); return m >= 0 ? MODELS[m].cc : (vehBike() ? 150 : 1500); }

enum { M_AFR = 256, M_BOOST, M_FUELRATE, M_LAMBDA, M_CRP };

static float fuelRate(bool& ok, bool& est) {                    // litres per hour (PID 5E, else estimated from air flow)
  bool o; est = false; ok = false;
  float v = getVal(0x5E, o); if (o) { ok = true; return v * fuelCal / 100.0f; }
  est = true;
  bool orpm; float rpm = getVal(0x0C, orpm); if (!orpm) return 0;
  if (vehDiesel()) {
    bool o1, o2; float tq = getVal(0x62, o1), ref = getVal(0x63, o2);
    if (o1 && o2 && ref > 0) { float kw = fmaxf(0, ref * tq / 100.0f * rpm * 0.10472f / 1000.0f); ok = true; return (0.7f + kw * 0.36f) * fuelCal / 100.0f; }
    return 0;
  }
  float air = 0; bool oa;
  float maf = getVal(0x10, oa);
  if (oa) air = maf;
  else {
    bool om, oi; float map = getVal(0x0B, om), iat = getVal(0x0F, oi);
    if (!om) return 0;
    air = (map * 1000.0f / (287.05f * ((oi ? iat : 30.0f) + 273.15f))) * (vehCc() / 1e6f) * (rpm / 120.0f) * 0.82f * 1000.0f;   // speed-density, VE about 0.82
  }
  bool ol; float lam = getVal(V_LAM, ol); if (!ol || lam < 0.5f) lam = getVal(0x44, ol);
  if (!ol || lam < 0.5f || lam > 1.6f) lam = 1.0f;
  ok = true; return air / (afrSt() * lam) * 3600.0f / 745.0f * fuelCal / 100.0f;
}
static float crpKpa(bool& ok) {                       // common-rail pressure from the ECU as it sends it (kPa): PID 23 (diesel / direct injection) or 59
  bool o; float k;
  if (crpSrc == 2) k = getVal(0x59, o);
  else { k = getVal(0x23, o); if (!o && crpSrc == 0) k = getVal(0x59, o); }
  ok = o; return k;
}
static float crpMPa(bool& ok) { return crpKpa(ok) / 1000.0f * crpTrim / 100.0f; }       // kPa -> MPa, times the trim
static float crpVoltsOfKpa(float kPa) {               // v1.4.5: the one formula for the CRP volts (the rail pressure as the sensor signal): V0 + (4.50 - V0) x MPa / full scale, MPa = kPa / 1000 x trim
  float p = kPa / 1000.0f * crpTrim / 100.0f;
  return (crpV0 + (CRP_VTOP - crpV0) * clampf(p / crpFs, 0, 1.2f)) / 100.0f;
}
enum : uint8_t { AK_NO, AK_MEAS, AK_O2, AK_CMD };                    // v1.5.3: where an AFR / lambda figure comes from: measured by the wideband sensor, estimated from the narrow band O2 voltage, only the ECU's target
static const char* afrMark(uint8_t kd) { return kd == AK_O2 ? "~O2" : kd == AK_CMD ? "CMD" : nullptr; }      // how the screens mark it
static float afrO2f = 0; static uint32_t afrO2t = 0;
static float afrFromVolt(float v) {                                 // (petrol scale) narrow band sensor: lean about 0.1 V, 14.7 at about 0.45 V, rich 0.8 V and over - an indication around stoichiometric, not a measurement
  if (v <= 0.10f) return 16.0f;
  if (v <= 0.45f) return 16.0f - 1.3f * (v - 0.10f) / 0.35f;
  if (v <= 0.80f) return 14.7f - 1.5f * (v - 0.45f) / 0.35f;
  return 13.2f - 0.2f * fminf(v - 0.80f, 0.10f) / 0.10f;
}
static bool afrFromO2(float& out) {                                 // O2 B1S1 voltage (PID 14), else B1S2 (PID 15: a car with one sensor may report it there); smoothed over the new readings, not over the screen frames
  bool orp; float rpm = getVal(0x0C, orp); if (!orp || rpm < 300) return false;         // engine off: the sensor is cold, its voltage means nothing
  bool ov; float v = getVal(0x14, ov); uint32_t t = snapOn ? pageS[0x14] : page[0x14];
  if (!ov) { v = getVal(0x15, ov); t = snapOn ? pageS[0x15] : page[0x15]; }
  if (!ov || v > 1.3f) return false;
  float a = afrFromVolt(v) / afrEq();
  if (afrO2f <= 0 || t - afrO2t > 3000u) afrO2f = a; else if (t != afrO2t) afrO2f += 0.10f * (a - afrO2f);
  afrO2t = t; out = afrO2f; return true;
}
static uint8_t lamRead(float& l, uint32_t& at) {                    // measured lambda (filtered), else the commanded one; at = time of the reading
  bool o; uint8_t p = V_LAM; l = getVal(p, o); if (!o || l <= 0.4f) { p = 0x44; l = getVal(p, o); }
  at = snapOn ? pageS[p] : page[p]; return !o || l <= 0.4f ? AK_NO : p == V_LAM ? AK_MEAS : AK_CMD;
}
static uint8_t afrRead(float& a, uint32_t& at) {                    // measured, else from the O2 voltage, else (last resort) the commanded lambda
  float l, e; uint8_t kd = lamRead(l, at);
  if (kd != AK_MEAS && afrFromO2(e)) { a = e; at = afrO2t; return AK_O2; }
  a = l * afrSt(); return kd;
}
static float metricVal(int src, bool& ok, uint8_t* kind = nullptr) {
  if (src < 256) return getVal((uint8_t)src, ok);
  bool o1, o2;
  switch (src) {
    case M_AFR: case M_LAMBDA: { float v; uint32_t at; uint8_t kd = src == M_AFR ? afrRead(v, at) : lamRead(v, at); ok = kd != AK_NO; if (kind) *kind = kd; return v; }
    case M_BOOST: { float m = getVal(0x0B, o1), b = getVal(0x33, o2); ok = o1; return m - (o2 ? b : 101.0f); }
    case M_FUELRATE: { bool est; float f = fuelRate(ok, est); return f; }
    case M_CRP: { float k = crpKpa(ok); return crpVoltsOfKpa(k); }
  }
  ok = false; return 0;
}

static float shownVal(int src, float v) {                           // v1.5.3: the figure on screen moves only when the value has really left it (0.6 of its last digit), so it does not flicker between two neighbours
  static float h[3]; int i = src == 0x0D ? 0 : src == M_AFR ? 1 : src == M_LAMBDA ? 2 : -1; if (i < 0) return v;
  float n = i == 0 ? 1 : i == 1 ? 10 : 100; if (fabsf(v - h[i]) * n >= 0.6f) h[i] = roundf(v * n) / n;
  return h[i];
}
struct Met { StrId lab; const char* unit; uint8_t dec; float w, b, lo; int16_t src; float mul; float bmin, bmax; };
#define NOW_ 1e9f
static const Met MET[] = {
  {S_COOLANT, DEGC, 0, 100, 108, -NOW_, 0x05, 1, 40, 120},   {S_OIL, DEGC, 0, 115, 130, -NOW_, 0x5C, 1, 40, 140},
  {S_INTAKE, DEGC, 0, 60, 75, -NOW_, 0x0F, 1, 0, 80},        {S_BATT, "V", 1, NOW_, NOW_, 12, 0x42, 1, 10, 16},
  {S_AFR, "", 1, NOW_, NOW_, -NOW_, M_AFR, 1, 10, 20},        {S_LOAD, "%", 0, NOW_, NOW_, -NOW_, 0x04, 1, 0, 100},
  {S_THR, "%", 0, NOW_, NOW_, -NOW_, 0x11, 1, 0, 100},       {S_MAP, "kPa", 0, NOW_, NOW_, -NOW_, 0x0B, 1, 0, 250},
  {S_BOOST, "kPa", 0, NOW_, NOW_, -NOW_, M_BOOST, 1, -50, 200}, {S_MAF, "g/s", 1, NOW_, NOW_, -NOW_, 0x10, 1, 0, 150},
  {S_TIMING, DEG, 0, NOW_, NOW_, -NOW_, 0x0E, 1, -10, 50},  {S_STFT, "%", 1, NOW_, NOW_, -NOW_, 0x06, 1, -25, 25},
  {S_LTFT, "%", 1, NOW_, NOW_, -NOW_, 0x07, 1, -25, 25},     {S_FUEL, "%", 0, NOW_, NOW_, -NOW_, 0x2F, 1, 0, 100},
  {S_RPM, "rpm", 0, NOW_, NOW_, -NOW_, 0x0C, 1, 0, 8000},    {S_SPEED, "km/h", 0, NOW_, NOW_, -NOW_, 0x0D, 1, 0, 200},
  {S_EGT, DEGC, 0, 600, 750, -NOW_, 0x78, 1, 0, 800},        {S_AMBIENT, DEGC, 0, NOW_, NOW_, -NOW_, 0x46, 1, 0, 50},
  {S_RAIL, "V", 2, NOW_, NOW_, -NOW_, M_CRP, 1, 0, 5}, {S_PEDAL, "%", 0, NOW_, NOW_, -NOW_, 0x49, 1, 0, 100},
  {S_TORQUE, "%", 0, NOW_, NOW_, -NOW_, 0x62, 1, 0, 100},    {S_FUELRATE, "L/h", 1, NOW_, NOW_, -NOW_, M_FUELRATE, 1, 0, 30},
  {S_HVBATT, "%", 0, NOW_, NOW_, 20, 0x5B, 1, 0, 100},       {S_CATT, DEGC, 0, 850, 950, -NOW_, 0x3C, 1, 0, 900},
  {S_BARO, "kPa", 0, NOW_, NOW_, -NOW_, 0x33, 1, 80, 110},   {S_LAMBDA, "", 2, NOW_, NOW_, -NOW_, M_LAMBDA, 1, 0.6f, 1.4f},
  {S_RUNTIME, "min", 0, NOW_, NOW_, -NOW_, 0x1F, 1.0f / 60, 0, 60}, {S_CRPV, "V", 2, NOW_, NOW_, -NOW_, M_CRP, 1, 0, 5},
  {S_INJ, "ms", 2, NOW_, NOW_, -NOW_, 0xF1, 1, 0, 20},        // K-line: the injector pulse (a Dash tile, as on the app)
};
static const int NMET = sizeof(MET) / sizeof(MET[0]);
enum { MI_COOL = 0, MI_OIL, MI_INTAKE, MI_BATT, MI_AFR, MI_LOAD, MI_THR, MI_MAP, MI_BOOST, MI_MAF, MI_TIMING, MI_STFT, MI_LTFT, MI_FUEL, MI_RPM, MI_SPEED,
       MI_EGT, MI_AMB, MI_RAIL, MI_PEDAL, MI_TORQ, MI_FRATE, MI_HV, MI_CAT, MI_BARO, MI_LAMBDA, MI_RUNT, MI_CRP, MI_INJ };
static bool srcSupported(int s) {                                // does the car give this reading? (a PID it lists, or the readings worked out from them)
  if (s >= D_TRIP) return true;                                  // trip / peaks of this drive: always there
  if (s == M_CRP) return crpHave();
  if (s == M_AFR) return psup[0x24] || psup[0x34] || psup[0x28] || psup[0x44] || psup[0x14] || psup[0x15];      // lambda, or the narrow band O2 voltage (an estimate)
  if (s == M_LAMBDA) return psup[0x24] || psup[0x34] || psup[0x28] || psup[0x44];
  if (s == M_BOOST) return psup[0x0B];
  if (s == M_FUELRATE) return psup[0x5E] || psup[0x10] || (psup[0x0B] && psup[0x0C]);
  return s < 256 ? psup[s] : false;
}
static bool metSupported(int i) { return srcSupported(MET[i].src); }
static bool slotsCustom = false;
static bool inSlots(int m, int except) { for (int i = 0; i < 6; i++) if (i != except && slots[i] == m) return true; return false; }
static int nextMetric(int cur, int slot) {
  bool filter = !demoMode && linkState == 2;
  for (int k = 1; k <= NMET; k++) {
    int i = (cur + k) % NMET;
    if (filter && !metSupported(i)) continue;
    if (inSlots(i, slot)) continue;
    return i;
  }
  return cur;
}
// The centre of the Dash: a tap on the ring steps speed -> CRP volts (K-line mode: trip km) -> AFR. All three are always offered: one the vehicle does not give shows "--".
static int dashSel() { return dashMain <= 2 ? dashMain : 0; }
static int firstSupported(const int* cand, int n, int fallback) {
  for (int i = 0; i < n; i++) if ((demoMode || metSupported(cand[i])) && !inSlots(cand[i], -1)) return cand[i];
  return fallback;
}
static void autoSlots() {                                       // default tiles for this car (until the user picks tiles themselves)
  if (slotsCustom) return;
  if (linkMode == 1) { slots[0] = MI_COOL; slots[1] = MI_INTAKE; slots[2] = MI_MAP; slots[3] = MI_BATT; slots[4] = MI_INJ; slots[5] = MI_TIMING; return; }     // the Honda K-line readings, nothing to guess
  for (int i = 0; i < 6; i++) slots[i] = 255;
  bool d = vehDiesel();
  static const int C0[] = {MI_COOL}, C1[] = {MI_OIL, MI_THR, MI_MAP}, C2[] = {MI_LOAD, MI_THR, MI_PEDAL, MI_TIMING}, C3[] = {MI_INTAKE, MI_AMB},
                   C4[] = {MI_BATT}, C5P[] = {MI_AFR, MI_LAMBDA, MI_MAP, MI_TIMING}, C5D[] = {MI_BOOST, MI_RAIL, MI_MAP, MI_EGT};
  slots[0] = (uint8_t)firstSupported(C0, 1, MI_COOL);
  slots[3] = (uint8_t)firstSupported(C3, 2, MI_INTAKE);
  slots[1] = (uint8_t)firstSupported(C1, 3, MI_OIL);
  slots[4] = (uint8_t)firstSupported(C4, 1, MI_BATT);
  slots[2] = (uint8_t)firstSupported(C2, 4, MI_LOAD);
  slots[5] = (uint8_t)firstSupported(d ? C5D : C5P, 4, MI_AFR);
  for (int i = 0; i < 6; i++) if (slots[i] >= NMET) slots[i] = (uint8_t)i;
}

// data page: 16 tiles (petrol / diesel sets), items are metric indexes
static const uint8_t DSET_P[16] = {MI_LAMBDA, MI_LAMBDA, MI_STFT, MI_LTFT, 255, MI_CAT, MI_LOAD, MI_THR, MI_TIMING, MI_MAP, MI_MAF, MI_PEDAL, MI_RAIL, MI_RUNT, MI_BARO, MI_FUEL};
static const uint8_t DSET_D[16] = {MI_LOAD, MI_THR, MI_PEDAL, MI_TORQ, MI_MAP, MI_BOOST, MI_MAF, MI_BARO, MI_RAIL, MI_EGT, MI_INTAKE, MI_COOL, MI_OIL, MI_FRATE, MI_FUEL, MI_RUNT};
struct DTile { StrId lab; const char* unit; uint8_t dec; int16_t src; float mul; float bmin, bmax; int8_t mi; };
static const DTile DT_O2B = {S_O2REAR, "V", 2, 0x15, 1, 0, 1, -1}, DT_CMD = {S_CMDLAM, "", 2, 0x44, 1, 0.6f, 1.4f, -1};
// K-line mode: the Honda set, 16 on a page. Live readings first (200 = the injector pulse; boost and fuel rate are worked out from MAP / rpm), then the trip and the peaks (201..)
static const int NHX = 23;
static const uint8_t DSET_H[NHX] = {MI_RPM, MI_THR, MI_COOL, MI_BATT, 200, MI_TIMING, MI_SPEED, MI_INTAKE, MI_MAP, MI_BOOST, MI_FRATE,
                                    201, 202, 203, 204, 205, 206, 207, 208, 209, 210, 211, 212};
static const DTile DT_HX[13] = {{S_INJ, "ms", 2, 0xF1, 1, 0, 0, -1}, {S_DIST, "km", 1, D_TRIP, 1, 0, 0, -1}, {S_ASPD, "km/h", 0, D_AVGS, 1, 0, 0, -1}, {S_DTIME, "min", 0, D_DRIVE, 1, 0, 0, -1},
                              {S_MAXRPM, "", 0, D_PKRPM, 1, 0, 0, -1}, {S_TOPSPEED, "km/h", 0, D_PKSPD, 1, 0, 0, -1}, {S_MAXCOOL, DEGC, 0, D_PKCOOL, 1, 0, 0, -1}, {S_MINBATT, "V", 1, D_MINB, 1, 0, 0, -1},
                              {S_FUELUSED, "L", 2, D_TFUEL, 1, 0, 0, -1}, {S_ECOAVG, "km/L", 1, D_ECOAVG, 1, 0, 0, -1}, {S_ECONOW, "km/L", 1, D_ECONOW, 1, 0, 0, -1},
                              {S_MAXIAT, DEGC, 0, D_PKINT, 1, 0, 0, -1}, {S_MAXBATT, "V", 1, D_MAXB, 1, 0, 0, -1}};
// OBD-II readings that are not in the metric list: one tile for each of them (shown when the car lists the PID). Fuel loop status (0x03) and fuel type (0x51) are codes: the tile shows the name (pidText)
#define XTL(lab, unit, dec, src, mul) {lab, unit, dec, src, mul, 0, 0, -1}
static const DTile XT[] = {
  XTL(S_STFT2, "%", 1, 0x08, 1), XTL(S_LTFT2, "%", 1, 0x09, 1), XTL(S_FUELPR, "kPa", 0, 0x0A, 1), XTL(S_O2FRONT, "V", 2, 0x14, 1),
  XTL(S_ABSLOAD, "%", 0, 0x43, 1), XTL(S_RELTHR, "%", 0, 0x45, 1), XTL(S_THRB, "%", 0, 0x47, 1), XTL(S_CMDTHR, "%", 0, 0x4C, 1),
  XTL(S_PEDE, "%", 0, 0x4A, 1), XTL(S_RELPED, "%", 0, 0x5A, 1), XTL(S_EGRCMD, "%", 0, 0x2C, 1), XTL(S_EGRERR, "%", 1, 0x2D, 1),
  XTL(S_PURGE, "%", 0, 0x2E, 1), XTL(S_EVAPP, "Pa", 0, 0x32, 1), XTL(S_O2CUR, "mA", 2, 0x34, 1), XTL(S_CATT2, DEGC, 0, 0x3E, 1),
  XTL(S_RAILREL, "kPa", 0, 0x22, 1), XTL(S_RAILABS, "MPa", 1, 0x59, 0.001f) /* v1.4.5: never put on the Grid (crpRaw): the rail pressure is the CRP volts tile */, XTL(S_INJTIM, DEG, 1, 0x5D, 1), XTL(S_DEMTQ, "%", 0, 0x61, 1),
  XTL(S_REFTQ, "Nm", 0, 0x63, 1), XTL(S_ETH, "%", 0, 0x52, 1), XTL(S_WARMUP, "", 0, 0x30, 1), XTL(S_DISTCLR, "km", 0, 0x31, 1),
  XTL(S_TIMECLR, "min", 0, 0x4E, 1), XTL(S_DISTMIL, "km", 0, 0x21, 1), XTL(S_TIMEMIL, "min", 0, 0x4D, 1),
  XTL(S_FUELLOOP, "", 0, 0x03, 1), XTL(S_FUELTYPE, "", 0, 0x51, 1), XTL(S_O2B2S1, "V", 2, 0x18, 1), XTL(S_O2B2S2, "V", 2, 0x19, 1),
  XTL(S_LAMB1S2, "", 2, 0x25, 1), XTL(S_LAMB2S1, "", 2, 0x28, 1), XTL(S_CATB2S1, DEGC, 0, 0x3D, 1), XTL(S_CATB2S2, DEGC, 0, 0x3F, 1),
  XTL(S_THRC, "%", 0, 0x48, 1), XTL(S_PEDF, "%", 0, 0x4B, 1), XTL(S_EVAPABS, "kPa", 1, 0x53, 1), XTL(S_EVAPB, "Pa", 0, 0x54, 1),
  XTL(S_TRIMST1, "%", 1, 0x55, 1), XTL(S_TRIMLT1, "%", 1, 0x56, 1), XTL(S_TRIMST2, "%", 1, 0x57, 1), XTL(S_TRIMLT2, "%", 1, 0x58, 1),
  XTL(S_TURBORPM, "rpm", 0, 0x74, 1), XTL(S_EGTB2, DEGC, 0, 0x79, 1), XTL(S_ODO, "km", 1, 0xA6, 1),
};
static const int NXT = sizeof(XT) / sizeof(XT[0]);
static void metTile(int m, DTile& t) { const Met& M = MET[m]; t.lab = M.lab; t.unit = M.unit; t.dec = M.dec; t.src = M.src; t.mul = M.mul; t.bmin = M.bmin; t.bmax = M.bmax; t.mi = (int8_t)m; }
static void dtileOf(int i, DTile& t) {                           // tile i of the data page for the current vehicle (the usual set)
  if (linkMode == 1) {
    int h = DSET_H[i];
    if (h >= 200) { t = DT_HX[h - 200]; return; }
    metTile(h, t); return;
  }
  const uint8_t* set = vehDiesel() ? DSET_D : DSET_P;
  int m = set[i];
  if (!vehDiesel() && i == 1) { t = DT_CMD; return; }
  if (!vehDiesel() && i == 4) { t = DT_O2B; return; }
  metTile(m, t);
}

// The data page (main) is a list of tiles, 16 on a page. Linked to a car (or DEMO): the usual set first (only what the car gives), then every other reading it gives
// (the metric list, then the other OBD-II readings); K-line: the Honda set, live readings first. Not linked yet: the usual 16.
static const int GRID_PG = 16, GRID_MAX = 80; static_assert(GRID_MAX >= NMET + NXT + 2, "every reading once + the 2 special tiles");
static DTile gridT[GRID_MAX]; static int gridN = 0, gridPg = 0, gridPages = 1;
static bool gridHas(int src) { for (int k = 0; k < gridN; k++) if (gridT[k].src == src) return true; return false; }
static bool crpRaw(int src) { return src == 0x23 || src == 0x59; }     // v1.4.5: the rail pressure is shown as the CRP volts tile only, never as a raw MPa tile
static void gridAdd(const DTile& t) { if (gridN < GRID_MAX && !gridHas(t.src) && !crpRaw(t.src)) gridT[gridN++] = t; }
static void gridBuild() {
  bool live = demoMode || linkState == 2;                        // the car (or DEMO) tells which readings exist
  bool filter = !demoMode && linkState == 2;                     // linked: tiles of the usual set that the car does not give are left out
  gridN = 0;
  if (live) {
    int base = linkMode == 1 ? NHX : 16;
    for (int i = 0; i < base; i++) { DTile t;
      if (i == 6 && linkMode == 1 && !demoMode && psup[0x14]) { metTile(MI_AFR, t); gridAdd(t); for (const DTile& x : XT) if (x.src == 0x14) gridAdd(x); }      // v1.5.9: the picked O2 byte: the AFR estimate and the volts
      dtileOf(i, t); if (!filter || srcSupported(t.src)) gridAdd(t); }
    if (linkMode != 1) {
      for (int m = 0; m < NMET; m++) if (metSupported(m)) { DTile t; metTile(m, t); gridAdd(t); }
      for (int i = 0; i < NXT; i++) if (srcSupported(XT[i].src) && !crpRaw(XT[i].src)) gridAdd(XT[i]);
    }
  }
  if (gridN == 0) for (int i = 0; i < 16; i++) dtileOf(i, gridT[gridN++]);          // nothing known yet: the usual page
  gridPages = (gridN + GRID_PG - 1) / GRID_PG; gridPg = clampi(gridPg, 0, gridPages - 1);
}

// ---------- trip ----------
static float tDist = 0, tSec = 0, tFuel = 0, tNow = 0, tNowKmL = 0; static bool tEst = false;
static uint32_t driveStart = 0;
static const int NMIN = 30;
static float minFuel[NMIN], minDist[NMIN]; static int nMin = 0; static float curMinF = 0, curMinD = 0, minAcc = 0;
static bool unitL100 = false;
static void tripReset() { tDist = tSec = tFuel = tNow = tNowKmL = 0; nMin = 0; curMinF = curMinD = minAcc = 0; driveStart = millis(); }
static void tripStep(float dt) {
  bool ok, ro; float spd = getVal(0x0D, ok); float rpm = getVal(0x0C, ro);
  if (!ok) return;
  if (spd > 0 || (ro && rpm > 300)) tSec += dt;
  tDist += spd / 3600 * dt;
  bool fo, est; float lph = fuelRate(fo, est);
  if (fo) {
    tFuel += lph / 3600 * dt; tEst = est;
    tNow = spd > 3 ? lph / spd * 100 : 0; tNowKmL = lph > 0.05f && spd > 3 ? spd / lph : 0;
    curMinF += lph / 3600 * dt;
  }
  curMinD += spd / 3600 * dt; minAcc += dt;
  if (minAcc >= 60) {
    minAcc -= 60;
    if (nMin == NMIN) { memmove(minFuel, minFuel + 1, (NMIN - 1) * sizeof(float)); memmove(minDist, minDist + 1, (NMIN - 1) * sizeof(float)); nMin--; }
    minFuel[nMin] = curMinF; minDist[nMin] = curMinD; nMin++; curMinF = curMinD = 0;
  }
}
static float tripAvgL100() { return tDist > 0.2f && tFuel > 0.001f ? tFuel / tDist * 100 : 0; }
static float rangeKm() {
  bool ok; float lvl = getVal(0x2F, ok); if (!ok) return -1;
  float l100 = tripAvgL100(); if (l100 < 2) l100 = vehDiesel() ? 8.0f : 7.5f;
  return lvl / 100.0f * tankL / l100 * 100.0f;
}

// ---------- peaks ----------
struct Peaks { float rpm, spd, cool, oil, load, intake, minB, maxB, best; uint32_t tr, ts, tc, to, tl, ti, tmin, tmax; };
static Peaks pkD, pkA; static bool pkAllMode = false; static uint32_t pkSaved = 0; static bool pkDirty = false;
static void peaksClear(Peaks& p) { memset(&p, 0, sizeof p); p.minB = 99; }
static bool upd(float& dst, uint32_t& tdst, float v, bool hi, uint32_t t) { if (hi ? v > dst : v < dst) { dst = v; tdst = t; return true; } return false; }
static void peaksStep() {
  Peaks keepA; bool dm = demoMode; if (dm) keepA = pkA;                  // DEMO: this drive's peaks move, the all-time records (saved) do not
  bool ok; uint32_t t = (millis() - driveStart) / 1000; bool ch = false;
  float v = getVal(0x0C, ok); if (ok) { ch |= upd(pkD.rpm, pkD.tr, v, true, t); ch |= upd(pkA.rpm, pkA.tr, v, true, t); }
  v = getVal(0x0D, ok);
  static float t0 = 0; static bool armed = true; static float lastS = 0;
  if (ok) {
    ch |= upd(pkD.spd, pkD.ts, v, true, t); ch |= upd(pkA.spd, pkA.ts, v, true, t);
    float now = millis() / 1000.0f;
    if (v < 3) { armed = true; t0 = now; }
    else if (armed) {
      if (v < lastS - 6) armed = false;
      else if (v >= 100) { float dt = now - t0; if (dt > 1 && (pkD.best == 0 || dt < pkD.best)) pkD.best = dt; if (dt > 1 && (pkA.best == 0 || dt < pkA.best)) { pkA.best = dt; ch = true; } armed = false; }
    }
    lastS = v;
  }
  v = getVal(0x05, ok); if (ok) { ch |= upd(pkD.cool, pkD.tc, v, true, t); ch |= upd(pkA.cool, pkA.tc, v, true, t); }
  v = getVal(0x5C, ok); if (ok) { ch |= upd(pkD.oil, pkD.to, v, true, t); ch |= upd(pkA.oil, pkA.to, v, true, t); }
  v = getVal(0x04, ok); if (ok) { ch |= upd(pkD.load, pkD.tl, v, true, t); ch |= upd(pkA.load, pkA.tl, v, true, t); }
  v = getVal(0x0F, ok); if (ok) { ch |= upd(pkD.intake, pkD.ti, v, true, t); ch |= upd(pkA.intake, pkA.ti, v, true, t); }
  bool orp; float rp = getVal(0x0C, orp);
  v = getVal(0x42, ok);
  if (ok && v > 5) {
    if (orp && rp > 500) ch |= upd(pkD.minB, pkD.tmin, v, false, t), ch |= upd(pkA.minB, pkA.tmin, v, false, t);
    ch |= upd(pkD.maxB, pkD.tmax, v, true, t); ch |= upd(pkA.maxB, pkA.tmax, v, true, t);
  }
  if (dm) { pkA = keepA; return; }
  if (ch) pkDirty = true;
}

// ---------- graph history: one sample per second (60 s view) and one per 15 s (15 min view) ----------
enum { GC_RPM, GC_SPD, GC_COOL, GC_OIL, GC_INT, GC_AFR, GC_STFT, GC_BATT, GC_N };
static const int GN = 60;
static int16_t gH[GC_N][2][GN]; static int gCnt[2] = {0, 0}; static uint32_t gAcc15 = 0;
static float gLast[GC_N]; static bool gOk[GC_N]; static uint32_t gPush[2] = {0, 0};
static float gScale(int c) { return c == GC_RPM ? 1.0f : (c == GC_AFR || c == GC_BATT || c == GC_STFT) ? 100.0f : 10.0f; }
static void graphSample() {
  static const int SRC[GC_N] = {0x0C, 0x0D, 0x05, 0x5C, 0x0F, M_AFR, 0x06, 0x42};
  int16_t v[GC_N];
  for (int c = 0; c < GC_N; c++) {
    bool ok; float f = metricVal(SRC[c], ok); gOk[c] = ok; gLast[c] = f;
    v[c] = ok ? (int16_t)constrain((int)lroundf(f * gScale(c)), -30000, 30000) : (int16_t)-32768;
  }
  for (int m = 0; m < 2; m++) {
    if (m == 1) { gAcc15++; if (gAcc15 % 15) continue; }
    if (gCnt[m] == GN) { for (int c = 0; c < GC_N; c++) memmove(gH[c][m], gH[c][m] + 1, (GN - 1) * sizeof(int16_t)); gCnt[m]--; }
    for (int c = 0; c < GC_N; c++) gH[c][m][gCnt[m]] = v[c];
    gCnt[m]++; gPush[m]++;
  }
}

// ---------- persistence ----------
static void lpLoad() {                                    // v1.4.6: the learned cars (prefs open)
  if (prefs.getBytes("lprof", &lps, sizeof lps) != sizeof lps || lps.ver != 1) { memset(&lps, 0, sizeof lps); lps.ver = 1; }
  if (lps.next > 2) lps.next = 0; if (lps.last > 2) lps.last = 0;
}
static void lpSave() {                                    // one blob, written at most once a minute while the gauge learns (flash wear)
  static LStore c; lpDirty = false; memcpy(&c, &lps, sizeof c);
  prefs.begin("gauge", false); prefs.putBytes("lprof", &c, sizeof c); prefs.end();
}
static void lpClear() {                                   // the owner tapped "Auto (from VIN)" on the VEHICLE page: every learned car is forgotten and the gauge learns again from scratch
  memset(lps.p, 0, sizeof lps.p); lps.ver = 1; lps.next = 0; lps.last = 0; lpSave();
  lastProto = 0; protoDirty = true;
  if (linkMode == 0 && !demoMode) { linkState = 1; reconnectReq = true; }
}
static void loadPrefs() {
  prefs.begin("gauge", true);
  firstRun = !prefs.isKey("inv");
  thai = prefs.getBool("thai", false); warnOn = prefs.getBool("warn", true); parkOn = prefs.getBool("park", true); colorful = prefs.getBool("colr", true); afrRec = prefs.getBool("afrrec", true); appBleOn = prefs.getBool("appble", true);
  shiftRpm = prefs.getInt("shift", 6500); bright = prefs.getInt("bright", 80);
  dashMain = prefs.getUChar("dmain", prefs.getBool("crpm", false) ? 1 : 0); if (dashMain > 2) dashMain = 0;      /* (v1.5.7 could store any reading, 3 + its number: speed) */ tankL = prefs.getInt("tank", 44); fuelCal = prefs.getInt("fcal", 100); spdCal = prefs.getInt("spdcal", 1000); crpFs = prefs.getInt("crpfs2", 180); crpV0 = prefs.getInt("crpv0", 50); crpTrim = prefs.getInt("crptrim", 100); crpSrc = (uint8_t)prefs.getInt("crpsrc", 0); fuelSel = prefs.getUChar("fuel", 0);
  { const uint8_t o2 = prefs.getUChar("o2t", 0); klO2 = o2 ? (uint16_t)(o2 << 8 | prefs.getUChar("o2i", 0)) : 0; }
#ifdef TFT_INVERSION_ON
  invScreen = prefs.getBool("inv", true);                    // ST7789 boards normally need the inversion on
#else
  invScreen = prefs.getBool("inv", false);
#endif
  uint8_t lm = prefs.getUChar("lmode", 0); const bool oldConn = prefs.isKey("conn");
  if (oldConn && !prefs.isKey("lmode")) { static const uint8_t LM[7] = {0, 1, 0, 2, 3, 0, 0}; const uint8_t c = prefs.getUChar("conn", 0); lm = c < 7 ? LM[c] : 0; }      // the CONNECT page of v1.5.4 .. v1.5.9: AUTO, Honda K-line, Honda CAN, YAMAHA K-line, YAMAHA CAN, OBD2 K-line, OBD2 CAN. v1.5.11: a saved "lmode" wins (those versions wrote both), "conn" just goes
  linkMode = lm <= 3 ? lm : 0; canPinSel = prefs.getUChar("canpin", 0) == 1 ? 1 : 0;     // v1.5.1: 2 / 3 = the YAMAHA K-LINE / CAN modes
  if (linkMode == 2) canPinSel = 0;                          // (the K-line board sits on the CN1 pins)
  vehModel = prefs.getInt("veh", -1);
  lastProto = prefs.getInt("proto", 0); unitL100 = prefs.getBool("unitl", false); slotsCustom = prefs.getBool("slc", false);
  flipScr = prefs.getBool("flip", false); autoBike = prefs.getBool("abike", false); autoModel = prefs.getInt("amodel", -1);
  nvmap = prefs.getInt("nvmap", 0); if (nvmap < 0 || nvmap > 8 || prefs.getBytes("vmap", vmap, sizeof vmap) != sizeof vmap) nvmap = 0;
  uint8_t s[6]; if (prefs.getBytes("slots", s, 6) == 6) { bool good = true; for (int i = 0; i < 6; i++) if (s[i] >= NMET) good = false; if (good) memcpy(slots, s, 6); }
  peaksClear(pkA); { Peaks tmp; if (prefs.getBytes("pkall", &tmp, sizeof tmp) == sizeof tmp) pkA = tmp; }
  lpLoad();
  prefs.end();
  if (oldConn) {                                             // "lmode" is written before "conn" goes: a power cut or a failed write in between loses nothing
    prefs.begin("gauge", false);
    if (prefs.getUChar("lmode", 255) == linkMode || prefs.putUChar("lmode", linkMode) == 1) prefs.remove("conn");
    prefs.end();
  }
  if (linkMode == 1) autoBike = true;
  applyTheme(0);                                             // v1.5.0: one theme; a saved "theme" key (black-red) is ignored
  if (shiftRpm < 3000 || shiftRpm > 9000) shiftRpm = 6500;
  if (tankL < 3 || tankL > 200) tankL = 44;                 // motorcycles carry 4-25 L
  if (fuelCal < 70 || fuelCal > 130) fuelCal = 100;
  if (spdCal < 900 || spdCal > 1100 || spdCal % 5) spdCal = 1000;
  if (crpFs < 50 || crpFs > 400) crpFs = 180;
  if (crpV0 < 0 || crpV0 > 200) crpV0 = 50;
  if (crpTrim < 50 || crpTrim > 150) crpTrim = 100;
  if (crpSrc > 2) crpSrc = 0;
  if (fuelSel >= FU_N) fuelSel = 0;
  if (vehModel < -1 || vehModel >= NMODEL) vehModel = -1;
  if (autoModel < -1 || autoModel >= NMODEL) autoModel = -1;
  for (int i = 0; i < nvmap; i++) { vmap[i].c[5] = 0; if (vmap[i].m >= NMODEL) vmap[i].m = 0; }
  if (lastProto < 3 || lastProto > 9) lastProto = 0;                 // the J1850 buses (1, 2) of the old ELM327 days are gone
}
// one key is written only when the flash does not hold this value already (a missing key reads as "different")
static void svBool(const char* k, bool v) { if (prefs.getBool(k, !v) != v) prefs.putBool(k, v); }
static void svInt(const char* k, int32_t v) { if (prefs.getInt(k, ~v) != v) prefs.putInt(k, v); }
static void svUChar(const char* k, uint8_t v) { if (prefs.getUChar(k, (uint8_t)~v) != v) prefs.putUChar(k, v); }
static void svBytes(const char* k, const void* d, size_t n) { uint8_t b[96]; if (n > sizeof b || prefs.getBytesLength(k) != n || prefs.getBytes(k, b, n) != n || memcmp(b, d, n)) prefs.putBytes(k, d, n); }
static void savePrefs() {
  prefs.begin("gauge", false);
  svBool("thai", thai); svBool("warn", warnOn); svBool("park", parkOn); svBool("colr", colorful); svBool("afrrec", afrRec); svBool("appble", appBleOn); svUChar("dmain", dashMain);
  svInt("shift", shiftRpm); svInt("bright", bright); svBytes("slots", slots, 6); svBool("slc", slotsCustom);
  svInt("tank", tankL); svInt("fcal", fuelCal); svInt("spdcal", spdCal); svInt("crpfs2", crpFs); svInt("crpv0", crpV0); svInt("crptrim", crpTrim); svInt("crpsrc", crpSrc); svBool("inv", invScreen); svInt("veh", vehModel); svInt("proto", lastProto);
  svBool("unitl", unitL100);
  svBool("flip", flipScr); svBool("abike", autoBike); svInt("amodel", autoModel);
  svInt("nvmap", nvmap); svBytes("vmap", vmap, sizeof vmap);
  svUChar("lmode", klAuto ? 0 : linkMode); svUChar("canpin", canPinSel);
  if (fuelSel || prefs.isKey("fuel")) svUChar("fuel", fuelSel);                 // (petrol from the start: no key at all, the store stays as it was)
  const uint16_t o2 = klO2; if (o2 || prefs.isKey("o2t")) { svUChar("o2t", (uint8_t)(o2 >> 8)); svUChar("o2i", (uint8_t)o2); }      // (no key at all until the O2 byte is picked)
  svBytes("pkall", &pkA, sizeof pkA);
  if (prefs.isKey("theme")) prefs.remove("theme"); if (prefs.isKey("uproto")) prefs.remove("uproto");     // v1.5.0: the keys of the removed theme / bus pickers go (isKey first: no NVS error for a missing key)
  prefs.end();
  firstRun = false;
}
static void applyBright() { ledcWrite(0, map(bright, 0, 100, 5, 255)); }
static void applyInvert() { tft.invertDisplay(invScreen); }

// =====================================================================================
//  Screens
// =====================================================================================
enum Page { PG_SPLASH, PG_DASH, PG_DATA, PG_ALL, PG_GRAPH, PG_TRIP, PG_PEAKS, PG_CODES, PG_STATUS, PG_FREEZE, PG_ECU, PG_SETUP, PG_SETUP2, PG_BUS, PG_VEH, PG_PARK, PG_LOG, PG_UPD, PG_CRP, PG_CRPCAL, PG_LISTEN, PG_APP };
static Page scr = PG_SPLASH;
static bool redraw = true;
static void applyFlip() { tft.setRotation(flipScr ? 3 : 1); invalidatePanel(); redraw = true; }      // the picture is turned 180 degrees; every band is sent again
static int gsel = 0, gmode = 0;                           // graph set (0 rpm, 1 temps, 2 afr, 3 batt) and time base (0 = 60 s, 1 = 15 min)
static bool allMode = false;

static uint8_t wantB[256];                                // the list being made: the OBD task (other core) never sees a half-made one
static void markWant(int pid, int tier) { if (pid > 0 && pid < 256 && wantB[pid] < tier) wantB[pid] = (uint8_t)tier; }
static bool lamW = false;
static void markSrc(int s, int tier) {
  if (s < 256) { markWant(s, tier); return; }
  switch (s) {
    case M_AFR: case M_LAMBDA: {                                      // the PID that measures it; the others only slowly, or in its place when the car has none
      uint8_t lp = lamPid(); int t2 = lp ? 1 : tier; if (tier == 2) lamW = true;
      markWant(lp, tier); markWant(0x44, t2); if (s == M_AFR) { markWant(0x14, t2); if (!psup[0x14]) markWant(0x15, t2); }
    } break;
    case M_BOOST: markWant(0x0B, tier); markWant(0x33, tier); break;
    case M_CRP: if (crpSrc != 2) markWant(0x23, tier); if (crpSrc != 1) markWant(0x59, tier); break;
    case M_FUELRATE: markWant(0x5E, tier); markWant(0x10, tier); markWant(0x0B, tier); markWant(0x0F, tier); markWant(0x62, tier); markWant(0x63, tier); break;
  }
}
static const int ALL_ROWS = 5;
static uint8_t allIdx[NPID]; static int allN = 0, allPg = 0;
static void updateWants() {
  memset(wantB, 0, sizeof wantB); lamW = false; const uint8_t lp = lamPid();
  static const uint8_t BG[] = {0x05, 0x42, 0x5C, 0x5E, 0x10, 0x0B, 0x0F, 0x2F, 0x44, 0x24, 0x33, 0x04, 0x06, 0x62, 0x63, 0x11};
  for (unsigned i = 0; i < sizeof BG; i++) markWant(BG[i], 1);
  markSrc(M_CRP, 1);                                   // rail pressure: asked slowly in the background so the CRP log keeps filling
  markWant(0x0C, 2); markWant(0x0D, 2);
  markWant(0x5E, 2); markWant(0x10, 2); markWant(lp, 2); markWant(0x44, lp ? 1 : 2);      // fuel rate / air flow / lambda feed the trip and consumption figures all the time
  if (!lp) { markWant(0x14, 2); if (!psup[0x14]) markWant(0x15, 2); }      // no measured lambda from the car: the AFR is estimated from the O2 voltage, which then is read all the time
  if (scr == PG_DASH) { for (int i = 0; i < 6; i++) markSrc(MET[slots[i]].src, 2); markWant(0x11, 2); const int m = dashSel(); if (m == 1) markSrc(M_CRP, 2); else if (m == 2) markSrc(M_AFR, 2); }      // (the throttle bar under the dial; the reading in the centre)
  else if (scr == PG_DATA) {
    gridBuild();
    if (gridPages > 1) { int nx = ((gridPg + 1) % gridPages) * GRID_PG; for (int i = nx; i < gridN && i < nx + GRID_PG; i++) markSrc(gridT[i].src, 1); }      // the next page in the background (it has its values when the page chip is tapped; more would slow the tiles on screen) ...
    for (int i = gridPg * GRID_PG; i < gridN && i < (gridPg + 1) * GRID_PG; i++) markSrc(gridT[i].src, 2);                                                 // ... the tiles on screen at screen rate
  }
  else if (scr == PG_ALL) {
    for (int i = 0; i < NPID; i++) markWant(PIDS[i].id, 1);
    for (int r = 0; r < ALL_ROWS; r++) { int k = allPg * ALL_ROWS + r; if (k < allN) markWant(PIDS[allIdx[k]].id, 2); }      // the rows that are on screen
  }
  else if (scr == PG_GRAPH) {
    static const int GS[4][3] = {{0x0C, 0x0D, 0}, {0x05, 0x5C, 0x0F}, {M_AFR, 0x06, 0x07}, {0x42, 0, 0}};
    for (int k = 0; k < 3; k++) if (GS[gsel][k]) markSrc(GS[gsel][k], 2);
  }
  else if (scr == PG_TRIP || scr == PG_PARK) { markSrc(M_FUELRATE, 2); markWant(0x2F, 2); }
  else if (scr == PG_STATUS) { markWant(0x21, 2); markWant(0x30, 2); markWant(0x31, 2); }
  else if (scr == PG_LOG || scr == PG_CRP || scr == PG_CRPCAL) { markSrc(M_CRP, 2); if (scr == PG_LOG) { markWant(0x11, 2); markSrc(M_AFR, 2); } }
  listenWant = (scr == PG_LISTEN); lamScr = lamW; thrScr = scr == PG_DASH || scr == PG_LOG;
  memcpy(want, wantB, sizeof want);
}

static const char* protoName(int p) {
  static const char* const N[] = {"", "J1850 PWM", "J1850 VPW", "ISO 9141", "KWP SLOW", "KWP FAST", "CAN 11/500", "CAN 29/500", "CAN 11/250", "CAN 29/250"};
  return p >= 0 && p <= 9 ? N[p] : "";
}
static void carName(char* d, size_t n) {
  d[0] = 0;
  int em = effModel();
  if (em >= 0) {
    const Model& m = MODELS[em]; const char* br = m.brand == 6 ? "HONDA" : BRANDS[m.brand];     // the bike tile is named HONDA BIKE, the car name just HONDA
    if (!strncmp(m.name, br, strlen(br))) snprintf(d, n, "%s", m.name); else snprintf(d, n, "%s %s", br, m.name);
  } else if (demoMode && linkMode != 1) snprintf(d, n, "MAZDA 2");
  else if (linkMode == 1) snprintf(d, n, "HONDA BIKE");                 // K-line link, no model picked
  else snprintf(d, n, "%s", carBuf);
}
static void logSaveNow();
static void goPage(Page p) { if (scr == PG_LOG && p != PG_LOG) logSaveNow(); klO2Pick = false; scr = p; redraw = true; updateWants(); }
// =====================================================================================
//  Pages, part 1: top bar, dashboard, data, all PIDs, graph, trip, peaks   (layouts, fonts and touch areas are those of the web preview)
// =====================================================================================
static void nav(Page p);
static void saveSoon();
static float gv0(int pid) { bool ok; float v = getVal((uint8_t)pid, ok); return ok ? v : 0; }
static const int DT_X[6] = {9, 9, 9, 228, 228, 228}, DT_Y[6] = {36, 80, 124, 36, 80, 124};      // dashboard tiles 83 x 38
static const int GX[4] = {9, 86, 163, 240}, GY[4] = {56, 92, 128, 164};                         // 4-column tile grid, tiles 71 wide

// ---------- colours of values ----------
static uint16_t hueOf(int src) {                                       // the colour of a reading while it is normal (white when COLOURFUL is off)
  if (!colorful) return T.text;
  switch (src) {
    case 0x05: return C(92, 210, 255);                                  // coolant: ice blue
    case 0x5C: return C(255, 170, 90);                                  // oil: amber
    case 0x0F: return C(110, 235, 200);                                 // intake air: mint
    case 0x42: return C(255, 214, 82);                                  // battery: yellow
    case 0x11: case 0x49: case 0x45: case 0x47: case 0x4A: case 0x4C: case 0x5A: return C(120, 236, 120);           // throttle / pedal: green
    case 0x0B: case M_BOOST: return C(176, 146, 255);                   // manifold pressure: violet
    case 0x0E: return C(255, 122, 200);                                 // ignition timing: pink
    case 0x04: case 0x43: return C(255, 140, 120);                      // engine load: coral
    case 0x2F: return C(110, 200, 255);                                 // fuel level: sky
    case M_AFR: case M_LAMBDA: return C(190, 150, 255);                 // air / fuel: lilac
    case 0x0C: return T.accL;
    case 0xF1: return C(180, 235, 90);                                  // injector pulse: lime
    case D_TRIP: return C(130, 200, 255); case D_AVGS: return C(150, 225, 170); case D_DRIVE: return C(200, 190, 255);
    case D_PKRPM: return C(255, 160, 60); case D_PKSPD: return C(255, 200, 120);
    case D_PKCOOL: return C(92, 210, 255); case D_MINB: return C(255, 214, 82);
    case D_TFUEL: return C(110, 200, 255); case D_ECOAVG: return C(150, 225, 170); case D_ECONOW: return C(120, 236, 120);
    case D_PKINT: return C(110, 235, 200); case D_MAXB: return C(255, 214, 82);
  }
  return T.text;
}
static const uint16_t RPM_RED = C(255, 64, 64);
static uint16_t rpmCol(float q) {                                       // q = rpm / shift rpm: green -> lime -> yellow -> orange -> red
  static const Rgb S[5] = {{50, 225, 150}, {170, 230, 80}, {255, 214, 82}, {255, 140, 50}, {255, 64, 64}};
  static const float Q[5] = {0.0f, 0.4f, 0.65f, 0.88f, 1.0f};
  if (q <= 0) return c565(S[0]);
  if (q >= 1) return c565(S[4]);
  int i = 0; while (i < 3 && q > Q[i + 1]) i++;
  return mixRgb(S[i], S[i + 1], (int)((q - Q[i]) / (Q[i + 1] - Q[i]) * 256.0f + 0.5f));
}
static float fastAtan2(float y, float x) {                              // 1e-4 rad is plenty for a colour
  float ax = fabsf(x), ay = fabsf(y), mx = fmaxf(ax, ay), mn = fminf(ax, ay);
  if (mx == 0) return 0;
  float a = mn / mx, s = a * a, r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) r = 1.57079637f - r;
  if (x < 0) r = 3.14159274f - r;
  return y < 0 ? -r : r;
}
static uint16_t valCol(const Met& m, float v) { return v >= m.b ? T.hot : v >= m.w ? T.warn : v < m.lo ? T.warn : hueOf(m.src); }     // its own colour unless it is high or low
static void clockStr(char* d, size_t n, uint32_t s) { if (s >= 3600) snprintf(d, n, "%u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60)); else snprintf(d, n, "%u:%02u", (unsigned)(s / 60), (unsigned)(s % 60)); }

static void valueFit(const char* b, const char* unit, int x, int by, uint16_t col, int al, int maxw) {
  bool has = unit && unit[0]; FontId f = F_NS; bool u = false;
  static const FontId order[3] = {F_NL, F_NM, F_NS};
  for (int i = 0; i < 3; i++) {
    int w = textW(order[i], b);
    if (has && w + 2 + textW(F_LS, unit) <= maxw) { f = order[i]; u = true; break; }
    if (w <= maxw) { f = order[i]; u = false; break; }
  }
  txtVU(f, b, F_LS, u ? unit : "", x, by, col, T.dim, al);
}

// ---------- header row + 14-pill shift strip, shown on every main page ----------
static const int SPX[14] = {11, 32, 54, 75, 97, 118, 140, 161, 183, 204, 225, 247, 268, 290};
static void shiftStrip(float rpm) {
  float r0 = (float)max(1800, shiftRpm - 3000); bool over = rpm >= shiftRpm, blink = over && ((uiNow / 140) & 1);
  for (int i = 0; i < 14; i++) {
    float th = r0 + i * (shiftRpm - r0) / 14; bool lit = rpm >= th && !blink, hot = over || i >= 11;
    uint16_t col = colorful ? (over ? RPM_RED : rpmCol(i / 13.0f)) : (hot ? T.hot : T.acc);
    if (over && blink) { rr(SPX[i], 24, 19, 4, 2, mixRgb(TA.bg, TA.hot, 85)); continue; }
    if (lit) halo(SPX[i], 24, 19, 4, 2, col, 2);
    rr(SPX[i], 24, 19, 4, 2, lit ? col : T.dark);
  }
}
static const char* barRight() { const char* pn = linkState == 2 ? (linkMode == 1 ? "HONDA" : protoName(protoNum)) : ""; return pn[0] ? pn : linkState != 2 ? FW_VERSION : ""; }
static float appBarX() { const char* rt = barRight(); int rw = rt[0] ? textW(F_LM, rt) : 0; return 311.0f - rw - (rw ? 14.0f : 8.0f); }     // x of the app icon on the top bar
static bool topBarPage(Page p) { return p == PG_DASH || p == PG_DATA || p == PG_ALL || p == PG_GRAPH || p == PG_TRIP || p == PG_PEAKS || p == PG_CODES || p == PG_STATUS || p == PG_FREEZE || p == PG_ECU || p == PG_SETUP || p == PG_LOG; }
static void topBar(float rpm) {
  if (offBand(0, 32)) return;                                        // (the shift strip and its glow end at y 29)
  bool linkOk = linkState == 2;
  uint16_t dc = linkOk ? T.good : T.warn;
  discA(14, 13, 4.6f, dc, 41); discA(14, 13, 3.6f, dc, 71); disc(14, 13, 2.5f, dc);
  StrId sid = linkState == 2 ? S_CONNECTED : S_CONNECTING;
  if (demoMode) txt(F_LM, "DEMO", 22, 16, T.warn);                                    // the simulated car: amber, so it is never taken for the real one
  else if (linkState == 2) txt(F_LM, linkMode == 1 ? "K-LINE" : "OBD-II", 22, 16, T.dim);
  else lab(sid, LB_SM, 22, thai ? 17 : 16, T.dim);
  const char* rt = barRight();                                       // right side: the bus / protocol, or the firmware version while there is no link
  if (rt[0]) txt(F_LM, rt, 311, 16, T.dim, AL_R);
  {                                                                  // the Jet Honda APP button, always there: dim = no app, accent = linked (Bluetooth or USB) (the icon turns while the app is asking); a tap opens the APP page
    bool lk = appLinked(); uint16_t ic = lk ? T.accL : T.dim;
    float icx = appBarX();
    syncIcon(icx, 12.0f, ic, mfbBusy() ? (float)(uiNow % 1200) * (6.2831853f / 1200.0f) : 0.6f);
    char an[32]; carName(an, sizeof an); int nw = an[0] ? min(150, textW(F_UM, an)) : 100, lw = textW(F_LM, "APP");      // "APP" only where the car name (centred) leaves room
    if (icx - 10 - lw - 3 >= 160 + nw / 2 + 8) txt(F_LM, "APP", (int)icx - 11, 16, ic, AL_R);
  }
  char nm[32]; carName(nm, sizeof nm);
  if (nm[0]) { char t[32]; if (textW(F_UM, nm) > 150) fitText(t, sizeof t, nm, F_UM, 150); else strcpy(t, nm); txt(F_UM, t, 160, 16, T.accL, AL_C); }
  else if (!demoMode && linkState == 2) lab(S_UNKNOWN, LB_BTNM, 160, thai ? 17 : 16, T.dim, AL_C);
  shiftStrip(rpm);
}
// mode chips on the first row of the Data / Trip / Codes pages
struct ModeChip { StrId id; int x, w; };
static void modeChips(const ModeChip* l, int n, int active) { if (!offBand(26, 60)) for (int i = 0; i < n; i++) chipId(l[i].id, l[i].x, 32, l[i].w, 20, i == active); }
static int modeTap(const ModeChip* l, int n, int x, int y) { if (y < 32 || y >= 52) return -1; for (int i = 0; i < n; i++) if (x >= l[i].x && x < l[i].x + l[i].w) return i; return -1; }
static const Page TABPG[6] = {PG_DASH, PG_DATA, PG_GRAPH, PG_TRIP, PG_CODES, PG_SETUP};
static bool tabTap(int x, int y, Page cur) {                    // true when the touch was on the tab bar
  if (y < 200) return false;
  int i = tabOf(x); if (i >= 0 && TABPG[i] != cur) nav(TABPG[i]);
  return true;
}

// ---------- dashboard ----------
static void dtile(int i) {
  const Met& m = MET[slots[i]]; int x = DT_X[i], y = DT_Y[i];
  if (offBand(y, y + 38)) return;
  tile(x, y, 83, 38);
  bool ok; uint8_t kd = AK_NO; float f = metricVal(m.src, ok, &kd); const char* mk = afrMark(kd);
  lab(m.lab, LB_TILE, x + 8, thai ? y + 15 : y + 12, T.dim, AL_L, mk ? 66 - textW(F_LS, mk) : 68);
  char b[16] = "--"; uint16_t col = T.dim;
  if (ok) { float v = shownVal(m.src, f * m.mul); fmtv(b, sizeof b, v, m.dec); col = valCol(m, v); }
  if (mk) txt(F_LS, mk, x + 77, thai ? y + 15 : y + 12, T.dim, AL_R);        // ~O2: an estimate from the O2 voltage, CMD: only the target of the ECU
  valueFit(b, m.unit, x + 8, y + 30, col, AL_L, 67);
}
static const int RCX = 160, RCY = 97, RR = 53;
static const int DC_W = 76;                                                          // room in the disc for the centre number
static const int RSEG = 48;                                                         // the tacho is 48 segments with thin gaps, as on the Jet Smart Gauge app (v1.6.12)
// v1.5.5: what never changes of the ring (coverage and segment of each of its pixels) is worked out once, from the same formula as before; the left half is kept (about 1000 pixels), the right half is its mirror image
static uint16_t rgPx[1040], rgAt[114]; static int8_t rgX0[113]; static bool rgOk = false;       // coverage | segment << 8 | (segment of the mirror pixel - (46 - segment)) << 14; the first entry / first dx of each row -56 .. 56
static uint32_t ringPix(int dx, int dy, int& si) {
  const float PI_ = 3.14159265f, SEGW = 1.5f * PI_ / RSEG; int d2 = dx * dx + dy * dy; if (d2 < 45 * 45 || d2 > 62 * 62) return 0;
  float cv = clampf(3.5f - fabsf(sqrtf((float)d2) - RR) + 0.5f, 0, 1);              // the ring is 7 px wide
  if (cv < 0.004f) return 0;
  float sw = fastAtan2((float)dy, (float)dx) - 0.75f * PI_; if (sw < 0) sw += 2 * PI_;
  if (sw >= 1.5f * PI_) return 0;                                                   // the open part at the bottom
  si = (int)(sw / SEGW); if (si >= RSEG) si = RSEG - 1;
  float loc = sw - si * SEGW, ed = fminf(loc, SEGW - loc) * RR;                     // px from the nearest edge of the segment
  cv *= clampf(ed - 0.35f + 0.5f, 0, 1);                                            // a gap of about 0.7 px between the segments, and a clean cut at both ends
  return cv < 0.004f ? 0 : (uint32_t)(cv * 255 + 0.5f);
}
static void ringBuild() {
  int n = 0;
  for (int dy = -56; dy <= 56; dy++) {
    int a = 1, z = 0, si = 0; for (int dx = -57; dx <= 0; dx++) if (ringPix(dx, dy, si)) { if (a > 0) a = dx; z = dx; }
    rgAt[dy + 56] = (uint16_t)n; rgX0[dy + 56] = (int8_t)a;
    if (a <= 0) for (int dx = a; dx <= z && n < 1040; dx++) { int sl = 0, sr = 0; uint32_t v = ringPix(dx, dy, sl); ringPix(-dx, dy, sr); rgPx[n++] = (uint16_t)(v | (uint32_t)sl << 8 | (uint32_t)((sr - (46 - sl)) & 3) << 14); }
  }
  rgAt[113] = (uint16_t)n; rgOk = true;
}
static void ringDraw(float rpm) {                                                   // tacho: inner disc, then the segments
  if (offBand(RCY - 62, RCY + 63)) return;
  if (!rgOk) ringBuild();
  float frac = clampf(rpm / (ringMaxK() * 1000.0f), 0, 1); bool over = rpm >= shiftRpm;
  int nLit = (int)lroundf(frac * RSEG);                                             // whole segments, as on the app
  const float rq = ringMaxK() * 1000.0f / (float)shiftRpm;                          // rpm per shift rpm at the end of the full sweep (colour of the segments)
  static uint16_t sc[RSEG]; static float scQ = -1; static uint8_t scK = 0xFF;       // lit colour of every segment: green ... red at the shift point (colourful), or the accent (hot over the shift point)
  const uint8_t ck = colorful ? 2 : over ? 1 : 0;
  if (rq != scQ || ck != scK) { scQ = rq; scK = ck; for (int i = 0; i < RSEG; i++) sc[i] = colorful ? rpmCol((i + 0.5f) / RSEG * rq) : (over ? T.hot : mixRgb(TA.accD, TA.accL, i * 256 / (RSEG - 1))); }
  int ya = max(RCY - 56, bandY0), yb = min(RCY + 56, bandY1 - 1);
  for (int py = ya; py <= yb; py++) {
    uint16_t* row = rowPtr(py) + RCX; int dy = py - RCY, dd = dy * dy;
    if (dd < 45 * 45) {                                                             // the disc: solid inside, its edge and outline blended
      int in = -1; if (dd <= 41 * 41) { in = (int)sqrtf((float)(41 * 41 - dd)); while (in * in + dd > 41 * 41) in--; while ((in + 1) * (in + 1) + dd <= 41 * 41) in++; fill16(row - in, 2 * in + 1, T.disc); }
      for (int dx = in + 1; dx * dx + dd < 45 * 45; dx++) {
        float d = sqrtf((float)(dx * dx + dd)), cv = clampf(43.0f - d + 0.5f, 0, 1), c2 = clampf(1.0f - fabsf(d - 42.5f), 0, 1);
        for (int k = 0; k < (dx ? 2 : 1); k++) { uint16_t* p = row + (k ? dx : -dx); *p = blendA(*p, T.disc, (uint32_t)(cv * 255 + 0.5f)); if (c2 > 0.004f) *p = blendA(*p, T.discLine, (uint32_t)(c2 * 255 + 0.5f)); }
      }
    }
    int dx = rgX0[dy + 56];
    for (int i = rgAt[dy + 56]; i < rgAt[dy + 57]; i++, dx++) {
      uint32_t e = rgPx[i], a = e & 255; if (!a) continue;
      int sl = (e >> 8) & 63, sr = 46 - sl + (int)(e >> 14);
      row[dx] = blendA(row[dx], sl < nLit ? sc[sl] : T.track, a); if (dx) row[-dx] = blendA(row[-dx], sr < nLit ? sc[sr] : T.track, a);
    }
  }
}
// dash centre, m = dashSel(): 0 speed, 1 CRP volts (K-line mode: trip km), 2 AFR (a tap on the ring steps to the next)
static void dashOf(int m, char* t, size_t n, const char*& unit, float& frac, StrId& lid, uint8_t& kd) {
  if (m == 1 && linkMode == 1) { fmtv(t, n, tDist, 1); unit = "km"; frac = fmodf(tDist, 10.0f) / 10.0f; lid = S_DIST; }      // K-line mode: trip distance
  else if (m == 1) { bool o; float v = metricVal(M_CRP, o); if (o) { int cv = (int)lroundf(clampf(v, 0, 9.99f) * 100); snprintf(t, n, "%d.%02d", cv / 100, cv % 100); } else strcpy(t, "--"); unit = "V"; frac = o ? v / 5 : 0; lid = S_CRPV; }
  else if (m == 2) { bool o; float a = metricVal(M_AFR, o, &kd); if (o) fmtv(t, n, clampf(shownVal(M_AFR, a), 0, 99.9f), 1); else strcpy(t, "--"); unit = ""; frac = o ? (a - 10) / 10 : 0; lid = S_AFR; }
  else { float sp = gv0(0x0D); if (linkMode == 1 && klSt == 4 && !demoMode) strcpy(t, "--"); else snprintf(t, n, "%d", (int)shownVal(0x0D, sp)); unit = "km/h"; frac = sp / 200; lid = S_SPEED; }
}
static void dashNum(const char* v) {                            // the number of the centre (not the speed) in the largest font that fits the disc
  static const FontId order[4] = {F_NXM, F_NL, F_NM, F_NS}; int k = 0; while (k < 3 && textW(order[k], v) > DC_W) k++;
  txt(order[k], v, RCX, 111, T.accL, AL_C);
}
static void drawDash() {
  float rpm = rpmUi; const int dm = dashSel();
  topBar(rpm);
  for (int i = 0; i < 6; i++) dtile(i);
  ringDraw(rpm);
  if (!offBand(60, 140)) {
  char b[16]; fmtThou(b, sizeof b, (int)rpm);
  txtVU(F_NS, b, F_LS, "rpm", RCX, 76, T.accL, T.accL, AL_C);
  char ct[12]; const char* cu; float cf; StrId cl; uint8_t kd = AK_NO;
  dashOf(dm, ct, sizeof ct, cu, cf, cl, kd);                                      // centre value
  if (dm == 0) { txt(F_NXL, ct, RCX, 115, T.text, AL_C); txt(F_LS, "km/h", RCX, 131, T.dim, AL_C); }
  else { dashNum(ct); txt(F_LS, dm == 1 ? (linkMode == 1 ? "trip km" : "CRP volts") : (kd == AK_O2 ? "AFR ~O2" : kd == AK_CMD ? "AFR CMD" : "AFR"), RCX, 131, T.dim, AL_C); }
  }
  if (!offBand(168, 200)) {
  tile(9, 168, 302, 29);                                                            // Throttle: label, value in %, bar (the same strip as under the dial on the app)
  bool tok; float tp = metricVal(0x11, tok); char tb[12]; if (tok) fmtv(tb, sizeof tb, clampf(tp, 0, 100), 1); else strcpy(tb, "--");
  int lw = labW(S_THR, LB_TILE), vx = max(67, 18 + lw + 8);
  lab(S_THR, LB_TILE, 18, thai ? 188 : 185, T.dim);
  txtVU(F_NL, tb, F_LS, "%", vx, 188, T.text, T.dim, AL_L);
  int bx = max(122, vx + textW(F_NL, tb) + 2 + textW(F_LS, "%") + 10), bl = 302 - bx;
  rr(bx, 181, bl, 3, 1, T.dark);
  int bw = tok ? (int)lroundf(bl * clampf(tp / 100.0f, 0, 1)) : 0; if (bw >= 2) rr(bx, 181, bw, 3, 1, T.acc);
  }
  tabBar(0);
}
static void tapDash(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_DASH)) return;
  for (int i = 0; i < 6; i++) if (hit(x, y, DT_X[i], DT_Y[i], 83, 38)) { slots[i] = (uint8_t)nextMetric(slots[i], i); slotsCustom = true; updateWants(); saveSoon(); return; }
  if (hit(x, y, 94, 34, 132, 132)) { dashMain = (uint8_t)((dashSel() + 1) % 3); updateWants(); saveSoon(); }
}

// ---------- data grid ----------
static float derivedVal(int s, bool& ok) {                      // K-line mode: the data page's trip / peak tiles
  ok = true;
  switch (s) {
    case D_TRIP: return tDist;
    case D_AVGS: ok = tSec > 5; return ok ? tDist / (tSec / 3600.0f) : 0;
    case D_DRIVE: return tSec / 60.0f;
    case D_PKRPM: ok = pkD.rpm > 0; return pkD.rpm;
    case D_PKSPD: ok = pkD.spd > 0; return pkD.spd;
    case D_PKCOOL: ok = pkD.cool > 0; return pkD.cool;
    case D_MINB: ok = pkD.minB > 1 && pkD.minB < 90; return pkD.minB;
    case D_TFUEL: ok = tFuel > 0.002f; return tFuel;
    case D_ECOAVG: ok = tDist > 0.2f && tFuel > 0.002f; return ok ? tDist / tFuel : 0;
    case D_ECONOW: ok = tNowKmL > 0; return tNowKmL;
    case D_PKINT: ok = pkD.intake > 0; return pkD.intake;
    case D_MAXB: ok = pkD.maxB > 1 && pkD.maxB < 90; return pkD.maxB;
  }
  ok = false; return 0;
}
static const ModeChip DATA_MODES[4] = {{S_MAIN, 9, 44}, {S_ALLPID, 57, 58}, {S_CRPLOG, 119, 64}, {S_AFRLOG, 187, 64}};
static bool pidText(int src, float v, char* b, size_t n) {         // readings that are a code, not a number: the name of the state (EN only, like the units)
  int c = (int)(v + 0.5f); const char* t = nullptr;
  if (src == 0x03) t = c == 1 ? "Open cold" : c == 2 ? "Closed" : c == 4 ? "Open load" : c == 8 ? "Open fault" : c == 16 ? "Closed flt" : c == 0 ? "Off" : nullptr;      // fuel system loop status (bank 1)
  else if (src == 0x51) {                                         // fuel type
    static const char* const N[] = {"n/a", "Petrol", "Methanol", "Ethanol", "Diesel", "LPG", "CNG", "Propane", "Electric", "Bi-fuel", "Bi-fuel", "Bi-fuel", "Bi-fuel", "Bi-fuel", "Bi-fuel", "Bi-fuel"};
    t = c >= 0 && c < 16 ? N[c] : nullptr;
    if (!t) { snprintf(b, n, "Code %d", c); return true; }
  }
  if (!t) { snprintf(b, n, "%d", c); return src == 0x03; }
  snprintf(b, n, "%s", t); return true;
}
static StrId fuelTagId() { return vehDiesel() ? S_FUELD : vehHybrid() ? S_FUELH : S_FUELP; }
static const int FT_MAXW = 30;                                  // the fuel tag is squeezed to this width at most (Thai petrol / hybrid are 36 px), so the page chip has room
static void fuelTag() {                                         // Petrol / Diesel / Hybrid: green = read from the car (ECU), grey = from the chosen model until the car has answered
  lab(fuelTagId(), LB_TILE, 311, thai ? 48 : 46, vehFromEcu() ? T.good : T.dim, AL_R, FT_MAXW);
}
static const int GP_X = 253;                                    // data page: the page chip ("1/3") sits right of the mode chips, left of the fuel tag
static int gridChipW() { return linkMode == 1 ? 311 - GP_X : clampi(311 - labW(fuelTagId(), LB_TILE, FT_MAXW) - 3 - GP_X, 0, 311 - GP_X); }
static uint8_t logKind = 0;                                     // log page: 0 = CRP volts, 1 = AFR
static void drawData() {
  topBar(rpmUi); modeChips(DATA_MODES, 4, 0); if (linkMode != 1) fuelTag();
  if (!bandY0) gridBuild();                                        // once per frame
  if (gridPages > 1 && !offBand(32, 52)) { char pg[12]; snprintf(pg, sizeof pg, "%d/%d", gridPg + 1, gridPages); chipS(pg, GP_X, 32, gridChipW(), 20, false, F_US); }
  int i0 = gridPg * GRID_PG, n = min(gridN - i0, GRID_PG);
  for (int j = 0; j < n; j++) {
    const DTile& t = gridT[i0 + j]; int x = GX[j & 3], y = GY[j >> 2];
    if (offBand(y, y + 33)) continue;
    tile(x, y, 71, 33);
    bool ok; uint8_t kd = AK_NO; float f = t.src >= D_TRIP ? derivedVal(t.src, ok) : metricVal(t.src, ok, &kd); const char* mk = afrMark(kd);
    lab(t.lab, LB_TILE, x + 6, thai ? y + 14 : y + 11, T.dim, AL_L, mk ? 58 - textW(F_LS, mk) : 62);
    char b[16] = "--"; uint16_t col = T.dim;
    if (ok) { float v = shownVal(t.src, f * t.mul); fmtv(b, sizeof b, v, t.dec); col = t.mi >= 0 ? valCol(MET[t.mi], v) : hueOf(t.src); if (t.src == 0x03 || t.src == 0x51) { pidText(t.src, f, b, sizeof b); col = T.text; } }
    if (mk) txt(F_LS, mk, x + 67, thai ? y + 14 : y + 11, T.dim, AL_R);        // ~O2 / CMD, as on the Dash
    valueFit(b, t.unit, x + 7, y + 28, col, AL_L, 58);
  }
  tabBar(1);
}
static void tapData(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_DATA)) return;
  int m = modeTap(DATA_MODES, 4, x, y);
  if (m == 1) nav(PG_ALL); else if (m == 2 || m == 3) { logKind = (uint8_t)(m - 2); nav(PG_LOG); }
  else if (gridPages > 1 && hit(x, y, GP_X - 2, 30, 322 - GP_X, 24)) { gridPg = (gridPg + 1) % gridPages; updateWants(); }       // the page chip (and the fuel tag beside it): the next page of tiles
}

// ---------- data log: CRP volts (diesel) or AFR (petrol) for each 1000 rpm band ----------
static const int LOGN = 8;
struct LogBin { uint32_t n; float sum, mn, mx; };
static LogBin logB[2][LOGN];                                    // [0] CRP volts, [1] AFR
static int logW() { return vehBike() ? 2000 : 1000; }           // rpm per row (bikes rev higher)
static int logBin(float rpm) { return min(LOGN - 1, (int)(rpm / logW())); }
// ---- the AFR map (petrol): 20 rpm rows x 13 throttle columns on the axes of the Jet Smart Gauge app's AFR LOG (v1.2.0) ----
static const int AMR = 20, AMC = 13;
static uint32_t amN[AMR][AMC]; static float amSum[AMR][AMC]; static uint16_t amMn[AMR][AMC], amMx[AMR][AMC];          // samples, sum of AFR, min / max (AFR x 100)
static uint16_t amYs[AMR]; static uint16_t amTop = 0;                                                                  // rpm of each row, and the redline they were made for
static const uint8_t AXS[AMC] = {0, 8, 17, 25, 33, 42, 50, 58, 67, 75, 83, 92, 100};                                   // throttle % of each column (the app: 0..100 in twelfths)
template <class Q> static float axPos(const Q* a, int n, float v) {                                                    // fractional index of v on an ascending axis (the app's axisPos)
  if (v <= a[0]) return 0; if (v >= a[n - 1]) return (float)(n - 1);
  int k = 0; while (k < n - 1 && a[k + 1] < v) k++;
  float d = (float)(a[k + 1] - a[k]); return k + (v - a[k]) / (d != 0 ? d : 1.0f);
}
static int afrTop() { int m = effModel(); float raw = m >= 0 ? MODELS[m].redline * 100.0f : ringMaxK() * 900.0f; return max(3000, (int)ceilf(raw / 500.0f) * 500); }     // the redline of the vehicle (else 90 % of the dial), up to 500
static void amClear() { memset(amN, 0, sizeof amN); memset(amSum, 0, sizeof amSum); memset(amMn, 0, sizeof amMn); memset(amMx, 0, sizeof amMx); }
static bool amEmpty() { for (auto& r : amN) for (uint32_t n : r) if (n) return false; return true; }
static bool logHdr = false;                                      // the header in flash is out of date
static void afrRows(int top) {                                   // the rpm rows are the app's: from just above idle up to the redline, evenly spaced (rounded to 50 / 100 rpm)
  int lo = max(600, (int)lround(top * 0.07 / 100.0) * 100), st = top > 8000 ? 100 : 50;
  for (int i = 0; i < AMR; i++) { int v = (int)lround((lo + (double)(top - lo) * i / (AMR - 1)) / st) * st; amYs[i] = (uint16_t)(!i || v > amYs[i - 1] ? v : amYs[i - 1] + st); }
  amTop = (uint16_t)top;
}
static void afrAxes() {
  int top = afrTop(); if (top == amTop) return;                  // another vehicle / redline: the rows move
  if (!demoMode && !amEmpty()) return;                           // v1.5.2: a map with data keeps its rows; logVehicleCheck() alone decides whether it still fits the vehicle
  amClear(); afrRows(top); logHdr = true;
}
static void logRamClear() { amClear(); for (auto& s : logB) for (auto& b : s) { b.n = 0; b.sum = 0; b.mn = 1e9f; b.mx = -1e9f; } }

// ---- v1.5.2: the log is remembered (NVS namespace "afrlog", opened only for one access at a time; used by the loop task only) ----
// "h" = 16 B header: which vehicle the log belongs to, the redline of its rows, a generation number. "a0".."a3" = 5 rpm rows of the map each (536 B), "b" = the rpm tables (272 B).
// Every chunk carries magic, version, generation, vehicle and a CRC32: a chunk that does not fit the header is ignored, so one header write forgets the whole old log at once, whatever is
// cut off after it. A cell is 8 B: samples (u16, stops at 65535), average x1000, min x100, max x100 (u16): the average comes back within 0.0005 AFR, min / max exactly.
static const int LC_N = 5, LC_ROWS = 5, LC_HD = 12; static const uint8_t LC_MAGIC = 'L', LC_VER = 1;
static const uint32_t LOG_SAVE_MS = 90000;                       // a changed log is written this long after the first change
static const uint32_t LK_BIKE = 1u << 8, LK_KL = 1u << 9, LK_DSL = 1u << 10, LK_DSLK = 1u << 11, LK_FUEL = 7u << 12, LK_SET = 1u << 31;             // vehicle key: model + 1 in the low byte, then the flags (DSLK: petrol / diesel has been read from the car; FUEL: fuelSel, 0 = petrol as in every older log)
struct LogHead { uint8_t mg, ver; uint16_t gen; uint32_t key; uint16_t top, z; uint32_t crc; };
static uint8_t logBuf[LC_HD + LC_ROWS * AMC * 8 + 4];            // one chunk on its way to / from the flash (536 B, static: the loop task's stack stays small)
static_assert(LC_HD + sizeof logB + 4 <= sizeof logBuf && sizeof(LogHead) == 16, "log chunk size");
static uint32_t logKey = 0, logDirtyAt = 0, logLinkAt = 0, logDiffAt = 0; static uint16_t logGen = 1;
static uint8_t logDirty = 0, logPass = 0;                        // chunks changed since they were written / still to write in the save that is running (bit 4 = the rpm tables)
static bool logNow = false, logBad = false, logFail = false;     // save without waiting; this save had a failure; the last save failed (NOSAVE on the log page)
static bool logFast = false;                                     // the save that is running was asked for (page left, CLEAR, DEMO, restart): no pauses
static bool logWait = true;                                      // the vehicle is only a guess until the link is up and the VIN has been looked at
static uint32_t logCrc(const uint8_t* p, size_t n) { uint32_t c = ~0u; while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1))); } return ~c; }
static void logName(int i, char* k) { k[0] = i == LC_N - 1 ? 'b' : 'a'; k[1] = i == LC_N - 1 ? 0 : (char)('0' + i); k[2] = 0; }
static void logMark(uint8_t bits) { if (!logDirty) logDirtyAt = millis(); logDirty |= bits; }
static size_t logPack(int i) {                                   // chunk i into logBuf; 0 = nothing in it
  uint8_t* o = logBuf + LC_HD; bool any = false;
  if (i == LC_N - 1) { memcpy(o, logB, sizeof logB); o += sizeof logB; for (auto& s : logB) for (auto& b : s) if (b.n) any = true; }
  else for (int r = i * LC_ROWS; r < (i + 1) * LC_ROWS; r++) for (int c = 0; c < AMC; c++, o += 8) {
    uint32_t n = amN[r][c]; uint16_t v[4] = {0, 0, 0, 0};
    if (n) { any = true; v[0] = (uint16_t)min(n, (uint32_t)65535); v[1] = (uint16_t)lroundf(amSum[r][c] / n * 1000); v[2] = amMn[r][c]; v[3] = amMx[r][c]; }
    memcpy(o, v, 8);
  }
  if (!any) return 0;
  logBuf[0] = LC_MAGIC; logBuf[1] = LC_VER; logBuf[2] = (uint8_t)i; logBuf[3] = 0; memcpy(logBuf + 4, &logGen, 2); memcpy(logBuf + 6, &amTop, 2); memcpy(logBuf + 8, &logKey, 4);
  size_t n = o - logBuf; uint32_t crc = logCrc(logBuf, n); memcpy(o, &crc, 4); return n + 4;
}
static void logUnpack(int i, size_t len, uint16_t top) {         // logBuf into the log (the RAM side is empty); anything that does not fit is left out
  size_t n = LC_HD + (i == LC_N - 1 ? sizeof logB : (size_t)LC_ROWS * AMC * 8); uint32_t crc, key; uint16_t gen, tp;
  if (len != n + 4) return;
  memcpy(&crc, logBuf + n, 4); memcpy(&gen, logBuf + 4, 2); memcpy(&tp, logBuf + 6, 2); memcpy(&key, logBuf + 8, 4);
  if (logBuf[0] != LC_MAGIC || logBuf[1] != LC_VER || logBuf[2] != i || crc != logCrc(logBuf, n) || gen != logGen || ((key ^ logKey) & ~(LK_DSL | LK_DSLK))) return;
  const uint8_t* o = logBuf + LC_HD;
  if (i == LC_N - 1) { memcpy(logB, o, sizeof logB); return; }
  if (tp != top) return;
  for (int r = i * LC_ROWS; r < (i + 1) * LC_ROWS; r++) for (int c = 0; c < AMC; c++, o += 8) { uint16_t v[4]; memcpy(v, o, 8); amN[r][c] = v[0]; amSum[r][c] = v[0] * (v[1] / 1000.0f); amMn[r][c] = v[2]; amMx[r][c] = v[3]; }
}
static void logLoad() {                                          // after logRamClear(): the saved log, with its own rpm rows
  logKey = 0; logGen = (uint16_t)random(1, 65535); logHdr = true; logDirty = logPass = 0; logNow = logFail = false; logWait = true; logLinkAt = logDiffAt = 0;
  Preferences p; if (!p.begin("afrlog", true)) return;           // (nothing saved yet)
  LogHead h;
  if (p.isKey("h") && p.getBytes("h", &h, sizeof h) == sizeof h && h.mg == LC_MAGIC && h.ver == LC_VER && h.crc == logCrc((const uint8_t*)&h, sizeof h - 4) && (h.key & LK_SET) && h.top >= 3000 && h.top <= 20000) {
    logKey = h.key; logGen = h.gen;
    for (int i = 0; i < LC_N; i++) { char k[3]; logName(i, k); if (p.isKey(k)) logUnpack(i, p.getBytes(k, logBuf, sizeof logBuf), h.top); }
    afrRows(h.top); logHdr = false;
  }
  p.end();
}
static bool logPut(Preferences& p, const char* k, const void* d, size_t n) { if (p.putBytes(k, d, n) == n) return true; if (p.isKey(k)) p.remove(k); return p.putBytes(k, d, n) == n; }     // no room: the old copy goes, one more try
static void logSaveTick() {                                      // every loop() pass: at most one write to the flash; the header always goes first
  if (demoMode) return;                                          // the simulated car is never saved
  if (!logPass) {
    if (!logDirty) { logNow = false; return; }
    if (!logNow && millis() - logDirtyAt < LOG_SAVE_MS) return;
    logPass = logDirty; logDirty = 0; logFast = logNow; logNow = logBad = false;
  }
  if (logNow) logFast = true;
  static uint32_t putAt = 0; if (!logFast && millis() - putAt < 300) return;                             // v1.5.5: the save that runs by itself: one block every 0.3 s
  putAt = millis(); Preferences p; bool ok = p.begin("afrlog", false);
  if (!ok || logHdr) {
    if (ok) { logHdr = false; LogHead h = {LC_MAGIC, LC_VER, logGen, logKey, amTop, 0, 0}; h.crc = logCrc((const uint8_t*)&h, sizeof h - 4); ok = logPut(p, "h", &h, sizeof h); if (!ok) logHdr = true; }
    if (!ok) { logMark(logPass); logPass = 0; logFail = true; }  // tried again in 90 s
  } else {
    int i = 0; while (!(logPass >> i & 1)) i++;
    logPass &= (uint8_t)~(1 << i); char k[3]; logName(i, k); size_t n = logPack(i);
    if (n ? !logPut(p, k, logBuf, n) : p.isKey(k) && !p.remove(k)) { logMark((uint8_t)(1 << i)); logBad = true; }
    if (!logPass) logFail = logBad;
  }
  p.end();
}
static void logSaveNow() { if (!demoMode) logNow = true; }       // the next loop() passes write what has changed
static void logFlush() { logSaveNow(); for (int i = 0; i < 16 && (logPass || logNow); i++) logSaveTick(); }                       // the same, finished on return (before DEMO, before a restart)
static void logClear() {                                         // the CLEAR button, or another vehicle: gone from the RAM and (not in DEMO) from the flash
  logRamClear(); if (demoMode) return;
  logGen++; logHdr = true; logMark((1 << LC_N) - 1); logSaveNow();
}
static bool logVehicleCheck() {                                  // true = the log belongs to the vehicle on the gauge (another one: it is cleared first); false = not known yet: the log stays as it is and nothing is added
  if (demoMode) return true;
  if (linkMode > 1) return false;                                // the YAMAHA bench modes have no vehicle
  uint32_t now = millis(); if (linkState != 2) logLinkAt = 0; else if (!logLinkAt) logLinkAt = now | 1;
  bool kn = ecuDieselKnown, dsl = ecuDiesel; if (!ecuDieselKnown) kn = false;                                                    // (the OBD task resets "known" first)
  uint32_t k = LK_SET | (uint8_t)(effModel() + 1) | (vehBike() ? LK_BIKE : 0) | (linkMode == 1 ? LK_KL : 0) | (kn ? LK_DSLK | (dsl ? LK_DSL : 0) : 0) | (vehDiesel() ? 0 : (uint32_t)fuelSel << 12);
  afrAxes();                                                     // (moves the rows of an empty map only)
  if (!logKey) { logKey = k; logHdr = true; }
  uint32_t d = k ^ logKey; if (!(k & LK_DSLK) || !(logKey & LK_DSLK)) d &= ~(LK_DSL | LK_DSLK);                                  // petrol / diesel counts once the car has said it, both times
  if ((k | logKey) & LK_DSL) d &= ~LK_FUEL;                       // v1.5.5: the fuel says nothing about a diesel
  bool rows = (effModel() >= 0 || kn) && afrTop() != amTop;      // the same vehicle on another redline
  if (!d && !rows) { logDiffAt = 0; if (kn && !(logKey & LK_DSLK)) { logKey = k; logHdr = true; } return true; }
  if (logWait && !(linkState == 2 && (linkMode == 1 || vehModel >= 0 || (int32_t)(now - logLinkAt) > 20000))) return false;      // (signed: "| 1" may be 1 ms ahead of now; it wiped the log at once on every 2nd ms) a guess: wait for the VIN, or 20 s on a car that gives none
  if ((d & LK_FUEL) && now - fuelAt < 5000) return false;        // v1.5.5: the chip steps through the fuels: only a choice that stands for 5 s starts a new log
  if (d == LK_DSL) { if (!logDiffAt) logDiffAt = now | 1; if ((int32_t)(now - logDiffAt) < 3000) return false; }                 // (signed, as above) a car whose PID 01 and 51 disagree must not wipe its log again and again
  logWait = false; logDiffAt = 0; logClear(); logKey = k; afrAxes(); return true;
}
static void logVehicleChanged(bool guess) {                      // the vehicle / link mode was set. guess: the VIN or the link will tell what it is
  if (demoMode) { logRamClear(); return; }                       // (the saved log is looked at again when DEMO ends)
  logWait = guess; if (guess) logLinkAt = 0;
  logVehicleCheck();
}
static void logStep() {
  bool own = logVehicleCheck(), ok; float rpm = getVal(0x0C, ok); if (!own || !ok || rpm < 400) return;
  int b = logBin(rpm);
  static uint32_t seenAt = 0; float a; uint32_t at; uint8_t kd = afrRead(a, at); bool fresh = (kd == AK_MEAS || kd == AK_O2) && at != seenAt;       // v1.5.3: a reading counts once, however long it stays; the ECU's target (CMD) is not a reading
  if (fresh) seenAt = at;
  if (fresh && afrRec && !vehDiesel()) {
    bool o1; float t = getVal(0x11, o1);
    if (o1 && a * afrEq() > 6 && a * afrEq() < 25) {
      afrAxes(); int r = (int)(axPos(amYs, AMR, rpm) + 0.5f), c = (int)(axPos(AXS, AMC, t) + 0.5f); uint16_t ac = (uint16_t)lroundf(a * 100);
      if (!amN[r][c]) amMn[r][c] = amMx[r][c] = ac; else { if (ac < amMn[r][c]) amMn[r][c] = ac; if (ac > amMx[r][c]) amMx[r][c] = ac; }
      amN[r][c]++; amSum[r][c] += a; if (!demoMode) logMark((uint8_t)(1 << (r / LC_ROWS)));
    }
  }
  for (int k = 0; k < 2; k++) { bool o = fresh; float v = k ? a : metricVal(M_CRP, o); if (!o) continue; LogBin& L = logB[k][b]; L.n++; L.sum += v; L.mn = fminf(L.mn, v); L.mx = fmaxf(L.mx, v); if (!demoMode) logMark(1 << (LC_N - 1)); }
}

// ---- petrol AFR LOG page: the app's heat map; v1.5.4: 7 rpm rows a page (3 pages) in big cells with the AFR in them ----
static const int AF_GX = 37, AF_CW = 21, AF_GY = 82, AF_RP = 16, AF_ROWS = 7, AF_PGS = (AMR + AF_ROWS - 1) / AF_ROWS;  // grid origin and cell pitch (a cell is 20 x 15 px with 1 px between), rows a page
static const int AF_PX = 216, AF_PW = 36;                                                                              // the page chip on the top line, left of REC
static uint8_t afrPg = 0; static uint32_t afrPgAt = 0;                                                                 // the page on screen; when its chip was tapped (0 = not lately): for 15 s the page stays, else it follows the engine
static int afrPgRows() { return min(AF_ROWS, AMR - afrPg * AF_ROWS); }
static int8_t afrSelR = -1, afrSelC = -1; static uint32_t afrSelAt = 0;                                                // a cell picked by a tap or a drag: its numbers show for 5 s
static const float AF_ST[8][4] = {{10.5f, 210, 40, 60}, {11.5f, 225, 70, 55}, {12.8f, 215, 150, 40}, {14.0f, 70, 190, 110}, {14.7f, 40, 175, 120}, {15.6f, 40, 130, 200}, {16.5f, 70, 90, 220}, {18.0f, 110, 70, 210}};
static void afrRgb(float v, int* o) {                            // v: petrol scale (AFR x afrEq()); the app's colour scale: rich (red) ... 14.7 (green) ... lean (violet)
  if (v <= AF_ST[0][0]) { for (int j = 0; j < 3; j++) o[j] = (int)AF_ST[0][j + 1]; return; }
  for (int i = 1; i < 8; i++) if (v <= AF_ST[i][0]) {
    float k = (v - AF_ST[i - 1][0]) / (AF_ST[i][0] - AF_ST[i - 1][0]);
    for (int j = 0; j < 3; j++) o[j] = (int)lroundf(AF_ST[i - 1][j + 1] + (AF_ST[i][j + 1] - AF_ST[i - 1][j + 1]) * k);
    return;
  }
  for (int j = 0; j < 3; j++) o[j] = (int)AF_ST[7][j + 1];
}
static uint16_t afrCellCol(int r, int c, bool& dark) {           // a cell: the colour of its average, the more samples the more solid (as on the app); empty = a dark chip of the theme. dark: the colour is bright, its number is written dark
  int e[3] = {(TA.panel2.r + TA.line.r + 1) / 2, (TA.panel2.g + TA.line.g + 1) / 2, (TA.panel2.b + TA.line.b + 1) / 2};
  uint32_t n = amN[r][c]; dark = false; if (!n) return C((uint8_t)e[0], (uint8_t)e[1], (uint8_t)e[2]);
  float k = fminf(1.0f, 0.45f + n / 10.0f); int a[3]; afrRgb(amSum[r][c] / n * afrEq(), a);      // (coloured by lambda: green sits at the chosen fuel's ratio)
  for (int j = 0; j < 3; j++) a[j] = (int)lroundf(e[j] + (a[j] - e[j]) * k);
  dark = a[0] * 299 + a[1] * 587 + a[2] * 114 > 105000;
  return C((uint8_t)a[0], (uint8_t)a[1], (uint8_t)a[2]);
}
static void afrFrame(int r, int c, uint16_t col) {               // a frame in the gaps around a cell of the page on screen
  r -= afrPg * AF_ROWS; if (r < 0 || r >= AF_ROWS) return;
  int x = AF_GX + c * AF_CW, y = AF_GY + r * AF_RP;
  fr(x - 1, y - 1, AF_CW + 1, 1, col); fr(x - 1, y + AF_RP - 1, AF_CW + 1, 1, col); fr(x - 1, y - 1, 1, AF_RP + 1, col); fr(x + AF_CW - 1, y - 1, 1, AF_RP + 1, col);
}
static void afrRowLab(char* b, size_t n, int v) {                // 800, 1.4K, 4.25K, 11.5K
  if (v < 1000) snprintf(b, n, "%d", v); else if (v % 1000 == 0) snprintf(b, n, "%dK", v / 1000);
  else if (v % 100 == 0) snprintf(b, n, "%d.%dK", v / 1000, (v % 1000) / 100); else snprintf(b, n, "%d.%02dK", v / 1000, (v % 1000) / 10);
}
static void afrMap(bool rok, float rpm) {
  afrAxes(); tile(9, 56, 302, 141);
  const uint16_t MAG = C(255, 63, 210), WHT = 0xFFFF;
  bool ot, oa; uint8_t kd = AK_NO; float tps = getVal(0x11, ot), afr = shownVal(M_AFR, metricVal(M_AFR, oa, &kd)); bool live = rok && rpm >= 400 && ot;
  float fr_ = live ? axPos(amYs, AMR, rpm) : 0, fc_ = live ? axPos(AXS, AMC, tps) : 0; int lr = live ? (int)(fr_ + 0.5f) : -1, lc = live ? (int)(fc_ + 0.5f) : -1;
  bool sel = afrSelR >= 0 && (uint32_t)(millis() - afrSelAt) < 5000;
  if (!bandY0) {                                                 // once per frame: the page follows the rpm (it turns when the engine is well inside the next page's rows), not while a picked cell shows or for 15 s after a tap on the page chip
    if (afrPgAt && (int32_t)(millis() - afrPgAt) >= 15000) afrPgAt = 0;
    if (live && !sel && !afrPgAt && (fr_ < afrPg * AF_ROWS - 0.75f || fr_ > afrPg * AF_ROWS + AF_ROWS - 0.25f)) afrPg = (uint8_t)(lr / AF_ROWS);
  }
  char b[56], u[12], v1[12], v2[12], v3[12];
  // the line on top: the cell picked by a tap, or the live position; and the REC switch
  if (sel) {
    uint32_t n = amN[afrSelR][afrSelC]; afrRowLab(u, sizeof u, amYs[afrSelR]); int l = snprintf(b, sizeof b, "%s  %d%%  ", u, AXS[afrSelC]);
    if (n) { fmtv(v1, sizeof v1, amSum[afrSelR][afrSelC] / n, 2); fmtv(v2, sizeof v2, amMn[afrSelR][afrSelC] / 100.0f, 1); fmtv(v3, sizeof v3, amMx[afrSelR][afrSelC] / 100.0f, 1); snprintf(b + l, sizeof b - l, "AFR %s (%s-%s) x%lu", v1, v2, v3, (unsigned long)n); }
    else snprintf(b + l, sizeof b - l, "--");
    txt(F_LS, b, 18, 68, T.accL);
  } else {
    char t[12]; if (rok) fmtThou(t, sizeof t, (int)rpm); else strcpy(t, "--");
    char w[8]; if (ot) snprintf(w, sizeof w, "%d%%", (int)lroundf(tps)); else strcpy(w, "--");
    snprintf(b, sizeof b, "%s rpm  TPS %s", t, w); txt(F_US, b, 18, 68, T.text);
    if (live && oa) { fmtv(v1, sizeof v1, afr, 1); snprintf(b, sizeof b, kd == AK_CMD ? "CMD %s" : "AFR %s", v1); txt(F_US, b, AF_PX - 5, 68, afr * afrEq() >= 14.2f && afr * afrEq() <= 15.2f ? T.good : T.text, AL_R); }
  }
  rr(AF_PX, 58, AF_PW, 13, 6, T.panel, T.line); snprintf(b, sizeof b, "%d/%d", afrPg + 1, AF_PGS); txt(F_US, b, AF_PX + AF_PW / 2, 68, T.text, AL_C);
  { bool on = afrRec; rr(256, 58, 47, 13, 6, on ? T.panel : T.dark, on ? T.hot : T.line);
    if (on) disc(264, 64, 2.6f, T.hot); else { disc(264, 64, 2.6f, T.dim); disc(264, 64, 1.2f, T.dark); }
    txt(F_LS, "REC", 271, 67, on ? T.text : T.dim); }
  // the column heads (throttle %), the live one in magenta
  if (!offText(F_LS, 79)) for (int c = 0; c < AMC; c++) { snprintf(b, sizeof b, "%d", AXS[c]); txt(F_LS, b, AF_GX + c * AF_CW + 10, 79, c == lc ? MAG : T.dim, AL_C); }
  if (logFail) txt(F_LS, "NOSAVE", 11, 79, T.warn);               // v1.5.2: the flash store refused the last save
  // the grid: the rpm rows of this page; the live row's head in magenta
  for (int i = 0; i < afrPgRows(); i++) {
    int r = afrPg * AF_ROWS + i, y = AF_GY + i * AF_RP; if (offBand(y - 1, y + AF_RP + 3)) continue;
    afrRowLab(u, sizeof u, amYs[r]); txt(F_LS, u, AF_GX - 3, y + 11, r == lr ? MAG : T.dim, AL_R);
    for (int c = 0; c < AMC; c++) {
      int x = AF_GX + c * AF_CW; bool dk; uint16_t col = afrCellCol(r, c, dk); fr(x, y, AF_CW - 1, AF_RP - 1, col); if (!amN[r][c]) continue;
      float a = amSum[r][c] / amN[r][c]; fmtv(b, sizeof b, a, 1); txt(a < 19.95f ? F_US : F_LM, b, x + 10, y + 12, dk ? T.bg : WHT, AL_C);
    }
  }
  if (live) afrFrame(lr, lc, WHT);
  if (sel) afrFrame(afrSelR, afrSelC, T.accL);
}
static void drawLog() {
  bool dsl = vehDiesel(); int k = logKind; const LogBin* L = logB[k]; int rows = dsl && !vehBike() ? 6 : 8, dec = k == 0 ? 2 : 1; bool ok; float rpm = getVal(0x0C, ok);
  int cur = ok && rpm >= 400 ? logBin(rpm) : -1;
  topBar(ok ? rpm : 0); modeChips(DATA_MODES, 4, 2 + k); chipId(S_RESET, 255, 32, 56, 20, false);
  if (k == 1 && !dsl) { afrMap(ok, rpm); tabBar(1); return; }        // petrol AFR: the map, rpm rows x throttle columns; diesel AFR and every CRP log: table per rpm row
  tile(9, 56, 302, 141);
  lab(S_RPM, LB_TILE, 18, tby(68), T.dim); lab(S_AVG, LB_TILE, 138, tby(68), T.dim, AL_R); lab(S_LOGMIN, LB_TILE, 200, tby(68), T.dim, AL_R); lab(S_GMAX, LB_TILE, 262, tby(68), T.dim, AL_R);
  if (logFail) txt(F_LS, "NOSAVE", 305, 68, T.warn, AL_R);
  hl(15, 73, 290, T.sep);
  uint32_t nmax = 1; for (int i = 0; i < rows; i++) nmax = max(nmax, L[i].n);
  for (int i = 0; i < rows; i++) {
    int y = 75 + i * 15; uint32_t n = L[i].n; char b[16], lb[8]; if (offBand(y, y + 15)) continue;
    if (i == cur) rr(12, y, 296, 14, 5, T.panel2, T.acc);
    if (i == LOGN - 1) snprintf(lb, sizeof lb, "%dK+", i * logW() / 1000); else snprintf(lb, sizeof lb, "%d-%dK", i * logW() / 1000, (i + 1) * logW() / 1000);
    txt(F_US, lb, 18, y + 11, i == cur ? T.accL : T.text);
    uint16_t col = n ? T.text : T.dim;
    if (n) fmtv(b, sizeof b, L[i].sum / n, dec); else strcpy(b, "--"); txt(F_US, b, 138, y + 11, col, AL_R);
    if (n) fmtv(b, sizeof b, L[i].mn, dec); else strcpy(b, "--"); txt(F_US, b, 200, y + 11, col, AL_R);
    if (n) fmtv(b, sizeof b, L[i].mx, dec); else strcpy(b, "--"); txt(F_US, b, 262, y + 11, col, AL_R);
    rr(272, y + 5, 32, 4, 1, T.dark); int w = (int)lroundf(32.0f * n / nmax); if (w >= 2) rr(272, y + 5, w, 4, 1, T.acc);
  }
  tabBar(1);
}
static void tapLog(int x, int y, bool first) {
  bool amap = logKind == 1 && !vehDiesel();
  if (!first && !amap) return;
  if (amap && hit(x, y, AF_GX - 1, AF_GY - 1, AMC * AF_CW + 1, afrPgRows() * AF_RP + 1)) {          // a tap or a drag on the map picks a cell (its numbers show on top for a few seconds)
    afrSelR = (int8_t)(afrPg * AF_ROWS + constrain((y - AF_GY) / AF_RP, 0, afrPgRows() - 1)); afrSelC = (int8_t)constrain((x - AF_GX) / AF_CW, 0, AMC - 1); afrSelAt = millis(); return;
  }
  if (!first) return;
  if (amap && hit(x, y, 252, 54, 56, 19)) { afrRec = !afrRec; saveSoon(); logSaveNow(); return; }         // REC on / off (the map only; the rpm tables keep logging)
  if (amap && hit(x, y, AF_PX, 54, AF_PW, 25)) { afrPg = (uint8_t)((afrPg + 1) % AF_PGS); afrPgAt = millis() | 1; afrSelR = -1; return; }      // the next page of rpm rows
  if (tabTap(x, y, PG_LOG)) return;
  int m = modeTap(DATA_MODES, 4, x, y);
  if (m == 0) nav(PG_DATA); else if (m == 1) nav(PG_ALL);
  else if (m == 2 || m == 3) logKind = (uint8_t)(m - 2);
  else if (hit(x, y, 255, 32, 56, 20)) logClear();
}

// ---------- Jet Honda APP sync: live values and the AFR / CRP log tables ----------
static void mP16(uint8_t* b, int o, float v) { int i = (int)lroundf(v); if (i < 0) i = 0; if (i > 65535) i = 65535; b[o] = (uint8_t)i; b[o + 1] = (uint8_t)(i >> 8); }
static void mS16(uint8_t* b, int o, float v) { int i = (int)lroundf(v); if (i < -32768) i = -32768; if (i > 32767) i = 32767; b[o] = (uint8_t)(i & 255); b[o + 1] = (uint8_t)((i >> 8) & 255); }
static void mP32(uint8_t* b, int o, uint32_t v) { for (int k = 0; k < 4; k++) b[o + k] = (uint8_t)(v >> (8 * k)); }
static void mS32(uint8_t* b, int o, float v) { float r = roundf(v); int32_t i = r > 2147483000.0f ? 2147483000 : r < -2147483000.0f ? -2147483000 : (int32_t)r; mP32(b, o, (uint32_t)i); }
static const uint32_t MFB_NODATA = 0x80000000u;                         // PIDS / CODES: "no value" in a signed 32-bit field
static void mfbPeaks(uint8_t* b, int& m, const Peaks& p) {              // 50 bytes: rpm, speed x10, coolant x10, oil x10, load x10, intake x10, min / max battery x100, best 0-100 s x100, then 8 times (s)
  mP16(b, m, p.rpm); mP16(b, m + 2, p.spd * 10); mS16(b, m + 4, p.cool * 10); mS16(b, m + 6, p.oil * 10); mP16(b, m + 8, p.load * 10); mS16(b, m + 10, p.intake * 10);
  mP16(b, m + 12, p.minB * 100); mP16(b, m + 14, p.maxB * 100); mP16(b, m + 16, p.best * 100); m += 18;
  const uint32_t t[8] = {p.tr, p.ts, p.tc, p.to, p.tl, p.ti, p.tmin, p.tmax}; for (int i = 0; i < 8; i++) { mP32(b, m, t[i]); m += 4; }
}
static void mfbStr(uint8_t* b, int& m, const char* s, int mx) { int L = (int)strlen(s); if (L > mx) L = mx; b[m++] = (uint8_t)L; memcpy(b + m, s, L); m += L; }
static const uint8_t FZM[12] = {MI_RPM, MI_SPEED, MI_COOL, MI_LOAD, MI_STFT, MI_LTFT, MI_MAP, MI_INTAKE, MI_THR, MI_MAF, MI_TIMING, MI_BATT};      // the freeze frame tiles, and their order in the CODES frame
static uint8_t mfbO[256];                                                // reply buffer of the bigger answers (one user at a time: mfbMx)

static void mfbSync(uint8_t type, const uint8_t* p, uint16_t n) {
  bool ok;
  if (type == MFB_SENSORS) {                                          // the app's gauge sensor block: AFR, oil temperature, O2 volts, CRP volts. No GPS and no gear on this gauge (flags stay 0)
    uint8_t o[21]; memset(o, 0, sizeof o); uint8_t f = 0;
    float a = metricVal(M_AFR, ok); if (ok) { mP16(o, 0, a * 100); f |= 1; }
    float e = getVal(0x5C, ok); if (ok) { o[14] = (uint8_t)constrain((int)lroundf(e) + 40, 0, 255); f |= 4; }
    float v = getVal(0x14, ok); if (!ok) v = getVal(0x15, ok); if (ok) { o[15] = (uint8_t)constrain((int)lroundf(v * 100), 0, 255); f |= 8; }
    float c = metricVal(M_CRP, ok); if (ok && (crpHave() || demoMode)) { mP16(o, 18, c * 1000); f |= 16; }
    o[17] = f; mfbReply(type, 0, o, sizeof o); return;
  }
  if (type == MFB_LIVE) {                                             // every live reading; flags say which of them are valid
    uint8_t o[48]; memset(o, 0, sizeof o); uint16_t f = 0; float v;
    o[0] = 1; o[1] = linkMode == 1 ? 1 : 0;
    o[2] = (uint8_t)((linkState == 2 ? 1 : 0) | (demoMode ? 2 : 0) | (vehDiesel() ? 4 : 0) | (vehHybrid() ? 8 : 0) | (vehBike() ? 16 : 0) | (mil ? 32 : 0));
    v = getVal(0x0C, ok); if (ok) { mP16(o, 6, v); f |= 1 << 0; }
    v = getVal(0x0D, ok); if (ok) { mP16(o, 8, v * 10); f |= 1 << 1; }
    v = getVal(0x11, ok); if (ok) { mP16(o, 10, v * 10); f |= 1 << 2; }
    v = getVal(0x0B, ok); if (ok) { mP16(o, 12, v * 10); f |= 1 << 3; }
    v = getVal(0x05, ok); if (ok) { mS16(o, 14, v * 10); f |= 1 << 4; }
    v = getVal(0x0F, ok); if (ok) { mS16(o, 16, v * 10); f |= 1 << 5; }
    v = getVal(0x42, ok); if (ok) { mP16(o, 18, v * 100); f |= 1 << 6; }
    v = getVal(0x0E, ok); if (ok) { mS16(o, 20, v * 10); f |= 1 << 7; }
    v = getVal(0xF1, ok); if (ok) { mP16(o, 22, v * 100); f |= 1 << 8; }
    v = metricVal(M_AFR, ok); if (ok) { mP16(o, 24, v * 100); f |= 1 << 9; }
    v = metricVal(M_LAMBDA, ok); if (ok) { mP16(o, 26, v * 1000); f |= 1 << 10; }
    { bool o1, o2; float mp = crpMPa(o1), cv = metricVal(M_CRP, o2); if (o1 && o2) { mP16(o, 28, mp * 10); mP16(o, 30, cv * 1000); f |= 1 << 11; } }
    v = metricVal(M_BOOST, ok); if (ok) { mS16(o, 32, v * 10); f |= 1 << 12; }
    v = metricVal(M_FUELRATE, ok); if (ok) { mP16(o, 34, v * 100); f |= 1 << 13; }
    v = getVal(0x5C, ok); if (ok) { mS16(o, 36, v * 10); f |= 1 << 14; }
    v = getVal(0x04, ok); if (ok) { mP16(o, 38, v * 10); f |= 1 << 15; }
    o[4] = (uint8_t)(f & 255); o[5] = (uint8_t)(f >> 8);
    mP32(o, 40, (uint32_t)lroundf(fmaxf(tDist, 0) * 1000)); mP32(o, 44, (uint32_t)lroundf(fmaxf(tSec, 0)));
    mfbReply(type, 0, o, sizeof o); return;
  }
  if (type == MFB_PIDS) {                                             // every PID the gauge reads (the ALL PIDS page): page p[0] (default 0), 40 per page. id u8, value x100 s32 (0x80000000 = no data)
    uint8_t pg = n >= 1 ? p[0] : 0; uint8_t ids[NPID + 1]; int tot = 0;
    for (int i = 0; i < NPID; i++) if (demoMode || psup[PIDS[i].id]) ids[tot++] = PIDS[i].id;
    if (demoMode || psup[0xF1]) ids[tot++] = 0xF1;                      // the injector pulse (K-line dash tile) is a gauge-only reading, it has no row in PIDS[]
    int pages = tot ? (tot + 39) / 40 : 1;
    if (pg >= pages) { mfbReply(type, 2); return; }
    int a = pg * 40, c = min(40, tot - a); if (c < 0) c = 0; int m = 4;
    mfbO[0] = pg; mfbO[1] = (uint8_t)pages; mfbO[2] = (uint8_t)c; mfbO[3] = (uint8_t)tot;
    for (int k = 0; k < c; k++) {
      uint8_t id = ids[a + k]; float v = getVal(id == 0x0D ? V_SPD0 : id, ok); mfbO[m] = id;
      if (ok) mS32(mfbO, m + 1, v * 100); else mP32(mfbO, m + 1, MFB_NODATA);
      m += 5;
    }
    mfbReply(type, 0, mfbO, (uint16_t)m); return;
  }
  if (type == MFB_TRIP) {                                             // the TRIP and PEAKS pages
    uint8_t* o = mfbO; int m = 0; int nm = nMin > NMIN ? NMIN : nMin;
    float rk = rangeKm(); float avg = tripAvgL100();
    o[0] = 1; o[1] = (uint8_t)((tEst ? 1 : 0) | (rk >= 0 ? 2 : 0) | (unitL100 ? 4 : 0)); o[2] = (uint8_t)constrain(tankL, 0, 255); o[3] = (uint8_t)nm;
    mP32(o, 4, (uint32_t)lroundf(fmaxf(tDist, 0) * 1000)); mP32(o, 8, (uint32_t)lroundf(fmaxf(tSec, 0))); mP32(o, 12, (uint32_t)lroundf(fmaxf(tFuel, 0) * 1000));
    mP16(o, 16, tNow * 100); mP16(o, 18, tNowKmL * 100); mP16(o, 20, avg * 100); if (rk >= 0) mP16(o, 22, rk); else { o[22] = 0xFF; o[23] = 0xFF; }
    m = 24;
    for (int i = 0; i < nm; i++) { mP16(o, m, minFuel[i] * 1000); mP16(o, m + 2, minDist[i] * 1000); m += 4; }        // per minute (oldest first): fuel in ml, distance in m
    mfbPeaks(o, m, pkD); mfbPeaks(o, m, pkA);                         // this drive, then all time
    mfbReply(type, 0, o, (uint16_t)m); return;
  }
  if (type == MFB_INFO) {                                             // link, settings, the six dash tiles, vehicle, ECU info, readiness monitors
    uint8_t* o = mfbO; int m = 0; char b[32]; int em = effModel();
    o[0] = 1; o[1] = linkMode == 1 ? 1 : 0; o[2] = (uint8_t)((linkState == 2 ? 1 : 0) | (demoMode ? 2 : 0) | (vehDiesel() ? 4 : 0) | (vehHybrid() ? 8 : 0) | (vehBike() ? 16 : 0) | (mil ? 32 : 0) | (appConn ? 64 : 0) | (monValid ? 128 : 0));
    o[3] = (uint8_t)protoNum; o[4] = (uint8_t)constrain((int)dtcCount, 0, 255); o[5] = (uint8_t)codeState;
    mP16(o, 6, em >= 0 ? em : 65535); mP16(o, 8, shiftRpm); o[10] = (uint8_t)constrain(tankL, 0, 255); o[11] = (uint8_t)constrain(fuelCal, 0, 255); o[12] = (uint8_t)constrain(bright, 0, 255); o[13] = 0;     // v1.5.0: the theme byte stays for the app, always 0 (black-blue)
    o[14] = (uint8_t)((thai ? 1 : 0) | (warnOn ? 2 : 0) | (parkOn ? 4 : 0) | (colorful ? 8 : 0) | (invScreen ? 16 : 0) | (flipScr ? 32 : 0) | (unitL100 ? 64 : 0) | (appBleOn ? 128 : 0));
    o[15] = (uint8_t)dashSel();                                      // 0 speed, 1 CRP volts / trip km, 2 AFR
    for (int i = 0; i < 6; i++) o[16 + i] = slots[i];
    mP32(o, 22, monRaw); uint8_t kn = klIdN > 10 ? 10 : klIdN; o[26] = kn; memset(o + 27, 0, 10); memcpy(o + 27, klId, kn); m = 37;
    mfbStr(o, m, FW_VERSION, 12); carName(b, sizeof b); mfbStr(o, m, b, 27); mfbStr(o, m, vinBuf, 17); mfbStr(o, m, ecuName, 23); mfbStr(o, m, calId, 19);
    mfbReply(type, 0, o, (uint16_t)m); return;
  }
  if (type == MFB_CODES) {                                            // the CODES and FREEZE pages
    uint8_t* o = mfbO; int cn = codeCount < 0 ? 0 : codeCount > 24 ? 24 : codeCount, m = 4;
    o[0] = 1; o[1] = (uint8_t)codeState; o[2] = (uint8_t)cn; o[3] = mil ? 1 : 0;
    for (int i = 0; i < cn; i++) { memset(o + m, 0, 5); memcpy(o + m, codeList[i].code, strnlen(codeList[i].code, 5)); o[m + 5] = codeList[i].pend; m += 6; }
    o[m++] = (uint8_t)frzState; memset(o + m, 0, 5); memcpy(o + m, frzCode, strnlen(frzCode, 5)); m += 5;
    uint16_t vm = 0; for (int i = 0; i < 12; i++) if (frzState == 2 && frzOk[i]) vm |= (uint16_t)(1 << i);
    mP16(o, m, vm); m += 2;
    for (int i = 0; i < 12; i++) { if (vm & (1 << i)) mS32(o, m, frzVal[i] * MET[FZM[i]].mul * 100); else mP32(o, m, MFB_NODATA); m += 4; }
    mfbReply(type, 0, o, (uint16_t)m); return;
  }
  if (type == MFB_GRAPH) {                                            // payload: mode (0 = 60 s, 1 = 15 min), channel (rpm, speed, coolant, oil, intake, AFR, STFT, battery)
    if (n < 2 || p[0] > 1 || p[1] >= GC_N) { mfbReply(type, 2); return; }
    int md = p[0], ch = p[1], cnt = gCnt[md] > GN ? GN : gCnt[md], m = 8; uint8_t* o = mfbO;
    o[0] = (uint8_t)md; o[1] = (uint8_t)ch; o[2] = (uint8_t)cnt; o[3] = (uint8_t)gScale(ch); mP32(o, 4, gPush[md]);     // scale = the divisor of the values; the push counter moves with every new sample
    for (int i = 0; i < cnt; i++) { int16_t v = gH[ch][md][i]; o[m] = (uint8_t)(v & 255); o[m + 1] = (uint8_t)((v >> 8) & 255); m += 2; }                      // -32768 = no data
    mfbReply(type, 0, o, (uint16_t)m); return;
  }
  // LOG_GET: payload[0] = kind: 0 = AFR per rpm band, 1 = CRP volts per rpm band, 2 = AFR map (throttle rows x rpm columns)
  if (n < 1 || p[0] > 2) { mfbReply(type, 2); return; }
  uint8_t k = p[0];
  if (k == 2) {
    // The map is kept on the app's own rpm rows (not evenly spaced from 0); the app puts the middle of every column on its own grid, so each row goes into the column whose middle the app
    // maps back to that row (the answer is at most 100 rpm off; columns of 100 rpm where the app's rows are closer than 300 rpm). Columns above the last one with data are left out.
    // A throttle row of the answer = a throttle column of the map.
    afrAxes(); int gap = 9999; for (int r = 1; r < AMR; r++) gap = min(gap, (int)amYs[r] - (int)amYs[r - 1]);
    const int STEP = gap >= 300 ? 200 : 100; int cols = 1; uint8_t band[AMR];
    for (int r = 0; r < AMR; r++) {
      int b0 = amYs[r] / STEP, best = b0; float bd = 1e9f;
      for (int b = max(0, b0 - 1); b <= b0 + 1; b++) { float d = fabsf(axPos(amYs, AMR, b * STEP + STEP * 0.5f) - r); if (d < bd) { bd = d; best = b; } }
      band[r] = (uint8_t)best; bool any = false; for (int c = 0; c < AMC; c++) if (amN[r][c]) any = true; if (any && band[r] + 1 > cols) cols = band[r] + 1;
    }
    size_t sz = 4 + AMC + (size_t)AMC * cols * 4; uint8_t* o = (uint8_t*)calloc(sz, 1); if (!o) { mfbReply(type, 3); return; }
    o[0] = 2; o[1] = (uint8_t)AMC; o[2] = (uint8_t)cols; o[3] = (uint8_t)(STEP / 100);                                  // kind, rows, columns, rpm per column / 100
    for (int j = 0; j < AMC; j++) o[4 + j] = j ? (uint8_t)((AXS[j - 1] + AXS[j] + 1) / 2) : 0;                          // the throttle % each row starts at (the app takes the middle of the row)
    uint8_t* cell = o + 4 + AMC;
    for (int r = 0; r < AMR; r++) for (int j = 0; j < AMC; j++) {                                                      // count u16, average x100 u16
      uint32_t cn = amN[r][j]; if (!cn) continue;
      uint8_t* q = cell + (j * cols + band[r]) * 4; uint32_t pn = (uint32_t)q[0] | ((uint32_t)q[1] << 8), pa = (uint32_t)q[2] | ((uint32_t)q[3] << 8);
      float avg = amSum[r][j] / cn * 100;                                                                              // (two rows in one column: merged)
      if (pn) { avg = (pn * (float)pa + cn * avg) / (pn + cn); cn += pn; }
      mP16(q, 0, (float)(cn > 65535 ? 65535 : cn)); mP16(q, 2, avg);
    }
    mfbReply(type, 0, o, (uint16_t)sz); free(o); return;
  }
  uint8_t o[4 + LOGN * 8]; int m = 0;
  o[m++] = k; o[m++] = 1; o[m++] = (uint8_t)LOGN; o[m++] = (uint8_t)(logW() / 100);                                  // kind, rows, columns, rpm per column / 100
  const LogBin* L = logB[k == 0 ? 1 : 0];                                                                             // logB[0] = CRP volts, logB[1] = AFR
  for (int c = 0; c < LOGN; c++) {                                                                                    // count u16, average / min / max x100 u16
    uint32_t cn = L[c].n; mP16(o, m, (float)(cn > 65535 ? 65535 : cn));
    mP16(o, m + 2, cn ? L[c].sum / cn * 100 : 0); mP16(o, m + 4, cn ? L[c].mn * 100 : 0); mP16(o, m + 6, cn ? L[c].mx * 100 : 0); m += 8;
  }
  mfbReply(type, 0, o, (uint16_t)m);
}

// ---------- all PIDs ----------
static void pidRow(const Pid& p, float v, bool ok, char* b, size_t n, const char*& un) {        // the value and unit of a PID row; v1.4.5: the rail pressure (PID 23 / 59) in CRP volts
  if (!ok) { strcpy(b, "--"); un = ""; return; }
  if (p.id == 0x23 || p.id == 0x59) { fmtv(b, n, crpVoltsOfKpa(v), 2); un = "V"; return; }
  fmtv(b, n, v, p.dec); un = !strcmp(p.unit, "C") ? DEGC : p.unit;
}
static void allBuild() { allN = 0; for (int i = 0; i < NPID; i++) if (allMode || demoMode || psup[PIDS[i].id]) allIdx[allN++] = (uint8_t)i; }
static int allPages() { return max(1, (allN + ALL_ROWS - 1) / ALL_ROWS); }
static void drawAll() {
  int pages = allPages(); allPg = clampi(allPg, 0, pages - 1);
  topBar(rpmUi); modeChips(DATA_MODES, 2, 1);
  chipArrow(121, 32, 24, 20, -1, false);
  char pg[12]; snprintf(pg, sizeof pg, "%d/%d", allPg + 1, pages); txt(F_LM, pg, 170, 45, T.dim, AL_C);
  chipArrow(195, 32, 24, 20, 1, false);
  chipId(allMode ? S_ALLPID : S_LIVE, 227, 32, 84, 20, allMode);
  tile(9, 56, 302, 141);
  for (int r = 0; r < ALL_ROWS; r++) {
    int k = allPg * ALL_ROWS + r, y = 57 + r * 28; if (k >= allN || offBand(y, y + 28)) continue;
    const Pid& p = PIDS[allIdx[k]];
    char id[6]; snprintf(id, sizeof id, "%02X", p.id); txt(F_UM, id, 17, y + 17, T.accL);
    char nm[40]; fitText(nm, sizeof nm, p.name, F_US, 168); txt(F_US, nm, 42, y + 17, T.text);
    bool ok; float v = getVal(p.id == 0x0D ? V_SPD0 : p.id, ok); char b[16]; const char* un = "";      // (this list shows what the ECU sent)
    pidRow(p, v, ok, b, sizeof b, un);
    if (ok && (p.id == 0x03 || p.id == 0x51)) pidText(p.id, v, b, sizeof b);                      // a code: its name
    txtVU(F_NM, b, F_LS, un, 304, y + 17, ok ? T.text : T.dim, T.dim, AL_R);
    if (r < ALL_ROWS - 1) hl(15, y + 27, 290, T.sep);
  }
  tabBar(1);
}
static void tapAll(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_DATA)) return;
  int m = modeTap(DATA_MODES, 2, x, y);
  if (m == 0) { nav(PG_DATA); return; }
  if (hit(x, y, 121, 32, 24, 20)) { if (allPg > 0) allPg--; }
  else if (hit(x, y, 195, 32, 24, 20)) { if (allPg + 1 < allPages()) allPg++; }
  else if (hit(x, y, 227, 32, 84, 20)) { allMode = !allMode; allPg = 0; allBuild(); }
}

// ---------- graph ----------
struct GSer { int8_t ch; uint16_t col; float lo, hi; StrId lab; const char* unit; uint8_t dec; };
static const int CP_X = 36, CP_Y = 70, CP_W = 244, CP_H = 76;                         // plot area
static void gDefs(GSer* s, int& n) {
  uint16_t c1 = c565(TA.acc2), cy = T.accL;
  uint16_t k0 = c1, k1 = cy, k2 = T.warn, k3 = VIOLET;                       // series colours: the theme's blues, or one colour per reading
  if (colorful) {
    switch (gsel) {
      case 0: k0 = C(255, 160, 60); k1 = C(92, 210, 255); break;
      case 1: k0 = hueOf(0x05); k1 = hueOf(0x5C); k2 = hueOf(0x0F); break;
      case 2: k0 = hueOf(M_AFR); k1 = C(255, 122, 200); break;
      default: k0 = hueOf(0x42); break;
    }
  }
  switch (gsel) {
    case 0: n = 2; s[0] = GSer{GC_RPM, k0, 0, (float)(ringMaxK() * 1000), S_GRPM, "", 0}; s[1] = GSer{GC_SPD, k1, 0, 200, S_SPEED, "km/h", 0}; break;
    case 1: n = 3; s[0] = GSer{GC_COOL, colorful ? k0 : c1, 20, 140, S_COOLANT, DEGC, 0}; s[1] = GSer{GC_OIL, colorful ? k1 : k2, 20, 140, S_OIL, DEGC, 0}; s[2] = GSer{GC_INT, colorful ? k2 : k3, 20, 140, S_INTAKE, DEGC, 0}; break;
    case 2: n = 2; s[0] = GSer{GC_AFR, k0, 10 / afrEq(), 20 / afrEq(), S_AFR, "", 1}; s[1] = GSer{GC_STFT, k1, -25, 25, S_STFT, "%", 1}; break;
    default: n = 1; s[0] = GSer{GC_BATT, k0, 10, 16, S_BATT, "V", 1}; break;
  }
}
static int16_t gY[3][GN];
static bool gYAt(int k, int X, float x0f, float dxp, int cnt, int& y) {
  if (cnt < 1) return false;
  float t = (X - x0f) / dxp;
  if (t < -0.01f || t > cnt - 1 + 0.01f) return false;
  if (cnt == 1) { if (gY[k][0] < 0) return false; y = gY[k][0]; return true; }
  int i = (int)t; if (i > cnt - 2) i = cnt - 2; if (i < 0) i = 0;
  float f = t - i; int a = gY[k][i], b = gY[k][i + 1];
  if (a < 0 && b < 0) return false;
  if (a < 0) { y = b; return true; }
  if (b < 0) { y = a; return true; }
  y = (int)lroundf(a + (b - a) * f); return true;
}
static int gTh(const GSer* s, float v) { float f = (v - s[0].lo) / (s[0].hi - s[0].lo); return (CP_H - 1) - (int)lroundf(clampf(f, 0, 1) * (CP_H - 1)); }
static void chartRender(const GSer* s, int n) {
  int cnt = gCnt[gmode]; const float dxp = (CP_W - 1) / (float)(GN - 1), x0f = (CP_W - 1) - (cnt - 1) * dxp;
  for (int k = 0; k < n; k++) for (int j = 0; j < GN; j++) {
    int16_t raw = j < cnt ? gH[s[k].ch][gmode][j] : (int16_t)-32768;
    if (raw == -32768) { gY[k][j] = -1; continue; }
    float v = raw / gScale(s[k].ch), f = (v - s[k].lo) / (s[k].hi - s[k].lo);
    gY[k][j] = (int16_t)((CP_H - 1) - (int)lroundf(clampf(f, 0, 1) * (CP_H - 1)));
  }
  int thN = 0, thY[2]; uint16_t thC[2]; char thT[2][24]; thT[0][0] = thT[1][0] = 0;     // dashed limit lines
  if (gsel == 0) { thY[thN] = gTh(s, (float)shiftRpm); thC[thN++] = T.hot; }
  else if (gsel == 1) {
    thY[thN] = gTh(s, 100); thC[thN] = T.warn; snprintf(thT[thN], 24, "%s 100", EN[S_COOLANT]); thN++;
    thY[thN] = gTh(s, 120); thC[thN] = T.hot; snprintf(thT[thN], 24, "%s 120", EN[S_OIL]); thN++;
  }
  else if (gsel == 2) { thY[thN] = gTh(s, afrSt()); thC[thN++] = T.good; }
  else { thY[thN] = gTh(s, 12.0f); thC[thN++] = T.warn; }
  for (int r = 0; r <= 4; r++) hl(CP_X, CP_Y + r * (CP_H - 1) / 4, CP_W, T.grid);
  for (int t = 0; t < thN; t++) for (int x = 0; x < CP_W; x += 8) fr(CP_X + x, CP_Y + thY[t], min(5, CP_W - x), 1, thC[t]);
  if (CP_Y + CP_H <= bandY0 || CP_Y >= bandY1) return;
  for (int k = 0; k < n; k++) {
    int yn = 0; bool on = gYAt(k, 0, x0f, dxp, cnt, yn);                                 // (the right end of a column is the left end of the next one)
    for (int X = 0; X < CP_W; X++) {
      int ya = yn, yb; const bool was = on; on = gYAt(k, X + 1, x0f, dxp, cnt, yn);
      if (!was) continue;
      yb = on ? yn : ya;
      int lo = max(0, min(ya, yb)), hi = min(CP_H - 2, max(ya, yb));
      if (k == 0 && hi + 2 < CP_H) frA(CP_X + X, CP_Y + hi + 2, 1, CP_H - hi - 2, T.acc, 34);
      fr(CP_X + X, CP_Y + lo, 1, hi - lo + 2, s[k].col);
    }
  }
  for (int t = 0; t < thN; t++) if (thT[t][0]) txt(F_LS, thT[t], CP_X + CP_W - 6 - textW(F_LS, thT[t]), CP_Y + thY[t] - 3, thC[t]);
}
static void graphAxes(const GSer* s, int n) {
  if (offBand(64, 163)) return;
  rr(9, 64, 302, 99, 9, T.chartbg, T.line);
  chartRender(s, n);
  for (int r = 0; r <= 4; r++) {
    int y = CP_Y + r * (CP_H - 1) / 4; char b[12];
    float v = s[0].lo + (s[0].hi - s[0].lo) * (4 - r) / 4;
    if (gsel == 0) { if (v >= 1000 && ((int)v % 1000) == 0) snprintf(b, sizeof b, "%dK", (int)v / 1000); else if (v >= 1000) snprintf(b, sizeof b, "%.1fK", v / 1000); else snprintf(b, sizeof b, "%d", (int)v); }
    else snprintf(b, sizeof b, "%.*f", s[0].dec, v);
    txt(F_LS, b, CP_X - 5, y + 3, T.dim, AL_R);
    if (n >= 2 && gsel != 1) { float v2 = s[1].lo + (s[1].hi - s[1].lo) * (4 - r) / 4; snprintf(b, sizeof b, "%.*f", s[1].dec, v2); txt(F_LS, b, CP_X + CP_W + 5, y + 3, s[1].col, AL_L); }
  }
  static const char* const T60[5] = {"-60s", "-45", "-30", "-15", "now"}, *const T15[5] = {"-15m", "-11", "-8", "-4", "now"};
  for (int q = 0; q < 5; q++) txt(F_LS, gmode ? T15[q] : T60[q], CP_X + q * (CP_W - 1) / 4, 158, T.dim, q == 4 ? AL_R : (q == 0 ? AL_L : AL_C));
}
static void graphReadouts(const GSer* s, int n) {
  if (offBand(32, 62)) return;
  int pw = (302 - (n - 1) * 5) / n;
  for (int k = 0; k < n; k++) {
    int x = 9 + k * (pw + 5), y = 32, ch = s[k].ch;
    tile(x, y, pw, 30);
    disc(x + 9, y + 8, 2.4f, s[k].col);
    lab(s[k].lab, LB_TILE, x + 16, thai ? y + 13 : y + 11, T.dim);
    float mx = -1e9f; bool any = false;
    for (int j = 0; j < gCnt[gmode]; j++) { int16_t r = gH[ch][gmode][j]; if (r != -32768) { mx = fmaxf(mx, r / gScale(ch)); any = true; } }
    char v[16] = "--", m[16] = "--";
    if (gOk[ch]) { if (ch == GC_RPM) fmtThou(v, sizeof v, (int)gLast[ch]); else fmtv(v, sizeof v, gLast[ch], s[k].dec); }
    if (any) { if (ch == GC_RPM) fmtThou(m, sizeof m, (int)mx); else fmtv(m, sizeof m, mx, s[k].dec); }
    int mby = thai ? y + 13 : y + 11;
    if (pw >= 140) {
      int mw = textW(F_LS, m), xr = x + pw - 7;
      txt(F_LS, m, xr, mby, T.hot, AL_R);
      tri(xr - mw - 9, y + 10, xr - mw - 5, y + 10, xr - mw - 7, y + 5, T.hot);
      lab(S_GMAX, LB_TILE, xr - mw - 12, mby, T.dim, AL_R);
    } else txt(F_LS, m, x + pw - 7, mby, T.hot, AL_R);
    int vw = pw - 16; bool u = textW(F_NL, v) + textW(F_LS, s[k].unit) + 3 <= vw;
    txtVU(F_NL, v, F_LS, u ? s[k].unit : "", x + 8, y + 27, gOk[ch] ? T.text : T.dim, T.dim, AL_L);
  }
}
static const StrId GBTN[4] = {S_GRPM, S_GTEMPS, S_GAFR, S_GBATT};
static const int GBX[5] = {9, 70, 131, 192, 253};
static void drawGraph() {
  GSer s[3]; int n; gDefs(s, n);
  topBar(rpmUi);
  graphReadouts(s, n); graphAxes(s, n);
  for (int i = 0; i < 4; i++) chipId(GBTN[i], GBX[i], 168, 56, 22, gsel == i);
  chipId(gmode ? S_G15M : S_G60S, GBX[4], 168, 58, 22, false);
  tabBar(2);
}
static void tapGraph(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_GRAPH)) return;
  if (y < 168 || y >= 190) return;
  for (int i = 0; i < 4; i++) if (hit(x, y, GBX[i], 168, 56, 22)) { gsel = i; updateWants(); return; }
  if (hit(x, y, GBX[4], 168, 58, 22)) gmode ^= 1;
}

// ---------- trip ----------
static const ModeChip TRIP_MODES[2] = {{S_TRIP, 9, 44}, {S_PEAKS, 57, 52}};
static void smallTile(int x, int y, int w, int h, StrId lb, const char* v, const char* unit, uint16_t col) {
  if (offBand(y, y + h)) return;
  tile(x, y, w, h);
  lab(lb, LB_TILE, x + 6, thai ? y + 13 : y + 10, T.dim, AL_L, w - 10);
  valueFit(v, unit, x + 7, y + h - 5, col, AL_L, w - 14);
}
static void tripBars() {
  if (offBand(130, 172)) return;
  float eff[32]; int ne = 0;
  for (int i = max(0, nMin - 29); i < nMin; i++) eff[ne++] = minFuel[i] > 0.0004f ? minDist[i] / minFuel[i] : 0;
  if (curMinF > 0.0004f && ne < 30) eff[ne++] = curMinD / curMinF;
  float al = tripAvgL100(), avg = al > 0 ? 100 / al : 0, mx = 20;
  for (int i = 0; i < ne; i++) mx = fmaxf(mx, eff[i] * 1.15f);
  if (avg > 0) mx = fmaxf(mx, avg * 1.3f);
  const int BASE = 166, BH = 24;
  for (int i = 0; i < ne; i++) {
    int slot = 30 - ne + i, x = (int)(15 + slot * 9.6f), h = clampi((int)lroundf(eff[i] / mx * BH), eff[i] > 0 ? 2 : 0, BH);
    rr(x, BASE - h, 7, h, 2, (avg > 0 && eff[i] >= avg) ? T.good : T.dim);
  }
  if (avg > 0) { int y = BASE - clampi((int)lroundf(avg / mx * BH), 0, BH); for (int x = 14; x < 304; x += 6) hl(x, y, 3, T.good); }
  { char at[12]; if (avg > 0) snprintf(at, sizeof at, "%.1f", avg); else strcpy(at, "--"); uint16_t ac = avg > 0 ? T.good : T.dim;
    txt(F_LS, at, 210, tby(142), ac, AL_R); lab(S_AVG, LB_TILE, 210 - textW(F_LS, at) - 4, tby(142), ac, AL_R); }
  lab(S_LAST30, LB_TILE, 304, tby(142), T.dim, AL_R);
}
static void drawTrip() {
  topBar(rpmUi); modeChips(TRIP_MODES, 2, 0);
  bool have = tFuel > 0.002f || tNow > 0 || tNowKmL > 0; float rg = rangeKm();
  char rt[16]; if (rg >= 0) snprintf(rt, sizeof rt, "%d km", (int)rg); else strcpy(rt, "-- km");
  int rw = textW(F_US, rt);
  txt(F_US, rt, 311, tby(45), T.text, AL_R); lab(S_RANGE, LB_TILE, 311 - rw - 5, tby(45), T.dim, AL_R);
  float nowv = unitL100 ? tNow : tNowKmL; const char* uL = unitL100 ? "L/100km" : "km/L";
  char b[16];
  tile(9, 55, 149, 38); lab(S_NOW, LB_TILE, 17, tby(66), T.dim);
  if (!have || nowv <= 0) strcpy(b, "--"); else fmtv(b, sizeof b, nowv, 1);
  txtVU(F_NHL, b, F_LS, uL, 17, 88, T.text, T.dim, AL_L);
  float al = tripAvgL100(), avgv = al > 0 ? (unitL100 ? al : 100 / al) : 0;
  tile(162, 55, 149, 38); lab(S_TAVG, LB_TILE, 170, tby(66), T.dim);
  if (al > 0) { char t[24]; snprintf(t, sizeof t, "%.1f %s", unitL100 ? 100 / al : al, unitL100 ? "km/L" : "L/100km"); txt(F_LS, t, 303, tby(66), T.dim, AL_R); }
  if (avgv > 0) fmtv(b, sizeof b, avgv, 1); else strcpy(b, "--");
  txtVU(F_NHL, b, F_LS, uL, 170, 88, avgv > 0 ? T.good : T.dim, T.dim, AL_L);
  int mins = (int)(tSec / 60); float avs = tSec > 5 ? tDist / (tSec / 3600) : 0; char c1[16], c2[16], c3[16], c4[16];
  fmtv(c1, sizeof c1, tDist, 1); smallTile(GX[0], 96, 71, 30, S_DIST, c1, "km", T.text);
  snprintf(c2, sizeof c2, "%d:%02d", mins / 60, mins % 60); smallTile(GX[1], 96, 71, 30, S_DTIME, c2, "h", T.text);
  fmtv(c3, sizeof c3, avs, 0); smallTile(GX[2], 96, 71, 30, S_ASPD, c3, "km/h", T.text);
  if (tFuel > 0.002f) fmtv(c4, sizeof c4, tFuel, 2); else strcpy(c4, "--"); smallTile(GX[3], 96, 71, 30, S_FUELUSED, c4, "L", tFuel > 0.002f ? T.text : T.dim);
  tile(9, 130, 302, 42); lab(S_EACHMIN, LB_TILE, 17, tby(142), T.dim);
  tripBars();
  chipId(S_RESET, 9, 176, 146, 20, false); chipId(S_UNITS, 165, 176, 146, 20, false);
  tabBar(3);
}
static void tapTrip(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_TRIP)) return;
  if (modeTap(TRIP_MODES, 2, x, y) == 1) { nav(PG_PEAKS); return; }
  if (hit(x, y, 9, 176, 146, 20)) tripReset();
  else if (hit(x, y, 165, 176, 146, 20)) { unitL100 = !unitL100; saveSoon(); }
}

// ---------- peaks ----------
static const int PKX[3] = {9, 112, 215}, PKY[3] = {56, 103, 150};
static void drawPeaks() {
  const Peaks& p = pkAllMode ? pkA : pkD;
  topBar(rpmUi); modeChips(TRIP_MODES, 2, 1);
  chipId(pkAllMode ? S_ALLTIME : S_THISDRIVE, 181, 32, 72, 20, pkAllMode); chipId(S_RESET, 257, 32, 54, 20, false);
  struct E { StrId lb; float v; int dec; const char* unit; uint32_t t; bool good, bad; };
  E e[9] = {
    {S_MAXRPM, p.rpm, 0, "", p.tr, false, false}, {S_TOPSPEED, p.spd, 0, "km/h", p.ts, false, false}, {S_BEST0100, p.best, 2, "s", 0, true, false},
    {S_MAXCOOL, p.cool, 0, DEGC, p.tc, false, p.cool >= 108}, {S_MAXOIL, p.oil, 0, DEGC, p.to, false, p.oil >= 130}, {S_MAXLOAD, p.load, 0, "%", p.tl, false, false},
    {S_MAXINT, p.intake, 0, DEGC, p.ti, false, false}, {S_MINBATT, p.minB, 1, "V", p.tmin, false, p.minB < 11.8f && p.minB > 1}, {S_MAXBATT, p.maxB, 1, "V", p.tmax, false, false}};
  for (int i = 0; i < 9; i++) {
    int x = PKX[i % 3], y = PKY[i / 3]; if (offBand(y, y + 44)) continue; const E& E_ = e[i]; bool has = i == 7 ? p.minB < 90 : E_.v > 0.0001f;
    char v[16] = "--", tm[16] = "";
    if (has) { if (i == 0) fmtThou(v, sizeof v, (int)E_.v); else fmtv(v, sizeof v, E_.v, E_.dec); }
    if (has && !pkAllMode && i != 2) clockStr(tm, sizeof tm, E_.t);
    uint16_t col = !has ? T.dim : E_.bad ? T.hot : E_.good ? T.good : T.text;
    tile(x, y, 96, 44);
    lab(E_.lb, LB_TILE, x + 48, thai ? y + 14 : y + 11, T.dim, AL_C, 88);
    valueFit(v, E_.unit, x + 48, y + 29, col, AL_C, 86);
    if (tm[0]) { int aw = labW(S_ATTIME, LB_TILE), w2 = textW(F_LS, tm), x0 = x + 48 - (aw + 4 + w2) / 2, aby = thai ? y + 41 : y + 39; lab(S_ATTIME, LB_TILE, x0, aby, T.dim); txt(F_LS, tm, x0 + aw + 4, aby, T.dim); }
  }
  tabBar(3);
}
static void tapPeaks(int x, int y, bool first) {
  if (!first) return;
  if (tabTap(x, y, PG_TRIP)) return;
  if (modeTap(TRIP_MODES, 2, x, y) == 0) { nav(PG_TRIP); return; }
  if (hit(x, y, 181, 32, 72, 20)) pkAllMode = !pkAllMode;
  else if (hit(x, y, 257, 32, 54, 20)) { peaksClear(pkAllMode ? pkA : pkD); if (pkAllMode) pkDirty = true; }
}

// =====================================================================================
//  Pages, part 2: codes, monitors, freeze frame, ECU info, setup, more settings, CAN / K-line, vehicle, splash, alerts, park
// =====================================================================================
struct DtcD { const char* c; const char* d; };
static const DtcD DTCD[] = {
  {"P0016", "Crank / cam correlation B1 A"},
  {"P0100", "MAF sensor circuit"},
  {"P0101", "MAF range / performance"},
  {"P0102", "MAF circuit low"},
  {"P0103", "MAF circuit high"},
  {"P0105", "MAP sensor circuit"},
  {"P0106", "MAP range / performance"},
  {"P0107", "MAP circuit low"},
  {"P0108", "MAP circuit high"},
  {"P0110", "Intake air temp circuit"},
  {"P0112", "Intake air temp low"},
  {"P0113", "Intake air temp high"},
  {"P0115", "Coolant temp circuit"},
  {"P0116", "Coolant temp range"},
  {"P0117", "Coolant temp low"},
  {"P0118", "Coolant temp high"},
  {"P0120", "Throttle sensor A circuit"},
  {"P0121", "Throttle sensor A range"},
  {"P0122", "Throttle sensor A low"},
  {"P0123", "Throttle sensor A high"},
  {"P0125", "Coolant too cold for closed loop"},
  {"P0128", "Coolant below thermostat temp"},
  {"P0130", "O2 sensor circuit B1 S1"},
  {"P0131", "O2 sensor low voltage B1 S1"},
  {"P0132", "O2 sensor high voltage B1 S1"},
  {"P0133", "O2 sensor slow response B1 S1"},
  {"P0134", "O2 sensor no activity B1 S1"},
  {"P0135", "O2 heater circuit B1 S1"},
  {"P0136", "O2 sensor circuit B1 S2"},
  {"P0137", "O2 sensor low voltage B1 S2"},
  {"P0138", "O2 sensor high voltage B1 S2"},
  {"P0139", "O2 sensor slow response B1 S2"},
  {"P0141", "O2 heater circuit B1 S2"},
  {"P0171", "System too lean bank 1"},
  {"P0172", "System too rich bank 1"},
  {"P0174", "System too lean bank 2"},
  {"P0175", "System too rich bank 2"},
  {"P0190", "Fuel rail pressure sensor"},
  {"P0191", "Fuel rail pressure range"},
  {"P0192", "Fuel rail pressure low"},
  {"P0193", "Fuel rail pressure high"},
  {"P0201", "Injector circuit cyl 1"},
  {"P0202", "Injector circuit cyl 2"},
  {"P0203", "Injector circuit cyl 3"},
  {"P0204", "Injector circuit cyl 4"},
  {"P0217", "Engine overtemperature"},
  {"P0219", "Engine overspeed"},
  {"P0230", "Fuel pump primary circuit"},
  {"P0234", "Turbo overboost"},
  {"P0235", "Turbo boost sensor A"},
  {"P0237", "Turbo boost sensor low"},
  {"P0238", "Turbo boost sensor high"},
  {"P0299", "Turbo underboost"},
  {"P0300", "Random / multiple cylinder misfire"},
  {"P0301", "Cylinder 1 misfire"},
  {"P0302", "Cylinder 2 misfire"},
  {"P0303", "Cylinder 3 misfire"},
  {"P0304", "Cylinder 4 misfire"},
  {"P0325", "Knock sensor 1 circuit"},
  {"P0335", "Crankshaft sensor A circuit"},
  {"P0336", "Crankshaft sensor A range"},
  {"P0340", "Camshaft sensor A circuit"},
  {"P0341", "Camshaft sensor A range"},
  {"P0351", "Ignition coil A circuit"},
  {"P0352", "Ignition coil B circuit"},
  {"P0353", "Ignition coil C circuit"},
  {"P0354", "Ignition coil D circuit"},
  {"P0400", "EGR flow"},
  {"P0401", "EGR flow insufficient"},
  {"P0402", "EGR flow excessive"},
  {"P0403", "EGR circuit"},
  {"P0420", "Catalyst efficiency below limit B1"},
  {"P0430", "Catalyst efficiency below limit B2"},
  {"P0440", "EVAP system"},
  {"P0441", "EVAP purge flow"},
  {"P0442", "EVAP small leak"},
  {"P0443", "EVAP purge valve circuit"},
  {"P0446", "EVAP vent control"},
  {"P0455", "EVAP large leak"},
  {"P0456", "EVAP very small leak"},
  {"P0480", "Cooling fan 1 control"},
  {"P0500", "Vehicle speed sensor"},
  {"P0505", "Idle control system"},
  {"P0506", "Idle RPM lower than expected"},
  {"P0507", "Idle RPM higher than expected"},
  {"P0562", "System voltage low"},
  {"P0563", "System voltage high"},
  {"P0571", "Brake switch circuit"},
  {"P0600", "Serial communication link"},
  {"P0601", "ECU memory checksum"},
  {"P0606", "ECU processor fault"},
  {"P0627", "Fuel pump control circuit"},
  {"P0638", "Throttle actuator range B1"},
  {"P0650", "MIL control circuit"},
  {"P0700", "Transmission control system"},
  {"P2002", "DPF efficiency below limit B1"},
  {"P2101", "Throttle actuator motor circuit"},
  {"P2135", "Throttle sensor A / B correlation"},
  {"P2452", "DPF pressure sensor A"},
  {"P2459", "DPF regeneration frequency"},
  {"P20EE", "SCR NOx catalyst efficiency"},
  {"U0100", "Lost communication with ECM / PCM"},
  {"U0101", "Lost communication with TCM"},
  {"U0121", "Lost communication with ABS"},
  {"U0140", "Lost communication with body control"},
  {"U0155", "Lost communication with cluster"},
};
static const char* dtcDesc(const char* c) {
  for (const DtcD& e : DTCD) if (!strcmp(e.c, c)) return e.d;
  switch (c[0]) {
    case 'P': return c[1] == '0' || c[1] == '2' ? "Generic powertrain code" : "Maker specific powertrain code";
    case 'B': return "Body code";
    case 'C': return "Chassis code";
    case 'U': return "Network communication code";
  }
  return "";
}


// ---------- fault codes ----------
static const int CODE_ROWS = 4;
static int codePg = 0; static bool demoCleared = false, clearArmed = false; static uint32_t clearAt = 0;
static void demoReadCodes() {
  memset(codeList, 0, sizeof codeList);
  if (demoCleared) { codeCount = 0; codeState = 2; mil = false; }
  else {
    strcpy(codeList[0].code, "P0171"); strcpy(codeList[1].code, "P0420"); strcpy(codeList[2].code, "P0300"); codeList[2].pend = 1;
    codeCount = 3; codeState = 2; mil = true;
  }
}
static void codesRead() {
  codePg = 0; clearArmed = false;
  if (demoMode) { demoReadCodes(); return; }
  if (linkState != 2) { codeState = 4; return; }
  codeState = 1; req = 1;
}
static void codesClear() {
  clearArmed = false;
  if (demoMode) { demoCleared = true; codeCount = 0; codeState = 3; mil = false; return; }
  if (linkState != 2) { codeState = 4; return; }
  codeState = 1; req = 2;
}
static const ModeChip CODE_MODES[4] = {{S_CODES, 9, 48}, {S_MONITORS, 61, 63}, {S_FREEZE, 128, 65}, {S_ECUINFO, 197, 68}};
static const Page CODE_PAGE[4] = {PG_CODES, PG_STATUS, PG_FREEZE, PG_ECU};
static const int READ_X = 269;
static void codeChips(int active) { modeChips(CODE_MODES, 4, active); chipId(S_READ, READ_X, 32, 42, 20, false); }
static void codesBanner() {
  if (offBand(55, 74)) return;
  tile(9, 55, 302, 19, 8);
  int n = codeCount, st = codeState; bool linkOk = demoMode || linkState == 2;
  uint16_t col; StrId single = S_COUNT, lamp = S_COUNT;
  if (clearArmed) { col = T.warn; single = S_SURE; }
  else if (!linkOk) { col = T.warn; single = S_NOLINK; }
  else if (st == 1 || st == 0) { col = T.warn; single = S_READING; }
  else if (st == 4) { col = T.warn; single = S_NOLINK; }
  else if (st == 3) { col = T.good; single = S_CLEARED; }
  else if (n == 0) { col = T.good; single = S_NOCODE; }
  else { col = mil ? RED_AL : T.warn; lamp = mil ? S_LAMPON : S_LAMPOFF; }
  if (single != S_COUNT) {
    int w = labW(single, LB_TILE), x0 = 160 - (w + 10) / 2;
    disc(x0 + 3, 64, 3, col); lab(single, LB_TILE, x0 + 10, tby(68), col);
  } else {
    char nb[8]; snprintf(nb, sizeof nb, "%d", n);
    int wn = textW(F_LS, nb), wc = labW(S_CODESW, LB_TILE), wl = labW(lamp, LB_TILE), tot = 10 + wn + 4 + wc + 14 + wl, x0 = 160 - tot / 2;
    disc(x0 + 3, 64, 3, col);
    txt(F_LS, nb, x0 + 10, tby(68), col); lab(S_CODESW, LB_TILE, x0 + 14 + wn, tby(68), col);
    txt(F_LS, "-", x0 + 10 + wn + 4 + wc + 4, tby(68), T.dim); lab(lamp, LB_TILE, x0 + tot - wl, tby(68), col);
  }
}
static void codeRow(int r) {
  int y = 77 + r * 23, k = codePg * CODE_ROWS + r;
  if (k >= codeCount || k >= 24 || offBand(y, y + 21)) return;
  const DtcRec& d = codeList[k]; uint16_t c = d.pend ? T.warn : RED_AL;
  tile(9, y, 302, 21, 7); rr(15, y + 5, 3, 11, 1, c);
  txt(F_UL, d.code, 24, y + 15, T.text);
  int x = 24 + textW(F_UL, d.code) + 9;
  char ds[56]; fitText(ds, sizeof ds, dtcDesc(d.code), F_LS, 250 - x); txt(F_LS, ds, x, y + 13, T.text);
  lab(d.pend ? S_PENDING : S_STORED, LB_TILE, 303, tby(y + 13), c, AL_R);
}
static void drawCodes() {
  if (clearArmed && uiNow - clearAt > 4000) clearArmed = false;
  int pages = max(1, (min((int)codeCount, 24) + CODE_ROWS - 1) / CODE_ROWS); codePg = clampi(codePg, 0, pages - 1);
  topBar(rpmUi); codeChips(0);
  codesBanner();
  if (clearArmed) {
    rrG(9, 77, 302, 89, 9, TA.panel2, TA.panel, T.warn);
    lab(S_CLRNOTE1, LB_TILE, 160, tby(114), T.text, AL_C); lab(S_CLRNOTE2, LB_TILE, 160, tby(134), T.warn, AL_C);
  } else for (int r = 0; r < CODE_ROWS; r++) codeRow(r);
  chipId(S_CLEAR, 9, 172, 166, 22, codeCount > 0 || mil || clearArmed);
  chipArrow(181, 172, 62, 22, -1, false); chipArrow(249, 172, 62, 22, 1, false);
  tabBar(4);
}

// ---------- readiness monitors ----------
struct MonDef { StrId lb; uint8_t kind, bit; };            // kind 0 = continuous monitor (byte B), 1 = test (bytes C = supported, D = not complete)
static const MonDef MON_P[8] = {{S_MISFIRE, 0, 0}, {S_FUELSYS, 0, 1}, {S_COMPON, 0, 2}, {S_CATALYST, 1, 0}, {S_EVAP, 1, 2}, {S_O2SENS, 1, 5}, {S_O2HEAT, 1, 6}, {S_EGRVVT, 1, 7}};
static const MonDef MON_D[9] = {{S_MISFIRE, 0, 0}, {S_FUELSYS, 0, 1}, {S_COMPON, 0, 2}, {S_NMHC, 1, 0}, {S_NOXSCR, 1, 1}, {S_BOOSTM, 1, 3}, {S_EXHSENS, 1, 5}, {S_PMFILT, 1, 6}, {S_EGRVVT, 1, 7}};
static int monState(const MonDef& m, uint32_t raw) {        // 0 = not supported, 1 = ready, 2 = not ready
  uint32_t B = (raw >> 16) & 255, C_ = (raw >> 8) & 255, D = raw & 255; bool sup, inc;
  if (m.kind == 0) { sup = B & (1u << m.bit); inc = B & (0x10u << m.bit); } else { sup = C_ & (1u << m.bit); inc = D & (1u << m.bit); }
  return !sup ? 0 : inc ? 2 : 1;
}
static void statusEnter() { if (demoMode) { monRaw = 0x0007E504u; monValid = true; } }
static void monitorsDraw() {
  uint32_t raw = monRaw; bool valid = monValid || demoMode, dsl = valid && ((raw >> 16) & 8);
  int nm = dsl ? 9 : 8, rows = (nm + 1) / 2, pitch = rows > 4 ? 18 : 22, rh = pitch - 2, sup = 0, rdy = 0;
  for (int i = 0; i < nm; i++) {
    const MonDef& m = dsl ? MON_D[i] : MON_P[i]; int s = valid ? monState(m, raw) : 0;
    int x = 9 + (i & 1) * 154, y = 77 + (i >> 1) * pitch;
    if (s) { sup++; if (s == 1) rdy++; }
    uint16_t c = s == 1 ? T.good : s == 2 ? T.warn : T.dim; int mid = y + (rh >> 1);
    if (offBand(y, y + rh)) continue;
    tile(x, y, 148, rh, 7);
    disc(x + 10, mid, 3, c);
    lab(m.lb, LB_ROW, x + 19, mid + (thai ? 5 : 4), s ? T.text : T.dim);
    lab(s == 0 ? S_NA : s == 1 ? S_READY : S_NOTREADY, LB_TILE, x + 142, mid + (thai ? 5 : 4), c, AL_R);
  }
  bool all = valid && sup > 0 && rdy == sup; uint16_t c = !valid ? T.dim : all ? T.good : T.warn;
  tile(9, 55, 302, 19, 8);
  if (!valid) lab(S_READING, LB_TILE, 160, tby(68), T.dim, AL_C);
  else if (all) lab(S_ALLREADY, LB_TILE, 160, tby(68), c, AL_C);
  else { char nb[16]; snprintf(nb, sizeof nb, "%d/%d", rdy, sup); int wn = textW(F_LS, nb), wl = labW(S_READYOF, LB_TILE), x0 = 160 - (wn + 5 + wl) / 2; txt(F_LS, nb, x0, tby(68), c); lab(S_READYOF, LB_TILE, x0 + wn + 5, tby(68), c); }
  int sy = 77 + rows * pitch + 2, sh = 197 - sy; if (offBand(sy, sy + sh)) return;
  tile(9, sy, 302, sh, 9);
  static const struct { StrId lb; uint8_t pid; const char* unit; } ST3[3] = {{S_SINCECLR, 0x31, "km"}, {S_WARMUPS, 0x30, ""}, {S_LAMPFOR, 0x21, "km"}};
  for (int i = 0; i < 3; i++) {
    int cx = 60 + i * 100; bool ok; float v = getVal(ST3[i].pid, ok); char b[14]; if (ok) fmtv(b, sizeof b, v, 0); else strcpy(b, "--");
    lab(ST3[i].lb, LB_TILE, cx, tby(sy + 11), T.dim, AL_C);
    txtVU(F_NM, b, F_LS, ST3[i].unit, cx, sy + sh - 5, ok ? T.text : T.dim, T.dim, AL_C);
  }
}
static void drawStatus() { topBar(rpmUi); codeChips(1); monitorsDraw(); tabBar(4); }

// ---------- freeze frame ----------
static void freezeRead() {
  if (demoMode) {
    static const float dv[12] = {2150, 64, 91, 38, 18.8f, 9.4f, 41, 37, 16, 7.3f, 12, 13.9f};
    strcpy(frzCode, demoCleared ? "" : "P0171"); for (int i = 0; i < 12; i++) { frzVal[i] = dv[i]; frzOk[i] = true; }
    frzState = demoCleared ? 3 : 2; return;
  }
  if (linkState != 2) { frzState = 3; return; }
  frzState = 1; req = 3;
}
static void drawFreeze() {
  topBar(rpmUi); codeChips(2);
  tile(9, 56, 302, 28, 9);
  if (frzState == 2 && frzCode[0]) {
    txt(F_UL, frzCode, 19, 75, T.text);
    int x = 19 + textW(F_UL, frzCode) + 10;
    char ds[56]; fitText(ds, sizeof ds, dtcDesc(frzCode), F_LS, 304 - x); txt(F_LS, ds, x, 67, T.text);
    lab(S_COND, LB_TILE, x, tby(78), T.dim);
  } else if (frzState == 1) lab(S_READING, LB_TILE, 160, tby(73), T.warn, AL_C);
  else lab(S_NOFREEZE, LB_TILE, 160, tby(73), T.dim, AL_C);
  for (int i = 0; i < 12; i++) {
    int x = GX[i & 3], y = 88 + (i >> 2) * 35; const Met& m = MET[FZM[i]];
    if (offBand(y, y + 32)) continue;
    tile(x, y, 71, 32);
    lab(m.lab, LB_TILE, x + 35, thai ? y + 14 : y + 11, T.dim, AL_C, 64);
    bool has = frzState == 2 && frzOk[i]; char b[16];
    if (has) fmtv(b, sizeof b, frzVal[i] * m.mul, m.dec); else strcpy(b, "--");
    valueFit(b, m.unit, x + 35, y + 27, has ? T.text : T.dim, AL_C, 62);
  }
  tabBar(4);
}

// ---------- ECU info ----------
static void ecuRead() {
  if (demoMode) { strcpy(vinBuf, "JETOBD2DEMO000000"); strcpy(ecuName, "DEMO-ECM"); strcpy(calId, "DEMOCAL01"); return; }
  if (linkState == 2) req = 4;
}
static void ecuBox(int y, StrId lb, const char* v) {
  if (offBand(y, y + 36)) return;
  tile(9, y, 302, 36);
  lab(lb, LB_TILE, 18, tby(y + 13), T.dim);
  char t[32]; FontId f = F_UL; strncpy(t, v[0] ? v : "--", sizeof t - 1); t[sizeof t - 1] = 0;
  if (textW(f, t) > 284) f = F_UM;
  if (textW(f, t) > 284) { char t2[32]; fitText(t2, sizeof t2, t, f, 284); strcpy(t, t2); }
  txt(f, t, 18, y + 30, v[0] ? T.text : T.dim);
}
static void drawListen() {
  subHeader(S_LISTEN, S_COUNT, false);
  uint8_t mode = listenMode; char b[48];
  chipS("ID 202", 9, 30, 146, 22, mode == 0); chipId(S_LSALL, 165, 30, 146, 22, mode == 1);
  tile(9, 58, 302, 50);
  lab(S_LSRATE, LB_TILE, 18, thai ? 75 : 73, T.dim);
  snprintf(b, sizeof b, "%u", (unsigned)lsRate);
  txtVU(F_NL, b, F_LS, "/s", 18, 100, T.text, T.dim, AL_L);
  lab(S_LSTIM, LB_TILE, 303, thai ? 75 : 73, T.dim, AL_R);
  txt(F_UM, protoNum == 8 ? "250 kbit/s" : "500 kbit/s", 303, 98, T.text, AL_R);
  tile(9, 112, 302, 96);
  uint32_t el = uiNow - lsStart; uint32_t tot = lsTotal; bool have = tot > 0;
  if (mode == 0) {
    lab(S_LSLAST, LB_TILE, 18, thai ? 129 : 127, T.dim);
    lab(S_LSDEC, LB_TILE, 303, thai ? 129 : 127, T.dim, AL_R, 190);
    if (lsLast.n && lsLast.dn) { hexBytes(b, sizeof b, lsLast.d, lsLast.dn); txt(F_UL, b, 18, 156, T.text); } else txt(F_UL, "--", 18, 156, T.dim);
    if (lsLast.n && lsLast.dn >= 5) {
      const uint8_t* d = lsLast.d;
      int rpm = ((d[0] << 8) | d[1]) / 4, spd = ((d[2] << 8) | d[3]) / 100;
      snprintf(b, sizeof b, "RPM %d   km/h %d   B4 %d", rpm, spd, d[4]); txt(F_UM, b, 18, 190, T.accL);
    } else txt(F_UM, "RPM --   km/h --   B4 --", 18, 190, T.dim);
  } else {
    lab(S_LSIDS, LB_TILE, 18, thai ? 129 : 127, T.dim);
    snprintf(b, sizeof b, "%u", (unsigned)lsDistinct); txt(F_UM, b, 303, 130, T.text, AL_R);
    for (int i = 0; i < 5; i++) {
      int by = 145 + i * 14;
      if (i < lsTopN) {
        snprintf(b, sizeof b, "%03X", lsTop[i].id); txt(F_UM, b, 18, by, T.accL);
        snprintf(b, sizeof b, "%u/s", (unsigned)lsTop[i].n); txt(F_UM, b, 100, by, T.dim, AL_R);
        hexBytes(b, sizeof b, lsTop[i].d, lsTop[i].dn); txt(F_UM, b, 114, by, T.text);
      } else if (i == 0) txt(F_UM, "--", 18, by, T.dim);
    }
  }
  StrId st = S_LSWAIT; uint16_t col = T.dim;
  if (!demoMode && linkState != 2) { st = S_CRPNOLINK; col = T.warn; }
  else if (!demoMode && listenSt == 4) { st = S_LSCAN; col = T.warn; }
  else if (have && lsBuf) { st = S_LSFULL; col = T.warn; }
  else if (have) { st = S_LSOK; col = T.good; }
  else if (el > 2500) { st = S_LSNONE; col = T.warn; }
  tile(9, 212, 302, 24, 8);
  lab(st, LB_ROW, 160, thai ? 228 : 226, col, AL_C, 290);
}
static void tapListen(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_ECU); return; }
  int m = hit(x, y, 9, 30, 146, 22) ? 0 : hit(x, y, 165, 30, 146, 22) ? 1 : -1;
  if (m >= 0 && m != listenMode) { listenMode = (uint8_t)m; listenGen = listenGen + 1; lsTotal = 0; lsRate = 0; lsTopN = 0; lsDistinct = 0; lsBuf = 0; lsLast.n = 0; lsStart = millis(); }
}
static void drawEcu() {
  topBar(rpmUi); codeChips(3);
  ecuBox(56, S_VIN, vinBuf); ecuBox(96, S_ECUNAME, ecuName); ecuBox(136, S_CALID, calId);
  tile(9, 175, 198, 22, 8);
  lab(S_PROTO, LB_TILE, 18, tby(189), T.dim);
  chipId(S_LISTEN, 215, 175, 96, 22, false);
  char pn[32]; if (linkMode == 1) { if (obdRpmMs && linkState == 2) snprintf(pn, sizeof pn, "HONDA  %u ms", (unsigned)obdRpmMs); else strcpy(pn, "HONDA K-LINE"); } else if (!protoNum) strcpy(pn, "--"); else if (obdRpmMs && linkState == 2) snprintf(pn, sizeof pn, "%s  %u ms", protoName(protoNum), (unsigned)obdRpmMs); else snprintf(pn, sizeof pn, "%s", protoName(protoNum));
  txt(F_UM, pn, 199, thai ? 192 : 189, T.text, AL_R);
  tabBar(4);
}
// the four code pages share one row of chips (and its Read chip); returns true when the touch was handled
static bool codeTouch(int x, int y, Page cur) {
  if (tabTap(x, y, PG_CODES)) return true;
  if (y < 32 || y >= 52) return false;
  int i = modeTap(CODE_MODES, 4, x, y);
  if (i >= 0) { if (CODE_PAGE[i] != cur) nav(CODE_PAGE[i]); return true; }
  if (hit(x, y, READ_X, 32, 42, 20)) {
    switch (cur) { case PG_CODES: codesRead(); break; case PG_STATUS: statusEnter(); break; case PG_FREEZE: freezeRead(); break; case PG_ECU: ecuRead(); break; default: break; }
    return true;
  }
  return false;
}
static void tapCodes(int x, int y, bool first) {
  if (!first) return;
  if (codeTouch(x, y, PG_CODES)) return;
  if (hit(x, y, 9, 172, 166, 22)) { if (!clearArmed) { clearArmed = true; clearAt = millis(); } else codesClear(); }
  else if (hit(x, y, 181, 172, 62, 22)) { if (codePg > 0) codePg--; }
  else if (hit(x, y, 249, 172, 62, 22)) codePg++;
}

// ---------- setup ----------
static const int SU_Y0 = 32, SU_H = 28, SU_N = 5;           // v1.5.12: the 5 rows of v1.5.3 (Screen is back) fill 32..172 (the chips start at 177)
static void rowLabel(int y, int h, StrId mainL, StrId sub, bool hasSub) {
  hl(9, y + h - 1, 302, T.sep);
  int o = (h - 28) / 2;                                              // rows taller than 28 px keep their text centred
  if (hasSub) { lab(mainL, LB_ROW, 14, y + 11 + o, T.text); lab(sub, LB_TILE, 14, y + h - (thai ? 3 : 5) - o, T.dim); }
  else lab(mainL, LB_ROW, 14, y + (h >> 1) + (thai ? 5 : 4), T.text);
}
static void stepBtns(int y, int h, const char* val, const char* unit) {
  chipS("-", 164, y + 4, 30, h - 9, false); chipS("+", 281, y + 4, 30, h - 9, false);
  txtVU(F_NL, val, F_UM, unit, 237, y + (h >> 1) + 6, T.text, T.dim, AL_C);
}
static void setupRow(int i) {
  int y = SU_Y0 + i * SU_H; char b[16]; if (offBand(y, y + SU_H)) return;
  switch (i) {
    case 0: rowLabel(y, SU_H, S_LANG, S_COUNT, false); chipS("EN", 164, y + 4, 70, SU_H - 9, !thai); chipId(S_THAI, 238, y + 4, 73, SU_H - 9, thai); break;
    case 1: rowLabel(y, SU_H, S_SHIFT, S_SHIFTD, true); fmtThou(b, sizeof b, shiftRpm); stepBtns(y, SU_H, b, ""); break;
    case 2: rowLabel(y, SU_H, S_COLORS, S_COLTIP, true); chipId(S_STD, 164, y + 4, 70, SU_H - 9, !invScreen); chipId(S_INV, 238, y + 4, 73, SU_H - 9, invScreen); break;
    case 3: rowLabel(y, SU_H, S_FLIP, S_FLIPD, true); chipId(S_NORMAL, 164, y + 4, 70, SU_H - 9, !flipScr); chipId(S_FLIPPED, 238, y + 4, 73, SU_H - 9, flipScr); break;
    case 4: {                                                        // v1.5.3: speed factor to match a GPS; under it the speed the ECU sends > the speed on the gauge (ASCII in both languages)
      const int o = (SU_H - 28) / 2;                                  // centred as in rowLabel()
      hl(9, y + SU_H - 1, 302, T.sep); txt(F_US, "SPD CAL", 14, y + 11 + o, T.text);
      bool o1, o2; float r0 = getVal(V_SPD0, o1), v = getVal(0x0D, o2); char p[24];
      if (linkState == 2 && !demoMode && o1 && o2) snprintf(p, sizeof p, "ECU %d > %d", (int)lroundf(r0), (int)shownVal(0x0D, v)); else strcpy(p, "match to GPS");
      txt(F_LS, p, 14, y + SU_H - 5 - o, T.dim);
      snprintf(b, sizeof b, spdCal == 1000 ? "0.0" : "%+.1f", (spdCal - 1000) / 10.0f); stepBtns(y, SU_H, b, "%");
    } break;
  }
}
static void drawSetup() {
  topBar(rpmUi);
  for (int i = 0; i < SU_N; i++) setupRow(i);
  chipId(linkMode == 1 ? S_KLINE : S_BUSNAME, 9, 177, 71, 20, false); chipId(S_VEHICLE, 86, 177, 71, 20, false); chipId(S_MORE, 163, 177, 71, 20, false); chipId(S_UPDTITLE, 240, 177, 71, 20, false);
  tabBar(5);
}
static bool vmapPut(const char* key, int m) {          // true when something changed
  for (int i = 0; i < nvmap; i++) if (!strcmp(vmap[i].c, key)) { if (vmap[i].m == m) return false; vmap[i].m = (uint8_t)m; return true; }
  int i = nvmap < 8 ? nvmap++ : (vmapNext++ & 7);
  memcpy(vmap[i].c, key, 6); vmap[i].m = (uint8_t)m; return true;
}
static void vehDefaults(bool bike, bool was) {                          // no model known: tank and shift light when the kind of vehicle changes (still adjustable in SETUP)
  if (bike) { if (tankL == 44) tankL = 6; if (shiftRpm == 6500) shiftRpm = 8500; }                   // first time on a bike: scooter-sized
  else if (was) { if (tankL < 20) tankL = 44; if (shiftRpm > 8000) shiftRpm = 6500; }                // back on a car: a bike's tank / shift values must not stay
}
static void vinApply() {                               // a VIN came in: motorcycle? which model did the owner pick for this code last time?
  if (strlen(vinBuf) < 11) return;
  bool bike = vinBrand == 6 || linkMode == 1; int mdl = -1; bool learned = false;
  if (vinBrand == 6) {
    char key[6]; memcpy(key, vinBuf + 3, 5); key[5] = 0;
    if (vehModel >= 0) { if (MODELS[vehModel].brand == 6) learned = vmapPut(key, vehModel); }        // the owner picked this bike's model: remember it for this VIN code
    else for (int i = 0; i < nvmap; i++) if (!strcmp(vmap[i].c, key)) mdl = vmap[i].m;
  }
  if (mdl >= NMODEL) mdl = -1;
  if (bike != autoBike || mdl != autoModel) {
    bool was = autoBike; autoBike = bike; autoModel = mdl;
    if (vehModel < 0) {
      if (mdl >= 0) { tankL = MODELS[mdl].tank; shiftRpm = max(3000, MODELS[mdl].redline * 100 - 300); }
      else vehDefaults(bike, was);
    }
    autoSlots(); redraw = true; learned = true;
  }
  logVehicleChanged(false);                            // v1.5.2: the log is cleared only when this is really another vehicle
  if (learned) savePrefs();
}
static void linkModeSet(uint8_t m, bool keep = true);
static void applyVehicle(int idx) {                 // idx = -1: automatic (from the VIN)
  vehModel = idx; autoModel = -1; slotsCustom = false;
  if (idx >= 0) {                                             // v1.5.11: a Honda motorcycle: Honda K-line, as with the chip on the BUS page; a car: back to OBD-II if that mode is on (the YAMAHA modes stay)
    const bool obdBike = linkMode == 0 && linkState == 2 && !demoMode && vinBuf[0] && vinBrand == 6;      // (this bike is linked over OBD-II right now, its VIN says Honda motorcycle: that link stays)
    if (hkCar()) { if (linkMode == 1) linkModeSet(0); } else if (!obdBike) linkModeSet(1);
  }
  vinNew = vinBuf[0] != 0;     // the VIN is looked at again (remembers a bike model / goes back to automatic)
  if (idx >= 0) { tankL = MODELS[idx].tank; shiftRpm = max(3000, MODELS[idx].redline * 100 - 300); }
  carBuf[0] = 0; autoSlots(); logVehicleChanged(idx < 0);
  if (canOnlyCar() && linkMode == 0 && protoNum < 6) reconnectReq = true;     // linked over the K-line, or in the middle of a search that may try it, when the CAN-only car was picked: search again, on CAN
  savePrefs(); nav(PG_SETUP);
}
static void stepVal(int& v, int lo, int hi, int dir, int st) { v = constrain(v + dir * st, lo, hi); }
static void tapSetup(int x, int y, bool first) {
  if (first) {
    if (tabTap(x, y, PG_SETUP)) return;
    if (hit(x, y, 9, 177, 71, 20)) { nav(PG_BUS); return; }
    if (hit(x, y, 86, 177, 71, 20)) { nav(PG_VEH); return; }
    if (hit(x, y, 163, 177, 71, 20)) { nav(PG_SETUP2); return; }
    if (hit(x, y, 240, 177, 71, 20)) { nav(PG_UPD); return; }
  }
  for (int i = 0; i < SU_N; i++) {
    int ry = SU_Y0 + i * SU_H + 4, rh = SU_H - 9;
    if (y < ry || y >= ry + rh) continue;
    if (i == 0 && first) {
      if (hit(x, y, 164, ry, 70, rh) && thai) { thai = false; savePrefs(); }
      else if (hit(x, y, 238, ry, 73, rh) && !thai) { thai = true; savePrefs(); }
    } else if (i == 1) {
      if (hit(x, y, 164, ry, 30, rh)) { stepVal(shiftRpm, 3000, shiftMax(), -1, 100); saveSoon(); }
      else if (hit(x, y, 281, ry, 30, rh)) { stepVal(shiftRpm, 3000, shiftMax(), 1, 100); saveSoon(); }
    } else if (i == 2 && first) {
      if (hit(x, y, 164, ry, 70, rh) && invScreen) { invScreen = false; applyInvert(); savePrefs(); }
      else if (hit(x, y, 238, ry, 73, rh) && !invScreen) { invScreen = true; applyInvert(); savePrefs(); }
    } else if (i == 3 && first) {
      if (hit(x, y, 164, ry, 70, rh) && flipScr) { flipScr = false; applyFlip(); savePrefs(); }
      else if (hit(x, y, 238, ry, 73, rh) && !flipScr) { flipScr = true; applyFlip(); savePrefs(); }
    } else if (i == 4) {
      if (hit(x, y, 164, ry, 30, rh)) { stepVal(spdCal, 900, 1100, -1, 5); saveSoon(); }
      else if (hit(x, y, 281, ry, 30, rh)) { stepVal(spdCal, 900, 1100, 1, 5); saveSoon(); }
    }
  }
}

// ---------- more settings (setup 2) ----------
static const int S2_Y0 = 32, S2_H = 32, S2_N = 5, S2_CY0 = 197, S2_CY1 = 218, S2_CH = 19;     // v1.5.0: 5 rows (no PROTOCOL row) fill 32..192
struct S2Chip { StrId id; int x, y, w; };
static const S2Chip S2C_K[4] = {{S_TESTALERT, 9, S2_CY0, 148}, {S_RESETPK, 163, S2_CY0, 148}, {S_COLORFUL, 9, S2_CY1, 148}, {S_DEMO, 163, S2_CY1, 148}};     // K-line mode: no CRP sensor
static const S2Chip S2C_C[5] = {{S_TESTALERT, 9, S2_CY0, 96}, {S_RESETPK, 112, S2_CY0, 96}, {S_CRPCAL, 215, S2_CY0, 96}, {S_COLORFUL, 9, S2_CY1, 148}, {S_DEMO, 163, S2_CY1, 148}};   // car mode
static const S2Chip S2C_F[6] = {{S_TESTALERT, 9, S2_CY0, 96}, {S_RESETPK, 112, S2_CY0, 96}, {S_CRPCAL, 215, S2_CY0, 96}, {S_COLORFUL, 9, S2_CY1, 96}, {S_DEMO, 112, S2_CY1, 96}, {S_COUNT, 215, S2_CY1, 96}};   // v1.5.5: OBD-II, not a diesel: + the AFR fuel (S_COUNT: ASCII text)
static const S2Chip* s2Chips(int& n) { if (linkMode == 1) { n = 4; return S2C_K; } if (linkMode || vehDiesel()) { n = 5; return S2C_C; } n = 6; return S2C_F; }
static void fuelNext() {                                             // the next fuel: what is on the screens as an AFR moves to its scale at once; the log follows in logVehicleCheck()
  const float o = afrSt(); fuelSel = (uint8_t)((fuelSel + 1) % FU_N); fuelAt = millis(); const float k = afrSt() / o;
  for (int m = 0; m < 2; m++) for (int i = 0; i < gCnt[m]; i++) if (gH[GC_AFR][m][i] != -32768) gH[GC_AFR][m][i] = (int16_t)lroundf(gH[GC_AFR][m][i] * k);
  gLast[GC_AFR] *= k; afrO2f *= k; if (demoMode) logRamClear(); saveSoon();
}
static void setup2Row(int i) {
  int y = S2_Y0 + i * S2_H, h = S2_H; char b[16]; if (offBand(y, y + h)) return;
  switch (i) {
    case 0: rowLabel(y, h, S_ALERTS, S_ALERTSD, true); chipId(S_ON, 164, y + 4, 70, h - 9, warnOn); chipId(S_OFF, 238, y + 4, 73, h - 9, !warnOn); break;
    case 1: rowLabel(y, h, S_PARKSCR, S_PARKSCRD, true); chipId(S_ON, 164, y + 4, 70, h - 9, parkOn); chipId(S_OFF, 238, y + 4, 73, h - 9, !parkOn); break;
    case 2: rowLabel(y, h, S_BRIGHT, S_COUNT, false); snprintf(b, sizeof b, "%d", bright); stepBtns(y, h, b, "%"); break;
    case 3: rowLabel(y, h, S_TANK, S_TANKD, true); snprintf(b, sizeof b, "%d", tankL); stepBtns(y, h, b, "L"); break;
    case 4: rowLabel(y, h, S_FUELCAL, S_FUELCALD, true); snprintf(b, sizeof b, "%d", fuelCal); stepBtns(y, h, b, "%"); break;
  }
}
static void drawSetup2() {
  subHeader(S_SETUP2, S_COUNT, false);
  for (int i = 0; i < S2_N; i++) setup2Row(i);
  int ncs; const S2Chip* cs = s2Chips(ncs);
  for (int i = 0; i < ncs; i++) if (cs[i].id == S_COUNT) { char b[20]; snprintf(b, sizeof b, "AFR %s", FU_NM[fuelSel]); chipS(b, cs[i].x, cs[i].y, cs[i].w, S2_CH, false); } else chipId(cs[i].id, cs[i].x, cs[i].y, cs[i].w, S2_CH, (cs[i].id == S_COLORFUL && colorful) || (cs[i].id == S_DEMO && demoMode));
}
static void demoSet(bool on) {                                       // SETUP 2: the simulated car on / off. The trip, the log, the graph and this drive's peaks start clean both ways
  if (on == demoMode) return;
  if (on) logFlush();                                                // v1.5.2: the real car's log is in the flash before the simulated car uses the tables
  demoMode = on; simT = 0;
  carBuf[0] = 0; vinBuf[0] = 0; ecuName[0] = 0; calId[0] = 0; memset(psup, 0, sizeof psup); engineRan = false;
  mil = false; dtcCount = 0; codeCount = 0; codeState = 0; frzState = 0; monValid = false; demoCleared = false; clearArmed = false;
  tripReset(); peaksClear(pkD); logRamClear(); if (!on) logLoad(); gCnt[0] = gCnt[1] = 0; gAcc15 = 0; gPush[0] = gPush[0] + 1; gPush[1] = gPush[1] + 1;
  if (on) linkState = 0;
  else { linkState = 1; reconnectReq = true; }                          // back to the real car: the link is made again
  autoSlots(); updateWants(); redraw = true;
}
static void startTestAlert();
static void tapSetup2(int x, int y, bool first) {
  if (first) {
    if (hitBack(x, y)) { savePrefs(); nav(PG_SETUP); return; }
    int ncs; const S2Chip* cs = s2Chips(ncs);
    for (int i = 0; i < ncs; i++) if (hit(x, y, cs[i].x, cs[i].y, cs[i].w, S2_CH)) {
      if (cs[i].id == S_DEMO) demoSet(!demoMode);
      else if (cs[i].id == S_TESTALERT) startTestAlert();
      else if (cs[i].id == S_RESETPK) { peaksClear(pkA); peaksClear(pkD); pkDirty = true; savePrefs(); }
      else if (cs[i].id == S_CRPCAL) nav(PG_CRP);
      else if (cs[i].id == S_COUNT) fuelNext();
      else { colorful = !colorful; saveSoon(); }
      return;
    }
  }
  for (int i = 0; i < S2_N; i++) {
    int ry = S2_Y0 + i * S2_H + 4, rh = S2_H - 9;
    if (y < ry || y >= ry + rh) continue;
    bool minus = hit(x, y, 164, ry, 30, rh), plus = hit(x, y, 281, ry, 30, rh), on = hit(x, y, 164, ry, 70, rh), off = hit(x, y, 238, ry, 73, rh);
    if (i == 0 && first && (on || off)) { warnOn = on; saveSoon(); }
    else if (i == 1 && first && (on || off)) { parkOn = on; saveSoon(); }
    else if (i == 2 && (minus || plus)) { stepVal(bright, 10, 100, plus ? 1 : -1, 10); applyBright(); saveSoon(); }
    else if (i == 3 && (minus || plus)) { stepVal(tankL, 3, 200, plus ? 1 : -1, 1); saveSoon(); }
    else if (i == 4 && (minus || plus)) { stepVal(fuelCal, 70, 130, plus ? 1 : -1, 1); saveSoon(); }
  }
}

// ---------- CRP sensor: the rail pressure the ECU reports, and the volts it is shown as ----------
static void drawCrpCal() {
  subHeader(S_CRPCAL, S_COUNT, false);
  txt(F_LM, FW_VERSION, 311, 18, T.dim, AL_R);
  bool ok; float p = clampf(crpMPa(ok), 0, 999); char b[40];
  if (ok) { crpMn = fminf(crpMn, p); crpMx = fmaxf(crpMx, p); }
  tile(9, 30, 302, 50);
  lab(S_CRPRAIL, LB_TILE, 18, thai ? 47 : 45, T.dim);
  if (ok) { int d = (int)lroundf(p * 10); snprintf(b, sizeof b, "%d.%d", d / 10, d % 10); } else strcpy(b, "--");
  txtVU(F_NL, b, F_LS, "MPa", 18, 72, T.text, T.dim, AL_L);
  lab(S_CRPRANGE, LB_TILE, 303, thai ? 47 : 45, T.dim, AL_R);
  if (crpMn <= crpMx) { int lo = (int)lroundf(crpMn * 10), hi = (int)lroundf(crpMx * 10); snprintf(b, sizeof b, "%d.%d - %d.%d", lo / 10, lo % 10, hi / 10, hi % 10); } else strcpy(b, "-- - --");
  txt(F_UM, b, 303, 70, T.text, AL_R);
  tile(9, 84, 302, 50);
  lab(S_CRPV, LB_TILE, 18, thai ? 101 : 99, T.dim);
  bool ov; float v = metricVal(M_CRP, ov);
  if (ov) { int cv = (int)lroundf(clampf(v, 0, 99.99f) * 100); snprintf(b, sizeof b, "%d.%02d", cv / 100, cv % 100); } else strcpy(b, "--");
  txtVU(F_NL, b, F_LS, "V", 18, 126, T.accL, T.dim, AL_L);
  uint8_t cp = crpPid(); txt(F_UM, cp == 0x23 ? "PID 23" : cp == 0x59 ? "PID 59" : "", 303, 124, T.dim, AL_R);
  snprintf(b, sizeof b, "%d.%02d - 4.50 V = 0 - %d MPa", crpV0 / 100, crpV0 % 100, crpFs);      // the line the volts follow
  txt(F_UM, b, 160, 156, T.dim, AL_C);
  StrId st = S_CRPMOVE; uint16_t col = T.good;
  if (!demoMode && linkState != 2) { st = S_CRPNOLINK; col = T.warn; }
  else if (!demoMode && !crpHave()) { st = S_CRPNOPID; col = T.warn; }
  else if (!ok) { st = S_CRPWAIT; col = T.dim; }
  tile(9, 171, 302, 32, 8);
  lab(st, LB_ROW, 160, thai ? 192 : 190, col, AL_C, 290);
  chipId(S_CRPRESET, 9, 210, 146, 22, false); chipId(S_CRPCALB, 165, 210, 146, 22, false);
}
static void tapCrpCal(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { savePrefs(); nav(PG_SETUP2); return; }
  if (hit(x, y, 9, 210, 146, 22)) { crpMn = 1e9f; crpMx = -1e9f; return; }
  if (hit(x, y, 165, 210, 146, 22)) { nav(PG_CRPCAL); return; }
}

// ---------- CRP calibration: the two-point line from pressure to sensor volts, a trim, and the PID ----------
static const int CC_Y0 = 32, CC_H = 29;
static void crpCalRow(int i) {
  int y = CC_Y0 + i * CC_H, h = CC_H; char b[16]; if (offBand(y, y + h)) return;
  switch (i) {
    case 0: rowLabel(y, h, S_CRPFS, S_CRPFSD, true); snprintf(b, sizeof b, "%d", crpFs); stepBtns(y, h, b, "MPa"); break;
    case 1: rowLabel(y, h, S_CRPV0, S_CRPV0D, true); snprintf(b, sizeof b, "%d.%02d", crpV0 / 100, crpV0 % 100); stepBtns(y, h, b, "V"); break;
    case 2: rowLabel(y, h, S_CRPMETER, S_CRPMETERD, true); snprintf(b, sizeof b, "%d.%02d", crpMeter / 100, crpMeter % 100); stepBtns(y, h, b, "V"); break;
    case 3: rowLabel(y, h, S_CRPTRIM, S_CRPTRIMD, true); snprintf(b, sizeof b, "%d", crpTrim); stepBtns(y, h, b, "%"); break;
    case 4:
      rowLabel(y, h, S_CRPPID, S_CRPPIDD, true);
      chipS("-", 164, y + 4, 30, h - 9, false); chipS("+", 281, y + 4, 30, h - 9, false);
      if (crpSrc == 0) lab(S_AUTO, LB_BTNM, 237, y + (h >> 1) + (thai ? 6 : 5), T.text, AL_C); else txt(F_UM, crpSrc == 1 ? "0x23" : "0x59", 237, y + (h >> 1) + 5, T.text, AL_C);
      break;
  }
}
static void drawCrpCalib() {
  subHeader(S_CRPCALT, S_COUNT, false);
  txt(F_LM, FW_VERSION, 311, 18, T.dim, AL_R);
  for (int i = 0; i < 5; i++) crpCalRow(i);
  bool o1, o2; float p = clampf(crpMPa(o1), 0, 999), v = metricVal(M_CRP, o2); char b[40];
  tile(9, 181, 302, 25, 8);                                                 // what the settings give right now, or the answer to Match meter
  if (crpMsg && millis() - crpMsgAt < 2500) lab(crpMsg == 1 ? S_CRPAPPLIED : S_CRPNEEDP, LB_ROW, 160, thai ? 198 : 197, crpMsg == 1 ? T.good : T.warn, AL_C, 290);
  else {
    if (o1 && o2) { int d = (int)lroundf(p * 10), cv = (int)lroundf(clampf(v, 0, 99.99f) * 100); snprintf(b, sizeof b, "%d.%d MPa = %d.%02d V", d / 10, d % 10, cv / 100, cv % 100); }
    else strcpy(b, "-- MPa = -- V");
    txt(F_UM, b, 160, 198, T.accL, AL_C);
  }
  chipId(S_CRPDEF, 9, 210, 146, 22, false); chipId(S_CRPMATCH, 165, 210, 146, 22, false);
}
static void tapCrpCalib(int x, int y, bool first) {
  if (first) {
    if (hitBack(x, y)) { savePrefs(); nav(PG_CRP); return; }
    if (hit(x, y, 9, 210, 146, 22)) { crpFs = 180; crpV0 = 50; crpTrim = 100; crpSrc = 0; updateWants(); saveSoon(); return; }
    if (hit(x, y, 165, 210, 146, 22)) {                                       // the owner's meter says crpMeter at this very moment: pick the full scale that gives that volts at the pressure now
      bool o; float p = crpMPa(o);
      if (!o || p < 5 || crpMeter <= crpV0 + 5) crpMsg = 2;
      else { crpFs = clampi((int)lroundf((CRP_VTOP - crpV0) * p / (crpMeter - crpV0)), 50, 400); crpMsg = 1; saveSoon(); }
      crpMsgAt = millis(); return;
    }
  }
  for (int i = 0; i < 5; i++) {
    int ry = CC_Y0 + i * CC_H + 4, rh = CC_H - 9;
    if (y < ry || y >= ry + rh) continue;
    bool minus = hit(x, y, 164, ry, 30, rh), plus = hit(x, y, 281, ry, 30, rh); int d = plus ? 1 : -1;
    if (!minus && !plus) break;
    if (i == 0) stepVal(crpFs, 50, 400, d, 10);
    else if (i == 1) stepVal(crpV0, 0, 200, d, 5);
    else if (i == 2) stepVal(crpMeter, 50, 450, d, 1);
    else if (i == 3) stepVal(crpTrim, 50, 150, d, 1);
    else if (first) { crpSrc = (uint8_t)((crpSrc + (plus ? 1 : 2)) % 3); updateWants(); }
    saveSoon();
    break;
  }
}

// ---------- bus page (v1.3.0) ----------
static void linkModeSet(uint8_t m, bool keep) {                      // OBD-II over the CAN / K-line modules <-> Honda K-line table protocol (the K-line modules sit on the CN1 pins: the CAN pin choice goes back to its own pads)
  if (m > 3) m = 0;
  klO2Pick = false;                                                 // v1.5.9: leaving the K-line page by a connection chip ends the O2 pick mode too
  klAuto = !keep && m == 1;                                        // v1.5.11: keep = false: the search switches, for this run only
  if (m == linkMode) return;
  if (m == 1 || m == 2) canPinSel = 0;                             // v1.5.1: YAMAHA K-LINE uses the same K-line board on the CN1 pins; YAMAHA CAN keeps the owner's CAN pin choice
  if (dashMain == 1 && (m == 1 || linkMode == 1)) dashMain = 0;    // 1 means the trip in the K-line mode, CRP volts in the others
  linkMode = m;
  carBuf[0] = 0; vinBuf[0] = 0; memset(psup, 0, sizeof psup); engineRan = false; klT11n = 0; klLastN = -2; klScanReset(); klVwReset(); klIdN = 0; klOk = 0; klBad = 0; klRate = 0;
  yKReset(); yCReset();                                            // (the drivers / pins: the task that runs the new mode releases the old ones first: linkDown() in klRun / yamahaRun / yamahaCanRun / the OBD-II reconnect)
  autoModel = -1; autoBike = m == 1; ecuDieselKnown = ecuDiesel = ecuHybrid = false;      // a K-line link is a Honda bike, OBD-II is whatever the VIN says; a model picked by the owner stays, with its tank and shift light
  if (vehModel < 0) vehDefaults(autoBike, true);
  autoSlots();
  linkState = 1; reconnectReq = true;
  logVehicleChanged(true);                                         // v1.5.2: the log stays until the other link has found its vehicle
  if (keep) savePrefs();
  updateWants(); redraw = true;
}
static void hkStep() {                                              // v1.5.11, loop(): the search found a Honda K-line ECU -> the Honda mode; it has gone -> the search again
  static int tk = 0, sh = 0;                                       // the bike's own tank / shift light meanwhile (going back resets them to a car's)
  if (hkFound) { hkFound = false; if (linkMode == 0 && linkState != 2 && !demoMode && !canPinSel && !hkCar()) { linkModeSet(1, false); if (tk && vehModel < 0) { tankL = tk; shiftRpm = sh; } } }
  if (hkGone) { hkGone = false; if (linkMode == 1 && klAuto && linkState != 2 && !demoMode) { tk = tankL; sh = shiftRpm; linkModeSet(0, false); } }
}
static const uint16_t KL_CYAN = 0x07FF;                              // the picked O2 byte
static const int O2C_X = 84, O2C_W = 62;                             // the "Set O2" chip in the ECU ID row
static bool klO2Chip() { return klO2 || klO2Pick || (klSt == 2 ? klT11n >= 14 : klScanDone && klVwCnt); }     // there are bytes to pick from, or a pick to clear
static int klT11X(const uint8_t* t, int from, int i) { char q[32]; hexBytes(q, sizeof q, t + from, i - from); if (i > from) strcat(q, " "); return 18 + textW(F_UM, q); }     // x of byte i in a row of the live table that starts with byte "from"
static void klT11Row(const uint8_t* t, int from, int n, int by) {    // up to 9 bytes of the live table 0x11, the picked one in its colour
  char b[32]; const uint16_t w = klO2; const int k = (w >> 8) == 0x11 ? (w & 255) : -1;
  if (k < from || k >= from + n) { hexBytes(b, sizeof b, t + from, n); txt(F_UM, b, 18, by, T.text); return; }
  if (k > from) { hexBytes(b, sizeof b, t + from, k - from); txt(F_UM, b, 18, by, T.text); }
  hexBytes(b, sizeof b, t + k, 1); txt(F_UM, b, klT11X(t, from, k), by, KL_CYAN);
  if (k + 1 < from + n) { hexBytes(b, sizeof b, t + k + 1, from + n - k - 1); txt(F_UM, b, klT11X(t, from, k + 1), by, T.text); }
}
static void drawKline() {
  subHeader(S_KLINE, S_OBD2, true);
  char b[48]; bool up = klSt == 2, x17 = klSt == 4 && !demoMode && !mfbActive();     // x17: EXPERIMENTAL, live from table 0x17
  halo(9, 32, 302, 26, 9, T.acc, 2);
  rr(9, 32, 302, 26, 9, T.panel2, T.acc);
  txt(F_UM, "HONDA K-LINE  10400", 19, 49, T.text);
  if (x17) txt(F_UM, "T17 (experimental)", 303, 49, T.warn, AL_R);
  else lab(demoMode ? S_DEMO : up ? S_CONNECTED : S_CONNECTING, LB_TILE, 303, tby(48), demoMode ? T.warn : up ? T.good : T.warn, AL_R);
  tile(9, 64, 302, 54);
  lab(S_KLTABLE, LB_TILE, 18, tby(77), T.dim);
  if (up) { snprintf(b, sizeof b, "%u/s", (unsigned)klRate); txt(F_UM, b, 303, 78, T.text, AL_R); }
  else if (x17) { snprintf(b, sizeof b, "T17 %u/s", (unsigned)klRate); txt(F_UM, b, 303, 78, T.text, AL_R); }
  else { int16_t ln = klLastN; if (ln >= 0) snprintf(b, sizeof b, "n=%d", (int)ln); txt(F_UM, ln == -1 ? "none" : ln >= 0 ? b : "--", 303, 78, ln == -2 ? T.dim : T.warn, AL_R); }   // v1.4.7: why the live table is not taken (no answer / its length)
  uint8_t n = klT11n; uint8_t t[24]; memcpy(t, klT11, sizeof t);
  if (n >= 14 && up) {
    klT11Row(t, 0, 9, 96); klT11Row(t, 9, n > 18 ? 9 : n - 9, 110);
  } else if (!up && klScanDone) {                                    // v1.4.8: the table scan: tables with data "Txx:len", sorted, 6 a line, 2 lines
    int tot = klScanCnt, cap = klScanInc ? 11 : 12, sh = tot > cap ? cap - 1 : tot, k = 0, ln = 0; char ln2[2][48] = {"", ""};
    for (int q = 1; q < 256 && k < sh; q++) { int16_t l = klScanLen[q]; if (l > 0) { char it[10]; snprintf(it, sizeof it, "T%02X:%d", q, (int)l); ln = k / 6; if (ln2[ln][0]) strcat(ln2[ln], " "); strcat(ln2[ln], it); k++; } }
    if (tot > sh) { char it[10]; snprintf(it, sizeof it, "+%d", tot - sh); ln = k / 6; if (ln2[ln][0]) strcat(ln2[ln], " "); strcat(ln2[ln], it); k++; }
    if (klScanInc && tot) { ln = k / 6; if (ln2[ln][0]) strcat(ln2[ln], " "); strcat(ln2[ln], "cut"); }   // stopped after 16 silent tables: the rest not asked
    if (!tot) txt(F_UM, klScanInc ? "scan: no data tables (cut)" : "scan: no data tables", 18, 96, T.warn);
    else { txt(F_UM, ln2[0], 18, 96, T.accL); if (ln2[1][0]) txt(F_UM, ln2[1], 18, 110, T.accL); }
  } else if (!up && klScanCur >= 0) { snprintf(b, sizeof b, "scan T%02X ...", (int)klScanCur); txt(F_UM, b, 18, 96, T.dim); }
  else txt(F_UM, "-- -- -- -- -- -- -- -- --", 18, 96, T.dim);
  tile(9, 122, 302, 56);
  KlLive v; bool have = up && n >= 14 && klDecode(t, n, v); uint8_t vc = klVwCnt;
  if (have) {
    snprintf(b, sizeof b, "RPM %d   KMH %d   TPS %d%%   MAP %d", v.rpm, v.spd, (int)lroundf(fminf(v.tps, 100.0f)), v.map); txt(F_UM, b, 18, 141, T.accL);
    int bv = (int)lroundf(v.batt * 10); snprintf(b, sizeof b, "ECT %d   IAT %d   BATT %d.%dV", v.ect, v.iat, bv / 10, bv % 10); txt(F_UM, b, 18, 157, T.text);
    if (v.injOk || v.ignOk) {
      int ij = (int)lroundf(v.inj * 100), ig = (int)lroundf(v.ign * 10);
      snprintf(b, sizeof b, "INJ %d.%02d ms   IGN %s%d.%d", ij / 100, ij % 100, ig < 0 ? "-" : "", abs(ig) / 10, abs(ig) % 10); txt(F_UM, b, 18, 173, T.text);
    }
  } else if (!up && klScanDone && vc) {                              // v1.4.9: the selected data table, live, raw: 16 bytes a row on a fixed grid, the bytes changed since the last round in warn colour
    int s = klVwSel % vc, L = klVwN[s], pg = L > 32 ? (klVwPg & 1) : 0, i0 = pg * 32; bool ch = klVwPS == s;
    uint8_t d[36], pd[36]; memcpy(d, klVw[s], 36); memcpy(pd, klVwPrev, 36);
    Kl17 g; bool gs = x17 && klVwT[s] == 0x17 && klDecodeT17(d, L, g);
    if (gs) {                                                        // the experimental reading of the bytes below (its rate: the box above)
      char q[3][8] = {"--", "--", "--"}; if (g.rpmOk) snprintf(q[0], 8, "%d", g.rpm); if (g.tpsOk) snprintf(q[1], 8, "%d", (int)lroundf(g.tps)); if (g.ectOk) snprintf(q[2], 8, "%d", g.ect);
      snprintf(b, sizeof b, "T17 guess: RPM %s  TPS %s  ECT %s", q[0], q[1], q[2]);
    } else if (x17) snprintf(b, sizeof b, L > 32 ? "T%02X n=%d p%d/2" : "T%02X n=%d", klVwT[s], L, pg + 1);     // (refreshed every few seconds only)
    else if (L > 32) snprintf(b, sizeof b, "T%02X n=%d r=%u/s p%d/2", klVwT[s], L, (unsigned)klVwRate, pg + 1); else snprintf(b, sizeof b, "T%02X n=%d r=%u/s", klVwT[s], L, (unsigned)klVwRate);
    txt(F_UM, b, 18, 141, T.accL);
    snprintf(b, sizeof b, "%d/%d", s + 1, (int)vc); txt(F_UM, b, 303, 141, T.dim, AL_R);
    for (int i = i0; i < L && i < i0 + 32; i++) { char h[4]; snprintf(h, sizeof h, "%02X", d[i]); int k = i - i0; txt(F_UM, h, 18 + (k % 16) * 17, k < 16 ? 157 : 173, klO2 == (klVwT[s] << 8 | i) ? KL_CYAN : ch && d[i] != pd[i] ? T.warn : T.text); }
    if (!L) txt(F_UM, "(empty)", 18, 157, T.dim);
    if (gs) {                                                        // battery / injector / ignition: right of the last bytes, if they leave the room
      char q[3][8] = {"--", "--", "--"}; if (g.battOk) snprintf(q[0], 8, "%.1f", g.batt); if (g.injOk) snprintf(q[1], 8, "%.2f", g.inj); if (g.ignOk) snprintf(q[2], 8, "%.1f", g.ign);
      snprintf(b, sizeof b, "BATT %s  INJ %s  IGN %s", q[0], q[1], q[2]);
      if (303 - textW(F_UM, b) > 18 + (L - 16) * 17 + 4) txt(F_UM, b, 303, 173, T.accL, AL_R);
    }
  } else if (!up && klScanDone && klScanBn) {                        // v1.4.8: the largest table with data, raw (its layout is not known: not decoded)
    int k = 0; for (int j = 1; j < klScanBn; j++) if (klScanLen[klScanT[j]] > klScanLen[klScanT[k]]) k = j;
    int L = klScanLen[klScanT[k]]; if (L > 12) L = 12; uint8_t sb[12]; memcpy(sb, klScanB[k], 12);
    char h[40]; hexBytes(h, sizeof h, sb, L > 9 ? 9 : L); snprintf(b, sizeof b, "T%02X: %s", klScanT[k], h); txt(F_UM, b, 18, 141, T.accL);
    if (L > 9) { hexBytes(b, sizeof b, sb + 9, L - 9); txt(F_UM, b, 18 + textW(F_UM, "T00: "), 157, T.text); }
  } else { txt(F_UM, "RPM --   KMH --   TPS --   MAP --", 18, 141, T.dim); txt(F_UM, "ECT --   IAT --   BATT --", 18, 157, T.dim); }
  tile(9, 182, 302, 24, 8);
  lab(S_KLECU, LB_TILE, 18, tby(197), T.dim);
  if (klIdN) { uint8_t id[10]; memcpy(id, klId, sizeof id); hexBytes(b, sizeof b, id, klIdN > 8 ? 8 : klIdN); txt(F_UM, b, 303, 198, T.text, AL_R); } else txt(F_UM, "--", 303, 198, T.dim, AL_R);
  const uint16_t o2 = klO2; const bool pick = klO2Pick;
  if (klO2Chip()) chipS(pick ? "Cancel" : o2 ? "Clear O2" : "Set O2", O2C_X, 184, O2C_W, 20, pick);
  StrId st = S_KLWAIT; uint16_t col = T.dim;
  if (demoMode) { st = S_DEMO; col = T.warn; } else if (mfbActive()) { st = S_APPLINK; col = T.accL; } else if (klSt == 2 && klRate > 0) { st = S_KLOKMSG; col = T.good; } else if (klSt == 3) { st = S_KLNONE; col = T.warn; }
  tile(9, 210, 302, 26, 8);
  if (pick) { txt(F_UM, up ? "Tap the O2 byte" : "Tap the O2 byte  (n/n: next table)", 160, 227, T.warn, AL_C); return; }
  if (o2 && !demoMode && !mfbActive() && (up || x17 || klO2Fresh())) {      // the picked byte: volts, and the AFR as the Dash shows it
    char vt[12] = "--", at[12] = "--"; float a; uint32_t t0; const bool f = klO2Fresh();
    if (f) snprintf(vt, sizeof vt, "%.2f V", klO2V); if (f && afrRead(a, t0) == AK_O2) snprintf(at, sizeof at, "~%.1f", a);
    snprintf(b, sizeof b, "O2: T%02X[%d] %s  AFR %s", o2 >> 8, o2 & 255, vt, at); txt(F_UM, b, 160, 227, f ? KL_CYAN : T.warn, AL_C); return;
  }
  if (x17) { txt(F_UM, "T17 live (experimental)", 18, 227, T.warn); txt(F_UM, "O2: not picked", 303, 227, T.dim, AL_R); return; }
  if (st == S_KLNONE && klLastN >= 0) {                              // the wire is fine: the ECU does answer table 0x11, but with no usable data ("check K wire" would be the wrong advice)
    if (klLastN) snprintf(b, sizeof b, "ECU answers, but table 11 is short (n=%d)", (int)klLastN); else strcpy(b, "ECU answers, but table 11 is empty (n=0)");
    txt(F_UM, b, 160, 227, col, AL_C); return;
  }
  lab(st, LB_ROW, 160, thai ? 227 : 226, col, AL_C, 290);
}
static int klO2Hit(int x, int y) {                                   // the byte under the finger: table << 8 | index, -1 = none (the places are those of drawKline())
  if (klSt == 2) {                                                   // the live table 0x11: 9 bytes a row
    const int n = klT11n; uint8_t t[24]; memcpy(t, klT11, sizeof t);
    if (n < 14 || y < 85 || y >= 115) return -1;
    const int f = y < 100 ? 0 : 9, e = min(n, f + 9);
    for (int i = f; i < e; i++) if (x >= klT11X(t, f, i) - 2 && x < klT11X(t, f, i + 1) - 2) return 0x1100 | i;
    return -1;
  }
  const uint8_t c = klVwCnt; if (!c || !klScanDone || y < 146 || y >= 178 || x < 17 || x >= 17 + 16 * 17) return -1;      // the viewer: 16 bytes a row, 17 px each
  const int s = klVwSel % c, L = klVwN[s], i = (L > 32 ? (klVwPg & 1) * 32 : 0) + (y < 162 ? 0 : 16) + (x - 17) / 17;
  return i < L ? klVwT[s] << 8 | i : -1;
}
static void tapKline(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (hit(x, y, 247, 4, 64, 20)) { linkModeSet(0); return; }
  if (klO2Chip() && hit(x, y, O2C_X - 4, 181, O2C_W + 8, 27)) {      // v1.5.9: Set O2 -> Cancel; a pick -> cleared
    if (!klO2Pick && klO2) { klO2Set(0); saveSoon(); } else klO2Pick = !klO2Pick;
    redraw = true; return;
  }
  if (klO2Pick) {
    const int w = klO2Hit(x, y);
    if (w >= 0) { afrO2f = 0; klO2Set((uint16_t)w); klO2Pick = false; saveSoon(); redraw = true; return; }
    if (hit(x, y, 9, 122, 302, 56) && !(x >= 255 && y < 146)) return;      // only a byte, or the "n/n" corner (the next table)
  }
  uint8_t c = klVwCnt; if (!c || !klScanDone || klSt == 2) return;   // v1.4.9: the raw viewer is on screen
  if (hit(x, y, 9, 122, 302, 56)) { klVwSel = (uint8_t)((klVwSel + 1) % c); klVwPg = 0; redraw = true; }   // the live tile: the next table
  else if (hit(x, y, 9, 210, 151, 26)) { klVwPg = klVwPg ^ 1; redraw = true; }                           // the left half of the status tile: page 1 / 2 (bytes 33..)
}
// ---------- v1.5.1: the YAMAHA pages (Bus page in the modes 2 / 3): ASCII only, the same back button and "OBD-II" chip as the Honda page ----------
struct YBox { int x, y, w, h; };
static const YBox YB_VAR = {9, 30, 70, 20}, YB_PIN = {83, 30, 50, 20}, YB_RATE = {9, 30, 56, 20}, YB_CLR = {69, 30, 56, 20}, YB_HONDA = {175, 30, 64, 20}, YB_OTHER = {243, 30, 68, 20};
static const YBox YB_BUSYC = {205, 164, 98, 18}, YB_BUSYK = {205, 185, 98, 18};      // Bus page (OBD-II): the two YAMAHA chips in the pins tile, beside the CAN / K-LINE pin rows
static const YBox YB_CTAB = {9, 80, 302, 126};                       // the CAN table: a tap = next page
static bool yHit(int x, int y, const YBox& b) { return hit(x, y, b.x, b.y, b.w, b.h); }
static void yChip(const char* s, const YBox& b, bool on) { chipS(s, b.x, b.y, b.w, b.h, on); }
static void yHeader(const char* t) {                                 // subHeader with an ASCII title (no new Thai strings)
  if (offBand(0, 32)) return;
  chipBox(9, 4, 64, 20, false); chevron(22, 14, -1, T.text); lab(S_BACK, LB_BTNM, 46, chipBy(4, 20), T.text, AL_C, 44);
  txt(F_UM, t, 160, 19, T.text, AL_C);                               // (F_UM: the ASCII font every new v1.5.1 text uses)
  chipId(S_OBD2, 247, 4, 64, 20, false);
  if (appLinked()) appSyncMark(232.0f, 14.0f);
}
static const char* yName(uint8_t c) { static const char* const N[6] = {"V1 10400", "V2 10400", "V3 10400", "V1 9600", "V2 9600", "V3 9600"}; return N[c % 6]; }
static void yStatus(char* b, size_t n, uint16_t& col) {
  uint8_t st = ySt, c = yCur % 6, sp = yStep; char e[24];
  col = st == Y_OK ? T.good : (st == Y_NOANS || st == Y_BADCK || st == Y_NEG || st == Y_LOST) ? T.warn : (st == Y_BYTES || st == Y_OTHER || st == Y_HEARD) ? T.accL : T.dim;
  if (demoMode || st == Y_DEMO) { snprintf(b, n, "DEMO: K-line idle"); col = T.warn; return; }
  if (st == Y_APP) { snprintf(b, n, "app has the K-line"); col = T.accL; return; }
  if (st == Y_IDLE) { snprintf(b, n, "%s: waiting", yName(yCombo)); return; }
  switch (st) {
    case Y_WAKE: strcpy(e, "wake"); break; case Y_TX: strcpy(e, "tx"); break; case Y_OK: strcpy(e, "ok"); break; case Y_NOANS: strcpy(e, "no answer"); break;
    case Y_BADCK: strcpy(e, "bad cksum"); break; case Y_NEG: snprintf(e, sizeof e, "neg 7F %02X", (unsigned)yNeg); break; case Y_BYTES: strcpy(e, "bytes, no frame"); break;
    case Y_OTHER: strcpy(e, "other frame"); break; case Y_LISTEN: strcpy(e, "listening"); break; case Y_HEARD: strcpy(e, "bytes heard"); break; case Y_LOST: strcpy(e, "lost"); break;
    default: strcpy(e, "--");
  }
  snprintf(b, n, "%s %s: %s", c % 3 == 2 ? "V3" : c % 3 == 1 ? "V2" : "V1", c % 3 == 2 ? "listen" : sp == 1 ? "live" : sp == 2 ? "DTC" : "init", e);
}
static void yDecode(const uint8_t* v, int n, char* l1, char* l2, size_t cap) {   // the Mio GT 115 hobby decoder: a guess, drawn on the YAMAHA K-LINE page only (never a gauge value)
  if (n < 14) { snprintf(l1, cap, "RPM --  TPS --  ECT --  IAT --"); snprintf(l2, cap, "MAP --  BATT --  INJ --  IGN --"); return; }
  int tps = (int)lroundf(v[2] * 100.0f / 255.0f), bt = v[7], inj = (v[9] << 8) | v[10];
  snprintf(l1, cap, "RPM %u  TPS %d%%  ECT %d  IAT %d", (unsigned)((v[0] << 8) | v[1]), tps, (int)v[3] - 40, (int)v[4] - 40);
  snprintf(l2, cap, "MAP %u  BATT %d.%dV  INJ %d.%02dms  IGN %d", (unsigned)v[5], bt / 10, bt % 10, inj / 100, inj % 100, (int)v[11] - 10);
}
static void drawYamahaK() {
  yHeader("YAMAHA K-LINE");
  char b[64]; uint16_t col;
  yChip(yName(yCombo), YB_VAR, false); yChip(yPin ? "PIN" : "AUTO", YB_PIN, yPin); yChip("HONDA", YB_HONDA, false); yChip("Y-CAN", YB_OTHER, false);
  tile(9, 54, 302, 40, 8);
  yStatus(b, sizeof b, col); txt(F_UM, b, 18, 69, col);
  { uint8_t sg = yStage; static const char* const SG[3] = {"wake", "init", "live"}; int x = 303;
    for (int i = 2; i >= 0; i--) { txt(F_UM, SG[i], x, 69, sg == i + 1 ? T.accL : T.dim, AL_R); x -= textW(F_UM, SG[i]) + 7; } }
  snprintf(b, sizeof b, "try %lu  ok %lu  %u/s", (unsigned long)yAtt, (unsigned long)yOkN, (unsigned)yRate); txt(F_UM, b, 18, 86, T.text);
  txt(F_UM, "K 27/22", 303, 86, T.dim, AL_R);
  tile(9, 98, 302, 72, 8);
  uint8_t tn = yTxN, rn = yRxN, pn = yRxPN, tx[20], rx[24], px[24]; memcpy(tx, yTx, sizeof tx); memcpy(rx, yRx, sizeof rx); memcpy(px, yRxP, sizeof px);
  tn = tn > 16 ? 16 : tn; rn = rn > 24 ? 24 : rn; pn = pn > 24 ? 24 : pn;
  { char h[52]; hexBytes(h, sizeof h, tx, tn > 8 ? 8 : tn); snprintf(b, sizeof b, "TX  %s", tn ? h : "--"); txt(F_UM, b, 18, 112, tn ? T.text : T.dim); }
  snprintf(b, sizeof b, "RX %u", (unsigned)rn); txt(F_UM, b, 303, 112, rn ? T.accL : T.dim, AL_R);
  for (int i = 0; i < rn; i++) { char h[4]; snprintf(h, sizeof h, "%02X", rx[i]); txt(F_UM, h, 18 + (i % 16) * 17, i < 16 ? 129 : 145, i < pn && px[i] != rx[i] ? T.warn : T.text); }
  if (!rn) txt(F_UM, "-- (any byte after a wake shows here)", 18, 129, T.dim);
  { uint8_t dn = yDtcN, dd[16]; memcpy(dd, yDtc, sizeof dd); if (dn > 12) dn = 12; char h[52]; hexBytes(h, sizeof h, dd, dn);
    snprintf(b, sizeof b, "DTC %s", dn ? h : yDtcHad ? "no answer" : "--"); txt(F_UM, b, 18, 162, dn ? T.text : T.dim); }
  tile(9, 174, 302, 62, 8);
  txt(F_UM, "Y? (unverified, Mio GT layout)", 18, 188, T.dim);
  uint8_t ln = yLiveN, v[20]; memcpy(v, yLive, sizeof v); char b2[64];
  yDecode(v, ln, b, b2, sizeof b); txt(F_UM, b, 18, 205, T.dim); txt(F_UM, b2, 18, 222, T.dim);
}
static void tapYamahaK(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (hit(x, y, 247, 4, 64, 20)) { linkModeSet(0); return; }
  if (yHit(x, y, YB_HONDA)) { linkModeSet(1); return; }
  if (yHit(x, y, YB_OTHER)) { linkModeSet(3); return; }
  if (yHit(x, y, YB_VAR)) { yCombo = (uint8_t)((yCombo + 1) % 6); yPin = true; redraw = true; return; }   // a picked variant stays (pinned) until AUTO
  if (yHit(x, y, YB_PIN)) { yPin = !yPin; redraw = true; return; }
}
static int yCSorted(uint8_t* ord) {                                 // the table in ID order: 11-bit IDs first, then 29-bit, each by number (the task keeps them in arrival order)
  int n = yCN; if (n > YC_MAX) n = YC_MAX;
  for (int i = 0; i < n; i++) ord[i] = (uint8_t)i;
  auto key = [](int i) { return ((uint64_t)yC[i].ext << 32) | yC[i].id; };
  for (int i = 1; i < n; i++) { uint8_t t = ord[i]; int j = i; while (j > 0 && key(ord[j - 1]) > key(t)) { ord[j] = ord[j - 1]; j--; } ord[j] = t; }
  return n;
}
static void drawYamahaCan() {
  yHeader("YAMAHA CAN");
  char b[64]; uint32_t now = millis(); uint8_t rt = yCRate % 4;
  yChip(YC_RN[rt], YB_RATE, false); yChip("CLEAR", YB_CLR, false); yChip("HONDA", YB_HONDA, false); yChip("Y-K", YB_OTHER, false);
  int n = yCN; if (n > YC_MAX) n = YC_MAX;
  int pages = n ? (n + 7) / 8 : 1, pg = yCPg % pages;
  tile(9, 54, 302, 22, 8);
  uint32_t dr = yCDrop;
  if (dr) snprintf(b, sizeof b, "%s  fps %u  ids %d  +%lu", YC_RN[rt], (unsigned)yCFps, n, (unsigned long)(dr > 999 ? 999 : dr)); else snprintf(b, sizeof b, "%s  fps %u  ids %d", YC_RN[rt], (unsigned)yCFps, n);
  txt(F_UM, b, 18, 69, T.text);
  snprintf(b, sizeof b, "%d/%d", pg + 1, pages); txt(F_UM, b, 303, 69, T.dim, AL_R);
  tile(YB_CTAB.x, YB_CTAB.y, YB_CTAB.w, YB_CTAB.h, 8);
  uint8_t ord[YC_MAX]; n = yCSorted(ord);
  for (int r = 0; r < 8; r++) {
    int k = pg * 8 + r; if (k >= n) break;
    YCan e = yC[ord[k]]; int y = 94 + r * 15; if (offText(F_UM, y)) continue;
    snprintf(b, sizeof b, e.ext ? "%08lX" : "%03lX", (unsigned long)e.id); txt(F_UM, b, 16, y, e.ext ? T.accL : T.text);
    snprintf(b, sizeof b, "%u", (unsigned)e.dlc); txt(F_UM, b, 66, y, T.dim);
    bool fresh = now - e.tChg < 1500;
    for (int j = 0; j < e.dlc && j < 8; j++) { snprintf(b, sizeof b, "%02X", e.d[j]); txt(F_UM, b, 82 + j * 17, y, fresh && (e.chg >> j & 1) ? T.warn : T.text); }
    if (e.cnt < 1000) snprintf(b, sizeof b, "%lu", (unsigned long)e.cnt); else snprintf(b, sizeof b, "%luk", (unsigned long)(e.cnt / 1000 > 999 ? 999 : e.cnt / 1000));
    txt(F_UM, b, 262, y, T.dim, AL_R);
    snprintf(b, sizeof b, "%u", (unsigned)(e.rate > 999 ? 999 : e.rate)); txt(F_UM, b, 303, y, T.text, AL_R);
  }
  if (!n) { txt(F_UM, "ID", 16, 94, T.dim); txt(F_UM, "bytes", 82, 94, T.dim); txt(F_UM, "count", 262, 94, T.dim, AL_R); txt(F_UM, "/s", 303, 94, T.dim, AL_R); txt(F_UM, "(no frame yet)", 16, 109, T.dim); }
  tile(9, 210, 302, 26, 8);
  uint8_t st = yCSt;
  if (demoMode || st == 4) txt(F_UM, "DEMO: CAN idle", 160, 227, T.warn, AL_C);
  else if (st == 3) txt(F_UM, "CAN driver failed (pins?)", 160, 227, T.warn, AL_C);
  else if (st == 2) txt(F_UM, "no frames: check wiring / bit rate", 160, 227, T.warn, AL_C);
  else txt(F_UM, "listen only. OBD-II cars: use OBD-II mode", 160, 227, st == 1 ? T.good : T.dim, AL_C);
}
static void tapYamahaCan(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (hit(x, y, 247, 4, 64, 20)) { linkModeSet(0); return; }
  if (yHit(x, y, YB_HONDA)) { linkModeSet(1); return; }
  if (yHit(x, y, YB_OTHER)) { linkModeSet(2); return; }
  if (yHit(x, y, YB_RATE)) { yCRate = (uint8_t)((yCRate + 1) % 4); redraw = true; return; }      // 500k -> 250k -> 1M -> 125k: the task starts the driver again
  if (yHit(x, y, YB_CLR)) { yCClr = true; yCPg = 0; redraw = true; return; }
  if (yHit(x, y, YB_CTAB)) { int n = yCN, p = n ? (n + 7) / 8 : 1; yCPg = (uint8_t)((yCPg + 1) % p); redraw = true; return; }
}
static void drawBus() {                                              // OBD-II over the CAN / K-line modules: what the gauge found and how fast the car answers
  if (linkMode == 1) { drawKline(); return; }
  if (linkMode == 2) { drawYamahaK(); return; }                      // v1.5.1
  if (linkMode == 3) { drawYamahaCan(); return; }
  subHeader(S_BUSTITLE, S_COUNT, false);
  char b[40]; bool up = linkState == 2 && !demoMode;
  halo(9, 32, 196, 26, 9, T.acc, 2);
  rr(9, 32, 196, 26, 9, T.panel2, T.acc);
  txt(F_UM, up ? protoName(protoNum) : "OBD-II", 19, 49, T.text);
  lab(demoMode ? S_DEMO : up ? S_CONNECTED : S_CONNECTING, LB_TILE, 198, tby(48), demoMode ? T.warn : up ? T.good : T.warn, AL_R);
  chipId(S_KLHONDA, 211, 32, 100, 26, false);                        // switch to the Honda K-line table protocol (motorcycles)
  tile(9, 64, 302, 64);
  lab(S_KLECU, LB_TILE, 18, tby(78), T.dim);
  if (up && wEcuId) { snprintf(b, sizeof b, "%lX", (unsigned long)wEcuId); txt(F_UM, b, 303, 79, T.text, AL_R); } else txt(F_UM, "--", 303, 79, T.dim, AL_R);
  lab(S_BUSRATE, LB_TILE, 18, tby(98), T.dim);
  uint16_t ms = obdRpmMs;
  if (up && ms) { snprintf(b, sizeof b, "%u / s", (unsigned)(1000 / ms)); txt(F_UM, b, 303, 99, T.text, AL_R); } else txt(F_UM, "--", 303, 99, T.dim, AL_R);
  lab(S_BUSLAT, LB_TILE, 18, tby(118), T.dim);
  uint16_t rt = wRtt;
  if (up && rt) { snprintf(b, sizeof b, "%u.%u ms", (unsigned)(rt / 10), (unsigned)(rt % 10)); txt(F_UM, b, 303, 119, T.text, AL_R); } else txt(F_UM, "--", 303, 119, T.dim, AL_R);
  tile(9, 132, 302, 74);
  lab(S_BUSPINS, LB_TILE, 18, tby(149), T.dim);
  chipS(canPinSel ? "CN1 27/22" : "GPIO 17/16", 205, 138, 98, 22, canPinSel != 0);              // where the CAN module is plugged: its own pads (default) or the CN1 plug
  snprintf(b, sizeof b, "CAN     TX %d   RX %d", canTxPin(), canRxPin()); txt(F_UM, b, 18, 178, T.text);
  snprintf(b, sizeof b, "K-LINE  TX %d   RX %d", KL_TX, KL_RX); txt(F_UM, b, 18, 196, canPinSel ? T.dim : T.text);
  yChip("YAMAHA CAN", YB_BUSYC, false); yChip("YAMAHA K", YB_BUSYK, false);   // v1.5.1: the experimental YAMAHA modes, beside the CAN / K-LINE pin rows
  StrId st = S_KLOKMSG; uint16_t col = T.good;
  if (demoMode) { st = S_DEMO; col = T.warn; } else if (!up) { st = uiNow > 12000 ? S_BUSNONE : S_KLWAIT; col = uiNow > 12000 ? T.warn : T.dim; }
  tile(9, 210, 302, 26, 8);
  lab(st, LB_ROW, 160, thai ? 227 : 226, col, AL_C, 290);
}
static void tapBus(int x, int y, bool first) {
  if (linkMode == 1) { tapKline(x, y, first); return; }
  if (linkMode == 2) { tapYamahaK(x, y, first); return; }           // v1.5.1
  if (linkMode == 3) { tapYamahaCan(x, y, first); return; }
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (hit(x, y, 211, 32, 100, 26)) { linkModeSet(1); return; }
  if (yHit(x, y, YB_BUSYK)) { linkModeSet(2); return; }
  if (yHit(x, y, YB_BUSYC)) { linkModeSet(3); return; }
  if (hit(x, y, 205, 138, 98, 22)) {                                  // the other pins: the bus is brought up again on them
    canPinSel = canPinSel ? 0 : 1;
    carBuf[0] = 0; vinBuf[0] = 0; memset(psup, 0, sizeof psup); engineRan = false;
    linkState = 1; reconnectReq = true; savePrefs(); updateWants();
  }
}

// ---------- APP page: the Jet Honda APP over Bluetooth LE (opened from the app button on the top bar) ----------
static Page appFrom = PG_DASH;                                       // the page the app button was tapped on: Back returns there
static void drawApp() {
  subHeader(S_APPTTL, S_COUNT, false);
  chipS("BT", 247, 4, 64, 20, appBleOn);                              // Bluetooth on / off (kept in the settings)
  bool lk = appLinked(), busy = mfbBusy(); char b[40];
  StrId st = lk ? S_APPOK : !appBleOn ? S_APPOFF : (!appBleStarted() && millis() > 8000) ? S_APPNOBT : S_APPWAIT;
  uint16_t sc = lk ? T.good : !appBleOn ? T.dim : T.warn;
  if (lk) { halo(9, 32, 302, 26, 9, T.acc, 2); rr(9, 32, 302, 26, 9, T.panel2, T.acc); } else rr(9, 32, 302, 26, 9, T.panel2, T.line);
  syncIcon(27.0f, 45.0f, lk ? T.accL : T.dim, busy ? (float)(uiNow % 1200) * (6.2831853f / 1200.0f) : 0.6f);
  lab(st, LB_BTNM, 46, thai ? 50 : 49, sc, AL_L, 250);
  tile(9, 64, 302, 64);
  lab(S_APPNAME, LB_TILE, 18, tby(78), T.dim);
  txt(F_UM, APP_BLE_NAME, 303, 79, appBleOn ? T.text : T.dim, AL_R);
  lab(S_APPLAST, LB_TILE, 18, tby(98), T.dim);
  if (mfbSeen) { uint32_t ago = millis() - mfbSeenAt; if (ago < 10000) snprintf(b, sizeof b, "%u.%u s", (unsigned)(ago / 1000), (unsigned)(ago % 1000 / 100)); else if (ago < 6000000) snprintf(b, sizeof b, "%u s", (unsigned)(ago / 1000)); else strcpy(b, "--"); txt(F_UM, b, 303, 99, lk ? T.text : T.dim, AL_R); }
  else txt(F_UM, "--", 303, 99, T.dim, AL_R);
  lab(S_APPCOUNT, LB_TILE, 18, tby(118), T.dim);
  if (mfbSeen) { snprintf(b, sizeof b, "%lu", (unsigned long)mfbFrames); txt(F_UM, b, 303, 119, T.text, AL_R); } else txt(F_UM, "--", 303, 119, T.dim, AL_R);
  tile(9, 132, 302, 74);
  lab(S_APPHOW, LB_TILE, 18, tby(146), T.dim);
  lab(S_APPH1, LB_ROW, 18, thai ? 166 : 165, T.text, AL_L, 284);
  lab(S_APPH2, LB_ROW, 18, thai ? 182 : 181, T.text, AL_L, 284);
  lab(S_APPH3, LB_ROW, 18, thai ? 198 : 197, T.dim, AL_L, 284);
  tile(9, 210, 302, 26, 8);
  lab(S_APPBTLINK, LB_ROW, 160, thai ? 227 : 226, T.dim, AL_C, 290);
}
static void tapApp(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(appFrom == PG_APP ? PG_DASH : appFrom); return; }
  if (hit(x, y, 247, 4, 64, 20)) { appBleOn = !appBleOn; saveSoon(); }       // Bluetooth on / off: the server stops advertising at once, a connected phone is let go
}

// ---------- vehicle ----------
static int vehStep = 0, vehBrandSel = 0, vehPg = 0;
static const int VBX[2] = {9, 161};
static const int VPER = 12;                                          // models per page
static int brandCount(int b) { int n = 0; for (int i = 0; i < NMODEL; i++) if (MODELS[i].brand == b) n++; return n; }
static int brandPages(int b) { return max(1, (brandCount(b) + VPER - 1) / VPER); }
static void drawVeh() {
  subHeader(S_VEHICLE, S_COUNT, false);
  if (vehStep == 0) {
    for (int i = 0; i < NBRAND; i++) {
      int x = VBX[i & 1], y = 34 + (i >> 1) * 40; bool cur = vehModel >= 0 && MODELS[vehModel].brand == i;
      if (cur) halo(x, y, 150, 36, 10, T.acc, 3);
      if (cur) rr(x, y, 150, 36, 10, T.panel2, T.acc); else rrG(x, y, 150, 36, 10, TA.panel2, TA.panel, T.line);
      if (i == 6) { txt(F_UL, BRANDS[i], x + 75, y + 17, cur ? T.text : T.accL, AL_C); lab(S_BIKENOTE, LB_TILE, x + 75, y + (thai ? 32 : 30), T.dim, AL_C); }   // motorcycles: OBD-II bikes only
      else txt(F_UL, BRANDS[i], x + 75, y + 24, cur ? T.text : T.accL, AL_C);
    }
    chipId(S_AUTOVIN, VBX[1], 34 + 3 * 40, 150, 36, vehModel < 0);          // the 8th tile
    lab(S_PICKBRAND, LB_TILE, 160, tby(214), T.dim, AL_C);
  } else {
    int pages = brandPages(vehBrandSel); vehPg = constrain(vehPg, 0, pages - 1);
    int r = 0, skip = vehPg * VPER;
    for (int i = 0; i < NMODEL && r < VPER; i++) {
      if (MODELS[i].brand != vehBrandSel) continue;
      if (skip > 0) { skip--; continue; }
      int x = VBX[r & 1], y = 31 + (r >> 1) * 29; bool cur = i == vehModel;
      chipBox(x, y, 150, 26, cur);
      char t[32]; fitText(t, sizeof t, MODELS[i].name, F_UM, 136); txt(F_UM, t, x + 75, y + 18, cur ? T.onacc : T.text, AL_C);
      r++;
    }
    if (pages == 1) { chipArrow(9, 210, 50, 22, -1, false); chipId(S_AUTOVIN, 65, 210, 246, 22, vehModel < 0); }
    else {
      char pg[12]; snprintf(pg, sizeof pg, "%d/%d", vehPg + 1, pages);
      chipArrow(9, 210, 44, 22, -1, false); chipS("<", 57, 210, 34, 22, false); chipS(">", 95, 210, 34, 22, false);
      txt(F_UM, pg, 159, 226, T.dim, AL_C); chipId(S_AUTOVIN, 189, 210, 122, 22, vehModel < 0);
    }
  }
}
static int vehModelAt(int slot) {            // slot-th model on the shown page of the chosen brand
  int r = 0, want = vehPg * VPER + slot;
  for (int i = 0; i < NMODEL; i++) { if (MODELS[i].brand != vehBrandSel) continue; if (r == want) return i; r++; }
  return -1;
}
static void tapVeh(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (vehStep == 0) {
    for (int i = 0; i < NBRAND; i++) if (hit(x, y, VBX[i & 1], 34 + (i >> 1) * 40, 150, 36)) {
      vehBrandSel = i; vehStep = 1; vehPg = 0;
      if (vehModel >= 0 && MODELS[vehModel].brand == i) { int r = 0; for (int k = 0; k < vehModel; k++) if (MODELS[k].brand == i) r++; vehPg = r / VPER; }   // open on the page of the current model
      return;
    }
    if (hit(x, y, VBX[1], 34 + 3 * 40, 150, 36)) { lpClear(); applyVehicle(-1); }
  } else {
    int pages = brandPages(vehBrandSel);
    if (pages == 1) {
      if (hit(x, y, 9, 210, 50, 22)) { vehStep = 0; return; }
      if (hit(x, y, 65, 210, 246, 22)) { lpClear(); applyVehicle(-1); return; }
    } else {
      if (hit(x, y, 9, 210, 44, 22)) { vehStep = 0; return; }
      if (hit(x, y, 57, 210, 34, 22)) { vehPg = (vehPg + pages - 1) % pages; return; }
      if (hit(x, y, 95, 210, 34, 22)) { vehPg = (vehPg + 1) % pages; return; }
      if (hit(x, y, 189, 210, 122, 22)) { lpClear(); applyVehicle(-1); return; }
    }
    for (int r = 0; r < VPER; r++) if (hit(x, y, VBX[r & 1], 31 + (r >> 1) * 29, 150, 26)) { int m = vehModelAt(r); if (m >= 0) applyVehicle(m); return; }
  }
}

// ---------- splash (logo) ----------
static uint32_t splashAt = 0;
static uint32_t splashMs() { return firstRun ? 7000u : 2300u; }
static void drawLogo() {                                       // 200 x 200 artwork at (60, 2)
  int y0 = max(2, bandY0), y1 = min(2 + LOGO_H, bandY1);
  for (int y = y0; y < y1; y++) {
    uint16_t* d = rowPtr(y) + 60; const uint16_t* s = LOGO_PX + (y - 2) * LOGO_W;
    for (int i = 0; i < LOGO_W; i++) d[i] = pgm_read_word(&s[i]);
  }
}
static void drawSplash() {
  drawLogo();
  if (firstRun) {                                  // the language is not chosen yet: show the tip in Thai and in English
    bool t0 = thai;
    thai = true;  lab(S_FIRSTTIP, LB_BTNM, 160, 222, T.warn, AL_C);
    thai = false; lab(S_FIRSTTIP, LB_TILE, 160, 236, T.dim, AL_C);
    thai = t0;
  } else {
    char t[40]; snprintf(t, sizeof t, "%s  %s", EN[S_SPLASHHINT], FW_VERSION);
    txt(F_UM, t, 160, 226, T.dim, AL_C);
  }
  int px = (int)min<uint32_t>(100, (uiNow - splashAt) * 100 / splashMs());
  rr(110, 207, 100, 3, 1, T.dark);
  if (px >= 3) { halo(110, 207, px, 3, 1, T.acc, 2); rr(110, 207, px, 3, 1, T.acc); }
}

// ---------- alerts ----------
enum { AK_NONE = 0, AK_COOL, AK_OIL, AK_BATT, AK_MIL, AK_N };
static int alertOn = AK_NONE; static bool alertArmed[AK_N] = {true, true, true, true, true}; static uint32_t alertSnooze[AK_N]; static bool alertTest = false; static uint32_t alertTestAt = 0;
static int testNext = 0;
static float alertVal(int k, bool& ok) {
  switch (k) {
    case AK_COOL: return getVal(0x05, ok);
    case AK_OIL: return getVal(0x5C, ok);
    case AK_BATT: return getVal(0x42, ok);
  }
  ok = false; return 0;
}
static bool alertCond(int k, bool release) {                 // true while the condition holds (with hysteresis for clearing)
  bool ok; float v;
  if (!(demoMode || linkState == 2)) return false;
  switch (k) {
    case AK_COOL: v = getVal(0x05, ok); return ok && v >= (release ? MET[MI_COOL].b - 3 : MET[MI_COOL].b);
    case AK_OIL: v = getVal(0x5C, ok); return ok && v >= (release ? MET[MI_OIL].b - 5 : MET[MI_OIL].b);
    case AK_BATT: { bool orp; float rp = getVal(0x0C, orp); v = getVal(0x42, ok); return ok && orp && rp > 700 && v < (release ? 11.8f : 11.0f); }
    case AK_MIL: return mil && !demoMode && linkState == 2;
  }
  return false;
}
static void ringStroke(float cx, float cy, float R, float wd, uint16_t col) {
  int y0 = max((int)floorf(cy - R - wd - 1), bandY0), y1 = min((int)ceilf(cy + R + wd + 1), bandY1 - 1);
  for (int py = y0; py <= y1; py++) for (int px = (int)floorf(cx - R - wd - 1); px <= (int)ceilf(cx + R + wd + 1); px++) {
    if (px < 0 || px >= SCR_W) continue;
    float dx = px - cx, dy = py - cy, cv = clampf(wd * 0.5f - fabsf(sqrtf(dx * dx + dy * dy) - R) + 0.5f, 0, 1);
    if (cv > 0.004f) { uint16_t* p = rowPtr(py) + px; *p = blendA(*p, col, (uint32_t)(cv * 255 + 0.5f)); }
  }
}
static void drawAlert() {
  int k = alertOn;
  halo(20, 26, 280, 188, 14, RED_AL, 4);
  rr(20, 26, 280, 188, 14, ALCARD);
  rrBorder(20, 26, 280, 188, 14, 1.5f, RED_AL);
  if (k == AK_MIL) lab(S_CHECKENG, LB_BTN, 160, thai ? 58 : 56, RED_AL, AL_C);
  else {
    StrId sid = k == AK_COOL ? S_COOLANT : k == AK_OIL ? S_OIL : S_BATT;
    int w1 = labW(S_WARNT, LB_BTN), w2 = labW(sid, LB_BTN), x0 = 160 - (w1 + 14 + w2) / 2;
    lab(S_WARNT, LB_BTN, x0, thai ? 58 : 56, RED_AL); txt(F_UM, "-", x0 + w1 + 5, 56, RED_AL); lab(sid, LB_BTN, x0 + w1 + 14, thai ? 58 : 56, RED_AL);
  }
  if (k == AK_MIL) {
    ringStroke(160, 98, 22, 2, RED_AL);
    rr(159, 86, 3, 14, 1, RED_AL); rr(159, 104, 3, 3, 1, RED_AL);
    lab(S_LAMPON2, LB_BTN, 160, thai ? 140 : 138, WHITE, AL_C, 130);
  } else {
    bool ok = false; float v = alertTest ? (k == AK_BATT ? 10.6f : k == AK_OIL ? 131.0f : 107.0f) : alertVal(k, ok); if (alertTest) ok = true;
    char b[16]; if (ok) fmtv(b, sizeof b, v, k == AK_BATT ? 1 : 0); else strcpy(b, "--");
    txtVU(F_NXL, b, F_UM, k == AK_BATT ? "V" : DEGC, 160, 118, WHITE, T.dim, AL_C);
  }
  lab(k == AK_COOL ? S_HOT : k == AK_OIL ? S_OILHOT : k == AK_BATT ? S_LOWV : S_NEWFAULT, LB_ROW, 160, thai ? 157 : 154, ALTXT, AL_C, 250);
  chipBox(36, 170, 116, 26, true); lab(S_OK, LB_BTNM, 94, thai ? 188 : 187, T.onacc, AL_C);
  chipBox(168, 170, 116, 26, false); lab(S_SNOOZE, LB_BTNM, 226, thai ? 188 : 187, T.text, AL_C);
}
static void alertClose(bool snooze) {
  if (snooze) alertSnooze[alertOn] = millis() + 300000u;
  alertTest = false; alertOn = AK_NONE; redraw = true;
}
static void alertOpen(int k) { alertOn = k; alertArmed[k] = false; redraw = true; }
static void startTestAlert() { alertTest = true; alertTestAt = millis(); alertOpen(testNext == 0 ? AK_COOL : AK_MIL); testNext ^= 1; }
static void alertsStep() {
  uint32_t now = millis();
  if (alertOn != AK_NONE) {
    if (alertTest) { if (now - alertTestAt > 9000) alertClose(false); return; }
    if (!alertCond(alertOn, true)) { alertArmed[alertOn] = true; alertClose(false); }
    return;
  }
  for (int k = 1; k < AK_N; k++) {
    if (!alertCond(k, true)) alertArmed[k] = true;
    else if (warnOn && alertArmed[k] && alertCond(k, false) && (int32_t)(now - alertSnooze[k]) > 0 && scr != PG_SPLASH) { alertOpen(k); return; }
  }
}
static void tapAlert(int x, int y, bool first) {
  if (!first) return;
  if (hit(x, y, 36, 170, 116, 26)) alertClose(false); else if (hit(x, y, 168, 170, 116, 26)) alertClose(true);
}

// ---------- park screen ----------
static uint32_t parkAt = 0; static float parkBatt = 0;
static void drawPark() {
  uint32_t secs = (uiNow - parkAt) / 1000; char b[24], c[12];
  lab(S_PARKED, LB_BTNM, 160, thai ? 27 : 26, T.dim, AL_C);
  halo(110, 90, 100, 3, 1, T.acc, 2); rr(110, 90, 100, 3, 1, T.acc);
  clockStr(b, sizeof b, secs); txt(F_NXL, b, 160, 78, T.text, AL_C);
  tile(9, 100, 149, 52); lab(S_LASTBATT, LB_TILE, 83, tby(116), T.dim, AL_C);
  tile(162, 100, 149, 52); lab(S_RANGE, LB_TILE, 236, tby(116), T.dim, AL_C);
  tile(9, 158, 302, 50);
  static const StrId LB4[4] = {S_THISDRIVE, S_DTIME, S_AVG, S_TOPSPEED};
  for (int i = 0; i < 4; i++) lab(LB4[i], LB_TILE, 9 + 38 + i * 76, tby(173), T.dim, AL_C);
  float pb = parkBatt;
  if (pb > 1) { fmtv(b, sizeof b, pb, 1); txtVU(F_NHL, b, F_LS, "V", 83, 143, pb >= 12.3f ? T.good : T.warn, T.dim, AL_C); } else txt(F_NHL, "--", 83, 143, T.dim, AL_C);
  float rg = rangeKm();
  if (rg >= 0) { snprintf(b, sizeof b, "%d", (int)rg); txtVU(F_NHL, b, F_LS, "km", 236, 143, T.text, T.dim, AL_C); } else txt(F_NHL, "--", 236, 143, T.dim, AL_C);
  fmtv(b, sizeof b, tDist, 1); txtVU(F_NL, b, F_LS, "km", 47, 198, T.text, T.dim, AL_C);
  int mins = (int)(tSec / 60); snprintf(b, sizeof b, "%d:%02d", mins / 60, mins % 60); txtVU(F_NL, b, F_LS, "h", 123, 198, T.text, T.dim, AL_C);
  float al = tripAvgL100();
  if (al > 0) { fmtv(b, sizeof b, 100.0f / al, 1); txtVU(F_NL, b, F_LS, "km/L", 199, 198, T.text, T.dim, AL_C); } else txt(F_NL, "--", 199, 198, T.dim, AL_C);
  fmtv(b, sizeof b, pkD.spd, 0); txtVU(F_NL, b, F_LS, "km/h", 275, 198, T.text, T.dim, AL_C);
  uint32_t left = secs >= 180 ? 0 : 180 - secs; snprintf(c, sizeof c, "%u:%02u", (unsigned)(left / 60), (unsigned)(left % 60));
  int w1 = labW(S_SCROFF, LB_TILE), w2 = textW(F_LS, c), w3 = labW(S_TAPGAUGE, LB_TILE), tot = w1 + 4 + w2 + 12 + w3, x0 = 160 - tot / 2;
  lab(S_SCROFF, LB_TILE, x0, tby(231), T.dim); txt(F_LS, c, x0 + w1 + 4, tby(231), T.text); lab(S_TAPGAUGE, LB_TILE, x0 + w1 + 4 + w2 + 12, tby(231), T.dim);
}

// =====================================================================================
//  Update: Wi-Fi + GitHub release check + firmware install
//
//  The flash is 4 MB: the gauge (fonts, bitmaps, the clip) and the Wi-Fi/TLS stack do not fit in one image, so the project is two images:
//    ota_0  the gauge (this file built normally)  - PG_UPD is only an info page whose button restarts into the updater
//    ota_1  the updater (-DUPD_BUILD)             - Wi-Fi list, password keyboard, release check, download -> ota_0
//  The updater writes the new gauge into ota_0 and only then switches the boot partition, so an interrupted update
//  never leaves the unit without a working updater (it simply boots into the updater again).
// =====================================================================================
#ifndef UPD_OWNER
#define UPD_OWNER "preay25715-a11y"          // GitHub account / organisation that owns the firmware repository (must be PUBLIC)
#endif
#ifndef UPD_REPO
#define UPD_REPO "JetSmartGaugeCAR"          // repository whose Releases hold firmware_<variant>.bin
#endif
#ifndef FW_VARIANT
#ifdef ST7789_DRIVER
#define FW_VARIANT "cyd_st7789"
#else
#define FW_VARIANT "cyd"
#endif
#endif

static bool updLeaving = false; static uint32_t updLeaveAt = 0;                  // restart requested (a short delay lets the last frame draw)
static uint8_t updErr = 0;
enum UpdErr : uint8_t { UE_NONE, UE_WIFI, UE_NET, UE_NOFW, UE_DL, UE_SHA, UE_BIG, UE_NOUPD, UE_NOGAUGE, UE_MOVING };
static const StrId UE_STR[] = {S_COUNT, S_ERRWIFI, S_ERRNET, S_ERRNOFW, S_ERRDL, S_ERRSHA, S_ERRBIG, S_ERRNOUPD, S_UPDNOGAUGE, S_ERRMOVING};

static void updNoteVersion() {                                                   // the gauge tells the updater which version is installed
  Preferences p;
  if (p.begin("upd", false)) { if (p.getString("gv", "") != FW_VERSION) p.putString("gv", FW_VERSION); p.end(); }
}
#ifdef UPD_BUILD
#if defined(MBEDTLS_VERSION_NUMBER) && MBEDTLS_VERSION_NUMBER >= 0x03000000
#define SHA_START(c) mbedtls_sha256_starts(c, 0)
#define SHA_UPD(c, b, n) mbedtls_sha256_update(c, b, n)
#define SHA_FIN(c, o) mbedtls_sha256_finish(c, o)
#else
#define SHA_START(c) mbedtls_sha256_starts_ret(c, 0)
#define SHA_UPD(c, b, n) mbedtls_sha256_update_ret(c, b, n)
#define SHA_FIN(c, o) mbedtls_sha256_finish_ret(c, o)
#endif
#endif
static bool updBootTo(bool updater) {                                            // choose the partition the next restart boots
  const esp_partition_t* p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, updater ? ESP_PARTITION_SUBTYPE_APP_OTA_1 : ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  return p && esp_ota_set_boot_partition(p) == ESP_OK;
}
static void updLoop(uint32_t now) { if (updLeaving && now - updLeaveAt > 900) {
#ifndef UPD_BUILD
  logFlush();                                                      // (the updater has no log)
#endif
  ESP.restart(); } }
static void updRestartSoon() { updLeaving = true; updLeaveAt = millis(); redraw = true; }

// ---------- shared drawing ----------
static void drawLogoSm(int x0, int y0) {                                         // the 200 x 200 artwork at half size (2 x 2 average); pure black = the transparent corners
  int ys = max(y0, bandY0), ye = min(y0 + 100, bandY1);
  for (int y = ys; y < ye; y++) {
    uint16_t* d = rowPtr(y) + x0; const uint16_t* s0 = LOGO_PX + (y - y0) * 2 * LOGO_W;
    for (int i = 0; i < 100; i++) {
      uint16_t a = pgm_read_word(&s0[i * 2]), b = pgm_read_word(&s0[i * 2 + 1]), c = pgm_read_word(&s0[LOGO_W + i * 2]), e = pgm_read_word(&s0[LOGO_W + i * 2 + 1]);
      if (!(a | b | c | e)) continue;
      int r = ((a >> 11) + (b >> 11) + (c >> 11) + (e >> 11) + 2) >> 2;
      int g = (((a >> 5) & 63) + ((b >> 5) & 63) + ((c >> 5) & 63) + ((e >> 5) & 63) + 2) >> 2;
      int bl = ((a & 31) + (b & 31) + (c & 31) + (e & 31) + 2) >> 2;
      uint16_t v = (uint16_t)((r << 11) | (g << 5) | bl);
      if (v) d[i] = v;
    }
  }
}
static void wifiIcon(int cx, int cy, uint16_t col, int lit) {                    // three arcs and a dot; cx, cy = the dot
  disc((float)cx, (float)cy, 1.7f, col);
  static const float RAD[3] = {5.0f, 9.0f, 13.0f};
  for (int k = 0; k < 3; k++) {
    uint16_t c = k < lit ? col : T.dark;
    for (int s = 0; s < 6; s++) {
      float a0 = (-0.80f + 1.60f * s / 6.0f), a1 = (-0.80f + 1.60f * (s + 1) / 6.0f);
      strokeSeg(cx + RAD[k] * sinf(a0), cy - RAD[k] * cosf(a0), cx + RAD[k] * sinf(a1), cy - RAD[k] * cosf(a1), 1.7f, c, true);
    }
  }
}
static void lockIcon(int x, int y, uint16_t col) {                               // 9 x 11 padlock
  rr(x, y + 5, 9, 7, 2, col);
  ln(x + 2, y + 5, x + 2, y + 3, col); ln(x + 2, y + 3, x + 4, y + 1, col); ln(x + 4, y + 1, x + 5, y + 1, col); ln(x + 5, y + 1, x + 7, y + 3, col); ln(x + 7, y + 3, x + 7, y + 5, col);
}
static void drawStatusLine(StrId id, uint16_t col, int by) { lab(id, LB_BTNM, 160, by, col, AL_C, 300); }

#ifndef UPD_BUILD
// =====================================================================================
//  Gauge image: info page + "start update mode"
// =====================================================================================
static void drawUpd() {
  subHeader(S_UPDTITLE, S_COUNT, false);
  drawLogoSm(10, 34);
  txt(F_UL, "Smart Gauge", 124, 52, T.text);
  lab(S_UPDINST, LB_TILE, 124, tby(72), T.dim);
  txt(F_UL, FW_VERSION, 311, 74, T.accL, AL_R);
  hl(124, 80, 187, T.sep);
  lab(S_UPDI1, LB_ROW, 124, 100, T.text); lab(S_UPDI2, LB_ROW, 124, 116, T.text); lab(S_UPDI3, LB_ROW, 124, 132, T.dim, AL_L, 187);
  if (updLeaving) { chipBox(9, 160, 302, 30, true); lab(S_UPDRESTART, LB_BTNM, 160, chipBy(160, 30), T.onacc, AL_C); }
  else { halo(9, 160, 302, 30, 8, T.acc, 3); chipId(S_UPDSTART, 9, 160, 302, 30, true); }
  if (updErr) lab(UE_STR[updErr], LB_BTNM, 160, 214, T.hot, AL_C, 300);
  else lab(S_UPDSRC, LB_TILE, 160, tby(214), T.dim, AL_C);
  txt(F_LS, UPD_OWNER "/" UPD_REPO, 160, 230, T.dim, AL_C);
}
static void tapUpd(int x, int y, bool first) {
  if (!first || updLeaving) return;
  if (hitBack(x, y)) { nav(PG_SETUP); return; }
  if (hit(x, y, 9, 160, 302, 30)) {
    bool ok; float spd = getVal(0x0D, ok);
    if (!demoMode && ok && spd > 3) { updErr = UE_MOVING; redraw = true; return; }       // never restart the gauge while the car is moving
    savePrefs();
    if (updBootTo(true)) { updErr = UE_NONE; updRestartSoon(); } else { updErr = UE_NOUPD; redraw = true; }
  }
}

#else
// =====================================================================================
//  Updater image
// =====================================================================================
enum UpdUi : uint8_t { UU_HOME, UU_WIFI, UU_KEY, UU_PROG };
enum UpdCmd : uint8_t { UC_NONE, UC_SCAN, UC_CONNECT, UC_CHECK, UC_INSTALL };
struct WfAp { char ssid[33]; int8_t rssi; bool lock; };
static const int WF_MAX = 16;
static uint8_t updUi = UU_HOME;
static volatile uint8_t updCmd = UC_NONE, updPhase = 0;                          // phase: 0 idle, 1 scanning, 2 connecting, 3 checking, 4 installing, 5 done
static char wfSsid[33] = "", wfPass[64] = "";                                    // saved network
static WfAp wfList[WF_MAX]; static volatile int wfN = 0; static int wfOff = 0; static volatile bool wfScanned = false;
static char updCur[20] = FW_VERSION, updLatest[20] = "", updUrl[256] = "", updSha[72] = "";
static volatile uint32_t updTotal = 0, updGot = 0; static volatile bool updHave = false;
// keyboard
static char kbSsid[33] = "", kbPass[64] = ""; static int kbLen = 0; static uint8_t kbMode = 0; static bool kbShow = false, kbLock = true;   // mode: 0 abc, 1 ABC, 2 symbols

static bool wifiUp() { return WiFi.status() == WL_CONNECTED; }
static void verParse(const char* s, int* v) {                                    // "v1.2.3" -> 1,2,3
  v[0] = v[1] = v[2] = 0; int k = 0;
  for (; *s && k < 3; s++) { if (*s >= '0' && *s <= '9') v[k] = v[k] * 10 + (*s - '0'); else if (*s == '.') k++; else if (v[k] || k) break; }
}
static bool verNewer(const char* a, const char* b) { int x[3], y[3]; verParse(a, x); verParse(b, y); for (int i = 0; i < 3; i++) { if (x[i] != y[i]) return x[i] > y[i]; } return false; }
static bool jsonStr(const String& s, int from, int lim, const char* key, String& out) {    // first "key":"value" in s[from, lim)
  String k = String("\"") + key + "\":"; int p = s.indexOf(k, from); if (p < 0 || (lim >= 0 && p >= lim)) return false;
  p += k.length(); while (p < (int)s.length() && s[p] == ' ') p++;
  if (p >= (int)s.length() || s[p] != '"') return false;
  int q = s.indexOf('"', p + 1); if (q < 0) return false;
  out = s.substring(p + 1, q); return true;
}
static long jsonNum(const String& s, int from, int lim, const char* key) {
  String k = String("\"") + key + "\":"; int p = s.indexOf(k, from); if (p < 0 || (lim >= 0 && p >= lim)) return -1;
  p += k.length(); while (p < (int)s.length() && s[p] == ' ') p++;
  return s.substring(p, p + 12).toInt();
}
static bool httpBegin(HTTPClient& http, WiFiClientSecure& cli, const char* url, bool api) {
  cli.setInsecure();                                                              // no certificate store on the board: integrity rests on the SHA-256 check below
  http.setUserAgent("SmartGauge-OTA");
  http.setTimeout(12000);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  if (!http.begin(cli, url)) return false;
  if (api) http.addHeader("Accept", "application/vnd.github+json");
  return true;
}

// ---- worker task: scan, connect, check, install (the UI task keeps drawing while these block) ----
static void updDoScan() {
  updPhase = 1; wfScanned = false;
  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks(false, false);
  static WfAp tmp[WF_MAX]; int m = 0;
  for (int i = 0; i < n && n > 0; i++) {
    String s = WiFi.SSID(i); if (!s.length() || s.length() > 32) continue;
    int dup = -1; for (int j = 0; j < m; j++) if (!strcmp(tmp[j].ssid, s.c_str())) dup = j;
    int8_t rs = (int8_t)WiFi.RSSI(i);
    if (dup >= 0) { if (rs > tmp[dup].rssi) tmp[dup].rssi = rs; continue; }
    if (m < WF_MAX) { strncpy(tmp[m].ssid, s.c_str(), 32); tmp[m].ssid[32] = 0; tmp[m].rssi = rs; tmp[m].lock = WiFi.encryptionType(i) != WIFI_AUTH_OPEN; m++; }
  }
  WiFi.scanDelete();
  for (int i = 1; i < m; i++) { WfAp t = tmp[i]; int j = i - 1; while (j >= 0 && tmp[j].rssi < t.rssi) { tmp[j + 1] = tmp[j]; j--; } tmp[j + 1] = t; }
  memcpy(wfList, tmp, sizeof(WfAp) * m); wfN = m; wfOff = 0; wfScanned = true;
  updPhase = 0;
}
static bool updDoConnect() {
  updPhase = 2; updErr = UE_NONE;
  WiFi.mode(WIFI_STA); WiFi.disconnect(false); vTaskDelay(100);
  WiFi.begin(wfSsid, wfPass[0] ? wfPass : nullptr);
  uint32_t t0 = millis();
  while (!wifiUp() && millis() - t0 < 16000) vTaskDelay(100);
  bool ok = wifiUp();
  if (ok) { Preferences p; if (p.begin("upd", false)) { p.putString("ssid", wfSsid); p.putString("pass", wfPass); p.end(); } }
  else { updErr = UE_WIFI; WiFi.disconnect(false); }
  updPhase = 0; return ok;
}
static bool updDoCheck() {
  updPhase = 3; updErr = UE_NONE; updHave = false;
  if (!wifiUp()) { updErr = UE_WIFI; updPhase = 0; return false; }
  WiFiClientSecure cli; HTTPClient http;
  char url[160]; snprintf(url, sizeof url, "https://api.github.com/repos/%s/%s/releases/latest", UPD_OWNER, UPD_REPO);
  String body; int code = -1;
  if (httpBegin(http, cli, url, true)) {
    code = http.GET();
    if (code == 200 && http.getSize() < 98304) body = http.getString();
    http.end();
  }
  if (code != 200 || !body.length()) { updErr = UE_NET; updPhase = 0; return false; }
  String tag; if (!jsonStr(body, 0, -1, "tag_name", tag)) { updErr = UE_NOFW; updPhase = 0; return false; }
  String want = String("\"name\":\"firmware_") + FW_VARIANT + ".bin\"";
  int p = body.indexOf(want);
  if (p < 0) { updErr = UE_NOFW; updPhase = 0; return false; }
  int lim = body.indexOf("/releases/assets/", p + 10); if (lim < 0) lim = body.length();     // the next asset starts here
  String dl, dg; long sz = jsonNum(body, p, lim, "size");
  if (!jsonStr(body, p, lim, "browser_download_url", dl)) { updErr = UE_NOFW; updPhase = 0; return false; }
  if (jsonStr(body, p, lim, "digest", dg) && dg.startsWith("sha256:")) strncpy(updSha, dg.c_str() + 7, sizeof updSha - 1); else updSha[0] = 0;
  strncpy(updLatest, tag.c_str(), sizeof updLatest - 1); strncpy(updUrl, dl.c_str(), sizeof updUrl - 1);
  updTotal = sz > 0 ? (uint32_t)sz : 0; updHave = true;
  updPhase = 0; return true;
}
static void updDoInstall() {
  updPhase = 4; updErr = UE_NONE; updGot = 0;
  const esp_partition_t* tgt = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  if (!tgt || !updHave || !wifiUp()) { updErr = tgt ? UE_NET : UE_NOGAUGE; updPhase = 0; return; }
  WiFiClientSecure cli; HTTPClient http;
  if (!httpBegin(http, cli, updUrl, false)) { updErr = UE_NET; updPhase = 0; return; }
  int code = http.GET();
  if (code != 200) { http.end(); updErr = UE_DL; updPhase = 0; return; }
  uint32_t total = http.getSize() > 0 ? (uint32_t)http.getSize() : updTotal;
  if (total < 100000) { http.end(); updErr = UE_DL; updPhase = 0; return; }
  if (total > tgt->size) { http.end(); updErr = UE_BIG; updPhase = 0; return; }
  updTotal = total;
  esp_ota_handle_t h = 0;
  if (esp_ota_begin(tgt, total, &h) != ESP_OK) { http.end(); updErr = UE_DL; updPhase = 0; return; }
  mbedtls_sha256_context sha; mbedtls_sha256_init(&sha); SHA_START(&sha);
  static uint8_t buf[2048];
  WiFiClient* s = http.getStreamPtr(); uint32_t got = 0, last = millis(); bool fail = false;
  while (got < total && !fail) {
    int av = s->available();
    if (av > 0) {
      int n = s->readBytes(buf, (size_t)min<int>(av, (int)sizeof buf));
      if (n <= 0) continue;
      if (esp_ota_write(h, buf, n) != ESP_OK) { fail = true; break; }
      SHA_UPD(&sha, buf, n);
      got += n; updGot = got; last = millis();
    } else {
      if (!s->connected() || millis() - last > 15000) fail = true;
      vTaskDelay(2);
    }
  }
  http.end();
  uint8_t dig[32]; SHA_FIN(&sha, dig); mbedtls_sha256_free(&sha);
  if (fail || got != total) { esp_ota_abort(h); updErr = UE_DL; updPhase = 0; return; }
  if (updSha[0]) {
    char hex[65]; for (int i = 0; i < 32; i++) snprintf(hex + i * 2, 3, "%02x", dig[i]);
    if (strncasecmp(hex, updSha, 64) != 0) { esp_ota_abort(h); updErr = UE_SHA; updPhase = 0; return; }
  }
  if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(tgt) != ESP_OK) { updErr = UE_DL; updPhase = 0; return; }   // esp_ota_end also validates the image
  { Preferences p; if (p.begin("upd", false)) { p.putString("gv", updLatest); p.end(); } }
  updPhase = 5;
}
static void updTask(void*) {
  for (;;) {
    uint8_t c = updCmd;
    if (c == UC_NONE) { vTaskDelay(40); continue; }
    uint8_t next = UC_NONE;
    switch (c) {
      case UC_SCAN: updDoScan(); break;
      case UC_CONNECT: if (updDoConnect()) next = UC_CHECK; break;
      case UC_CHECK: updDoCheck(); break;
      case UC_INSTALL: updDoInstall(); break;
    }
    updCmd = next;
    if (updPhase == 5) updRestartSoon();
  }
}
static void updBegin() {
  Preferences p;
  if (p.begin("upd", true)) {
    String gv = p.getString("gv", ""), ss = p.getString("ssid", ""), pw = p.getString("pass", "");
    p.end();
    if (gv.length() && gv.length() < sizeof updCur) strncpy(updCur, gv.c_str(), sizeof updCur - 1);
    if (ss.length() && ss.length() < sizeof wfSsid) { strncpy(wfSsid, ss.c_str(), sizeof wfSsid - 1); strncpy(wfPass, pw.c_str(), sizeof wfPass - 1); }
  }
  WiFi.persistent(false); WiFi.mode(WIFI_STA);
  xTaskCreatePinnedToCore(updTask, "upd", 16384, nullptr, 1, nullptr, 0);
  if (wfSsid[0]) updCmd = UC_CONNECT;                                            // saved network: connect and look for a new version straight away
}
static bool updBusy() { return updPhase != 0; }
static void updExit() {                                                          // back to the gauge
  if (updBootTo(false)) { updErr = UE_NONE; updRestartSoon(); } else { updErr = UE_NOGAUGE; redraw = true; }
}
static bool updNewer() { return updHave && verNewer(updLatest, updCur); }

// ---------- home ----------
static void signalBars(int x, int y, int rssi) {
  int lv = !rssi ? 0 : rssi >= -55 ? 4 : rssi >= -67 ? 3 : rssi >= -78 ? 2 : 1;
  for (int k = 0; k < 4; k++) { int h = 4 + k * 3; rr(x + k * 8, y + 16 - h, 5, h, 1, k < lv ? T.accL : T.dark); }
}
static void drawUpdHome() {
  subHeader(S_UPDTITLE, S_COUNT, false);
  drawLogoSm(10, 34);
  txt(F_UL, "Smart Gauge", 124, 52, T.text);
  lab(S_UPDINST, LB_TILE, 124, tby(72), T.dim); txt(F_UL, updCur, 311, 74, T.text, AL_R); hl(124, 80, 187, T.sep);
  bool nw = updNewer();
  lab(S_UPDLATEST, LB_TILE, 124, tby(94), T.dim); txt(F_UL, updHave ? updLatest : "--", 311, 96, nw ? T.accL : T.text, AL_R); hl(124, 102, 187, T.sep);
  lab(S_UPDSRC, LB_TILE, 124, tby(118), T.dim);
  // Wi-Fi row
  bool up = wifiUp();
  rrG(9, 140, 302, 26, 8, TA.panel2, TA.panel, T.line);
  wifiIcon(25, 158, up ? T.accL : T.dim, up ? 3 : 0);
  if (wfSsid[0]) { char t[40]; fitText(t, sizeof t, wfSsid, F_UM, 150); txt(F_UM, t, 46, 157, T.text); } else lab(S_NOSEL, LB_BTNM, 46, 157, T.dim);
  lab(up ? S_CONNECTED : S_UPDNOCONN, LB_TILE, 303, tby(156), up ? T.good : T.warn, AL_R);
  // status line
  uint8_t ph = updPhase;
  if (updLeaving) drawStatusLine(S_UPDRESTART, T.good, 186);
  else if (ph == 1) drawStatusLine(S_UPDSCANNING, T.dim, 186);
  else if (ph == 2) drawStatusLine(S_CONNECTING, T.dim, 186);
  else if (ph == 3) drawStatusLine(S_UPDCHECKING, T.dim, 186);
  else if (updErr) drawStatusLine(UE_STR[updErr], T.hot, 186);
  else if (!up) drawStatusLine(S_UPDNOCONN, T.warn, 186);
  else if (nw) drawStatusLine(S_UPDNEW, T.accL, 186);
  else if (updHave) drawStatusLine(S_UPDUPTODATE, T.good, 186);
  else drawStatusLine(S_CONNECTED, T.dim, 186);
  // buttons
  bool busy = ph != 0 || updLeaving;
  chipId(S_WIFI, 9, 200, 146, 26, false);
  if (nw && !busy) { halo(165, 200, 146, 26, 8, T.acc, 3); chipId(S_UPDINSTALL, 165, 200, 146, 26, true); }
  else chipId(S_UPDCHECK, 165, 200, 146, 26, false);
}
static void tapUpdHome(int x, int y, bool first) {
  if (!first) return;
  if (hitBack(x, y)) { if (updPhase != 4) updExit(); return; }
  if (updBusy() || updLeaving) return;
  if (hit(x, y, 9, 140, 302, 26) || hit(x, y, 9, 200, 146, 26)) { updUi = UU_WIFI; wfOff = 0; updErr = UE_NONE; updCmd = UC_SCAN; return; }
  if (hit(x, y, 165, 200, 146, 26)) {
    updErr = UE_NONE;
    if (updNewer()) { updUi = UU_PROG; updCmd = UC_INSTALL; }
    else if (wifiUp()) updCmd = UC_CHECK;
    else if (wfSsid[0]) updCmd = UC_CONNECT;
    else { updUi = UU_WIFI; wfOff = 0; updCmd = UC_SCAN; }
  }
}

// ---------- Wi-Fi list ----------
static void drawUpdWifi() {
  subHeader(S_WIFI, S_SCAN, true);
  int n = wfN; bool up = wifiUp(); char cur[40]; strncpy(cur, WiFi.SSID().c_str(), sizeof cur - 1); cur[sizeof cur - 1] = 0;
  for (int r = 0; r < 5 && updPhase != 1; r++) {
    int i = wfOff + r, y = 32 + r * 28; if (i >= n) break;
    const WfAp& a = wfList[i]; bool sel = up && !strcmp(a.ssid, cur);
    if (sel) rr(9, y, 302, 26, 8, T.panel2, T.acc); else rrG(9, y, 302, 26, 8, TA.panel2, TA.panel, T.line);
    int x = 19; if (a.lock) { lockIcon(18, y + 7, sel ? T.accL : T.dim); x = 36; }
    char t[40]; fitText(t, sizeof t, a.ssid, F_UM, 200 - x); txt(F_UM, t, x, y + 18, sel ? T.text : T.accL);
    if (sel) { ln(228, y + 13, 232, y + 17, T.good); ln(229, y + 13, 233, y + 17, T.good); ln(233, y + 17, 241, y + 7, T.good); ln(234, y + 17, 242, y + 7, T.good); }
    else if (!strcmp(a.ssid, wfSsid)) lab(S_UPDSAVED, LB_TILE, 252, tby(y + 17), T.dim, AL_R);
    signalBars(268, y + 3, a.rssi);
  }
  chipArrow(9, 178, 70, 22, -1, false); chipArrow(85, 178, 70, 22, 1, false);
  if (updPhase == 1) lab(S_UPDSCANNING, LB_BTNM, 311, chipBy(178, 22), T.dim, AL_R);
  else if (updPhase == 2) lab(S_CONNECTING, LB_BTNM, 311, chipBy(178, 22), T.dim, AL_R);
  else if (!n && wfScanned) lab(S_NONET, LB_BTNM, 311, chipBy(178, 22), T.dim, AL_R);
  else if (updErr) lab(UE_STR[updErr], LB_TILE, 311, tby(212), T.hot, AL_R, 302);
}
static void kbOpen(const char* ssid, bool lock) {
  strncpy(kbSsid, ssid, sizeof kbSsid - 1); kbSsid[sizeof kbSsid - 1] = 0; kbLock = lock; kbMode = 0; kbShow = false;
  if (!strcmp(ssid, wfSsid)) { strncpy(kbPass, wfPass, sizeof kbPass - 1); kbPass[sizeof kbPass - 1] = 0; } else kbPass[0] = 0;
  kbLen = (int)strlen(kbPass); updUi = UU_KEY; updErr = UE_NONE;
}
static void tapUpdWifi(int x, int y, bool first) {
  if (first && hitBack(x, y)) { updUi = UU_HOME; return; }
  if (first && hit(x, y, 247, 4, 64, 20)) { if (!updBusy()) updCmd = UC_SCAN; return; }
  if (updBusy()) return;
  if (hit(x, y, 9, 178, 70, 22)) { if (wfOff > 0) wfOff--; return; }
  if (hit(x, y, 85, 178, 70, 22)) { if (wfOff < wfN - 5) wfOff++; return; }
  if (!first) return;
  for (int r = 0; r < 5; r++) if (hit(x, y, 9, 32 + r * 28, 302, 26)) {
    int i = wfOff + r; if (i >= wfN) return;
    const WfAp& a = wfList[i];
    if (a.lock) kbOpen(a.ssid, true);
    else { strncpy(wfSsid, a.ssid, 32); wfSsid[32] = 0; wfPass[0] = 0; updUi = UU_HOME; updCmd = UC_CONNECT; }
    return;
  }
}

// ---------- password keyboard ----------
struct KbKey { int16_t x, y, w; char c; uint8_t kind; };                          // kind: 0 character, 1 shift, 2 backspace, 3 symbols/letters, 4 space, 5 connect
static int kbBuild(KbKey* k) {
  const char* r1 = "1234567890";
  const char* r2 = kbMode == 2 ? "@#$%&*-+=_" : "qwertyuiop";
  const char* r3 = kbMode == 2 ? "!?:;()\"'~" : "asdfghjkl";
  const char* r4 = kbMode == 2 ? "/\\|[]{}" : "zxcvbnm";
  int n = 0;
  auto ch = [&](char c) { return (kbMode == 1 && c >= 'a' && c <= 'z') ? (char)(c - 32) : c; };
  for (int c = 0; c < 10; c++) k[n++] = {(int16_t)(6 + c * 31), 60, 29, r1[c], 0};
  for (int c = 0; c < 10; c++) k[n++] = {(int16_t)(6 + c * 31), 90, 29, ch(r2[c]), 0};
  for (int c = 0; c < 9; c++) k[n++] = {(int16_t)(21 + c * 31), 120, 29, ch(r3[c]), 0};
  k[n++] = {6, 150, 44, 0, 1};
  for (int c = 0; c < 7; c++) k[n++] = {(int16_t)(52 + c * 31), 150, 29, ch(r4[c]), 0};
  k[n++] = {270, 150, 44, 0, 2};
  k[n++] = {6, 180, 46, 0, 3}; k[n++] = {56, 180, 29, ',', 0}; k[n++] = {88, 180, 118, ' ', 4}; k[n++] = {209, 180, 29, '.', 0}; k[n++] = {242, 180, 72, 0, 5};
  return n;
}
static void drawUpdKey() {
  chipBox(9, 4, 64, 20, false); chevron(22, 14, -1, T.text); lab(S_BACK, LB_BTNM, 46, chipBy(4, 20), T.text, AL_C, 44);
  { char t[40]; fitText(t, sizeof t, kbSsid, F_UM, 160); txt(F_UM, t, 160, 18, T.text, AL_C); }
  chipId(kbShow ? S_HIDEPW : S_SHOWPW, 247, 4, 64, 20, kbShow);
  // password field: the tail of the text, masked unless "Show" is on
  rr(9, 30, 302, 24, 8, T.panel2, T.acc);
  if (!kbLen) lab(S_PWD, LB_BTNM, 19, chipBy(30, 24), T.dim);
  else {
    char shown[70]; int st = 0;
    for (;;) {
      int m = 0; for (int i = st; i < kbLen && m < 68; i++) shown[m++] = kbShow ? kbPass[i] : '*'; shown[m] = 0;
      if (textW(F_UM, shown) <= 276 || st >= kbLen - 1) break; st++;
    }
    txt(F_UM, shown, 19, 47, T.text);
  }
  KbKey k[48]; int n = kbBuild(k);
  for (int i = 0; i < n; i++) {
    const KbKey& q = k[i]; bool acc = (q.kind == 1 && kbMode == 1) || q.kind == 5;
    rr(q.x, q.y, q.w, 27, 6, acc ? T.acc : T.panel, acc ? T.acc : T.line);
    int cx = q.x + (q.w >> 1), cy = q.y + 13; uint16_t fg = acc ? T.onacc : T.text;
    switch (q.kind) {
      case 0: { char s[2] = {q.c, 0}; txt(F_UM, s, cx, q.y + 18, fg, AL_C); break; }
      case 1: ln(cx, cy - 6, cx - 5, cy, fg); ln(cx, cy - 6, cx + 5, cy, fg); ln(cx, cy - 6, cx, cy + 6, fg); ln(cx - 5, cy, cx - 2, cy, fg); ln(cx + 5, cy, cx + 2, cy, fg); break;
      case 2: ln(cx - 7, cy, cx + 6, cy, fg); ln(cx - 7, cy, cx - 3, cy - 4, fg); ln(cx - 7, cy, cx - 3, cy + 4, fg); break;
      case 3: txt(F_UM, kbMode == 2 ? "abc" : "?123", cx, q.y + 18, fg, AL_C); break;
      case 5: lab(S_CONNECTBTN, LB_BTNM, cx, chipBy(q.y, 27), fg, AL_C, q.w - 6); break;
    }
  }
  if (updPhase == 2) lab(S_CONNECTING, LB_BTNM, 160, 228, T.dim, AL_C);
  else if (updErr) lab(UE_STR[updErr], LB_BTNM, 160, 228, T.hot, AL_C, 300);
}
static void tapUpdKey(int x, int y, bool first) {
  if (first && hitBack(x, y)) { kbPass[0] = 0; kbLen = 0; updUi = UU_WIFI; return; }
  if (first && (hit(x, y, 247, 4, 64, 20) || hit(x, y, 9, 30, 302, 24))) { kbShow = !kbShow; return; }
  KbKey k[48]; int n = kbBuild(k);
  for (int i = 0; i < n; i++) {
    const KbKey& q = k[i];
    if (!hit(x, y, q.x - 1, q.y - 1, q.w + 2, 29)) continue;
    if (q.kind == 2) { if (kbLen > 0) kbPass[--kbLen] = 0; return; }                // backspace repeats while held
    if (!first) return;
    switch (q.kind) {
      case 0: case 4: if (kbLen < 63) { kbPass[kbLen++] = q.c; kbPass[kbLen] = 0; } if (kbMode == 1) kbMode = 0; break;
      case 1: kbMode = kbMode == 1 ? 0 : 1; break;
      case 3: kbMode = kbMode == 2 ? 0 : 2; break;
      case 5:
        if (kbLen >= 8 || !kbLock) { strncpy(wfSsid, kbSsid, 32); wfSsid[32] = 0; strncpy(wfPass, kbPass, 63); wfPass[63] = 0; updUi = UU_HOME; updCmd = UC_CONNECT; }
        break;
    }
    return;
  }
}

// ---------- install progress ----------
static void drawUpdProg() {
  drawLogoSm(110, 14);
  uint32_t tot = updTotal, got = updGot; int pct = tot ? (int)(got * 100ull / tot) : 0; if (pct > 100) pct = 100;
  bool done = updPhase == 5 || updLeaving, err = updErr != UE_NONE && updPhase == 0 && !updLeaving;
  { int w1 = labW(done ? S_UPDDONE : S_UPDBUSY, LB_BTNM), w2 = done ? 0 : textW(F_UL, updLatest) + 8, x0 = 160 - (w1 + w2) / 2;
    if (!err) { lab(done ? S_UPDDONE : S_UPDBUSY, LB_BTNM, x0, 142, done ? T.good : T.text); if (!done) txt(F_UL, updLatest, x0 + w1 + 8, 142, T.accL); } }
  rr(40, 154, 240, 10, 5, T.dark);
  int bw = done ? 240 : max(0, pct * 240 / 100); if (bw >= 10) { halo(40, 154, bw, 10, 5, err ? T.hot : T.acc, 2); rr(40, 154, bw, 10, 5, err ? T.hot : T.acc); }
  char t[48]; snprintf(t, sizeof t, "%d%%   %lu / %lu KB", pct, (unsigned long)(got / 1024), (unsigned long)(tot / 1024));
  if (!err) txt(F_UM, t, 160, 186, T.text, AL_C);
  if (err) {
    lab(UE_STR[updErr], LB_BTNM, 160, 186, T.hot, AL_C, 300);
    chipId(S_UPDRETRY, 9, 204, 146, 26, false); chipId(S_BACK, 165, 204, 146, 26, false);
  } else if (!done) lab(S_UPDNOOFF, LB_BTNM, 160, 218, T.warn, AL_C, 300);
}
static void tapUpdProg(int x, int y, bool first) {
  if (!first || updBusy() || updLeaving || !updErr) return;
  if (hit(x, y, 9, 204, 146, 26)) { updErr = UE_NONE; if (updHave && wifiUp()) updCmd = UC_INSTALL; else updUi = UU_HOME; }
  else if (hit(x, y, 165, 204, 146, 26)) { updUi = UU_HOME; }
}

static void drawUpd() {
  switch (updUi) {
    case UU_WIFI: drawUpdWifi(); break;
    case UU_KEY: drawUpdKey(); break;
    case UU_PROG: drawUpdProg(); break;
    default: drawUpdHome(); break;
  }
}
static void tapUpd(int x, int y, bool first) {
  switch (updUi) {
    case UU_WIFI: tapUpdWifi(x, y, first); break;
    case UU_KEY: tapUpdKey(x, y, first); break;
    case UU_PROG: tapUpdProg(x, y, first); break;
    default: tapUpdHome(x, y, first); break;
  }
}
#endif

// =====================================================================================
//  Navigation, frame composition, touch, main loop
// =====================================================================================
static bool prefsDirty = false; static uint32_t prefsAt = 0;
static void saveSoon() { prefsDirty = true; prefsAt = millis(); }
static void newDrive() { peaksClear(pkD); driveStart = millis(); }
static void nav(Page p) {
  goPage(p);
  switch (p) {
    case PG_ALL: allPg = 0; break;
    case PG_CODES: codesRead(); break;
    case PG_STATUS: statusEnter(); break;
    case PG_FREEZE: freezeRead(); break;
    case PG_ECU: ecuRead(); break;
    case PG_VEH: vehStep = 0; break;
    case PG_PARK: parkAt = millis(); break;
    case PG_UPD: updErr = UE_NONE; break;
    case PG_CRP: crpMn = 1e9f; crpMx = -1e9f; break;
    case PG_LISTEN: listenMode = 0; listenGen = listenGen + 1; lsTotal = 0; lsRate = 0; lsTopN = 0; lsDistinct = 0; lsBuf = 0; lsLast.n = 0; lsStart = millis(); listenSt = 1; break;
    case PG_CRPCAL: { bool o; float v = metricVal(M_CRP, o); crpMeter = o ? clampi((int)lroundf(v * 100), 50, 450) : 125; crpMsg = 0; } break;
    default: break;
  }
}

static void drawScene() {
#ifdef UPD_BUILD
  drawUpd();
#else
  if (alertOn != AK_NONE) { drawAlert(); return; }
  switch (scr) {
    case PG_SPLASH: drawSplash(); break;
    case PG_DASH: drawDash(); break;
    case PG_DATA: drawData(); break;
    case PG_LOG: drawLog(); break;
    case PG_ALL: drawAll(); break;
    case PG_GRAPH: drawGraph(); break;
    case PG_TRIP: drawTrip(); break;
    case PG_PEAKS: drawPeaks(); break;
    case PG_CODES: drawCodes(); break;
    case PG_STATUS: drawStatus(); break;
    case PG_FREEZE: drawFreeze(); break;
    case PG_ECU: drawEcu(); break;
    case PG_SETUP: drawSetup(); break;
    case PG_SETUP2: drawSetup2(); break;
    case PG_BUS: drawBus(); break;
    case PG_VEH: drawVeh(); break;
    case PG_PARK: drawPark(); break;
    case PG_UPD: drawUpd(); break;
    case PG_CRP: drawCrpCal(); break;
    case PG_CRPCAL: drawCrpCalib(); break;
    case PG_LISTEN: drawListen(); break;
    case PG_APP: drawApp(); break;
  }
#endif
}
// ---------- RPM that follows the pedal (v1.0.11) ----------
// The car answers about every 70 ms (CAN) and a frame reaches the glass some 50 ms after it was composed. rpmFollow() continues the last trend over
// that gap, so the ring, the number and the shift strip are where the engine is now. Steady revs (idle, cruising) stay below the dead band, and then the
// number is exactly what the ECU said.
static const int RS_COMP = 40, RS_MAXH = 180, RS_CAP = 350;     // ms the picture is late by, longest look-ahead (ms), largest lead (rpm); wired buses answer every 15-40 ms, so less than with an adapter
static bool rsOn = false; static float rsV1 = 0, rsSlope = 0, rsPrevS = 0; static uint32_t rsT1 = 0;     // last reply, its time, the trend (rpm per ms), and the step before
static float rpmFollow() {                                      // once per frame, from the frame's snapshot
  bool ok; float v = getVal(0x0C, ok);
  if (!ok) { rsOn = false; rsSlope = rsPrevS = 0; return 0; }
  uint32_t t = pageS[0x0C];
  if (!rsOn) { rsOn = true; rsV1 = v; rsT1 = t; rsSlope = rsPrevS = 0; return v; }
  if (t != rsT1) {                                              // a new reply
    float dt = (float)(int32_t)(t - rsT1), dv = v - rsV1, s = 0;
    if (dt >= 8 && dt <= 600 && fabsf(dv) >= 30 + 0.2f * dt) s = dv / dt;       // below the dead band it is noise (idle jitter), not the pedal
    float tgt = (s != 0 && rsPrevS != 0 && (s > 0) == (rsPrevS > 0)) ? (s + rsPrevS) * 0.5f : 0;   // a trend needs two steps the same way: noise changes sign
    rsSlope = tgt * 0.7f + rsSlope * 0.3f; rsPrevS = s; rsV1 = v; rsT1 = t;
  }
  float h = clampf((float)(int32_t)(uiNow - rsT1) + RS_COMP, 0, RS_MAXH);
  float r = v + clampf(rsSlope * h, -RS_CAP, RS_CAP);
  return r < 0 ? 0 : r;
}
static bool wasTouched = false;                                 // the finger was down at the last look (pollTouch)
#ifndef UPD_BUILD
static uint8_t tabKey() {                                       // the pages with the tab bar: rows 200 .. 239 are the tab bar and nothing else, so they depend only on the active tab and the language
  if (alertOn != AK_NONE) return 0;
  int t; switch (scr) {
    case PG_DASH: t = 0; break; case PG_DATA: case PG_ALL: case PG_LOG: t = 1; break; case PG_GRAPH: t = 2; break; case PG_TRIP: case PG_PEAKS: t = 3; break;
    case PG_CODES: case PG_STATUS: case PG_FREEZE: case PG_ECU: t = 4; break; case PG_SETUP: t = 5; break; default: return 0;
  }
  return (uint8_t)(2 + t * 2 + (thai ? 1 : 0));
}
#endif
static void renderFrame() {
  static bool cut = false;                                      // the last frame was given up for a finger: this one is drawn to the end, whatever the touch chip says
  uiNow = snapNow = millis();                                   // one consistent snapshot of the car data for all bands
  memcpy(pvS, pv, sizeof pv); memcpy(psupS, psup, sizeof psup); memcpy(pageS, page, sizeof page);
  snapOn = true;
#ifndef UPD_BUILD
  rpmUi = rpmFollow();
  if (scr == PG_ALL) { int oN = allN, oP = allPg; allBuild(); if (allN != oN || allPg != oP) updateWants(); }
  if (wantsDirty) { wantsDirty = false; updateWants(); }
#endif
  bool stop = false;
  for (int b = 0; b < NBAND && !stop; b++) {
#ifndef UPD_BUILD
    const uint8_t key = b * BAND_H >= 200 ? tabKey() : 0;
    if (key && bandHashOk[b] && bandKey[b] == key) continue;    // v1.5.5: the tab bar is on the panel already
    bandKey[b] = key;
#endif
    bandY0 = b * BAND_H; bandY1 = bandY0 + BAND_H;
#ifdef UPD_BUILD
    fillBand(T.bg);
#else
    fillBand(alertOn != AK_NONE ? ALBG : (scr == PG_SPLASH ? C(0, 0, 0) : T.bg));
#endif
    drawScene();
    presentBand(b);
    if (!cut && !wasTouched && b < NBAND - 1 && ts.tirqTouched() && ts.touched()) stop = true;      // v1.5.5: a finger has landed: what it does comes first (loop: pollTouch, then a whole new frame)
  }
  cut = stop; if (stop) redraw = true;
  snapOn = false;
}

#ifndef UPD_BUILD
static void tapStatus(int x, int y, bool first) {
  if (first && scr == PG_ECU && hit(x, y, 215, 175, 96, 22)) { nav(PG_LISTEN); return; }
  if (first) codeTouch(x, y, scr);
}
#endif
static void handleTouch(int x, int y, bool first) {
#ifdef UPD_BUILD
  tapUpd(x, y, first);
#else
  if (alertOn != AK_NONE) { tapAlert(x, y, first); return; }
  if (first && topBarPage(scr) && hit(x, y, (int)appBarX() - 38, 0, 52, 30)) { appFrom = scr; nav(PG_APP); return; }       // the app button on the top bar
  switch (scr) {
    case PG_SPLASH:
      if (!first) return;
      if (firstRun) { invScreen = !invScreen; applyInvert(); splashAt = millis(); }
      else nav(PG_DASH);
      return;
    case PG_DASH: tapDash(x, y, first); return;
    case PG_DATA: tapData(x, y, first); return;
    case PG_LOG: tapLog(x, y, first); return;
    case PG_ALL: tapAll(x, y, first); return;
    case PG_GRAPH: tapGraph(x, y, first); return;
    case PG_TRIP: tapTrip(x, y, first); return;
    case PG_PEAKS: tapPeaks(x, y, first); return;
    case PG_CODES: tapCodes(x, y, first); return;
    case PG_STATUS: case PG_FREEZE: case PG_ECU: tapStatus(x, y, first); return;
    case PG_SETUP: tapSetup(x, y, first); return;
    case PG_SETUP2: tapSetup2(x, y, first); return;
    case PG_BUS: tapBus(x, y, first); return;
    case PG_VEH: tapVeh(x, y, first); return;
    case PG_PARK: if (first) nav(PG_DASH); return;
    case PG_UPD: tapUpd(x, y, first); return;
    case PG_CRP: tapCrpCal(x, y, first); return;
    case PG_CRPCAL: tapCrpCalib(x, y, first); return;
    case PG_LISTEN: tapListen(x, y, first); return;
    case PG_APP: tapApp(x, y, first); return;
  }
#endif
}

// ---------- touch (shared by the gauge and the updater) ----------
static uint32_t touchAt = 0;                                           // the last contact
static void pollTouch(uint32_t now) {
  static uint32_t repAt = 0;
  bool t = ts.tirqTouched() && ts.touched();
  if (t) {
    touchAt = now;
    TS_Point p = ts.getPoint();
    int x = constrain(map(p.x, 200, 3700, 1, 320), 0, 319), y = constrain(map(p.y, 240, 3800, 1, 240), 0, 239);
    if (flipScr) { x = 319 - x; y = 239 - y; }                       // the touch layer turns with the glass
    if (!wasTouched) {
      repAt = now + 450;
      if (screenOff) { screenOff = false; applyBright(); } else handleTouch(x, y, true);
    } else if ((int32_t)(now - repAt) >= 0) { repAt = now + 110; if (!screenOff) handleTouch(x, y, false); }
  }
  wasTouched = t || (wasTouched && now - touchAt < 30);                // v1.5.5: a finger is gone after 30 ms without contact: a short loss of pressure is not a second tap
}
static void initPanel() {
  tft.init(); tft.setRotation(flipScr ? 3 : 1); tft.setSwapBytes(true); applyInvert(); tft.fillScreen(0); invalidatePanel();
  ledcSetup(0, 5000, 8); ledcAttachPin(21, 0); applyBright();
  tsSPI.begin(25, 39, 32, 33); ts.begin(tsSPI); ts.setRotation(1);
}

#ifdef UPD_BUILD
// ---------- updater image: no OBD task and no CAN / K-line code running, only the update pages ----------
void setup() {
  Serial.begin(115200);
  pinMode(4, OUTPUT); pinMode(16, OUTPUT); pinMode(17, OUTPUT);
  digitalWrite(4, HIGH); digitalWrite(16, HIGH); digitalWrite(17, HIGH);
  loadPrefs(); initPanel();
  scr = PG_UPD; redraw = true;
  updBegin();
}
void loop() {
  uint32_t now = millis(); static uint32_t tUI = 0;
  pollTouch(now);
  updLoop(now);
  if (redraw || now - tUI >= 80) { tUI = now; redraw = false; renderFrame(); }
  delay(5);
}
#else
// ---------- engine stop -> park screen ----------
static void parkStep(uint32_t now) {
  bool ok; float rpm = getVal(0x0C, ok); if (!ok) rpm = 0;
  if (rpm > 500) { if (!demoMode) engineRan = true; rpmZeroAt = 0; bool bo; float bv = getVal(0x42, bo); if (bo && bv > 5) parkBatt = bv; }
  if (scr == PG_PARK) {
    if (rpm > 500 && !demoMode) { if (screenOff) { screenOff = false; applyBright(); } newDrive(); nav(PG_DASH); return; }
    if (!screenOff && now - parkAt > 180000u) { screenOff = true; ledcWrite(0, 0); }
    return;
  }
  if (!parkOn || demoMode || scr == PG_SPLASH || alertOn != AK_NONE || !engineRan) return;
  if (rpm < 300) {
    if (!rpmZeroAt) rpmZeroAt = now;
    else if (now - rpmZeroAt > 6000) { engineRan = false; screenOff = false; rpmZeroAt = 0; nav(PG_PARK); }
  } else rpmZeroAt = 0;
}

void setup() {
  Serial.setRxBufferSize(1024);                                                // the Jet Honda APP link (MFB-LINK) arrives here
  Serial.begin(115200);
  mfbMx = xSemaphoreCreateMutex();
  pinMode(4, OUTPUT); digitalWrite(4, HIGH);                                  // CYD RGB LED off (active low); GPIO16 / 17 belong to the CAN module (idle below, after the pin choice is loaded)
  loadPrefs(); updNoteVersion();
  canPinsIdle();                                                              // CAN TX rests high (recessive), RX is an input: the transceiver is never held dominant
  initPanel();
  linkState = demoMode ? 0 : 1;
  if (demoMode && !slotsCustom) autoSlots();
  tripReset(); peaksClear(pkD); logRamClear(); logLoad();                     // v1.5.2: the log goes on where the last drive left it
  scr = PG_SPLASH; splashAt = millis(); redraw = true; updateWants();
  xTaskCreatePinnedToCore(obdTask, "obd", 16384, nullptr, 1, nullptr, 0);   // the OBD / app-link task: generous stack (the Honda table / app sync code keeps a few buffers on it)
  xTaskCreatePinnedToCore(mfbTask, "mfb", 6144, nullptr, 1, nullptr, 1);     // the Jet Honda APP link while the car mode is on (the K-line mode serves it inside obdTask)
#ifndef UPD_BUILD
  xTaskCreatePinnedToCore(appBleTask, "appble", 8192, nullptr, 1, nullptr, 1);   // Bluetooth LE for the Jet Honda APP: starts the server, keeps it advertising
#endif
}

// v1.5.5: everything that writes to the flash by itself (both cores stand still meanwhile): one write per pass, right after a finished frame, and not while the owner is touching the screen (put off for 5 s at most)
static void flashStep(uint32_t now) {
  static uint32_t holdAt = 0;
  if (touchAt && now - touchAt < 800 && !logNow) { if (!holdAt) holdAt = now | 1; if ((int32_t)(now - holdAt) < 5000) return; }
  holdAt = 0;
  static uint32_t lpAt = 0; static bool lpOnce = false;                                                     // v1.4.6: the learned PIDs: 10 s after the first change, then at most once a minute
  if (protoDirty) { protoDirty = false; savePrefs(); }
  else if (lpDirty && (int32_t)(now - lpDirtyAt) > 10000 && (!lpOnce || now - lpAt > 60000u)) { lpOnce = true; lpAt = now; lpSave(); }
  else if (prefsDirty && now - prefsAt > 1500) { prefsDirty = false; savePrefs(); }
  else if (pkDirty && now - pkSaved > 60000u) { pkDirty = false; pkSaved = now; savePrefs(); }
  else logSaveTick();
}

void loop() {
  uint32_t now = millis();
  pollTouch(now);

  if (vinNew) { vinNew = false; vinApply(); }
  hkStep();
  updLoop(now);

  static uint32_t tSim = 0, tUI = 0, tGraph = 0; static int lastLs = -1;
  if (now - tSim >= 100) {
    float dt = (now - tSim) / 1000.0f; tSim = now;
    if (demoMode) simStep(dt);
    tripStep(dt); peaksStep(); logStep(); alertsStep(); parkStep(now);
    if (linkState != lastLs) { lastLs = linkState; if (linkState == 2 && !slotsCustom) autoSlots(); }
    if (scr == PG_SPLASH && now - splashAt > splashMs()) { if (firstRun) savePrefs(); nav(PG_DASH); }
  }
  if (now - tGraph >= 1000) { tGraph = now; graphSample(); }
  static uint32_t seenSeq = 0; bool fresh = dataSeq != seenSeq && now - tUI >= 12 && scr != PG_SPLASH;      // a new reading of something on screen: the next frame goes out within 12 ms, whatever the 33 ms beat says
  if (screenOff) flashStep(now);
  else if (redraw || fresh || now - tUI >= 33) { tUI = now; seenSeq = dataSeq; redraw = false; renderFrame(); if (!redraw) flashStep(millis()); }
  delay(1);
}
#endif
