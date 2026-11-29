
#ifndef SERVO_CALIBRATION_H
#define SERVO_CALIBRATION_H
#include <Preferences.h>

// Per-channel servo calibration, stored in NVS ("hxc" namespace).
// trim is in 0.1 deg steps; min_deg/max_deg clamp the command envelope
// (set_servo_deg already consumes them). Write path: serial cmd 'w' after
// a horn-screw fix, values from CALIBRATION_PROCEDURE.md bench checks.
struct ServoCal {
  int8_t  trim;     // x0.1 deg, -99..99
  float   min_deg;  // commanded-angle clamp
  float   max_deg;
};

extern ServoCal g_cal[12];

void cal_load() {
  Preferences prefs;
  prefs.begin("hxc", true);
  for (int i = 0; i < 12; i++) {
    char key[8]; snprintf(key, sizeof(key), "ch%d", i);
    g_cal[i].trim    = prefs.getInt((std::string(key) + "_t").c_str(), 0);
    g_cal[i].min_deg = prefs.getFloat((std::string(key) + "_lo").c_str(), 0.0f);
    g_cal[i].max_deg = prefs.getFloat((std::string(key) + "_hi").c_str(), 180.0f);
  }
  prefs.end();
}

void cal_save() {
  Preferences prefs;
  prefs.begin("hxc", false);
  for (int i = 0; i < 12; i++) {
    char key[8]; snprintf(key, sizeof(key), "ch%d", i);
    prefs.putInt((std::string(key) + "_t").c_str(), g_cal[i].trim);
    prefs.putFloat((std::string(key) + "_lo").c_str(), g_cal[i].min_deg);
    prefs.putFloat((std::string(key) + "_hi").c_str(), g_cal[i].max_deg);
  }
  prefs.end();
}
#endif
