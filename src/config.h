#pragma once
// ---------------------------------------------------------------------------
//  All the names you might want to change are here.
//
//  Each attribute comes from the device whose Bluetooth name contains the
//  text below (case doesn't matter). The same name may be used for several
//  attributes: that device is then connected once and serves all of them.
//  A device that matches but doesn't have the needed service is skipped.
//  The serial monitor (115200 baud) lists every named device it sees.
//
//  RESISTANCE: the trainer Zwift controls (needs FTMS).
//  POWER:      a power meter (Cycling Power) or a trainer (FTMS).
//  CADENCE:    a power meter with crank data (Cycling Power) or a trainer (FTMS).
//  HR:         a heart rate strap (Heart Rate service).
// ---------------------------------------------------------------------------

// Name the Apple TV / Zwift shows for the bridge
#define BRIDGE_NAME      "BLE Bridge"

#define RESISTANCE_NAME  "KICKR CORE"
#define POWER_NAME       "INSPIDER"
#define CADENCE_NAME     "INSPIDER"
#define HR_NAME          "Helio"
