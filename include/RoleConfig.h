#pragma once

#include <stdint.h>
#include <stddef.h>

// =====================================================
// Per-board role and settings
// =====================================================
// One firmware image runs as either the rover bridge (BLE <-> F9P) or the
// base station (F9P RTCM -> Wi-Fi -> NTRIP caster). Which one, plus the base's
// Wi-Fi/caster settings, lives in the `bridgecfg` flash partition
// (partitions.csv), written by tools/flash_bridge.py at flash time - so no
// passwords are ever compiled in or committed.
//
// Partition format (little-endian), shared with tools/flash_bridge.py:
//   0  4  magic "GBCF"
//   4  2  format version (1)
//   6  2  payload length N
//   8  N  payload: UTF-8 "key=value\n" lines
//   8+N 4 CRC-32 (zlib/IEEE) of the payload
// Unknown keys are ignored. A blank/erased partition (or a bad magic/CRC)
// means "rover with defaults", so boards flashed before roles existed keep
// working as rovers.

enum class BridgeRole : uint8_t { Rover, Base };

struct RoleConfig {
    BridgeRole role = BridgeRole::Rover;
    bool fromPartition = false; // false = nothing valid stored; defaults used

    // Base station only
    char wifiSsid[33]       = "";
    char wifiPassword[65]   = "";
    char casterHost[65]     = "rtk2go.com";
    uint16_t casterPort     = 2101;
    char mountpoint[65]     = "";
    char sourcePassword[65] = "";
    int  gnssBaud           = 115200;

    const char* roleName() const { return role == BridgeRole::Base ? "BASE" : "ROVER"; }

    // Reads the `bridgecfg` partition; on any problem, leaves the defaults
    // (rover) in place and says why on the console.
    static RoleConfig load();

    // Parses a raw partition image (exposed for host tests).
    static bool parse(const uint8_t* image, size_t length, RoleConfig& out);
};
