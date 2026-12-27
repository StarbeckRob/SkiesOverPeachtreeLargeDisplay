#pragma once

// Copy this file to secrets.h and fill in the real values.
// secrets.h is gitignored.

struct WifiCred {
  const char* ssid;
  const char* pass;
};

WifiCred knownNetworks[] = {
  { "your-ssid", "your-password" },
};
const int NUM_NETWORKS = sizeof(knownNetworks) / sizeof(knownNetworks[0]);
