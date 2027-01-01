#pragma once
#define WL_CONNECTED 3
struct WiFiStub {
    int status() { return WL_CONNECTED; }
    int RSSI() { return -60; }
};
extern WiFiStub WiFi;
