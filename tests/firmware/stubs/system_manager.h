#pragma once
#include <ctime>
extern time_t g_now;
struct SystemManager {
    time_t now() const { return g_now; }
};
