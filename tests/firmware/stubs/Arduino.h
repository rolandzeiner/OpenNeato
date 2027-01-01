#pragma once
// Just enough of the Arduino core to run cleaning_history.cpp on a computer.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <functional>
#include <memory>
#include <string>
#include <vector>

class String {
public:
    String() = default;
    String(const char *text) : s(text ? text : "") {}
    String(const std::string& text) : s(text) {}
    explicit String(char c) : s(1, c) {}
    explicit String(int v) : s(std::to_string(v)) {}
    explicit String(unsigned v) : s(std::to_string(v)) {}
    explicit String(long v) : s(std::to_string(v)) {}
    explicit String(unsigned long v) : s(std::to_string(v)) {}
    explicit String(double v, unsigned decimals = 2) {
        char buf[64];
        snprintf(buf, sizeof buf, "%.*f", static_cast<int>(decimals), v);
        s = buf;
    }

    const char *c_str() const { return s.c_str(); }
    unsigned length() const { return s.size(); }
    bool isEmpty() const { return s.empty(); }
    bool reserve(size_t n) {
        s.reserve(n);
        return true;
    }
    char operator[](size_t i) const { return i < s.size() ? s[i] : 0; }
    char charAt(size_t i) const { return (*this)[i]; }
    int indexOf(const String& t, unsigned from = 0) const { return pos(s.find(t.s, from)); }
    int indexOf(char c, unsigned from = 0) const { return pos(s.find(c, from)); }
    int lastIndexOf(char c) const { return pos(s.rfind(c)); }
    bool startsWith(const String& t) const { return s.compare(0, t.s.size(), t.s) == 0; }
    bool endsWith(const String& t) const {
        return s.size() >= t.s.size() && s.compare(s.size() - t.s.size(), t.s.size(), t.s) == 0;
    }
    String substring(unsigned from) const { return from < s.size() ? String(s.substr(from)) : String(); }
    String substring(unsigned from, unsigned to) const {
        return from < s.size() && to > from ? String(s.substr(from, to - from)) : String();
    }
    void trim() {
        size_t a = 0, b = s.size();
        while (a < b && isspace(static_cast<unsigned char>(s[a])))
            a++;
        while (b > a && isspace(static_cast<unsigned char>(s[b - 1])))
            b--;
        s = s.substr(a, b - a);
    }
    long toInt() const { return atol(s.c_str()); }
    float toFloat() const { return static_cast<float>(atof(s.c_str())); }

    String& operator+=(const String& t) {
        s += t.s;
        return *this;
    }
    String& operator+=(const char *t) {
        s += t;
        return *this;
    }
    String& operator+=(char c) {
        s += c;
        return *this;
    }
    friend String operator+(String a, const String& b) { return a += b; }
    friend bool operator==(const String& a, const String& b) { return a.s == b.s; }
    friend bool operator!=(const String& a, const String& b) { return a.s != b.s; }
    friend bool operator<(const String& a, const String& b) { return a.s < b.s; }
    friend bool operator>(const String& a, const String& b) { return a.s > b.s; }

private:
    std::string s;
    static int pos(size_t p) { return p == std::string::npos ? -1 : static_cast<int>(p); }
};

extern unsigned long g_ms;
inline unsigned long millis() {
    return g_ms;
}
