#pragma once
// A file system in memory that can lose power at any write and can run full.
#include <map>
#include "Arduino.h"
#define FILE_READ "r"
#define FILE_WRITE "w"
#define FILE_APPEND "a"

struct PowerCut {};
using Bytes = std::vector<uint8_t>;

struct Flash {
    std::map<std::string, std::shared_ptr<Bytes>> files;
    size_t total = 715601; // SPIFFS partition of the bridge
    long writesLeft = -1; // Until the power is cut; -1 = never

    // SPIFFS stores 251 bytes per 256-byte page, plus index pages
    size_t used() const {
        size_t pages = 0;
        for (const auto& f: files) {
            size_t data = (f.second->size() + 250) / 251;
            pages += 1 + data + data / 120;
        }
        return pages * 251;
    }
    void write() {
        if (writesLeft == 0)
            throw PowerCut{};
        if (writesLeft > 0)
            writesLeft--;
    }
};
extern Flash g_flash;

class File {
public:
    File() = default;
    explicit operator bool() const { return !!p; }
    bool operator!() const { return !p; }
    bool isDirectory() const { return p && p->dir; }
    size_t size() const { return p && p->data ? p->data->size() : 0; }
    size_t write(const uint8_t *b, size_t n) {
        if (!p)
            return 0;
        for (size_t i = 0; i < n; i++) {
            g_flash.write();
            // Reports success although the rest is lost, as SPIFFS does behind its write cache
            if (size() % 251 == 0 && g_flash.used() + 251 > g_flash.total)
                return n;
            p->data->push_back(b[i]);
        }
        return n;
    }
    size_t print(char c) { return write(reinterpret_cast<uint8_t *>(&c), 1); }
    size_t println(const String& s) {
        return write(reinterpret_cast<const uint8_t *>(s.c_str()), s.length()) +
               write(reinterpret_cast<const uint8_t *>("\r\n"), 2);
    }
    int available() const { return p && p->data && p->pos < size() ? static_cast<int>(size() - p->pos) : 0; }
    int read() { return available() ? (*p->data)[p->pos++] : -1; }
    size_t read(uint8_t *b, size_t n) {
        n = std::min(n, static_cast<size_t>(available()));
        if (n) {
            memcpy(b, p->data->data() + p->pos, n);
            p->pos += n;
        }
        return n;
    }
    bool seek(size_t to) {
        if (!p || to > size())
            return false;
        p->pos = to;
        return true;
    }
    String readStringUntil(char end) {
        String line;
        int c;
        while ((c = read()) >= 0 && c != end)
            line += static_cast<char>(c);
        return line;
    }
    void flush() {}
    void close() { p.reset(); }
    const char *path() const { return p->path.c_str(); }
    const char *name() const { return p->path.c_str() + p->path.rfind('/') + 1; }
    File openNextFile();

private:
    friend struct SpiffsStub;
    struct Open {
        std::string path;
        std::shared_ptr<Bytes> data;
        size_t pos = 0;
        bool dir = false;
        std::vector<std::string> entries;
        size_t next = 0;
    };
    std::shared_ptr<Open> p;
};

struct SpiffsStub {
    File open(const String& path, const char *mode = FILE_READ) {
        File f;
        auto o = std::make_shared<File::Open>();
        o->path = path.c_str();
        auto it = g_flash.files.find(o->path);
        if (mode[0] == 'r') {
            if (it != g_flash.files.end()) {
                o->data = it->second;
            } else {
                o->dir = true;
                for (const auto& e: g_flash.files) {
                    if (e.first.rfind(o->path + "/", 0) == 0)
                        o->entries.push_back(e.first);
                }
                if (o->entries.empty() && o->path.find('.') != std::string::npos)
                    return f;
            }
        } else {
            g_flash.write();
            if (it == g_flash.files.end() || mode[0] == 'w')
                g_flash.files[o->path] = std::make_shared<Bytes>();
            o->data = g_flash.files[o->path];
            o->pos = o->data->size();
        }
        f.p = o;
        return f;
    }
    bool exists(const String& path) { return g_flash.files.count(path.c_str()) > 0; }
    bool remove(const String& path) {
        g_flash.write();
        auto it = g_flash.files.find(path.c_str());
        if (it != g_flash.files.end())
            it->second->clear(); // Open handles of a deleted file read nothing more
        return g_flash.files.erase(path.c_str()) > 0;
    }
    size_t totalBytes() { return g_flash.total; }
    size_t usedBytes() { return g_flash.used(); }
};
extern SpiffsStub SPIFFS;

inline File File::openNextFile() {
    while (p->next < p->entries.size()) {
        const std::string& name = p->entries[p->next++];
        if (g_flash.files.count(name))
            return SPIFFS.open(name.c_str());
    }
    return File();
}
