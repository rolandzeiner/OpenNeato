#pragma once
#include <heatshrink_decoder.h>
#include <heatshrink_encoder.h>
#include "SPIFFS.h"
#include "config.h"
#include "json_fields.h"
#include "loop_task.h"

struct LogReader {
    virtual ~LogReader() = default;
    virtual size_t read(uint8_t *buffer, size_t maxLen) = 0;
};
struct PlainLogReader : LogReader {
    File file;
    explicit PlainLogReader(File f) : file(f) {}
    size_t read(uint8_t *b, size_t n) override { return file.read(b, n); }
};
struct BufferedLogReader : LogReader {
    BufferedLogReader(File, String) {}
    size_t read(uint8_t *, size_t) override { return 0; }
};
// read() is the firmware's own, run.sh takes it from data_logger.cpp
struct CompressedLogReader : LogReader {
    File file;
    heatshrink_decoder hsd;
    uint8_t inBuf[512];
    size_t inBufLen = 0;
    size_t inBufOff = 0;
    bool inputDone = false;
    bool finished = false;
    explicit CompressedLogReader(File f) : file(f) { heatshrink_decoder_reset(&hsd); }
    size_t read(uint8_t *buffer, size_t maxLen) override;
};
struct DataLogger {
    void logGenericEvent(const String&, const std::vector<Field>& = {}) {}
};
