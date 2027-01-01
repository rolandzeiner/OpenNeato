#include "cleaning_history.h"
#include "json_fields.h"
#include "neato_serial.h"
#include "system_manager.h"
#include <SPIFFS.h>
#include <WiFi.h>
#include <algorithm>
#include <cmath>
#include <esp_task_wdt.h>

// Heatshrink decompression can drop a byte that merges two JSONL lines into
// one, so substring matching isn't enough — validate the braces balance and
// nothing trails the top-level object before embedding into /api/history.
static bool isValidMetaLine(const String& line, const char *expectedTypePrefix) {
    if (line.length() < 2 || line[0] != '{' || line[line.length() - 1] != '}')
        return false;
    if (line.indexOf(expectedTypePrefix) < 0)
        return false;
    int depth = 0;
    bool inString = false;
    bool escape = false;
    for (size_t i = 0; i < line.length(); i++) {
        char c = line[i];
        if (escape) {
            escape = false;
            continue;
        }
        if (inString) {
            if (c == '\\')
                escape = true;
            else if (c == '"')
                inString = false;
            continue;
        }
        if (c == '"')
            inString = true;
        else if (c == '{')
            depth++;
        else if (c == '}') {
            depth--;
            if (depth < 0)
                return false;
            // Reject trailing content after the top-level object closes
            if (depth == 0 && i != line.length() - 1)
                return false;
        }
    }
    return depth == 0 && !inString;
}

// Opens an interrupted session for appending. A power cut can leave its last line half
// written; end that line first, or the next one is glued onto it and both are lost.
static File openInterruptedSession(const String& path) {
    bool endsInsideLine = false;
    File f = SPIFFS.open(path, FILE_READ);
    if (f) {
        size_t size = f.size();
        endsInsideLine = size > 0 && f.seek(size - 1) && f.read() != '\n';
        f.close();
    }
    File out = SPIFFS.open(path, FILE_APPEND);
    if (out && endsInsideLine)
        out.print('\n');
    return out;
}

// Sessions are named after their start time. Compared as numbers, because a run that began before
// the clock was set is called something like 36.jsonl, which as text sorts after every real date.
static unsigned long sessionNumber(const String& path) {
    return strtoul(path.c_str() + path.lastIndexOf('/') + 1, nullptr, 10);
}

static bool isFinished(const String& lastLine) {
    return isValidMetaLine(lastLine, "\"type\":\"summary\"");
}

// Anything earlier means the clock was not set yet
static const time_t CLOCK_SET_AFTER = 1600000000;

CleaningHistory::CleaningHistory(NeatoSerial& neato, DataLogger& logger, SystemManager& sysMgr) :
    LoopTask(HISTORY_INTERVAL_IDLE_MS), neato(neato), dataLogger(logger), systemManager(sysMgr) {
    TaskRegistry::add(this);
}

void CleaningHistory::setShared(String& target, const String& value) {
    std::lock_guard<std::mutex> lock(sharedMutex);
    target = value;
}

CleaningHistory::LiveFiles CleaningHistory::liveFiles() const {
    std::lock_guard<std::mutex> lock(sharedMutex);
    LiveFiles live;
    if (collecting) {
        live.active = activeFilePath;
        live.mode = cleanMode;
    }
    if (compressing) {
        live.compressSrc = compressSrcPath;
        live.compressDst = compressDstPath;
    }
    return live;
}

void CleaningHistory::forgetMeta(const String& name) {
    std::lock_guard<std::mutex> lock(sharedMutex);
    metaCache.erase(name);
}

void CleaningHistory::notifyCleanStart() {
    if (collecting)
        return; // Already recording
    setInterval(HISTORY_INTERVAL_ACTIVE_MS);
}

void CleaningHistory::tick() {
    // Run incremental compression when a session just finished
    if (compressing) {
        if (compressStep())
            finishCompression();
        return;
    }

    if (fetchPending)
        return;

    if (collecting) {
        // Keep a recent battery reading from while the robot is on battery power.
        // The end-of-session read can return 0% right after docking.
        sampleBattery();

        // Periodically flush buffered pose snapshots to disk
        if (!writeBuffer.empty() && millis() - lastFlushMs >= HISTORY_FLUSH_INTERVAL_MS) {
            flushWriteBuffer();
        }
        if (makeRoomTicker.elapsed(HISTORY_MAKE_ROOM_MS))
            makeRoom();
        collectSnapshot();
    } else {
        checkState();
        // Not before the robot has answered: an interrupted recording is still uncompressed then and
        // over budget. checkState() may also just have started a recording or a compression.
        if (!prevUiState.isEmpty() && !collecting && !compressing)
            enforceLimits();
    }
}

// -- State watching (idle mode) ----------------------------------------------

void CleaningHistory::checkState() {
    fetchPending = true;
    neato.getState([this](bool ok, const RobotState& state) {
        fetchPending = false;
        if (!ok)
            return;

        bool wasCleaning = isCleaningState(prevUiState);
        bool nowCleaning = isCleaningState(state.uiState);

        // CLEANINGSUSPENDED + Charging_Cleaning means the robot is on the dock
        // recharging mid-clean and will resume automatically — treat as active
        bool isMidCleanRecharge = isSuspendedState(state.uiState) && state.robotState.indexOf("Charging_Cleaning") >= 0;

        // First poll after boot: if the robot is idle, finalize any orphan sessions
        // left by a previous crash/reboot so they don't get merged into the next clean
        if (prevUiState.isEmpty() && !nowCleaning && !isMidCleanRecharge && !recoveryAttempted) {
            recoveryAttempted = true;
            finalizeOrphanSessions();
        }

        if (!wasCleaning && (nowCleaning || isMidCleanRecharge) && !recoverCollection(state.uiState)) {
            startCollection(state.uiState);
        }

        prevUiState = state.uiState;
    });
}

bool CleaningHistory::isCleaningState(const String& uiState) {
    return uiState.indexOf("HOUSECLEANINGRUNNING") >= 0 || uiState.indexOf("HOUSECLEANINGPAUSED") >= 0 ||
           uiState.indexOf("SPOTCLEANINGRUNNING") >= 0 || uiState.indexOf("SPOTCLEANINGPAUSED") >= 0 ||
           uiState.indexOf("MANUALCLEANING") >= 0;
}

bool CleaningHistory::isPausedState(const String& uiState) {
    return uiState.indexOf("CLEANINGPAUSED") >= 0;
}

bool CleaningHistory::isDockingState(const String& uiState) {
    return uiState.indexOf("DOCKING") >= 0;
}

bool CleaningHistory::isSuspendedState(const String& uiState) {
    return uiState.indexOf("CLEANINGSUSPENDED") >= 0;
}

String CleaningHistory::cleanModeFromState(const String& uiState) {
    if (uiState.indexOf("HOUSECLEANING") >= 0)
        return "house";
    if (uiState.indexOf("SPOTCLEANING") >= 0)
        return "spot";
    if (uiState.indexOf("MANUALCLEANING") >= 0)
        return "manual";
    return "unknown";
}

void CleaningHistory::resetSession() {
    snapshotCount = 0;
    rechargeCount = 0;
    totalDistance = 0.0f;
    totalRotation = 0.0f;
    maxDistFromOrigin = 0.0f;
    errorsDuringClean = 0;
    prevHadError = false;
    hasPrevPose = false;
    prevX = 0.0f;
    prevY = 0.0f;
    prevTheta = 0.0f;
    originX = 0.0f;
    originY = 0.0f;
    visitedCells.clear();
    setShared(cleanMode, "");
    sessionStartTime = 0;
    sessionStartMs = millis();
    batteryStart = -1;
    firstSnapshotTs = -1.0f;
    maxSnapshotTs = -1.0f;
    lastSnapshotTs = -1.0f;
    storageFull = false;
    batteryLastValid = -1;
    batterySampleAt = 0;
    recharging = false;
}

void CleaningHistory::startCollection(const String& uiState) {
    resetSession();

    setShared(cleanMode, cleanModeFromState(uiState));
    sessionStartTime = systemManager.now();

    // Create session file: /history/<epoch>.jsonl
    setShared(activeFilePath, String(HISTORY_DIR) + "/" + String(static_cast<long>(sessionStartTime)) + ".jsonl");
    activeFile = SPIFFS.open(activeFilePath, FILE_WRITE);
    if (!activeFile) {
        LOG("HIST", "Failed to create session file: %s", activeFilePath.c_str());
        return;
    }
    activeFileBytes = 0;
    collecting = true;

    // Fetch battery level for session metadata, then write header
    neato.getCharger([this](bool ok, const ChargerData& charger) {
        if (ok && charger.fuelPercent > 0) {
            batteryStart = charger.fuelPercent;
            if (!charger.chargingActive)
                batteryLastValid = charger.fuelPercent;
        }
        writeSessionHeader();
    });

    batterySampleAt = millis();
    setInterval(HISTORY_INTERVAL_ACTIVE_MS);
    LOG("HIST", "Collection started (mode: %s, file: %s)", cleanMode.c_str(), activeFilePath.c_str());
    dataLogger.logGenericEvent("history_start", {{"mode", cleanMode, FIELD_STRING}});
}

void CleaningHistory::stopCollection() {
    // Flush any buffered snapshots before writing summary
    flushWriteBuffer();

    // Discard sessions that are too short to produce a useful map
    if (snapshotCount < HISTORY_MIN_SNAPSHOTS) {
        if (activeFile) {
            activeFile.close();
        }
        SPIFFS.remove(activeFilePath);

        LOG("HIST", "Session discarded (%u snapshots < %d minimum)", snapshotCount, HISTORY_MIN_SNAPSHOTS);
        dataLogger.logGenericEvent("history_discard", {{"snapshots", String(snapshotCount), FIELD_INT}});

        // Mark stats invalid so NotificationManager doesn't enrich a "done"
        // notification with stale data from the previous session.
        lastCleanStats.valid = false;
        lastCleanStats.sessionId = ++sessionCounter;

        collecting = false;
        recharging = false;
        setInterval(HISTORY_INTERVAL_IDLE_MS);
        return;
    }

    // Fetch final battery level for summary. While docked and charging the robot
    // can reset its fuel gauge to 0%, so prefer the last reading taken on battery power.
    neato.getCharger([this](bool ok, const ChargerData& charger) {
        int batteryEndRaw = ok ? charger.fuelPercent : -1;
        bool charging = ok && charger.chargingActive;
        int batteryEnd = batteryEndRaw;
        if ((!ok || charging || batteryEnd <= 0) && batteryLastValid > 0) {
            LOG("HIST", "End battery read %d%%, using last valid %d%%", batteryEnd, batteryLastValid);
            batteryEnd = batteryLastValid;
        }
        if (batteryEnd <= 0)
            batteryEnd = -1; // Unknown - omit instead of writing a misleading 0

        writeSessionSummary(batteryEnd);

        // Close the raw file
        if (activeFile) {
            activeFile.close();
        }

        collecting = false;
        recharging = false;
        setInterval(HISTORY_INTERVAL_IDLE_MS);

        float areaCovered = static_cast<float>(visitedCells.size()) * HISTORY_AREA_CELL_M * HISTORY_AREA_CELL_M;

        // Snapshot stats for notification enrichment (survives resetSession).
        // sessionId increments last so NotificationManager can detect that
        // the async charger fetch above has finalized the stats.
        lastCleanStats.valid = true;
        lastCleanStats.mode = cleanMode;
        lastCleanStats.durationSec = sessionDuration(systemManager.now());
        lastCleanStats.areaCoveredM2 = areaCovered;
        lastCleanStats.distanceM = totalDistance;
        lastCleanStats.batteryStart = batteryStart;
        lastCleanStats.batteryEnd = batteryEnd;
        lastCleanStats.recharges = rechargeCount;
        lastCleanStats.sessionId = ++sessionCounter;

        LOG("HIST", "Collection stopped (%u snapshots, %.1fm², %d recharges)", snapshotCount, areaCovered,
            rechargeCount);
        dataLogger.logGenericEvent("history_stop", {{"snapshots", String(snapshotCount), FIELD_INT},
                                                    {"area_m2", String(areaCovered, 1), FIELD_FLOAT},
                                                    {"recharges", String(rechargeCount), FIELD_INT},
                                                    {"battery_end", String(batteryEnd), FIELD_INT},
                                                    {"battery_end_raw", String(batteryEndRaw), FIELD_INT},
                                                    {"charging", charging ? "true" : "false", FIELD_BOOL}});

        // Start non-blocking compression: raw .jsonl -> .jsonl.hs
        startCompression(activeFilePath);
    });
}

// -- Incremental compression (called from tick) ------------------------------

void CleaningHistory::startCompression(const String& srcPath) {
    setShared(compressSrcPath, srcPath);
    setShared(compressDstPath, srcPath + ".hs");
    compressSrc = SPIFFS.open(compressSrcPath, FILE_READ);
    compressDst = SPIFFS.open(compressDstPath, FILE_WRITE);
    if (!compressSrc || !compressDst) {
        if (compressSrc)
            compressSrc.close();
        if (compressDst) {
            compressDst.close();
            SPIFFS.remove(compressDstPath);
        }
        LOG("HIST", "Compression setup failed, keeping raw file");
        return;
    }
    heatshrink_encoder_reset(&compressEncoder);
    compressInputDone = false;
    compressFailed = false;
    compressing = true;
    setInterval(HISTORY_COMPRESS_INTERVAL_MS);
    LOG("HIST", "Starting compression: %s -> %s", compressSrcPath.c_str(), compressDstPath.c_str());
}

void CleaningHistory::finishCompression() {
    compressSrc.close();
    compressDst.close();

    // The raw file goes only once the copy has been read back to its last line: when the storage
    // runs full, SPIFFS may report a write as done and lose it later.
    String firstLine, lastLine;
    if (!compressFailed) {
        readFirstLastLines(compressDstPath, true, firstLine, lastLine);
        compressFailed = !isFinished(lastLine);
    }
    String name = compressDstPath.substring(compressDstPath.lastIndexOf('/') + 1);
    if (compressFailed) {
        SPIFFS.remove(compressDstPath);
        LOG("HIST", "Compression failed, keeping %s", compressSrcPath.c_str());
        dataLogger.logGenericEvent("history_compress_fail", {{"path", compressSrcPath, FIELD_STRING}});
    } else {
        SPIFFS.remove(compressSrcPath);
        LOG("HIST", "Compression done: %s", compressDstPath.c_str());

        // Cache the lines just read, so the next list request need not decompress the file.
        // Member-wise, and by copy. Assigning a whole CachedMeta move-assigns its
        // Strings, and String::operator=(String&&) memmoves from the source
        // buffer without ever checking it for null -- which is exactly what an
        // unset String holds. Same defect as the serial queue panic of
        // 2026-08-31, same fix: String::operator=(const String&) does check.
        std::lock_guard<std::mutex> lock(sharedMutex);
        CachedMeta& metaEntry = metaCache[name];
        metaEntry.session = isValidMetaLine(firstLine, "\"type\":\"session\"") ? firstLine : String("");
        metaEntry.summary = lastLine;
    }
    compressing = false;
    setInterval(HISTORY_INTERVAL_IDLE_MS);
}

bool CleaningHistory::compressStep() {
    static const size_t CHUNK_SIZE = 512;
    uint8_t inBuf[CHUNK_SIZE];
    uint8_t outBuf[CHUNK_SIZE];

    if (!compressInputDone) {
        int bytesRead = compressSrc.read(inBuf, CHUNK_SIZE);
        if (bytesRead <= 0) {
            compressInputDone = true;
        } else {
            size_t offset = 0;
            while (offset < static_cast<size_t>(bytesRead)) {
                size_t sunk = 0;
                HSE_sink_res sres =
                        heatshrink_encoder_sink(&compressEncoder, inBuf + offset, bytesRead - offset, &sunk);
                if (sres < 0) {
                    LOG("HIST", "Heatshrink sink error");
                    compressFailed = true;
                    return true;
                }
                offset += sunk;

                size_t outSz = 0;
                HSE_poll_res pres;
                do {
                    pres = heatshrink_encoder_poll(&compressEncoder, outBuf, CHUNK_SIZE, &outSz);
                    if (pres < 0) {
                        LOG("HIST", "Heatshrink poll error");
                        compressFailed = true;
                        return true;
                    }
                    if (outSz > 0 && compressDst.write(outBuf, outSz) != outSz) {
                        compressFailed = true;
                        return true;
                    }
                } while (pres == HSER_POLL_MORE);
            }
        }
        return false;
    }

    // Input exhausted — finish encoding
    HSE_finish_res fres = heatshrink_encoder_finish(&compressEncoder);
    if (fres < 0) {
        LOG("HIST", "Heatshrink finish error");
        compressFailed = true;
        return true;
    }

    size_t outSz = 0;
    HSE_poll_res pres;
    do {
        pres = heatshrink_encoder_poll(&compressEncoder, outBuf, CHUNK_SIZE, &outSz);
        if (pres < 0) {
            LOG("HIST", "Heatshrink poll error during finish");
            compressFailed = true;
            return true;
        }
        if (outSz > 0 && compressDst.write(outBuf, outSz) != outSz) {
            compressFailed = true;
            return true;
        }
    } while (pres == HSER_POLL_MORE);

    return (fres == HSER_FINISH_DONE);
}

// -- Session header/summary --------------------------------------------------

void CleaningHistory::writeSessionHeader() {
    std::vector<Field> fields = {{"type", "session", FIELD_STRING}, {"mode", cleanMode, FIELD_STRING}};
    if (sessionStartTime > 0)
        fields.push_back({"time", String(static_cast<long>(sessionStartTime)), FIELD_INT});
    if (batteryStart >= 0)
        fields.push_back({"battery", String(batteryStart), FIELD_INT});
    writeLine(fieldsToJson(fields));
}

long CleaningHistory::sessionDuration(time_t endTime) const {
    // Started before the clock was set, ended after: the two cannot be subtracted
    if (sessionStartTime < CLOCK_SET_AFTER && endTime >= CLOCK_SET_AFTER)
        return static_cast<long>((millis() - sessionStartMs) / 1000);
    return sessionStartTime > 0 && endTime > sessionStartTime ? static_cast<long>(endTime - sessionStartTime) : 0;
}

void CleaningHistory::writeSessionSummary(int batteryEnd, time_t endTime) {
    if (endTime <= 0)
        endTime = systemManager.now();
    long duration = sessionDuration(endTime);
    float areaCovered = static_cast<float>(visitedCells.size()) * HISTORY_AREA_CELL_M * HISTORY_AREA_CELL_M;
    std::vector<Field> fields = {{"type", "summary", FIELD_STRING}};
    if (endTime > 0)
        fields.push_back({"time", String(static_cast<long>(endTime)), FIELD_INT});
    fields.push_back({"duration", String(duration), FIELD_INT});
    fields.push_back({"mode", cleanMode, FIELD_STRING});
    fields.push_back({"recharges", String(rechargeCount), FIELD_INT});
    fields.push_back({"snapshots", String(static_cast<int>(snapshotCount)), FIELD_INT});
    fields.push_back({"distanceTraveled", String(totalDistance, 2), FIELD_FLOAT});
    fields.push_back({"maxDistFromOrigin", String(maxDistFromOrigin, 2), FIELD_FLOAT});
    fields.push_back({"totalRotation", String(totalRotation, 1), FIELD_FLOAT});
    fields.push_back({"areaCovered", String(areaCovered, 2), FIELD_FLOAT});
    fields.push_back({"errorsDuringClean", String(errorsDuringClean), FIELD_INT});
    if (batteryStart >= 0)
        fields.push_back({"batteryStart", String(batteryStart), FIELD_INT});
    if (batteryEnd >= 0)
        fields.push_back({"batteryEnd", String(batteryEnd), FIELD_INT});
    writeLine(fieldsToJson(fields));
}

// -- Buffered file writing ---------------------------------------------------
// Pose snapshots accumulate in writeBuffer; flushed every HISTORY_FLUSH_INTERVAL_MS
// or when the session ends (stopCollection / recovery). This reduces flash wear
// from one write every second to one write every 30s during a cleaning session.
// Session header, summary, and recharge markers flush immediately since they
// are rare one-shot writes where crash safety matters.

void CleaningHistory::writeLine(const String& line) {
    if (!activeFile)
        return;
    activeFile.println(line);
    activeFile.flush();
    activeFileBytes = activeFile.size();
}

void CleaningHistory::bufferLine(const String& line) {
    if (!activeFile)
        return;
    std::lock_guard<std::mutex> lock(sharedMutex);
    writeBuffer.push_back(line);
}

void CleaningHistory::flushWriteBuffer() {
    if (writeBuffer.empty() || !activeFile)
        return;
    // Build a single string and write once to minimize SPIFFS COW metadata updates
    String batch;
    size_t total = 0;
    for (const auto& line: writeBuffer) {
        total += line.length() + 1;
    }
    batch.reserve(total);
    for (const auto& line: writeBuffer) {
        batch += line;
        batch += '\n';
    }
    activeFile.write(reinterpret_cast<const uint8_t *>(batch.c_str()), batch.length());
    activeFile.flush();
    activeFileBytes = activeFile.size();
    lastFlushMs = millis();
    std::lock_guard<std::mutex> lock(sharedMutex);
    writeBuffer.clear();
}

// -- Snapshot collection (active mode) ---------------------------------------

static bool parsePose(const String& raw, float& x, float& y, float& theta, float& time) {
    int xPos = raw.indexOf("X=");
    int yPos = raw.indexOf("Y=");
    int tPos = raw.indexOf("Theta=");
    int tmPos = raw.indexOf("Time=");
    if (xPos < 0 || yPos < 0 || tPos < 0 || tmPos < 0)
        return false;

    x = raw.substring(xPos + 2).toFloat();
    y = raw.substring(yPos + 2).toFloat();
    theta = raw.substring(tPos + 6).toFloat();
    time = raw.substring(tmPos + 5).toFloat();
    return true;
}

// Parse a single JSONL line and update session accumulators (header, recharge, pose).
// Returns true if the line was a session header.
bool CleaningHistory::replayLine(const String& line) {
    auto fields = fieldsFromJson(line);
    if (fields.empty())
        return false;

    const Field *typeField = findField(fields, "type");
    if (typeField && typeField->value == "session") {
        const Field *modeField = findField(fields, "mode");
        if (modeField && !modeField->value.isEmpty())
            setShared(cleanMode, modeField->value);

        const Field *timeField = findField(fields, "time");
        if (timeField) {
            long t = timeField->value.toInt();
            if (t > 0)
                sessionStartTime = static_cast<time_t>(t);
        }

        const Field *battField = findField(fields, "battery");
        if (battField)
            batteryStart = battField->value.toInt();
        return true;
    }

    if (typeField && typeField->value == "recharge") {
        rechargeCount++;
        return false;
    }

    // Pose snapshot line
    const Field *xf = findField(fields, "x");
    const Field *yf = findField(fields, "y");
    const Field *tf = findField(fields, "t");
    if (xf && yf && tf) {
        updateAccumulators(xf->value.toFloat(), yf->value.toFloat(), tf->value.toFloat());
        const Field *tsField = findField(fields, "ts");
        if (tsField) {
            float ts = tsField->value.toFloat();
            if (firstSnapshotTs < 0.0f)
                firstSnapshotTs = ts;
            if (ts > maxSnapshotTs)
                maxSnapshotTs = ts;
        }
        snapshotCount++;
    }
    return false;
}

// Raw .jsonl files: recordings that were interrupted, or finished but not compressed. With
// stopAtFinished only those newer than the newest compressed session.
//
// The raw file is removed last when a session is compressed. If both exist, the power went in
// between and the copy may be incomplete, so the copy goes.
std::vector<String> CleaningHistory::rawSessionsNewestFirst(bool stopAtFinished) {
    std::vector<String> raw;
    std::vector<String> copies;
    unsigned long newestFinished = 0;

    File root = SPIFFS.open(HISTORY_DIR);
    if (!root || !root.isDirectory())
        return raw;
    File entry = root.openNextFile();
    while (entry) {
        String path = String(entry.path());
        if (path.endsWith(".jsonl"))
            raw.push_back(path);
        else if (path.endsWith(".jsonl.hs"))
            copies.push_back(path);
        entry = root.openNextFile();
    }

    for (const auto& copy: copies) {
        if (SPIFFS.exists(copy.substring(0, copy.length() - 3))) {
            LOG("HIST", "Removing incomplete copy: %s", copy.c_str());
            SPIFFS.remove(copy);
            forgetMeta(copy.substring(copy.lastIndexOf('/') + 1));
        } else {
            newestFinished = std::max(newestFinished, sessionNumber(copy));
        }
    }

    // Sorted through an index: moving Strings around is what the note in finishCompression() is about
    std::vector<size_t> order;
    for (size_t i = 0; i < raw.size(); i++) {
        if (!stopAtFinished || sessionNumber(raw[i]) > newestFinished)
            order.push_back(i);
    }
    std::sort(order.begin(), order.end(),
              [&raw](size_t a, size_t b) { return sessionNumber(raw[a]) > sessionNumber(raw[b]); });
    std::vector<String> sorted;
    for (size_t i: order)
        sorted.push_back(raw[i]);
    return sorted;
}

bool CleaningHistory::recoverCollection(const String& uiState) {
    // Only attempt recovery once after boot — avoid scanning filesystem on every clean start
    if (recoveryAttempted)
        return false;
    recoveryAttempted = true;

    // Everything older than the last finished session belongs to previous cleans: stop there
    std::vector<String> orphans;
    const time_t now = systemManager.now();
    for (const auto& path: rawSessionsNewestFirst(true)) {
        // A day old is not the run that is going on now. It is finalized after a later restart.
        if (now >= CLOCK_SET_AFTER && static_cast<time_t>(sessionNumber(path)) + 86400 < now)
            continue;
        String firstLine, lastLine;
        readFirstLastLines(path, false, firstLine, lastLine);
        if (!isFinished(lastLine))
            orphans.push_back(path);
    }

    if (orphans.empty())
        return false;

    // orphans are newest-first; reverse to get chronological order (oldest first)
    std::reverse(orphans.begin(), orphans.end());

    // The oldest orphan becomes the target; newer ones are merged into it then deleted
    String targetPath = orphans[0];

    if (orphans.size() > 1) {
        File target = openInterruptedSession(targetPath);
        if (target) {
            for (size_t i = 1; i < orphans.size(); i++) {
                File src = SPIFFS.open(orphans[i], FILE_READ);
                if (!src)
                    continue;
                while (src.available()) {
                    esp_task_wdt_reset();
                    String line = src.readStringUntil('\n');
                    line.trim();
                    if (line.isEmpty())
                        continue;
                    // Skip duplicate session headers from newer orphans
                    if (line.indexOf("\"type\":\"session\"") >= 0)
                        continue;
                    target.println(line);
                }
                src.close();
                target.flush(); // On disk before the source goes
                SPIFFS.remove(orphans[i]);
                LOG("HIST", "Merged orphan %s into %s", orphans[i].c_str(), targetPath.c_str());
            }
            target.close();
        }
    }

    // Now replay the merged file to rebuild accumulators
    resetSession();
    setShared(cleanMode, cleanModeFromState(uiState));
    setShared(activeFilePath, targetPath);

    File recoveryFile = SPIFFS.open(targetPath, FILE_READ);
    if (!recoveryFile)
        return false;

    bool hasSessionHeader = false;
    while (recoveryFile.available()) {
        String line = recoveryFile.readStringUntil('\n');
        line.trim();
        if (line.isEmpty())
            continue;
        esp_task_wdt_reset(); // A long session takes seconds to replay
        if (replayLine(line))
            hasSessionHeader = true;
    }
    recoveryFile.close();

    // Fall back to extracting start time from the filename
    if (sessionStartTime <= 0) {
        String name = targetPath;
        int slash = name.lastIndexOf('/');
        if (slash >= 0)
            name = name.substring(slash + 1);
        int dot = name.indexOf('.');
        if (dot > 0)
            sessionStartTime = static_cast<time_t>(name.substring(0, dot).toInt());
    }

    activeFile = openInterruptedSession(activeFilePath);
    if (!activeFile) {
        setShared(activeFilePath, "");
        resetSession();
        return false;
    }

    activeFileBytes = activeFile.size();
    collecting = true;
    setInterval(HISTORY_INTERVAL_ACTIVE_MS);
    LOG("HIST", "Recovered session: %s (%u snapshots, %zu orphans merged)", activeFilePath.c_str(), snapshotCount,
        orphans.size());
    dataLogger.logGenericEvent("history_recover", {{"path", activeFilePath, FIELD_STRING},
                                                   {"snapshots", String(snapshotCount), FIELD_INT},
                                                   {"orphans", String(static_cast<int>(orphans.size())), FIELD_INT}});

    if (!hasSessionHeader) {
        writeSessionHeader();
    }
    return true;
}

void CleaningHistory::finalizeOrphanSessions() {
    // Called once at boot when the robot is idle. Finds orphan .jsonl files
    // (no summary line, no compressed counterpart) and finalizes them: replay
    // to compute summary stats, append summary line, then start compression.
    // Finished sessions that are still uncompressed get their turn here as well.
    std::vector<String> orphans;
    for (const auto& path: rawSessionsNewestFirst(false)) {
        String firstLine, lastLine;
        readFirstLastLines(path, false, firstLine, lastLine);
        if (!isFinished(lastLine))
            orphans.push_back(path);
        else if (!compressing)
            startCompression(path);
    }

    // Finalize each orphan: replay to rebuild stats, write summary, compress
    for (const auto& orphanPath: orphans) {
        resetSession();

        // Replay to rebuild accumulators
        File f = SPIFFS.open(orphanPath, FILE_READ);
        if (!f)
            continue;
        while (f.available()) {
            String line = f.readStringUntil('\n');
            line.trim();
            if (line.isEmpty())
                continue;
            esp_task_wdt_reset(); // A long session takes seconds to replay
            replayLine(line);
        }
        f.close();

        // Extract start time from filename if not found in header
        if (sessionStartTime <= 0) {
            String name = orphanPath;
            int slash = name.lastIndexOf('/');
            if (slash >= 0)
                name = name.substring(slash + 1);
            int dot = name.indexOf('.');
            if (dot > 0)
                sessionStartTime = static_cast<time_t>(name.substring(0, dot).toInt());
        }

        // Open for append and write summary
        setShared(activeFilePath, orphanPath);
        activeFile = openInterruptedSession(orphanPath);
        if (!activeFile)
            continue;

        // Finalization runs at boot, so now() may be hours or days after the robot
        // powered off. Snapshots store the robot's uptime in "ts", so the span
        // from the first snapshot to the highest uptime seen is how long the clean
        // actually ran. The highest value wins so a truncated last line cannot
        // shorten the estimate.
        time_t endTime = sessionStartTime;
        if (sessionStartTime > 0 && firstSnapshotTs >= 0.0f && maxSnapshotTs >= firstSnapshotTs)
            endTime = sessionStartTime + static_cast<time_t>(maxSnapshotTs - firstSnapshotTs);

        writeSessionSummary(-1, endTime); // Battery end unknown for interrupted sessions
        activeFile.close();

        LOG("HIST", "Finalized orphan: %s (%u snapshots)", orphanPath.c_str(), snapshotCount);
        dataLogger.logGenericEvent("history_finalize", {{"path", orphanPath, FIELD_STRING},
                                                        {"snapshots", String(snapshotCount), FIELD_INT}});

        // Only one at a time: the others are compressed after the next restarts
        if (!compressing)
            startCompression(orphanPath);
    }

    setShared(activeFilePath, "");
    activeFile = File();
}

void CleaningHistory::sampleBattery() {
    if (recharging || millis() - batterySampleAt < HISTORY_BATTERY_SAMPLE_MS)
        return;
    batterySampleAt = millis();

    neato.getCharger([this](bool ok, const ChargerData& charger) {
        // Ignore readings taken while charging on the dock: FuelPercent can be 0
        // there even though the battery still holds a charge.
        if (ok && charger.fuelPercent > 0 && !charger.chargingActive && !recharging)
            batteryLastValid = charger.fuelPercent;
    });
}

void CleaningHistory::collectSnapshot() {
    fetchPending = true;

    neato.getState([this](bool stateOk, const RobotState& state) {
        if (stateOk) {
            prevUiState = state.uiState;

            bool isDocking = isDockingState(state.uiState);
            bool isCleaning = isCleaningState(state.uiState);
            bool isSuspended = isSuspendedState(state.uiState);
            bool isChargingMidClean = state.robotState.indexOf("Charging_Cleaning") >= 0;

            // Mid-clean recharge: robot returns to base to charge before resuming.
            // The UI state can be DOCKING (on the way back) or CLEANINGSUSPENDED
            // (already on the dock and charging). Both combined with the
            // Charging_Cleaning robot state indicate a recharge-and-resume cycle.
            if ((isDocking || isSuspended) && isChargingMidClean) {
                if (!recharging) {
                    recharging = true;
                    rechargeCount++;
                    LOG("HIST", "Recharge #%d detected — pausing collection", rechargeCount);
                    dataLogger.logGenericEvent("history_recharge_start", {{"count", String(rechargeCount), FIELD_INT}});

                    if (hasPrevPose) {
                        writeLine(fieldsToJson({{"type", "recharge", FIELD_STRING},
                                                {"x", String(prevX, 3), FIELD_FLOAT},
                                                {"y", String(prevY, 3), FIELD_FLOAT}}));
                    }
                }
                fetchPending = false;
                return;
            }

            if (recharging && isCleaning) {
                recharging = false;
                batteryLastValid = -1; // Resumed cleaning makes the pre-recharge level stale
                batterySampleAt = 0;
                LOG("HIST", "Recharge done — resuming collection");
                dataLogger.logGenericEvent("history_recharge_end", {});
            }

            if (!isCleaning && !isDocking && !isSuspended) {
                fetchPending = false;
                stopCollection();
                return;
            }

            // Paused — keep session open but skip snapshot collection
            if (isPausedState(state.uiState)) {
                fetchPending = false;
                return;
            }
        }

        neato.getErr([this](bool errOk, const ErrorData& err) {
            if (errOk) {
                if (err.hasError && !prevHadError) {
                    errorsDuringClean++;
                }
                prevHadError = err.hasError;
            }

            if (recharging) {
                fetchPending = false;
                return;
            }

            neato.getRobotPos(true, [this](bool posOk, const RobotPosData& pos) {
                fetchPending = false;
                if (!posOk)
                    return;

                float x, y, theta, time;
                if (!parsePose(pos.raw, x, y, theta, time)) {
                    LOG("HIST", "Failed to parse pose");
                    return;
                }

                // Brush speed rides along with the pose.
                //
                // A snapshot says where the robot was, never whether it was
                // actually cleaning there. It moves with the brush stopped
                // more often than it looks: picked up, recovering from an
                // error, repositioning. Measured on this robot, the brush
                // turns at ~1400 rpm while following a boundary and sits at
                // exactly 0 in ST_F5_PickedUp and ST_F6_CleaningErrRecovery,
                // both of which occur mid-session. Without this the replay
                // paints those stretches as cleaned floor.
                //
                // The raw rpm is recorded rather than a cleaned/not flag, so
                // the threshold can be revisited without reflashing, and so
                // states nobody has observed yet still come out right.
                neato.getMotors([this, x, y, theta, time](bool motorsOk, const MotorData& motors) {
                    writeSnapshot(x, y, theta, time, motorsOk ? motors.brushRPM : -1);
                });
            });
        });
    });
}

void CleaningHistory::updateAccumulators(float x, float y, float theta) {
    if (!hasPrevPose) {
        originX = x;
        originY = y;
        prevX = x;
        prevY = y;
        prevTheta = theta;
        hasPrevPose = true;
    } else {
        float dx = x - prevX;
        float dy = y - prevY;
        totalDistance += sqrtf(dx * dx + dy * dy);

        float dTheta = theta - prevTheta;
        if (dTheta > 180.0f)
            dTheta -= 360.0f;
        if (dTheta < -180.0f)
            dTheta += 360.0f;
        totalRotation += fabsf(dTheta);

        prevX = x;
        prevY = y;
        prevTheta = theta;
    }

    float dox = x - originX;
    float doy = y - originY;
    float distFromOrigin = sqrtf(dox * dox + doy * doy);
    if (distFromOrigin > maxDistFromOrigin) {
        maxDistFromOrigin = distFromOrigin;
    }

    int ix = static_cast<int>(floorf(x / HISTORY_AREA_CELL_M));
    int iy = static_cast<int>(floorf(y / HISTORY_AREA_CELL_M));
    uint32_t cellKey = (static_cast<uint32_t>(ix & 0xFFFF) << 16) | static_cast<uint32_t>(iy & 0xFFFF);
    visitedCells.insert(cellKey);
}

void CleaningHistory::writeSnapshot(float x, float y, float theta, float time, int brushRPM) {
    // The position is cached for about as long as the recording interval, so every third one
    // arrives twice. "ts" is the robot's uptime: the same value is the same position.
    if (time == lastSnapshotTs)
        return;
    lastSnapshotTs = time;

    // Localization resets to origin right before session ends — drop if the
    // robot was far from origin (genuine return-to-base passes through gradually)
    if (hasPrevPose && fabsf(x) < 0.001f && fabsf(y) < 0.001f && fabsf(theta) < 0.1f) {
        float prevDist = sqrtf(prevX * prevX + prevY * prevY);
        if (prevDist > 1.0f) {
            return;
        }
    }

    // `b` is omitted when the motor read failed, so a consumer can tell "brush
    // stopped" from "brush unknown" and keep old sessions readable.
    String line = "{\"x\":" + String(x, 3) + ",\"y\":" + String(y, 3) + ",\"t\":" + String(theta, 1) +
                  ",\"ts\":" + String(time, 1);
    if (brushRPM >= 0)
        line += ",\"b\":" + String(brushRPM);
    // WiFi link quality at this pose. 0 means the bridge was not connected -
    // keep it, because dead zones are exactly what the signal layer is for.
    const int rssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
    line += ",\"r\":" + String(rssi) + "}";

    updateAccumulators(x, y, theta);
    if (!storageFull)
        bufferLine(line);
    snapshotCount++;

    if (snapshotCount % 10 == 0) {
        LOG("HIST", "Snapshot #%u (%.1fm traveled, pose: %.2f,%.2f,%.0f)", snapshotCount, totalDistance, x, y, theta);
    }
}

// -- Storage enforcement (mirrors DataLogger::enforceLimits) -----------------

// Counts the session files and finds the oldest one except inUse. Returns false if there is none.
static bool scanSessions(const String& inUse, int& fileCount, size_t& histDirBytes, String& oldest) {
    fileCount = 0;
    histDirBytes = 0;
    oldest = "";
    File root = SPIFFS.open(HISTORY_DIR);
    if (!root || !root.isDirectory())
        return false;

    File entry = root.openNextFile();
    while (entry) {
        String path = String(entry.path());
        histDirBytes += entry.size();
        if (path.endsWith(".jsonl") || path.endsWith(".jsonl.hs")) {
            fileCount++;
            if (path != inUse && (oldest.isEmpty() || sessionNumber(path) < sessionNumber(oldest)))
                oldest = path;
        }
        entry = root.openNextFile();
    }
    return !oldest.isEmpty();
}

void CleaningHistory::enforceLimits() {
    int fileCount = 0;
    size_t histDirBytes = 0;
    String oldest;
    if (!scanSessions("", fileCount, histDirBytes, oldest))
        return;

    // History budget: total filesystem cap minus non-history data, floored at minimum reserve
    size_t total = SPIFFS.totalBytes();
    size_t globalCap = (total * HISTORY_MAX_FS_PERCENT) / 100;
    size_t nonHistBytes = SPIFFS.usedBytes() > histDirBytes ? SPIFFS.usedBytes() - histDirBytes : 0;
    size_t available = globalCap > nonHistBytes ? globalCap - nonHistBytes : 0;
    size_t minReserved = (total * HISTORY_MIN_FS_PERCENT) / 100;
    size_t histBudget = available > minReserved ? available : minReserved;

    // The last one stays whatever its size: a long run that could not be compressed is over budget
    if (fileCount > 1 && (histDirBytes > histBudget || fileCount > HISTORY_MAX_FILES)) {
        LOG("HIST", "Limit: deleting %s (files=%d, histBytes=%u/%u)", oldest.c_str(), fileCount, histDirBytes,
            histBudget);
        SPIFFS.remove(oldest);
        forgetMeta(oldest.substring(oldest.lastIndexOf('/') + 1));
    }
}

void CleaningHistory::makeRoom() {
    size_t total = SPIFFS.totalBytes();
    size_t used = SPIFFS.usedBytes();
    size_t freeBytes = total > used ? total - used : 0;
    // Recordings compress to about a third of their size
    if (freeBytes >= activeFileBytes * 3 / 8 + HISTORY_SPARE_BYTES) {
        storageFull = false;
        return;
    }

    int fileCount = 0;
    size_t histDirBytes = 0;
    String oldest;
    if (scanSessions(activeFilePath, fileCount, histDirBytes, oldest)) {
        LOG("HIST", "Making room for the running session: deleting %s", oldest.c_str());
        SPIFFS.remove(oldest);
        forgetMeta(oldest.substring(oldest.lastIndexOf('/') + 1));
    } else if (!storageFull) {
        // Nothing left to delete: the map ends here, but the session can still be finished
        storageFull = true;
        LOG("HIST", "Storage full, no further positions recorded");
        dataLogger.logGenericEvent("history_full", {{"bytes", String(activeFileBytes.load()), FIELD_INT}});
    }
}

// -- File management (for API) -----------------------------------------------

void CleaningHistory::readFirstLastLines(const String& path, bool compressed, String& firstLine, String& lastLine) {
    firstLine = "";
    lastLine = "";

    if (compressed) {
        // Stream-decompress keeping only the first and last lines in memory
        // to avoid buffering the entire file (large sessions can exceed 100KB
        // decompressed which exhausts ESP32-C3 heap).
        File f = SPIFFS.open(path, FILE_READ);
        if (!f)
            return;
        CompressedLogReader reader(std::move(f));
        uint8_t buf[256];
        size_t n;
        bool firstDone = false;
        // Current incomplete line being assembled from chunks
        String current;
        while ((n = reader.read(buf, sizeof(buf))) > 0) {
            for (size_t i = 0; i < n; i++) {
                char c = static_cast<char>(buf[i]);
                if (c == '\n') {
                    current.trim();
                    if (current.length() > 0) {
                        if (!firstDone) {
                            firstLine = current;
                            firstDone = true;
                        }
                        // Always overwrite lastLine with the most recent non-empty line
                        lastLine = current;
                    }
                    current = "";
                } else {
                    current += c;
                }
            }
        }
        // Handle final chunk without trailing newline
        current.trim();
        if (current.length() > 0) {
            if (!firstDone) {
                firstLine = current;
            }
            lastLine = current;
        }
    } else {
        // Plain .jsonl — read first line directly, seek backward for last line
        File f = SPIFFS.open(path, FILE_READ);
        if (!f)
            return;
        // Read first line
        firstLine = f.readStringUntil('\n');
        firstLine.trim();
        // Seek backward from end to find last line
        size_t fileSize = f.size();
        if (fileSize < 2) {
            f.close();
            return;
        }
        int pos = static_cast<int>(fileSize) - 2; // Skip trailing newline
        while (pos >= 0) {
            f.seek(pos);
            char c = static_cast<char>(f.read());
            if (c == '\n') {
                break;
            }
            pos--;
        }
        // pos is at the newline before last line, or -1 if only one line
        if (pos < 0) {
            f.close();
            return; // Only one line
        }
        f.seek(pos + 1);
        lastLine = f.readStringUntil('\n');
        lastLine.trim();
        f.close();
    }
}

std::vector<HistorySessionInfo> CleaningHistory::listSessions() {
    return listFiles(HISTORY_DIR, true);
}

std::vector<HistorySessionInfo> CleaningHistory::listSavedMaps() {
    return listFiles(MAPS_DIR, false);
}

bool CleaningHistory::validMapFilename(const String& filename) {
    return (filename.endsWith(".jsonl") || filename.endsWith(".jsonl.hs")) && filename.indexOf('/') < 0 &&
           filename.indexOf("..") < 0 && filename.length() <= 64;
}

// <digits>.jsonl, the name a recording gets. It ends up in JSON and in paths as it is.
bool CleaningHistory::validSessionName(const String& filename) {
    int digits = filename.length() - 6; // ".jsonl"
    if (!filename.endsWith(".jsonl") || digits < 1 || digits > 10)
        return false;
    for (int i = 0; i < digits; i++) {
        if (!isdigit(filename[i]))
            return false;
    }
    return true;
}

std::vector<HistorySessionInfo> CleaningHistory::listFiles(const String& dir, bool includeActive) {
    std::vector<HistorySessionInfo> result;
    const LiveFiles live = liveFiles();

    File root = SPIFFS.open(dir);
    if (!root || !root.isDirectory())
        return result;

    File entry = root.openNextFile();
    while (entry) {
        String fullPath = String(entry.path());
        String name = fullPath;
        int lastSlash = name.lastIndexOf('/');
        if (lastSlash >= 0)
            name = name.substring(lastSlash + 1);

        if (name.endsWith(".jsonl") || name.endsWith(".jsonl.hs")) {
            // During compression both raw .jsonl and partial .jsonl.hs exist —
            // skip both until compression finishes and the raw source is deleted
            if (fullPath == live.compressSrc || fullPath == live.compressDst) {
                entry = root.openNextFile();
                continue;
            }

            // Skip the actively collecting file during disk enumeration.
            // We will manually append it at the end to avoid thread-safety /
            // concurrent modification issues with filesystem iterators.
            if (includeActive && fullPath == live.active) {
                entry = root.openNextFile();
                continue;
            }

            HistorySessionInfo info;
            info.name = name;
            info.size = entry.size();
            info.compressed = name.endsWith(".hs");

            // Use cached metadata if available (avoids decompressing .hs files)
            bool isCached = false;
            {
                std::lock_guard<std::mutex> lock(sharedMutex);
                auto cached = metaCache.find(name);
                if (cached != metaCache.end()) {
                    isCached = true;
                    info.session = cached->second.session;
                    info.summary = cached->second.summary;
                }
            }
            if (!isCached) {
                String firstLine, lastLine;
                readFirstLastLines(fullPath, info.compressed, firstLine, lastLine);
                if (isValidMetaLine(firstLine, "\"type\":\"session\"")) {
                    info.session = firstLine;
                }
                if (isValidMetaLine(lastLine, "\"type\":\"summary\"")) {
                    info.summary = lastLine;
                }
                // Cache for subsequent requests. Member-wise and by copy: see the
                // note in finishCompression(). `info.summary` is left unset
                // whenever the last line is not a valid summary -- precisely what
                // an interrupted session leaves behind, and this bridge has been
                // interrupting them -- and move-assigning that over a cached
                // entry reads address zero.
                std::lock_guard<std::mutex> lock(sharedMutex);
                CachedMeta& metaEntry = metaCache[name];
                metaEntry.session = info.session;
                metaEntry.summary = info.summary;
            }

            result.push_back(info);
        }
        entry = root.openNextFile();
    }

    // Always append the active session from memory to ensure exactly one entry
    if (includeActive && !live.active.isEmpty()) {
        String name = live.active;
        int lastSlash = name.lastIndexOf('/');
        if (lastSlash >= 0)
            name = name.substring(lastSlash + 1);

        HistorySessionInfo info;
        info.name = name;
        info.size = activeFileBytes;
        info.compressed = false;
        info.recording = true;

        String sessionJson = "{\"type\":\"session\",\"mode\":\"" + live.mode + "\"";
        if (sessionStartTime > 0)
            sessionJson += ",\"time\":" + String(static_cast<long>(sessionStartTime));
        if (batteryStart >= 0)
            sessionJson += ",\"battery\":" + String(batteryStart);
        sessionJson += "}";
        info.session = sessionJson;
        // No summary for active session

        result.push_back(info);
    }

    return result;
}

std::shared_ptr<LogReader> CleaningHistory::readSession(const String& filename) {
    return readFile(HISTORY_DIR, filename);
}

std::shared_ptr<LogReader> CleaningHistory::readSavedMap(const String& filename) {
    return readFile(MAPS_DIR, filename);
}

std::shared_ptr<LogReader> CleaningHistory::readFile(const String& dir, const String& filename) {
    if (!validMapFilename(filename))
        return nullptr;

    String path = dir + "/" + filename;

    // Refuse to serve files involved in compression (partial .hs is corrupt)
    const LiveFiles live = liveFiles();
    if (path == live.compressSrc || path == live.compressDst)
        return nullptr;

    if (!SPIFFS.exists(path))
        return nullptr;

    File f = SPIFFS.open(path, FILE_READ);
    if (!f)
        return nullptr;

    if (filename.endsWith(".hs")) {
        return std::make_shared<CompressedLogReader>(std::move(f));
    }

    if (path == live.active) {
        String tail;
        std::lock_guard<std::mutex> lock(sharedMutex);
        size_t total = 0;
        for (const auto& line: writeBuffer) {
            total += line.length() + 1;
        }
        tail.reserve(total);
        for (const auto& line: writeBuffer) {
            tail += line;
            tail += '\n';
        }
        return std::make_shared<BufferedLogReader>(std::move(f), tail);
    }

    return std::make_shared<PlainLogReader>(std::move(f));
}

bool CleaningHistory::deleteSession(const String& filename) {
    return deleteFile(HISTORY_DIR, filename);
}

bool CleaningHistory::deleteSavedMap(const String& filename) {
    return deleteFile(MAPS_DIR, filename);
}

bool CleaningHistory::deleteFile(const String& dir, const String& filename) {
    if (!validMapFilename(filename))
        return false;

    String path = dir + "/" + filename;
    const LiveFiles live = liveFiles();
    if (path == live.active || path == live.compressSrc || path == live.compressDst || !SPIFFS.exists(path))
        return false;
    forgetMeta(filename);
    return SPIFFS.remove(path);
}

bool CleaningHistory::saveMapFromSession(const String& filename) {
    if (!validMapFilename(filename))
        return false;

    String srcPath = String(HISTORY_DIR) + "/" + filename;
    String dstPath = String(MAPS_DIR) + "/" + filename;

    const LiveFiles live = liveFiles();
    if (srcPath == live.compressSrc || srcPath == live.compressDst)
        return false;
    if (!SPIFFS.exists(srcPath) || SPIFFS.exists(dstPath))
        return false;

    File src = SPIFFS.open(srcPath, FILE_READ);
    if (!src)
        return false;

    File dst = SPIFFS.open(dstPath, FILE_WRITE);
    if (!dst) {
        src.close();
        return false;
    }

    uint8_t buf[512];
    bool ok = true;
    while (src.available()) {
        size_t n = src.read(buf, sizeof(buf));
        if (n == 0)
            break;
        if (dst.write(buf, n) != n) {
            ok = false;
            break;
        }
    }
    src.close();
    dst.close();

    if (!ok) {
        SPIFFS.remove(dstPath);
        return false;
    }

    dataLogger.logGenericEvent("map_save", {{"path", dstPath, FIELD_STRING}});
    return true;
}

void CleaningHistory::deleteAllSessions() {
    File root = SPIFFS.open(HISTORY_DIR);
    if (!root || !root.isDirectory())
        return;

    std::vector<String> paths;
    File entry = root.openNextFile();
    const LiveFiles live = liveFiles();
    while (entry) {
        String path = String(entry.path());
        if (path != live.active && path != live.compressSrc && path != live.compressDst)
            paths.push_back(path);
        entry = root.openNextFile();
    }

    for (const auto& p: paths) {
        SPIFFS.remove(p);
    }
    std::lock_guard<std::mutex> lock(sharedMutex);
    metaCache.clear();
    LOG("HIST", "Deleted %u session files", paths.size());
}

// -- Session import (compress-on-write from browser upload) -------------------

bool CleaningHistory::beginImport(const String& filename) {
    importError = "";

    if (importing) {
        importError = "Import already in progress";
        return false;
    }
    if (collecting) {
        importError = "Cannot import while recording";
        return false;
    }
    if (compressing) {
        importError = "Cannot import while compressing";
        return false;
    }

    if (!validSessionName(filename)) {
        importError = "Invalid filename";
        return false;
    }

    // Check for duplicate (both raw and compressed)
    String rawPath = String(HISTORY_DIR) + "/" + filename;
    String hsPath = rawPath + ".hs";
    if (SPIFFS.exists(rawPath) || SPIFFS.exists(hsPath)) {
        importError = "Session already exists";
        return false;
    }

    // Open destination file for compressed output
    importFilePath = hsPath;
    importFile = SPIFFS.open(importFilePath, FILE_WRITE);
    if (!importFile) {
        importError = "Failed to create file";
        importFilePath = "";
        return false;
    }

    heatshrink_encoder_reset(&importEncoder);
    importBytesReceived = 0;
    importing = true;
    LOG("HIST", "Import started: %s", importFilePath.c_str());
    return true;
}

bool CleaningHistory::failImport(const char *reason) {
    importError = reason;
    importFile.close();
    SPIFFS.remove(importFilePath);
    importing = false;
    LOG("HIST", "Import failed: %s", reason);
    return false;
}

void CleaningHistory::abortImport() {
    if (importing)
        failImport("Upload interrupted");
}

bool CleaningHistory::writeImportChunk(const uint8_t *data, size_t len) {
    if (!importing || !importFile) {
        importError = "No import in progress";
        return false;
    }

    importBytesReceived += len;
    if (importBytesReceived > HISTORY_IMPORT_MAX_BYTES) {
        return failImport("File too large");
    }

    static const size_t OUT_BUF_SIZE = 512;
    uint8_t outBuf[OUT_BUF_SIZE];
    size_t offset = 0;

    while (offset < len) {
        size_t sunk = 0;
        HSE_sink_res sres = heatshrink_encoder_sink(&importEncoder, data + offset, len - offset, &sunk);
        if (sres < 0) {
            return failImport("Compression error");
        }
        offset += sunk;

        // Drain compressed output
        size_t outSz = 0;
        HSE_poll_res pres;
        do {
            pres = heatshrink_encoder_poll(&importEncoder, outBuf, OUT_BUF_SIZE, &outSz);
            if (pres < 0) {
                return failImport("Compression error");
            }
            if (outSz > 0 && importFile.write(outBuf, outSz) != outSz)
                return failImport("Storage full");
        } while (pres == HSER_POLL_MORE);
    }
    return true;
}

bool CleaningHistory::endImport() {
    if (!importing || !importFile) {
        importError = "No import in progress";
        return false;
    }

    static const size_t OUT_BUF_SIZE = 512;
    uint8_t outBuf[OUT_BUF_SIZE];

    // Finish the encoder — may require multiple poll rounds
    bool done = false;
    while (!done) {
        HSE_finish_res fres = heatshrink_encoder_finish(&importEncoder);
        if (fres < 0) {
            return failImport("Compression finish error");
        }
        done = (fres == HSER_FINISH_DONE);

        size_t outSz = 0;
        HSE_poll_res pres;
        do {
            pres = heatshrink_encoder_poll(&importEncoder, outBuf, OUT_BUF_SIZE, &outSz);
            if (pres < 0) {
                return failImport("Compression finish error");
            }
            if (outSz > 0 && importFile.write(outBuf, outSz) != outSz)
                return failImport("Storage full");
        } while (pres == HSER_POLL_MORE);
    }

    importFile.close();
    importing = false;
    LOG("HIST", "Import complete: %s", importFilePath.c_str());
    dataLogger.logGenericEvent("history_import", {{"path", importFilePath, FIELD_STRING}});

    // Delete oldest sessions if storage budget exceeded
    enforceLimits();

    return true;
}
