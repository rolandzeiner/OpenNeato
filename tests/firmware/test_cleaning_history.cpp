// What a recorded run has to survive: power cuts, restarts, a clock that is not set, full storage.
#define private public
#include "cleaning_history.h"
#undef private
#include <cstdarg>
#include "WiFi.h"
#include "neato_serial.h"
#include "system_manager.h"

static const time_t START = 1798800000;

unsigned long g_ms;
time_t g_now;
Flash g_flash;
SpiffsStub SPIFFS;
WiFiStub WiFi;

static int failures = 0;

static void check(bool ok, const char *what, ...) {
    va_list args;
    va_start(args, what);
    printf(ok ? "  ok    " : "  FAIL  ");
    vprintf(what, args);
    printf("\n");
    va_end(args);
    failures += !ok;
}

// A bridge with its robot. Creating one is a first start on empty storage, boot() a restart.
struct Bridge {
    NeatoSerial robot;
    DataLogger log;
    SystemManager clock;
    std::unique_ptr<CleaningHistory> history;
    double y = 0;
    double uptime = 5000;
    bool sameTimestamps = false;

    Bridge() {
        g_flash = Flash();
        g_ms = 1000;
        g_now = START;
        idle();
        boot();
        seconds(12);
    }
    void boot() { history.reset(new CleaningHistory(robot, log, clock)); }
    void idle() { robot.state = {"UIMGR_STATE_STANDBY", "ST_C_Standby"}; }
    void clean() { robot.state = {"UIMGR_STATE_HOUSECLEANINGRUNNING", "ST_M1"}; }
    void seconds(int n) {
        for (int i = 0; i < n; i++) {
            g_ms += 1000;
            g_now++;
            if (!sameTimestamps || i % 2 == 0)
                uptime += 1;
            y = fmod(uptime * 0.25, 4) + 0.5;
            char raw[120];
            snprintf(raw, sizeof raw, "X=%.3f Y=%.3f Theta=%.3f Time=%.3f", fmod(uptime / 60, 6), y, 90.0, uptime);
            robot.pos.raw = raw;
            history->loop();
        }
        compress();
    }
    void compress() {
        for (int i = 0; history->compressing && i < 100000; i++) {
            g_ms += 50;
            history->loop();
        }
    }
    // Restarts with the robot idle: the first finalizes, each one compresses a session
    void restarts(int n) {
        idle();
        for (int i = 0; i < n; i++) {
            boot();
            seconds(6);
        }
    }
};

static long number(const String& json, const char *key) {
    int at = json.indexOf(String("\"") + key + "\":");
    return at < 0 ? -1 : json.substring(at + strlen(key) + 3).toInt();
}

static bool complete(const HistorySessionInfo& s) {
    return s.session.length() > 0 && s.summary.length() > 0;
}

static void powerCutAtAnyWrite() {
    printf("power cut at any write of a run\n");
    long writes;
    {
        Bridge b;
        g_flash.writesLeft = 1000000;
        b.clean();
        b.seconds(95);
        b.idle();
        b.seconds(3);
        writes = 1000000 - g_flash.writesLeft;
    }
    int cuts = 0, bad = 0;
    const long header = 70; // Nothing worth keeping before the first line is complete
    for (long cut = header; cut < writes; cut += 7) {
        Bridge b;
        g_flash.writesLeft = cut;
        b.clean();
        try {
            b.seconds(95);
            b.idle();
            b.seconds(3);
        } catch (const PowerCut&) {
        }
        g_flash.writesLeft = -1;
        g_now += 600;
        b.restarts(3);
        auto list = b.history->listSessions();
        cuts++;
        if (list.size() != 1 || !complete(list[0]))
            bad++;
    }
    check(bad == 0, "%d of %d cuts end in one complete session", cuts - bad, cuts);
}

static void recoveredRunKeepsItsHeader() {
    printf("restart during a run\n");
    Bridge b;
    b.clean();
    b.seconds(300);
    b.boot();
    b.seconds(200);
    b.idle();
    b.seconds(3);
    auto list = b.history->listSessions();
    check(list.size() == 1 && complete(list[0]), "listed once, with mode and summary");
    check(b.history->getLastCleanStats().durationSec >= 495, "duration covers both parts");
}

static void twoInterruptedRuns() {
    printf("two interrupted runs\n");
    Bridge b;
    b.clean();
    b.seconds(1200);
    auto first = *g_flash.files.begin();
    g_flash.files.clear();
    b.idle();
    g_now += 3600;
    b.boot();
    b.seconds(6);
    b.clean();
    b.seconds(300);
    g_flash.files.insert(first);
    g_now += 3600;
    b.restarts(1);
    for (const auto& s: b.history->listSessions()) {
        bool isFirst = (String(HISTORY_DIR "/") + s.name).startsWith(first.first.substr(0, 19).c_str());
        long duration = number(s.summary, "duration");
        check(complete(s) && (isFirst ? duration > 1100 : duration < 310), "%s has its own summary (%ld s)",
              s.name.c_str(), duration);
    }
    b.restarts(1);
    int raw = 0;
    for (const auto& f: g_flash.files)
        raw += f.first.find(".hs") == std::string::npos;
    check(raw == 0, "both are compressed after another restart");
}

static void oldRunIsNotContinued() {
    printf("bridge starts during a run, an interrupted one is three days old\n");
    Bridge b;
    b.clean();
    b.seconds(600);
    g_now += 3 * 86400;
    b.boot();
    b.seconds(300);
    b.idle();
    b.seconds(3);
    check(b.history->getLastCleanStats().durationSec < 310, "the new run is %ld s long",
          b.history->getLastCleanStats().durationSec);
    b.restarts(2);
    auto list = b.history->listSessions();
    check(list.size() == 2 && complete(list[0]) && complete(list[1]), "both are listed");
}

static void clockSetDuringRun() {
    printf("clock set during a run\n");
    Bridge b;
    g_now = 20;
    b.clean();
    b.seconds(300);
    g_now = START;
    b.seconds(300);
    b.idle();
    b.seconds(3);
    long duration = b.history->getLastCleanStats().durationSec;
    check(duration > 590 && duration < 610, "duration is %ld s", duration);
    b.clean();
    b.seconds(300);
    b.restarts(2);
    for (const auto& s: b.history->listSessions())
        check(complete(s), "%s is complete", s.name.c_str());
}

static void storageRunsFull() {
    printf("four hours with old sessions on the storage\n");
    Bridge b;
    for (int i = 0; i < 5; i++)
        g_flash.files["/history/170000000" + std::to_string(i) + ".jsonl.hs"] = std::make_shared<Bytes>(60000);
    b.clean();
    b.seconds(4 * 3600);
    b.idle();
    b.seconds(60);
    auto list = b.history->listSessions();
    bool found = false;
    for (const auto& s: list)
        found |= s.name.startsWith("1798") && s.compressed && complete(s);
    check(found, "the run is stored with its summary");
}

static void robotSilentAfterPowerCut() {
    printf("power cut in a two-hour run, the robot answers later than the bridge\n");
    Bridge b;
    for (int i = 0; i < 5; i++)
        g_flash.files["/history/170000000" + std::to_string(i) + ".jsonl.hs"] = std::make_shared<Bytes>(10000);
    b.clean();
    b.seconds(2 * 3600);
    b.idle();
    b.robot.answers = false;
    b.boot();
    b.seconds(60);
    b.robot.answers = true;
    b.seconds(60);
    auto list = b.history->listSessions();
    bool found = false;
    for (const auto& s: list)
        found |= s.name.startsWith("1798") && complete(s);
    check(list.size() == 6 && found, "the run and the five before it are kept (%zu)", list.size());
}

static void repeatedPositions() {
    printf("positions that arrive twice\n");
    Bridge b;
    b.sameTimestamps = true;
    b.clean();
    b.seconds(200);
    check(b.history->snapshotCount > 90 && b.history->snapshotCount < 110, "stored once (%zu of 200)",
          b.history->snapshotCount);
}

static void importNames() {
    printf("import\n");
    Bridge b;
    for (const char *name: {"abc.jsonl", "17\"8.jsonl", ".jsonl", "1700000000.jsonl.hs", "../1.jsonl", "12345678901.jsonl"})
        check(!b.history->beginImport(name), "refuses %s", name);
    check(b.history->beginImport("1700000000.jsonl"), "accepts 1700000000.jsonl");
    b.history->abortImport();
    check(!SPIFFS.exists("/history/1700000000.jsonl.hs"), "an aborted import leaves nothing behind");
    check(b.history->beginImport("1700000000.jsonl"), "and can be repeated");
}

int main() {
    powerCutAtAnyWrite();
    recoveredRunKeepsItsHeader();
    twoInterruptedRuns();
    oldRunIsNotContinued();
    clockSetDuringRun();
    storageRunsFull();
    robotSilentAfterPowerCut();
    repeatedPositions();
    importNames();
    printf(failures ? "\n%d failed\n" : "\nall passed\n", failures);
    return failures != 0;
}
