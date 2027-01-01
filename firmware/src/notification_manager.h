#ifndef NOTIFICATION_MANAGER_H
#define NOTIFICATION_MANAGER_H

#include <Arduino.h>
#include <list>
#include <mutex>
#include "config.h"
#include "loop_task.h"

class NeatoSerial;
class SettingsManager;
class DataLogger;
class CleaningHistory;

class NotificationManager : public LoopTask {
public:
    NotificationManager(NeatoSerial& neato, SettingsManager& settings, DataLogger& logger, CleaningHistory& history);

    void begin();

    // Queue a test notification to the given topic (called from the web server task)
    void sendTestNotification(const String& topic);

private:
    void tick() override; // Called by LoopTask; skipped while fetchPending

    NeatoSerial& neato;
    SettingsManager& settings;
    DataLogger& dataLogger;
    CleaningHistory& history;

    // Previous state for transition detection
    String prevUiState;
    String prevRobotState;
    bool prevHasError = false;
    int prevErrorCode = 200; // UI_ALERT_INVALID = no error

    // Track whether the robot was cleaning before entering docking state
    bool wasCleaningBeforeDock = false;

    // Pending state fetch tracking
    bool fetchPending = false;

    // Deferred "cleaning done" notification — captured at the cleaning->idle
    // transition and held until CleaningHistory::stopCollection finalizes the
    // session stats (sessionId increments) or a wall-clock timeout elapses.
    bool donePending = false;
    uint32_t doneTriggerSessionId = 0; // sessionId observed at trigger time
    unsigned long donePendingSinceMs = 0;
    String doneHostname; // captured hostname at trigger time
    String doneTopic; // captured topic at trigger time

    void checkTransitions();
    void flushPendingDone();
    void sendDoneNotification(const String& topic, const String& hostname, bool withStats);
    void queueNotification(const String& topic, const String& tags, const String& title, const String& message);
    void sendNext();

    // Sending blocks loop() for seconds when the server is slow, so messages wait here and
    // leave one per tick, and none while somebody drives the robot by hand.
    struct Message {
        String topic;
        String tags;
        String title;
        String text;
    };
    std::list<Message> outbox; // A list never move-assigns its Strings, see CleaningHistory::tick()
    std::mutex outboxMutex; // The web server task adds test messages
    Ticker stateTicker;
    unsigned long stateIntervalMs = NOTIF_INTERVAL_IDLE_MS;
    void sendNotification(const Message& msg);
    static bool isActiveState(const String& uiState);
};

#endif // NOTIFICATION_MANAGER_H
