#include "notification_manager.h"
#include "cleaning_history.h"
#include "neato_serial.h"
#include "settings_manager.h"
#include "data_logger.h"
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <esp_task_wdt.h>

#define NTFY_DEFAULT_HOST "ntfy.sh"
#define NTFY_CONNECT_TIMEOUT_MS 3000
// The TLS handshake has its own limit, 120 s by default. Sending blocks loop(): connect and
// handshake together, and then request and reply, have to stay below TASK_WDT_TIMEOUT_S.
#define NTFY_HANDSHAKE_TIMEOUT_S 5
#define NTFY_REPLY_TIMEOUT_MS 5000
#define NTFY_STATUS_LINE_MAX 64
#define NTFY_OUTBOX_MAX 4

// Max wall-clock to wait for CleaningHistory::stopCollection's async charger
// fetch to finalize stats before sending the "done" notification anyway.
#define NTFY_DONE_PENDING_TIMEOUT_MS 5000

// Arduino core 2.x: WiFiClientSecure::stop() zeroes its whole context, which leaves
// socket at 0 instead of -1. The next stop(), and the destructor always runs one, then
// calls close(0). Descriptor 0 is the first one a file gets, so a notification sent
// during a clean closed the open history file and the rest of the run was lost.
class NtfyTlsClient : public WiFiClientSecure {
public:
    void stop() override {
        WiFiClientSecure::stop();
        sslclient->socket = -1;
    }
};

// Arduino core 2.x takes seconds here and covers connecting as well. Since 3.0 it is
// milliseconds, and connecting has a limit of its own.
template<typename ClientT>
static void limitWaiting(ClientT& client) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    client.setConnectionTimeout(NTFY_CONNECT_TIMEOUT_MS);
    client.setTimeout(NTFY_CONNECT_TIMEOUT_MS);
#else
    client.setTimeout(NTFY_CONNECT_TIMEOUT_MS / 1000);
#endif
}

// The core waits up to 15 s for a name server that does not answer, as long as the watchdog
// does. The wait ends by itself, so it is taken off the watchdog.
static bool resolveHost(const String& host) {
    IPAddress ip;
    esp_task_wdt_delete(nullptr);
    bool ok = WiFi.hostByName(host.c_str(), ip) == 1;
    esp_task_wdt_add(nullptr);
    esp_task_wdt_reset();
    return ok;
}

// First line of the reply, with a limit on its length and on the whole wait:
// readStringUntil() only limits the wait for each single character.
static String readStatusLine(Client& client) {
    String line;
    unsigned long start = millis();
    while (millis() - start < NTFY_REPLY_TIMEOUT_MS && line.length() < NTFY_STATUS_LINE_MAX) {
        int c = client.read();
        if (c == '\n')
            break;
        if (c >= 0) {
            line += static_cast<char>(c);
        } else {
            if (!client.connected())
                break;
            delay(10);
        }
    }
    return line;
}

NotificationManager::NotificationManager(NeatoSerial& neato, SettingsManager& settings, DataLogger& logger,
                                         CleaningHistory& history) :
    LoopTask(NOTIF_SEND_INTERVAL_MS), neato(neato), settings(settings), dataLogger(logger), history(history) {
    TaskRegistry::add(this);
}

void NotificationManager::begin() {
    LOG("NOTIF", "Notification manager initialized");
}

void NotificationManager::tick() {
    // Drain a pending "done" notification independently of the fetch path —
    // it's waiting on CleaningHistory's async stop, not our own state fetch.
    if (donePending)
        flushPendingDone();

    sendNext();

    if (fetchPending || !stateTicker.elapsed(stateIntervalMs))
        return;

    // Skip if notifications disabled, no topic configured, or WiFi not connected
    const Settings& s = settings.get();
    if (!s.ntfyEnabled || s.ntfyTopic.isEmpty() || WiFi.status() != WL_CONNECTED)
        return;

    checkTransitions();
}

void NotificationManager::checkTransitions() {
    fetchPending = true;

    // Fetch state first, then error — both return from cache (zero serial cost within TTL)
    neato.getState([this](bool stateOk, const RobotState& state) {
        neato.getErr([this, stateOk, state](bool errOk, const ErrorData& err) {
            fetchPending = false;

            const Settings& cfg = settings.get();
            const String& topic = cfg.ntfyTopic;
            const String& hostname = cfg.hostname;

            if (stateOk) {
                const String& ui = state.uiState;
                const String& rs = state.robotState;

                // Detect transitions
                if (!prevUiState.isEmpty()) {
                    bool wasCleaning = prevUiState.indexOf("CLEANINGRUNNING") >= 0;
                    bool wasDocking = prevUiState.indexOf("DOCKING") >= 0;
                    bool isCleaningRunning = ui.indexOf("CLEANINGRUNNING") >= 0;
                    bool isDocking = ui.indexOf("DOCKING") >= 0;
                    bool isSuspended = ui.indexOf("CLEANINGSUSPENDED") >= 0;
                    bool isIdle = ui == "UIMGR_STATE_IDLE" || ui == "UIMGR_STATE_STANDBY";

                    // Track cleaning context when entering docking
                    if (wasCleaning && isDocking) {
                        wasCleaningBeforeDock = true;
                    }

                    // Mid-clean recharge: robot state ST_M1_Charging_Cleaning means
                    // the robot docked to recharge and will resume cleaning afterwards.
                    // The UI state transitions DOCKING -> CLEANINGSUSPENDED once on the dock.
                    bool isRecharging = rs.indexOf("Charging_Cleaning") >= 0;

                    // Fresh start: idle -> CLEANINGRUNNING (excludes resume from
                    // pause/suspended and resume after mid-clean recharge dock).
                    bool prevInCleaningContext =
                            prevUiState.indexOf("CLEANING") >= 0 || prevUiState.indexOf("DOCKING") >= 0;
                    if (isCleaningRunning && !prevInCleaningContext && cfg.ntfyOnStart) {
                        queueNotification(topic, "arrow_forward", hostname, "Cleaning started");
                    }

                    if (isDocking && !wasDocking && isRecharging && cfg.ntfyOnDocking) {
                        queueNotification(topic, "electric_plug", hostname, "Returning to base to recharge");
                    }

                    bool dockingDone = wasDocking && wasCleaningBeforeDock && !isRecharging;
                    bool suspendedDone = (prevUiState.indexOf("CLEANINGSUSPENDED") >= 0) && wasCleaningBeforeDock;
                    if ((wasCleaning || dockingDone || suspendedDone) && isIdle && cfg.ntfyOnDone && !donePending) {
                        // Defer the send: CleaningHistory::stopCollection finalizes stats
                        // inside an async getCharger callback, so reading getLastCleanStats()
                        // here can race and pull stale data from the prior session. Capture
                        // the current sessionId; flushPendingDone() fires once it increments
                        // (or after NTFY_DONE_PENDING_TIMEOUT_MS).
                        donePending = true;
                        doneTriggerSessionId = history.getLastCleanStats().sessionId;
                        donePendingSinceMs = millis();
                        doneHostname = hostname;
                        doneTopic = topic;
                    }

                    // Clear tracking flag when leaving docking — but preserve it
                    // through DOCKING -> CLEANINGSUSPENDED (mid-clean recharge)
                    if (wasDocking && !isDocking && !isSuspended) {
                        wasCleaningBeforeDock = false;
                    }
                }

                // Update adaptive interval based on current state
                bool active = isActiveState(ui);
                stateIntervalMs = active ? NOTIF_INTERVAL_ACTIVE_MS : NOTIF_INTERVAL_IDLE_MS;
                prevUiState = ui;
                prevRobotState = rs;
            }

            if (errOk) {
                // New error or alert detected: was no error -> now has error, or code changed
                if (err.hasError && (!prevHasError || err.errorCode != prevErrorCode)) {
                    bool isAlert = (err.kind == "warning"); // UI_ALERT_* (201-242)
                    bool allowed = isAlert ? cfg.ntfyOnAlert : cfg.ntfyOnError;
                    if (allowed) {
                        String tag = isAlert ? "information_source" : "warning";
                        queueNotification(topic, tag, hostname, err.displayMessage);
                    }
                }
                prevHasError = err.hasError;
                prevErrorCode = err.errorCode;
            }
        });
    });
}

bool NotificationManager::isActiveState(const String& uiState) {
    return uiState.indexOf("CLEANINGRUNNING") >= 0 || uiState.indexOf("CLEANINGPAUSED") >= 0 ||
           uiState.indexOf("CLEANINGSUSPENDED") >= 0 || uiState.indexOf("DOCKING") >= 0;
}

void NotificationManager::flushPendingDone() {
    const LastCleanStats& stats = history.getLastCleanStats();
    bool finalized = stats.sessionId != doneTriggerSessionId;
    bool timedOut = (millis() - donePendingSinceMs) >= NTFY_DONE_PENDING_TIMEOUT_MS;
    if (!finalized && !timedOut)
        return;

    // If stopCollection finalized after we triggered, sessionId moved and stats
    // are fresh; if we timed out, fire bare without stats rather than stale.
    sendDoneNotification(doneTopic, doneHostname, finalized && stats.valid);
    donePending = false;
}

void NotificationManager::sendDoneNotification(const String& topic, const String& hostname, bool withStats) {
    String msg = "Cleaning done";
    if (withStats) {
        const LastCleanStats& stats = history.getLastCleanStats();
        long mins = stats.durationSec / 60;
        msg += "\n" + String(mins) + "min";
        msg += " | " + String(stats.areaCoveredM2, 1) + "m2";
        msg += " | " + String(stats.distanceM, 0) + "m";
        if (stats.batteryStart >= 0 && stats.batteryEnd >= 0) {
            msg += " | " + String(stats.batteryStart) + "% -> " + String(stats.batteryEnd) + "%";
        }
    }
    queueNotification(topic, "white_check_mark", hostname, msg);
}

void NotificationManager::queueNotification(const String& topic, const String& tags, const String& title,
                                            const String& message) {
    std::lock_guard<std::mutex> lock(outboxMutex);
    if (outbox.size() >= NTFY_OUTBOX_MAX)
        outbox.pop_front(); // The latest news matters most
    outbox.push_back({topic, tags, title, message});
}

void NotificationManager::sendNext() {
    if (neato.isManualCleanActive() || WiFi.status() != WL_CONNECTED)
        return;
    Message msg;
    {
        std::lock_guard<std::mutex> lock(outboxMutex);
        if (outbox.empty())
            return;
        msg = outbox.front();
        outbox.pop_front();
    }
    sendNotification(msg);
}

void NotificationManager::sendNotification(const Message& msg) {
    const String& message = msg.text;
    LOG("NOTIF", "Sending: [%s] %s: %s", msg.tags.c_str(), msg.title.c_str(), message.c_str());

    // Copies: the web server task may replace the settings while this is sending
    const String server = settings.get().ntfyServer;
    const String token = settings.get().ntfyToken;
    const String host = server.isEmpty() ? String(NTFY_DEFAULT_HOST) : server;
    // ntfy.sh takes plain HTTP, which saves the handshake; an access token must not go that way
    bool useHttps = !server.isEmpty() || !token.isEmpty();

    if (!resolveHost(host)) {
        LOG("NOTIF", "No address for %s", host.c_str());
        dataLogger.logNotification("notif_send_fail", message, false);
        return;
    }

    NtfyTlsClient secureClient;
    WiFiClient plainClient;
    Client *client;

    if (useHttps) {
        secureClient.setInsecure(); // Skip cert validation — self-hosted servers often sign their own
        limitWaiting(secureClient);
        secureClient.setHandshakeTimeout(NTFY_HANDSHAKE_TIMEOUT_S);
        if (!secureClient.connect(host.c_str(), 443)) {
            LOG("NOTIF", "TLS connect to %s:443 failed", host.c_str());
            dataLogger.logNotification("notif_send_fail", message, false);
            return;
        }
        client = &secureClient;
    } else {
        limitWaiting(plainClient);
        if (!plainClient.connect(host.c_str(), 80)) {
            LOG("NOTIF", "Connect to %s:80 failed", host.c_str());
            dataLogger.logNotification("notif_send_fail", message, false);
            return;
        }
        client = &plainClient;
    }

    esp_task_wdt_reset();

    // Build the HTTP POST request and send it in one piece: every write can wait for seconds
    String request = "POST /" + msg.topic + " HTTP/1.1\r\n";
    request += "Host: " + host + "\r\n";
    request += "Content-Type: text/plain\r\n";
    request += "Title: " + msg.title + "\r\n";
    request += "Tags: " + msg.tags + "\r\n";
    request += "Content-Length: " + String(message.length()) + "\r\n";
    if (!token.isEmpty())
        request += "Authorization: Bearer " + token + "\r\n";
    request += "Connection: close\r\n\r\n";
    request += message;
    client->print(request);

    // Read just the HTTP status line (e.g. "HTTP/1.1 200 OK\r\n")
    bool ok = false;
    String statusLine = readStatusLine(*client);
    if (statusLine.length() > 0) {
        int spaceIdx = statusLine.indexOf(' ');
        if (spaceIdx > 0) {
            int code = statusLine.substring(spaceIdx + 1, spaceIdx + 4).toInt();
            ok = (code >= 200 && code < 300);
            LOG("NOTIF", "Response: %d %s", code, ok ? "OK" : "FAIL");
        }
    }

    client->stop();
    esp_task_wdt_reset();

    dataLogger.logNotification("notif_sent", message, ok);
}

void NotificationManager::sendTestNotification(const String& topic) {
    const String& hostname = settings.get().hostname;
    queueNotification(topic, "bell", hostname, "Test notification");
}
