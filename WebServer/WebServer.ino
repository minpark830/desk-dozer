// DeskDozer Wi-Fi bridge for the SparkFun ESP32-C3 Pro Micro.
// Takes GO_TO routes from the phone app over HTTP and forwards them to the AVR over UART.
// Receives pose telemetry from the AVR and serves it at /pose and /dashboard.
// Build, wiring and endpoint notes are in WebServer/README.md.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <cstring>
#include <cmath>
#include <cfloat>
#include <cJSON.h>

// ===== Configuration =====

static_assert(sizeof(float) == 4, "UART coordinates require 32-bit floats");

#define UART_BAUD 115200

// Uncomment to compile POST /motion-test, which sends a fixed two-target route to the AVR and makes the robot drive.
// It has no authentication, so leave it off in normal builds and on shared networks.
// #define DESKDOZER_DEBUG_ENDPOINTS

// Wi-Fi credentials live in secrets.h, which git ignores. Copy secrets.example.h to secrets.h and fill it in.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Missing WebServer/secrets.h. Copy WebServer/secrets.example.h to WebServer/secrets.h and set your Wi-Fi name and password."
#endif

const char *ssid = WIFI_SSID;
const char *password = WIFI_PASSWORD;

// The board answers at http://deskdozer.local/ on networks that allow mDNS.
const char *MDNS_NAME = "deskdozer";
// setup() restarts the board if Wi-Fi has not connected after this long, which retries from scratch.
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;
// A pose older than this is reported as stale. The AVR sends a pose about every 200 ms while it runs a route.
const unsigned long POSE_STALE_MS = 1000;

WebServer server(80);

// Most GO_TO commands in one route. Keep equal to PATH_CAPACITY in firmware/src/robot/path.h,
// MAX_UPLOAD_COMMANDS in app/src/robot/robotUpload.ts and the 500 in the handleCommands() error text.
const int MAX_COMMANDS = 500;

// Event attached to each GO_TO command, sent to the AVR as one byte.
// Keep in sync with eventNames in handleCommands() and firmware/src/uart/PROTOCOL.md.
typedef enum EventType { EVENT_NONE = 0, EVENT_CAPTURE = 1, EVENT_RELEASE = 2 } EventType;

// ===== Pose telemetry from the AVR, served at /pose and /dashboard =====

struct PoseTelemetry {
    float xCm;
    float yCm;
    float headingRad;
    float goalXCm;
    float goalYCm;
    float goalHeadingRad;
    uint16_t sequence;
    uint16_t goalIndex;
    uint8_t operation;
    unsigned long receivedAtMs;
    bool hasGoal;
    bool valid;
};

PoseTelemetry latestPose = {};

// Operation values in the pose packet, matching RobotOp in firmware/src/robot/state.h.
const uint8_t OPERATION_WAITING = 0;

// Parses pose packets from Serial1 without blocking.
// Packet: D6 6D 54, version 1 or 2, then 16 or 30 payload bytes ending in an XOR checksum.
// See firmware/src/uart/PROTOCOL.md for the field layout.
void receivePoseTelemetry() {
    static const uint8_t sync[] = {0xD6, 0x6D, 0x54};
    static uint8_t payload[30];
    static uint8_t matched = 0;
    static uint8_t received = 0;
    static uint8_t version = 0;
    static uint8_t payloadLength = 0;

    while (Serial1.available()) {
        const uint8_t byte = static_cast<uint8_t>(Serial1.read());
        if (matched < sizeof(sync)) {
            matched = byte == sync[matched] ? matched + 1 : byte == sync[0] ? 1 : 0;
            continue;
        }
        if (matched == sizeof(sync)) {
            if (byte == 1 || byte == 2) {
                version = byte;
                payloadLength = version == 2 ? 30 : 16;
                received = 0;
                matched++;
            } else {
                matched = byte == sync[0] ? 1 : 0;
            }
            continue;
        }
        payload[received++] = byte;
        if (received < payloadLength)
            continue;
        matched = 0;
        received = 0;

        uint8_t checksum = 0;
        for (uint8_t i = 0; i < payloadLength - 1; i++)
            checksum ^= payload[i];
        if (checksum != payload[payloadLength - 1])
            continue;

        const uint16_t sequence = static_cast<uint16_t>(payload[0]) | static_cast<uint16_t>(payload[1]) << 8;
        auto readFloat = [&](uint8_t offset) {
            uint32_t bits = 0;
            for (uint8_t i = 0; i < 4; i++)
                bits |= static_cast<uint32_t>(payload[offset + i]) << (8 * i);
            float value;
            std::memcpy(&value, &bits, sizeof(value));
            return value;
        };
        const float x = readFloat(2), y = readFloat(6), heading = readFloat(10);
        const uint8_t operation = payload[version == 2 ? 28 : 14];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading) || operation > 2)
            continue;
        uint16_t goalIndex = UINT16_MAX;
        float goalX = 0, goalY = 0, goalHeading = 0;
        // clang-format off
        if (version == 2) {
            goalIndex = static_cast<uint16_t>(payload[14]) | static_cast<uint16_t>(payload[15]) << 8;
            goalX = readFloat(16);
            goalY = readFloat(20);
            goalHeading = readFloat(24);
            if ((goalIndex != UINT16_MAX && goalIndex >= MAX_COMMANDS) ||
                !std::isfinite(goalX) || !std::isfinite(goalY) || !std::isfinite(goalHeading))
                continue;
        }
        latestPose = {x, y, heading, goalX, goalY, goalHeading, sequence, goalIndex,
                      operation, millis(), goalIndex != UINT16_MAX, true};
        // clang-format on
    }
}

// GET /pose returns the latest pose as JSON, or 503 until the first valid packet arrives.
void handlePose() {
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Access-Control-Allow-Origin", "*");
    if (!latestPose.valid) {
        server.send(503, "application/json", "{\"error\":\"No AVR pose received yet\"}");
        return;
    }
    const unsigned long ageMs = millis() - latestPose.receivedAtMs;
    // clang-format off
    char goal[128];
    if (latestPose.hasGoal) {
        snprintf(goal, sizeof(goal), "{\"index\":%u,\"xCm\":%.3f,\"yCm\":%.3f,\"headingRad\":%.5f}",
                 latestPose.goalIndex, latestPose.goalXCm, latestPose.goalYCm, latestPose.goalHeadingRad);
    } else {
        std::strcpy(goal, "null");
    }
    char body[320];
    snprintf(body, sizeof(body),
             "{\"xCm\":%.3f,\"yCm\":%.3f,\"headingRad\":%.5f,\"goal\":%s,\"sequence\":%u,\"operation\":%u,\"ageMs\":%lu,\"stale\":%s}",
             latestPose.xCm, latestPose.yCm, latestPose.headingRad,
             goal, latestPose.sequence, latestPose.operation, ageMs, ageMs > POSE_STALE_MS ? "true" : "false");
    // clang-format on
    server.send(200, "application/json", body);
}

// Defines dashboardHtml, the page sent by handleDashboard().
#include "dashboard_html.h"

void handleDashboard() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", dashboardHtml);
}

// ===== Route commands from the app, forwarded to the AVR =====

// Packet: A5 5A C3 3D, uint16 count, then count commands of float32 x, float32 y, uint8 event.
// All values are little endian.
void writePacketHeader(uint16_t count) {
    const uint8_t sync[] = {0xA5, 0x5A, 0xC3, 0x3D};
    Serial1.write(sync, sizeof(sync));
    Serial1.write(static_cast<uint8_t>(count));
    Serial1.write(static_cast<uint8_t>(count >> 8));
}

void writeFloat32(float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (uint8_t byte = 0; byte < 4; byte++) {
        Serial1.write(static_cast<uint8_t>(bits >> (8 * byte)));
    }
}

// The AVR reads a route only while it is WAITING, blocked in receivePath(). While it runs a route it polls
// nothing from the UART, so a packet sent then is lost, but it publishes a pose about every 200 ms with
// operation SEEKING or PUSHING. When the route ends it redraws its LCD, publishes one WAITING pose right
// before it starts listening, and then sends nothing until the next route arrives. So a fresh pose whose
// operation is not WAITING means the AVR is busy.
// No pose since boot, or a stale one, most likely means it is waiting quietly, and the route is accepted.
// Sends 409 Conflict and returns true when the AVR is busy.
bool rejectIfAvrBusy() {
    const bool fresh = latestPose.valid && millis() - latestPose.receivedAtMs <= POSE_STALE_MS;
    if (!fresh || latestPose.operation == OPERATION_WAITING)
        return false;
    server.send(409, "application/json", "{\"error\":\"The robot is still running a route. Wait until it finishes, then send again.\"}");
    return true;
}

// POST /commands with {"commands":[{"xCm":..,"yCm":..,"eventType":0}]}.
// Validates every command before sending anything to the AVR.
// Replies 200 after the UART write is flushed, 400 for a bad request and 409 while the AVR is busy.
void handleCommands() {
    const String body = server.arg("plain");
    cJSON *document = cJSON_ParseWithLength(body.c_str(), body.length());
    const cJSON *commands = document ? cJSON_GetObjectItemCaseSensitive(document, "commands") : nullptr;
    if (!cJSON_IsArray(commands)) {
        cJSON_Delete(document);
        server.send(400, "text/plain", "Expected a JSON object with a commands array.");
        return;
    }

    const int count = cJSON_GetArraySize(commands);
    if (count < 1 || count > MAX_COMMANDS) {
        cJSON_Delete(document);
        server.send(400, "text/plain", "Command count must be between 1 and 500.");
        return;
    }

    for (const cJSON *command = commands->child; command; command = command->next) {
        const cJSON *x = cJSON_GetObjectItemCaseSensitive(command, "xCm");
        const cJSON *y = cJSON_GetObjectItemCaseSensitive(command, "yCm");
        const cJSON *eventType = cJSON_GetObjectItemCaseSensitive(command, "eventType");
        // clang-format off
        if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !cJSON_IsNumber(eventType) ||
            !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble) ||
            std::fabs(x->valuedouble) > FLT_MAX || std::fabs(y->valuedouble) > FLT_MAX ||
            eventType->valuedouble < 0 || eventType->valuedouble > 2 ||
            eventType->valuedouble != static_cast<int>(eventType->valuedouble)) {
            cJSON_Delete(document);
            server.send(400, "text/plain", "Each command needs finite xCm and yCm, and eventType 0, 1, or 2.");
            return;
        }
        // clang-format on
    }

    if (rejectIfAvrBusy()) {
        cJSON_Delete(document);
        return;
    }

    writePacketHeader(static_cast<uint16_t>(count));
    for (const cJSON *command = commands->child; command; command = command->next) {
        writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(command, "xCm")->valuedouble));
        writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(command, "yCm")->valuedouble));
        Serial1.write(static_cast<uint8_t>(cJSON_GetObjectItemCaseSensitive(command, "eventType")->valueint));
    }
    Serial1.flush();
    server.send(200, "application/json", String("{\"forwarded\":") + count + "}");

    const char *eventNames[] = {"NONE", "CAPTURE", "RELEASE"};
    Serial.printf("Received %d GO_TO commands:\n", count);
    int index = 0;
    for (const cJSON *command = commands->child; command; command = command->next, index++) {
        const double xCm = cJSON_GetObjectItemCaseSensitive(command, "xCm")->valuedouble;
        const double yCm = cJSON_GetObjectItemCaseSensitive(command, "yCm")->valuedouble;
        const int eventType = cJSON_GetObjectItemCaseSensitive(command, "eventType")->valueint;
        Serial.printf("%d: GO_TO x=%.6f cm, y=%.6f cm, event=%s\n", index + 1, xCm, yCm, eventNames[eventType]);
    }
    cJSON_Delete(document);
}

// ===== Basic routes =====

// GET / sends the browser to the live dashboard.
void handleRoot() {
    server.sendHeader("Location", "/dashboard");
    server.send(302, "text/plain", "");
}

void handleNotFound() {
    server.send(404, "application/json", "{\"error\":\"Not found\"}");
}

// ===== Arduino entry points =====

void setup(void) {
    Serial.begin(115200);
    Serial1.begin(UART_BAUD, SERIAL_8N1, RX, TX);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);
    Serial.println("");
    Serial.print("Connecting to ");
    Serial.println(ssid);

    // Wait for the connection. Restart and try again if it takes too long.
    const unsigned long connectStartMs = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - connectStartMs >= WIFI_CONNECT_TIMEOUT_MS) {
            Serial.println("");
            Serial.println("Wi-Fi did not connect in time. Restarting to try again.");
            Serial.flush();
            ESP.restart();
        }
        delay(500);
        Serial.print(".");
    }
    Serial.println("");
    Serial.print("Connected to ");
    Serial.println(ssid);
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());

    if (MDNS.begin(MDNS_NAME)) {
        MDNS.addService("http", "tcp", 80);
        Serial.printf("mDNS responder started: http://%s.local/\n", MDNS_NAME);
    } else {
        Serial.println("mDNS responder failed to start. Use the IP address instead.");
    }

    server.on("/", HTTP_GET, handleRoot);
    server.on("/dashboard", HTTP_GET, handleDashboard);
    server.on("/pose", HTTP_GET, handlePose);
    server.on("/commands", HTTP_POST, handleCommands);

#ifdef DESKDOZER_DEBUG_ENDPOINTS
    // Two coordinate targets from the AVR's assumed (30, 32) cm start pose.
    server.on("/motion-test", HTTP_POST, []() {
        if (rejectIfAvrBusy())
            return;
        writePacketHeader(2);
        writeFloat32(83.0f);
        writeFloat32(35.0f);
        Serial1.write(static_cast<uint8_t>(EVENT_NONE));
        writeFloat32(83.0f);
        writeFloat32(73.0f);
        Serial1.write(static_cast<uint8_t>(EVENT_NONE));
        Serial1.flush();

        Serial.println("GO_TO test targets: (83, 35), (83, 73)");
        server.send(200, "application/json", "{\"forwarded\":2}");
    });
    Serial.println("Debug endpoint enabled: POST /motion-test");
#endif

    server.onNotFound(handleNotFound);

    server.begin();
    Serial.println("HTTP server started");
}

void loop(void) {
    receivePoseTelemetry();
    server.handleClient();
    delay(2);   // allow the cpu to switch to other tasks
}
