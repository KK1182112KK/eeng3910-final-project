/*
 * Smart Energy Monitor - ESP32-S3 Wi-Fi bridge
 *
 * Sits between the STM32 and the user's phone or laptop:
 *   - Wi-Fi access point with a password-protected web dashboard
 *       GET  /         dashboard page (dashboard_html.h)
 *       GET  /data     latest readings of all four channels as JSON
 *       POST /command  channel=DC1..AC2|ALL, action=ON|OFF
 *   - UART1 to the STM32: sends PING every second, receives ACK,PING and
 *     DATA lines (protocol described in the STM32 file esp32_link.h)
 *   - USB serial monitor: shows raw and parsed traffic, and forwards anything
 *     typed there to the STM32 (used for commands the page has no button
 *     for, for example LIMIT,AC1,0.50)
 *
 * Settings are in config.h.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

#include "config.h"
#include "dashboard_html.h"

HardwareSerial STM32Serial(1);
WebServer server(80);

// ---------------------------------------------------------------------------
// Channel data received from the STM32
// ---------------------------------------------------------------------------
struct ChannelData
{
    float voltage;
    float current;
    float power;
    float energy;

    int state;
    int fault;

    float currentLimit;

    unsigned long timestamp;     // STM32 time of the reading, ms
    unsigned long lastReceived;  // ESP32 time it arrived, ms
    bool received;
};

enum { CH_DC1, CH_DC2, CH_AC1, CH_AC2, CHANNEL_COUNT };

const char *const channelNames[CHANNEL_COUNT] = { "DC1", "DC2", "AC1", "AC2" };
ChannelData channels[CHANNEL_COUNT] = {};

// STM32 link state
unsigned long lastHeartbeat = 0;
unsigned long lastSTM32Response = 0;
bool stm32Connected = false;

// UART receive line buffer
char rxBuffer[256];
unsigned int rxIndex = 0;
bool rxOverflow = false;

// ---------------------------------------------------------------------------
// STM32 link
// ---------------------------------------------------------------------------

int FindChannel(const char *name)
{
    for (int i = 0; i < CHANNEL_COUNT; i++)
    {
        if (strcmp(name, channelNames[i]) == 0)
        {
            return i;
        }
    }
    return -1;
}

// One complete line from the STM32: ACK,PING or DATA,<ch>,... (others ignored)
void ParseSTM32Message(const char *message)
{
    if (strcmp(message, "ACK,PING") == 0)
    {
        lastSTM32Response = millis();
        stm32Connected = true;
        return;
    }

    ChannelData temp = {};
    char channel[8];

    int fields = sscanf(
        message,
        "DATA,%7[^,],%f,%f,%f,%f,%d,%d,%f,%lu",
        channel,
        &temp.voltage,
        &temp.current,
        &temp.power,
        &temp.energy,
        &temp.state,
        &temp.fault,
        &temp.currentLimit,
        &temp.timestamp);

    if (fields != 9)
    {
        return;     // incomplete or not a DATA line
    }

    temp.lastReceived = millis();
    temp.received = true;

    int index = FindChannel(channel);
    if (index >= 0)
    {
        channels[index] = temp;
    }
}

// Read every byte waiting on UART1 and parse complete lines.
void ReceiveFromSTM32()
{
    while (STM32Serial.available())
    {
        char received = STM32Serial.read();

        Serial.write(received);     // echo raw traffic to the serial monitor

        if (received == '\r')
        {
            continue;
        }

        if (received == '\n')
        {
            if (!rxOverflow && rxIndex > 0)
            {
                rxBuffer[rxIndex] = '\0';
                ParseSTM32Message(rxBuffer);
            }

            rxIndex = 0;
            rxOverflow = false;
        }
        else if (!rxOverflow)
        {
            if (rxIndex < sizeof(rxBuffer) - 1)
            {
                rxBuffer[rxIndex++] = received;
            }
            else
            {
                rxOverflow = true;  // drop this over-long line
            }
        }
    }
}

void SendHeartbeat(unsigned long now)
{
    if (now - lastHeartbeat >= HEARTBEAT_INTERVAL)
    {
        lastHeartbeat = now;

        STM32Serial.print("PING\n");
        Serial.println("[TX] PING");
    }
}

void PrintParsedTelemetry()
{
    static unsigned long lastParsedPrint = 0;

    if (millis() - lastParsedPrint < DEBUG_PRINT_INTERVAL)
    {
        return;
    }
    lastParsedPrint = millis();

    Serial.println("\n===== PARSED TELEMETRY =====");

    Serial.printf("STM32: %s\n", stm32Connected ? "CONNECTED" : "DISCONNECTED");

    for (int i = 0; i < CHANNEL_COUNT; i++)
    {
        const ChannelData &ch = channels[i];

        Serial.printf("%s: V=%.3f I=%.3f P=%.3f E=%.6f ON=%d FAULT=%d RX=%d\n",
                      channelNames[i],
                      ch.voltage, ch.current, ch.power,
                      ch.energy, ch.state, ch.fault, ch.received);
    }

    Serial.println("============================");
}

// ---------------------------------------------------------------------------
// Web server
// ---------------------------------------------------------------------------

// Every page needs the dashboard login. Returns false if a login was requested.
bool CheckLogin()
{
    if (!server.authenticate(DASHBOARD_USER, DASHBOARD_PASSWORD))
    {
        server.requestAuthentication();
        return false;
    }
    return true;
}

void HandleRoot()
{
    if (!CheckLogin())
    {
        return;
    }

    server.send(200, "text/html", DASHBOARD_HTML);
}

// {"connected":true,"DC1":{"voltage":..,"current":..,"power":..,"energy":..,
//  "state":..,"fault":..,"received":..},"DC2":{...},"AC1":{...},"AC2":{...}}
void HandleData()
{
    if (!CheckLogin())
    {
        return;
    }

    String json;
    json.reserve(1024);

    json = "{";
    json += "\"connected\":";
    json += (stm32Connected ? "true" : "false");

    for (int i = 0; i < CHANNEL_COUNT; i++)
    {
        const ChannelData &ch = channels[i];

        json += ",\"";
        json += channelNames[i];
        json += "\":{";
        json += "\"voltage\":";   json += String(ch.voltage, 3);
        json += ",\"current\":";  json += String(ch.current, 3);
        json += ",\"power\":";    json += String(ch.power, 3);
        json += ",\"energy\":";   json += String(ch.energy, 6);
        json += ",\"state\":";    json += String((int)ch.state);
        json += ",\"fault\":";    json += String((int)ch.fault);
        json += ",\"received\":"; json += (ch.received ? "true" : "false");
        json += "}";
    }

    json += "}";

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

// Turn the web request into SET,<ch>,<ON|OFF> or ALL,OFF and forward it.
// The STM32 decides whether to obey; its reply is not waited for (202).
void HandleCommand()
{
    if (!CheckLogin())
    {
        return;
    }

    if (!server.hasArg("channel") || !server.hasArg("action"))
    {
        server.send(400, "text/plain", "Missing parameters");
        return;
    }

    String channel = server.arg("channel");
    String action = server.arg("action");
    String command;

    if (channel == "ALL" && action == "OFF")
    {
        command = "ALL,OFF";
    }
    else if (FindChannel(channel.c_str()) >= 0 && (action == "ON" || action == "OFF"))
    {
        if (action == "ON" && !stm32Connected)
        {
            server.send(503, "text/plain", "STM32 disconnected");
            return;
        }

        command = "SET," + channel + "," + action;
    }
    else
    {
        server.send(400, "text/plain", "Invalid command");
        return;
    }

    STM32Serial.print(command);
    STM32Serial.print("\n");

    Serial.print("[WEB TX] ");
    Serial.println(command);

    server.send(202, "text/plain", "Command forwarded: " + command);
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup()
{
    Serial.begin(115200);   // USB serial monitor

    STM32Serial.begin(STM32_BAUD_RATE, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

    delay(1000);

    WiFi.mode(WIFI_AP);

    if (WiFi.softAP(WIFI_SSID, WIFI_PASSWORD))
    {
        Serial.println("WiFi Access Point Started");
        Serial.print("WiFi Network: ");
        Serial.println(WIFI_SSID);
        Serial.print("Dashboard IP: ");
        Serial.println(WiFi.softAPIP());
    }
    else
    {
        Serial.println("WiFi Access Point Failed");
    }

    Serial.println("==========================");
    Serial.println("SMART ENERGY MONITOR");
    Serial.println("STM32-ESP32 UART TEST");
    Serial.println("==========================");

    server.on("/", HTTP_GET, HandleRoot);
    server.on("/data", HTTP_GET, HandleData);
    server.on("/command", HTTP_POST, HandleCommand);
    server.begin();

    Serial.println("HTTP Web Server Started");
}

void loop()
{
    server.handleClient();

    SendHeartbeat(millis());

    ReceiveFromSTM32();

    if (millis() - lastSTM32Response > STM32_TIMEOUT_MS)
    {
        stm32Connected = false;
    }

    PrintParsedTelemetry();

    // Anything typed in the serial monitor goes straight to the STM32.
    while (Serial.available())
    {
        STM32Serial.write(Serial.read());
    }
}
