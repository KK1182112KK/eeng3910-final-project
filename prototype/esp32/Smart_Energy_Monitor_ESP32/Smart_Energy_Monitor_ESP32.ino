
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#define STM32_RX_PIN 18
#define STM32_TX_PIN 17
#define STM32_BAUD_RATE 115200

#define HEARTBEAT_INTERVAL 1000

HardwareSerial STM32Serial(1);

unsigned long lastHeartbeat = 0;

// Wi-Fi access point configuration
const char* ssid = "SmartEnergyMonitor";
const char* password = "CHANGE_ME_WIFI";    // set before flashing (removed from the repository)

// Dashboard authentication
const char *dashboardUser = "admin";
const char *dashboardPassword = "CHANGE_ME_DASH"; // set before flashing (removed from the repository)

// HTTP web server
WebServer server(80);


// Four-channel measurement structure
struct ChannelData
{
    float voltage;
    float current;
    float power;
    float energy;

    int state;
    int fault;

    float currentLimit;

    unsigned long timestamp;
    unsigned long lastReceived;
    bool received;
};

// Channel measurement storage
ChannelData dc1 = {};
ChannelData dc2 = {};
ChannelData ac1 = {};
ChannelData ac2 = {};

// UART receive buffer
char rxBuffer[256];
unsigned int rxIndex = 0;
bool rxOverflow = false;

// STM32 communication status
unsigned long lastSTM32Response = 0;
bool stm32Connected = false;


void ParseSTM32Message(const char* message)
{
    // Process heartbeat acknowledgment
    if (strcmp(message, "ACK,PING") == 0)
    {
        lastSTM32Response = millis();
        stm32Connected = true;
        return;
    }

    // Temporary channel data
    ChannelData temp = {};
    char channel[8];

    // Extract telemetry fields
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
        &temp.timestamp
    );

    // Reject incomplete messages
    if (fields != 9)
    {
        return;
    }

    temp.lastReceived = millis();
    temp.received = true;

    // Store data in the correct channel
    if (strcmp(channel, "DC1") == 0)
    {
        dc1 = temp;
    }
    else if (strcmp(channel, "DC2") == 0)
    {
        dc2 = temp;
    }
    else if (strcmp(channel, "AC1") == 0)
    {
        ac1 = temp;
    }
    else if (strcmp(channel, "AC2") == 0)
    {
        ac2 = temp;
    }
}



void HandleRoot()
{
    if (!server.authenticate(dashboardUser, dashboardPassword))
{
    server.requestAuthentication();
    return;
}
    const char *html = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Smart Energy Monitor</title>

<style>
.controls {
    display: flex;
    gap: 10px;
    margin-top: 15px;
}

.control-btn {
    flex: 1;
    padding: 12px;
    border: none;
    border-radius: 6px;
    color: white;
    font-size: 16px;
    font-weight: bold;
    cursor: pointer;
}

.btn-on {
    background: #15803d;
}

.btn-off {
    background: #b91c1c;
}

.control-btn:hover {
    filter: brightness(1.2);
}

.control-btn:disabled {
    opacity: 0.4;
    cursor: not-allowed;
}

.master-off {
    width: 100%;
    padding: 16px;
    margin-top: 20px;
    background: #b91c1c;
    color: white;
    border: none;
    border-radius: 8px;
    font-size: 18px;
    font-weight: bold;
    cursor: pointer;
}

.command-message {
    text-align: center;
    margin-top: 15px;
    color: #38bdf8;
    min-height: 24px;
}

* {
    box-sizing: border-box;
}

body {
    font-family: Arial, sans-serif;
    background: #0f172a;
    color: #f1f5f9;
    margin: 0;
    padding: 25px;
}

.container {
    max-width: 1200px;
    margin: auto;
}

h1 {
    text-align: center;
    margin-bottom: 8px;
}

.subtitle {
    text-align: center;
    color: #94a3b8;
}

.connection {
    text-align: center;
    padding: 15px;
    margin: 20px 0;
    border-radius: 10px;
    background: #1e293b;
    font-weight: bold;
}

.summary {
    background: #1e293b;
    padding: 20px;
    border-radius: 12px;
    margin-bottom: 20px;
    text-align: center;
}

.summary-grid {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 15px;
}

.total {
    color: #38bdf8;
    font-size: 30px;
    font-weight: bold;
    margin: 10px;
}

.grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 20px;
}

.card {
    background: #1e293b;
    padding: 20px;
    border-radius: 12px;
    border: 1px solid #334155;
}

.card h2 {
    margin-top: 0;
    color: #38bdf8;
}

.type {
    color: #94a3b8;
    font-size: 13px;
}

.voltage {
    font-size: 36px;
    font-weight: bold;
    color: #38bdf8;
    margin: 20px 0;
}

.measurement {
    display: flex;
    justify-content: space-between;
    padding: 12px 0;
    border-bottom: 1px solid #334155;
}

.status {
    padding: 10px;
    margin-top: 15px;
    border-radius: 6px;
    text-align: center;
    font-weight: bold;
}

.on {
    background: #166534;
    color: #dcfce7;
}

.off {
    background: #475569;
    color: white;
}

.fault {
    background: #991b1b;
    color: white;
}

.normal {
    color: #4ade80;
}

.error {
    color: #f87171;
}

footer {
    text-align: center;
    color: #94a3b8;
    margin-top: 30px;
    font-size: 13px;
}
</style>
</head>

<body>
<div class="container">

<h1>Smart Energy Monitor</h1>

<p class="subtitle">
STM32 + ESP32-S3 | Multi-Channel AC/DC Monitoring System
</p>

<div id="connection" class="connection">
Connecting to STM32...
</div>

<div class="summary">
    <div class="summary-grid">
        <div>
            Total Power
            <div class="total" id="totalPower">-- W</div>
        </div>

        <div>
            Total Energy
            <div class="total" id="totalEnergy">-- Wh</div>
        </div>
    </div>
</div>

<div class="grid" id="channels"></div>


<button class="master-off"
        onclick="sendCommand('ALL', 'OFF')">
    ALL LOADS OFF
</button>

<div id="commandMessage" class="command-message">
    Ready
</div>

<footer>
EENG3910 Embedded Systems Project<br>
Automatic refresh every 1 second<br>
Last update: <span id="lastUpdate">Waiting...</span>
</footer>

</div>

<script>

const names = ["DC1", "DC2", "AC1", "AC2"];

const container = document.getElementById("channels");

names.forEach(name => {

    const type = name.startsWith("DC")
        ? "Physical DC Channel"
        : "Simulated AC Channel";

    container.innerHTML += `
        <div class="card">
            <h2>${name}</h2>
            <div class="type">${type}</div>

            <div class="voltage" id="${name}_voltage">
                -- V
            </div>

            <div class="measurement">
                <span>Current</span>
                <strong id="${name}_current">-- A</strong>
            </div>

            <div class="measurement">
                <span>Power</span>
                <strong id="${name}_power">-- W</strong>
            </div>

            <div class="measurement">
                <span>Energy</span>
                <strong id="${name}_energy">-- Wh</strong>
            </div>

            <div class="measurement">
                <span>Protection</span>
                <strong id="${name}_fault">UNKNOWN</strong>
            </div>
            
<div id="${name}_state" class="status off">
    UNKNOWN
</div>

<div class="controls">

    <button class="control-btn btn-on"
            id="${name}_on"
            onclick="sendCommand('${name}', 'ON')"
            disabled>
        ON
    </button>

    <button class="control-btn btn-off"
            onclick="sendCommand('${name}', 'OFF')">
        OFF
    </button>

</div>

        </div>
    `;
});


async function sendCommand(channel, action)
{
    const message =
        document.getElementById("commandMessage");

    message.textContent =
        "Sending " + channel + " " + action + "...";

    message.style.color = "#fbbf24";

    try
    {
        const params = new URLSearchParams();

        params.append("channel", channel);
        params.append("action", action);

        const response = await fetch("/command", {
            method: "POST",
            body: params,
            signal: AbortSignal.timeout(2500)
        });

        const result = await response.text();

        if (response.status !== 202)
        {
            throw new Error(result);
        }

        message.textContent =
            result + " | Awaiting STM32 status";

        message.style.color = "#38bdf8";
    }
    catch (error)
    {
        message.textContent =
            "Command not confirmed: " + error.message;

        message.style.color = "#f87171";
    }
}

function invalidateDashboard()
{
    names.forEach(name => {
        document.getElementById(name + "_on").disabled = true;
        document.getElementById(name + "_voltage").textContent = "-- V";
        document.getElementById(name + "_current").textContent = "-- A";
        document.getElementById(name + "_power").textContent = "-- W";
        document.getElementById(name + "_energy").textContent = "-- Wh";
        document.getElementById(name + "_fault").textContent = "UNKNOWN";

        const state = document.getElementById(name + "_state");
        state.textContent = "DATA UNAVAILABLE";
        state.className = "status off";
    });

    document.getElementById("totalPower").textContent = "-- W";
    document.getElementById("totalEnergy").textContent = "-- Wh";
}

async function updateDashboard()
{
    const connection = document.getElementById("connection");

    try
    {
        const response = await fetch("/data", {
            cache: "no-store",
            signal: AbortSignal.timeout(2500)
        });

        if (!response.ok)
            throw new Error("HTTP error");

        const data = await response.json();

        if (!data.connected)
        {
            connection.textContent = "STM32 DISCONNECTED";
            connection.style.color = "#f87171";
            invalidateDashboard();
            return;
        }

        if (!names.every(name => data[name] && data[name].received))
        {
            connection.textContent = "WAITING FOR TELEMETRY";
            connection.style.color = "#fbbf24";
            invalidateDashboard();
            return;
        }

        connection.textContent = "STM32 CONNECTED";
        connection.style.color = "#4ade80";

        let totalPower = 0;
        let totalEnergy = 0;

        names.forEach(name => {

            const ch = data[name];
            document.getElementById(name + "_on").disabled =
    !data.connected ||
    !ch.received ||
    Boolean(ch.fault) ||
    Boolean(ch.state);

            document.getElementById(name + "_voltage")
                .textContent = ch.voltage.toFixed(3) + " V";

            document.getElementById(name + "_current")
                .textContent = ch.current.toFixed(3) + " A";

            document.getElementById(name + "_power")
                .textContent = ch.power.toFixed(3) + " W";

            document.getElementById(name + "_energy")
                .textContent = ch.energy.toFixed(6) + " Wh";

            const state =
                document.getElementById(name + "_state");

            const fault =
                document.getElementById(name + "_fault");

            if (ch.fault)
            {
                state.textContent = "FAULT - TRIPPED";
                state.className = "status fault";

                fault.textContent = "FAULT";
                fault.className = "error";
            }
            else
            {
                state.textContent = ch.state ? "LOAD ON" : "LOAD OFF";
                state.className = ch.state ? "status on" : "status off";

                fault.textContent = "NO CHANNEL FAULT";
                fault.className = "normal";
            }

            totalPower += ch.power;
            totalEnergy += ch.energy;
        });

        document.getElementById("totalPower")
            .textContent = totalPower.toFixed(3) + " W";

        document.getElementById("totalEnergy")
            .textContent = totalEnergy.toFixed(6) + " Wh";

        document.getElementById("lastUpdate")
            .textContent = new Date().toLocaleTimeString();
    }
    catch (error)
    {
        connection.textContent = "COMMUNICATION ERROR";
        connection.style.color = "#f87171";
        invalidateDashboard();
    }
    finally
    {
        setTimeout(updateDashboard, 1000);
    }
}

updateDashboard();

</script>
</body>
</html>
)rawliteral";

    server.send(200, "text/html", html);
}



void HandleData()
{
    if (!server.authenticate(dashboardUser, dashboardPassword))
{
    server.requestAuthentication();
    return;
}

    String json;
    json.reserve(1024);

    json = "{";

    json += "\"connected\":";
    json += (stm32Connected ? "true" : "false");

    // Convert each channel to JSON
    auto addChannel = [&](const char *name, const auto &ch)
    {
        json += ",\"";
        json += name;
        json += "\":{";

        json += "\"voltage\":";
        json += String(ch.voltage, 3);

        json += ",\"current\":";
        json += String(ch.current, 3);

        json += ",\"power\":";
        json += String(ch.power, 3);

        json += ",\"energy\":";
        json += String(ch.energy, 6);

        json += ",\"state\":";
        json += String((int)ch.state);

        json += ",\"fault\":";
        json += String((int)ch.fault);

        json += ",\"received\":";
        json += (ch.received ? "true" : "false");

        json += "}";
    };

    addChannel("DC1", dc1);
    addChannel("DC2", dc2);
    addChannel("AC1", ac1);
    addChannel("AC2", ac2);

    json += "}";

    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}


void HandleCommand()
{
    // Require authentication
    if (!server.authenticate(dashboardUser,
                             dashboardPassword))
    {
        server.requestAuthentication();
        return;
    }

    // Verify command parameters
    if (!server.hasArg("channel") ||
        !server.hasArg("action"))
    {
        server.send(400, "text/plain",
                    "Missing parameters");
        return;
    }

    String channel = server.arg("channel");
    String action = server.arg("action");
    String command;

    // Emergency all-load shutdown
    if (channel == "ALL" && action == "OFF")
    {
        command = "ALL,OFF";
    }

    // Individual channel control
    else if (
        (channel == "DC1" ||
         channel == "DC2" ||
         channel == "AC1" ||
         channel == "AC2") &&
        (action == "ON" || action == "OFF"))
    {
        if (action == "ON" && !stm32Connected)
        {
            server.send(503, "text/plain",
                        "STM32 disconnected");
            return;
        }

        command = "SET," + channel + "," + action;
    }
    else
    {
        server.send(400, "text/plain",
                    "Invalid command");
        return;
    }

    // Forward command to STM32
    STM32Serial.print(command);
    STM32Serial.print("\n");

    // Debug output
    Serial.print("[WEB TX] ");
    Serial.println(command);

    // Command forwarded, not yet confirmed
    server.send(202, "text/plain",
                "Command forwarded: " + command);
}

void setup()
{
    // PC Serial Monitor
    Serial.begin(115200);

    // STM32 UART communication
    STM32Serial.begin(
        STM32_BAUD_RATE,
        SERIAL_8N1,
        STM32_RX_PIN,
        STM32_TX_PIN
    );

    delay(1000);

// Start Wi-Fi access point
WiFi.mode(WIFI_AP);

if (WiFi.softAP(ssid, password))
{
    Serial.println("WiFi Access Point Started");

    Serial.print("WiFi Network: ");
    Serial.println(ssid);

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

// Initialize HTTP web server
server.on("/", HTTP_GET, HandleRoot);

server.on("/data", HTTP_GET, HandleData);

server.on("/command", HTTP_POST, HandleCommand);

server.begin();

Serial.println("HTTP Web Server Started");    
}

void loop()
{
    server.handleClient();
    unsigned long now = millis();

    // Send heartbeat every second
    if (now - lastHeartbeat >= HEARTBEAT_INTERVAL)
    {
        lastHeartbeat = now;

        STM32Serial.print("PING\n");

        Serial.println("[TX] PING");
    }

// Receive and process STM32 telemetry
while (STM32Serial.available())
{
    char received = STM32Serial.read();

    // Continue displaying raw UART data
    Serial.write(received);

    // Ignore carriage return
    if (received == '\r')
    {
        continue;
    }

    // Complete message received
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
            rxOverflow = true;
        }
    }
}

// Detect STM32 communication loss
if (millis() - lastSTM32Response > 3000UL)
{
    stm32Connected = false;
}


// Verify parsed channel measurements
static unsigned long lastParsedPrint = 0;

if (millis() - lastParsedPrint >= 2000UL)
{
    lastParsedPrint = millis();

    Serial.println("\n===== PARSED TELEMETRY =====");

    Serial.printf("STM32: %s\n",
        stm32Connected ? "CONNECTED" : "DISCONNECTED");

    Serial.printf("DC1: V=%.3f I=%.3f P=%.3f E=%.6f ON=%d FAULT=%d RX=%d\n",
        dc1.voltage, dc1.current, dc1.power,
        dc1.energy, dc1.state, dc1.fault, dc1.received);

    Serial.printf("DC2: V=%.3f I=%.3f P=%.3f E=%.6f ON=%d FAULT=%d RX=%d\n",
        dc2.voltage, dc2.current, dc2.power,
        dc2.energy, dc2.state, dc2.fault, dc2.received);

    Serial.printf("AC1: V=%.3f I=%.3f P=%.3f E=%.6f ON=%d FAULT=%d RX=%d\n",
        ac1.voltage, ac1.current, ac1.power,
        ac1.energy, ac1.state, ac1.fault, ac1.received);

    Serial.printf("AC2: V=%.3f I=%.3f P=%.3f E=%.6f ON=%d FAULT=%d RX=%d\n",
        ac2.voltage, ac2.current, ac2.power,
        ac2.energy, ac2.state, ac2.fault, ac2.received);

    Serial.println("============================");
}

    // Forward manual commands from PC
    while (Serial.available())
    {
        STM32Serial.write(Serial.read());
    }
}
