/*
 * dashboard_html.h - the web page served at "/".
 * Plain HTML, CSS and JavaScript; it polls /data every second and posts
 * ON/OFF commands to /command. Edit the page here, not in the .ino file.
 */
#pragma once

static const char DASHBOARD_HTML[] = R"rawliteral(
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
