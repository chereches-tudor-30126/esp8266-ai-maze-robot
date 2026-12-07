/*
 * AI Explorer Pro - autonomous maze robot (ESP8266 / Wemos D1 Mini)
 *
 * Operating modes (all selectable from the built-in web UI):
 *   1. Manual            - drive with the arrow buttons
 *   2. Calibration       - read both ultrasonic sensors, tune the motion model
 *   3. Mapping           - 360 degree scan drawn live on an HTML5 canvas
 *   4. Reactive          - "Stop & Look" obstacle avoidance (baseline)
 *   5. Maze solver       - flood-fill exploration + turn-optimised speed run
 *   6. AI Simple         - local LLM (Ollama) drives from front/back distances
 *   7. AI 360            - local LLM drives from a 7-angle scan
 *
 * WARNING: the rear sonar echo is wired to GPIO3 (RX), so Serial is
 * intentionally never started. Use the web UI / MQTT for diagnostics.
 */
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Servo.h>
#include <NewPing.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#include "config.h"
#include "secrets.h"      // copy include/secrets.example.h -> include/secrets.h
#include "maze_solver.h"

// =============== STATE ===============
String radarData = "<p style='color:#7f8c8d;'>System ready.</p>";
bool modReactive  = false;
bool modAI        = false;
bool modAutonomAI = false;
bool modMaze      = false;

Servo turret;
NewPing sonarFront(TRIG_PIN, ECHO_PIN, MAX_DIST_CM);
NewPing sonarRear(TRIG2_PIN, ECHO2_PIN, MAX_DIST_CM);
ESP8266WebServer server(80);

WiFiClient espClient;
PubSubClient mqtt(espClient);

// AI panel data
String lastSensorData = "{}";
String lastAICommand  = "-";
String lastAIReason   = "";

// AI control
bool waitingForCommand = false;
String pendingAction = "";
String pendingReason = "";
unsigned long commandTimeout = 0;

// Reactive mode memory: last 4 moves (0=back 1=forward 2=right 3=left)
int reactiveOk = 1;
int moveHistory[4] = {-1, -1, 0, 0};

// Motion calibration requests raised by the web UI, executed from loop()
int pendingCalibration = 0;   // 1 = one cell, 2 = turn 90, 3 = turn 180

// Non-blocking delay: keeps the web server and MQTT alive while waiting
void safeDelay(int ms) {
    unsigned long start = millis();
    while (millis() - start < (unsigned long)ms) {
        server.handleClient();
        mqtt.loop();
        yield();
    }
}

// =============== SENSORS ===============

// Linear regression fitted on measurements at known distances (5..60 cm):
//   true = 1.073 * raw - 1.807   (clamped at 0)
float applyLinearCalibration(float v) {
    float r = 1.073f * v - 1.807f;
    return (r < 0) ? 0 : r;
}

// Mean of 5 pings, calibrated. Used by the AI modes.
float getDistanceMeanCalibrated(NewPing& sensor) {
    float sum = 0.0; int valid = 0;
    for (int i = 0; i < 5; i++) {
        unsigned int uS = sensor.ping();
        if (uS > 0) { sum += uS / 58.0; valid++; }
        safeDelay(30);
    }
    float avg = (valid > 0) ? (sum / valid) : 0.0;
    if (avg == 0.0) return MAX_DIST_CM;
    return applyLinearCalibration(avg * CORRECTION_FACTOR);
}

// "Olympic" median of 5 pings, calibrated: robust against echo spikes.
// A ping with no echo counts as MAX_DIST_CM.
float getDistanceMedian(NewPing& sensor) {
    int vals[5];
    for (int i = 0; i < 5; i++) {
        int v = sensor.ping_cm();
        vals[i] = (v == 0) ? MAX_DIST_CM : v;
        safeDelay(40);
    }
    for (int i = 0; i < 4; i++)
        for (int j = i + 1; j < 5; j++)
            if (vals[j] < vals[i]) { int t = vals[i]; vals[i] = vals[j]; vals[j] = t; }
    return applyLinearCalibration(vals[2] * CORRECTION_FACTOR);
}

float scanAt(int angle) {
    turret.write(angle);
    safeDelay(100);
    return getDistanceMedian(sonarFront);
}

// =============== MOTORS ===============
void moveForward()  { analogWrite(IN1_PIN, MOTOR_SPEED); analogWrite(IN2_PIN, 0); analogWrite(IN3_PIN, MOTOR_SPEED); analogWrite(IN4_PIN, 0); }
void moveBackward() { analogWrite(IN1_PIN, 0); analogWrite(IN2_PIN, MOTOR_SPEED); analogWrite(IN3_PIN, 0); analogWrite(IN4_PIN, MOTOR_SPEED); }
void turnLeft()     { analogWrite(IN1_PIN, MOTOR_SPEED); analogWrite(IN2_PIN, 0); analogWrite(IN3_PIN, 0); analogWrite(IN4_PIN, MOTOR_SPEED); }
void turnRight()    { analogWrite(IN1_PIN, 0); analogWrite(IN2_PIN, MOTOR_SPEED); analogWrite(IN3_PIN, MOTOR_SPEED); analogWrite(IN4_PIN, 0); }
void stopMotors()   { analogWrite(IN1_PIN, 0); analogWrite(IN2_PIN, 0); analogWrite(IN3_PIN, 0); analogWrite(IN4_PIN, 0); }

void autoForward()   { analogWrite(IN1_PIN, AUTO_SPEED_FORWARD); analogWrite(IN2_PIN, 0); analogWrite(IN3_PIN, AUTO_SPEED_FORWARD); analogWrite(IN4_PIN, 0); }
void autoBackward()  { analogWrite(IN1_PIN, 0); analogWrite(IN2_PIN, AUTO_SPEED_FORWARD); analogWrite(IN3_PIN, 0); analogWrite(IN4_PIN, AUTO_SPEED_FORWARD); }
void autoTurnLeft()  { analogWrite(IN1_PIN, AUTO_SPEED_TURN); analogWrite(IN2_PIN, 0); analogWrite(IN3_PIN, 0); analogWrite(IN4_PIN, AUTO_SPEED_TURN); }
void autoTurnRight() { analogWrite(IN1_PIN, 0); analogWrite(IN2_PIN, AUTO_SPEED_TURN); analogWrite(IN3_PIN, AUTO_SPEED_TURN); analogWrite(IN4_PIN, 0); }

// Command vocabulary shared with the Python bridge:
//   forward | backward | left | right | stop
void executeCommand(const String& action) {
    if (action == "forward")        { moveForward();  safeDelay(200); stopMotors(); }
    else if (action == "backward")  { moveBackward(); safeDelay(200); stopMotors(); }
    else if (action == "left")      { turnLeft();     safeDelay(200); stopMotors(); }
    else if (action == "right")     { turnRight();    safeDelay(200); stopMotors(); }
    else if (action == "stop")      { stopMotors(); }
}

// =============== MQTT ===============
void mqttCallback(char* topic, byte* payload, unsigned int length) {
    if (!modAI && !modAutonomAI) return;

    String msg;
    msg.reserve(length);
    for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
    msg.toLowerCase();

    String action = "", reason = "";
    DynamicJsonDocument doc(256);
    DeserializationError err = deserializeJson(doc, msg);
    if (!err) {
        const char* a = doc["action"] | "";
        const char* r = doc["reason"] | "";
        action = a;
        reason = r;
    } else {
        action = msg;                 // plain-text command fallback
    }
    action.toLowerCase();
    pendingAction = action;
    pendingReason = reason;
    if (waitingForCommand) waitingForCommand = false;
}

// AI Simple: two distances (front + back)
void scanAndSendSimple() {
    float front = getDistanceMeanCalibrated(sonarFront);
    safeDelay(60);                    // anti-crosstalk: let the first echo die out
    float back = getDistanceMeanCalibrated(sonarRear);
    String json = "{\"front\":" + String(front, 1) + ",\"back\":" + String(back, 1) + "}";
    mqtt.publish("robot/sensors", json.c_str());
    lastSensorData = json;
}

// AI 360: seven angles, 0 = right ... 90 = front ... 180 = left
void scanAndSendFull() {
    const int angles[] = {0, 30, 60, 90, 120, 150, 180};
    String json = "{\"scan\":[";
    for (int i = 0; i < 7; i++) {
        if (i > 0) json += ",";
        json += String(scanAt(angles[i]), 1);
    }
    json += "]}";
    mqtt.publish("robot/sensors", json.c_str());
    lastSensorData = json;
}

void reconnectMQTT() {
    while (!mqtt.connected()) {
        if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS)) {
            mqtt.subscribe("robot/command");
            // Announce the IP so the bridge can print it (Serial is unavailable)
            String ip = "{\"ip\":\"" + WiFi.localIP().toString() + "\"}";
            mqtt.publish("robot/status", ip.c_str(), true);
        } else {
            safeDelay(5000);
        }
    }
}

// =============== AUXILIARY WEB ROUTES ===============
void handleAiStatus() {
    String json = "{";
    json += "\"sensor\":" + lastSensorData + ",";
    json += "\"command\":\"" + lastAICommand + "\",";
    json += "\"reason\":\"" + lastAIReason + "\",";
    json += "\"waiting\":" + String(waitingForCommand ? "true" : "false");
    json += "}";
    server.send(200, "application/json", json);
}

// Sweep the turret 0..180 in 10 degree steps. The front sonar measures the
// direction u, the fixed rear sonar simultaneously measures u + 180, so one
// half-turn of the servo covers the full 360 degrees.
void handleScanMapData() {
    stopMotors();
    String json = "{\"scans\":[";
    bool first = true;
    for (int u = 0; u <= 180; u += 10) {
        turret.write(u); safeDelay(150);

        int dF = sonarFront.ping_cm();
        if (dF == 0) { safeDelay(40); dF = sonarFront.ping_cm(); }

        safeDelay(60);                // anti-crosstalk

        int dB = sonarRear.ping_cm();
        if (dB == 0) { safeDelay(40); dB = sonarRear.ping_cm(); }

        if (!first) json += ",";
        json += "{\"u\":" + String(u) + ",\"d\":" + String(dF) + "}";
        json += ",{\"u\":" + String(u + 180) + ",\"d\":" + String(dB) + "}";
        first = false;
    }
    json += "]}";
    turret.write(90);
    server.send(200, "application/json", json);
}

// =============== MAZE SOLVER CONTROLLER ===============
typedef maze::MazeSolver<MAZE_COLS, MAZE_ROWS> Solver;
static Solver solver;             // static: too large for the 4 KB stack on larger mazes

enum MazeRunState : uint8_t { MR_IDLE, MR_INIT, MR_EXPLORE, MR_SPEED, MR_DONE, MR_FAILED };
static MazeRunState mrState = MR_IDLE;
static String mazeMsg = "Idle";
static unsigned long mazeT0 = 0, tSearchMs = 0, tSpeedMs = 0;

static const char* mrStateName() {
    switch (mrState) {
        case MR_INIT:    return "INIT";
        case MR_EXPLORE: return "EXPLORE";
        case MR_SPEED:   return "SPEED RUN";
        case MR_DONE:    return "DONE";
        case MR_FAILED:  return "FAILED";
        default:         return "IDLE";
    }
}

// A run is aborted when the user pressed STOP, or when a new run was started
// from the web UI while an older tick was still waiting inside safeDelay().
static unsigned mazeGen = 0, tickGen = 0;
static bool mazeAborted() { return !modMaze || tickGen != mazeGen; }

// Open-loop motion primitives. No encoders: duration is the only measure,
// so TIME_* constants in config.h must be calibrated (web UI buttons).
static void turnQuarters(int8_t q) {
    if (q == 0) return;
    if (q == 1)       { autoTurnRight(); safeDelay(TIME_TURN_90_MS); }
    else if (q == -1) { autoTurnLeft();  safeDelay(TIME_TURN_90_MS); }
    else              { autoTurnRight(); safeDelay(TIME_TURN_180_MS); }
    stopMotors();
    safeDelay(SETTLE_MS);
}

static void driveCells(int n) {
    autoForward();
    safeDelay(n * TIME_CELL_MS);
    stopMotors();
    safeDelay(SETTLE_MS);
}

// Dead-reckoning reset against a wall: if a wall is ahead, the sonar tells
// how far the robot really is from the centre of the cell, so correct it
// with a short nudge (duration derived from the calibrated cell time).
static void nudgeToFrontTarget(float dFront) {
    if (dFront >= WALL_DETECT_CM) return;                   // no wall ahead: nothing to align to
    float err = dFront - FRONT_WALL_TARGET_CM;              // > 0: too far from the wall
    if (fabsf(err) < ALIGN_TOLERANCE_CM) return;
    float ms = fabsf(err) * (float)TIME_CELL_MS / CELL_CM;
    if (ms > ALIGN_MAX_NUDGE_MS) ms = ALIGN_MAX_NUDGE_MS;
    if (err > 0) autoForward(); else autoBackward();
    safeDelay((int)ms);
    stopMotors();
    safeDelay(SETTLE_MS);
}

// Front-only measurement used in already explored cells and during the speed run
static void alignToFrontWall() {
    turret.write(90);
    safeDelay(SERVO_SETTLE_MS / 2);
    nudgeToFrontTarget(getDistanceMedian(sonarFront));
}

// Scan the three open sides of the current cell (turret: 90 front, 0 right,
// 180 left) and hand the walls to the solver. In the start cell the fixed
// rear sonar also reports the rear wall.
static void senseCell(bool nudge, bool readBack) {
    turret.write(90); safeDelay(SERVO_SETTLE_MS);
    const float dF = getDistanceMedian(sonarFront);
    if (readBack) {
        safeDelay(60);                                       // anti-crosstalk
        const float dB = getDistanceMedian(sonarRear);
        if (mazeAborted()) return;
        solver.observeBack(dB < WALL_DETECT_CM);
    }
    turret.write(0);   safeDelay(SERVO_SETTLE_MS);
    const float dR = getDistanceMedian(sonarFront);
    turret.write(180); safeDelay(SERVO_SETTLE_MS);
    const float dL = getDistanceMedian(sonarFront);
    turret.write(90);
    if (mazeAborted()) return;
    solver.observe(dF < WALL_DETECT_CM, dL < WALL_DETECT_CM, dR < WALL_DETECT_CM);
    if (nudge) nudgeToFrontTarget(dF);
}

// Execute the planned fastest path. Consecutive forward moves are merged
// into ONE continuous drive (no stop/scan between cells), which is where
// most of the speed-run gain comes from.
static void runSpeedPath() {
    const uint16_t len = solver.pathLength();
    uint16_t i = 0;
    while (i < len && !mazeAborted()) {
        const maze::Cmd c = solver.pathCmd(i);
        if (c == maze::CMD_FORWARD) {
            int n = 0;
            while (i < len && solver.pathCmd(i) == maze::CMD_FORWARD && n < 250) { n++; i++; }
            driveCells(n);
            if (i < len) alignToFrontWall();                 // re-register against the wall before turning
        } else {
            turnQuarters(c == maze::CMD_LEFT ? -1 : (c == maze::CMD_RIGHT ? 1 : 2));
            i++;
        }
    }
}

static void mazeStart() {
    mazeGen++;
    solver.reset(MAZE_START_X, MAZE_START_Y, MAZE_START_HEADING);
    solver.setCosts(TIME_CELL_MS, TIME_TURN_90_MS, TIME_TURN_180_MS);
    solver.setFullRun(MAZE_FULL_RUN);
    if (MAZE_EXIT_KNOWN) solver.setKnownExit(MAZE_EXIT_X, MAZE_EXIT_Y, MAZE_EXIT_DIR);
    tSearchMs = tSpeedMs = 0;
    mazeMsg = "Scanning start cell";
    mrState = MR_INIT;
}

// One atomic step of the maze run (one cell move + scan). The web server and
// MQTT keep running inside safeDelay(), so the STOP button stays responsive.
static void mazeTick() {
    tickGen = mazeGen;
    switch (mrState) {
        case MR_INIT:
            mazeT0 = millis();
            senseCell(false, true);
            if (mazeAborted()) return;
            mazeMsg = MAZE_EXIT_KNOWN ? "Exploring toward the known exit" : "Searching for the exit";
            mrState = MR_EXPLORE;
            break;

        case MR_EXPLORE: {
            maze::Step st;
            const maze::Status s = solver.nextStep(st);
            if (s == maze::ST_MOVE) {
                turnQuarters(st.turn);
                if (mazeAborted()) { stopMotors(); return; }
                driveCells(1);
                if (mazeAborted()) { stopMotors(); return; }
                solver.commit(st);
                if (solver.isVisited(solver.x(), solver.y())) alignToFrontWall();   // known cell: no rescan
                else                                          senseCell(true, false);
                if (mazeAborted()) return;
                if (solver.exitFound() && !MAZE_EXIT_KNOWN && solver.phase() == maze::PH_SEARCH)
                    mazeMsg = "Exit found";
            } else if (s == maze::ST_READY) {
                tSearchMs = millis() - mazeT0;
                if (solver.planSpeedRun()) {
                    mazeMsg = MAZE_FULL_RUN ? "Map complete - speed run" : "Exit reached - driving out";
                    mrState = MR_SPEED;
                } else {
                    mazeMsg = "No route planned";
                    mrState = MR_FAILED;
                }
            } else {
                mazeMsg = (s == maze::ST_NO_EXIT) ? "No exit found - maze fully explored"
                                                  : "Planner stuck - check sensors and calibration";
                mrState = MR_FAILED;
                stopMotors();
            }
            break;
        }

        case MR_SPEED: {
            const unsigned long t = millis();
            runSpeedPath();
            tSpeedMs = millis() - t;
            stopMotors();
            if (mazeAborted()) return;
            mazeMsg = "Maze solved";
            mrState = MR_DONE;
            break;
        }

        default:
            break;                                           // IDLE / DONE / FAILED: wait for the user
    }
}

void handleMazeStatus() {
    String j;
    j.reserve(MAZE_COLS * MAZE_ROWS * 6 + 320);
    j  = "{\"state\":\"" + String(mrStateName()) + "\",\"msg\":\"" + mazeMsg + "\",";
    j += "\"phase\":" + String((int)solver.phase()) + ",";
    j += "\"x\":" + String(solver.x()) + ",\"y\":" + String(solver.y()) + ",\"h\":" + String(solver.heading()) + ",";
    j += "\"cols\":" + String(MAZE_COLS) + ",\"rows\":" + String(MAZE_ROWS) + ",";
    j += "\"visited\":" + String(solver.visitedCount()) + ",";
    j += "\"exit\":{\"found\":" + String(solver.exitFound() ? "true" : "false") +
         ",\"x\":" + String(solver.exitX()) + ",\"y\":" + String(solver.exitY()) +
         ",\"d\":" + String(solver.exitDir()) + "},";
    j += "\"tSearch\":" + String(tSearchMs) + ",\"tSpeed\":" + String(tSpeedMs) + ",\"cells\":[";
    for (int i = 0; i < MAZE_COLS * MAZE_ROWS; i++) {
        if (i) j += ",";
        int v = solver.wallBits(i) | (solver.knownBits(i) << 4) |
                ((solver.isVisited(i % MAZE_COLS, i / MAZE_COLS) ? 1 : 0) << 8);
        j += String(v);
    }
    j += "]}";
    server.send(200, "application/json", j);
}

// =============== WEB INTERFACE ===============
void renderPage() {
    String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<meta http-equiv='Cache-Control' content='no-cache, no-store, must-revalidate'>";
    html += "<meta http-equiv='Pragma' content='no-cache'>";
    html += "<meta http-equiv='Expires' content='0'>";
    html += "<style>body{font-family:sans-serif;text-align:center;background:#1e272e;color:white;margin:10px;}";
    html += ".btn{background:#485460;color:white;padding:12px;margin:5px;border:none;border-radius:6px;font-size:18px;}";
    html += ".btn-stop{background:#ff3f34;}.btn-spec{background:#3c40c6;}.btn-scan{background:#0be881;color:#1e272e;}";
    html += ".btn-auto{background:#ffa801;}.btn-ai{background:#9b59b6;}.btn-maze{background:#16a085;}</style></head><body>";
    html += "<h2>🤖 AI Explorer Pro</h2><p>IP: " + WiFi.localIP().toString() + "</p>";

    if (modAI) {
        html += "<div style='background:#8e44ad;padding:15px;border-radius:10px;margin-bottom:10px;'>";
        html += "<h3>AI SIMPLE MODE</h3>";
        html += "<p>Data: <b id='aiSensor'>-</b></p>";
        html += "<p>Command: <b id='aiCommand' style='color:#0f0;'>-</b></p>";
        html += "<p>Reason: <span id='aiReason' style='color:#ccc;'></span></p>";
        html += "<button class='btn btn-stop' onclick=\"location.href='/ai_off'\">STOP AI</button>";
        html += "</div>";
        html += "<script>function upd(){fetch('/ai_status').then(r=>r.json()).then(d=>{";
        html += "document.getElementById('aiSensor').innerText=JSON.stringify(d.sensor);";
        html += "document.getElementById('aiCommand').innerText=d.command;";
        html += "document.getElementById('aiReason').innerText=d.reason||'';});}";
        html += "upd();setInterval(upd,1000);</script>";
    } else if (modAutonomAI) {
        html += "<div style='background:#e67e22;padding:15px;border-radius:10px;margin-bottom:10px;'>";
        html += "<h3>AI 360° AUTONOMOUS MODE</h3>";
        html += "<p>Scan: <b id='aiSensor'>-</b></p>";
        html += "<p>Command: <b id='aiCommand' style='color:#0f0;'>-</b></p>";
        html += "<p>Reason: <span id='aiReason' style='color:#ccc;'></span></p>";
        html += "<p id='aiWaiting' style='color:#f39c12;'></p>";
        html += "<button class='btn btn-stop' onclick=\"location.href='/autonomous_ai_off'\">STOP AI 360°</button>";
        html += "</div>";
        html += "<script>function upd(){fetch('/ai_status').then(r=>r.json()).then(d=>{";
        html += "document.getElementById('aiSensor').innerText=JSON.stringify(d.sensor);";
        html += "document.getElementById('aiCommand').innerText=d.command;";
        html += "document.getElementById('aiReason').innerText=d.reason||'';";
        html += "document.getElementById('aiWaiting').innerText=d.waiting?'Waiting for AI answer...':'';});}";
        html += "upd();setInterval(upd,1000);</script>";
    } else if (modReactive) {
        html += "<div style='background:#c0392b;padding:15px;border-radius:10px;'>";
        html += "<h3>REACTIVE MODE (Stop &amp; Look)</h3><p>Own decisions, no map</p></div>";
        html += "<button class='btn btn-stop' onclick=\"location.href='/reactive_off'\">STOP REACTIVE</button>";
    } else if (modMaze) {
        html += "<div style='background:#16a085;padding:12px;border-radius:10px;margin-bottom:10px;'>";
        html += "<h3>MAZE SOLVER (flood fill)</h3>";
        html += "<p id='mzMsg' style='font-weight:bold;'>-</p>";
        html += "<canvas id='mzCanvas' width='300' height='300' style='background:#001;width:100%;max-width:300px;'></canvas>";
        html += "<p id='mzInfo' style='font-size:13px;color:#dff;'></p>";
        html += "<button class='btn btn-stop' onclick=\"location.href='/maze_off'\">STOP MAZE SOLVER</button>";
        html += "</div>";
        html += R"rawliteral(<script>
var cv=document.getElementById('mzCanvas'),cx=cv.getContext('2d');
var PH=['search','refine','return','ready','failed'];
function edge(px,py,cs,b,col,w){
  var s=[[px,py,px+cs,py],[px+cs,py,px+cs,py+cs],[px,py+cs,px+cs,py+cs],[px,py,px,py+cs]][b];
  cx.beginPath();cx.moveTo(s[0],s[1]);cx.lineTo(s[2],s[3]);cx.strokeStyle=col;cx.lineWidth=w;cx.stroke();
}
function draw(d){
  var cs=300/Math.max(d.cols,d.rows);cx.clearRect(0,0,300,300);
  for(var y=0;y<d.rows;y++)for(var x=0;x<d.cols;x++){
    var v=d.cells[y*d.cols+x],w=v&15,k=(v>>4)&15,vis=(v>>8)&1;
    var px=x*cs,py=(d.rows-1-y)*cs;
    if(vis){cx.fillStyle='#0a3a2a';cx.fillRect(px,py,cs,cs);}
    for(var b=0;b<4;b++){
      if(!(k&(1<<b)))edge(px,py,cs,b,'#333',1);
      else if(w&(1<<b))edge(px,py,cs,b,'#2ecc71',3);
    }
  }
  if(d.exit.found)edge(d.exit.x*cs,(d.rows-1-d.exit.y)*cs,cs,d.exit.d,'#e74c3c',4);
  var rx=(d.x+0.5)*cs,ry=(d.rows-1-d.y+0.5)*cs,hx=[0,1,0,-1][d.h],hy=[-1,0,1,0][d.h];
  cx.fillStyle='#f1c40f';cx.beginPath();cx.arc(rx,ry,cs*0.22,0,6.3);cx.fill();
  cx.strokeStyle='#f1c40f';cx.lineWidth=3;cx.beginPath();cx.moveTo(rx,ry);cx.lineTo(rx+hx*cs*0.4,ry+hy*cs*0.4);cx.stroke();
}
function upd(){fetch('/maze_status').then(r=>r.json()).then(d=>{
  document.getElementById('mzMsg').innerText=d.state+' - '+d.msg;
  document.getElementById('mzInfo').innerText='phase: '+PH[d.phase]+' | cells visited: '+d.visited+'/'+(d.cols*d.rows)+
    ' | search: '+(d.tSearch/1000).toFixed(1)+' s | speed run: '+(d.tSpeed/1000).toFixed(1)+' s';
  draw(d);});}
upd();setInterval(upd,1000);
</script>)rawliteral";
    } else {
        html += "<div style='display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px;max-width:250px;margin:20px auto;'>";
        html += "<div></div><button class='btn' onclick=\"location.href='/forward'\">↑</button><div></div>";
        html += "<button class='btn' onclick=\"location.href='/left'\">←</button>";
        html += "<button class='btn btn-stop' onclick=\"location.href='/stop'\">◼</button>";
        html += "<button class='btn' onclick=\"location.href='/right'\">→</button>";
        html += "<div></div><button class='btn' onclick=\"location.href='/backward'\">↓</button><div></div>";
        html += "</div>";
        html += "<button class='btn btn-spec' onclick=\"location.href='/calibrate'\">CALIBRATE</button> ";
        html += "<button class='btn btn-scan' onclick=\"location.href='/mapping'\">MAPPING</button><br><br>";
        html += "<button class='btn btn-maze' onclick=\"location.href='/maze_on'\">MAZE SOLVER (flood fill)</button><br>";
        html += "<button class='btn btn-auto' onclick=\"location.href='/reactive_on'\">REACTIVE MODE</button><br>";
        html += "<button class='btn btn-ai' onclick=\"location.href='/ai_on'\">AI SIMPLE</button><br>";
        html += "<button class='btn' style='background:#e67e22;' onclick=\"location.href='/autonomous_ai_on'\">AI 360° AUTONOMOUS</button><br><br>";
        html += "<p style='font-size:13px;color:#aaa;'>Motion calibration (maze solver)</p>";
        html += "<button class='btn' style='font-size:14px;' onclick=\"location.href='/cal_cell'\">1 CELL</button>";
        html += "<button class='btn' style='font-size:14px;' onclick=\"location.href='/cal_turn90'\">TURN 90°</button>";
        html += "<button class='btn' style='font-size:14px;' onclick=\"location.href='/cal_turn180'\">TURN 180°</button>";
    }

    html += "<div class='box'>" + radarData + "</div>";
    html += "</body></html>";
    server.send(200, "text/html", html);
}

// --- CALIBRATION: read both sensors from the neutral turret position ---
void runCalibration() {
    turret.write(90); safeDelay(400);
    float dFront = getDistanceMeanCalibrated(sonarFront);

    safeDelay(60);                    // anti-crosstalk
    float dRear = getDistanceMeanCalibrated(sonarRear);

    radarData  = "<div style='background:#2c3e50; padding:15px; border-left:5px solid #f1c40f; border-radius:4px;'>";
    radarData += "<b style='color:#f1c40f;'>SENSOR CALIBRATION:</b><br><br>";
    radarData += "Front sensor: <b style='font-size:20px; color:white;'>" + String(dFront, 2) + " cm</b><br><br>";
    radarData += "Rear sensor: <b style='font-size:20px; color:white;'>"  + String(dRear, 2)  + " cm</b></div>";
}

// --- MAPPING PAGE: scan, polar -> Cartesian, snap-to-wall, canvas ---
void renderMappingPage() {
    radarData = R"rawliteral(
    <div style='background:#000; padding:10px; border-radius:10px; border: 2px solid #34495e;'>
        <h4 style='color:#2ecc71; margin-top:0;'>GLOBAL 360° MAP</h4>
        <div style="display:grid; grid-template-columns: repeat(3, 1fr); gap: 5px; margin-bottom: 10px;">
            <button onclick="startScanMap('TL')" style="background:#020; color:#0f0; border:1px solid #0f0; border-radius:3px; padding:5px;">TL</button>
            <button onclick="startScanMap('C')" style="background:#040; color:#0f0; border:1px solid #0f0; border-radius:3px; padding:5px;">Center</button>
            <button onclick="startScanMap('TR')" style="background:#020; color:#0f0; border:1px solid #0f0; border-radius:3px; padding:5px;">TR</button>
            <button onclick="startScanMap('BL')" style="background:#020; color:#0f0; border:1px solid #0f0; border-radius:3px; padding:5px;">BL</button>
            <button onclick="clearMap()" style="background:#400; color:#fff; border:1px solid #f00; border-radius:3px; padding:5px;">Clear</button>
            <button onclick="startScanMap('BR')" style="background:#020; color:#0f0; border:1px solid #0f0; border-radius:3px; padding:5px;">BR</button>
        </div>
        <div style="position:relative; width:100%; max-width:300px; margin:auto;">
            <canvas id='mapCanvas' width='300' height='300' style='background:#001; border:1px solid #020; width:100%;'></canvas>
        </div>
        <div id='map-info' style='color:#0a0; font-size:11px; margin-top:5px; min-height:20px;'>Pick a start position.</div>
    </div>
    <script>
        var canvas = document.getElementById('mapCanvas');
        var ctx = canvas.getContext('2d');
        var center_px = 150;
        var scale = 2.8;                       // pixels per cm
        var globalPoints = [];
        var robotPositions = {                 // robot start position (cm) relative to the maze centre
            'C':  {x: 0,   y: 0},
            'TL': {x: -15, y: -15},
            'TR': {x: 15,  y: -15},
            'BL': {x: -15, y: 15},
            'BR': {x: 15,  y: 15}
        };

        function drawMap() {
            ctx.clearRect(0, 0, canvas.width, canvas.height);
            ctx.strokeStyle = '#0f0'; ctx.setLineDash([5, 5]); ctx.lineWidth = 1;
            var boxW = 62 * scale; var boxH = 68 * scale;      // maze size: 62 x 68 cm
            var boxX = center_px - boxW/2;
            var boxY = center_px - boxH/2;
            ctx.strokeRect(boxX, boxY, boxW, boxH);
            ctx.setLineDash([]);
            ctx.fillStyle = '#444';
            Object.values(robotPositions).forEach(pos => {
                ctx.fillRect(center_px + (pos.x * scale) - 2, center_px + (pos.y * scale) - 2, 4, 4);
            });
            ctx.fillStyle = '#f00';
            ctx.fillRect(center_px - 3, center_px - 3, 6, 6);
            var exitFound = false;
            if(globalPoints.length > 0) {
                globalPoints.forEach((p) => {
                    var px = center_px + (p.x * scale);
                    var py = center_px + (p.y * scale);
                    ctx.fillStyle = '#0f0';
                    ctx.beginPath(); ctx.arc(px, py, 2.5, 0, 2*Math.PI); ctx.fill();
                    if(p.exit) exitFound = true;
                });
            }
            if(exitFound) document.getElementById('map-info').innerHTML = "<span style='color:#f00; font-weight:bold;'>Exit detected</span>";
        }

        window.clearMap = function() {
            globalPoints = [];
            drawMap();
            document.getElementById('map-info').innerText = "Map cleared.";
        };

        window.startScanMap = function(positionId) {
            document.getElementById('map-info').innerText = "Scanning from position " + positionId + "...";
            fetch('/scan_map_data').then(r => r.json()).then(data => {
                var validScans = data.scans.filter(p => p.d > 0);
                var offset = robotPositions[positionId];
                var leftLimit = -31; var rightLimit = 31;      // known maze walls (cm)
                var topLimit = -34;  var bottomLimit = 34;
                var snapThreshold = 12;                        // snap-to-wall tolerance (cm)
                validScans.forEach((p) => {
                    var rad = (p.u - 90) * Math.PI / 180;      // polar -> Cartesian, 90 deg = forward = up
                    var localX = p.d * Math.cos(rad);
                    var localY = p.d * Math.sin(rad);
                    var globalX = localX + offset.x;
                    var globalY = localY + offset.y;
                    var dLeft   = Math.abs(globalX - leftLimit);
                    var dRight  = Math.abs(globalX - rightLimit);
                    var dTop    = Math.abs(globalY - topLimit);
                    var dBottom = Math.abs(globalY - bottomLimit);
                    var minDist = Math.min(dLeft, dRight, dTop, dBottom);
                    var isExit  = false;                       // very far or outside the box: an opening
                    if (p.d > 80 || globalX < leftLimit - snapThreshold || globalX > rightLimit + snapThreshold ||
                        globalY < topLimit - snapThreshold || globalY > bottomLimit + snapThreshold) {
                        isExit = true;
                    }
                    if (!isExit && minDist <= snapThreshold) {  // snap the point onto the nearest wall
                        if (minDist === dLeft)        globalX = leftLimit;
                        else if (minDist === dRight)  globalX = rightLimit;
                        else if (minDist === dTop)    globalY = topLimit;
                        else if (minDist === dBottom) globalY = bottomLimit;
                    }
                    globalPoints.push({x: globalX, y: globalY, exit: isExit});
                });
                document.getElementById('map-info').innerText = "Map updated (" + validScans.length + " points).";
                drawMap();
            });
        };
        drawMap();
    </script>
    )rawliteral";
}

// =============== REACTIVE MODE ("Stop & Look") ===============
// Baseline algorithm without any map: stop, look, decide, move. Kept for
// comparison with the maze solver.
void recordMove(int m) {
    for (int i = 3; i >= 1; i--) moveHistory[i] = moveHistory[i - 1];
    moveHistory[0] = m;
}

// Detects an A-B-A-B turning oscillation (e.g. left-right-left-right in a
// narrow corner) and breaks it with a forced left turn.
void breakTurnLoop() {
    if (moveHistory[0] == moveHistory[2] && moveHistory[1] == moveHistory[3] &&
        moveHistory[1] >= 2 && moveHistory[0] >= 2) {
        autoTurnLeft();
        safeDelay(300);
        stopMotors();
    }
}

void reactiveStep() {
    int randVal = random(50, 100);
    stopMotors();

    float distFront = getDistanceMedian(sonarFront);
    safeDelay(60);                                   // anti-crosstalk
    float distRear = getDistanceMedian(sonarRear);

    if (distFront < REACTIVE_FRONT_STOP_CM) {
        safeDelay(200);

        turret.write(135); safeDelay(300);           // look right
        float dRight = getDistanceMedian(sonarFront);

        turret.write(45);  safeDelay(300);           // look left
        float dLeft = getDistanceMedian(sonarFront);

        turret.write(90);  safeDelay(200);

        if (dRight < REACTIVE_SIDE_BLOCK_CM && dLeft < REACTIVE_SIDE_BLOCK_CM) {
            // Dead end. Only reverse if the rear sensor says it is free.
            if (distRear > REACTIVE_SIDE_BLOCK_CM) {
                autoBackward();
                safeDelay(200 + (REACTIVE_FRONT_STOP_CM - distFront) * 10);
            } else {
                autoTurnRight();                     // blocked behind as well: spin around
                safeDelay(600);
            }
            stopMotors();
            safeDelay(100);
            reactiveOk = 0;
            recordMove(0);
        } else if (dRight >= dLeft) {
            autoTurnRight(); safeDelay(50 + randVal); recordMove(2);
        } else {
            autoTurnLeft();  safeDelay(50 + randVal); recordMove(3);
        }
    } else {
        if (reactiveOk == 1) {
            autoForward(); safeDelay(100); recordMove(1);
        }
    }

    reactiveOk = 1;
    randomSeed((int)distFront);                      // entropy from the sensor
    breakTurnLoop();
    safeDelay(30);
}

// =============== SETUP ===============
static void setModes(bool reactive, bool ai, bool autonomAI, bool mazeMode) {
    modReactive = reactive; modAI = ai; modAutonomAI = autonomAI; modMaze = mazeMode;
    waitingForCommand = false; pendingAction = ""; lastAICommand = "-";
    stopMotors();
}

void setup() {
    // NOTE: Serial.begin() is intentionally missing: GPIO3 (RX) is the rear sonar echo pin.
    pinMode(3, INPUT);

    pinMode(ENABLE_PIN, OUTPUT); pinMode(IN1_PIN, OUTPUT); pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT); pinMode(IN4_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, HIGH);

    turret.attach(SERVO_PIN, 470, 2400);
    turret.write(90);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    while (WiFi.status() != WL_CONNECTED) { safeDelay(500); }

    mqtt.setServer(MQTT_HOST, MQTT_PORT);
    mqtt.setCallback(mqttCallback);

    // Web routes
    server.on("/", renderPage);
    server.on("/forward",   [](){ moveForward();  renderPage(); });
    server.on("/backward",  [](){ moveBackward(); renderPage(); });
    server.on("/left",      [](){ turnLeft();     renderPage(); });
    server.on("/right",     [](){ turnRight();    renderPage(); });
    server.on("/stop",      [](){ stopMotors();   renderPage(); });
    server.on("/calibrate", [](){ stopMotors(); runCalibration();     renderPage(); });
    server.on("/mapping",   [](){ stopMotors(); renderMappingPage();  renderPage(); });
    server.on("/scan_map_data", handleScanMapData);

    server.on("/reactive_on",  [](){ setModes(true, false, false, false);  renderPage(); });
    server.on("/reactive_off", [](){ modReactive = false; stopMotors();    renderPage(); });
    server.on("/ai_on",        [](){ setModes(false, true, false, false);  renderPage(); });
    server.on("/ai_off",       [](){ modAI = false; stopMotors();          renderPage(); });
    server.on("/autonomous_ai_on",  [](){ setModes(false, false, true, false); renderPage(); });
    server.on("/autonomous_ai_off", [](){ modAutonomAI = false; stopMotors();  renderPage(); });
    server.on("/ai_status", handleAiStatus);

    server.on("/maze_on",  [](){ setModes(false, false, false, true); mazeStart(); renderPage(); });
    server.on("/maze_off", [](){ modMaze = false; mrState = MR_IDLE; mazeMsg = "Stopped"; stopMotors(); renderPage(); });
    server.on("/maze_status", handleMazeStatus);

    // One-shot motion primitives for tuning TIME_CELL_MS / TIME_TURN_*_MS
    server.on("/cal_cell",    [](){ stopMotors(); pendingCalibration = 1; renderPage(); });
    server.on("/cal_turn90",  [](){ stopMotors(); pendingCalibration = 2; renderPage(); });
    server.on("/cal_turn180", [](){ stopMotors(); pendingCalibration = 3; renderPage(); });

    server.begin();
}

// =============== LOOP ===============
void loop() {
    if (!mqtt.connected()) reconnectMQTT();
    mqtt.loop();
    server.handleClient();

    if (pendingCalibration) {
        const int what = pendingCalibration;
        pendingCalibration = 0;
        if (what == 1)      driveCells(1);
        else if (what == 2) turnQuarters(1);
        else                turnQuarters(2);
    }

    // Execute a command that arrived from the AI bridge
    if (pendingAction.length() > 0 && (modAI || modAutonomAI)) {
        executeCommand(pendingAction);
        lastAICommand = pendingAction;
        lastAIReason  = pendingReason;
        pendingAction = "";
        pendingReason = "";
        waitingForCommand = false;
    }

    if (modAI) {
        if (!waitingForCommand && pendingAction.length() == 0) {
            scanAndSendSimple();
            lastAICommand = "-";
            waitingForCommand = true;
            commandTimeout = millis();
        }
        if (waitingForCommand && (millis() - commandTimeout > COMMAND_TIMEOUT)) {
            executeCommand("stop");
            lastAICommand = "stop";
            lastAIReason  = "timeout";
            waitingForCommand = false;
        }
    }
    else if (modAutonomAI) {
        if (!waitingForCommand && pendingAction.length() == 0) {
            scanAndSendFull();
            lastAICommand = "-";
            waitingForCommand = true;
            commandTimeout = millis();
        }
        if (waitingForCommand && (millis() - commandTimeout > COMMAND_TIMEOUT)) {
            executeCommand("stop");
            lastAICommand = "stop";
            lastAIReason  = "timeout";
            waitingForCommand = false;
        }
    }
    else if (modMaze) {
        mazeTick();
    }
    else if (modReactive) {
        reactiveStep();
    }
}
