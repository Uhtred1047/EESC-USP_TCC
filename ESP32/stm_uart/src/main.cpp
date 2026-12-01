#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ---------- Wi-Fi (Access Point para o celular) ----------
// Conecte o celular nessa rede e abra http://192.168.4.1
const char *AP_SSID = "Drone-TCC";
const char *AP_PASS = "drone1234";  // minimo 8 caracteres

// ---------- UART com o STM ----------
// PC10 (TX do STM) -> IO9 (RX do ESP) | IO10 (TX do ESP) -> PC11 (RX do STM)
constexpr int STM_RX_PIN = 9;
constexpr int STM_TX_PIN = 10;
constexpr uint32_t STM_BAUD = 115200;  // 8N1

// ---------- LED de conexao com o celular (ativo em nivel alto) ----------
// apagado = nenhum celular no Wi-Fi | piscando = conectado, pagina parada
// aceso = pagina ativa (comandos chegando)
constexpr int LED_PIN = 2;
constexpr uint32_t LED_BLINK_MS = 500;

constexpr uint32_t TX_PERIOD_MS = 20;     // manda o quadro ao STM a 50 Hz
constexpr uint32_t WEB_TIMEOUT_MS = 1000; // celular sumiu -> desliga

// ---------- Quadro ESP -> STM (8 bytes, sempre igual) ----------
// [0xAA] [flags] [potencia] [pitch] [roll] [yaw] [checksum] [0x55]
//   flags    : bit0 = ligado, bit1 = zerar PID (demais bits reservados, sempre 0)
//   potencia : 0..255
//   pitch/roll/yaw : 0..255, 128 = centro
//   checksum : soma (8 bits) dos bytes 1 a 5 (flags..yaw)
constexpr uint8_t FRAME_START = 0xAA;
constexpr uint8_t FRAME_END = 0x55;
constexpr uint8_t FRAME_LEN = 8;
constexpr uint8_t FLAG_ON = 0x01;
constexpr uint8_t FLAG_PID_RESET = 0x02;
constexpr uint32_t PID_RESET_MS = 100;    // manda o bit de zerar PID por 100 ms (5 quadros)
constexpr uint8_t ARM_MAX_POWER = 10;     // so liga com potencia baixa

// ---------- Quadro STM -> ESP (24 bytes, a cada 50 ms) ----------
// [0xAA] [life] [bat_L] [bat_H] [sp_roll L/H] [sp_pitch L/H] [sp_yaw L/H]
//        [out_roll L/H] [out_pitch L/H] [out_yaw L/H] [ang_roll L/H] [ang_pitch L/H] [ang_yaw L/H]
//        [checksum] [0x55]
//   life     : contador do loop do STM (muda sempre que o STM esta rodando)
//   bateria  : centesimos de volt (1185 = 11,85 V)
//   sp_*     : pid_*_setpoint x 10 (graus/s), int16
//   out_*    : pid_output_* x 10, int16
//   ang_*    : angulo atual x 10 (graus), int16 (yaw = gyro integrado, zera ao armar)
//   checksum : soma (8 bits) dos bytes 1 a 21 (life..ang_yaw_H)
constexpr uint8_t STM_FRAME_LEN = 24;
constexpr uint32_t STM_TIMEOUT_MS = 1000; // STM parou de mandar -> bateria "--"

struct Command {
  bool on = false;
  uint8_t power = 0;
  uint8_t pitch = 128;
  uint8_t roll = 128;
  uint8_t yaw = 128;
};

HardwareSerial StmSerial(1);  // nao use o nome UART1 (conflita com o ESP-IDF)
WebServer server(80);

Command cmd;
float vbat = NAN;             // preenchido pelo quadro do STM (NAN = sem dado)
float pid[9] = {0};           // setpoint roll/pitch/yaw, saida roll/pitch/yaw, angulo roll/pitch/yaw
uint8_t stmLife = 0;
uint8_t stmBuf[STM_FRAME_LEN];
uint8_t stmIdx = 0;
uint32_t lastStmMs = 0;
uint32_t lastWebMs = 0, lastTxMs = 0, lastPrintMs = 0, lastLedMs = 0;
uint32_t pidResetMs = 0;      // millis() do ultimo pedido de zerar PID (0 = nenhum)

const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="pt-BR"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>Drone TCC</title>
<style>
  html, body { height: 100%; margin: 0; overflow: hidden; }
  body { font-family: sans-serif; background: #111; color: #eee; display: flex; align-items: center;
         justify-content: space-around; touch-action: none; user-select: none; -webkit-user-select: none;
         -webkit-touch-callout: none; }
  .side { display: flex; flex-direction: column; align-items: center; }
  .pad { position: relative; width: min(38vw, 72vh); height: min(38vw, 72vh); background: #1c1c1c;
         border: 2px solid #444; border-radius: 18px; touch-action: none; }
  .pad::before, .pad::after { content: ''; position: absolute; background: #333; }
  .pad::before { left: 50%; top: 8%; bottom: 8%; width: 2px; margin-left: -1px; }
  .pad::after  { top: 50%; left: 8%; right: 8%; height: 2px; margin-top: -1px; }
  .knob { position: absolute; width: 30%; height: 30%; border-radius: 50%; transform: translate(-50%, -50%);
          background: radial-gradient(circle at 35% 35%, #888, #333); border: 2px solid #999;
          pointer-events: none; z-index: 1; }
  .knob.act { border-color: #2d4; box-shadow: 0 0 14px #2d4; }
  .lbl { margin-top: 6px; font-size: .9em; color: #aaa; font-family: monospace; }
  .mid { display: flex; flex-direction: column; align-items: center; gap: 10px; width: 18vw; text-align: center; }
  .led { width: 18px; height: 18px; border-radius: 50%; background: #555; display: inline-block;
         vertical-align: middle; margin-right: 6px; }
  .led.off { background: #d33; box-shadow: 0 0 10px #d33; }
  .led.on  { background: #2d4; box-shadow: 0 0 10px #2d4; }
  .bat { font-size: 1.3em; font-weight: bold; }
  button { width: 100%; padding: 14px 0; font-size: 1.1em; font-weight: bold; border: 0; border-radius: 10px;
           background: #2d4; color: #111; }
  button.stop { background: #d33; color: #fff; }
  #fs { background: #333; color: #ccc; font-size: .85em; padding: 8px 0; }
  button.aux { background: #fa0; color: #111; font-size: .9em; padding: 10px 0; }
  #msg { color: #fa0; min-height: 2.4em; font-size: .85em; }
  #pid { font-family: monospace; font-size: .75em; border-collapse: collapse; }
  #pid td, #pid th { padding: 1px 4px; text-align: right; }
  #pid th { color: #888; font-weight: normal; }
  #rot { display: none; position: fixed; inset: 0; background: #111; z-index: 9; align-items: center;
         justify-content: center; font-size: 1.4em; text-align: center; padding: 20px; }
  @media (orientation: portrait) { #rot { display: flex; } }
</style></head><body>
<div class="side">
  <div id="ls" class="pad"><div class="knob"></div></div>
  <div id="lv" class="lbl"></div>
</div>
<div class="mid">
  <div><span id="led" class="led"></span><span id="st">Sem conexao</span></div>
  <div class="bat">&#128267; <span id="vbat">--</span> V</div>
  <table id="pid">
    <tr><th></th><th>ANG</th><th>SP</th><th>OUT</th></tr>
    <tr><th>R</th><td id="p6">--</td><td id="p0">--</td><td id="p3">--</td></tr>
    <tr><th>P</th><td id="p7">--</td><td id="p1">--</td><td id="p4">--</td></tr>
    <tr><th>Y</th><td id="p8">--</td><td id="p2">--</td><td id="p5">--</td></tr>
  </table>
  <button id="btn">LIGAR</button>
  <button id="rst" class="aux">ZERAR PID</button>
  <div id="msg"></div>
  <button id="fs">Tela cheia</button>
</div>
<div class="side">
  <div id="rs" class="pad"><div class="knob"></div></div>
  <div id="rv" class="lbl"></div>
</div>
<div id="rot">&#128260; Gire o celular para a horizontal</div>
<script>
const $ = id => document.getElementById(id);
let want = 0;

// Stick virtual: x e y de -1 a 1 (y = +1 embaixo). Cada stick segue o seu proprio dedo
// (pointerId), entao os dois funcionam ao mesmo tempo. O movimento e relativo ao ponto
// onde o dedo encostou: tocar no pad nao faz o stick "pular".
// holdY = true: o eixo Y nao volta ao centro ao soltar (throttle)
function stick(id, holdY) {
  const el = $(id), knob = el.querySelector('.knob');
  const s = { x: 0, y: holdY ? 1 : 0, id: null, sx: 0, sy: 0, x0: 0, y0: 0 };
  const lim = v => v < -1 ? -1 : (v > 1 ? 1 : v);
  const draw = () => { knob.style.left = (50 + s.x * 35) + '%'; knob.style.top = (50 + s.y * 35) + '%'; };
  el.addEventListener('pointerdown', e => {
    if (s.id !== null) return;
    s.id = e.pointerId; el.setPointerCapture(e.pointerId);
    s.sx = e.clientX; s.sy = e.clientY; s.x0 = s.x; s.y0 = s.y;
    knob.classList.add('act');
  });
  el.addEventListener('pointermove', e => {
    if (e.pointerId !== s.id) return;
    const k = el.clientWidth * 0.35;
    s.x = lim(s.x0 + (e.clientX - s.sx) / k);
    s.y = lim(s.y0 + (e.clientY - s.sy) / k);
    draw();
  });
  const up = e => {
    if (e.pointerId !== s.id) return;
    s.id = null; s.x = 0; if (!holdY) s.y = 0;
    knob.classList.remove('act'); draw();
  };
  el.addEventListener('pointerup', up);
  el.addEventListener('pointercancel', up);
  draw();
  return s;
}

const L = stick('ls', true);   // esquerdo: potencia (Y) + yaw (X)
const R = stick('rs', false);  // direito: pitch (Y) + roll (X)
const b = v => Math.max(0, Math.min(255, Math.round(v)));

// Stick para baixo = puxar = nariz para cima = pitch > 128
function values() {
  return { t: b((1 - L.y) / 2 * 255), y: b(128 + L.x * 127), p: b(128 + R.y * 127), r: b(128 + R.x * 127) };
}

$('btn').onclick = () => { want = want ? 0 : 1; $('msg').textContent = ''; };
let rst = 0;
$('rst').onclick = () => { rst = 1; };

if (document.documentElement.requestFullscreen) {
  $('fs').onclick = async () => {
    try {
      await document.documentElement.requestFullscreen();
      await screen.orientation.lock('landscape');
    } catch (e) {}
  };
} else {
  $('fs').style.display = 'none';
}

function show(ok, on, vbat, pid) {
  $('led').className = 'led' + (ok ? (on ? ' on' : ' off') : '');
  $('st').textContent = ok ? (on ? 'Ligado' : 'Desligado') : 'Sem conexao';
  $('btn').textContent = on ? 'DESLIGAR' : 'LIGAR';
  $('btn').className = on ? 'stop' : '';
  $('vbat').textContent = (vbat === null || vbat === undefined) ? '--' : vbat.toFixed(2);
  for (let i = 0; i < 9; i++) $('p' + i).textContent = pid ? pid[i].toFixed(1) : '--';
}

async function tick() {
  const v = values();
  $('lv').textContent = 'Pot ' + v.t + '  Yaw ' + v.y;
  $('rv').textContent = 'Pitch ' + v.p + '  Roll ' + v.r;
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 500);
  try {
    const q = 'on=' + want + '&t=' + v.t + '&p=' + v.p + '&r=' + v.r + '&y=' + v.y + '&z=' + rst;
    const res = await fetch('/cmd?' + q, { cache: 'no-store', signal: ctrl.signal });
    const d = await res.json();
    rst = 0;
    if (want && !d.on) { want = 0; $('msg').textContent = 'Abaixe a potencia para ligar'; }
    show(true, d.on, d.vbat, d.pid);
  } catch (e) {
    show(false, 0, null, null);
  }
  clearTimeout(timer);
  setTimeout(tick, 50);
}
tick();
</script></body></html>)rawliteral";

static uint8_t argByte(const char *name, uint8_t def) {
  if (!server.hasArg(name)) return def;
  long v = server.arg(name).toInt();
  return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

// Chamado pela pagina a cada ~100 ms: recebe os comandos e devolve o status
void handleCmd() {
  bool wantOn = argByte("on", 0) != 0;
  cmd.power = argByte("t", 0);
  cmd.pitch = argByte("p", 128);
  cmd.roll = argByte("r", 128);
  cmd.yaw = argByte("y", 128);

  if (wantOn && !cmd.on && cmd.power > ARM_MAX_POWER) wantOn = false;
  cmd.on = wantOn;
  lastWebMs = millis();
  if (argByte("z", 0)) pidResetMs = lastWebMs ? lastWebMs : 1;

  char json[256];
  if (isnan(vbat)) {
    snprintf(json, sizeof(json), "{\"on\":%d,\"vbat\":null,\"pid\":null}", cmd.on);
  } else {
    snprintf(json, sizeof(json),
             "{\"on\":%d,\"vbat\":%.2f,\"pid\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
             cmd.on, vbat, pid[0], pid[1], pid[2], pid[3], pid[4], pid[5], pid[6], pid[7], pid[8]);
  }
  server.send(200, "application/json", json);
}

void sendFrame() {
  uint8_t f[FRAME_LEN];
  f[0] = FRAME_START;
  f[1] = cmd.on ? FLAG_ON : 0;
  if (pidResetMs != 0) {
    if (millis() - pidResetMs <= PID_RESET_MS) f[1] |= FLAG_PID_RESET;
    else pidResetMs = 0;
  }
  f[2] = cmd.power;
  f[3] = cmd.pitch;
  f[4] = cmd.roll;
  f[5] = cmd.yaw;
  f[6] = (uint8_t)(f[1] + f[2] + f[3] + f[4] + f[5]);
  f[7] = FRAME_END;
  StmSerial.write(f, FRAME_LEN);
}

// Le os bytes do STM e monta o quadro (mesma logica do HAL_UART_RxCpltCallback do STM)
void readStm() {
  while (StmSerial.available()) {
    uint8_t b = StmSerial.read();
    if (stmIdx == 0 && b != FRAME_START) continue;
    stmBuf[stmIdx++] = b;
    if (stmIdx < STM_FRAME_LEN) continue;

    stmIdx = 0;
    uint8_t checksum = 0;
    for (int i = 1; i <= 21; i++) checksum += stmBuf[i];
    if (stmBuf[23] == FRAME_END && stmBuf[22] == checksum) {
      stmLife = stmBuf[1];
      vbat = (stmBuf[2] | (stmBuf[3] << 8)) / 100.0f;
      for (int i = 0; i < 9; i++) pid[i] = (int16_t)(stmBuf[4 + 2 * i] | (stmBuf[5 + 2 * i] << 8)) / 10.0f;
      lastStmMs = millis();
    }
  }
}

void setup() {
  Serial.begin(115200);  // CP2102 -> PC (debug)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  StmSerial.begin(STM_BAUD, SERIAL_8N1, STM_RX_PIN, STM_TX_PIN);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);  // menor latencia

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.begin();

  Serial.printf("\n[ESP] AP \"%s\" pronto. Abra http://%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  readStm();

  uint32_t now = millis();

  if (lastStmMs != 0 && now - lastStmMs > STM_TIMEOUT_MS) vbat = NAN;  // STM parou de responder

  // Failsafe: pagina parou de responder -> desliga e zera os comandos
  bool webActive = lastWebMs != 0 && now - lastWebMs <= WEB_TIMEOUT_MS;
  if (!webActive) cmd = Command();

  if (now - lastLedMs >= 50) {
    lastLedMs = now;
    if (webActive) digitalWrite(LED_PIN, HIGH);
    else if (WiFi.softAPgetStationNum() > 0) digitalWrite(LED_PIN, (now / LED_BLINK_MS) % 2);
    else digitalWrite(LED_PIN, LOW);
  }

  if (now - lastTxMs >= TX_PERIOD_MS) {
    lastTxMs = now;
    sendFrame();
  }

  if (now - lastPrintMs >= 1000) {
    lastPrintMs = now;
    Serial.printf("[ESP] celulares=%d | on=%d pot=%u pitch=%u roll=%u yaw=%u | stm life=%u vbat=%.2f\n",
                  WiFi.softAPgetStationNum(), cmd.on, cmd.power, cmd.pitch, cmd.roll, cmd.yaw,
                  stmLife, vbat);
  }
}
