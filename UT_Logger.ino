/*
  UT Логгер — барометрический логгер максимальной высоты
  ESP-01 (ESP8266) + BMP280 (I2C: SDA=GPIO0, SCL=GPIO2)

  Библиотеки (Менеджер библиотек / ZIP):
    - ESPAsyncWebServer + ESPAsyncTCP (версия для ESP8266)
    - Adafruit BMP280 Library (+ Adafruit BusIO, Adafruit Unified Sensor)
  Плата: Generic ESP8266 Module, Flash Mode: DOUT,
         Flash Size: 1MB (FS:64KB ...)  (для 512KB — "512KB (FS:64KB ...)")
  Файловая система: LittleFS (нужен раздел FS, см. Flash Size).

  Как это работает:
    - Точка доступа "LOGGER-NN" без пароля, IP 192.168.4.1, DNS-перехват (captive portal)
      + mDNS logger.local.
    - Данные (серийный номер, 30 полётов, активный полёт, нулевое давление)
      лежат в одном файле с CRC. Запись: во временный файл -> атомарное
      переименование (LittleFS сам устойчив к потере питания и разносит износ).
      При старте берётся самая свежая валидная копия.
    - Сетевые обработчики только меняют данные в RAM и ставят флаги,
      вся работа с датчиком и флешью — в неблокирующем loop().
*/

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <DNSServer.h>
#include <ESP8266mDNS.h>
#include <LittleFS.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>

// ---------------- Настройки ----------------
#define PIN_SDA        0
#define PIN_SCL        2
#define MAX_FLIGHTS    30
#define NAME_LEN       32            // байт, включая завершающий 0 (UTF-8)
#define STORE_MAGIC    0x55544C31UL  // "UTL1"
#define DEFAULT_SERIAL 1
#define READ_PERIOD_MS 40            // опрос датчика (~25 Гц)
#define EVENT_PERIOD_MS 250          // обновление страницы
#define SAVE_STEP_M    0.25f         // писать в память, если максимум вырос не меньше чем на...
#define SAVE_MIN_MS    500           // не чаще, чем раз в...
#define SAVE_FORCE_MS  5000          // но не реже (если есть несохранённое)
#define LANDED_BELOW_M 3.0f          // если у активного полёта максимум меньше — при старте нуль калибруется заново

static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

// ---------------- Данные в памяти ----------------
struct Flight {
  char    name[NAME_LEN];
  float   maxAlt;
  uint8_t used;
  uint8_t r[3];
};

struct Store {
  uint32_t magic;
  uint32_t seq;
  uint8_t  serial;
  int8_t   active;
  uint8_t  r[2];
  float    p0;               // давление "нулевой" высоты, Па
  Flight   f[MAX_FLIGHTS];
  uint32_t crc;
};

static Store store;
static Store snapBuf;
static Store tmpBuf;

static bool     freshStore = false;
static bool     saveRequested = false;   // сохранить как можно скорее (действия пользователя)
static bool     maxDirty = false;        // максимум активного полёта изменился
static bool     listChanged = false;     // уведомить страницы об изменении списка
static bool     calibRequest = false;
static bool     restartPending = false;
static uint32_t restartAt = 0;
static uint32_t lastSave = 0;
static float    savedMax = 0;

// ---------------- Датчик ----------------
static Adafruit_BMP280 bmp(&Wire);
static bool     sensorOk = false;
static float    curAlt = 0;
static uint8_t  failCnt = 0;
static float    medBuf[3];
static uint8_t  medN = 0, medI = 0;

// ---------------- Сеть ----------------
static AsyncWebServer server(80);
static AsyncEventSource events("/events");
static DNSServer dns;

// ====================================================================
//                              Страница
// ====================================================================
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>UT Логгер</title>
<style>
:root{--o1:#ff8a1f;--o2:#e8590c;--ink:#4a2200;--br:#8a4b14}
*{box-sizing:border-box}
[hidden]{display:none!important}
body{margin:0;font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;color:var(--ink);background:linear-gradient(180deg,#fff3e3,#ffd6a5);min-height:100vh}
header{background:linear-gradient(135deg,var(--o1),var(--o2));color:#fff;padding:16px;text-align:center;box-shadow:0 4px 14px rgba(232,89,12,.45)}
header h1{margin:0;font-size:30px;letter-spacing:1px}
header small{opacity:.92;font-size:13px}
main{max-width:640px;margin:0 auto;padding:14px}
.card{background:#fffaf4;border:1px solid #ffc98f;border-radius:16px;padding:16px;margin-bottom:14px;box-shadow:0 3px 10px rgba(180,80,0,.13)}
h2{margin:0 0 10px;font-size:18px;color:var(--o2)}
.lbl{font-size:13px;text-transform:uppercase;letter-spacing:.08em;color:var(--br)}
.big{font-size:64px;font-weight:800;line-height:1.1;color:var(--o2);font-variant-numeric:tabular-nums}
.big .u{font-size:26px;color:var(--br)}
.sub{margin:4px 0 12px;color:var(--br)}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#c9a27a;margin-left:6px;vertical-align:middle}
.dot.on{background:#2fb344;box-shadow:0 0 6px #2fb344}
.warn{background:#ffe3d3;border:1px solid #e8590c;color:#b3290b;border-radius:10px;padding:8px 12px;margin-bottom:12px;font-weight:600}
.row{display:flex;gap:8px;margin-bottom:10px}
input{flex:1;min-width:0;font:inherit;padding:10px 12px;border:2px solid #ffc98f;border-radius:10px;background:#fff;color:var(--ink)}
input:focus{outline:none;border-color:var(--o1)}
.btn{font:inherit;font-weight:700;border:0;border-radius:10px;padding:10px 14px;color:#fff;background:linear-gradient(135deg,var(--o1),var(--o2));cursor:pointer}
.btn:active{transform:scale(.97)}
.btn.ghost{background:#fff;color:var(--o2);border:2px solid var(--o1)}
.btn.danger{background:linear-gradient(135deg,#d9480f,#9c2a05)}
.btn.s{padding:6px 10px;font-size:13px}
.btn.w{width:100%}
.fl{border:1px solid #ffd7ad;border-left:6px solid #ffb560;border-radius:12px;padding:10px 12px;margin-bottom:10px;background:#fff}
.fl.act{background:#fff0dc;border-left-color:var(--o1)}
.fl.hi{border-left-color:#d9480f;background:linear-gradient(90deg,#ffe2c2,#fff)}
.fl.lo{border-left-color:var(--br)}
.fh{display:flex;justify-content:space-between;align-items:baseline;gap:8px}
.fn{font-weight:700;font-size:17px;word-break:break-word}
.fm{font-weight:800;font-size:20px;color:var(--o2);white-space:nowrap;font-variant-numeric:tabular-nums}
.tags{min-height:6px;margin:4px 0}
.tag{display:inline-block;font-size:11px;font-weight:700;border-radius:20px;padding:2px 9px;margin-right:5px;color:#fff}
.t-rec{background:#2fb344}.t-hi{background:#d9480f}.t-lo{background:var(--br)}
.fb{display:flex;flex-wrap:wrap;gap:6px}
.empty{color:var(--br);text-align:center;margin:14px 0}
.mod{position:fixed;inset:0;background:rgba(60,25,0,.55);display:none;align-items:center;justify-content:center;padding:20px;z-index:9}
.box{background:#fffaf4;border-radius:16px;padding:18px;width:100%;max-width:380px}
.box p{margin:0 0 12px;font-weight:600}
.box input{width:100%;margin-bottom:12px;display:none}
.box .row{margin:0;justify-content:flex-end}
#toast{position:fixed;left:50%;bottom:22px;transform:translateX(-50%);background:var(--ink);color:#fff;padding:10px 16px;border-radius:20px;opacity:0;transition:opacity .3s;pointer-events:none;z-index:10;max-width:90%;text-align:center}
</style></head><body>
<header><h1>UT Логгер</h1><small id="sn">LOGGER-01</small></header>
<main>
<div class="card">
  <div class="lbl">Высота сейчас<span id="dot" class="dot"></span></div>
  <div id="warn" class="warn" hidden>Датчик BMP280 не отвечает. Проверьте подключение.</div>
  <div class="big"><span id="alt">—</span><span class="u"> м</span></div>
  <div class="sub">Активный полёт: <b id="actn">—</b> · максимум <b id="actm">—</b> м</div>
  <button class="btn ghost w" id="zero">Обнулить высоту здесь</button>
</div>

<div class="card">
  <h2>Полёты <span id="cnt"></span></h2>
  <div class="row"><input id="nn" maxlength="15" placeholder="Название нового полёта"><button class="btn" id="add">Создать</button></div>
  <div id="list"></div>
  <button class="btn danger w" id="delall">Удалить все полёты</button>
</div>

<div class="card">
  <h2>Серийный номер</h2>
  <div class="row"><input id="sn_in" inputmode="numeric" maxlength="2" placeholder="01"><button class="btn" id="sn_ok">Сохранить</button></div>
  <div class="sub" style="margin:0">Две цифры. После смены точка доступа перезапустится.</div>
</div>
</main>

<div id="mod" class="mod"><div class="box"><p id="mt"></p><input id="mi" maxlength="15">
<div class="row"><button class="btn ghost" id="mc">Отмена</button><button class="btn" id="mo">OK</button></div></div></div>
<div id="toast"></div>

<script>
const $=id=>document.getElementById(id);
let S={f:[],act:-1,sn:'01',ok:1,alt:0},lastHL='',lastMsg=0;
const fmt=v=>(Math.abs(v)<0.05?0:v).toFixed(1);

function toast(t){const e=$('toast');e.textContent=t;e.style.opacity=1;clearTimeout(toast.t);toast.t=setTimeout(()=>e.style.opacity=0,2800)}

function ask(text,def){return new Promise(res=>{
  const i=$('mi');$('mt').textContent=text;
  i.style.display=(def===undefined)?'none':'block';i.value=def||'';
  $('mod').style.display='flex';if(def!==undefined)i.focus();
  const done=v=>{$('mod').style.display='none';$('mo').onclick=$('mc').onclick=null;res(v)};
  $('mo').onclick=()=>done(def===undefined?true:i.value);
  $('mc').onclick=()=>done(null);
})}

async function api(p,d){
  try{
    const r=await fetch(p,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(d||{})});
    if(r.status==409)toast('Достигнут лимит: 30 полётов');
    else if(!r.ok)toast('Ошибка '+r.status);
  }catch(e){}
  load();
}

function hl(){
  const fl=S.f.filter(x=>x.m>0);let hi=-1,lo=-1;
  if(fl.length){
    let a=fl[0],b=fl[0];
    fl.forEach(x=>{if(x.m>a.m)a=x;if(x.m<b.m)b=x});
    hi=a.i;if(fl.length>1&&b.m<a.m)lo=b.i;
  }
  return{hi,lo};
}

function B(t,c,f){const b=document.createElement('button');b.className='btn s '+c;b.textContent=t;b.onclick=f;return b}

function render(){
  const {hi,lo}=hl();lastHL=hi+'/'+lo;
  $('cnt').textContent='('+S.f.length+'/30)';
  const L=$('list');L.innerHTML='';
  if(!S.f.length){L.innerHTML='<p class="empty">Полётов пока нет. Создайте первый.</p>';return}
  S.f.forEach(f=>{
    const d=document.createElement('div');
    d.className='fl'+(f.i===S.act?' act':'')+(f.i===hi?' hi':'')+(f.i===lo?' lo':'');
    d.innerHTML='<div class="fh"><div class="fn"></div><div class="fm"><span></span> м</div></div><div class="tags"></div><div class="fb"></div>';
    d.querySelector('.fn').textContent=f.n;
    const m=d.querySelector('.fm span');m.id='m'+f.i;m.textContent=fmt(f.m);
    let t='';
    if(f.i===S.act)t+='<span class="tag t-rec">● запись</span>';
    if(f.i===hi)t+='<span class="tag t-hi">▲ максимум</span>';
    if(f.i===lo)t+='<span class="tag t-lo">▼ минимум</span>';
    d.querySelector('.tags').innerHTML=t;
    const fb=d.querySelector('.fb');
    if(f.i!==S.act)fb.appendChild(B('Выбрать','',()=>api('/api/select',{i:f.i})));
    fb.appendChild(B('Имя','ghost',async()=>{const v=await ask('Название полёта',f.n);if(v!==null)api('/api/rename',{i:f.i,name:v})}));
    fb.appendChild(B('Сбросить','ghost',async()=>{if(await ask('Сбросить максимум полёта «'+f.n+'»?'))api('/api/reset',{i:f.i})}));
    fb.appendChild(B('Удалить','danger',async()=>{if(await ask('Удалить полёт «'+f.n+'»?'))api('/api/delete',{i:f.i})}));
    L.appendChild(d);
  });
}

function head(){
  $('sn').textContent='LOGGER-'+S.sn;
  $('alt').textContent=S.ok?fmt(S.alt):'—';
  $('warn').hidden=!!S.ok;
  const a=S.f.find(x=>x.i===S.act);
  $('actn').textContent=a?a.n:'не выбран';
  $('actm').textContent=a?fmt(a.m):'—';
}
function setDot(v){$('dot').className='dot'+(v?' on':'')}

async function load(){
  try{
    const r=await fetch('/api/state',{cache:'no-store'});S=await r.json();
    render();head();
    if(document.activeElement!==$('sn_in'))$('sn_in').value=S.sn;
  }catch(e){}
}

const es=new EventSource('/events');
es.addEventListener('alt',e=>{
  const p=e.data.split(';');
  S.ok=p[0]!=='x';if(S.ok)S.alt=parseFloat(p[0]);
  const m=parseFloat(p[1]);
  const a=S.f.find(x=>x.i===S.act);
  if(a&&m!==a.m){
    a.m=m;const h=hl();
    if(h.hi+'/'+h.lo!==lastHL)render();
    else{const el=$('m'+a.i);if(el)el.textContent=fmt(m)}
  }
  head();setDot(true);lastMsg=Date.now();
});
es.addEventListener('list',load);
es.onopen=()=>{setDot(true);load()};
es.onerror=()=>setDot(false);
setInterval(()=>{if(Date.now()-lastMsg>2500)setDot(false)},1000);

$('add').onclick=()=>{api('/api/new',{name:$('nn').value});$('nn').value=''};
$('nn').onkeydown=e=>{if(e.key==='Enter')$('add').onclick()};
$('zero').onclick=async()=>{if(await ask('Принять текущее давление за нулевую высоту?'))api('/api/zero')};
$('delall').onclick=async()=>{if(await ask('Удалить ВСЕ полёты? Это нельзя отменить.'))api('/api/deleteall')};
$('sn_ok').onclick=async()=>{
  const v=$('sn_in').value.trim();
  if(!/^\d\d$/.test(v)){toast('Введите две цифры, например 01');return}
  if(await ask('Сменить серийный номер на '+v+'? Точка доступа перезапустится и будет называться LOGGER-'+v+'.')){
    api('/api/serial',{v});toast('Перезапуск… подключитесь к LOGGER-'+v);
  }
};
load();
</script></body></html>)rawliteral";

// ====================================================================
//                         Хранилище (LittleFS)
// ====================================================================
static uint32_t crc32(const uint8_t *d, size_t n) {
  uint32_t c = 0xFFFFFFFFUL;
  while (n--) {
    c ^= *d++;
    for (uint8_t i = 0; i < 8; i++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : (c >> 1);
  }
  return ~c;
}

static void setDefaults() {
  memset(&store, 0, sizeof(store));
  store.magic = STORE_MAGIC;
  store.serial = DEFAULT_SERIAL;
  store.active = -1;
  store.p0 = 101325.0f;
}

static bool readStoreFile(const char *path, Store &out) {
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  bool ok = (f.size() == sizeof(Store)) &&
            (f.read((uint8_t *)&out, sizeof(Store)) == sizeof(Store));
  f.close();
  if (!ok) return false;
  if (out.magic != STORE_MAGIC) return false;
  return crc32((const uint8_t *)&out, sizeof(Store) - 4) == out.crc;
}

static void loadStore() {
  bool okA = readStoreFile("/d.bin", store);
  bool okB = readStoreFile("/d.tmp", tmpBuf);
  if (okB && (!okA || tmpBuf.seq > store.seq)) { store = tmpBuf; okA = true; }
  if (!okA) { setDefaults(); freshStore = true; return; }

  // проверка и "починка" значений
  if (store.serial > 99) store.serial = DEFAULT_SERIAL;
  if (!(store.p0 > 30000.0f && store.p0 < 110000.0f)) store.p0 = 101325.0f;
  for (int i = 0; i < MAX_FLIGHTS; i++) {
    Flight &f = store.f[i];
    f.name[NAME_LEN - 1] = 0;
    if (f.used != 1) { memset(&f, 0, sizeof(f)); continue; }
    if (isnan(f.maxAlt) || f.maxAlt < 0) f.maxAlt = 0;
  }
  if (store.active < 0 || store.active >= MAX_FLIGHTS || !store.f[store.active].used) store.active = -1;
}

static bool saveStore() {
  store.seq++;
  snapBuf = store;
  snapBuf.crc = crc32((const uint8_t *)&snapBuf, sizeof(Store) - 4);

  File f = LittleFS.open("/d.tmp", "w");
  if (!f) return false;
  size_t w = f.write((const uint8_t *)&snapBuf, sizeof(Store));
  f.close();
  if (w != sizeof(Store)) return false;

  if (!LittleFS.rename("/d.tmp", "/d.bin")) {
    LittleFS.remove("/d.bin");                 // при старте d.tmp всё равно будет прочитан
    if (!LittleFS.rename("/d.tmp", "/d.bin")) return false;
  }
  return true;
}

static void handleSave(uint32_t now) {
  bool doSave = false;
  if (saveRequested) {
    doSave = (now - lastSave >= 200);
  } else if (maxDirty && store.active >= 0 && (now - lastSave >= SAVE_MIN_MS)) {
    float m = store.f[store.active].maxAlt;
    if (m - savedMax >= SAVE_STEP_M || curAlt < m - 1.0f || (now - lastSave >= SAVE_FORCE_MS)) doSave = true;
  }
  if (!doSave) return;

  lastSave = now;
  bool wasReq = saveRequested, wasDirty = maxDirty;
  saveRequested = false;
  maxDirty = false;
  if (saveStore()) {
    savedMax = (store.active >= 0) ? store.f[store.active].maxAlt : 0;
  } else {                                      // не вышло — повторим позже
    saveRequested = wasReq;
    maxDirty = wasDirty;
  }
}

// ====================================================================
//                               Датчик
// ====================================================================
static bool initSensor() {
  Wire.pins(PIN_SDA, PIN_SCL);   // библиотеки вызывают Wire.begin() без аргументов
  Wire.begin(PIN_SDA, PIN_SCL);
  if (!bmp.begin(0x76) && !bmp.begin(0x77)) return false;
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X1,    // температура
                  Adafruit_BMP280::SAMPLING_X8,    // давление
                  Adafruit_BMP280::FILTER_X4,
                  Adafruit_BMP280::STANDBY_MS_1);
  return true;
}

static bool avgPressure(float &out) {
  float s = 0;
  int n = 0;
  for (int i = 0; i < 10; i++) {
    float p = bmp.readPressure();
    if (!isnan(p) && p > 30000 && p < 110000) { s += p; n++; }
    delay(30);
  }
  if (n < 5) return false;
  out = s / n;
  return true;
}

static void resetFilter() { medN = 0; medI = 0; }

static float medianAlt(float x) {
  if (medN < 3) {
    medBuf[medN++] = x;
    if (medN < 3) return x;
  } else {
    medBuf[medI] = x;
    medI = (medI + 1) % 3;
  }
  float a = medBuf[0], b = medBuf[1], c = medBuf[2];
  return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));   // медиана из 3: убирает одиночные выбросы
}

// После (пере)запуска датчика: ставим нуль, если полёт ещё не начинался.
// Если контроллер перезагрузился в воздухе (максимум >= 3 м) — нуль НЕ трогаем.
static bool onSensorReady() {
  float p;
  if (!avgPressure(p)) return false;
  bool flown = store.active >= 0 && store.f[store.active].maxAlt >= LANDED_BELOW_M;
  if (freshStore || !flown) {
    store.p0 = p;
    saveRequested = true;
  }
  freshStore = false;
  resetFilter();
  return true;
}

static void readSensor() {
  float p = bmp.readPressure();
  if (isnan(p) || p < 30000.0f || p > 110000.0f) {
    if (++failCnt >= 50) sensorOk = false;     // потеряли датчик — будем переинициализировать
    return;
  }
  failCnt = 0;
  float alt = 44330.0f * (1.0f - powf(p / store.p0, 0.190294957f));
  curAlt = medianAlt(alt);

  // Основная логика: пишем только если выше сохранённого максимума.
  if (store.active >= 0) {
    Flight &f = store.f[store.active];
    if (curAlt > f.maxAlt) {
      f.maxAlt = curAlt;
      maxDirty = true;
    }
  }
}

// ====================================================================
//                          Вспомогательное (web)
// ====================================================================
static void jsonEsc(String &o, const char *s) {
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
}

static String buildState() {
  String o;
  o.reserve(2600);
  char t[8];
  snprintf(t, sizeof(t), "%02u", store.serial);
  o += F("{\"sn\":\""); o += t;
  o += F("\",\"ok\":"); o += (sensorOk ? '1' : '0');
  o += F(",\"act\":"); o += (int)store.active;
  o += F(",\"alt\":"); o += String(curAlt, 1);
  o += F(",\"f\":[");
  bool first = true;
  for (int i = 0; i < MAX_FLIGHTS; i++) {
    if (!store.f[i].used) continue;
    if (!first) o += ',';
    first = false;
    o += F("{\"i\":"); o += i;
    o += F(",\"n\":\""); jsonEsc(o, store.f[i].name);
    o += F("\",\"m\":"); o += String(store.f[i].maxAlt, 1);
    o += '}';
  }
  o += F("]}");
  return o;
}

static void setName(Flight &f, const String &in, int slot) {
  String s = in;
  s.trim();
  String c;
  for (unsigned i = 0; i < s.length(); i++)
    if ((uint8_t)s[i] >= 0x20) c += s[i];
  size_t n = c.length();
  if (n > NAME_LEN - 1) {
    n = NAME_LEN - 1;
    while (n > 0 && (((uint8_t)c[n]) & 0xC0) == 0x80) n--;   // не режем UTF-8 посередине
  }
  memcpy(f.name, c.c_str(), n);
  f.name[n] = 0;
  if (n == 0) snprintf(f.name, NAME_LEN, "Полёт %d", slot + 1);
}

static String P(AsyncWebServerRequest *r, const char *k) {
  return r->hasParam(k, true) ? r->getParam(k, true)->value() : String();
}

static int flightIdx(AsyncWebServerRequest *r) {
  String s = P(r, "i");
  if (!s.length()) return -1;
  int i = s.toInt();
  if (i < 0 || i >= MAX_FLIGHTS || !store.f[i].used) return -1;
  return i;
}

static void changed() { saveRequested = true; listChanged = true; }

static void redirectHome(AsyncWebServerRequest *r) {
  AsyncWebServerResponse *res = r->beginResponse(302, "text/plain", "");
  res->addHeader("Location", "http://192.168.4.1/");
  res->addHeader("Cache-Control", "no-store");
  r->send(res);
}

static void setupServer() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *r) {
    AsyncWebServerResponse *res = r->beginResponse_P(200, "text/html; charset=utf-8", PAGE);
    res->addHeader("Cache-Control", "no-store");
    r->send(res);
  });

  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest *r) {
    AsyncWebServerResponse *res = r->beginResponse(200, "application/json", buildState());
    res->addHeader("Cache-Control", "no-store");
    r->send(res);
  });

  server.on("/api/new", HTTP_POST, [](AsyncWebServerRequest *r) {
    int slot = -1;
    for (int i = 0; i < MAX_FLIGHTS; i++) if (!store.f[i].used) { slot = i; break; }
    if (slot < 0) { r->send(409, "text/plain", "limit"); return; }
    Flight &f = store.f[slot];
    memset(&f, 0, sizeof(f));
    f.used = 1;
    setName(f, P(r, "name"), slot);
    store.active = slot;                 // новый полёт сразу становится активным
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/select", HTTP_POST, [](AsyncWebServerRequest *r) {
    int i = flightIdx(r);
    if (i < 0) { r->send(400, "text/plain", "bad"); return; }
    store.active = i;
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/rename", HTTP_POST, [](AsyncWebServerRequest *r) {
    int i = flightIdx(r);
    if (i < 0) { r->send(400, "text/plain", "bad"); return; }
    setName(store.f[i], P(r, "name"), i);
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/reset", HTTP_POST, [](AsyncWebServerRequest *r) {
    int i = flightIdx(r);
    if (i < 0) { r->send(400, "text/plain", "bad"); return; }
    store.f[i].maxAlt = 0;
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/delete", HTTP_POST, [](AsyncWebServerRequest *r) {
    int i = flightIdx(r);
    if (i < 0) { r->send(400, "text/plain", "bad"); return; }
    memset(&store.f[i], 0, sizeof(Flight));
    if (store.active == i) store.active = -1;
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/deleteall", HTTP_POST, [](AsyncWebServerRequest *r) {
    memset(store.f, 0, sizeof(store.f));
    store.active = -1;
    changed();
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/zero", HTTP_POST, [](AsyncWebServerRequest *r) {
    calibRequest = true;
    r->send(200, "text/plain", "ok");
  });

  server.on("/api/serial", HTTP_POST, [](AsyncWebServerRequest *r) {
    String v = P(r, "v");
    if (v.length() != 2 || !isDigit(v[0]) || !isDigit(v[1])) { r->send(400, "text/plain", "bad"); return; }
    uint8_t n = v.toInt();
    if (n != store.serial) {
      store.serial = n;
      saveRequested = true;
      restartPending = true;             // перезапуск после сохранения
      restartAt = millis() + 1500;
    }
    r->send(200, "text/plain", "ok");
  });

  // Captive portal: проверочные запросы ОС -> на главную
  const char *probes[] = {"/generate_204", "/gen_204", "/hotspot-detect.html",
                          "/library/test/success.html", "/connecttest.txt", "/ncsi.txt",
                          "/redirect", "/canonical.html", "/success.txt", "/fwlink"};
  for (auto p : probes) server.on(p, HTTP_ANY, redirectHome);
  server.onNotFound(redirectHome);

  events.onConnect([](AsyncEventSourceClient *c) { c->send("hi", "hello", millis(), 1000); });
  server.addHandler(&events);
  server.begin();
}

// ====================================================================
//                          setup / loop
// ====================================================================
void setup() {
  if (!LittleFS.begin()) {
    LittleFS.format();
    LittleFS.begin();
  }
  loadStore();

  sensorOk = initSensor() && onSensorReady();

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  char ssid[16];
  snprintf(ssid, sizeof(ssid), "LOGGER-%02u", store.serial);
  WiFi.softAP(ssid, nullptr, 1, 0, 4);          // без пароля, канал 1, до 4 клиентов

  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", AP_IP);                    // любое имя -> 192.168.4.1 (в т.ч. logger.local)
  if (MDNS.begin("logger")) MDNS.addService("http", "tcp", 80);

  setupServer();
}

void loop() {
  static uint32_t lastRead = 0, lastEvt = 0, lastInit = 0;
  uint32_t now = millis();

  dns.processNextRequest();
  MDNS.update();

  // --- датчик ---
  if (!sensorOk) {
    if (now - lastInit >= 2000) {
      lastInit = now;
      sensorOk = initSensor() && onSensorReady();
      failCnt = 0;
    }
  } else if (now - lastRead >= READ_PERIOD_MS) {
    lastRead = now;
    readSensor();
  }

  // --- обнуление высоты по запросу со страницы ---
  if (calibRequest) {
    calibRequest = false;
    float p;
    if (sensorOk && avgPressure(p)) {
      store.p0 = p;
      resetFilter();
      saveRequested = true;
    }
  }

  // --- сохранение в память ---
  handleSave(now);

  // --- обновление страниц ---
  if (listChanged) {
    listChanged = false;
    events.send("1", "list", millis());
  }
  if (now - lastEvt >= EVENT_PERIOD_MS) {
    lastEvt = now;
    if (events.count()) {
      char b[40];
      float m = (store.active >= 0) ? store.f[store.active].maxAlt : 0;
      if (sensorOk) snprintf(b, sizeof(b), "%.1f;%.1f", curAlt, m);
      else          snprintf(b, sizeof(b), "x;%.1f", m);
      events.send(b, "alt", millis());
    }
  }

  // --- перезапуск после смены серийного номера ---
  if (restartPending && !saveRequested && now >= restartAt) {
    delay(100);
    ESP.restart();
  }
}
