const byId = (id) => document.getElementById(id);
const names = ["Кровельный желоб", "Водосточная труба"];
const descriptions = [
  ["Отключено", "Поверхность теплее рабочего порога."],
  ["Наблюдение", "Поверхность холодная, в зоне сухо."],
  ["Обогрев", "Обнаружена вода при холодной поверхности."],
  ["Догрев", "Вода ушла. Работает таймер догрева."],
  ["Отключено вручную", "Автоматика зоны приостановлена."],
  ["Ручной режим", "Временное включение с активными блокировками."],
  ["Ошибка датчика", "Показания критического датчика отсутствуют."],
  ["Перегрев", "Обогрев заблокирован до остывания и сброса."],
  ["Блокировка", "Труба недоступна для отвода талой воды."],
  ["Отвод воды", "Труба греется, пока работает обогрев желоба."],
  ["Ток после OFF", "Команда выключена, но модель обнаружила ток."],
];
const alarmStates = new Set([6, 7, 8, 10]);
const maxEvents = 300;
const events = [];
const zoneInput = [
  { surface: -1.5, cable: 0.5, wet: false, valid: true, stuck: false, watts: 80 },
  { surface: -0.5, cable: 0.5, wet: false, valid: true, stuck: false, watts: 60 },
];

let controller;
let online = true;
let lastDisplayed = [];
let previousTime = 0;
let wattsBeforeTick = 0;
let wattHours = 0;
const started = performance.now();
const clock = () => Math.floor(performance.now() - started);
const decimal = (n, digits) => n.toLocaleString("ru-RU", {
  minimumFractionDigits: digits,
  maximumFractionDigits: digits,
});
const degrees = (value) => decimal(value, 1) + " °C";
const cards = names.map((name, index) => {
  const card = byId("zone-card").content.firstElementChild.cloneNode(true);
  card.querySelector("h3").textContent = name;
  card.querySelector(".zone-index").textContent = "ЗОНА 0" + (index + 1);
  byId("zones").append(card);
  return card;
});

function log(message) {
  const date = new Date();
  events.unshift({ date, message });
  if (events.length > maxEvents) events.pop();
  const item = document.createElement("li");
  const time = document.createElement("time");
  time.dateTime = date.toISOString();
  time.textContent = date.toLocaleTimeString("ru-RU");
  const text = document.createElement("span");
  text.textContent = message;
  item.append(time, text);
  byId("events").prepend(item);
  if (byId("events").children.length > 10) byId("events").lastElementChild.remove();
}

function tick(reset = false) {
  const now = clock();
  wattHours += wattsBeforeTick * (now - previousTime) / 3600000;
  previousTime = now;
  zoneInput.forEach((zone, i) => {
    controller.sample(i, Math.round(zone.surface * 100), Math.round(zone.cable * 100),
      Number(zone.wet), Number(zone.valid), Number(zone.stuck));
  });
  controller.tick(now, Number(reset));
  const command = zoneInput.map((_, i) => Boolean(controller.heating(i)));
  const current = zoneInput.map((zone, i) => command[i] || zone.stuck);
  wattsBeforeTick = zoneInput.reduce((sum, zone, i) => sum + (current[i] ? zone.watts : 0), 0);
  if (!online) return;

  renderZones(zoneInput.map((zone, i) => ({
    state: controller.state(i), command_on: command[i], current: current[i], wet: zone.wet,
    surface_c: zone.valid ? zone.surface : null, cable_c: zone.valid ? zone.cable : null,
  })));
  byId("energy").textContent = decimal(wattHours / 1000, 4) + " кВт⋅ч";
}

function renderZones(zones) {
  const alarms = [];
  cards.forEach((card, i) => {
    const zone = zones[i];
    const state = zone.state;
    const [label, reason] = descriptions[state];
    const set = (selector, value) => { card.querySelector(selector).textContent = value; };
    set(".state", label);
    set(".zone-reason", reason);
    set(".surface", zone.surface_c === null ? "—" : degrees(zone.surface_c));
    set(".cable", zone.cable_c === null ? "—" : degrees(zone.cable_c));
    set(".water", zone.wet ? "Есть" : "Сухо");
    set(".command", zone.command_on ? "Вкл." : "Выкл.");
    set(".current", zone.current == null ? "—" : zone.current ? "Есть" : "Нет");
    card.querySelector(".state").classList.toggle("active", zone.command_on);
    card.querySelector(".state").classList.toggle("fault", alarmStates.has(state));
    if (alarmStates.has(state)) alarms.push(names[i] + " — " + label.toLowerCase());
    if (lastDisplayed[i] !== state) log(names[i] + " — " + label.toLowerCase());
    lastDisplayed[i] = state;
  });
  const message = alarms.join(" · ");
  if (byId("notification").textContent !== message) byId("notification").textContent = message;
  byId("notification").hidden = !message;
}

function setOnline(value) {
  online = value;
  byId("connection").textContent = online ? "Симуляция ESP32" : "Raspberry Pi вне связи";
  byId("connection").parentElement.classList.toggle("offline", !online);
  byId("data-status").textContent = online ? "Обновление в реальном времени" : "Последние полученные данные";
  document.querySelectorAll("[data-mode], #settings button").forEach((button) => {
    button.disabled = !online;
  });
}

function runScenario(scene) {
  if (scene === "wet") zoneInput[0].wet = true;
  if (scene === "dry") zoneInput.forEach((zone) => { zone.wet = false; });
  if (scene === "sensor") zoneInput[1].valid = false;
  if (scene === "hot") zoneInput[0].cable = 47;
  if (scene === "current") {
    controller.request(0, 1, clock());
    zoneInput[0].stuck = true;
  }
  if (scene === "offline" && online) {
    log("Связь с Raspberry Pi потеряна. Контроллер работает автономно.");
    setOnline(false);
  }
  if (scene === "restore") {
    zoneInput.forEach((zone) => {
      zone.valid = true;
      zone.cable = 0.5;
      zone.stuck = false;
    });
    if (!online) {
      setOnline(true);
      log("Связь восстановлена. Получено состояние контроллера.");
    }
  }
  tick(scene === "ack");
}

async function start() {
  const response = await fetch("controller.wasm");
  if (!response.ok) throw new Error("WebAssembly недоступен");
  const wasm = await WebAssembly.instantiate(await response.arrayBuffer());
  controller = wasm.instance.exports;
  controller.restart();
  document.querySelectorAll("[data-scene]").forEach((button) => {
    button.addEventListener("click", () => runScenario(button.dataset.scene));
  });
  cards.forEach((card, i) => {
    card.querySelectorAll("[data-mode]").forEach((button) => {
      button.addEventListener("click", () => {
        if (!online) return;
        controller.request(i, Number(button.dataset.mode), clock());
        tick();
      });
    });
  });
  byId("settings").addEventListener("submit", (event) => {
    event.preventDefault();
    if (!online) return;
    const start = byId("start").valueAsNumber;
    const stop = byId("stop").valueAsNumber;
    if (stop <= start) {
      byId("settings-result").textContent = "Порог выключения должен быть выше порога включения.";
      return;
    }
    controller.configure(start * 100, stop * 100, byId("drying").valueAsNumber * 1000);
    byId("settings-result").textContent = "Настройки применены.";
    log("Обновлены настройки автоматики.");
    tick();
  });
  byId("export").addEventListener("click", () => {
    const rows = [...events].reverse().map(({ date, message }) =>
      date.toISOString() + ',"' + message.replaceAll('"', '""') + '"');
    const blob = new Blob(["\uFEFFtimestamp,event\r\n" + rows.join("\r\n")], { type: "text/csv;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = "smart-anti-ice-events.csv";
    anchor.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
  log("Симуляция запущена.");
  tick();
  setInterval(tick, 200);
}

function startMonitor() {
  const title = byId("scenarios");
  title.querySelector("h2").textContent = "Стенд ESP32";
  title.querySelector(".hint").textContent = "Телеметрия по USB. Raspberry Pi сохраняет показания в SQLite.";
  title.querySelector(".scenario-list").hidden = true;
  title.querySelector("details").hidden = true;
  byId("export").textContent = "Телеметрия CSV";
  byId("export").addEventListener("click", () => { window.location.href = "/api/history.csv"; });
  document.querySelector(".primary").textContent = "Смотреть показания ↓";
  document.querySelector(".lead").textContent = "Показания низковольтного стенда с автономным контроллером ESP32.";
  document.querySelector("footer").lastElementChild.textContent = "USB · мониторинг стенда";
  cards.forEach((card) => {
    card.querySelector(".zone-actions").hidden = true;
    card.querySelector(".current").parentElement.hidden = true;
  });
  ["air", "humidity", "precipitation", "energy"].forEach((id) => { byId(id).textContent = "—"; });
  const refresh = async () => {
    let data;
    try {
      const response = await fetch("/api/latest", { cache: "no-store", signal: AbortSignal.timeout(2500) });
      if (response.ok) data = await response.json();
    } catch (error) {
      console.warn("Телеметрия недоступна", error);
    }
    const fresh = data && Date.now() - Date.parse(data.received_at) < 4000;
    byId("connection").textContent = fresh ? "ESP32 по USB" : "Ожидание данных ESP32";
    byId("connection").parentElement.classList.toggle("offline", !fresh);
    byId("data-status").textContent = fresh ? "Телеметрия поступает" : "Свежих данных нет";
    if (data?.sample) {
      const sample = data.sample;
      byId("air").textContent = sample.air_c === null ? "—" : degrees(sample.air_c);
      byId("humidity").textContent = sample.humidity_pct === null ? "—" : decimal(sample.humidity_pct, 0) + " %";
      byId("precipitation").textContent = sample.precipitation ? "Есть" : "Нет";
      renderZones(sample.zones);
    }
    setTimeout(refresh, 1000);
  };
  void refresh();
}

if (new URLSearchParams(location.search).has("live")) startMonitor();
else start().catch((error) => {
  console.error(error);
  byId("data-status").textContent = "Ошибка запуска. Открой демо через локальный HTTP-сервер.";
  document.querySelectorAll("button").forEach((button) => { button.disabled = true; });
});
