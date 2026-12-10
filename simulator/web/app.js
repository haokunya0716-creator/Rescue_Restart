"use strict";

const $ = (id) => document.getElementById(id);
const colors = {1:"#31d879", 2:"#25313b", 3:"#ff9854", 4:"#50cfe9", 5:"#dc565d", 6:"#519fea",
    8:"#b48dee", 10:"#dc565d", 11:"#dc565d", 12:"#519fea", 13:"#519fea"};
const types = [1, 2, 3, 4];
const mapScale = 2.2;
const mapMargin = 30;
const mapSize = 720;
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
const radians = (degrees) => degrees * Math.PI / 180;
const time = (ms) => (ms / 1000).toFixed(2) + " s";
const cards = new Map();

let config, objects, selected, tool = 0, drag;
let session, playing = false, busy = false, playbackTimer;
const model = {};

async function api(path, data) {
    const response = await fetch("/api/" + path, data === undefined ? {} : {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || "本地仿真服务请求失败。");
    return result;
}

function error(message = "") {
    $("error").hidden = !message;
    $("error").textContent = message;
}

function pose() {
    const start = config.starts[Number($("start").value)];
    return [start[0], start[1], $("heading").valueAsNumber];
}

function drawMap(canvas, data) {
    if (canvas.width !== mapSize) canvas.width = canvas.height = mapSize;
    const context = canvas.getContext("2d");
    context.setTransform(1, 0, 0, 1, 0, 0);
    context.fillStyle = "#111b24";
    context.fillRect(0, 0, mapSize, mapSize);
    context.setTransform(mapScale, 0, 0, mapScale, mapMargin, mapMargin);
    context.fillStyle = "#e1e9eb";
    context.fillRect(0, 0, 300, 300);
    context.strokeStyle = "#c5d1d8";
    context.lineWidth = .45;
    context.beginPath();
    for (let xy = 30; xy < 300; xy += 30) {
        context.moveTo(xy, 0);
        context.lineTo(xy, 300);
        context.moveTo(0, xy);
        context.lineTo(300, xy);
    }
    context.stroke();
    context.strokeStyle = "#9aabb6";
    context.setLineDash([2, 2]);
    context.beginPath();
    context.moveTo(150, 0);
    context.lineTo(150, 300);
    context.moveTo(0, 150);
    context.lineTo(300, 150);
    context.stroke();
    context.setLineDash([]);

    context.font = "6px system-ui";
    context.fillStyle = "#b4c7d5";
    context.textAlign = "center";
    for (let mark = 0; mark <= 300; mark += 50) {
        context.fillText(String(mark), mark, -4);
        if (mark) context.fillText(String(mark), -7, mark + 2);
    }

    for (const zone of config.zones) {
        context.fillStyle = "#803eff";
        context.fillRect(zone.x, zone.y, zone.w, zone.h);
        context.fillStyle = colors[zone.type];
        context.fillRect(zone.x + 3, zone.y + 3, 29, 30);
        context.fillRect(zone.x + 34, zone.y + 3, 29, 30);
        context.fillStyle = "#101a23";
        context.font = "5px Microsoft YaHei, sans-serif";
        context.fillText(zone.left === 10 ? "物资区" : "伤员区", zone.x + 17.5, zone.y + 21);
        context.fillText(zone.right === 11 ? "伤员区" : "物资区", zone.x + 48.5, zone.y + 21);
    }

    config.starts.forEach(([x, y], index) => {
        context.fillStyle = "#ee80ec";
        context.fillRect(x - 15, y - 15, 30, 30);
        context.fillStyle = "#34143d";
        context.font = "bold 7px system-ui";
        context.fillText(String(index + 1), x, y + 2.4);
    });

    context.save();
    context.beginPath();
    context.rect(0, 0, 300, 300);
    context.clip();
    if (data.trace?.length) {
        context.beginPath();
        context.moveTo(...data.trace[0]);
        for (const point of data.trace.slice(1)) context.lineTo(...point);
        context.lineTo(data.pose[0], data.pose[1]);
        context.strokeStyle = "#17706b";
        context.lineWidth = 1.2;
        context.stroke();
    }
    if (data.pose.every(Number.isFinite)) {
        const [x, y, angle] = data.pose;
        context.save();
        context.translate(x, y);
        context.rotate(radians(angle));
        context.fillStyle = "rgba(19,123,127,.12)";
        context.beginPath();
        context.moveTo(0, 0);
        context.lineTo(440, -440 * 360 / 420);
        context.lineTo(440, 440 * 280 / 420);
        context.closePath();
        context.fill();
        context.restore();
    }
    for (const item of data.objects) drawObject(context, item, data.held?.includes(item.id), data.target === item.id || data.selected === item.id);
    if (data.pose.every(Number.isFinite)) drawRobot(context, data);
    context.restore();
    context.strokeStyle = "#8da0ac";
    context.lineWidth = 1;
    context.strokeRect(0, 0, 300, 300);
}

function drawObject(context, item, held, highlighted) {
    context.save();
    context.translate(item.x, item.y);
    context.rotate(radians(item.angle));
    const [, w, h] = config.types[item.type];
    context.fillStyle = colors[item.type];
    context.strokeStyle = highlighted ? "#ffec62" : "#13202d";
    context.lineWidth = highlighted ? 1.05 : .3;
    context.beginPath();
    if (item.type === 2) {
        context.moveTo(w / 2, 0);
        context.lineTo(-w / 2, h / 2);
        context.lineTo(-w / 2, -h / 2);
        context.closePath();
    } else {
        context.rect(-w / 2, -h / 2, w, h);
    }
    context.fill();
    context.stroke();
    if (held) {
        context.strokeStyle = "#1688a0";
        context.lineWidth = .6;
        context.strokeRect(-w / 2 - .6, -h / 2 - .6, w + 1.2, h + 1.2);
    }
    context.restore();
}

function drawRobot(context, data) {
    const [x, y, angle] = data.pose;
    context.save();
    context.translate(x, y);
    context.rotate(radians(angle));
    context.fillStyle = "#182e3d";
    context.fillRect(-10, -7, 20, 14);
    context.fillStyle = "#657c8b";
    const halfWheel = (data.model?.wheelbase || 16) / 2;
    context.fillRect(-4, -halfWheel - 1.8, 8, 3.6);
    context.fillRect(-4, halfWheel - 1.8, 8, 3.6);
    context.fillStyle = data.team === "blue" ? colors[6] : colors[5];
    context.beginPath();
    context.moveTo(8, 0);
    context.lineTo(-2, -4.5);
    context.lineTo(-2, 4.5);
    context.closePath();
    context.fill();
    if (data.lowered) {
        const {cageWidth, cageNear, cageFar} = data.model;
        context.strokeStyle = "#164b62";
        context.lineWidth = 1;
        context.strokeRect(cageNear, -cageWidth / 2, cageFar - cageNear, cageWidth);
    }
    context.restore();
}

function editMap() {
    drawMap($("map"), {pose: pose(), objects, selected, model, team: $("team").value});
}

function editSelection() {
    const item = objects.find(({id}) => id === selected);
    $("count").textContent = objects.length;
    $("selection").hidden = !item;
    $("empty-selection").hidden = !!item;
    for (const kind of types) {
        $("count-" + kind).textContent = objects.filter((obj) => obj.type === kind).length;
    }
    if (item) {
        $("selected-name").textContent = config.types[item.type][0] + " #" + item.id;
        $("item-x").value = item.x;
        $("item-y").value = item.y;
        $("item-angle").value = item.angle;
    }
    updateMapHelp();
    editMap();
}

function getPoint(event) {
    const rect = $("map").getBoundingClientRect();
    return [(event.clientX - rect.left) * mapSize / rect.width,
        (event.clientY - rect.top) * mapSize / rect.height]
        .map((value) => (value - mapMargin) / mapScale);
}

function resetObjects(items = []) {
    objects = items;
    selected = null;
    drag = null;
    editSelection();
}

function deleteSelected() {
    if (selected === null) return;
    objects = objects.filter(({id}) => id !== selected);
    selected = null;
    drag = null;
    editSelection();
}

function updateMapHelp() {
    let instructions = "拖动物块摆放。原点在左上角，X 向右，Y 向下。";
    if (tool) {
        instructions = "在地图上点击添加，可连续放置。";
    } else if (!objects.length && $("tools").hidden) {
        instructions = "选择「按题目布置」或「自由放置」添加物块。";
    }
    if (selected !== null) instructions += " 按 Delete 删除选中物块。";
    $("map-help").textContent = instructions;
}

function selectTool(kind) {
    tool = kind;
    for (const button of $("tools").children) {
        button.setAttribute("aria-pressed", String(Number(button.dataset.kind) === kind));
    }
    updateMapHelp();
}

function setFreePlacement(enabled) {
    $("tools").hidden = !enabled;
    $("free-placement").setAttribute("aria-expanded", String(enabled));
    selectTool(0);
}

function setupEditor(setup) {
    config = setup;
    Object.assign(model, config.model);
    for (const [key, value] of Object.entries(model)) {
        $(key).value = value;
        $(key).oninput = () => {
            if ($(key).validity.valid && $(key).value !== "") model[key] = $(key).valueAsNumber;
            editMap();
        };
    }
    $("heading").value = config.starts[0][2];
    $("start").onchange = () => {
        $("heading").value = config.starts[Number($("start").value)][2];
        editMap();
    };
    $("team").onchange = editMap;
    $("heading").oninput = editMap;
    for (const kind of [0, ...types]) {
        const button = document.createElement("button");
        button.textContent = kind ? "放置" + config.types[kind][0] : "选择 / 拖动";
        button.dataset.kind = kind;
        button.setAttribute("aria-pressed", String(!kind));
        button.onclick = () => selectTool(kind);
        $("tools").append(button);
        if (!kind) continue;
        const counter = document.createElement("span");
        const dot = document.createElement("i");
        dot.className = "dot";
        dot.style.background = colors[kind];
        const qty = document.createElement("strong");
        qty.id = "count-" + kind;
        counter.append(dot, config.types[kind][0] + " ", qty);
        $("counts").append(counter);
    }
    $("source-path").textContent = config.source;
    $("map").onpointerdown = (event) => {
        const [x, y] = getPoint(event);
        if (x < 0 || y < 0 || x > 300 || y > 300) return;
        $("map").focus({preventScroll: true});
        if (tool) {
            if (objects.length >= 100) return error("地图最多可放置 100 个物块。");
            const ids = new Set(objects.map(({id}) => id));
            let id = 1;
            while (ids.has(id)) id++;
            objects.push({id, type: tool, x: +x.toFixed(1), y: +y.toFixed(1), angle: 0});
            selected = id;
            error();
        } else {
            const item = [...objects].reverse()
                .map((obj) => ({obj, distance: Math.hypot(x - obj.x, y - obj.y)}))
                .filter(({obj, distance}) => distance <= (obj.type === 3 ? 5 : 3.5))
                .sort((a, b) => a.distance - b.distance)[0]?.obj;
            selected = item?.id ?? null;
            if (item) {
                drag = {item, dx: x - item.x, dy: y - item.y};
                $("map").setPointerCapture(event.pointerId);
            }
        }
        editSelection();
    };
    $("map").onpointermove = (event) => {
        if (!drag) return;
        const [x, y] = getPoint(event);
        drag.item.x = +clamp(x - drag.dx, 0, 300).toFixed(1);
        drag.item.y = +clamp(y - drag.dy, 0, 300).toFixed(1);
        editSelection();
    };
    $("map").onlostpointercapture = () => { drag = null; };
    for (const key of ["x", "y", "angle"]) {
        $("item-" + key).onchange = (event) => {
            const item = objects.find(({id}) => id === selected);
            if (item && event.target.validity.valid && event.target.value !== "") item[key] = event.target.valueAsNumber;
            editSelection();
        };
    }
    $("delete").onclick = deleteSelected;
    document.addEventListener("keydown", (event) => {
        if (event.key !== "Delete" || event.defaultPrevented || event.isComposing ||
            event.ctrlKey || event.altKey || event.metaKey || event.shiftKey ||
            $("editor").hidden || selected === null) return;
        const target = event.target;
        if (target instanceof Element &&
            (target.closest("input, textarea, select, button") || target.isContentEditable)) return;
        event.preventDefault();
        deleteSelected();
    });
    $("preset").onclick = () => {
        if (objects.length && !window.confirm("用题目的 20 个物块覆盖当前摆放？")) return;
        setFreePlacement(false);
        resetObjects(structuredClone(config.objects));
    };
    $("free-placement").onclick = () => {
        if ($("tools").hidden) setFreePlacement(true);
    };
    $("clear").onclick = () => resetObjects();
    $("connection").textContent = "本机 · 已连接";
    resetObjects();
}

function makeCard(key) {
    const card = document.createElement("article");
    card.className = "panel card";
    card.innerHTML =
        '<h2 class="label"></h2><p class="stage"></p><p class="phase numeric"></p>' +
        '<div class="map-frame"><canvas aria-label="小车轨迹"></canvas></div>' +
        '<dl class="metrics"><div><dt>左 / 右轮 cm/s</dt><dd class="speed"></dd></div>' +
        '<div><dt>前框</dt><dd class="held"></dd></div><div><dt>当前视觉目标</dt><dd class="target"></dd></div></dl>' +
        '<p class="warning" hidden></p>' +
        '<details open><summary>阶段记录</summary><p>仿真器根据源码状态变化生成，属于运行观察记录。</p><ul class="events"></ul></details>' +
        '<details><summary>模拟相机检测框</summary><canvas class="camera" aria-label="模拟相机检测框"></canvas>' +
        '<p class="camera-info"></p></details>' +
        '<details open><summary>任务代码串口输出</summary>' +
        '<p>这里显示任务及其调用模块打印的内容。上电 start! 和串口故障 usart_error 请在实车串口助手查看。</p>' +
        '<p class="logs-empty">本次运行尚无任务串口输出。</p><ul class="logs"></ul></details>';
    $("results").append(card);
    cards.set(key, card);
    return card;
}

function drawCamera(canvas, boxes, target) {
    canvas.width = 640;
    canvas.height = 480;
    const ctx = canvas.getContext("2d");
    ctx.fillStyle = "#111b24";
    ctx.fillRect(0, 0, 640, 480);
    ctx.beginPath();
    ctx.moveTo(360, 0);
    ctx.lineTo(360, 480);
    ctx.strokeStyle = "#3b5967";
    ctx.stroke();
    ctx.font = "23px system-ui";
    for (const [kind, id, x, y, w, h] of boxes) {
        ctx.strokeStyle = ctx.fillStyle = id === target ? "#fff480" : colors[kind];
        ctx.lineWidth = id === target ? 5 : 2;
        ctx.strokeRect(x - w / 2, y - h / 2, w, h);
        if (id === target) ctx.fillText(String(kind), x, Math.max(24, y - h / 2 - 5));
    }
}

function drawList(list, entries) {
    const newest = entries[0];
    const signature = newest ? String(newest.ms) + newest.message + entries.length : "";
    if (list.dataset.updated === signature) return;
    list.dataset.updated = signature;
    list.replaceChildren(...entries.map(({ms, message}) => {
        const item = document.createElement("li");
        const stamp = document.createElement("time");
        stamp.textContent = time(ms);
        item.append(stamp, message);
        return item;
    }));
}

function render(result) {
    for (const [key, data] of Object.entries(result.runs)) {
        const card = cards.get(key) || makeCard(key);
        const field = (name) => card.querySelector("." + name);
        field("label").textContent = data.label;
        field("stage").textContent = data.stage;
        field("phase").textContent = "状态 " + data.number + " · " + data.state;
        field("speed").textContent = data.left.toFixed(1) + " / " + data.right.toFixed(1);
        field("held").textContent = (data.lowered ? "落框" : "抬框") + " · " + data.held.length + " 件";
        const target = data.boxes.find((box) => box[1] === data.target);
        field("target").textContent = target ? "#" + target[1] + " (" + target[2] + ", " + target[3] + ")" : "—";
        const warnings = [];
        if (data.outside) warnings.push("小车中心已越过地图边界。");
        if (data.totalBoxes > data.count) warnings.push("本帧检测 " + data.totalBoxes + " 条，协议仅保留 " + data.count + " 条。");
        field("warning").hidden = !warnings.length;
        field("warning").textContent = warnings.join(" ");
        field("camera-info").textContent = "640 × 480 · 帧 " + data.frame + " · 视角 " + data.view + " · 上报 " + data.count + " 条";
        drawMap(card.querySelector("canvas"), {...data, model, team: $("team").value});
        drawCamera(field("camera"), data.boxes, data.target);
        drawList(field("events"), data.events);
        drawList(field("logs"), data.logs);
        field("logs-empty").hidden = data.logs.length > 0;
    }
    const list = Object.values(result.runs);
    if (list.length) $("clock").textContent = "仿真时间 " + time(list[0].ms);
    for (const [key, message] of Object.entries(result.errors)) {
        if (cards.has(key)) cards.get(key).remove();
        const failure = document.createElement("p");
        failure.className = "error";
        failure.textContent = message;
        $("results").append(failure);
        cards.delete(key);
    }
    if (!list.length) pause();
}

function pause() {
    playing = false;
    clearTimeout(playbackTimer);
    $("toggle").textContent = "继续";
    $("step").disabled = busy;
}

async function advance(steps) {
    if (busy || session === undefined) return;
    busy = true;
    $("step").disabled = true;
    try {
        render(await api("step", {session, steps}));
    } catch (exc) {
        pause();
        error(exc.message);
    } finally {
        busy = false;
        $("step").disabled = playing;
    }
}

async function pump() {
    if (!playing || session === undefined) return;
    const then = performance.now();
    await advance(10 * Number($("rate").value));
    if (playing) playbackTimer = setTimeout(pump, Math.max(0, 100 - (performance.now() - then)));
}

function play() {
    if (!cards.size || playing) return;
    playing = true;
    $("toggle").textContent = "暂停";
    $("step").disabled = true;
    pump();
}

$("run").onclick = async () => {
    if (["heading", ...Object.keys(model)].some((key) => !$(key).validity.valid || $(key).value === "")) {
        return error("请检查朝向及理想模型参数的输入范围。");
    }
    error();
    $("run").disabled = true;
    $("run").textContent = "编译中…";
    try {
        const result = await api("start", {objects, pose: pose(), team: $("team").value, model});
        session = result.session;
        $("editor").hidden = true;
        $("live").hidden = false;
        cards.clear();
        $("results").replaceChildren();
        $("clock").textContent = "仿真时间 0.00 s";
        render(result);
        play();
    } catch (exc) {
        error(exc.message);
    } finally {
        $("run").textContent = "编译并运行";
        $("run").disabled = false;
    }
};
$("toggle").onclick = () => playing ? pause() : play();
$("step").onclick = () => advance(4);
$("export").onclick = async () => {
    const button = $("export");
    button.disabled = true;
    try {
        const report = await api("export", {session});
        const file = new Blob([JSON.stringify(report, null, 2) + "\n"], {type: "application/json"});
        const download = document.createElement("a");
        const stamp = new Date().toISOString().replace(/[:.]/g, "-");
        const url = URL.createObjectURL(file);
        download.href = url;
        download.download = "rescue-sim-log-" + stamp + ".json";
        document.body.append(download);
        download.click();
        download.remove();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    } catch (exc) {
        error(exc.message);
    } finally {
        button.disabled = false;
    }
};
$("reset").onclick = async () => {
    pause();
    $("reset").disabled = true;
    try {
        await api("stop", {session});
    } catch (exc) {
        error(exc.message);
    } finally {
        session = undefined;
        $("reset").disabled = false;
        $("live").hidden = true;
        $("editor").hidden = false;
    }
};
$("run").disabled = true;
api("setup").then((data) => {
    setupEditor(data);
    $("run").disabled = false;
}).catch((exc) => {
    $("connection").textContent = "连接失败";
    error(exc.message);
});

