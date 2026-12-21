/*
 * SmartEV Mission Replay
 *
 * Reads a telemetry CSV written by the simulation (and optionally its run log)
 * and replays it second by second. Plain JavaScript, no libraries, no server.
 *
 * The page only reads files the user chooses: it has no way to send anything
 * to the simulation, so it cannot influence a run or its safety decisions.
 * Values that are not in the file are shown as N/A, never guessed.
 */
"use strict";

/* ------------------------------------------------------------------ */
/* Constants that mirror the simulation                                */
/* ------------------------------------------------------------------ */

const REQUIRED = ["time", "state", "speed_kmh", "target_kmh"];

/* Columns that must hold numbers when they are present and not empty. */
const NUMERIC = [
    "time", "speed_kmh", "target_kmh", "pwm_percent", "brake_kmh_per_s",
    "soc_percent", "battery_temp_c", "coolant_temp_c", "fan", "row", "column",
    "priority", "driver_kmh", "distance_m", "v2v_active", "can_accepted",
    "can_rejected", "can_not_authentic", "can_stale", "can_duplicate",
    "can_flooded", "speed_implausible", "v2v_dropped", "dtc_count",
    "route_moves_left", "route_exists", "arrived"
];

const SENSORS = [
    ["speed", "Speed"], ["lidar", "LiDAR"], ["camera", "Camera"],
    ["closing", "Closing speed"], ["battery_temp", "Battery temp"],
    ["coolant", "Coolant"], ["health", "Overall"]
];

/* WARN_* bits from include/vehicle.h */
const WARNINGS = [
    "OVERSPEED", "LOW BATTERY", "OBSTACLE", "V2V", "COOLANT HOT",
    "BATTERY HOT", "FAULT CODE", "SECURITY", "SENSOR", "BATTERY EMPTY",
    "SENSOR LOST"
];

/* SafetyPriority from include/safety.h: 1 is the most important. */
const PRIORITIES = ["", "battery fault", "obstacle", "V2V warning",
                    "low battery", "driver"];

const STATE_COLOURS = {
    CRUISE: "#36d07c", SLOW: "#f2b33d", BRAKE: "#ff8a4c", STOPPED: "#ff5d5d"
};

const GRID = 8;                      /* GRID_SIZE in include/navigation.h */
const MAX_FILE_BYTES = 20 * 1024 * 1024;

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

const app = {
    header: [],
    index: {},          /* column name -> position */
    rows: [],           /* arrays of strings, one per second */
    fileName: "",
    log: null,          /* parsed run log, or null */
    logName: "",
    derived: [],        /* events derived from the telemetry */
    current: 0,         /* row index shown */
    playing: false,
    timer: 0,
    rate: 4
};

const $ = (id) => document.getElementById(id);

/* ------------------------------------------------------------------ */
/* CSV                                                                 */
/* ------------------------------------------------------------------ */

/*
 * Split CSV text into records (RFC 4180: quoted fields may hold commas,
 * doubled quotes and line breaks). Each record remembers its line number.
 * Throws an Error with a line number for an unterminated quote.
 */
function parseCsv(text) {
    const records = [];
    let field = "";
    let record = [];
    let quoted = false;
    let line = 1;
    let recordLine = 1;
    let fieldStart = true;

    for (let i = 0; i < text.length; i++) {
        const ch = text[i];

        if (quoted) {
            if (ch === '"') {
                if (text[i + 1] === '"') { field += '"'; i++; }
                else quoted = false;
            } else {
                if (ch === "\n") line++;
                field += ch;
            }
            continue;
        }

        if (ch === '"' && fieldStart) {
            quoted = true;
            fieldStart = false;
        } else if (ch === ",") {
            record.push(field);
            field = "";
            fieldStart = true;
        } else if (ch === "\n" || ch === "\r") {
            if (ch === "\r" && text[i + 1] === "\n") i++;
            record.push(field);
            records.push({ line: recordLine, fields: record });
            record = [];
            field = "";
            fieldStart = true;
            line++;
            recordLine = line;
        } else if (ch === '"') {
            throw new Error(`Line ${line}: a quote inside an unquoted field.`);
        } else {
            field += ch;
            fieldStart = false;
        }
    }

    if (quoted)
        throw new Error(`Line ${recordLine}: a quoted field is never closed.`);
    if (field !== "" || record.length > 0) {
        record.push(field);
        records.push({ line: recordLine, fields: record });
    }

    /* Blank lines (a trailing newline, an empty last line) are not rows. */
    return records.filter((r) => !(r.fields.length === 1 && r.fields[0] === ""));
}

/*
 * Check a parsed file. Returns { header, rows, missing } or throws an Error
 * whose message lists what is wrong, with line numbers.
 */
function validate(records) {
    if (records.length === 0)
        throw new Error("The file is empty.");

    const header = records[0].fields.map((name) => name.trim());
    const index = {};
    header.forEach((name, i) => { index[name] = i; });

    const absent = REQUIRED.filter((name) => !(name in index));
    if (absent.length > 0)
        throw new Error(
            "This does not look like a SmartEV telemetry file: the first line " +
            `has no column ${absent.map((n) => `"${n}"`).join(", ")}.\n` +
            "Create one with ./run.sh --csv and open data/telemetry.csv.");

    if (records.length === 1)
        throw new Error("The file has a header but no data rows.");

    const problems = [];
    const rows = [];
    let lastTime = -1;

    for (let r = 1; r < records.length && problems.length < 6; r++) {
        const { line, fields } = records[r];

        if (fields.length !== header.length) {
            problems.push(`Line ${line}: ${fields.length} fields, but the ` +
                          `header has ${header.length}.`);
            continue;
        }

        for (const name of NUMERIC) {
            if (!(name in index))
                continue;
            const value = fields[index[name]];
            if (value !== "" && !Number.isFinite(Number(value)))
                problems.push(`Line ${line}: ${name} is "${value}", not a number.`);
        }
        if ("ttc_s" in index) {
            const ttc = fields[index.ttc_s];
            if (ttc !== "" && ttc !== "inf" && !Number.isFinite(Number(ttc)))
                problems.push(`Line ${line}: ttc_s is "${ttc}", not a number.`);
        }

        const time = Number(fields[index.time]);
        if (fields[index.time] === "" || !Number.isInteger(time) || time < 0)
            problems.push(`Line ${line}: time must be a whole number of seconds.`);
        else if (time <= lastTime)
            problems.push(`Line ${line}: time ${time} does not come after ${lastTime}.`);
        else
            lastTime = time;

        rows.push(fields);
    }

    if (problems.length > 0)
        throw new Error("The file cannot be replayed:\n" +
                        problems.slice(0, 5).join("\n") +
                        (problems.length > 5 ? "\n..." : ""));

    const known = ["time", "state", "reason", "speed_kmh", "target_kmh",
                   "pwm_percent", "soc_percent", "battery_temp_c",
                   "coolant_temp_c", "health", "priority", "can_rejected"];
    const missing = known.filter((name) => !(name in index));

    return { header, index, rows, missing };
}

/* ------------------------------------------------------------------ */
/* Reading values                                                      */
/* ------------------------------------------------------------------ */

/* Text of a column: undefined if the file has no such column, "" if empty. */
function raw(row, name) {
    if (row === undefined || !(name in app.index))
        return undefined;
    return row[app.index[name]];
}

/* A number, or null if the value is missing or empty. */
function num(row, name) {
    const text = raw(row, name);
    if (text === undefined || text === "")
        return null;
    const value = Number(text);
    return Number.isFinite(value) ? value : null;
}

function timeOf(i) { return num(app.rows[i], "time"); }

/* ------------------------------------------------------------------ */
/* Run log (optional)                                                  */
/* ------------------------------------------------------------------ */

function parseLog(text) {
    const events = [];
    const routes = [];          /* { t, cells: [[r,c],...] } */
    const closures = [];        /* { t, cell: [r,c] } */
    const pattern = /^\[t=\s*(\d+)\]\s+\[([A-Z0-9 ]+)\]\s?(.*)$/;

    for (const line of text.split(/\r?\n/)) {
        const m = pattern.exec(line);
        if (!m)
            continue;
        const t = Number(m[1]);
        const tag = m[2];
        const message = m[3];
        events.push({ t, tag, text: message, level: logLevel(tag, message) });

        if (tag === "NAV") {
            const route = /route: \d+ moves ((?:\(\d+,\d+\))+)/.exec(message);
            if (route) {
                const cells = [...route[1].matchAll(/\((\d+),(\d+)\)/g)]
                    .map((c) => [Number(c[1]), Number(c[2])]);
                routes.push({ t, cells });
            }
            const closed = /Road closed at \((\d+),(\d+)\)/.exec(message);
            if (closed)
                closures.push({ t, cell: [Number(closed[1]), Number(closed[2])] });
        }
    }
    return { events, routes, closures };
}

function logLevel(tag, message) {
    if (/FAIL|REJECTED|FLOOD|Fault code .* stored|ATTACK/i.test(message) ||
        tag === "ATTACKER" || tag === "FAULT")
        return "bad";
    if (tag === "SAFETY" || tag === "SECURITY" || tag === "HEALTH" ||
        tag === "PLAUSIBILITY" || tag === "DIAG")
        return "warn";
    if (tag === "V2V" || tag === "OTHER CAR")
        return "violet";
    if (tag === "CONTROLLER" || tag === "NAV")
        return "info";
    return "";
}

/* ------------------------------------------------------------------ */
/* Events derived from the telemetry when there is no log              */
/* ------------------------------------------------------------------ */

function deriveEvents() {
    const events = [];
    const add = (t, level, tag, text) => events.push({ t, level, tag, text });
    let previous;

    app.rows.forEach((row, i) => {
        const t = timeOf(i);

        if (i === 0) {
            add(t, "info", "START", `State ${raw(row, "state")}` +
                (raw(row, "reason") ? ` (${raw(row, "reason")})` : ""));
            previous = row;
            return;
        }

        const changed = (name) => raw(row, name) !== undefined &&
                                  raw(row, name) !== raw(previous, name);
        const grew = (name) => num(row, name) !== null &&
                               num(previous, name) !== null &&
                               num(row, name) > num(previous, name);
        const delta = (name) => (num(row, name) || 0) - (num(previous, name) || 0);

        if (changed("state") || changed("reason")) {
            const state = raw(row, "state");
            add(t, state === "STOPPED" || state === "BRAKE" ? "bad" : "info",
                "STATE", `${raw(previous, "state")} -> ${state}` +
                (raw(row, "reason") ? ` (${raw(row, "reason")})` : ""));
        }

        if (changed("warnings")) {
            const before = parseInt(raw(previous, "warnings"), 16) || 0;
            const after = parseInt(raw(row, "warnings"), 16) || 0;
            WARNINGS.forEach((name, bit) => {
                const mask = 1 << bit;
                if ((after & mask) && !(before & mask))
                    add(t, "warn", "WARNING", `${name} on`);
                else if (!(after & mask) && (before & mask))
                    add(t, "ok", "WARNING", `${name} off`);
            });
        }

        for (const [name, label] of SENSORS) {
            if (changed(name))
                add(t, raw(row, name) === "NORMAL" ? "ok" : "warn", "HEALTH",
                    `${label}: ${raw(previous, name)} -> ${raw(row, name)}`);
        }

        if (grew("can_rejected")) {
            const parts = [["can_not_authentic", "not authentic"],
                           ["can_stale", "old"], ["can_duplicate", "copy"],
                           ["can_flooded", "flood"]]
                .filter(([name]) => delta(name) > 0)
                .map(([name, label]) => `${delta(name)} ${label}`);
            add(t, "bad", "SECURITY", `${delta("can_rejected")} CAN frame(s) ` +
                `rejected${parts.length ? " (" + parts.join(", ") + ")" : ""}`);
        }
        if (grew("speed_implausible"))
            add(t, "warn", "PLAUSIBILITY", "Implausible speed reading ignored");
        if (changed("v2v_active"))
            add(t, "violet", "V2V", num(row, "v2v_active") ?
                "V2V speed limit active" : "V2V speed limit ended");
        if (grew("v2v_dropped"))
            add(t, "bad", "V2V", `${delta("v2v_dropped")} V2V packet(s) dropped`);
        if (changed("dtc_codes"))
            add(t, raw(row, "dtc_codes") ? "bad" : "ok", "DIAG",
                raw(row, "dtc_codes") ? `Fault codes: ${raw(row, "dtc_codes")}`
                                      : "Fault codes cleared");
        if (changed("fan"))
            add(t, "", "THERMAL", num(row, "fan") ? "Fan ON" : "Fan off");
        if (changed("media"))
            add(t, "", "MEDIA", `Music ${raw(row, "media")}`);
        if (grew("route_moves_left"))
            add(t, "info", "NAV", `Route replanned: ${raw(row, "route_moves_left")} moves`);
        if (changed("route_exists") && num(row, "route_exists") === 0)
            add(t, "bad", "NAV", "No route to the destination");
        if (changed("arrived") && num(row, "arrived"))
            add(t, "ok", "NAV", "Destination reached");

        previous = row;
    });
    return events;
}

/* ------------------------------------------------------------------ */
/* Loading                                                             */
/* ------------------------------------------------------------------ */

function showError(message) {
    const box = $("error");
    box.textContent = message;
    box.hidden = !message;
}

function showNotice(message) {
    const box = $("notice");
    box.textContent = message;
    box.hidden = !message;
}

function readFile(file) {
    return new Promise((resolve, reject) => {
        if (file.size > MAX_FILE_BYTES) {
            reject(new Error(`${file.name} is ${(file.size / 1048576).toFixed(1)} MB; ` +
                             "a SmartEV telemetry file is a few kB."));
            return;
        }
        const reader = new FileReader();
        reader.onload = () => resolve(String(reader.result));
        reader.onerror = () => reject(new Error(`${file.name} could not be read.`));
        reader.readAsText(file);
    });
}

/* Load CSV text. Keeps the previous replay if the new file is invalid. */
function loadCsv(text, name) {
    let parsed;
    try {
        if (text.charCodeAt(0) === 0xFEFF)
            text = text.slice(1);
        if (/\u0000/.test(text.slice(0, 4096)))
            throw new Error("This is not a text file.");
        parsed = validate(parseCsv(text));
    } catch (error) {
        showError(`${name}: ${error.message}`);
        return false;
    }

    pause();
    app.header = parsed.header;
    app.index = parsed.index;
    app.rows = parsed.rows;
    app.fileName = name;
    app.derived = deriveEvents();
    app.current = 0;

    showError("");
    showNotice(parsed.missing.length ?
        `This file has no column ${parsed.missing.join(", ")} ` +
        "(an older or edited file?). Those values are shown as N/A." : "");

    $("welcome").hidden = true;
    $("main").hidden = false;
    $("seek").max = String(app.rows.length - 1);
    updateFileInfo();
    renderAll();
    return true;
}

function loadLog(text, name) {
    const log = parseLog(text);
    if (log.events.length === 0) {
        showError(`${name}: no timed lines like "[t=005] [TAG] text" were ` +
                  "found. Choose logs/run.log from a SmartEV run.");
        return false;
    }
    showError("");
    app.log = log;
    app.logName = name;
    updateFileInfo();
    if (app.rows.length)
        renderAll();
    return true;
}

function updateFileInfo() {
    const parts = [];
    if (app.fileName) {
        const first = timeOf(0);
        const last = timeOf(app.rows.length - 1);
        parts.push(`${app.fileName}: ${app.rows.length} rows, ` +
                   `t = ${first}..${last} s, ${app.header.length} columns`);
    }
    if (app.logName)
        parts.push(`${app.logName}: ${app.log.events.length} events`);
    $("file-info").textContent = parts.join("\n") || "No file loaded";
}

/* ------------------------------------------------------------------ */
/* Playback                                                            */
/* ------------------------------------------------------------------ */

function seek(i) {
    if (!app.rows.length)
        return;
    app.current = Math.max(0, Math.min(app.rows.length - 1, i));
    renderAll();
}

function play() {
    if (!app.rows.length)
        return;
    if (app.current >= app.rows.length - 1)
        app.current = 0;
    app.playing = true;
    schedule();
    renderControls();
}

function pause() {
    app.playing = false;
    clearTimeout(app.timer);
    renderControls();
}

/* One timer per step: nothing runs while paused. */
function schedule() {
    clearTimeout(app.timer);
    app.timer = setTimeout(() => {
        if (!app.playing)
            return;
        if (app.current >= app.rows.length - 1) {
            pause();
            return;
        }
        seek(app.current + 1);
        schedule();
    }, 1000 / app.rate);
}

/* ------------------------------------------------------------------ */
/* Rendering                                                           */
/* ------------------------------------------------------------------ */

const NA = "N/A";

/* Set a value; missing values are shown dimmed as N/A. */
function setText(id, text, level) {
    const el = $(id);
    const missing = text === undefined || text === null || text === "";
    el.textContent = missing ? NA : text;
    el.className = missing ? "na" : (level || "");
}

function fixed(value, digits, unit) {
    return value === null ? null : value.toFixed(digits) + (unit || "");
}

function healthLevel(text) {
    return text === "NORMAL" ? "ok" : text === "DEGRADED" ? "warn" :
           text === "FAULT" ? "bad" : "";
}

function renderControls() {
    $("btn-play").innerHTML = app.playing ? "&#x23F8;" : "&#x25B6;";
    $("btn-play").title = app.playing ? "Pause (space)" : "Play (space)";
}

function renderAll() {
    renderControls();
    renderMetrics();
    renderTimeline();
    renderCharts();
    renderMap();
    renderEvents();
}

function renderMetrics() {
    const row = app.rows[app.current];
    const t = timeOf(app.current);
    const last = timeOf(app.rows.length - 1);

    $("seek").value = String(app.current);
    $("tick").textContent = `t = ${t} s / ${last}`;

    const state = raw(row, "state");
    const badge = $("state-badge");
    badge.textContent = state || NA;
    badge.className = "state-badge" + (state ? ` st-${state}` : "");

    /* Vehicle */
    const speed = num(row, "speed_kmh");
    setText("v-speed", fixed(speed, 1));
    $("v-speed-bar").style.width = speed === null ? "0" :
        `${Math.min(100, speed / 130 * 100)}%`;
    setText("v-target", fixed(num(row, "target_kmh"), 0, " km/h"));
    setText("v-driver", fixed(num(row, "driver_kmh"), 0, " km/h"));
    setText("v-pwm", fixed(num(row, "pwm_percent"), 0, " %"));
    const brake = num(row, "brake_kmh_per_s");
    setText("v-brake", brake === null ? null :
            brake > 0 ? `${brake.toFixed(0)} km/h/s` : "off",
            brake > 0 ? "warn" : "");
    setText("v-media", raw(row, "media"));

    /* Battery */
    const soc = num(row, "soc_percent");
    setText("b-soc", fixed(soc, 2), soc !== null && soc < 20 ? "bad" : "");
    const socBar = $("b-soc-bar");
    socBar.style.width = soc === null ? "0" : `${Math.max(0, Math.min(100, soc))}%`;
    socBar.style.background = soc === null ? "" :
        soc < 20 ? "var(--bad)" : soc < 40 ? "var(--warn)" : "var(--ok)";
    const btemp = num(row, "battery_temp_c");
    setText("b-btemp", fixed(btemp, 1, " °C"),
            btemp !== null && btemp > 60 ? "bad" : "");
    if (raw(row, "battery_temp_c") === "")
        setText("b-btemp", "no reading", "warn");
    const ctemp = num(row, "coolant_temp_c");
    setText("b-ctemp", fixed(ctemp, 1, " °C"),
            ctemp !== null && ctemp >= 95 ? "warn" : "");
    if (raw(row, "coolant_temp_c") === "")
        setText("b-ctemp", "no reading", "warn");
    const fan = num(row, "fan");
    setText("b-fan", fan === null ? null : fan ? "ON" : "off", fan ? "info" : "");
    const warnText = raw(row, "warnings");
    if (warnText === undefined || warnText === "") {
        setText("b-warn", null);
    } else {
        const bits = parseInt(warnText, 16) || 0;
        const names = WARNINGS.filter((_, bit) => bits & (1 << bit));
        setText("b-warn", names.length ? names.join(", ") : "none",
                names.length ? "warn" : "ok");
    }

    /* Sensor health */
    const health = $("health");
    health.replaceChildren();
    for (const [name, label] of SENSORS) {
        const dt = document.createElement("dt");
        const dd = document.createElement("dd");
        const value = raw(row, name);
        dt.textContent = label;
        dd.textContent = value ? value : NA;
        dd.className = value ? healthLevel(value) : "na";
        health.append(dt, dd);
    }

    /* Safety supervisor */
    setText("s-state", state);
    $("s-state").style.color = STATE_COLOURS[state] || "";
    setText("s-reason", raw(row, "reason"));
    const priority = num(row, "priority");
    setText("s-priority", priority === null ? null :
            `${priority}` + (PRIORITIES[priority] ? ` ${PRIORITIES[priority]}` : ""),
            priority !== null && priority <= 2 ? "bad" : "");
    const distance = num(row, "distance_m");
    setText("s-distance", raw(row, "distance_m") === "" ? "range lost" :
            fixed(distance, 1, " m"), raw(row, "distance_m") === "" ? "warn" : "");
    const ttcText = raw(row, "ttc_s");
    setText("s-ttc", ttcText === "inf" ? "not closing" :
            ttcText ? `${Number(ttcText).toFixed(2)} s` : ttcText === "" ? "unknown" : null,
            ttcText && ttcText !== "inf" && Number(ttcText) < 2 ? "bad" : "");
    const v2v = num(row, "v2v_active");
    setText("s-v2v", v2v === null ? null : v2v ? "active" : "none",
            v2v ? "violet" : "");

    /* Network and security */
    setText("n-accepted", raw(row, "can_accepted"));
    const rejected = num(row, "can_rejected");
    setText("n-rejected", raw(row, "can_rejected"), rejected ? "bad" : "");
    setText("n-auth", raw(row, "can_not_authentic"),
            num(row, "can_not_authentic") ? "bad" : "");
    const stale = raw(row, "can_stale");
    const duplicate = raw(row, "can_duplicate");
    setText("n-replay", stale === undefined || duplicate === undefined ? null :
            `${stale} / ${duplicate}`,
            (num(row, "can_stale") || num(row, "can_duplicate")) ? "bad" : "");
    setText("n-flood", raw(row, "can_flooded"), num(row, "can_flooded") ? "bad" : "");
    setText("n-implaus", raw(row, "speed_implausible"),
            num(row, "speed_implausible") ? "warn" : "");
    setText("n-v2vdrop", raw(row, "v2v_dropped"),
            num(row, "v2v_dropped") ? "bad" : "");
    const dtc = raw(row, "dtc_codes");
    setText("n-dtc", dtc === undefined ? null : dtc || "none", dtc ? "bad" : "ok");
}

/* ---- canvas helpers ---------------------------------------------- */

/* Size a canvas for its CSS box and the screen's pixel ratio. */
function prepare(canvas) {
    const ratio = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (canvas.width !== Math.round(width * ratio) ||
        canvas.height !== Math.round(height * ratio)) {
        canvas.width = Math.round(width * ratio);
        canvas.height = Math.round(height * ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    return { ctx, width, height };
}

function renderTimeline() {
    const canvas = $("timeline");
    const { ctx, width, height } = prepare(canvas);
    const n = app.rows.length;
    if (n === 0 || width === 0)
        return;
    const step = width / n;
    for (let i = 0; i < n; i++) {
        ctx.fillStyle = STATE_COLOURS[raw(app.rows[i], "state")] || "#3a4555";
        ctx.globalAlpha = i <= app.current ? 0.95 : 0.35;
        ctx.fillRect(i * step, 0, Math.ceil(step), height);
    }
    ctx.globalAlpha = 1;
    ctx.fillStyle = "#ffffff";
    ctx.fillRect((app.current + 0.5) * step - 1, 0, 2, height);
}

const CHARTS = [
    { id: "chart-speed", min: 0, max: 130, series: [
        ["target_kmh", "#36d07c", true], ["driver_kmh", "#7c8a9b", true],
        ["speed_kmh", "#3fb6ff", false]] },
    { id: "chart-motor", min: 0, max: 100, series: [
        ["pwm_percent", "#b48cff", true], ["brake_kmh_per_s", "#ff8a4c", true]] },
    { id: "chart-soc", min: 0, max: 100, series: [
        ["soc_percent", "#36d07c", false]] },
    { id: "chart-temp", min: null, max: null, series: [
        ["battery_temp_c", "#ff5d5d", false], ["coolant_temp_c", "#3fb6ff", false]] }
];

function renderCharts() {
    for (const chart of CHARTS)
        drawChart(chart);
}

function drawChart(chart) {
    const { ctx, width, height } = prepare($(chart.id));
    const n = app.rows.length;
    if (n === 0 || width === 0)
        return;

    const pad = { left: 36, right: 10, top: 8, bottom: 20 };
    const plotW = width - pad.left - pad.right;
    const plotH = height - pad.top - pad.bottom;

    /* Value range: fixed, or from the data (temperatures). */
    let min = chart.min;
    let max = chart.max;
    if (min === null || max === null) {
        const values = [];
        for (const [name] of chart.series)
            for (const row of app.rows) {
                const v = num(row, name);
                if (v !== null) values.push(v);
            }
        min = values.length ? Math.floor(Math.min(...values) / 10) * 10 - 5 : 0;
        max = values.length ? Math.ceil(Math.max(...values) / 10) * 10 + 5 : 100;
    } else {
        for (const [name] of chart.series)
            for (const row of app.rows) {
                const v = num(row, name);
                if (v !== null && v > max) max = Math.ceil(v / 10) * 10;
            }
    }

    const t0 = timeOf(0);
    const t1 = Math.max(timeOf(n - 1), t0 + 1);
    const x = (t) => pad.left + (t - t0) / (t1 - t0) * plotW;
    const y = (v) => pad.top + (1 - (v - min) / (max - min)) * plotH;

    /* Grid and labels */
    ctx.font = "10px ui-monospace, monospace";
    ctx.fillStyle = "#7c8a9b";
    ctx.strokeStyle = "#1c2733";
    ctx.lineWidth = 1;
    for (let k = 0; k <= 4; k++) {
        const v = min + (max - min) * k / 4;
        const yy = Math.round(y(v)) + 0.5;
        ctx.beginPath();
        ctx.moveTo(pad.left, yy);
        ctx.lineTo(width - pad.right, yy);
        ctx.stroke();
        ctx.textAlign = "right";
        ctx.fillText(v.toFixed(0), pad.left - 5, yy + 3);
    }
    ctx.textAlign = "center";
    const tickStep = (t1 - t0) > 40 ? 10 : 5;
    for (let t = Math.ceil(t0 / tickStep) * tickStep; t <= t1; t += tickStep)
        ctx.fillText(String(t), x(t), height - 6);

    /* Lines; a missing value breaks the line rather than inventing one. */
    const visible = chart.series.filter(([name]) => name in app.index);
    for (const [name, colour, stepped] of visible) {
        ctx.strokeStyle = colour;
        ctx.lineWidth = name === "speed_kmh" ? 2 : 1.5;
        ctx.beginPath();
        let pen = false;
        let lastY = 0;
        for (let i = 0; i < n; i++) {
            const v = num(app.rows[i], name);
            const t = timeOf(i);
            if (v === null) { pen = false; continue; }
            if (!pen) {
                ctx.moveTo(x(t), y(v));
                pen = true;
            } else {
                if (stepped) ctx.lineTo(x(t), lastY);
                ctx.lineTo(x(t), y(v));
            }
            lastY = y(v);
        }
        ctx.stroke();
    }

    if (visible.length === 0) {
        ctx.fillStyle = "#56606d";
        ctx.textAlign = "center";
        ctx.fillText("N/A: not in this file", pad.left + plotW / 2, pad.top + plotH / 2);
    }

    /* Cursor at the current second, with a dot on each line. */
    const tc = timeOf(app.current);
    ctx.strokeStyle = "rgba(255,255,255,0.7)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(Math.round(x(tc)) + 0.5, pad.top);
    ctx.lineTo(Math.round(x(tc)) + 0.5, pad.top + plotH);
    ctx.stroke();
    for (const [name, colour] of visible) {
        const v = num(app.rows[app.current], name);
        if (v === null) continue;
        ctx.fillStyle = colour;
        ctx.beginPath();
        ctx.arc(x(tc), y(v), 3.5, 0, Math.PI * 2);
        ctx.fill();
    }

    chart.toTime = (px) => t0 + (px - pad.left) / plotW * (t1 - t0);
}

function renderMap() {
    const canvas = $("map");
    const { ctx, width } = prepare(canvas);
    if (width === 0)
        return;
    const cell = width / GRID;
    const t = timeOf(app.current);
    const centre = ([r, c]) => [(c + 0.5) * cell, (r + 0.5) * cell];

    /* Streets */
    ctx.fillStyle = "#0d131a";
    ctx.fillRect(0, 0, width, width);
    ctx.strokeStyle = "#1c2733";
    for (let k = 0; k <= GRID; k++) {
        ctx.beginPath(); ctx.moveTo(k * cell, 0); ctx.lineTo(k * cell, width); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0, k * cell); ctx.lineTo(width, k * cell); ctx.stroke();
    }

    /* Planned route and closures from the log, as known at this second. */
    let route = null;
    if (app.log) {
        for (const r of app.log.routes)
            if (r.t <= t) route = r;
        ctx.strokeStyle = "#ff5d5d";
        ctx.lineWidth = 2;
        for (const closure of app.log.closures) {
            if (closure.t > t) continue;
            const [cx, cy] = centre(closure.cell);
            const s = cell * 0.3;
            ctx.beginPath();
            ctx.moveTo(cx - s, cy - s); ctx.lineTo(cx + s, cy + s);
            ctx.moveTo(cx + s, cy - s); ctx.lineTo(cx - s, cy + s);
            ctx.stroke();
        }
    }
    if (route) {
        ctx.strokeStyle = "rgba(54,208,124,0.7)";
        ctx.setLineDash([5, 4]);
        ctx.lineWidth = 2;
        ctx.beginPath();
        route.cells.forEach((c, k) => {
            const [px, py] = centre(c);
            if (k === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.setLineDash([]);
        const goal = centre(route.cells[route.cells.length - 1]);
        ctx.fillStyle = "#36d07c";
        ctx.fillRect(goal[0] - cell * 0.22, goal[1] - cell * 0.22, cell * 0.44, cell * 0.44);
    }

    /* Driven trail and the car */
    const hasPosition = "row" in app.index && "column" in app.index;
    if (hasPosition) {
        ctx.strokeStyle = "#3fb6ff";
        ctx.lineWidth = 3;
        ctx.beginPath();
        let pen = false;
        for (let i = 0; i <= app.current; i++) {
            const r = num(app.rows[i], "row");
            const c = num(app.rows[i], "column");
            if (r === null || c === null) { pen = false; continue; }
            const [px, py] = centre([r, c]);
            if (!pen) { ctx.moveTo(px, py); pen = true; } else ctx.lineTo(px, py);
        }
        ctx.stroke();

        const r = num(app.rows[app.current], "row");
        const c = num(app.rows[app.current], "column");
        if (r !== null && c !== null) {
            const [px, py] = centre([r, c]);
            ctx.fillStyle = STATE_COLOURS[raw(app.rows[app.current], "state")] || "#ffffff";
            ctx.beginPath();
            ctx.arc(px, py, cell * 0.28, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = "#0a0e13";
            ctx.lineWidth = 2;
            ctx.stroke();
        }
    }

    const row = app.rows[app.current];
    const moves = raw(row, "route_moves_left");
    $("m-route").textContent =
        num(row, "arrived") ? "destination reached" :
        num(row, "route_exists") === 0 ? "no route" :
        moves !== undefined && moves !== "" ? `${moves} moves to go` : "";
    $("m-note").textContent = !hasPosition ? "N/A: this file has no position columns." :
        app.log ? "Blue: driven. Dashed green: planned route. Red X: road closed." :
                  "Blue: driven. Add the run log to see the planned route and closures.";
}

function renderEvents() {
    const list = $("events");
    const t = timeOf(app.current);
    const source = app.log ? app.log.events : app.derived;
    $("log-source").textContent = app.log ? `from ${app.logName}` :
        "derived from telemetry changes (add the run log for all messages)";

    list.replaceChildren();
    let shown = 0;
    for (const event of source) {
        if (event.t > t)
            break;
        const li = document.createElement("li");
        const time = document.createElement("span");
        const tag = document.createElement("span");
        const text = document.createElement("span");
        time.className = "t";
        time.textContent = `t=${String(event.t).padStart(3, "0")}`;
        tag.className = "tag " + (event.level || "dim");
        tag.textContent = `[${event.tag}]`;
        text.textContent = event.text;
        li.append(time, tag, text);
        if (event.t === t)
            li.classList.add("now");
        li.addEventListener("click", () => { pause(); seekTime(event.t); });
        list.append(li);
        shown++;
    }
    if (shown === 0) {
        const li = document.createElement("li");
        li.className = "empty";
        li.textContent = "No events yet.";
        list.append(li);
    }
    list.scrollTop = list.scrollHeight;
}

function seekTime(t) {
    let best = 0;
    for (let i = 0; i < app.rows.length; i++)
        if (timeOf(i) <= t) best = i;
    seek(best);
}

/* ------------------------------------------------------------------ */
/* Wiring                                                              */
/* ------------------------------------------------------------------ */

function onFile(input, loader) {
    input.addEventListener("change", async () => {
        const file = input.files && input.files[0];
        if (!file)
            return;
        try {
            loader(await readFile(file), file.name);
        } catch (error) {
            showError(error.message);
        }
        input.value = "";           /* choosing the same file again reloads it */
    });
}

function init() {
    onFile($("csv-input"), loadCsv);
    onFile($("log-input"), loadLog);

    $("btn-play").addEventListener("click", () => app.playing ? pause() : play());
    $("btn-restart").addEventListener("click", () => { seek(0); play(); });
    $("btn-back").addEventListener("click", () => { pause(); seek(app.current - 1); });
    $("btn-fwd").addEventListener("click", () => { pause(); seek(app.current + 1); });
    $("btn-end").addEventListener("click", () => { pause(); seek(app.rows.length - 1); });
    $("seek").addEventListener("input", (e) => seek(Number(e.target.value)));
    $("rate").addEventListener("change", (e) => {
        app.rate = Number(e.target.value);
        if (app.playing) schedule();
    });

    $("timeline").addEventListener("click", (e) => {
        const box = e.currentTarget.getBoundingClientRect();
        seek(Math.floor((e.clientX - box.left) / box.width * app.rows.length));
    });
    for (const chart of CHARTS) {
        const canvas = $(chart.id);
        const jump = (e) => {
            if (!chart.toTime) return;
            const box = canvas.getBoundingClientRect();
            seekTime(Math.round(chart.toTime(e.clientX - box.left)));
        };
        canvas.addEventListener("mousedown", (e) => { pause(); jump(e); });
        canvas.addEventListener("mousemove", (e) => { if (e.buttons & 1) jump(e); });
    }

    document.addEventListener("keydown", (e) => {
        if (!app.rows.length || e.target.tagName === "SELECT" ||
            (e.target.tagName === "INPUT" && e.target.type !== "range"))
            return;
        const keys = {
            " ": () => app.playing ? pause() : play(),
            ArrowLeft: () => { pause(); seek(app.current - 1); },
            ArrowRight: () => { pause(); seek(app.current + 1); },
            Home: () => seek(0),
            End: () => { pause(); seek(app.rows.length - 1); }
        };
        if (keys[e.key]) {
            e.preventDefault();
            keys[e.key]();
        }
    });

    /* Redraw the canvases only when the window size really changes. */
    let pending = false;
    window.addEventListener("resize", () => {
        if (pending || !app.rows.length) return;
        pending = true;
        requestAnimationFrame(() => {
            pending = false;
            renderTimeline(); renderCharts(); renderMap();
        });
    });
}

init();

/* For automated checks: load text without the file dialog. */
window.smartevReplay = { loadCsv, loadLog, seek, play, pause, state: app };
