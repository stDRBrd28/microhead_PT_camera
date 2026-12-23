// micro PTZ web UI (no build step, no framework)
"use strict";

const $ = (id) => document.getElementById(id);
const MODE_JA = { idle: "停止", move: "移動中", vel: "操作中", sleep: "待機", fault: "異常" };
const FLAG_JA = { driver_fault: "ドライバ異常", stall_pan: "パン拘束", stall_tilt: "チルト拘束", sensor_pan: "パンセンサ",
  sensor_tilt: "チルトセンサ", limit: "可動端", not_calibrated: "未校正" };

let info = { hfov: 66, vfov: 40, limits: { pan: [-170, 170], tilt: [-20, 75] }, settings: { speed: 30, invert: false } };
let state = null;
let presets = [];
let ws = null;

// ------------------------------------------------------------------ helpers
async function api(path, method = "GET", body) {
  const r = await fetch(path, { method, headers: body ? { "Content-Type": "application/json" } : {}, body: body ? JSON.stringify(body) : undefined });
  if (r.status === 401) { location.href = "/login"; throw new Error("login"); }
  const data = r.headers.get("content-type")?.includes("json") ? await r.json() : null;
  if (!r.ok) {
    let d = data?.detail;
    if (Array.isArray(d)) d = d.map((x) => x.msg).join(", ");
    throw new Error(d || r.statusText);
  }
  return data;
}

let toastTimer = 0;
function toast(msg, kind = "error") {
  const t = $("toast");
  t.textContent = msg;
  t.className = "toast" + (kind === "info" ? " info" : "");
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => (t.hidden = true), 3500);
}
const guard = (fn) => async (...a) => { try { await fn(...a); } catch (e) { if (e.message !== "login") toast(translate(e.message)); } };
function translate(m) {
  if (m.includes("privacy")) return "プライバシーモード中は動かせません";
  if (m.includes("not connected") || m.includes("no reply")) return "本体（RP2040）と通信できません";
  if (m.includes("FAULT")) return "異常で停止中です（設定 → 異常を解除）";
  if (m.includes("LIMIT")) return "可動範囲の外です";
  if (m.includes("at least 2")) return "巡回にはプリセットが2つ以上必要です";
  if (m.includes("still recording")) return "録画中です。終わってから操作してください";
  if (m.includes("no channel")) return "通知の送り先がオンになっていません";
  if (m.includes("time must be")) return "時刻は 00:00 の形で入れてください";
  if (m.includes("must start with http")) return "URL は http:// か https:// で始めてください";
  return m;
}
const fmt = (v) => (v >= 0 ? "+" : "") + v.toFixed(1) + "°";

// ------------------------------------------------------------------ video: WebRTC (H.264) or MJPEG
// "auto" tries WebRTC first and falls back to MJPEG if it cannot connect. The choice is kept per device.
const vid = { mode: localStorage.getItem("vidMode") || "auto", kind: null, pc: null, loc: null, gen: 0,
  stats: null, statTimer: 0, retry: 0, rtcFailed: false, rtcWhy: "", hiddenTimer: 0 };
$("vidMode").value = vid.mode;
$("vidMode").onchange = () => {
  vid.mode = $("vidMode").value;
  localStorage.setItem("vidMode", vid.mode);
  vid.rtcFailed = false;
  if (!state?.privacy) startVideo();
};
const wantRtc = () => vid.mode === "webrtc" || (vid.mode === "auto" && info.webrtc?.available && !vid.rtcFailed);
const viewEl = () => (vid.kind === "rtc" ? $("rtc") : $("video"));

function startVideo() {
  stopVideo();
  if (document.hidden) return;                          // callers check privacy mode
  $("noVideo").hidden = false;
  if (wantRtc()) startRtc(); else startMjpeg();
}
function stopVideo() {
  vid.gen++;
  clearTimeout(vid.retry); clearInterval(vid.statTimer);
  $("video").removeAttribute("src");
  if (vid.pc) { vid.pc.close(); vid.pc = null; }
  if (vid.loc) { fetch(vid.loc, { method: "DELETE" }).catch(() => {}); vid.loc = null; }
  $("rtc").srcObject = null;
  vid.kind = null; vid.stats = null;
  $("hudStream").hidden = true;
}

function startMjpeg() {
  vid.kind = "mjpeg";
  $("rtc").hidden = true; $("video").hidden = false;
  $("video").src = "/stream?t=" + Date.now();
  showStreamHud();
}
$("video").addEventListener("load", () => ($("noVideo").hidden = true));
$("video").addEventListener("error", () => {
  if (state?.privacy || vid.kind !== "mjpeg" || !$("video").getAttribute("src")) return;
  $("noVideo").hidden = false;
  clearTimeout(vid.retry);
  vid.retry = setTimeout(() => { if (!state?.privacy) startVideo(); }, 2000);
});

async function startRtc() {
  const gen = vid.gen, el = $("rtc");
  vid.kind = "rtc";
  vid.serverGen = info.webrtc?.gen;                     // MediaMTX instance this connection belongs to
  $("video").hidden = true; el.hidden = false;
  showStreamHud("WebRTC 接続中…");
  const pc = new RTCPeerConnection({ iceServers: info.webrtc?.ice || [] });
  vid.pc = pc;
  pc.addTransceiver("video", { direction: "recvonly" });
  pc.ontrack = (e) => { el.srcObject = e.streams[0] || new MediaStream([e.track]); };
  pc.onconnectionstatechange = () => {
    if (gen !== vid.gen) return;
    const st = pc.connectionState;
    if (st === "failed" || st === "closed") rtcFailed("connection " + st);
    else if (st === "disconnected") setTimeout(() => { if (gen === vid.gen && pc.connectionState === "disconnected") rtcFailed("disconnected"); }, 4000);
  };
  try {
    await pc.setLocalDescription(await pc.createOffer());
    await iceGathered(pc, 1500);                         // send all our candidates with the offer (no trickle)
    if (gen !== vid.gen) return;
    const r = await fetch("/api/webrtc/whep", { method: "POST", headers: { "Content-Type": "application/sdp" }, body: pc.localDescription.sdp });
    if (r.status === 401) { location.href = "/login"; return; }
    if (r.status !== 201) {
      let d = r.statusText;
      try { d = (await r.json()).detail || d; } catch { /* not JSON */ }
      throw new Error(d);
    }
    const answer = await r.text(), loc = r.headers.get("Location");
    if (gen !== vid.gen) { if (loc) fetch(loc, { method: "DELETE" }).catch(() => {}); return; }
    vid.loc = loc;
    await pc.setRemoteDescription({ type: "answer", sdp: answer });
  } catch (e) {
    if (gen === vid.gen) rtcFailed(e.message || String(e));
    return;
  }
  vid.retry = setTimeout(() => { if (gen === vid.gen && !(el.videoWidth > 0)) rtcFailed("no picture"); }, 15000);
  vid.statTimer = setInterval(() => rtcStats(gen).catch(() => {}), 2000);
}
$("rtc").addEventListener("loadeddata", () => { if (vid.kind === "rtc") { $("noVideo").hidden = true; drawOverlay(); } });
$("rtc").addEventListener("resize", drawOverlay);

function iceGathered(pc, ms) {
  if (pc.iceGatheringState === "complete") return Promise.resolve();
  return new Promise((res) => {
    const t = setTimeout(res, ms);
    pc.addEventListener("icegatheringstatechange", () => { if (pc.iceGatheringState === "complete") { clearTimeout(t); res(); } });
  });
}

function rtcFailed(why) {
  const worked = !!vid.stats?.frames;
  console.warn("WebRTC:", why);
  stopVideo();
  if (state?.privacy) return;
  vid.rtcWhy = why;
  if (vid.mode === "auto" && !worked) {                 // never got a picture: use MJPEG on this device
    vid.rtcFailed = true;
    startVideo();
    return;
  }
  $("noVideo").hidden = false;                          // it was working (Wi-Fi hiccup, server restart): reconnect
  vid.retry = setTimeout(() => { if (!state?.privacy) startVideo(); }, worked ? 1000 : 3000);
}

async function rtcStats(gen) {
  if (gen !== vid.gen || !vid.pc) return;
  let ib = null;
  (await vid.pc.getStats()).forEach((x) => { if (x.type === "inbound-rtp" && x.kind === "video") ib = x; });
  if (!ib || gen !== vid.gen) return;
  const prev = vid.stats;
  const kbps = prev ? ((ib.bytesReceived - prev.bytes) * 8) / (ib.timestamp - prev.t) : 0;      // bytes*8/ms
  const frames = ib.framesDecoded || 0;
  const stalled = prev && frames === prev.frames ? (prev.stalled || 0) + 1 : 0;
  vid.stats = { t: ib.timestamp, bytes: ib.bytesReceived, frames, kbps, fps: ib.framesPerSecond || 0, stalled,
    delay: ib.jitterBufferEmittedCount ? ib.jitterBufferDelay / ib.jitterBufferEmittedCount : null };
  showStreamHud();
  if (frames && stalled >= 3) rtcFailed("stalled");     // no new picture for 6 s
}

function showStreamHud(text) {
  const h = $("hudStream"), s = vid.stats;
  if (text) h.textContent = text;
  else if (vid.kind === "rtc") h.textContent = s?.frames ? `H.264 ${(s.kbps / 1000).toFixed(1)} Mbps · ${Math.round(s.fps)} fps` : "WebRTC 接続中…";
  else if (vid.kind === "mjpeg") h.textContent = vid.mode === "auto" && vid.rtcFailed ? "MJPEG（WebRTC 不可）" : "MJPEG";
  h.title = vid.rtcWhy ? "WebRTC: " + vid.rtcWhy : "";
  h.hidden = !vid.kind;
}

// stop the video when the page has been in the background for a while (saves the Pi and the phone)
document.addEventListener("visibilitychange", () => {
  clearTimeout(vid.hiddenTimer);
  if (document.hidden) vid.hiddenTimer = setTimeout(() => { if (document.hidden) stopVideo(); }, 30000);
  else if (!vid.kind && state && !state.privacy) startVideo();
});

// image rectangle inside the stage (object-fit: contain) and coordinate conversions
function imageRect() {
  const el = viewEl(), r = $("stage").getBoundingClientRect();
  const iw = el.naturalWidth || el.videoWidth || 16, ih = el.naturalHeight || el.videoHeight || 9;
  const s = Math.min(r.width / iw, r.height / ih);
  const w = iw * s, h = ih * s;
  return { left: r.left + (r.width - w) / 2, top: r.top + (r.height - h) / 2, w, h, stage: r };
}
// the raw picture is upside down when hanging from the ceiling or with the module fitted upside down, not with both
const rotated = () => !!info.settings.invert !== !!info.settings.cam_flip;
function toCam(clientX, clientY) {                        // client px -> frame of the head 0..1 (however the module sits)
  const q = imageRect();
  let x = (clientX - q.left) / q.w, y = (clientY - q.top) / q.h;
  if (info.settings.invert) { x = 1 - x; y = 1 - y; }
  return [x, y];
}

// click = bring that point to the centre; drag = draw a box around something to follow
let drag = null;
$("stage").addEventListener("pointerdown", (ev) => {
  if (state?.privacy || ev.button !== 0) return;
  $("stage").setPointerCapture(ev.pointerId);
  drag = { x0: ev.clientX, y0: ev.clientY, x1: ev.clientX, y1: ev.clientY };
});
$("stage").addEventListener("dragstart", (ev) => ev.preventDefault());
$("stage").addEventListener("pointercancel", () => { drag = null; drawOverlay(); });
$("stage").addEventListener("pointermove", (ev) => {
  if (!drag) return;
  drag.x1 = ev.clientX; drag.y1 = ev.clientY;
  drawOverlay();
});
$("stage").addEventListener("pointerup", guard(async (ev) => {
  if (!drag) return;
  const d = drag; drag = null;
  drawOverlay();
  const moved = Math.hypot(d.x1 - d.x0, d.y1 - d.y0) > 12;
  if (moved || drawMode) {
    if (!moved) return;
    const [ax, ay] = toCam(d.x0, d.y0), [bx, by] = toCam(d.x1, d.y1);
    const box = [Math.min(ax, bx), Math.min(ay, by), Math.max(ax, bx), Math.max(ay, by)].map((v) => Math.max(0, Math.min(1, v)));
    setDrawMode(false);
    await api("/api/track", "POST", { mode: "select", box });
    return;
  }
  const [x, y] = toCam(ev.clientX, ev.clientY);
  if (x < 0 || x > 1 || y < 0 || y > 1) return;
  const r = $("stage").getBoundingClientRect(), m = $("clickMark");
  m.style.left = ev.clientX - r.left + "px";
  m.style.top = ev.clientY - r.top + "px";
  m.classList.remove("go"); void m.offsetWidth; m.classList.add("go");
  await api("/api/center", "POST", { x, y });
}));

// ------------------------------------------------------------------ tracking
const TRACK_JA = { off: "オフ", motion: "動体", person: "人物", face: "顔", select: "指定" };
let drawMode = false;
function setDrawMode(on) {
  drawMode = on;
  $("stage").classList.toggle("drawing", on);
  if (on) { $("trackText").textContent = "映像の上で、追う対象をドラッグで囲んでください"; $("trackText").className = "track-text warn"; }
}
document.querySelectorAll("#trackModes button").forEach((b) => {
  b.onclick = guard(async () => {
    const m = b.dataset.m;
    if (m === "select") { setDrawMode(true); return; }
    setDrawMode(false);
    await api("/api/track", "POST", { mode: m });
  });
});
function trackText(t) {
  if (t?.state === "unavailable") return ["追従には Pi に OpenCV が必要です（README 参照）", "warn"];
  if (!t || t.mode === "off") return t?.state === "error" ? ["追従でエラーが起きました（ログを確認）", "warn"] : ["追従していません", ""];
  const name = TRACK_JA[t.mode];
  const perf = t.fps ? `  ${t.fps} fps / ${t.proc_ms} ms` : "";
  if (t.state === "tracking") return [`${name}を追従中（一致度 ${t.score.toFixed(2)}）${perf}`, "ok"];
  if (t.state === "lost") return [`見失いました${t.lost_in != null ? `（${t.lost_in.toFixed(0)} 秒後にホームへ）` : ""}`, "warn"];
  return [`${name}を探しています…${perf}`, ""];
}
function drawOverlay() {
  const cv = $("overlay"), q = imageRect(), dpr = devicePixelRatio || 1;
  const W = q.stage.width, H = q.stage.height;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const c = cv.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, W, H);
  const ox = q.left - q.stage.left, oy = q.top - q.stage.top;
  const t = state?.track;
  if (t && t.box && t.mode !== "off" && !state.privacy) {
    let [x0, y0, x1, y1] = t.box;
    if (info.settings.invert) [x0, y0, x1, y1] = [1 - x1, 1 - y1, 1 - x0, 1 - y0];
    c.lineWidth = 2;
    c.strokeStyle = t.state === "tracking" ? "#7fd6cb" : "#e8a33d";
    c.setLineDash(t.state === "tracking" ? [] : [6, 4]);
    c.strokeRect(ox + x0 * q.w, oy + y0 * q.h, (x1 - x0) * q.w, (y1 - y0) * q.h);
    c.setLineDash([]);
    c.font = "12px system-ui, sans-serif"; c.fillStyle = c.strokeStyle;
    c.fillText(TRACK_JA[t.mode], ox + x0 * q.w + 3, oy + y0 * q.h - 5);
  }
  if (drag && Math.hypot(drag.x1 - drag.x0, drag.y1 - drag.y0) > 12) {
    const sx = q.stage.left, sy = q.stage.top;
    c.strokeStyle = "#fff"; c.lineWidth = 1.5; c.setLineDash([5, 4]);
    c.strokeRect(drag.x0 - sx, drag.y0 - sy, drag.x1 - drag.x0, drag.y1 - drag.y0);
    c.setLineDash([]);
  }
}
addEventListener("resize", drawOverlay);

let trackSpeedTimer = 0;
$("trackSpeed").addEventListener("input", () => {
  $("trackSpeedOut").textContent = $("trackSpeed").value + "°/s";
  clearTimeout(trackSpeedTimer);
  trackSpeedTimer = setTimeout(guard(async () => { info.settings = await api("/api/settings", "PUT", { track_speed: +$("trackSpeed").value }); }), 400);
});
$("lostWait").addEventListener("change", guard(async () => {
  info.settings = await api("/api/settings", "PUT", { track_lost_wait: Math.max(0, +$("lostWait").value || 0) });
}));

$("btnFull").onclick = () => (document.fullscreenElement ? document.exitFullscreen() : $("stage").requestFullscreen());
$("btnSnap").onclick = () => { if (!state?.privacy) location.href = "/api/snapshot"; };
setInterval(() => ($("hudTime").textContent = new Date().toLocaleString("ja-JP")), 500);

// ------------------------------------------------------------------ joystick (hold to move)
const held = new Map();                       // source -> [dx, dy]
let velTimer = 0;
function sendVel() {
  let dx = 0, dy = 0;
  for (const [x, y] of held.values()) { dx += x; dy += y; }
  dx = Math.max(-1, Math.min(1, dx)); dy = Math.max(-1, Math.min(1, dy));
  const sp = +$("speed").value;
  if (ws?.readyState === 1) ws.send(JSON.stringify({ op: "vel", pan: dx * sp, tilt: dy * sp }));
}
function press(src, d) {
  held.set(src, d);
  sendVel();
  if (!velTimer) velTimer = setInterval(sendVel, 100);    // the device stops by itself 300 ms after the last one
}
function release(src) {
  if (!held.delete(src)) return;
  if (held.size) return sendVel();
  clearInterval(velTimer); velTimer = 0;
  if (ws?.readyState === 1) ws.send(JSON.stringify({ op: "stop" }));
}
document.querySelectorAll("#pad button[data-d]").forEach((b) => {
  const d = b.dataset.d.split(",").map(Number);
  b.addEventListener("pointerdown", (e) => { b.setPointerCapture(e.pointerId); b.classList.add("on"); press(b, d); });
  const up = () => { b.classList.remove("on"); release(b); };
  b.addEventListener("pointerup", up);
  b.addEventListener("pointercancel", up);
  b.addEventListener("lostpointercapture", up);
});
const KEYS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
addEventListener("keydown", (e) => {
  if (!KEYS[e.key] || e.target.tagName === "INPUT" || e.repeat) return;
  e.preventDefault(); press("k" + e.key, KEYS[e.key]);
});
addEventListener("keyup", (e) => { if (KEYS[e.key]) release("k" + e.key); });
addEventListener("blur", () => [...held.keys()].forEach(release));

$("btnHome").onclick = guard(() => api("/api/home", "POST"));

let speedTimer = 0;
$("speed").addEventListener("input", () => {
  $("speedOut").textContent = $("speed").value + "°/s";
  clearTimeout(speedTimer);
  speedTimer = setTimeout(guard(async () => { info.settings = await api("/api/settings", "PUT", { speed: +$("speed").value }); }), 400);
});

// ------------------------------------------------------------------ position map
const map = $("map"), g = map.getContext("2d");
let DPR = 1;
function fitMap() {                                             // draw at the displayed size (sharp text)
  DPR = devicePixelRatio || 1;
  const w = map.clientWidth || 300;
  map.width = Math.round(w * DPR); map.height = Math.round(w * 0.36 * DPR);
  map.style.height = w * 0.36 + "px";
  g.setTransform(DPR, 0, 0, DPR, 0, 0);
  drawMap();
}
addEventListener("resize", fitMap);
function mapGeom() {
  const W = map.width / DPR, H = map.height / DPR, pad = 18;
  const [p0, p1] = info.limits.pan, [t0, t1] = info.limits.tilt;
  const vspan = (t1 - t0) + info.vfov;                          // show the field of view above/below the range too
  const X = (p) => pad + (p - p0) / (p1 - p0) * (W - 2 * pad);
  const Y = (t) => (H - 16) / 2 - (t - (t0 + t1) / 2) / vspan * (H - 24);
  return { W, H, pad, X, Y, p0, p1, t0, t1 };
}
function drawMap() {
  const m = mapGeom(), { X, Y } = m;
  g.clearRect(0, 0, m.W, m.H);
  g.font = "11px system-ui, sans-serif"; g.textAlign = "center";
  g.fillStyle = "#1c2027"; g.fillRect(X(m.p0), Y(m.t1), X(m.p1) - X(m.p0), Y(m.t0) - Y(m.t1));
  g.strokeStyle = "#2c333d"; g.lineWidth = 1;
  for (let p = -150; p <= 150; p += 30) {
    g.beginPath(); g.moveTo(X(p), Y(m.t1)); g.lineTo(X(p), Y(m.t0)); g.stroke();
    if (p % 60 === 0) { g.fillStyle = "#6c7684"; g.fillText(p + "°", X(p), m.H - 3); }
  }
  g.beginPath(); g.moveTo(X(m.p0), Y(0)); g.lineTo(X(m.p1), Y(0)); g.stroke();
  for (const p of presets) {
    g.fillStyle = "#e8a33d"; g.beginPath(); g.arc(X(p.pan), Y(p.tilt), 3.5, 0, 7); g.fill();
    g.fillStyle = "#c9a46a"; g.fillText(p.name, X(p.pan), Y(p.tilt) - 7);
  }
  if (!state) return;
  const fw = X(info.hfov) - X(0);
  const fh = Y(0) - Y(info.vfov);
  g.strokeStyle = "rgba(127,214,203,.55)"; g.setLineDash([4, 3]);
  g.strokeRect(X(state.pan) - fw / 2, Y(state.tilt) - fh / 2, fw, fh);
  g.setLineDash([]);
  if (state.mode === "move") {
    g.strokeStyle = "#7fd6cb"; g.beginPath(); g.arc(X(state.target_pan), Y(state.target_tilt), 6, 0, 7); g.stroke();
  }
  g.fillStyle = "#3fb6a8"; g.beginPath(); g.arc(X(state.pan), Y(state.tilt), 5, 0, 7); g.fill();
}
map.addEventListener("click", guard(async (ev) => {
  const r = map.getBoundingClientRect(), m = mapGeom();
  const px = ev.clientX - r.left, py = ev.clientY - r.top;
  const pan = m.p0 + (px - m.pad) / (m.W - 2 * m.pad) * (m.p1 - m.p0);
  const vspan = (m.t1 - m.t0) + info.vfov;
  const tilt = (m.t0 + m.t1) / 2 + ((m.H - 16) / 2 - py) / (m.H - 24) * vspan;
  await api("/api/goto", "POST", { pan: Math.max(m.p0, Math.min(m.p1, pan)), tilt: Math.max(m.t0, Math.min(m.t1, tilt)) });
}));

// ------------------------------------------------------------------ presets / patrol / privacy
function renderPresets() {
  const ul = $("presets");
  ul.replaceChildren();
  if (!presets.length) {
    const li = document.createElement("li"); li.className = "empty"; li.textContent = "まだありません（「home」という名前はホームボタンの位置になります）";
    ul.append(li);
  }
  for (const p of presets) {
    const li = document.createElement("li");
    const go = document.createElement("button");
    go.textContent = p.name; go.title = `パン ${fmt(p.pan)} / チルト ${fmt(p.tilt)}`;
    go.onclick = guard(() => api(`/api/presets/${encodeURIComponent(p.name)}/go`, "POST"));
    const del = document.createElement("button");
    del.className = "del"; del.textContent = "×"; del.title = "削除";
    del.onclick = guard(async () => {
      if (!confirm(`プリセット「${p.name}」を削除しますか？`)) return;
      presets = await api(`/api/presets/${encodeURIComponent(p.name)}`, "DELETE"); renderPresets();
    });
    li.append(go, del); ul.append(li);
  }
  drawMap();
}
$("presetForm").addEventListener("submit", guard(async (e) => {
  e.preventDefault();
  const name = $("presetName").value.trim();
  if (!name) return;
  if (presets.some((p) => p.name === name) && !confirm(`「${name}」を今の位置で上書きしますか？`)) return;
  presets = await api("/api/presets", "POST", { name });
  $("presetName").value = "";
  renderPresets();
  toast(`「${name}」を登録しました`, "info");
}));
$("swPatrol").addEventListener("change", guard(async (e) => {
  const on = e.target.checked;
  try { await api("/api/patrol", "POST", { enabled: on, dwell: +$("dwell").value || 10 }); }
  catch (err) { e.target.checked = false; throw err; }
}));
$("swPrivacy").addEventListener("change", guard(async (e) => {
  const on = e.target.checked;
  try { await api("/api/privacy", "POST", { enabled: on }); }
  catch (err) { e.target.checked = !on; throw err; }
  applyPrivacy(on);
}));
function applyPrivacy(on) {
  if (state) state.privacy = on;
  $("privacyCover").hidden = !on;
  $("swPrivacy").checked = on;
  if (on) { stopVideo(); $("noVideo").hidden = true; } else if (!vid.kind) startVideo();
}

// ------------------------------------------------------------------ settings dialog
$("btnSettings").onclick = () => {
  $("setInvert").checked = !!info.settings.invert;
  $("setCamFlip").checked = !!info.settings.cam_flip;
  $("setKbps").value = info.settings.stream_kbps;
  showRtcInfo();
  showRecSettings();
  $("infoText").textContent = `アプリ ${info.version}${info.sim ? "（シミュレーション）" : ""}\nファーム ${info.firmware || "—"}\n` +
    `画角 水平 ${info.hfov}° / 垂直 ${info.vfov}°\n可動範囲 パン ${info.limits.pan.join("〜")}° / チルト ${info.limits.tilt.join("〜")}°`;
  $("dlgSettings").showModal();
};
const setMount = guard(async () => {
  info.settings = await api("/api/settings", "PUT", { invert: $("setInvert").checked, cam_flip: $("setCamFlip").checked });
  $("stage").classList.toggle("inverted", rotated());
  info = await api("/api/info");                                // the tilt range is mirrored too
  presets = await api("/api/presets"); renderPresets(); drawMap();
  renderRec();
});
$("setInvert").addEventListener("change", setMount);
$("setCamFlip").addEventListener("change", setMount);
$("setKbps").addEventListener("change", guard(async (e) => {
  info.settings = await api("/api/settings", "PUT", { stream_kbps: +e.target.value });
}));
const ENC_JA = { h264_v4l2m2m: "Pi のハードウェア", libx264: "ソフトウェア（libx264）" };
function showRtcInfo() {
  const w = state?.webrtc || info.webrtc;
  let t;
  if (!w) t = "WebRTC: —";
  else if (!w.available) t = "WebRTC は使えません: " + (w.error || "準備中");
  else t = `WebRTC: 圧縮 ${ENC_JA[w.encoder] || w.encoder} / ${w.streaming ? `配信中・${w.viewers} 人が視聴` : "待機中（見る人がいると圧縮を始めます）"}` +
    (w.error ? `\n直近のエラー: ${w.error}` : "");
  $("rtcInfo").textContent = t;
}
for (const [id, what, label] of [["calPan", "pan0", "パン"], ["calTilt", "tilt0", "チルト"]]) {
  $(id).onclick = guard(async () => {
    if (!confirm(`今の向きを${label} 0° として本体に保存します。よろしいですか？`)) return;
    await api("/api/calibrate", "POST", { what }); toast(`${label}の 0° を保存しました`, "info");
  });
}
$("btnClear").onclick = guard(async () => { await api("/api/clear", "POST"); toast("解除しました", "info"); });
$("btnLogout").onclick = guard(async () => { await api("/logout", "POST"); location.href = "/login"; });

// ------------------------------------------------------------------ recordings
const KIND_JA = { motion: "動き", person: "人", track: "追従", manual: "手動" };
let recEvents = [], recDay = null, lastRecEvent = undefined, recLoadTimer = 0;
const pad2 = (n) => String(n).padStart(2, "0");
const hms = (t) => { const d = new Date(t * 1000); return `${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}`; };
const dur = (s) => s < 60 ? `${Math.round(s)}秒` : `${Math.floor(s / 60)}分${pad2(Math.round(s % 60))}秒`;
const clock = (s) => `${Math.floor(s / 60)}:${pad2(Math.floor(s % 60))}`;
const gb = (b) => b >= 1e9 ? (b / 1e9).toFixed(1) + " GB" : (b / 1e6).toFixed(0) + " MB";

async function loadRec(day) {
  const r = await api("/api/rec" + (day ? "?day=" + day : ""));
  recDay = r.day; recEvents = r.events;
  const sel = $("recDay"), days = { ...r.days };
  if (!(r.day in days)) days[r.day] = 0;
  sel.innerHTML = "";
  for (const d of Object.keys(days).sort().reverse()) {
    const o = document.createElement("option");
    o.value = d; o.textContent = `${d.slice(5).replace("-", "/")}（${days[d]}件）`;
    sel.append(o);
  }
  sel.value = r.day;
  const u = r.usage;
  $("recUsage").textContent = `${gb(u.used)} / ${gb(u.limit)}` + (u.free != null ? `・空き ${gb(u.free)}` : "");
  renderRec();
}
function scheduleLoadRec() { clearTimeout(recLoadTimer); recLoadTimer = setTimeout(guard(() => loadRec(recDay)), 400); }
function renderRec() {
  const box = $("recList");
  box.classList.toggle("inverted", rotated());
  box.innerHTML = "";
  if (!recEvents.length) {
    const e = document.createElement("div");
    e.className = "empty"; e.textContent = "この日の録画はありません";
    box.append(e); return;
  }
  for (const ev of recEvents) {
    const b = document.createElement("button");
    b.className = "ev" + (ev.open ? " live" : "");
    b.title = ev.open ? "録画中" : (ev.video ? "再生" : "写真のみ（録画オフのときの検知）");
    const img = document.createElement("img");
    img.loading = "lazy"; img.alt = ""; img.src = `/api/rec/${ev.id}/thumb`;
    const m = document.createElement("span");
    m.className = "meta";
    m.innerHTML = `<b>${hms(ev.start)}</b><i class="kind ${ev.kind}">${KIND_JA[ev.kind] || ev.kind}</i>` +
      (ev.keep ? `<span class="star" title="保護">★</span>` : "") +
      `<span class="d">${ev.open ? "録画中" : ev.video ? dur(ev.duration) : "写真"}</span>`;
    b.append(img, m);
    b.onclick = () => { if (!ev.open) openPlayer(ev); };
    box.append(b);
  }
}
$("recDay").addEventListener("change", guard(() => loadRec($("recDay").value)));
$("btnRec").onclick = guard(async () => {
  const on = !state?.rec?.manual;
  await api("/api/rec/manual", "POST", { enabled: on });
  toast(on ? "録画を始めました" : "録画を止めました", "info");
});
$("swRec").addEventListener("change", guard(async (e) => {
  try { info.settings = await api("/api/settings", "PUT", { rec_enabled: e.target.checked }); }
  catch (err) { e.target.checked = !e.target.checked; throw err; }
}));
$("swNotify").addEventListener("change", guard(async (e) => {
  const on = e.target.checked;
  const r = await api("/api/notify", "PUT", { enabled: on });
  if (on && !r.enabled) {
    e.target.checked = false;
    toast("通知の送り先が設定されていません");
    openNotify();
  }
}));
function recStatus(s) {
  const r = s.rec;
  if (!r) return ["", ""];
  if (s.privacy) return ["プライバシーモード中は検知・録画しません", ""];
  if (r.error) return ["録画でエラー：" + r.error, "live"];
  if (!r.detector && (r.enabled || s.notify) && !r.event) return ["動きの検知には Pi に OpenCV が必要です（README 参照）。手動録画は使えます", "live"];
  if (r.event) {
    const what = r.event.kind === "manual" ? "手動で録画中" : `${KIND_JA[r.event.kind]}を検知${r.recording ? "・録画中" : "（録画オフ）"}`;
    return [`${what}  ${clock(r.event.secs)}`, "live"];
  }
  if (r.enabled) return ["待機中：動きがあると録画します" + (s.notify ? "・通知します" : ""), "on"];
  if (s.notify) return ["待機中：動きがあると通知します（録画はオフ）", "on"];
  return ["イベント録画・通知はオフです（● 録画 で手動録画）", ""];
}
function onRecState(s) {
  const r = s.rec;
  if (!r) return;
  $("swRec").checked = r.enabled;
  $("swNotify").checked = !!s.notify;
  $("btnRec").classList.toggle("on", r.manual);
  $("btnRec").textContent = r.manual ? "■ 録画停止" : "● 録画";
  $("hudRec").hidden = !r.recording;
  if (r.recording && r.event) $("hudRec").querySelector("span").textContent = clock(r.event.secs);
  const [txt, cls] = recStatus(s);
  $("recStatus").textContent = txt; $("recStatus").className = "rec-status " + cls;
  const id = r.event ? r.event.id : null;
  if (lastRecEvent !== undefined && id !== lastRecEvent) scheduleLoadRec();   // an event started or ended
  lastRecEvent = id;
}

// ---- player
let play = { ev: null, pos: 0, playing: false, t0: 0, p0: 0, timer: 0 };
function openPlayer(ev) {
  stopPlay();
  play.ev = ev; play.pos = 0;
  $("playTitle").textContent = `${(recDay || "").replace(/-/g, "/")} ${hms(ev.start)}  ${KIND_JA[ev.kind] || ev.kind}  ${dur(ev.duration)}` +
    `  パン ${fmt(ev.pan)} / チルト ${fmt(ev.tilt)}`;
  $("playStage").classList.toggle("inverted", rotated());
  $("playKeep").checked = ev.keep;
  $("playSeek").max = ev.duration;
  const i = recEvents.findIndex((e) => e.id === ev.id);
  $("playPrev").disabled = i < 0 || i >= recEvents.length - 1;          // list is newest first
  $("playNext").disabled = i <= 0;
  $("playDl").hidden = !ev.video;
  $("playDl").href = `/api/rec/${ev.id}/download`;
  if (!$("dlgPlay").open) $("dlgPlay").showModal();
  if (ev.video) startPlay(); else { $("playImg").src = `/api/rec/${ev.id}/thumb`; showPos(); }
  if (location.hash !== "#event=" + ev.id) history.replaceState(null, "", "#event=" + ev.id);
}
function showPos() {
  const d = play.ev?.duration || 0;
  $("playSeek").value = play.pos;
  $("playTime").textContent = `${clock(play.pos)} / ${clock(d)}`;
  $("playBtn").textContent = play.playing ? "❚❚" : "▶";
}
function startPlay() {
  if (!play.ev?.video) return;
  if (play.pos >= play.ev.duration - 0.2) play.pos = 0;
  const sp = +$("playSpeed").value;
  $("playImg").src = `/api/rec/${play.ev.id}/play?t=${play.pos.toFixed(2)}&speed=${sp}&n=${Date.now()}`;
  play.playing = true; play.t0 = performance.now(); play.p0 = play.pos;
  clearInterval(play.timer);
  play.timer = setInterval(() => {
    play.pos = Math.min(play.ev.duration, play.p0 + (performance.now() - play.t0) / 1000 * sp);
    if (play.pos >= play.ev.duration) { pausePlay(); return; }
    showPos();
  }, 200);
  showPos();
}
function pausePlay() {
  clearInterval(play.timer);
  play.playing = false;
  if (play.ev?.video) $("playImg").src = `/api/rec/${play.ev.id}/frame?t=${Math.min(play.pos, play.ev.duration - 0.05).toFixed(2)}`;
  showPos();
}
function stopPlay() { clearInterval(play.timer); play.playing = false; $("playImg").removeAttribute("src"); }
$("playBtn").onclick = () => (play.playing ? pausePlay() : startPlay());
$("playSeek").addEventListener("input", () => {
  play.pos = +$("playSeek").value;
  if (play.playing) { clearInterval(play.timer); play.playing = false; }
  $("playImg").src = `/api/rec/${play.ev.id}/frame?t=${play.pos.toFixed(2)}`;
  showPos();
});
$("playSpeed").addEventListener("change", () => { if (play.playing) startPlay(); });
$("playClose").onclick = () => $("dlgPlay").close();
$("dlgPlay").addEventListener("close", () => { stopPlay(); if (location.hash.startsWith("#event=")) history.replaceState(null, "", location.pathname); });
$("playPrev").onclick = () => { const i = recEvents.findIndex((e) => e.id === play.ev.id); if (recEvents[i + 1]) openPlayer(recEvents[i + 1]); };
$("playNext").onclick = () => { const i = recEvents.findIndex((e) => e.id === play.ev.id); if (i > 0) openPlayer(recEvents[i - 1]); };
$("playKeep").addEventListener("change", guard(async (e) => {
  const ev = await api(`/api/rec/${play.ev.id}`, "PUT", { keep: e.target.checked });
  play.ev.keep = ev.keep;
  const i = recEvents.findIndex((x) => x.id === ev.id); if (i >= 0) recEvents[i].keep = ev.keep;
  renderRec();
}));
$("playDel").onclick = guard(async () => {
  if (!confirm("この録画を削除します。元に戻せません。よろしいですか？")) return;
  const id = play.ev.id;
  await api(`/api/rec/${id}`, "DELETE");
  $("dlgPlay").close();
  await loadRec(recDay);
  toast("削除しました", "info");
});
async function openEventFromHash() {
  const m = location.hash.match(/^#event=(\d+)$/);
  if (!m) return;
  const ev = await api(`/api/rec/${m[1]}`);
  await loadRec(ev.day);
  if (!ev.open) openPlayer(recEvents.find((e) => e.id === ev.id) || ev);
}
addEventListener("hashchange", guard(openEventFromHash));

// ---- notification settings
const N_FIELDS = [["nNtfyOn", "ntfy", "enabled"], ["nNtfyServer", "ntfy", "server"], ["nNtfyTopic", "ntfy", "topic"],
  ["nNtfyToken", "ntfy", "token"], ["nDiscordOn", "discord", "enabled"], ["nDiscordUrl", "discord", "url"],
  ["nTelegramOn", "telegram", "enabled"], ["nTelegramToken", "telegram", "token"], ["nTelegramChat", "telegram", "chat_id"],
  ["nWebhookOn", "webhook", "enabled"], ["nWebhookUrl", "webhook", "url"],
  ["nSched", "schedule", "enabled"], ["nFrom", "schedule", "from"], ["nTo", "schedule", "to"]];
function showNotify(r) {
  const c = r.config;
  $("nEnabled").checked = c.enabled;
  $("nCooldown").value = c.cooldown;
  $("nOnlyPerson").checked = c.only_person;
  $("nUrl").value = c.public_url;
  for (const [id, sec, key] of N_FIELDS) {
    const el = $(id);
    if (el.type === "checkbox") el.checked = !!c[sec][key]; else el.value = c[sec][key] ?? "";
  }
  const lines = Object.entries(r.results || {}).map(([ch, x]) =>
    `${ch}: ${x.ok ? "送信できました" : "失敗 — " + x.error}（${hms(x.at)}）`);
  $("nResults").textContent = lines.join("\n");
  $("swNotify").checked = r.enabled;
}
async function openNotify() {
  showNotify(await api("/api/notify"));
  const t = await api("/api/notify/topic");                   // the full topic, to subscribe on the phone
  $("nNtfyTopic").value = t.topic;
  if (!$("dlgNotify").open) $("dlgNotify").showModal();
}
function notifyBody() {
  const b = { enabled: $("nEnabled").checked, cooldown: +$("nCooldown").value || 0, only_person: $("nOnlyPerson").checked,
    public_url: $("nUrl").value.trim(), ntfy: {}, discord: {}, telegram: {}, webhook: {}, schedule: {} };
  for (const [id, sec, key] of N_FIELDS) { const el = $(id); b[sec][key] = el.type === "checkbox" ? el.checked : el.value.trim(); }
  return b;
}
async function saveNotify() {
  const r = await api("/api/notify", "PUT", notifyBody());
  showNotify(r);
  $("nNtfyTopic").value = (await api("/api/notify/topic")).topic;
  return r;
}
$("btnNotifySet").onclick = guard(openNotify);
$("nSave").onclick = guard(async () => {
  const r = await saveNotify();
  toast(r.config.enabled && !r.enabled ? "保存しました（送り先がオフのため通知は届きません）" : "保存しました", "info");
});
$("nTest").onclick = guard(async () => {
  await saveNotify();
  $("nResults").textContent = "送信しています…";
  const r = await api("/api/notify/test", "POST");
  showNotify(await api("/api/notify"));
  const bad = Object.values(r.results).filter((x) => !x.ok).length;
  toast(bad ? "送れなかった送り先があります（下の表示を確認）" : "テスト通知を送りました", bad ? "error" : "info");
});
$("nNtfyNew").onclick = guard(async () => {
  if (!confirm("トピックを作り直します。スマホ側も新しいトピックを購読し直す必要があります。よろしいですか？")) return;
  const r = await api("/api/notify/topic", "POST");
  $("nNtfyTopic").value = r.topic;
});

// ---- recording settings (in the settings dialog)
const REC_SET = [["setSens", "rec_sensitivity", String], ["setPerson", "rec_person_check", Boolean], ["setPre", "rec_pre", Number],
  ["setPost", "rec_post", Number], ["setFps", "rec_fps", Number], ["setMaxGb", "rec_max_gb", Number], ["setDays", "rec_keep_days", Number]];
function showRecSettings() {
  for (const [id, key] of REC_SET) { const el = $(id); if (el.type === "checkbox") el.checked = !!info.settings[key]; else el.value = info.settings[key]; }
}
for (const [id, key, cast] of REC_SET) {
  $(id).addEventListener("change", guard(async (e) => {
    const v = e.target.type === "checkbox" ? e.target.checked : cast(e.target.value);
    try { info.settings = await api("/api/settings", "PUT", { [key]: v }); }
    finally { showRecSettings(); }
  }));
}

// ------------------------------------------------------------------ live state
function onState(s) {
  const first = !state;
  state = s;
  $("hudPos").textContent = `パン ${fmt(s.pan)}  チルト ${fmt(s.tilt)}`;
  $("hudMode").textContent = s.patrol ? "巡回中" : (MODE_JA[s.mode] || s.mode);
  $("posText").textContent = `現在 パン ${fmt(s.pan)} / チルト ${fmt(s.tilt)}` + (s.mode === "move" ? `   → 目標 ${fmt(s.target_pan)} / ${fmt(s.target_tilt)}` : "");
  const link = $("chipLink");
  link.classList.toggle("ok", s.connected);
  link.querySelector("b").textContent = s.connected ? "本体 接続" : "本体 未接続";
  const warn = s.flags.filter((f) => f !== "limit").map((f) => FLAG_JA[f] || f);
  $("chipWarn").hidden = !warn.length;
  $("chipWarn").textContent = "⚠ " + warn.join("・");
  $("swPatrol").checked = s.patrol;
  const tm = s.track?.mode || "off";
  document.querySelectorAll("#trackModes button").forEach((b) => b.classList.toggle("on", b.dataset.m === tm || (drawMode && b.dataset.m === "select")));
  if (!drawMode) { const [txt, cls] = trackText(s.track); $("trackText").textContent = txt; $("trackText").className = "track-text " + cls; }
  drawOverlay();
  onRecState(s);
  if (s.webrtc) {
    const became = s.webrtc.available && !info.webrtc?.available;
    info.webrtc = { ...info.webrtc, ...s.webrtc };
    if (became && vid.mode === "auto" && vid.kind === "mjpeg" && !vid.rtcFailed) startVideo();   // MediaMTX came up late
    else if (vid.kind === "rtc" && s.webrtc.running && vid.serverGen != null && s.webrtc.gen !== vid.serverGen) startVideo();   // restarted (new bitrate)
    if ($("dlgSettings").open) showRtcInfo();
  }
  if (first || s.privacy !== !$("privacyCover").hidden) applyPrivacy(s.privacy);
  if (s.sys) {
    const n = s.sys.net;
    $("chipNet").hidden = !n;
    $("chipNet").textContent = n === "wired" ? "有線LAN" : n === "wifi" ? `Wi-Fi${s.sys.wifi_dbm != null ? " " + s.sys.wifi_dbm + " dBm" : ""}` : "PC";
    $("chipTemp").hidden = s.sys.temp == null;
    if (s.sys.temp != null) $("chipTemp").textContent = `${s.sys.temp.toFixed(0)}℃`;
  }
  drawMap();
}

function connectWs() {
  ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.t === "state") onState(m);
    else if (m.t === "error") toast(translate(m.detail));
  };
  ws.onclose = (ev) => {
    if (ev.code === 4401) { location.href = "/login"; return; }
    const link = $("chipLink");
    link.classList.remove("ok"); link.querySelector("b").textContent = "サーバ 再接続中…";
    setTimeout(connectWs, 1500);
  };
}

(async function init() {
  try {
    info = await api("/api/info");
    presets = await api("/api/presets");
  } catch (e) { if (e.message !== "login") toast(e.message); }
  $("simTag").hidden = !info.sim;
  $("btnLogout").hidden = !info.auth;
  $("speed").value = info.settings.speed;
  $("speedOut").textContent = info.settings.speed + "°/s";
  $("dwell").value = info.settings.patrol_dwell;
  $("trackSpeed").value = info.settings.track_speed;
  $("trackSpeedOut").textContent = info.settings.track_speed + "°/s";
  $("lostWait").value = info.settings.track_lost_wait;
  $("stage").classList.toggle("inverted", rotated());
  fitMap();
  renderPresets();
  connectWs();
  startVideo();
  try { await loadRec(); await openEventFromHash(); } catch (e) { if (e.message !== "login") toast(translate(e.message)); }
})();
