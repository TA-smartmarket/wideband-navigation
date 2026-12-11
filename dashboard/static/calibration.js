"use strict";
const $ = id => document.getElementById(id);
let config, station, plan, run = null, heartbeat = null, polling = false;
const states = ["DISARMED", "ARMED", "DRIVING", "SETTLING", "COMPLETE", "FAULT", "EMERGENCY_STOP"];
const show = (id, value) => { $(id).textContent = typeof value === "string" ? value : JSON.stringify(value, null, 2); };
async function api(path, payload) {
  const response = await fetch(path, payload === undefined ? {} : {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(payload)});
  const data = await response.json();
  if (!response.ok) throw Error(data.detail || response.statusText);
  return data;
}
const control = payload => api("/api/control", payload);
const num = id => { const value = Number($(id).value); if (!$(id).value.trim() || !Number.isFinite(value)) throw Error(`Enter a finite value for ${id}`); return value; };
function bind(id, action) { $(id).onclick = async () => { try { await action(); } catch (e) { show("message", e.message); } }; }
function motionForm() {
  $("motion-fields").replaceChildren();
  for (const group of ["execution", "motion"]) for (const [key,value] of Object.entries(config[group] ?? {})) {
    if (typeof value !== "number") continue;
    const label=document.createElement("label"),input=document.createElement("input");
    label.textContent=`${group}: ${key}`; input.type="number"; input.step="any";
    input.id=`limit-${group}-${key}`; input.value=value; label.append(input); $("motion-fields").append(label);
  }
}
function readMotion() {
  for (const group of ["execution", "motion"]) for (const [key,value] of Object.entries(config[group] ?? {}))
    if (typeof value === "number") config[group][key]=num(`limit-${group}-${key}`);
}
function geometryForm() {
  motionForm();
  $("geometry-fields").replaceChildren();
  for (const [key, value] of Object.entries(config.geometry)) {
    const label = document.createElement("label"), input = document.createElement("input");
    label.textContent = key.replaceAll("_", " "); input.id = `geo-${key}`;
    input.type = typeof value === "boolean" ? "checkbox" : "number";
    if (input.type === "checkbox") input.checked = value; else { input.value = value; input.step = ".001"; }
    label.append(input); $("geometry-fields").append(label);
  }
  schematic();
}
function readGeometry() {
  for (const key of Object.keys(config.geometry)) config.geometry[key] = typeof config.geometry[key] === "boolean" ? $(`geo-${key}`).checked : num(`geo-${key}`);
  schematic();
}
function schematic() {
  const g = config.geometry, scale = 600, axleY = 420, center = 250;
  const width = Math.min(g.overall_width_m, g.drive_track_width_m - .045) * scale;
  const front = axleY - g.wheelbase_m * scale;
  $("schematic").innerHTML = `<g stroke="#8ba7c4" fill="none" stroke-width="2"><rect x="${center-width/2}" y="${front-30}" width="${width}" height="${axleY-front+60}"/><line x1="${center-g.drive_track_width_m*scale/2}" y1="${axleY}" x2="${center+g.drive_track_width_m*scale/2}" y2="${axleY}" stroke-dasharray="5 5"/>${[-1,1].map(side=>`<rect x="${center+side*g.drive_track_width_m*scale/2-12}" y="${axleY-g.nominal_wheel_diameter_m*scale/2}" width="24" height="${g.nominal_wheel_diameter_m*scale}" fill="#416d97"/><ellipse cx="${center+side*g.caster_track_width_m*scale/2}" cy="${front}" rx="11" ry="${g.nominal_wheel_diameter_m*scale/2}" fill="#507f70"/>`).join("")}<circle cx="250" cy="420" r="6" fill="#f8bf6a"/><path d="M250 420V330m0 0l-5 10m5-10l5 10 M250 420H185"/><circle cx="${center-g.uwb_offset_y_m*scale}" cy="${axleY-g.uwb_offset_x_m*scale}" r="11" stroke="#efb96e"/></g><g fill="#dce7f3" font-family="monospace" font-size="14"><text x="175" y="40">FRONT / +X</text><text x="140" y="${front-48}">Caster track ${g.caster_track_width_m*1000} mm</text><text x="125" y="500">Rear track ${g.drive_track_width_m*1000} mm</text><text x="260" y="445">Rear axle origin</text><text x="155" y="412">+Y</text></g>`;
}
function request() {
  const turn = $("turn-type").value, track = config.geometry.effective_track_width_m;
  return {test_type:$("test-type").value, angle_deg:num("angle"), radius_m:turn === "inplace" ? 0 : turn === "pivot_left" ? track/2 : turn === "pivot_right" ? -track/2 : num("radius"), distance_m:num("distance"), revolutions:num("revolutions"), speed_mps:num("speed"), acceleration_mps2:num("accel"), deceleration_mps2:num("decel")};
}
async function calculate() {
  readGeometry();
  plan = await api("/api/calibration/calculate", {config, request:request()});
  show("calculation", plan);
  show("math", `Theoretical values — not measured hardware results\nθ = angle × π / 180 = ${plan.angle_rad.toFixed(6)} rad\nC = π × D = ${plan.circumference_m.toFixed(9)} m\nsL = (R − B/2) θ; sR = (R + B/2) θ\nsL = ${plan.left_m.toFixed(6)} m; sR = ${plan.right_m.toFixed(6)} m\nFor shaft / straight tests, displacement comes from revolutions × πD / entered distance.\nN = round(s / (πD) × pulsesPerRev)\nNleft = ${plan.left_pulses}; Nright = ${plan.right_pulses}\nEncoder counts = s / (πD) × 4096\nBraking distance = v² / (2d) = ${plan.braking_distance_m.toFixed(6)} m\nPeak speed = min(vmax, sqrt(2 × distance × a × d / (a+d)))\nDuration = acceleration + cruise + deceleration = ${plan.duration_s.toFixed(6)} s\nR is signed rear-axle path radius, B effective rear track, D wheel diameter; all lengths in metres.`);
  show("message", "Calculation validated by the shared C++ core; no hardware moved.");
  return plan;
}
function endHeartbeat() { clearInterval(heartbeat); heartbeat = null; }
async function stop(emergency = false) {
  endHeartbeat();
  if (run) run.stopped_by_operator = true;
  if (station?.mode === "hardware") await control({type:emergency ? "estop" : "navigation.stop"});
  show("run-state", emergency ? "EMERGENCY_STOP requested" : "STOP requested");
}
async function execute() {
  if (heartbeat) throw Error("Stop the current test first");
  if (!$("confirmed").checked) throw Error("Confirm safe conditions for this movement");
  $("confirmed").checked = false;
  await calculate();
  station = await api("/api/state");
  const mode = station.mode;
  if (mode === "hardware") {
    if (!station.connection.connected || !station.telemetry.encoder_healthy) throw Error("Connected, healthy AS5600 feedback is required");
    const active = station.device_config;
    if (!active?.watchdog_enabled || !active?.encoder_feedback_enabled) throw Error("Use the commissioning firmware with encoder feedback and watchdog enabled");
    if (!active || ["left_effective_diameter_m","right_effective_diameter_m","effective_track_width_m"].some(k => Math.abs(active[k]-config.geometry[k]) > 1e-6 || !Number.isFinite(active[k]))) throw Error("Read device configuration and match effective geometry before movement");
    if (num("accel") !== .3 || num("decel") !== .3) throw Error("Hardware commissioning ramp is 0.30 m/s²; other values are calculator-only");
  }
  run = {mode, started_at:new Date().toISOString(), config:structuredClone(config), device_config:structuredClone(station.device_config), request:request(), plan:structuredClone(plan), samples:[], telemetry:[], state:"STARTING"};
  show("chart-source", mode === "hardware" ? "HARDWARE — measured AS5600 velocities, encoder-estimated pose" : "SIMULATION — ideal wheel plant; no slip or caster friction");
  const move = {type:"calibration.move", left_m:plan.left_m, right_m:plan.right_m, speed_mps:num("speed")};
  if (mode !== "hardware") {
    const result = await api("/api/calibration/simulate", move);
    run.samples = result.samples; run.state = states[result.state]; run.model = result.model;
    show("run-state", `SIMULATION ${run.state}`); chart(); return;
  }
  try {
    await control({type:"calibration.arm", confirmed:true});
    let heartbeatPending = false;
    heartbeat = setInterval(async () => {
      if (heartbeatPending) return;
      heartbeatPending = true;
      try { await control({type:"calibration.heartbeat"}); } catch (e) { endHeartbeat(); show("message", e.message); }
      finally { heartbeatPending = false; }
    },100);
    let armed = false;
    for (let n=0;n<10;n++) {
      await new Promise(resolve=>setTimeout(resolve,100));
      const current = await api("/api/state");
      if (current.telemetry.calibration?.state === 1) { armed=true; break; }
    }
    if (!armed) throw Error("Firmware did not confirm ARMED; movement cancelled");
    run.baseline = structuredClone(station.telemetry);
    run.start_timestamp_ms = station.telemetry.wheel_timestamp_ms;
    await control(move);
    run.state = "AWAITING_MOVEMENT";
    setTimeout(()=>{if(heartbeat && run?.state==="AWAITING_MOVEMENT") stop().catch(()=>{});},2000);
  } catch (e) { await stop(); throw e; }
}
function chart() {
  const c=$("chart"), ctx=c.getContext("2d"), rows=run?.samples || [];
  ctx.clearRect(0,0,c.width,c.height); if (!rows.length) return;
  const duration=Math.max(.1,rows.at(-1)[0]);
  const max=Math.max(.05,...rows.flatMap(r=>[Math.abs(r[3]),Math.abs(r[4])]));
  ctx.fillStyle="#b6c9de";ctx.font="13px monospace";
  ctx.fillText(`${max.toFixed(3)} m/s`,8,18);ctx.fillText(`${duration.toFixed(1)} s`,920,250);
  ctx.strokeStyle="#526780";ctx.beginPath();ctx.moveTo(70,130);ctx.lineTo(980,130);ctx.stroke();
  [3,4].forEach((column,index)=>{ctx.strokeStyle=["#6bb8ff","#ffbd74"][index];ctx.beginPath();rows.forEach((r,i)=>{const x=70+r[0]/duration*910,y=130-r[column]/max*100;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();});
}
async function poll() {
  if (polling) return; polling=true;
  try {
    station=await api("/api/state");const t=station.telemetry || {};
    show("mode",station.mode.toUpperCase());show("hardware",{connection:station.connection,navigation:t.navigation,encoder_healthy:t.encoder_healthy,uptime_ms:t.timestamp_ms,position_source:t.source_mode,uwb_age_ms:t.uwb_age_ms});
    show("config-readback",station.device_config || "No device configuration");
    show("live",t);
    if (run?.mode === "hardware" && heartbeat) {
      if (station.mode!=="hardware" || !station.connection.connected || !t.encoder_healthy || (station.telemetry_age_ms?.wheel_telemetry ?? Infinity)>1000) { await stop(); throw Error("Hardware connection/mode changed; test stopped"); }
      const cal=t.calibration;
      if (cal && t.wheel_timestamp_ms !== run.last_timestamp_ms && run.state !== "STARTING") {
        run.last_timestamp_ms=t.wheel_timestamp_ms;run.telemetry.push(structuredClone(t));
        const left=t.left || {},right=t.right || {};
        const lc=Math.PI*run.config.geometry.left_effective_diameter_m,rc=Math.PI*run.config.geometry.right_effective_diameter_m;
        run.samples.push([(t.wheel_timestamp_ms-run.start_timestamp_ms)/1000,(left.revolutions||0)*lc,(right.revolutions||0)*rc,(left.actual_rpm||0)*lc/60,(right.actual_rpm||0)*rc/60,cal.state]);
        if ([2,3].includes(cal.state)) run.movement_seen=true;
        if (run.movement_seen || [5,6].includes(cal.state)) run.state=states[cal.state];
        show("run-state",`${run.state}: ${cal.fault}`);chart();
        if ([4,5,6].includes(cal.state) && run.state!="AWAITING_MOVEMENT") endHeartbeat();
      }
    }
  } catch(e) {endHeartbeat();show("message",e.message);} finally {polling=false;}
}
function report() {
  if (!run || !run.samples.length) throw Error("Record a test before exporting");
  const optional=id=>$(id).value.trim()?num(id):null;
  return {...run, external_angle_deg:optional("external-angle"), external_distance_m:optional("external-distance"), measured_left_m:optional("measured-left"), measured_right_m:optional("measured-right"), measured_revolutions:optional("measured-revolutions"), payload_kg:num("payload"),surface:$("surface").value,notes:$("notes").value,external_measurement_source:"operator entered; independent reference required"};
}
function download(name, data, type="application/json") {const a=document.createElement("a"),url=URL.createObjectURL(new Blob([data],{type}));a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
bind("calculate",calculate);bind("preview-geometry",calculate);bind("run",execute);bind("stop",()=>stop());bind("estop",()=>stop(true));
bind("read-config",()=>control({type:"config.get"}));
bind("apply-geometry",async()=>{await calculate();await control({type:"geometry.replace",geometry:config.geometry});show("message","Geometry queued; read device configuration after the wheel task applies it, and verify before saving.");});
bind("apply-pid",()=>control({type:"pid.set",motor:$("pid-target").value,kp:num("kp"),ki:num("ki"),kd:num("kd")}));
bind("save-config",async()=>{await control({type:"config.save"});await control({type:"config.get"});show("message","Save requested; verify the firmware ACK and revision in device read-back.");});
bind("defaults",async()=>{if (confirm("Restore factory configuration on next reboot?")) await control({type:"config.defaults"});});
bind("recommend",async()=>{await calculate();const result=await api("/api/calibration/calculate",{config,request:{...request(),external_angle_deg:$("external-angle").value?num("external-angle"):0,external_distance_m:$("external-distance").value?num("external-distance"):0,wheel_revolutions:$("measured-revolutions").value?num("measured-revolutions"):0,measured_left_m:$("measured-left").value?num("measured-left"):0,measured_right_m:$("measured-right").value?num("measured-right"):0}});show("recommendation",{diameter_valid:result.diameter_valid,recommended_diameter_m:result.recommended_diameter_m,track_valid:result.track_valid,recommended_track_m:result.recommended_track_m,note:"Preview only. Check microstepping, polarity, missed steps and slip before applying; effective track is a model parameter."});});
bind("export-json",()=>download("calibration-run.json",JSON.stringify(report(),null,2)));
bind("export-csv",()=>{const r=report();download("calibration-samples.csv","mode,time_s,left_m,right_m,left_velocity_mps,right_velocity_mps,state\n"+r.samples.map(row=>[r.mode,...row].join(",")).join("\n"),"text/csv");});
bind("save-report",async()=>{const saved=await api("/api/calibration/report",report()),a=document.createElement("a");a.href=saved.url;a.textContent=`Download saved report ${saved.id}`;$("saved-reports").append(a,document.createElement("br"));});
bind("export-config",()=>{readGeometry();readMotion();download("trolley-configuration.json",JSON.stringify(config,null,2));});
$("import-config").onchange=async event=>{try{const candidate=JSON.parse(await event.target.files[0].text());await api("/api/calibration/calculate",{config:candidate,request:{}});config=candidate;geometryForm();show("message","Imported working configuration; hardware unchanged.");}catch(e){show("message",e.message);}};
for(const angle of [15,30,45,60,90,135,180,270,360]) {const b=document.createElement("button");b.textContent=`${angle}°`;b.onclick=()=>{$("angle").value=angle;calculate().catch(e=>show("message",e.message));};$("quick-angles").append(b);}
document.querySelectorAll("main section").forEach(section=>{const a=document.createElement("a");a.href=`#${section.id}`;a.textContent=section.querySelector("h2").textContent;$("sections").append(a);});
document.addEventListener("visibilitychange",()=>{if(document.hidden&&heartbeat)stop().catch(()=>{});});
window.addEventListener("pagehide",()=>{endHeartbeat();});
(async()=>{try{config=await api("/api/calibration/config");geometryForm();await calculate();await poll();setInterval(poll,200);}catch(e){show("message",e.message);}})();

let batch=[];
bind("batch-create",()=>{const repetitions=num("batch-repetitions");if(!Number.isInteger(repetitions)||repetitions<1||repetitions>20)throw Error("Use 1 to 20 repetitions");batch=[];for(let i=0;i<repetitions;i++)batch.push(45,-45,90,-90,180,-180);show("batch-state",{pending_angles_deg:batch,note:"Load, confirm, execute, measure externally and save each run. No automatic movement."});});
bind("batch-next",async()=>{if(heartbeat)throw Error("Finish current movement first");if(!batch.length)throw Error("Batch empty");$("test-type").value="turn";$("turn-type").value="inplace";$("angle").value=batch.shift();$("confirmed").checked=false;await calculate();show("batch-state",{loaded_angle_deg:num("angle"),remaining:batch});});
bind("compare-reports",async()=>{const result=await api("/api/calibration/reports?tolerance_deg="+num("success-tolerance"));show("report-summary",{summary:result.summary,runs:result.reports.map(r=>({id:r.id,mode:r.mode,state:r.state,target_deg:r.request?.angle_deg,external_deg:r.external_angle_deg,revision:r.device_config?.revision,payload_kg:r.payload_kg,surface:r.surface}))});});

bind("save-motion-host",async()=>{readMotion();show("motion-settings-result",await api("/api/navigation/config",{execution:config.execution,motion:config.motion}));});
bind("apply-motion-device",async()=>{readMotion();show("motion-settings-result",await control({type:"motion.configure",execution:config.execution,motion:config.motion}));});
