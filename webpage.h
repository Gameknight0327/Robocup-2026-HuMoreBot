#pragma once
// ================================================================
//  WEBPAGE.H — Enhanced HTTP Live Tuning UI for Cellus Robot
//  Features: WASD Support, Live Chart, Choreography Script Engine
// ================================================================

extern float Kp, Ki, Kd;
extern float Kp_vel, Ki_vel;
extern float targetAngle, gyroLpf, integralLimit, tipAngle;
extern int maxSpeed, minStep;

String buildPage() {
  String h = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  h += "<title>Cellus Robot Tuner</title>";
  h += "<style>";
  h += "body { font-family: Arial, sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 20px; }";
  h += ".container { max-width: 1000px; margin: 0 auto; display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }";
  h += ".card { background: #1e1e1e; padding: 20px; border-radius: 10px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }";
  h += ".full-width { grid-column: 1 / -1; }";
  h += "h2 { margin-top: 0; color: #00d2ff; border-bottom: 1px solid #333; padding-bottom: 10px; }";
  h += ".telemetry-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }";
  h += ".telemetry-item { background: #2a2a2a; padding: 10px; border-radius: 5px; text-align: center; }";
  h += ".telemetry-val { font-size: 1.5em; font-weight: bold; color: #00ff88; }";
  h += "canvas { width: 100%; height: 150px; background: #000; border-radius: 5px; margin-top: 15px; }";
  h += ".btn { padding: 10px 20px; font-size: 1em; border: none; border-radius: 5px; cursor: pointer; color: white; background: #007bff; margin: 5px; transition: 0.2s; }";
  h += ".btn:hover { opacity: 0.8; }";
  h += ".steer-btn { width: 60px; height: 60px; font-size: 1.5em; }";
  h += ".param-row { display: flex; justify-content: space-between; align-items: center; margin: 10px 0; }";
  h += ".param-input { width: 80px; padding: 5px; background: #333; color: white; border: 1px solid #555; border-radius: 3px; text-align: right; }";
  h += "textarea { width: 100%; background: #2a2a2a; color: #0f0; border: 1px solid #444; padding: 10px; font-family: monospace; border-radius: 5px; box-sizing: border-box; }";
  h += "code { background: #333; padding: 2px 5px; border-radius: 3px; color: #ffaa00; }";
  h += "</style></head><body>";
  
  h += "<h1 style='text-align:center; color:#fff;'>🤖 Cellus Robot Tuner</h1>";
  h += "<div class='container'>";
  
  // Telemetry
  h += "<div class='card full-width'>";
  h += "<h2>📊 Live Telemetry</h2>";
  h += "<div class='telemetry-grid'>";
  h += "<div class='telemetry-item'>Pitch<br><span class='telemetry-val' id='tPitch'>--</span> °</div>";
  h += "<div class='telemetry-item'>PID Output<br><span class='telemetry-val' id='tPID'>--</span></div>";
  h += "<div class='telemetry-item'>State<br><span class='telemetry-val' id='tState'>--</span></div>";
  h += "<div class='telemetry-item'>Cmd L / R<br><span class='telemetry-val' id='tCmdL'>--</span> / <span class='telemetry-val' id='tCmdR'>--</span></div>";
  h += "</div>";
  h += "<canvas id='graph' width='800' height='150'></canvas>";
  h += "</div>";

  // Manual Steering
  h += "<div class='card'>";
  h += "<h2>🎮 Manual Steering</h2>";
  h += "<div style='text-align:center;'>";
  h += "<button class='btn steer-btn' onmousedown=\"sendSteer(500,0)\" onmouseup=\"sendSteer(0,0)\" ontouchstart=\"sendSteer(500,0)\" ontouchend=\"sendSteer(0,0)\">⬆️</button><br>";
  h += "<button class='btn steer-btn' onmousedown=\"sendSteer(0,400)\" onmouseup=\"sendSteer(0,0)\" ontouchstart=\"sendSteer(0,400)\" ontouchend=\"sendSteer(0,0)\">⬅️</button>";
  h += "<button class='btn steer-btn' onmousedown=\"sendSteer(0,0)\" style='background:#dc3545;'>⏹️</button>";
  h += "<button class='btn steer-btn' onmousedown=\"sendSteer(0,-400)\" onmouseup=\"sendSteer(0,0)\" ontouchstart=\"sendSteer(0,-400)\" ontouchend=\"sendSteer(0,0)\">➡️</button><br>";
  h += "<button class='btn steer-btn' onmousedown=\"sendSteer(-500,0)\" onmouseup=\"sendSteer(0,0)\" ontouchstart=\"sendSteer(-500,0)\" ontouchend=\"sendSteer(0,0)\">⬇️</button>";
  h += "</div>";
  h += "<p style='text-align:center; color:#aaa; font-size:0.9em;'>💡 Tip: Use <code>W</code> <code>A</code> <code>S</code> <code>D</code> keys on your keyboard!</p>";
  h += "</div>";

  // Choreography
  h += "<div class='card'>";
  h += "<h2>💃 Choreography Script</h2>";
  h += "<p style='font-size:0.9em; color:#aaa;'>Format: <code>action value duration_ms</code><br>Actions: <code>fwd</code>, <code>turn</code>, <code>stop</code></p>";
  h += "<textarea id='choreoScript' rows='7'>fwd 300 1000\nturn 400 500\nstop 0 500\nfwd -300 1000\nturn -400 500\nstop 0 1000</textarea>";
  h += "<div style='margin-top:10px; text-align:center;'>";
  h += "<button onclick='playChoreo()' class='btn' style='background:#28a745;'>▶️ Play</button>";
  h += "<button onclick='stopChoreo()' class='btn' style='background:#dc3545;'>⏹️ Stop</button>";
  h += "<span id='choreoStatus' style='margin-left:15px; color:#aaa;'>Ready</span>";
  h += "</div>";
  h += "</div>";

  // Inner Loop
  h += "<div class='card'>";
  h += "<h2>🚀 Inner Loop (Angle)</h2>";
  h += "<div class='param-row'><label>Kp:</label><input type='number' step='0.1' class='param-input' name='kp' value='" + String(Kp, 1) + "'></div>";
  h += "<div class='param-row'><label>Ki:</label><input type='number' step='0.01' class='param-input' name='ki' value='" + String(Ki, 2) + "'></div>";
  h += "<div class='param-row'><label>Kd:</label><input type='number' step='0.1' class='param-input' name='kd' value='" + String(Kd, 1) + "'></div>";
  h += "<div class='param-row'><label>Target Angle:</label><input type='number' step='0.1' class='param-input' name='angle' value='" + String(targetAngle, 1) + "'></div>";
  h += "<button onclick='sendParam()' class='btn' style='width:100%; margin-top:10px;'>Apply Inner Loop</button>";
  h += "</div>";

  // Outer Loop
  h += "<div class='card'>";
  h += "<h2>🛑 Outer Loop (Position)</h2>";
  h += "<div class='param-row'><label>Kp_vel:</label><input type='number' step='0.001' class='param-input' name='kpv' value='" + String(Kp_vel, 3) + "'></div>";
  h += "<div class='param-row'><label>Ki_vel:</label><input type='number' step='0.0001' class='param-input' name='kiv' value='" + String(Ki_vel, 4) + "'></div>";
  h += "<button onclick='sendParam()' class='btn' style='width:100%; margin-top:10px;'>Apply Outer Loop</button>";
  h += "</div>";

  // Motor & Safety
  h += "<div class='card'>";
  h += "<h2>⚙️ Motor & Safety</h2>";
  h += "<div class='param-row'><label>Max Speed:</label><input type='number' class='param-input' name='ms' value='" + String(maxSpeed) + "'></div>";
  h += "<div class='param-row'><label>Min Step:</label><input type='number' class='param-input' name='mn' value='" + String(minStep) + "'></div>";
  h += "<div class='param-row'><label>Gyro LPF:</label><input type='number' step='0.01' class='param-input' name='lpf' value='" + String(gyroLpf, 2) + "'></div>";
  h += "<div class='param-row'><label>Tip Angle:</label><input type='number' step='1' class='param-input' name='ta' value='" + String(tipAngle, 1) + "'></div>";
  h += "<button onclick='sendParam()' class='btn' style='width:100%; margin-top:10px;'>Apply Motor Settings</button>";
  h += "</div>";

  // Config Management
  h += "<div class='card full-width'>";
  h += "<h2>💾 Configuration Management</h2>";
  h += "<div style='text-align:center;'>";
  h += "<button onclick=\"fetch('/save')\" class='btn'>💾 Save to ESP32 Flash</button>";
  h += "<button onclick=\"fetch('/resetpid')\" class='btn'>🔄 Reset Integrators</button>";
  h += "<button onclick=\"fetch('/defaults')\" class='btn' style='background:#ffc107; color:black;'>⚠️ Load Defaults</button>";
  h += "</div>";
  h += "</div>";

  h += "</div>"; 

  // JS
  h += "<script>";
  h += "let pitchData = []; const maxPoints = 100; let choreoTimeout = null; let choreoRunning = false; const keys = {};";
  
  h += "function updateTelemetry() { fetch('/status').then(r => r.json()).then(d => {";
  h += "document.getElementById('tPitch').innerText = d.pitch.toFixed(1);";
  h += "document.getElementById('tPID').innerText = d.pid.toFixed(0);";
  h += "let stateStr = 'Balancing'; if(d.state == 1) stateStr = 'Running'; if(d.state == 5) stateStr = 'Tipping';";
  h += "document.getElementById('tState').innerText = stateStr;";
  h += "document.getElementById('tCmdL').innerText = d.cmdL; document.getElementById('tCmdR').innerText = d.cmdR;";
  h += "pitchData.push(d.pitch); if (pitchData.length > maxPoints) pitchData.shift(); drawGraph();";
  h += "}).catch(() => {}); }";

  h += "function drawGraph() { const canvas = document.getElementById('graph'); if(!canvas) return;";
  h += "const ctx = canvas.getContext('2d'); const w = canvas.width, h = canvas.height; ctx.clearRect(0, 0, w, h);";
  h += "ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(0, h/2); ctx.lineTo(w, h/2); ctx.stroke();";
  h += "ctx.strokeStyle = '#0f0'; ctx.lineWidth = 2; ctx.beginPath();";
  h += "for (let i = 0; i < pitchData.length; i++) { const x = (i / maxPoints) * w; const y = h/2 - (pitchData[i] / 45) * (h/2);";
  h += "if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); } ctx.stroke(); }";

  h += "function sendSteer(f, t) { fetch('/steer?fwd=' + f + '&turn=' + t); }";
  
  h += "function sendParam() { const params = new URLSearchParams();";
  h += "document.querySelectorAll('.param-input').forEach(el => { params.append(el.name, el.value); });";
  h += "fetch('/set?' + params.toString()).then(() => { alert('Parameters updated and saved!'); }); }";

  h += "window.addEventListener('keydown', e => { if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return; keys[e.key.toLowerCase()] = true; updateManual(); });";
  h += "window.addEventListener('keyup', e => { if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return; keys[e.key.toLowerCase()] = false; updateManual(); });";

  h += "function updateManual() { let f = 0, t = 0;";
  h += "if (keys['w']) f = 500; if (keys['s']) f = -500; if (keys['a']) t = 400; if (keys['d']) t = -400; sendSteer(f, t); }";

  h += "function playChoreo() { if (choreoRunning) return; choreoRunning = true;";
  h += "document.getElementById('choreoStatus').innerText = 'Playing...';";
  h += "const script = document.getElementById('choreoScript').value; const lines = script.split('\\n'); let index = 0;";
  h += "function executeNext() { if (!choreoRunning || index >= lines.length) { sendSteer(0, 0); choreoRunning = false;";
  h += "document.getElementById('choreoStatus').innerText = 'Finished'; return; }";
  h += "const line = lines[index].trim(); index++;";
  h += "if (!line || line.startsWith('#')) { executeNext(); return; }";
  h += "const parts = line.split(/\\s+/);";
  h += "if (parts.length >= 3) { const action = parts[0].toLowerCase(); const val = parseInt(parts[1]); const dur = parseInt(parts[2]);";
  h += "let fwd = 0, turn = 0;";
  h += "if (action === 'fwd') fwd = val; else if (action === 'turn') turn = val; else if (action === 'stop') { fwd = 0; turn = 0; }";
  h += "sendSteer(fwd, turn); choreoTimeout = setTimeout(executeNext, dur); } else { executeNext(); } } executeNext(); }";

  h += "function stopChoreo() { choreoRunning = false; if (choreoTimeout) clearTimeout(choreoTimeout); sendSteer(0, 0);";
  h += "document.getElementById('choreoStatus').innerText = 'Stopped'; }";

  h += "setInterval(updateTelemetry, 100);";
  h += "</script>";
  
  h += "</body></html>";
  return h;
}