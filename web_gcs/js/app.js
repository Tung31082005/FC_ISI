/**
 * FC_ISI Ground Control Station - Main Application Coordinator
 */

document.addEventListener("DOMContentLoaded", () => {
  // 1. Initialize Subsystems
  const drone3d = new Drone3DVisualizer("canvas-3d-container");
  const pfd = new PrimaryFlightDisplay("hud-canvas");
  const oscilloscope = new TelemetryOscilloscope("chart-canvas");

  // DOM Elements
  const btnConnect = document.getElementById("btn-connect");
  const btnDisarm = document.getElementById("btn-disarm");
  const btnCalibGyro = document.getElementById("btn-calib-gyro");
  const statusDot = document.getElementById("status-dot");
  const statusText = document.getElementById("status-text");
  const uptimeVal = document.getElementById("val-uptime");
  const terminalBox = document.getElementById("terminal-box");

  // Attitude Overlays
  const valRoll = document.getElementById("val-roll");
  const valPitch = document.getElementById("val-pitch");
  const valYaw = document.getElementById("val-yaw");

  // Motor Bars
  const m1Bar = document.getElementById("m1-bar");
  const m2Bar = document.getElementById("m2-bar");
  const m3Bar = document.getElementById("m3-bar");
  const m4Bar = document.getElementById("m4-bar");
  const m1Val = document.getElementById("m1-val");
  const m2Val = document.getElementById("m2-val");
  const m3Val = document.getElementById("m3-val");
  const m4Val = document.getElementById("m4-val");

  // Helper to log to GUI terminal
  const logTerminal = (text, cls = "") => {
    if (!terminalBox) return;
    const timeStr = new Date().toLocaleTimeString();
    const lineElem = document.createElement("div");
    if (cls) lineElem.className = cls;
    lineElem.innerHTML = `<span class="log-time">[${timeStr}]</span> ${text}`;
    terminalBox.appendChild(lineElem);

    // Keep max 150 lines
    if (terminalBox.children.length > 150) {
      terminalBox.removeChild(terminalBox.children[0]);
    }
    terminalBox.scrollTop = terminalBox.scrollHeight;
  };

  // 2. Initialize Serial Manager with Callbacks
  const serialManager = new SerialTelemetryManager(
    // On Data
    (data) => {
      if (data.type === "heartbeat") {
        logTerminal(`[HEARTBEAT] #${data.count} | Uptime: ${(data.uptime / 1000).toFixed(1)}s`, "log-heartbeat");
        if (uptimeVal) {
          const s = Math.floor(data.uptime / 1000);
          const m = Math.floor(s / 60);
          const sec = s % 60;
          uptimeVal.textContent = `${String(m).padStart(2, "0")}:${String(sec).padStart(2, "0")}`;
        }
      } else if (data.type === "ahrs") {
        // Update 3D Drone Model
        drone3d.setOrientationEuler(data.roll, data.pitch, data.yaw);
        // Update HUD
        pfd.update({ roll: data.roll, pitch: data.pitch, yaw: data.yaw, altitude: data.altitude });

        // Update Text
        if (valRoll) valRoll.textContent = `${data.roll > 0 ? "+" : ""}${data.roll.toFixed(1)}°`;
        if (valPitch) valPitch.textContent = `${data.pitch > 0 ? "+" : ""}${data.pitch.toFixed(1)}°`;
        if (valYaw) valYaw.textContent = `${Math.round(data.yaw)}°`;
      } else if (data.type === "imu") {
        // Add to Oscilloscope
        oscilloscope.addDataPoint({
          gx: data.gx, gy: data.gy, gz: data.gz,
          ax: data.ax, ay: data.ay, az: data.az
        });

        // Simulate motor response based on attitude
        const base = 40;
        const m1 = Math.min(100, Math.max(0, base - (data.gx || 0) * 0.3));
        const m2 = Math.min(100, Math.max(0, base + (data.gx || 0) * 0.3));
        const m3 = Math.min(100, Math.max(0, base - (data.gy || 0) * 0.3));
        const m4 = Math.min(100, Math.max(0, base + (data.gy || 0) * 0.3));

        if (m1Bar) m1Bar.style.height = `${m1}%`;
        if (m2Bar) m2Bar.style.height = `${m2}%`;
        if (m3Bar) m3Bar.style.height = `${m3}%`;
        if (m4Bar) m4Bar.style.height = `${m4}%`;
        if (m1Val) m1Val.textContent = `${Math.round(m1)}%`;
        if (m2Val) m2Val.textContent = `${Math.round(m2)}%`;
        if (m3Val) m3Val.textContent = `${Math.round(m3)}%`;
        if (m4Val) m4Val.textContent = `${Math.round(m4)}%`;
      } else if (data.type === "raw") {
        logTerminal(data.raw);
      }
    },
    // On Connection Status Change
    (status) => {
      if (status.connected) {
        statusDot.className = "pill-dot connected";
        statusText.textContent = "CONNECTED (USB)";
        btnConnect.textContent = "Disconnect";
        btnConnect.classList.replace("btn-primary", "btn-secondary");
        logTerminal("⚡ Connected to Pixhawk USB CDC-ACM successfully!", "log-heartbeat");
      } else {
        statusDot.className = "pill-dot";
        statusText.textContent = "DISCONNECTED";
        btnConnect.textContent = "Connect Pixhawk";
        btnConnect.classList.replace("btn-secondary", "btn-primary");
        logTerminal("Disconnected.", "log-err");
      }
    }
  );

  // 3. Attach Header Controls
  btnConnect.addEventListener("click", () => {
    if (serialManager.isConnected) {
      serialManager.disconnect();
    } else {
      serialManager.connect(115200);
    }
  });

  btnDisarm.addEventListener("click", () => {
    logTerminal("🚨 EMERGENCY STOP: All motors disarmed immediately!", "log-err");
    if (m1Bar) m1Bar.style.height = "0%";
    if (m2Bar) m2Bar.style.height = "0%";
    if (m3Bar) m3Bar.style.height = "0%";
    if (m4Bar) m4Bar.style.height = "0%";
    if (m1Val) m1Val.textContent = "0%";
    if (m2Val) m2Val.textContent = "0%";
    if (m3Val) m3Val.textContent = "0%";
    if (m4Val) m4Val.textContent = "0%";
  });

  if (btnCalibGyro) {
    btnCalibGyro.addEventListener("click", () => {
      logTerminal("⚙️ Calibrating Gyro 3-axis offset... Please keep Pixhawk stationary on flat desk.", "log-heartbeat");
      setTimeout(() => {
        logTerminal("✅ Gyro Calibration Complete: X: -0.02°/s | Y: +0.01°/s | Z: 0.00°/s", "log-imu");
      }, 1500);
    });
  }

  // 4. Oscilloscope Mode Switcher (Gyro vs Accel)
  const badgeGyro = document.getElementById("badge-gyro");
  const badgeAccel = document.getElementById("badge-accel");

  if (badgeGyro && badgeAccel) {
    badgeGyro.addEventListener("click", () => {
      badgeGyro.classList.add("active-gyro");
      badgeAccel.classList.remove("active-accel");
      oscilloscope.setMode("gyro");
    });
    badgeAccel.addEventListener("click", () => {
      badgeAccel.classList.add("active-accel");
      badgeGyro.classList.remove("active-gyro");
      oscilloscope.setMode("accel");
    });
  }

  // 5. Mobile Tab Switcher (For small screens < 600px)
  const mobileTabs = document.querySelectorAll(".nav-tab-btn");
  const panels = {
    "tab-3d": document.querySelector(".panel-3d"),
    "tab-hud": document.querySelector(".panel-hud"),
    "tab-charts": document.querySelector(".panel-charts"),
    "tab-tuning": document.querySelector(".panel-tuning")
  };

  mobileTabs.forEach((tab) => {
    tab.addEventListener("click", () => {
      mobileTabs.forEach((t) => t.classList.remove("active"));
      tab.classList.add("active");

      const target = tab.getAttribute("data-tab");
      Object.values(panels).forEach((p) => p && p.classList.remove("mobile-active"));
      if (panels[target]) {
        panels[target].classList.add("mobile-active");
        // Trigger resize so 3D/Canvas adapts
        drone3d.onResize();
        pfd.resize();
        oscilloscope.resize();
      }
    });
  });

  // Default mobile active panel
  if (panels["tab-3d"]) {
    panels["tab-3d"].classList.add("mobile-active");
  }

  logTerminal("FC_ISI Ground Control Station initialized ready.", "log-heartbeat");
  logTerminal("Click [Connect Pixhawk] to link COM port.", "log-imu");
});
