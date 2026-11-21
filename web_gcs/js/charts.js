/**
 * FC_ISI Ground Control Station - Real-time Oscilloscope
 * High-performance 60FPS Canvas waveform plotter for IMU 6-axis & Rate PID
 */

class TelemetryOscilloscope {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    if (!this.canvas) return;
    this.ctx = this.canvas.getContext("2d");

    this.maxPoints = 180; // Rolling buffer size (~3 seconds at 60Hz)
    this.channels = {
      gx: { name: "Gyro X (Roll)", color: "#00f0ff", data: [] },
      gy: { name: "Gyro Y (Pitch)", color: "#00ff9d", data: [] },
      gz: { name: "Gyro Z (Yaw)", color: "#ffb800", data: [] },
      ax: { name: "Accel X", color: "#ff3366", data: [] },
      ay: { name: "Accel Y", color: "#a855f7", data: [] },
      az: { name: "Accel Z", color: "#38bdf8", data: [] }
    };

    this.activeMode = "gyro"; // 'gyro' or 'accel'
    this.scale = 200.0; // deg/s scale

    this.init();
  }

  init() {
    this.resize();
    window.addEventListener("resize", () => this.resize());
    this.render();
  }

  resize() {
    if (!this.canvas) return;
    const rect = this.canvas.parentElement.getBoundingClientRect();
    this.canvas.width = rect.width * (window.devicePixelRatio || 1);
    this.canvas.height = rect.height * (window.devicePixelRatio || 1);
    this.ctx.scale(window.devicePixelRatio || 1, window.devicePixelRatio || 1);
    this.width = rect.width;
    this.height = rect.height;
  }

  setMode(mode) {
    this.activeMode = mode;
    this.scale = mode === "gyro" ? 200.0 : 2.0; // 200 deg/s or 2g
  }

  addDataPoint(data) {
    // data: { gx, gy, gz, ax, ay, az }
    for (const key of Object.keys(this.channels)) {
      if (data[key] !== undefined) {
        this.channels[key].data.push(data[key]);
        if (this.channels[key].data.length > this.maxPoints) {
          this.channels[key].data.shift();
        }
      }
    }
  }

  render() {
    requestAnimationFrame(() => this.render());

    if (!this.ctx || this.width <= 0 || this.height <= 0) return;

    const ctx = this.ctx;
    const w = this.width;
    const h = this.height;
    const cy = h / 2;

    ctx.clearRect(0, 0, w, h);

    // 1. Draw Grid Lines
    ctx.strokeStyle = "rgba(255, 255, 255, 0.05)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    // Center Zero Line
    ctx.moveTo(0, cy);
    ctx.lineTo(w, cy);
    // +Half Scale Line
    ctx.moveTo(0, cy - h / 4);
    ctx.lineTo(w, cy - h / 4);
    // -Half Scale Line
    ctx.moveTo(0, cy + h / 4);
    ctx.lineTo(w, cy + h / 4);
    ctx.stroke();

    // Zero line highlight
    ctx.strokeStyle = "rgba(0, 240, 255, 0.15)";
    ctx.beginPath();
    ctx.moveTo(0, cy);
    ctx.lineTo(w, cy);
    ctx.stroke();

    // 2. Select Active Channels to Plot
    const activeKeys = this.activeMode === "gyro" ? ["gx", "gy", "gz"] : ["ax", "ay", "az"];

    // 3. Draw Waveforms
    activeKeys.forEach((key) => {
      const ch = this.channels[key];
      const pts = ch.data;
      if (pts.length < 2) return;

      ctx.strokeStyle = ch.color;
      ctx.lineWidth = 1.8;
      ctx.beginPath();

      const stepX = w / (this.maxPoints - 1);

      for (let i = 0; i < pts.length; i++) {
        const x = i * stepX;
        // Clamp and normalize to canvas height
        const normalizedVal = pts[i] / this.scale;
        const y = cy - normalizedVal * (h / 2.3);

        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    });

    // 4. Draw Legend & Scale Indicators
    ctx.font = "10px 'JetBrains Mono', monospace";
    ctx.fillStyle = "rgba(255, 255, 255, 0.5)";
    ctx.textAlign = "left";
    ctx.fillText(`+${this.scale} ${this.activeMode === "gyro" ? "°/s" : "g"}`, 8, 14);
    ctx.fillText(`0`, 8, cy - 3);
    ctx.fillText(`-${this.scale} ${this.activeMode === "gyro" ? "°/s" : "g"}`, 8, h - 8);

    // Active Channel Legends at top right
    let legendX = w - 10;
    activeKeys.reverse().forEach((key) => {
      const ch = this.channels[key];
      const latestVal = ch.data.length ? ch.data[ch.data.length - 1].toFixed(1) : "0.0";
      const txt = `${ch.name}: ${latestVal}`;
      ctx.fillStyle = ch.color;
      ctx.textAlign = "right";
      ctx.fillText(txt, legendX, 14);
      legendX -= ctx.measureText(txt).width + 14;
    });
  }
}

window.TelemetryOscilloscope = TelemetryOscilloscope;
