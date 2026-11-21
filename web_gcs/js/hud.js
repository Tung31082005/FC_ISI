/**
 * FC_ISI Ground Control Station - Primary Flight Display (PFD / HUD)
 * High-performance 60FPS 2D Canvas Artificial Horizon & Flight Instruments
 */

class PrimaryFlightDisplay {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    if (!this.canvas) return;
    this.ctx = this.canvas.getContext("2d");

    // Flight variables
    this.roll = 0;         // degrees (-180 to +180)
    this.pitch = 0;        // degrees (-90 to +90)
    this.yaw = 0;          // degrees (0 to 360)
    this.altitude = 0.0;   // meters
    this.airspeed = 0.0;   // m/s
    this.climbRate = 0.0;  // m/s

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

  update(data) {
    if (data.roll !== undefined) this.roll = data.roll;
    if (data.pitch !== undefined) this.pitch = data.pitch;
    if (data.yaw !== undefined) this.yaw = data.yaw;
    if (data.altitude !== undefined) this.altitude = data.altitude;
    if (data.airspeed !== undefined) this.airspeed = data.airspeed;
    if (data.climbRate !== undefined) this.climbRate = data.climbRate;
  }

  render() {
    requestAnimationFrame(() => this.render());

    if (!this.ctx || this.width <= 0 || this.height <= 0) return;

    const ctx = this.ctx;
    const w = this.width;
    const h = this.height;
    const cx = w / 2;
    const cy = h / 2;

    ctx.clearRect(0, 0, w, h);

    // Save initial state
    ctx.save();

    // 1. Draw Artificial Horizon (Sky / Ground with Pitch & Roll)
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate((this.roll * Math.PI) / 180);

    // Pixels per pitch degree
    const pitchScale = h / 60;
    const pitchOffset = this.pitch * pitchScale;

    // Sky & Ground Rectangles
    const diag = Math.sqrt(w * w + h * h);
    
    // Sky
    ctx.fillStyle = "#0c2438";
    ctx.fillRect(-diag, -diag + pitchOffset, diag * 2, diag);

    // Ground
    ctx.fillStyle = "#1c140a";
    ctx.fillRect(-diag, pitchOffset, diag * 2, diag);

    // Horizon line
    ctx.strokeStyle = "#00f0ff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-diag, pitchOffset);
    ctx.lineTo(diag, pitchOffset);
    ctx.stroke();

    // Pitch Ladder
    ctx.strokeStyle = "rgba(255, 255, 255, 0.75)";
    ctx.fillStyle = "rgba(255, 255, 255, 0.75)";
    ctx.font = "11px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    for (let deg = -60; deg <= 60; deg += 10) {
      if (deg === 0) continue;
      const y = pitchOffset - deg * pitchScale;
      const ladderWidth = Math.abs(deg) % 20 === 0 ? 50 : 30;

      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(-ladderWidth, y);
      ctx.lineTo(ladderWidth, y);
      ctx.stroke();

      // Pitch angle numbers
      ctx.fillText(`${Math.abs(deg)}`, -ladderWidth - 14, y);
      ctx.fillText(`${Math.abs(deg)}`, ladderWidth + 14, y);
    }

    ctx.restore(); // Restore from roll/pitch transform

    // 2. Fixed Center Aircraft Reticle (Symbol - Yellow/Cyan)
    ctx.strokeStyle = "#ffb800";
    ctx.lineWidth = 3;
    ctx.beginPath();
    // Left wing
    ctx.moveTo(cx - 50, cy);
    ctx.lineTo(cx - 18, cy);
    ctx.lineTo(cx - 18, cy + 8);
    // Center pip
    ctx.moveTo(cx - 4, cy);
    ctx.lineTo(cx + 4, cy);
    // Right wing
    ctx.moveTo(cx + 18, cy + 8);
    ctx.lineTo(cx + 18, cy);
    ctx.lineTo(cx + 50, cy);
    ctx.stroke();

    // 3. Roll Arc Indicator (At Top)
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = "rgba(0, 240, 255, 0.4)";
    ctx.lineWidth = 1.5;
    const arcRadius = Math.min(w, h) * 0.42;

    ctx.beginPath();
    ctx.arc(0, 0, arcRadius, (-150 * Math.PI) / 180, (-30 * Math.PI) / 180);
    ctx.stroke();

    // Roll indicator triangle
    ctx.save();
    ctx.rotate((this.roll * Math.PI) / 180);
    ctx.fillStyle = "#00f0ff";
    ctx.beginPath();
    ctx.moveTo(0, -arcRadius + 2);
    ctx.lineTo(-6, -arcRadius + 12);
    ctx.lineTo(6, -arcRadius + 12);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    ctx.restore();

    // 4. Altitude Tape (Right Side)
    const tapeW = 54;
    const altX = w - tapeW - 8;
    ctx.fillStyle = "rgba(13, 18, 31, 0.85)";
    ctx.strokeStyle = "rgba(0, 240, 255, 0.3)";
    ctx.lineWidth = 1;
    ctx.fillRect(altX, 24, tapeW, h - 48);
    ctx.strokeRect(altX, 24, tapeW, h - 48);

    // Altitude value box
    ctx.fillStyle = "rgba(0, 240, 255, 0.2)";
    ctx.fillRect(altX - 4, cy - 14, tapeW + 8, 28);
    ctx.strokeStyle = "#00f0ff";
    ctx.strokeRect(altX - 4, cy - 14, tapeW + 8, 28);

    ctx.fillStyle = "#00f0ff";
    ctx.font = "bold 13px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.fillText(`${this.altitude.toFixed(1)}m`, altX + tapeW / 2, cy + 1);

    ctx.fillStyle = "rgba(255, 255, 255, 0.6)";
    ctx.font = "10px 'JetBrains Mono', monospace";
    ctx.fillText("ALT (m)", altX + tapeW / 2, 38);

    // 5. Compass Heading Tape (Bottom Center)
    const compassW = 160;
    const compassH = 28;
    const compassX = cx - compassW / 2;
    const compassY = h - compassH - 8;

    ctx.fillStyle = "rgba(13, 18, 31, 0.85)";
    ctx.strokeStyle = "rgba(0, 240, 255, 0.3)";
    ctx.fillRect(compassX, compassY, compassW, compassH);
    ctx.strokeRect(compassX, compassY, compassW, compassH);

    ctx.fillStyle = "#00ff9d";
    ctx.font = "bold 13px 'JetBrains Mono', monospace";
    ctx.textAlign = "center";
    ctx.fillText(`HDG: ${Math.round(this.yaw)}°`, cx, compassY + 18);

    ctx.restore();
  }
}

window.PrimaryFlightDisplay = PrimaryFlightDisplay;
