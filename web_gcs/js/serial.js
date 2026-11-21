/**
 * FC_ISI Ground Control Station - Web Serial & Telemetry Parser
 * Direct USB CDC-ACM communication via navigator.serial
 */

class SerialTelemetryManager {
  constructor(onDataCallback, onStatusCallback) {
    this.onData = onDataCallback;
    this.onStatus = onStatusCallback;
    this.port = null;
    this.reader = null;
    this.readableStreamClosed = null;
    this.isConnected = false;

    // Line buffer for streaming serial data
    this.lineBuffer = "";
  }

  isSupported() {
    return "serial" in navigator;
  }

  async connect(baudRate = 115200) {
    if (!this.isSupported()) {
      alert("Trình duyệt của bạn chưa hỗ trợ Web Serial API. Vui lòng sử dụng Google Chrome hoặc Microsoft Edge mới nhất!");
      return false;
    }

    try {
      // Prompt user to select Pixhawk COM port
      this.port = await navigator.serial.requestPort();
      await this.port.open({ baudRate: baudRate });

      this.isConnected = true;
      if (this.onStatus) this.onStatus({ connected: true, msg: "Connected to Pixhawk USB" });

      // Read serial loop
      this.readLoop();
      return true;
    } catch (err) {
      console.error("Serial connection failed:", err);
      if (this.onStatus) this.onStatus({ connected: false, msg: err.message });
      return false;
    }
  }

  async readLoop() {
    const textDecoder = new TextDecoderStream();
    this.readableStreamClosed = this.port.readable.pipeTo(textDecoder.writable);
    this.reader = textDecoder.readable.getReader();

    try {
      while (true) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) {
          this.processStreamChunk(value);
        }
      }
    } catch (err) {
      console.warn("Serial read error:", err);
    } finally {
      this.reader.releaseLock();
    }
  }

  processStreamChunk(chunk) {
    this.lineBuffer += chunk;
    const lines = this.lineBuffer.split(/\r?\n/);
    // Keep the last incomplete part in the buffer
    this.lineBuffer = lines.pop();

    for (const line of lines) {
      const trimmed = line.trim();
      if (trimmed.length > 0) {
        this.parseTelemetryLine(trimmed);
      }
    }
  }

  parseTelemetryLine(line) {
    // 1. Pixhawk ChibiOS Heartbeat format:
    // [PIXHAWK CHIBIOS] Heartbeat #8 | Uptime: 67203 ms
    const hbMatch = line.match(/Heartbeat\s+#(\d+)\s+\|\s+Uptime:\s+(\d+)\s+ms/i);
    if (hbMatch) {
      const count = parseInt(hbMatch[1], 10);
      const uptime = parseInt(hbMatch[2], 10);
      if (this.onData) {
        this.onData({
          type: "heartbeat",
          count: count,
          uptime: uptime,
          raw: line
        });
      }
      return;
    }

    // 2. Parsed NMEA/ASCII IMU message ($IMU,ax,ay,az,gx,gy,gz)
    if (line.startsWith("$IMU")) {
      const parts = line.split(",");
      if (parts.length >= 7) {
        if (this.onData) {
          this.onData({
            type: "imu",
            ax: parseFloat(parts[1]),
            ay: parseFloat(parts[2]),
            az: parseFloat(parts[3]),
            gx: parseFloat(parts[4]),
            gy: parseFloat(parts[5]),
            gz: parseFloat(parts[6]),
            raw: line
          });
        }
        return;
      }
    }

    // 3. Parsed AHRS orientation ($AHRS,roll,pitch,yaw,alt)
    if (line.startsWith("$AHRS")) {
      const parts = line.split(",");
      if (parts.length >= 4) {
        if (this.onData) {
          this.onData({
            type: "ahrs",
            roll: parseFloat(parts[1]),
            pitch: parseFloat(parts[2]),
            yaw: parseFloat(parts[3]),
            altitude: parts[4] ? parseFloat(parts[4]) : 0.0,
            raw: line
          });
        }
        return;
      }
    }

    // Generic Raw line
    if (this.onData) {
      this.onData({ type: "raw", raw: line });
    }
  }

  async disconnect() {
    if (this.reader) {
      await this.reader.cancel();
      await this.readableStreamClosed.catch(() => {});
      this.reader = null;
      this.readableStreamClosed = null;
    }
    if (this.port) {
      await this.port.close();
      this.port = null;
    }
    this.isConnected = false;
    if (this.onStatus) this.onStatus({ connected: false, msg: "Disconnected" });
  }
}

window.SerialTelemetryManager = SerialTelemetryManager;
