use std::time::Instant;

/// Preset filter responsiveness modes
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterPreset {
    /// Ultra-smooth cinematic damping - perfect for desktop display and stable inspection
    UltraSmooth,
    /// Balanced standard - optimal compromise between zero jitter and agile 30ms response
    Balanced,
    /// Direct / Acro - minimal filtering, passes raw telemetry with maximum responsiveness
    Direct,
}

impl FilterPreset {
    pub fn name(&self) -> &'static str {
        match self {
            Self::UltraSmooth => "SMOOTH",
            Self::Balanced => "BALANCED",
            Self::Direct => "DIRECT",
        }
    }

    pub fn next(&self) -> Self {
        match self {
            Self::UltraSmooth => Self::Balanced,
            Self::Balanced => Self::Direct,
            Self::Direct => Self::UltraSmooth,
        }
    }

    pub fn omega(&self) -> f32 {
        match self {
            Self::UltraSmooth => 10.0,
            Self::Balanced => 20.0,
            Self::Direct => 50.0,
        }
    }

    pub fn deadband_deg(&self) -> f32 {
        match self {
            Self::UltraSmooth => 0.20,
            Self::Balanced => 0.08,
            Self::Direct => 0.00,
        }
    }

    pub fn compass_deadband_deg(&self) -> f32 {
        match self {
            Self::UltraSmooth => 0.40,
            Self::Balanced => 0.20,
            Self::Direct => 0.00,
        }
    }
}

/// 5-sample Moving Median Filter for spike/glitch rejection
#[derive(Debug, Clone)]
pub struct MedianFilter5 {
    buf: [f32; 5],
    idx: usize,
    count: usize,
}

impl MedianFilter5 {
    pub fn new(initial: f32) -> Self {
        Self {
            buf: [initial; 5],
            idx: 0,
            count: 0,
        }
    }

    pub fn push(&mut self, val: f32) -> f32 {
        self.buf[self.idx] = val;
        self.idx = (self.idx + 1) % 5;
        if self.count < 5 {
            self.count += 1;
        }

        let mut sorted = [0.0_f32; 5];
        sorted[..self.count].copy_from_slice(&self.buf[..self.count]);
        sorted[..self.count].sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        sorted[self.count / 2]
    }
}

/// Compute 16-point cardinal direction string from heading in degrees [0, 360)
pub fn compute_cardinal_16(deg: f32) -> &'static str {
    let normalized = (deg % 360.0 + 360.0) % 360.0;
    let idx = ((normalized + 11.25) / 22.5).floor() as usize % 16;
    const CARDINALS: [&str; 16] = [
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
        "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
    ];
    CARDINALS[idx]
}

/// Circular Unit-Vector Compass Smoothing Filter
/// Eliminates the classic scalar median / wrap-around glitch across 0° <-> 360° North.
/// Operates on 2D unit vector (cos ψ, sin ψ) with frame-rate independent exponential damping
/// and resting deadband to simulate a fluid-damped marine/aviation wet compass needle.
pub struct CircularCompassFilter {
    vx: f32,
    vy: f32,
    pub heading_deg: f32,
    pub cardinal: &'static str,
    initialized: bool,
}

impl CircularCompassFilter {
    pub fn new() -> Self {
        Self {
            vx: 1.0,
            vy: 0.0,
            heading_deg: 0.0,
            cardinal: "N",
            initialized: false,
        }
    }

    pub fn update(&mut self, raw_deg: f32, omega: f32, dt: f32, deadband_deg: f32) -> f32 {
        let rad = raw_deg.to_radians();
        let target_x = rad.cos();
        let target_y = rad.sin();

        if !self.initialized {
            self.vx = target_x;
            self.vy = target_y;
            self.heading_deg = (raw_deg % 360.0 + 360.0) % 360.0;
            self.cardinal = compute_cardinal_16(self.heading_deg);
            self.initialized = true;
            return self.heading_deg;
        }

        // Compute shortest angular difference on circle [-180, 180]
        let mut d_ang = raw_deg - self.heading_deg;
        while d_ang > 180.0 {
            d_ang -= 360.0;
        }
        while d_ang < -180.0 {
            d_ang += 360.0;
        }

        // Rest deadband noise gate (suppresses EMI magnetic noise when stationary)
        if d_ang.abs() > deadband_deg {
            let alpha = 1.0_f32 - (-omega * dt).exp();
            self.vx += (target_x - self.vx) * alpha;
            self.vy += (target_y - self.vy) * alpha;

            // Re-normalize 2D unit vector
            let norm = (self.vx * self.vx + self.vy * self.vy).sqrt();
            if norm > 1e-4 {
                self.vx /= norm;
                self.vy /= norm;
            }

            let mut smoothed = self.vy.atan2(self.vx).to_degrees();
            if smoothed < 0.0 {
                smoothed += 360.0;
            } else if smoothed >= 360.0 {
                smoothed -= 360.0;
            }
            self.heading_deg = smoothed;
            self.cardinal = compute_cardinal_16(self.heading_deg);
        }

        self.heading_deg
    }
}

/// Unified Flight Telemetry Filter Subsystem
/// Provides frame-rate independent, spike-free, buttery-smooth motion rendering
pub struct AttitudeFilter {
    pub preset: FilterPreset,
    last_update: Instant,

    // Outlier rejection filters
    roll_median: MedianFilter5,
    pitch_median: MedianFilter5,
    alt_median: MedianFilter5,
    pub compass_filter: CircularCompassFilter,

    // Smoothed display states
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub heading_cardinal: &'static str,
    pub altitude: f32,
    pub climb_rate: f32,
}

impl AttitudeFilter {
    pub fn new() -> Self {
        Self {
            preset: FilterPreset::Balanced,
            last_update: Instant::now(),
            roll_median: MedianFilter5::new(0.0),
            pitch_median: MedianFilter5::new(0.0),
            alt_median: MedianFilter5::new(0.0),
            compass_filter: CircularCompassFilter::new(),
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            heading_cardinal: "N",
            altitude: 0.0,
            climb_rate: 0.0,
        }
    }

    /// Process a new incoming raw telemetry sample and update smoothed outputs.
    /// Uses delta-time exponential damping and deadband noise-floor rejection.
    pub fn update(&mut self, raw_roll: f32, raw_pitch: f32, raw_yaw: f32, raw_alt: f32) {
        let now = Instant::now();
        let dt = (now - self.last_update).as_secs_f32().clamp(0.001, 0.1);
        self.last_update = now;

        // Stage 1: Median filter to eliminate serial glitch spikes on Roll, Pitch, Alt
        let clean_roll = self.roll_median.push(raw_roll);
        let clean_pitch = self.pitch_median.push(raw_pitch);
        let clean_alt = self.alt_median.push(raw_alt);

        // Stage 2: Frame-rate independent exponential factor
        let omega = self.preset.omega();
        let alpha = 1.0_f32 - (-omega * dt).exp();
        let deadband = self.preset.deadband_deg();

        // Roll smoothing with rest deadband
        let d_roll = clean_roll - self.roll;
        if d_roll.abs() > deadband {
            self.roll += (d_roll - d_roll.signum() * deadband * 0.5) * alpha;
        }

        // Pitch smoothing with rest deadband
        let d_pitch = clean_pitch - self.pitch;
        if d_pitch.abs() > deadband {
            self.pitch += (d_pitch - d_pitch.signum() * deadband * 0.5) * alpha;
        }

        // Yaw & Compass: Circular Unit-Vector Damped Filter
        let compass_deadband = self.preset.compass_deadband_deg();
        self.yaw = self.compass_filter.update(raw_yaw, omega, dt, compass_deadband);
        self.heading_cardinal = self.compass_filter.cardinal;

        // Altitude & Climb Rate smoothing (PT1 filter with fc ~ 1.5 Hz)
        let alt_alpha = 1.0_f32 - (-8.0_f32 * dt).exp();
        let prev_alt = self.altitude;
        self.altitude += (clean_alt - self.altitude) * alt_alpha;

        let inst_vsi = (self.altitude - prev_alt) / dt;
        let vsi_alpha = 1.0_f32 - (-5.0_f32 * dt).exp();
        self.climb_rate += (inst_vsi - self.climb_rate) * vsi_alpha;
    }
}
