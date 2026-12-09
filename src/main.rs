use eframe::egui;
use egui::{Color32, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot, PlotPoints, Points, VLine};
use serialport::{SerialPort, SerialPortInfo};
use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::time::{Duration, Instant};

struct DataRecord {
    elapsed_s: f64,
    setpoint: f64,
    ramped_sp: f64,
    rpm: f64,
    pwm: i32,
}

#[derive(Default)]
struct StepAnalyzer {
    active: bool,
    step_start_t: f64,
    initial_rpm: f64,
    target_sp: f64,
    prev_t: f64,
    prev_err_sign: f64,

    // Metrik Transien
    t_10: Option<f64>,
    t_90: Option<f64>,
    rise_time: Option<f64>,
    peak_overshoot_pct: f64,
    peak_point: Option<[f64; 2]>, // [t, rpm] untuk marker grafik

    // Metrik Settling & Steady-State
    settling_time: Option<f64>,
    settling_abs_t: Option<f64>, // Waktu absolut garis pemisah Transien | Steady-State
    last_out_of_band_t: f64,
    ss_error_sum: f64,
    ss_abs_error_sum: f64,
    ss_sample_count: u32,
    steady_state_error: Option<f64>,
    steady_state_ripple: Option<f64>,

    // Metrik Osilasi (Ringing / Hunting)
    reached_target_once: bool,
    oscillation_crossings: u32,
    peak_times: Vec<f64>,
    last_rpm: f64,
    was_rising: bool,
    oscillation_freq_hz: Option<f64>,

    // Performa Kumulatif
    itae: f64,
}

impl StepAnalyzer {
    fn trigger_new_step(&mut self, current_t: f64, current_rpm: f64, new_sp: f64) {
        self.active = true;
        self.step_start_t = current_t;
        self.initial_rpm = current_rpm;
        self.target_sp = new_sp;
        self.prev_t = current_t;
        self.prev_err_sign = (new_sp - current_rpm).signum();

        self.t_10 = None;
        self.t_90 = None;
        self.rise_time = None;
        self.peak_overshoot_pct = 0.0;
        self.peak_point = None;

        self.settling_time = None;
        self.settling_abs_t = None;
        self.last_out_of_band_t = current_t;
        self.ss_error_sum = 0.0;
        self.ss_abs_error_sum = 0.0;
        self.ss_sample_count = 0;
        self.steady_state_error = None;
        self.steady_state_ripple = None;

        self.reached_target_once = false;
        self.oscillation_crossings = 0;
        self.peak_times.clear();
        self.last_rpm = current_rpm;
        self.was_rising = new_sp > current_rpm;
        self.oscillation_freq_hz = None;

        self.itae = 0.0;
    }

    fn update(&mut self, t: f64, rpm: f64, sp: f64) {
        if !self.active || (sp - self.target_sp).abs() > 1.0 {
            if sp.abs() > 1.0 {
                self.trigger_new_step(t, rpm, sp);
            } else {
                self.active = false;
            }
            return;
        }

        let step_amp = self.target_sp - self.initial_rpm;
        if step_amp.abs() < 10.0 {
            return;
        }

        let dt_step = (t - self.step_start_t).max(0.0);
        let dt_sample = (t - self.prev_t).max(0.0);
        self.prev_t = t;

        let dir = step_amp.signum();
        let progress = (rpm - self.initial_rpm) * dir;
        let target_delta = step_amp.abs();

        // 1. Rise Time (10% -> 90%)
        if self.t_10.is_none() && progress >= 0.10 * target_delta {
            self.t_10 = Some(dt_step);
        }
        if self.t_90.is_none() && progress >= 0.90 * target_delta {
            self.t_90 = Some(dt_step);
            if let Some(t10) = self.t_10 {
                self.rise_time = Some((dt_step - t10).max(0.0));
            }
        }

        // 2. Overshoot (%OS) & Koordinat Titik Puncak
        let overshoot_val = (rpm - self.target_sp) * dir;
        if overshoot_val > 0.0 {
            let os_pct = (overshoot_val / target_delta) * 100.0;
            if os_pct > self.peak_overshoot_pct {
                self.peak_overshoot_pct = os_pct;
                self.peak_point = Some([t, rpm]);
            }
        }

        // 3. Deteksi Osilasi (Setpoint Crossings & Frekuensi Puncak)
        let signed_err = (self.target_sp - rpm) * dir;
        if signed_err <= 0.0 {
            self.reached_target_once = true;
        }
        if self.reached_target_once {
            let curr_sign = signed_err.signum();
            if curr_sign != 0.0 && curr_sign != self.prev_err_sign {
                self.oscillation_crossings += 1;
                self.prev_err_sign = curr_sign;
            }

            let is_rising = (rpm - self.last_rpm) * dir > 0.5;
            if self.was_rising && !is_rising && (rpm - self.target_sp).abs() > 12.0 {
                if let Some(&last_pk_t) = self.peak_times.last() {
                    let period = t - last_pk_t;
                    if period > 0.08 {
                        self.oscillation_freq_hz = Some(1.0 / period);
                    }
                }
                self.peak_times.push(t);
            }
            self.was_rising = is_rising;
        }
        self.last_rpm = rpm;

        // 4. Settling Time (±2% band, min ±10 RPM)
        let band = (self.target_sp.abs() * 0.02).max(10.0);
        let abs_error = (self.target_sp - rpm).abs();

        if abs_error > band {
            self.last_out_of_band_t = t;
            self.settling_time = None;
            self.settling_abs_t = None;
        } else if (t - self.last_out_of_band_t) >= 0.4 {
            self.settling_time = Some((self.last_out_of_band_t - self.step_start_t).max(0.0));
            self.settling_abs_t = Some(self.last_out_of_band_t);
        }

        // 5. ITAE (0..5 detik pertama)
        if dt_step <= 5.0 {
            self.itae += dt_step * abs_error * dt_sample;
        }

        // 6. Steady-State Error & Ripple (setelah settling atau > 1.8s)
        let in_ss_phase = self.settling_time.is_some() || dt_step >= 1.8;
        if in_ss_phase {
            self.ss_error_sum += self.target_sp - rpm;
            self.ss_abs_error_sum += abs_error;
            self.ss_sample_count += 1;
            let n = self.ss_sample_count as f64;
            self.steady_state_error = Some(self.ss_error_sum / n);
            self.steady_state_ripple = Some(self.ss_abs_error_sum / n);
        }
    }

    fn damping_status(&self) -> (&'static str, Color32) {
        if !self.active {
            return ("Idle", Color32::GRAY);
        }
        if self.oscillation_crossings >= 4 {
            return ("Oscillating / Hunting", Color32::from_rgb(220, 38, 38));
        }
        if self.peak_overshoot_pct > 2.0 || self.oscillation_crossings >= 1 {
            return ("Underdamped", Color32::from_rgb(217, 119, 6));
        }
        ("Over / Critically Damped", Color32::from_rgb(22, 163, 74))
    }
}

struct PidDashboard {
    // Serial state
    available_ports: Vec<SerialPortInfo>,
    selected_port_idx: usize,
    baud_rates: Vec<u32>,
    selected_baud_idx: usize,
    serial_port: Option<Box<dyn SerialPort>>,
    status_text: String,
    rx_buffer: String,
    last_heartbeat: Instant,

    // PID & FOPDT parameters
    kp: f64,
    ki: f64,
    kd: f64,
    kff: f64,
    plant_k: Option<f64>,
    plant_l: Option<f64>,
    setpoint: f64,
    is_tuning: bool,

    // Live Monitoring values
    current_sp: f64,
    current_ramped: f64,
    current_rpm: f64,
    current_pwm: i32,

    // Analyzer
    analyzer: StepAnalyzer,

    // Plotting & Inspection controls
    start_millis: Option<u64>,
    live_window_sec: f64, // 0.0 berarti "All"
    live_scroll: bool,
    freeze_plot: bool,
    show_tolerance_band: bool,
    plot_buffer: VecDeque<(f64, f64, f64, f64, f64)>, // (t, sp, ramped_sp, rpm, pwm)
    frozen_snapshot: Vec<(f64, f64, f64, f64, f64)>,
    records: Vec<DataRecord>,

    popup_message: Option<(String, String)>,
}

impl Default for PidDashboard {
    fn default() -> Self {
        let mut app = Self {
            available_ports: Vec::new(),
            selected_port_idx: 0,
            baud_rates: vec![115200, 57600, 9600],
            selected_baud_idx: 0,
            serial_port: None,
            status_text: "Disconnected".to_string(),
            rx_buffer: String::new(),
            last_heartbeat: Instant::now(),

            kp: 0.25,
            ki: 0.80,
            kd: 0.00,
            kff: 0.00,
            plant_k: None,
            plant_l: None,
            setpoint: 0.0,
            is_tuning: false,

            current_sp: 0.0,
            current_ramped: 0.0,
            current_rpm: 0.0,
            current_pwm: 0,

            analyzer: StepAnalyzer::default(),

            start_millis: None,
            live_window_sec: 15.0,
            live_scroll: true,
            freeze_plot: false,
            show_tolerance_band: true,
            plot_buffer: VecDeque::with_capacity(3000),
            frozen_snapshot: Vec::new(),
            records: Vec::new(),

            popup_message: None,
        };
        app.refresh_ports();
        app
    }
}

impl PidDashboard {
    fn refresh_ports(&mut self) {
        self.available_ports = serialport::available_ports().unwrap_or_default();
        if self.selected_port_idx >= self.available_ports.len() {
            self.selected_port_idx = 0;
        }
    }

    fn connect_serial(&mut self) {
        if self.serial_port.is_some() {
            return;
        }
        let Some(port_info) = self.available_ports.get(self.selected_port_idx) else {
            self.popup_message = Some((
                "Serial".to_string(),
                "Pilih COM port Arduino Due terlebih dahulu.".to_string(),
            ));
            return;
        };

        let port_name = port_info.port_name.clone();
        let baud = self.baud_rates[self.selected_baud_idx];

        match serialport::new(&port_name, baud)
            .timeout(Duration::from_millis(0))
            .open()
        {
            Ok(mut port) => {
                std::thread::sleep(Duration::from_millis(2000));
                let _ = port.clear(serialport::ClearBuffer::Input);
                self.rx_buffer.clear();
                self.last_heartbeat = Instant::now();
                self.status_text = format!("Connected: {}", port_name);
                self.serial_port = Some(port);

                self.send_command("RUN", 0.0);
                self.send_command("KP", self.kp);
                self.send_command("KI", self.ki);
                self.send_command("KD", self.kd);
                self.send_command("KFF", self.kff);
                self.send_command("SP", self.setpoint);
            }
            Err(e) => {
                self.status_text = "Disconnected".to_string();
                self.popup_message = Some(("Serial Error".to_string(), e.to_string()));
            }
        }
    }

    fn disconnect_serial(&mut self) {
        if self.serial_port.is_some() {
            self.send_command("RUN", 0.0);
            self.serial_port = None;
        }
        self.is_tuning = false;
        self.status_text = "Disconnected".to_string();
    }

    fn send_command(&mut self, cmd: &str, val: f64) {
        if let Some(ref mut port) = self.serial_port {
            let msg = format!("{},{}\n", cmd, val);
            if let Err(e) = port.write_all(msg.as_bytes()) {
                self.status_text = format!("Serial error: {}", e);
            } else {
                let _ = port.flush();
                self.last_heartbeat = Instant::now();
            }
        }
    }

    fn read_serial(&mut self) {
        let mut temp_buf = [0u8; 1024];
        let mut read_error = None;

        if let Some(ref mut port) = self.serial_port {
            match port.read(&mut temp_buf) {
                Ok(n) if n > 0 => {
                    let chunk = String::from_utf8_lossy(&temp_buf[..n]);
                    self.rx_buffer.push_str(&chunk);
                }
                Ok(_) => {}
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) => {
                    read_error = Some(e.to_string());
                }
            }
        }

        if let Some(err) = read_error {
            self.status_text = format!("Serial error: {}", err);
            return;
        }

        while let Some(newline_idx) = self.rx_buffer.find('\n') {
            let line = self.rx_buffer[..newline_idx].trim().to_string();
            self.rx_buffer.drain(..=newline_idx);
            if !line.is_empty() {
                self.process_line(&line);
            }
        }

        if self.serial_port.is_some() && self.last_heartbeat.elapsed() >= Duration::from_millis(250)
        {
            self.send_command("PING", 1.0);
        }
    }

    fn process_line(&mut self, line: &str) {
        let parts: Vec<&str> = line.split(',').collect();

        if parts[0] == "TUNED" && (parts.len() == 7 || parts.len() == 4) {
            if let (Ok(new_kp), Ok(new_ki), Ok(new_kd)) = (
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
            ) {
                self.kp = new_kp;
                self.ki = new_ki;
                self.kd = new_kd;

                let mut extra_info = String::new();
                if parts.len() == 7 {
                    if let (Ok(new_kff), Ok(k_gain), Ok(l_dead)) = (
                        parts[4].parse::<f64>(),
                        parts[5].parse::<f64>(),
                        parts[6].parse::<f64>(),
                    ) {
                        self.kff = new_kff;
                        self.plant_k = Some(k_gain);
                        self.plant_l = Some(l_dead);
                        extra_info = format!(
                            "\nKff = {:.4}\nModel FOPDT: K = {:.2} RPM/PWM, L = {:.3} s",
                            new_kff, k_gain, l_dead
                        );
                    }
                }

                self.is_tuning = false;
                self.popup_message = Some((
                    "Auto-Tune Selesai".to_string(),
                    format!(
                        "Parameter PID + Feedforward berhasil dikalibrasi:\n\n\
                         Kp = {:.4}\n\
                         Ki = {:.4}\n\
                         Kd = {:.4}{}",
                        new_kp, new_ki, new_kd, extra_info
                    ),
                ));
            }
            return;
        }

        if parts[0] == "DATA" && (parts.len() == 6 || parts.len() == 5) {
            let parsed = if parts.len() == 6 {
                if let (Ok(m), Ok(sp), Ok(rsp), Ok(rpm), Ok(pwm)) = (
                    parts[1].parse::<u64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                    parts[4].parse::<f64>(),
                    parts[5].parse::<i32>(),
                ) {
                    Some((m, sp, rsp, rpm, pwm))
                } else {
                    None
                }
            } else if let (Ok(m), Ok(sp), Ok(rpm), Ok(pwm)) = (
                parts[1].parse::<u64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
                parts[4].parse::<i32>(),
            ) {
                Some((m, sp, sp, rpm, pwm))
            } else {
                None
            };

            if let Some((millis, sp, ramped_sp, rpm, pwm)) = parsed {
                let start = *self.start_millis.get_or_insert(millis);
                let elapsed = (millis.saturating_sub(start)) as f64 / 1000.0;

                self.current_sp = sp;
                self.current_ramped = ramped_sp;
                self.current_rpm = rpm;
                self.current_pwm = pwm;

                self.analyzer.update(elapsed, rpm, sp);

                if self.plot_buffer.len() >= 3000 {
                    self.plot_buffer.pop_front();
                }
                self.plot_buffer
                    .push_back((elapsed, sp, ramped_sp, rpm, pwm as f64));

                self.records.push(DataRecord {
                    elapsed_s: elapsed,
                    setpoint: sp,
                    ramped_sp,
                    rpm,
                    pwm,
                });
            }
        }
    }

    fn clear_graph(&mut self) {
        self.plot_buffer.clear();
        self.frozen_snapshot.clear();
        self.records.clear();
        self.start_millis = None;
        self.analyzer = StepAnalyzer::default();
    }

    fn save_csv(&mut self) {
        if self.records.is_empty() {
            self.popup_message = Some((
                "CSV".to_string(),
                "Belum ada data untuk disimpan.".to_string(),
            ));
            return;
        }

        if let Some(path) = rfd::FileDialog::new()
            .set_title("Save experiment data")
            .set_file_name("pid_motor_log.csv")
            .add_filter("CSV Files", &["csv"])
            .save_file()
        {
            match File::create(&path) {
                Ok(file) => {
                    let mut writer = BufWriter::new(file);
                    let _ = writeln!(
                        writer,
                        "elapsed_s,setpoint_rpm,ramped_rpm,actual_rpm,pwm"
                    );
                    for r in &self.records {
                        let _ = writeln!(
                            writer,
                            "{:.4},{:.2},{:.2},{:.2},{}",
                            r.elapsed_s, r.setpoint, r.ramped_sp, r.rpm, r.pwm
                        );
                    }
                    let _ = writer.flush();
                    self.popup_message = Some((
                        "CSV".to_string(),
                        format!("Data tersimpan:\n{}", path.display()),
                    ));
                }
                Err(e) => {
                    self.popup_message = Some(("Save Error".to_string(), e.to_string()));
                }
            }
        }
    }
}

impl eframe::App for PidDashboard {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.read_serial();
        ctx.request_repaint_after(Duration::from_millis(20));

        if let Some((title, msg)) = self.popup_message.clone() {
            egui::Window::new(title)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.label(msg);
                    ui.add_space(10.0);
                    if ui.button("OK").clicked() {
                        self.popup_message = None;
                    }
                });
        }

        egui::CentralPanel::default().show(ctx, |ui| {
            // Header
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.label(RichText::new("DC MOTOR SPEED CONTROL").size(20.0).strong());
                    ui.label(
                        RichText::new(
                            "Transient, Oscillation & Steady-State Response Analyzer",
                        )
                        .color(Color32::GRAY),
                    );
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let status_color = if self.serial_port.is_some() {
                        Color32::from_rgb(22, 163, 74)
                    } else {
                        Color32::GRAY
                    };
                    ui.label(RichText::new(&self.status_text).color(status_color).strong());
                });
            });
            ui.add_space(4.0);

            // 1. Serial Connection Bar
            ui.group(|ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Serial:").strong());
                    let selected_port_label = self
                        .available_ports
                        .get(self.selected_port_idx)
                        .map(|p| p.port_name.clone())
                        .unwrap_or_else(|| "No Ports".to_string());

                    egui::ComboBox::from_id_salt("port_combo")
                        .selected_text(selected_port_label)
                        .width(150.0)
                        .show_ui(ui, |ui| {
                            for (idx, port) in self.available_ports.iter().enumerate() {
                                ui.selectable_value(
                                    &mut self.selected_port_idx,
                                    idx,
                                    &port.port_name,
                                );
                            }
                        });

                    if ui.button("Refresh").clicked() {
                        self.refresh_ports();
                    }

                    ui.label("Baud:");
                    egui::ComboBox::from_id_salt("baud_combo")
                        .selected_text(self.baud_rates[self.selected_baud_idx].to_string())
                        .width(85.0)
                        .show_ui(ui, |ui| {
                            for (idx, baud) in self.baud_rates.iter().enumerate() {
                                ui.selectable_value(
                                    &mut self.selected_baud_idx,
                                    idx,
                                    baud.to_string(),
                                );
                            }
                        });

                    if ui.button("Connect").clicked() {
                        self.connect_serial();
                    }
                    if ui.button("Disconnect").clicked() {
                        self.disconnect_serial();
                    }
                });
            });

            ui.add_space(4.0);

            // 2. Controls Row
            ui.columns(3, |cols| {
                cols[0].group(|ui| {
                    ui.set_min_height(105.0);
                    ui.label(RichText::new("Controller Gains (PID + FF)").strong());
                    egui::Grid::new("pid_grid").num_columns(4).show(ui, |ui| {
                        ui.label("Kp");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.kp)
                                    .range(0.0..=50.0)
                                    .speed(0.01)
                                    .fixed_decimals(3),
                            )
                            .changed()
                        {
                            self.send_command("KP", self.kp);
                        }

                        ui.label("Ki");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.ki)
                                    .range(0.0..=50.0)
                                    .speed(0.01)
                                    .fixed_decimals(3),
                            )
                            .changed()
                        {
                            self.send_command("KI", self.ki);
                        }
                        ui.end_row();

                        ui.label("Kd");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.kd)
                                    .range(0.0..=50.0)
                                    .speed(0.005)
                                    .fixed_decimals(3),
                            )
                            .changed()
                        {
                            self.send_command("KD", self.kd);
                        }

                        ui.label("Kff");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.kff)
                                    .range(0.0..=5.0)
                                    .speed(0.005)
                                    .fixed_decimals(4),
                            )
                            .changed()
                        {
                            self.send_command("KFF", self.kff);
                        }
                        ui.end_row();
                    });

                    if let (Some(k), Some(l)) = (self.plant_k, self.plant_l) {
                        ui.label(
                            RichText::new(format!("FOPDT: K={:.2}, L={:.3}s", k, l))
                                .size(11.0)
                                .color(Color32::from_rgb(37, 99, 235)),
                        );
                    }
                });

                cols[1].group(|ui| {
                    ui.set_min_height(105.0);
                    ui.label(RichText::new("Speed Setpoint & Step Test").strong());
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.setpoint)
                                .range(-4500.0..=4500.0)
                                .speed(10.0)
                                .fixed_decimals(1)
                                .suffix(" RPM"),
                        )
                        .changed()
                    {
                        self.send_command("SP", self.setpoint);
                    }

                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        for preset in [0.0, 1000.0, 2000.0, -1500.0] {
                            if ui.small_button(format!("{:.0}", preset)).clicked() {
                                self.setpoint = preset;
                                self.send_command("SP", self.setpoint);
                            }
                        }
                    });
                });

                cols[2].group(|ui| {
                    ui.set_min_height(105.0);
                    ui.label(RichText::new("Motor Control").strong());
                    let btn_size = egui::vec2(ui.available_width(), 23.0);

                    if ui
                        .add_sized(
                            btn_size,
                            egui::Button::new(
                                RichText::new("START").color(Color32::WHITE).strong(),
                            )
                            .fill(Color32::from_rgb(22, 163, 74)),
                        )
                        .clicked()
                    {
                        if self.serial_port.is_none() {
                            self.popup_message = Some((
                                "Not connected".to_string(),
                                "Hubungkan Arduino terlebih dahulu.".to_string(),
                            ));
                        } else {
                            self.send_command("KP", self.kp);
                            self.send_command("KI", self.ki);
                            self.send_command("KD", self.kd);
                            self.send_command("KFF", self.kff);
                            self.send_command("SP", self.setpoint);
                            self.send_command("RUN", 1.0);
                        }
                    }

                    let tune_label = if self.is_tuning {
                        "TUNING (~2.5s)..."
                    } else {
                        "AUTO-TUNE PID"
                    };
                    if ui
                        .add_enabled(
                            !self.is_tuning,
                            egui::Button::new(
                                RichText::new(tune_label).color(Color32::WHITE).strong(),
                            )
                            .fill(Color32::from_rgb(217, 119, 6))
                            .min_size(btn_size),
                        )
                        .clicked()
                    {
                        if self.serial_port.is_none() {
                            self.popup_message = Some((
                                "Not connected".to_string(),
                                "Hubungkan Arduino terlebih dahulu.".to_string(),
                            ));
                        } else {
                            self.is_tuning = true;
                            self.send_command("TUNE", 1.0);
                        }
                    }

                    if ui
                        .add_sized(
                            btn_size,
                            egui::Button::new(
                                RichText::new("STOP").color(Color32::WHITE).strong(),
                            )
                            .fill(Color32::from_rgb(169, 50, 38)),
                        )
                        .clicked()
                    {
                        self.is_tuning = false;
                        self.send_command("RUN", 0.0);
                    }
                });
            });

            ui.add_space(4.0);

            // 3. Panel Analisis Lengkap: Live | Transient & Oscillation | Steady-State
            ui.columns(3, |cols| {
                // Panel 1: Live Values
                cols[0].group(|ui| {
                    ui.label(RichText::new("Live State").strong());
                    ui.columns(3, |c| {
                        c[0].label(RichText::new("Target").size(11.0).color(Color32::GRAY));
                        c[0].label(
                            RichText::new(format!("{:.0}", self.current_sp))
                                .size(16.0)
                                .strong(),
                        );

                        c[1].label(RichText::new("Actual RPM").size(11.0).color(Color32::GRAY));
                        c[1].label(
                            RichText::new(format!("{:.1}", self.current_rpm))
                                .size(16.0)
                                .color(Color32::from_rgb(22, 163, 74))
                                .strong(),
                        );

                        c[2].label(RichText::new("PWM").size(11.0).color(Color32::GRAY));
                        c[2].label(
                            RichText::new(format!("{}", self.current_pwm))
                                .size(16.0)
                                .strong(),
                        );
                    });
                });

                // Panel 2: Transient & Oscillation Analysis
                cols[1].group(|ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("Transient & Oscillation").strong());
                        let (status_lbl, status_col) = self.analyzer.damping_status();
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new(status_lbl).size(11.0).color(status_col).strong());
                        });
                    });

                    let tr_str = self
                        .analyzer
                        .rise_time
                        .map(|v| format!("{:.2}s", v))
                        .unwrap_or_else(|| "-".to_string());
                    let os_str = format!("{:.1}%", self.analyzer.peak_overshoot_pct);
                    let osc_str = if let Some(freq) = self.analyzer.oscillation_freq_hz {
                        format!("{}x ({:.1}Hz)", self.analyzer.oscillation_crossings, freq)
                    } else {
                        format!("{}x", self.analyzer.oscillation_crossings)
                    };

                    ui.columns(3, |c| {
                        c[0].label(RichText::new("Rise (tr)").size(11.0).color(Color32::GRAY));
                        c[0].label(RichText::new(tr_str).size(15.0).strong());

                        c[1].label(RichText::new("Overshoot").size(11.0).color(Color32::GRAY));
                        c[1].label(RichText::new(os_str).size(15.0).strong());

                        c[2].label(RichText::new("Oscillation").size(11.0).color(Color32::GRAY));
                        c[2].label(RichText::new(osc_str).size(15.0).strong());
                    });
                });

                // Panel 3: Settling & Steady-State Analysis
                cols[2].group(|ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("Steady-State (±2%)").strong());
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("Re-Trigger").clicked() {
                                let last_t = self.plot_buffer.back().map(|d| d.0).unwrap_or(0.0);
                                self.analyzer.trigger_new_step(
                                    last_t,
                                    self.current_rpm,
                                    self.current_sp,
                                );
                            }
                        });
                    });

                    let ts_str = self
                        .analyzer
                        .settling_time
                        .map(|v| format!("{:.2}s", v))
                        .unwrap_or_else(|| "Settling...".to_string());
                    let ess_str = self
                        .analyzer
                        .steady_state_error
                        .map(|v| format!("{:.1}", v))
                        .unwrap_or_else(|| "-".to_string());
                    let itae_str = format!("{:.1}", self.analyzer.itae);

                    ui.columns(3, |c| {
                        c[0].label(RichText::new("Settling (ts)").size(11.0).color(Color32::GRAY));
                        c[0].label(RichText::new(ts_str).size(15.0).strong());

                        c[1].label(RichText::new("SS Error").size(11.0).color(Color32::GRAY));
                        c[1].label(RichText::new(ess_str).size(15.0).strong());

                        c[2].label(RichText::new("ITAE Score").size(11.0).color(Color32::GRAY));
                        c[2].label(RichText::new(itae_str).size(15.0).strong());
                    });
                });
            });

            ui.add_space(4.0);

            // 4. Dual Plot:
            //    - Plot Atas  : RPM vs Setpoint saja (bersih)
            //    - Plot Bawah : Analisis Transient, Ramped Target, ±2% Band & Peak Overshoot
            ui.group(|ui| {
                let total_plot_height = (ui.available_height() - 36.0).max(200.0);
                let top_height = total_plot_height * 0.50;
                let bottom_height = total_plot_height * 0.48;

                // Pilih sumber data: live buffer atau snapshot yang di-freeze
                let active_data: Vec<(f64, f64, f64, f64, f64)> = if self.freeze_plot {
                    self.frozen_snapshot.clone()
                } else {
                    self.plot_buffer.iter().copied().collect()
                };

                let latest_t = active_data.last().map(|d| d.0).unwrap_or(0.0);
                let first_t = active_data.first().map(|d| d.0).unwrap_or(0.0);

                let (x_min, x_max) = if self.live_window_sec <= 0.0 {
                    (first_t, latest_t.max(5.0))
                } else {
                    let xmax = latest_t.max(self.live_window_sec);
                    let xmin = (xmax - self.live_window_sec).max(0.0);
                    (xmin, xmax)
                };

                // --- PLOT ATAS: RPM VS SETPOINT (BERSIH) ---
                let sp_pts_top: PlotPoints = active_data.iter().map(|d| [d.0, d.1]).collect();
                let rpm_pts_top: PlotPoints = active_data.iter().map(|d| [d.0, d.3]).collect();

                let mut top_plot = Plot::new("rpm_plot")
                    .legend(Legend::default())
                    .y_axis_label("Speed (RPM)")
                    .height(top_height)
                    .link_axis("time_axis", true, false);

                if self.live_scroll && !self.freeze_plot {
                    top_plot = top_plot.include_x(x_min).include_x(x_max);
                }

                top_plot.show(ui, |plot_ui| {
                    plot_ui.line(
                        Line::new(sp_pts_top)
                            .color(Color32::from_rgb(37, 99, 235))
                            .width(2.0)
                            .name("Setpoint"),
                    );
                    plot_ui.line(
                        Line::new(rpm_pts_top)
                            .color(Color32::from_rgb(22, 163, 74))
                            .width(2.2)
                            .name("Actual RPM"),
                    );
                });

                // --- PLOT BAWAH: ANALISIS TRANSIENT, RAMPED TARGET & PEAK OVERSHOOT ---
                let sp_pts_bot: PlotPoints = active_data.iter().map(|d| [d.0, d.1]).collect();
                let ramp_pts_bot: PlotPoints = active_data.iter().map(|d| [d.0, d.2]).collect();
                let rpm_pts_bot: PlotPoints = active_data.iter().map(|d| [d.0, d.3]).collect();

                let mut bottom_plot = Plot::new("transient_analysis_plot")
                    .legend(Legend::default())
                    .x_axis_label("Elapsed time (s)  [Scroll wheel: Zoom | Drag: Pan]")
                    .y_axis_label("Transient Analysis (RPM)")
                    .height(bottom_height)
                    .link_axis("time_axis", true, false);

                if self.live_scroll && !self.freeze_plot {
                    bottom_plot = bottom_plot.include_x(x_min).include_x(x_max);
                }

                bottom_plot.show(ui, |plot_ui| {
                    // Pita toleransi ±2%
                    if self.show_tolerance_band && self.current_sp.abs() > 1.0 {
                        let band = (self.current_sp.abs() * 0.02).max(10.0);
                        let upper_pts: PlotPoints =
                            active_data.iter().map(|d| [d.0, d.1 + band]).collect();
                        let lower_pts: PlotPoints =
                            active_data.iter().map(|d| [d.0, d.1 - band]).collect();

                        plot_ui.line(
                            Line::new(upper_pts)
                                .color(Color32::from_rgba_unmultiplied(150, 150, 150, 140))
                                .style(LineStyle::Dotted { spacing: 4.0 })
                                .name("±2% Band"),
                        );
                        plot_ui.line(
                            Line::new(lower_pts)
                                .color(Color32::from_rgba_unmultiplied(150, 150, 150, 140))
                                .style(LineStyle::Dotted { spacing: 4.0 }),
                        );
                    }

                    // Garis Vertikal Pembatas Zona: Transient (Kiri) | Steady-State (Kanan)
                    if let Some(ts_abs) = self.analyzer.settling_abs_t {
                        plot_ui.vline(
                            VLine::new(ts_abs)
                                .color(Color32::from_rgb(14, 165, 233))
                                .style(LineStyle::Dashed { length: 5.0 })
                                .name("Transient | Steady-State"),
                        );
                    }

                    plot_ui.line(
                        Line::new(sp_pts_bot)
                            .color(Color32::from_rgb(37, 99, 235))
                            .width(1.6)
                            .name("Setpoint"),
                    );
                    plot_ui.line(
                        Line::new(ramp_pts_bot)
                            .color(Color32::from_rgb(234, 88, 12))
                            .width(1.5)
                            .style(LineStyle::Dashed { length: 6.0 })
                            .name("Ramped Target"),
                    );
                    plot_ui.line(
                        Line::new(rpm_pts_bot)
                            .color(Color32::from_rgb(22, 163, 74))
                            .width(2.0)
                            .name("Actual RPM"),
                    );

                    // Marker Titik Puncak Overshoot
                    if let Some(pk) = self.analyzer.peak_point {
                        plot_ui.points(
                            Points::new(vec![pk])
                                .color(Color32::from_rgb(220, 38, 38))
                                .radius(5.0)
                                .name("Peak Overshoot"),
                        );
                    }
                });
            });

            // 5. Bottom Controls & Sampling Inspection Bar
            ui.horizontal(|ui| {
                if ui.button("Save CSV").clicked() {
                    self.save_csv();
                }
                if ui.button("Clear Graph").clicked() {
                    self.clear_graph();
                }

                ui.separator();

                // Tombol Freeze untuk inspeksi/zoom grafik secara santai
                let freeze_label = if self.freeze_plot {
                    "▶ Resume Live"
                } else {
                    "⏸ Freeze / Inspect"
                };
                if ui.button(freeze_label).clicked() {
                    self.freeze_plot = !self.freeze_plot;
                    if self.freeze_plot {
                        self.frozen_snapshot = self.plot_buffer.iter().copied().collect();
                    }
                }

                ui.checkbox(&mut self.live_scroll, "Auto-Scroll");
                ui.checkbox(&mut self.show_tolerance_band, "±2% Band");

                ui.separator();
                ui.label("Window:");
                for (label, sec) in [("5s", 5.0), ("15s", 15.0), ("30s", 30.0), ("All", 0.0)] {
                    if ui
                        .selectable_label((self.live_window_sec - sec).abs() < 0.1, label)
                        .clicked()
                    {
                        self.live_window_sec = sec;
                    }
                }
            });
        });
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.disconnect_serial();
    }
}

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 800.0])
            .with_title("DC Motor — Transient, Oscillation & Steady-State Analyzer"),
        ..Default::default()
    };

    eframe::run_native(
        "DC Motor PID Dashboard",
        options,
        Box::new(|cc| {
            cc.egui_ctx.set_visuals(egui::Visuals::light());
            Ok(Box::<PidDashboard>::default())
        }),
    )
}