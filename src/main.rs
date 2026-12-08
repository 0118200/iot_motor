use eframe::egui;
use egui::{Color32, RichText};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use serialport::{SerialPort, SerialPortInfo};
use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::time::{Duration, Instant};

struct DataRecord {
    elapsed_s: f64,
    setpoint: f64,
    rpm: f64,
    pwm: i32,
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

    // PID & Control parameters
    kp: f64,
    ki: f64,
    kd: f64,
    setpoint: f64,
    is_tuning: bool,

    // Live Monitoring values
    current_sp: f64,
    current_rpm: f64,
    current_pwm: i32,

    // Plotting & Logging data
    start_millis: Option<u64>,
    live_window_sec: f64,
    live_scroll: bool,
    plot_buffer: VecDeque<(f64, f64, f64)>, // (elapsed, setpoint, rpm)
    records: Vec<DataRecord>,

    // Notification modal state
    popup_message: Option<(String, String)>, // (Title, Body)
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

            kp: 1.5,
            ki: 2.5,
            kd: 0.0,
            setpoint: 0.0,
            is_tuning: false,

            current_sp: 0.0,
            current_rpm: 0.0,
            current_pwm: 0,

            start_millis: None,
            live_window_sec: 15.0,
            live_scroll: true,
            plot_buffer: VecDeque::with_capacity(1500),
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
                // Tunggu reset otomatis Arduino saat serial terbuka
                std::thread::sleep(Duration::from_millis(2000));
                let _ = port.clear(serialport::ClearBuffer::Input);
                self.rx_buffer.clear();
                self.last_heartbeat = Instant::now();
                self.status_text = format!("Connected: {}", port_name);
                self.serial_port = Some(port);

                // Inisialisasi parameter awal ke mikrokontroler
                self.send_command("RUN", 0.0);
                self.send_command("KP", self.kp);
                self.send_command("KI", self.ki);
                self.send_command("KD", self.kd);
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

        // Proses baris per baris jika ada delimiter '\n'
        while let Some(newline_idx) = self.rx_buffer.find('\n') {
            let line = self.rx_buffer[..newline_idx].trim().to_string();
            self.rx_buffer.drain(..=newline_idx);
            if !line.is_empty() {
                self.process_line(&line);
            }
        }

        // Heartbeat setiap 250ms
        if self.serial_port.is_some() && self.last_heartbeat.elapsed() >= Duration::from_millis(250)
        {
            self.send_command("PING", 1.0);
        }
    }

    fn process_line(&mut self, line: &str) {
        let parts: Vec<&str> = line.split(',').collect();

        if parts.len() == 4 && parts[0] == "TUNED" {
            if let (Ok(new_kp), Ok(new_ki), Ok(new_kd)) = (
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
            ) {
                self.kp = new_kp;
                self.ki = new_ki;
                self.kd = new_kd;
                self.is_tuning = false;

                self.popup_message = Some((
                    "Auto-Tune Selesai".to_string(),
                    format!(
                        "Parameter PI (FOPDT SIMC) berhasil dikalibrasi:\n\n\
                         Kp = {:.3}\n\
                         Ki = {:.3}\n\
                         Kd = {:.3}\n\n\
                         Atur Setpoint RPM lalu klik START untuk menjalankan motor.",
                        new_kp, new_ki, new_kd
                    ),
                ));
            }
            return;
        }

        if parts.len() == 5 && parts[0] == "DATA" {
            if let (Ok(millis), Ok(sp), Ok(rpm), Ok(pwm)) = (
                parts[1].parse::<u64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
                parts[4].parse::<i32>(),
            ) {
                let start = *self.start_millis.get_or_insert(millis);
                let elapsed = (millis.saturating_sub(start)) as f64 / 1000.0;

                self.current_sp = sp;
                self.current_rpm = rpm;
                self.current_pwm = pwm;

                if self.plot_buffer.len() >= 1500 {
                    self.plot_buffer.pop_front();
                }
                self.plot_buffer.push_back((elapsed, sp, rpm));

                self.records.push(DataRecord {
                    elapsed_s: elapsed,
                    setpoint: sp,
                    rpm,
                    pwm,
                });
            }
        }
    }

    fn clear_graph(&mut self) {
        self.plot_buffer.clear();
        self.records.clear();
        self.start_millis = None;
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
                    let _ = writeln!(writer, "elapsed_s,setpoint_rpm,actual_rpm,pwm");
                    for r in &self.records {
                        let _ = writeln!(
                            writer,
                            "{:.4},{:.2},{:.2},{}",
                            r.elapsed_s, r.setpoint, r.rpm, r.pwm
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
        // Polling serial terus-menerus setiap ~20ms
        self.read_serial();
        ctx.request_repaint_after(Duration::from_millis(20));

        // Popup Dialog (pengganti QMessageBox)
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
            ui.label(RichText::new("DC MOTOR SPEED CONTROL").size(22.0).strong());
            ui.label(
                RichText::new("Arduino Due • IBT-2 / BTN7960 • FOPDT Auto-Tune & Live PID")
                    .color(Color32::GRAY),
            );
            ui.add_space(8.0);

            // 1. Serial Connection Group
            ui.group(|ui| {
                ui.label(RichText::new("Serial Connection").strong());
                ui.horizontal(|ui| {
                    ui.label("Port:");
                    let selected_port_label = self
                        .available_ports
                        .get(self.selected_port_idx)
                        .map(|p| p.port_name.clone())
                        .unwrap_or_else(|| "No Ports".to_string());

                    egui::ComboBox::from_id_salt("port_combo")
                        .selected_text(selected_port_label)
                        .width(180.0)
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
                        .width(90.0)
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

                    ui.add_space(10.0);
                    let status_color = if self.serial_port.is_some() {
                        Color32::from_rgb(22, 163, 74)
                    } else {
                        Color32::GRAY
                    };
                    ui.label(RichText::new(&self.status_text).color(status_color).strong());
                });
            });

            ui.add_space(6.0);

            // 2. Controls Row (3 Columns)
            ui.columns(3, |cols| {
                // Kolom 1: PID Parameters
                cols[0].group(|ui| {
                    ui.set_min_height(115.0);
                    ui.label(RichText::new("PID Parameters").strong());
                    egui::Grid::new("pid_grid").num_columns(2).show(ui, |ui| {
                        ui.label("Kp");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.kp)
                                    .range(0.0..=50.0)
                                    .speed(0.05)
                                    .fixed_decimals(3),
                            )
                            .changed()
                        {
                            self.send_command("KP", self.kp);
                        }
                        ui.end_row();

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
                                    .speed(0.01)
                                    .fixed_decimals(3),
                            )
                            .changed()
                        {
                            self.send_command("KD", self.kd);
                        }
                        ui.end_row();
                    });
                });

                // Kolom 2: Speed Setpoint
                cols[1].group(|ui| {
                    ui.set_min_height(115.0);
                    ui.label(RichText::new("Speed Setpoint").strong());
                    ui.label("Target speed (signed)");
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.setpoint)
                                .range(-3000.0..=3000.0)
                                .speed(5.0)
                                .fixed_decimals(1)
                                .suffix(" RPM"),
                        )
                        .changed()
                    {
                        self.send_command("SP", self.setpoint);
                    }
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Positive: forward | Negative: reverse")
                            .size(11.0)
                            .color(Color32::GRAY),
                    );
                });

                // Kolom 3: Motor Control
                cols[2].group(|ui| {
                    ui.set_min_height(115.0);
                    ui.label(RichText::new("Motor Control").strong());

                    let btn_size = egui::vec2(ui.available_width(), 26.0);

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
                            self.send_command("SP", self.setpoint);
                            self.send_command("RUN", 1.0);
                        }
                    }

                    let tune_label = if self.is_tuning {
                        "TUNING (3 DETIK)..."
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

            ui.add_space(6.0);

            // 3. Live Monitoring Group
            ui.group(|ui| {
                ui.label(RichText::new("Live Monitoring").strong());
                ui.columns(4, |cols| {
                    cols[0].label("Setpoint");
                    cols[0].label(
                        RichText::new(format!("{:.1} RPM", self.current_sp))
                            .size(22.0)
                            .strong(),
                    );

                    cols[1].label("Actual RPM");
                    cols[1].label(
                        RichText::new(format!("{:.1} RPM", self.current_rpm))
                            .size(22.0)
                            .strong(),
                    );

                    cols[2].label("PWM Output");
                    cols[2].label(
                        RichText::new(format!("{}", self.current_pwm))
                            .size(22.0)
                            .strong(),
                    );

                    cols[3].label("Error");
                    cols[3].label(
                        RichText::new(format!("{:.1} RPM", self.current_sp - self.current_rpm))
                            .size(22.0)
                            .strong(),
                    );
                });
            });

            ui.add_space(6.0);

            // 4. Live Plot (Oscilloscope Mode)
            ui.group(|ui| {
                ui.label(RichText::new("Setpoint vs Actual RPM (Live)").strong());

                let sp_points: PlotPoints = self
                    .plot_buffer
                    .iter()
                    .map(|&(t, sp, _)| [t, sp])
                    .collect();
                let rpm_points: PlotPoints = self
                    .plot_buffer
                    .iter()
                    .map(|&(t, _, rpm)| [t, rpm])
                    .collect();

                let sp_line = Line::new(sp_points)
                    .color(Color32::from_rgb(37, 99, 235))
                    .width(2.0)
                    .name("Setpoint");

                let rpm_line = Line::new(rpm_points)
                    .color(Color32::from_rgb(22, 163, 74))
                    .width(2.0)
                    .name("Actual RPM");

                let mut plot = Plot::new("pid_live_plot")
                    .legend(Legend::default())
                    .x_axis_label("Elapsed time (s)")
                    .y_axis_label("Speed (RPM)")
                    .height(ui.available_height() - 36.0);

                if self.live_scroll {
                    let latest_t = self.plot_buffer.back().map(|d| d.0).unwrap_or(0.0);
                    let x_max = latest_t.max(self.live_window_sec);
                    let x_min = (x_max - self.live_window_sec).max(0.0);
                    plot = plot.include_x(x_min).include_x(x_max);
                }

                plot.show(ui, |plot_ui| {
                    plot_ui.line(sp_line);
                    plot_ui.line(rpm_line);
                });
            });

            // 5. Bottom Controls
            ui.horizontal(|ui| {
                if ui.button("Save CSV").clicked() {
                    self.save_csv();
                }
                if ui.button("Clear Graph").clicked() {
                    self.clear_graph();
                }
                ui.add_space(15.0);
                ui.checkbox(&mut self.live_scroll, "Live Auto-Scroll (15s window)");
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
            .with_inner_size([1050.0, 720.0])
            .with_title("DC Motor — Conventional & Auto-Tune PID Dashboard"),
        ..Default::default()
    };

    eframe::run_native(
        "DC Motor PID Dashboard",
        options,
        Box::new(|cc| {
            // Gunakan tema terang agar mirip dengan PyQtGraph background="w"
            cc.egui_ctx.set_visuals(egui::Visuals::light());
            Ok(Box::<PidDashboard>::default())
        }),
    )
}