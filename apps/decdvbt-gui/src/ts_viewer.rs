// made by CasualArclamp
//! The transport stream analyser window: what the multiplex carries, as the
//! tables say (services and their streams, the network) and as the packets
//! show (PIDs with rates and continuity, the tables heard).

use decdvbt_engine::TsView;
use decdvbt_ts::{Programme, ca_system_name, service_type_name};
use eframe::egui::{self, Color32, RichText, Ui};

use crate::epg_view::local_stamp;
use crate::services;

const AMBER: Color32 = Color32::from_rgb(255, 176, 40);
const RED: Color32 = Color32::from_rgb(255, 90, 80);

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum Tab {
    #[default]
    Services,
    Pids,
    Tables,
    Network,
    Stream,
    Docsis,
}

#[derive(Default)]
pub struct TsViewer {
    pub open: bool,
    tab: Tab,
}

impl TsViewer {
    pub fn new(open: bool) -> Self {
        TsViewer {
            open,
            tab: Tab::default(),
        }
    }

    pub fn show(&mut self, ctx: &egui::Context, view: &TsView) {
        let mut open = self.open;
        egui::Window::new("Transport stream")
            .id(egui::Id::new("ts_viewer"))
            .open(&mut open)
            .default_size([760.0, 520.0])
            .resizable(true)
            .show(ctx, |ui| {
                let docsis = view.report.docsis.is_some();
                ui.horizontal(|ui| {
                    for (t, name) in [
                        (Tab::Services, "Services"),
                        (Tab::Pids, "PIDs"),
                        (Tab::Tables, "Tables"),
                        (Tab::Network, "Network"),
                        (Tab::Stream, "Stream"),
                    ] {
                        ui.selectable_value(&mut self.tab, t, name);
                    }
                    // Only a stream that carries one has the tab.
                    if docsis {
                        ui.selectable_value(&mut self.tab, Tab::Docsis, "DOCSIS");
                    }
                });
                ui.separator();
                egui::ScrollArea::both()
                    .auto_shrink([false, false])
                    .show(ui, |ui| match self.tab {
                        Tab::Services => services_tab(ui, view),
                        Tab::Pids => pids_tab(ui, view),
                        Tab::Tables => tables_tab(ui, view),
                        Tab::Network => network_tab(ui, view),
                        Tab::Stream => stream_tab(ui, view),
                        Tab::Docsis => docsis_tab(ui, view),
                    });
            });
        self.open = open;
    }
}

fn services_tab(ui: &mut Ui, view: &TsView) {
    let r = &*view.report;
    if r.programmes.is_empty() {
        // A DOCSIS downstream has none: its network instead.
        if r.docsis.is_some() {
            docsis_tab(ui, view);
        } else {
            ui.label(RichText::new("no services yet").weak());
        }
        return;
    }
    for p in services::ordered(r) {
        let title = format!(
            "{} {}  (service {}, PMT {:#06x}{})",
            p.lcn.map_or(String::new(), |n| format!("[{n}]")),
            p.name.as_deref().unwrap_or("?"),
            p.number,
            p.pmt_pid,
            p.pcr_pid
                .map_or(String::new(), |c| format!(", PCR {c:#06x}")),
        );
        egui::CollapsingHeader::new(RichText::new(title).strong())
            .id_salt(("svc", p.number))
            .default_open(false)
            .show(ui, |ui| service_details(ui, p));
    }
}

fn service_details(ui: &mut Ui, p: &Programme) {
    if let Some(t) = p.service_type {
        ui.label(format!("type: {}", service_type_name(t)));
    }
    if let Some(n) = &p.provider {
        ui.label(format!("provider: {n}"));
    }
    for e in &p.streams {
        ui.label(format!("  {:#06x}  {}", e.pid, e.describe()));
    }
    if !p.ca_systems.is_empty() {
        let names: Vec<String> = p
            .ca_systems
            .iter()
            .map(|&s| format!("{} ({s:#06x})", ca_system_name(s)))
            .collect();
        ui.label(RichText::new(format!("scrambled: {}", names.join(", "))).color(AMBER));
    } else if p.free_ca {
        ui.label(RichText::new("the SDT says it may be scrambled").color(AMBER));
    }
    for (label, e) in [("now", &p.now), ("next", &p.next)] {
        if let Some(e) = e {
            ui.label(format!(
                "{label}: {} ({} min{})",
                e.name,
                e.duration_min,
                e.start
                    .as_ref()
                    .map_or(String::new(), |s| format!(", {s} UTC"))
            ));
        }
    }
}

fn pids_tab(ui: &mut Ui, view: &TsView) {
    let r = &*view.report;
    egui::Grid::new("pids")
        .striped(true)
        .num_columns(8)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            for h in [
                "PID",
                "what",
                "service",
                "packets",
                "kbit/s",
                "CC err",
                "TEI",
                "scrambled",
            ] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for row in &r.pids {
                let s = &row.stats;
                ui.label(format!("{:#06x}", row.pid));
                ui.label(&row.kind);
                ui.label(row.service.as_deref().unwrap_or(""));
                ui.label(s.packets.to_string());
                ui.label(format!("{:.0}", s.rate_bps / 1e3));
                let bad = |ui: &mut Ui, n: u64| {
                    if n > 0 {
                        ui.label(RichText::new(n.to_string()).color(RED));
                    } else {
                        ui.label("0");
                    }
                };
                bad(ui, s.cc_errors);
                bad(ui, s.errors);
                ui.label(if s.scrambled > 0 {
                    s.scrambled.to_string()
                } else {
                    String::new()
                });
                ui.end_row();
            }
        });
}

fn table_name(tid: u8) -> String {
    match tid {
        0x00 => "PAT".into(),
        0x01 => "CAT".into(),
        0x02 => "PMT".into(),
        0x40 => "NIT (this network)".into(),
        0x41 => "NIT (other network)".into(),
        0x42 => "SDT (this stream)".into(),
        0x46 => "SDT (other stream)".into(),
        0x4A => "BAT".into(),
        0x4E => "EIT present/following (this stream)".into(),
        0x4F => "EIT present/following (other stream)".into(),
        0x50..=0x5F => format!("EIT schedule (this stream) {tid:#04x}"),
        0x60..=0x6F => format!("EIT schedule (other stream) {tid:#04x}"),
        0x70 => "TDT".into(),
        0x73 => "TOT".into(),
        t => format!("table {t:#04x}"),
    }
}

fn tables_tab(ui: &mut Ui, view: &TsView) {
    let r = &*view.report;
    egui::Grid::new("tables")
        .striped(true)
        .num_columns(3)
        .spacing([14.0, 2.0])
        .show(ui, |ui| {
            for h in ["PID", "table", "sections"] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for &(pid, tid, n) in &r.tables {
                ui.label(format!("{pid:#06x}"));
                ui.label(table_name(tid));
                ui.label(n.to_string());
                ui.end_row();
            }
        });
    if r.bad_sections > 0 {
        ui.label(RichText::new(format!("{} sections failed their CRC", r.bad_sections)).color(RED));
    }
}

fn network_tab(ui: &mut Ui, view: &TsView) {
    let n = &view.report.network;
    ui.label(format!(
        "network {} {}",
        n.network_id.map_or("?".into(), |i| format!("{i:#06x}")),
        n.name.as_deref().unwrap_or("")
    ));
    if n.transponders.is_empty() {
        ui.label(RichText::new("the NIT has not been heard").weak());
        return;
    }
    ui.add_space(4.0);
    for t in &n.transponders {
        let this = Some(t.ts_id) == view.report.ts_id;
        let mark = if this { "  ← this" } else { "" };
        // The width: "1 MHz" for DecDVB-T's own narrow DVB-T, "1.712 MHz".
        let width = |khz: u32| match khz {
            0 => String::new(),
            k if k % 1000 == 0 => format!("  {} MHz", k / 1000),
            k => format!("  {:.3} MHz", f64::from(k) / 1e3),
        };
        let head = match (t.terrestrial, t.t2) {
            _ if t.cable.is_some() => {
                let c = t.cable.expect("checked");
                format!(
                    "{:.3} MHz  DVB-C {}  ts {:#06x}{mark}",
                    c.centre_hz as f64 / 1e6,
                    c.describe(),
                    t.ts_id,
                )
            }
            (Some(ter), _) => format!(
                "{:.3} MHz  {}{}  ts {:#06x}{mark}",
                ter.centre_hz as f64 / 1e6,
                ter.describe(),
                width(ter.bandwidth_khz),
                t.ts_id,
            ),
            (None, Some(t2)) => format!(
                "{}  {}{}  ts {:#06x}{mark}",
                t2.centre_hz
                    .map_or("?".into(), |c| format!("{:.3} MHz", c as f64 / 1e6)),
                t2.describe(),
                width(t2.bandwidth_khz),
                t.ts_id,
            ),
            (None, None) => format!("ts {:#06x}  onid {:#06x}", t.ts_id, t.onid),
        };
        egui::CollapsingHeader::new(RichText::new(head).strong())
            .id_salt(("ts", t.ts_id, t.onid))
            .default_open(this)
            .show(ui, |ui| {
                for &(sid, ty) in &t.services {
                    let lcn = t.lcns.iter().find(|l| l.0 == sid);
                    let name = view
                        .report
                        .programmes
                        .iter()
                        .find(|p| p.number == sid)
                        .and_then(|p| p.name.as_deref())
                        .unwrap_or("");
                    ui.label(format!(
                        "  {:>3} {sid:#06x} {:<20} {}{}",
                        lcn.map_or(String::new(), |l| l.1.to_string()),
                        name,
                        service_type_name(ty),
                        if lcn.is_some_and(|l| !l.2) {
                            "  (hidden)"
                        } else {
                            ""
                        },
                    ));
                }
            });
    }
}

fn stream_tab(ui: &mut Ui, view: &TsView) {
    let r = &*view.report;
    egui::Grid::new("stream")
        .num_columns(2)
        .spacing([14.0, 3.0])
        .show(ui, |ui| {
            let mut row = |k: &str, v: String| {
                ui.label(RichText::new(k).weak());
                ui.label(v);
                ui.end_row();
            };
            row(
                "transport stream id",
                r.ts_id.map_or("—".into(), |i| format!("{i:#06x}")),
            );
            row("packets", view.packets.to_string());
            row("rate", format!("{:.2} Mbit/s", view.rate_bps / 1e6));
            row("UTC", r.utc.clone().unwrap_or_else(|| "—".into()));
            row(
                "local time",
                match (r.utc_unix, r.local_time) {
                    (Some(t), lt) => local_stamp(t, lt),
                    _ => "—".into(),
                },
            );
            row(
                "offset from UTC",
                r.local_time.map_or("—".into(), |l| {
                    format!(
                        "{:+} min now, {:+} min after the change",
                        l.offset_min, l.next_offset_min
                    )
                }),
            );
            row("bad sections", r.bad_sections.to_string());
            row("packets lost before the hub", view.dropped.to_string());
            row("packets lost to the player", view.tap_dropped.to_string());
        });
}

/// A DOCSIS downstream's network: its channels and their use (the user data
/// is not opened, and nothing of a modem is shown).
fn docsis_tab(ui: &mut Ui, view: &TsView) {
    let Some(d) = view.report.docsis.as_ref() else {
        ui.label(RichText::new("no DOCSIS on this stream").weak());
        return;
    };
    ui.label(
        RichText::new(
            "Cable internet (DOCSIS). Its network as the CMTS announces it to every modem; \
             the user data is not opened, and modems are only counted.",
        )
        .weak(),
    );
    ui.add_space(4.0);
    egui::Grid::new("docsis")
        .num_columns(2)
        .spacing([14.0, 3.0])
        .show(ui, |ui| {
            let mut row = |k: &str, v: String| {
                ui.label(RichText::new(k).weak());
                ui.label(v);
                ui.end_row();
            };
            row(
                "MAC frames",
                format!("{} ({} times lost and found again)", d.frames, d.resyncs),
            );
            row("downstream load", format!("{:.0} %", 100.0 * d.load));
            if d.data_frames > 0 {
                let pct = |n: u64| 100.0 * n as f64 / d.data_frames as f64;
                row(
                    "user data",
                    format!(
                        "{} frames, {:.1} MB, {:.0} % encrypted (BPI+), {:.0} % with a DSID",
                        d.data_frames,
                        d.data_bytes as f64 / 1e6,
                        pct(d.encrypted_frames),
                        pct(d.dsid_frames)
                    ),
                );
            }
            row(
                "management version",
                match d.max_version {
                    1 => "1 (DOCSIS 1.x messages)".into(),
                    4 => "4 (DOCSIS 3.0)".into(),
                    5 => "5 (DOCSIS 3.1)".into(),
                    v => v.to_string(),
                },
            );
            row(
                "messages",
                d.messages
                    .iter()
                    .map(|(_, name, n)| format!("{name} {n}"))
                    .collect::<Vec<_>>()
                    .join(", "),
            );
            if let Some(m) = &d.mdd {
                row("IP provisioning", m.ip_mode.unwrap_or("?").into());
                row(
                    "early authentication",
                    m.early_auth
                        .map_or("?", |e| if e { "on" } else { "off" })
                        .into(),
                );
            }
        });
    if let Some(m) = &d.mdd {
        ui.add_space(6.0);
        ui.label(RichText::new(format!("Downstreams ({})", m.downstreams.len())).strong());
        egui::Grid::new("docsis_ds")
            .striped(true)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                for h in ["id", "MHz", "QAM", "annex", ""] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for c in &m.downstreams {
                    ui.label(c.id.to_string());
                    ui.label(format!("{:.3}", f64::from(c.freq_hz) / 1e6));
                    ui.label(c.qam);
                    ui.label(if c.qam == "OFDM" {
                        "–".to_string()
                    } else {
                        c.annex.to_string()
                    });
                    let mut note = Vec::new();
                    if c.primary {
                        note.push("primary capable");
                    }
                    if c.qam == "OFDM" {
                        note.push("DOCSIS 3.1, frequency of its PLC");
                    }
                    if c.id == m.this_channel {
                        note.push("this one");
                    }
                    ui.label(note.join(", "));
                    ui.end_row();
                }
            });
    }
    if !d.ofdm.is_empty() {
        ui.add_space(6.0);
        ui.label(
            RichText::new(format!("OFDM downstreams, DOCSIS 3.1 ({})", d.ofdm.len())).strong(),
        );
        let opt = |v: Option<u16>| v.map_or("?".into(), |n| n.to_string());
        egui::Grid::new("docsis_ofdm")
            .striped(true)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                for h in [
                    "id", "MHz", "width", "FFT", "prefix", "roll-off", "PLC MHz", "pilots",
                    "notched", "",
                ] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for c in &d.ofdm {
                    ui.label(c.id.to_string());
                    ui.label(format!(
                        "{:.3}–{:.3}",
                        f64::from(c.low_hz) / 1e6,
                        f64::from(c.high_hz) / 1e6
                    ));
                    ui.label(format!("{:.1} MHz", f64::from(c.width_hz()) / 1e6));
                    ui.label(format!("{}K, {} kHz", c.fft / 1024, c.spacing_hz / 1000));
                    ui.label(opt(c.cyclic_prefix));
                    ui.label(opt(c.roll_off));
                    ui.label(
                        c.plc_hz
                            .map_or("?".into(), |f| format!("{:.3}", f64::from(f) / 1e6)),
                    );
                    ui.label(c.pilots.to_string());
                    ui.label(c.notched.to_string());
                    ui.label(if c.primary == Some(true) {
                        "primary capable"
                    } else {
                        ""
                    });
                    ui.end_row();
                }
            });
        if d.ofdm.iter().any(|c| !c.profiles.is_empty()) {
            ui.add_space(4.0);
            ui.label(RichText::new("Profiles (bit loading of the data subcarriers)").strong());
            egui::Grid::new("docsis_profiles")
                .striped(true)
                .spacing([14.0, 2.0])
                .show(ui, |ui| {
                    for h in ["channel", "profile", "bits", "gross", "loading"] {
                        ui.label(RichText::new(h).weak());
                    }
                    ui.end_row();
                    for c in &d.ofdm {
                        for p in &c.profiles {
                            ui.label(c.id.to_string());
                            ui.label(p.name());
                            ui.label(format!("{:.2}", p.mean_bits));
                            ui.label(format!("{:.0} Mb/s", p.gross_bps / 1e6));
                            ui.label(
                                p.loading
                                    .iter()
                                    .map(|&(b, n)| {
                                        format!("{n} {}", decdvbt_ts::docsis::loading_name(b))
                                    })
                                    .collect::<Vec<_>>()
                                    .join(", "),
                            );
                            ui.end_row();
                        }
                    }
                });
        }
    }
    if !d.upstreams.is_empty() {
        ui.add_space(6.0);
        ui.label(RichText::new(format!("Upstreams ({})", d.upstreams.len())).strong());
        egui::Grid::new("docsis_us")
            .striped(true)
            .spacing([14.0, 2.0])
            .show(ui, |ui| {
                for h in ["id", "MHz", "MBd", "bursts", "MAPs", "data", "service ids"] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for u in &d.upstreams {
                    ui.label(u.id.to_string());
                    ui.label(if u.freq_hz > 0 {
                        format!("{:.3}", f64::from(u.freq_hz) / 1e6)
                    } else {
                        "?".into()
                    });
                    ui.label(if u.symbol_rate > 0 {
                        format!("{:.2}", f64::from(u.symbol_rate) / 1e6)
                    } else {
                        "?".into()
                    });
                    let mut mods: Vec<&str> = u.bursts.iter().map(|b| b.1).collect();
                    mods.dedup();
                    ui.label(mods.join(" "));
                    ui.label(u.maps.to_string());
                    ui.label(format!("{:.1} %", 100.0 * u.utilisation()));
                    ui.label(u.sids_granted.to_string());
                    ui.end_row();
                }
            });
    }
}
