// SPDX-License-Identifier: GPL-2.0-only
// WebUI diagnostics, votable inspection, logs, exports, and service lifecycle operations.

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};
use std::thread;
use std::time::Duration;

use crate::config::load_config_and_policy;
use crate::sys::{
    clear_all_forces, clear_control_forces, clear_kernel_hooks, find_module_pids,
    find_module_pids_fast, format_compact_ts, format_ymd_hms, ht_hold_clear, kill_module_procs,
    parse_u64_strict, read_full, read_trimmed, shell_temp_inject_clear, sync_plc_force_buck,
    SysEnv, SHUTDOWN_VOT_NODES, VOT_NODES,
};

use super::csv::{emit_csv_list_body, validate_csv_name};
use super::err_out;

fn emit_nodes_body(env: &SysEnv) -> String {
    let mut out = String::new();
    let mmi = read_trimmed(&env.mmi_file).unwrap_or_else(|| "NA".into());
    out.push_str(&format!("MMI={}\n", if mmi.is_empty() { "NA" } else { &mmi }));
    let mut eff_lines = Vec::new();
    let mut nodes: Vec<&str> = VOT_NODES.to_vec();
    if env.vot_dir.join("VOOC_CURR").is_dir() && !nodes.contains(&"VOOC_CURR") {
        // Place VOOC_CURR right after PPS_CURR for clean protocol grouping in diagnostics.
        if let Some(pos) = nodes.iter().position(|&n| n == "PPS_CURR") {
            nodes.insert(pos + 1, "VOOC_CURR");
        } else {
            nodes.push("VOOC_CURR");
        }
    }
    for &sd in SHUTDOWN_VOT_NODES {
        if env.vot_dir.join(sd).is_dir() && !nodes.contains(&sd) {
            nodes.push(sd);
        }
    }
    for &v in &nodes {
        let fa = read_trimmed(&env.vot_dir.join(v).join("force_active"))
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "NA".into());
        let fv = read_trimmed(&env.vot_dir.join(v).join("force_val"))
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "NA".into());
        out.push_str(&format!("FAV={}|{}|{}\n", v, fa, fv));
        if let Some(st) = read_full(&env.vot_dir.join(v).join("status")) {
            for line in st.lines() {
                if let Some(pos) = line.find("effective=") {
                    let name = line.split(':').next().unwrap_or(v).trim();
                    let eff = line[pos + "effective=".len()..].trim();
                    eff_lines.push(format!("EFF={}|{}\n", name, eff));
                }
            }
        }
    }
    for e in eff_lines {
        out.push_str(&e);
    }
    out
}

fn tail_lines(path: &Path, n: usize) -> String {
    match read_full(path) {
        Some(text) => {
            let lines: Vec<&str> = text.lines().collect();
            let start = lines.len().saturating_sub(n);
            let mut out = lines[start..].join("\n");
            out.push('\n');
            out
        }
        None => "(暂无日志)\n".to_string(),
    }
}

pub fn cmd_nodes(env: &SysEnv) -> String {
    format!("RESULT=ok\n{}", emit_nodes_body(env))
}

pub fn cmd_diag(env: &SysEnv) -> String {
    format!(
        "RESULT=ok\n{}{}---BEGIN---\n{}",
        emit_nodes_body(env),
        emit_csv_list_body(env),
        tail_lines(&env.log_file(), 120)
    )
}

pub fn cmd_stop_and_clear(env: &SysEnv) -> String {
    kill_module_procs(env, true);
    clear_all_forces(env, false, None);
    let _ = sync_plc_force_buck(env, false);
    clear_kernel_hooks(env);
    shell_temp_inject_clear(env);
    ht_hold_clear(env);
    let _ = fs::remove_file(env.thermal_file());
    let _ = fs::remove_file(env.state_file());
    let _ = fs::remove_file(env.wait_pid_file());
    crate::adv_info::clear_session_adv_info(env);
    if env.log_file().is_file() {
        if let Ok(mut f) = OpenOptions::new().append(true).open(env.log_file()) {
            let _ = writeln!(f, "[{}] STOP_AND_CLEAR", format_ymd_hms());
        }
    }
    "RESULT=ok\nCODE=ok\n".to_string()
}

pub fn cmd_clear_forces(env: &SysEnv) -> (i32, String) {
    let pids = find_module_pids_fast(env);
    if pids.ctl_pid != 0 {
        return (1, err_out("controller_running", None));
    }
    clear_all_forces(env, false, None);
    let _ = sync_plc_force_buck(env, false);
    (0, "RESULT=ok\nCODE=ok\n".to_string())
}

pub fn cmd_restart_service(env: &SysEnv) -> (i32, String) {
    kill_module_procs(env, true);
    let gauge_rate = load_config_and_policy(env).0.gauge_rate;
    clear_control_forces(env, false, Some(gauge_rate));
    let _ = sync_plc_force_buck(env, false);
    clear_kernel_hooks(env);
    shell_temp_inject_clear(env);
    let _ = fs::remove_file(env.thermal_file());
    let _ = fs::remove_file(env.state_file());
    let _ = fs::remove_file(env.wait_pid_file());
    // Preserve `.session_adv` when restarting while still plugged in (dmesg may have rotated).
    if read_trimmed(&env.usb_online_file).as_deref() != Some("1") {
        crate::adv_info::clear_session_adv_info(env);
    }
    let _ = fs::remove_dir_all(env.service_lock_dir());

    let self_exe = std::env::current_exe().unwrap_or_else(|_| env.mod_dir.join("bin/cvchg"));
    let spawn_ok = Command::new(&self_exe)
        .arg("service-daemon")
        .env("MODDIR", &env.mod_dir)
        .env("LOG_DIR", &env.log_dir)
        .env("CONF", &env.conf_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false);

    if !spawn_ok {
        return (1, err_out("service_start_failed", Some("spawn")));
    }

    for _ in 0..10 {
        let pids = find_module_pids(env);
        if pids.svc_pid != 0 {
            return (0, format!("RESULT=ok\nCODE=ok\nSVC_PID={}\n", pids.svc_pid));
        }
        thread::sleep(Duration::from_millis(200));
    }

    (1, err_out("service_start_failed", Some("no_svc_pid")))
}

pub fn cmd_logs(env: &SysEnv, n_arg: Option<&str>) -> String {
    let n = n_arg
        .and_then(parse_u64_strict)
        .filter(|&v| v <= 99999)
        .map(|v| (v as usize).clamp(10, 300))
        .unwrap_or(120);
    format!(
        "RESULT=ok\nLOG_PATH={}\n---BEGIN---\n{}",
        env.log_file().display(),
        tail_lines(&env.log_file(), n)
    )
}

pub fn cmd_export(env: &SysEnv, kind: &str, args: &[String]) -> (i32, String) {
    if fs::create_dir_all(&env.export_dir).is_err() {
        return (1, err_out("mkdir_failed", None));
    }
    match kind {
        "log" => {
            let src = env.log_file();
            if !src.is_file() {
                return (1, err_out("not_found", None));
            }
            let out = env
                .export_dir
                .join(format!("cvchg-{}.log", format_compact_ts()));
            if fs::copy(&src, &out).is_err() {
                return (1, err_out("copy_failed", None));
            }
            (0, format!("RESULT=ok\nPATH={}\n", out.display()))
        }
        "csv" => {
            let bn = args.first().map(|s| s.as_str()).unwrap_or("");
            if !validate_csv_name(bn) {
                return (1, err_out("invalid_filename", None));
            }
            let src = env.log_dir.join(bn);
            if !src.is_file() {
                return (1, err_out("not_found", None));
            }
            let out = env.export_dir.join(bn);
            if fs::copy(&src, &out).is_err() {
                return (1, err_out("copy_failed", None));
            }
            (0, format!("RESULT=ok\nPATH={}\n", out.display()))
        }
        "bundle" => {
            let mut selected_csv: Option<&str> = None;
            let mut include_dmesg = true;
            for raw in args {
                if let Some(v) = raw.strip_prefix("dmesg=") {
                    include_dmesg = v != "0" && !v.eq_ignore_ascii_case("false");
                } else if let Some(v) = raw.strip_prefix("csv=") {
                    if !v.is_empty() {
                        selected_csv = Some(v);
                    }
                } else if validate_csv_name(raw) {
                    selected_csv = Some(raw.as_str());
                }
            }
            match crate::bundle::export_diag_bundle(env, selected_csv, include_dmesg) {
                Ok(rep) => (
                    0,
                    format!(
                        "RESULT=ok\nCODE=ok\nPATH={}\nBYTES={}\nFILES={}\nCSV_COUNT={}\nDMESG_LINES={}\n",
                        rep.path.display(),
                        rep.bytes,
                        rep.files,
                        rep.csv_count,
                        rep.dmesg_lines
                    ),
                ),
                Err(code) => (1, err_out(code, None)),
            }
        }
        _ => (1, err_out("invalid_arg", None)),
    }
}
