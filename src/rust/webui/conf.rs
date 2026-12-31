// SPDX-License-Identifier: GPL-2.0-only
// WebUI configuration updates (`cmd_set_conf`, `cmd_reset_conf`) and kernel hook control (`cmd_set_hook`).

use crate::config::{conf_update_keys, conf_write_default, load_config_and_policy};
use crate::device::DevicePolicy;
use crate::sys::{
    clear_kernel_hooks, cvchg_loaded, find_module_pids_fast, read_trimmed,
    set_gauge_update_unlocked, shell_temp_inject_clear, sync_plc_force_buck_unlocked,
    sync_protocol_disables_unlocked, write_raw_line, DirLock, SysEnv,
};

use super::err_out;
use super::status::{ht_hold_status, read_ht_active_fast};

pub fn cmd_set_conf(env: &SysEnv, args: &[String]) -> (i32, String) {
    if args.is_empty() {
        return (1, err_out("invalid_arg", Some("empty_args")));
    }
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return (1, err_out("lock_busy", None)),
    };

    let (mut cfg, mut policy) = load_config_and_policy(env);
    let old_ufcs = cfg.ufcs_enable;
    let old_vooc = cfg.vooc_enable;
    let old_pps = cfg.pps_enable;
    let old_svooc_cv = cfg.svooc_cv_enable;
    let old_svooc_cap = cfg.svooc_cap_max;
    let old_bypass_buck = cfg.bypass_force_buck;
    let old_cell_series = cfg.cell_series;
    let old_gauge = cfg.gauge_rate;
    let old_uv = cfg.uv_config();

    let mut touched_night_win = false;
    let mut touched_uv = false;
    let mut uv_force = false;
    let mut persist_args: Vec<String> = Vec::with_capacity(args.len());
    for arg in args {
        let Some((k, v)) = arg.split_once('=') else {
            return (1, err_out("invalid_arg", Some(arg)));
        };
        if k == "UV_FORCE" {
            match v {
                "0" => uv_force = false,
                "1" => uv_force = true,
                _ => return (1, err_out("invalid_value", Some("UV_FORCE"))),
            }
            continue;
        }
        if matches!(k, "NIGHT_THERMAL_START" | "NIGHT_THERMAL_END") {
            touched_night_win = true;
        }
        if matches!(k, "UV_UNLOCK_ENABLE" | "UV_TARGET_MV" | "UV_NO_SUPER_PS") {
            touched_uv = true;
        }
        if let Err(e) = cfg.set_var(k, v) {
            return (1, err_out(e.code, Some(&e.detail)));
        }
        persist_args.push(arg.clone());
    }

    if persist_args.is_empty() {
        return (1, err_out("invalid_arg", Some("empty_args")));
    }

    if cfg.cell_series != old_cell_series {
        policy = DevicePolicy::resolve(env, cfg.cell_series);
    }

    if touched_night_win && cfg.night_thermal_start == cfg.night_thermal_end {
        return (1, err_out("invalid_value", Some("NIGHT_THERMAL_WINDOW")));
    }

    if let Err(e) = cfg.validate_for(&policy) {
        return (1, err_out(e.code, Some(&e.detail)));
    }

    let new_uv = cfg.uv_config();
    let mut uv_policy_warn = String::new();
    let need_uv_reconcile = touched_uv || new_uv != old_uv;
    // Hold `uv.lock` across validation, hardware reconciliation, and `cvchg.conf` persistence
    // (strict lock order: `conf.lock -> uv.lock`). Reconcile hardware BEFORE mutating `cvchg.conf`
    // so a rejected transition or votable failure never leaves partial/un-synced config edits on disk.
    let _uv_lock = if need_uv_reconcile {
        match DirLock::acquire(env.uv_lock_dir(), 40) {
            Some(l) => Some(l),
            None => return (1, err_out("lock_busy", Some("uv_lock"))),
        }
    } else {
        None
    };
    if need_uv_reconcile {
        match crate::uv_unlock::reconcile_from_conf_unlocked(
            env,
            crate::uv_unlock::UvReconcileReq {
                cfg: new_uv,
                cell_series: policy.cell_series,
                allow_low_volt: uv_force,
                policy_wait_secs: 2,
                stop_flag: None,
            },
        ) {
            Ok(outcome) => {
                if let Some(w) = outcome.policy_warn {
                    uv_policy_warn = w;
                }
            }
            Err(e) => {
                return (1, err_out(e.code, Some(&e.detail)));
            }
        }
    }

    if !conf_update_keys(env, &persist_args, true) {
        if need_uv_reconcile {
            let _ = crate::uv_unlock::reconcile_from_conf_unlocked(
                env,
                crate::uv_unlock::UvReconcileReq {
                    cfg: old_uv,
                    cell_series: policy.cell_series,
                    allow_low_volt: true,
                    policy_wait_secs: 1,
                    stop_flag: None,
                },
            );
        }
        return (1, err_out("write_failed", None));
    }

    let pids = find_module_pids_fast(env);
    let ht_active = read_ht_active_fast(env, pids.ctl_pid);
    let ht_hold = ht_hold_status(env, &cfg, &policy, None, None, pids.ctl_pid, ht_active);

    let mut replug = 0u8;
    let mut deferred_ht = 0u8;

    // Keep conf_lock held across protocol/PLC node sync via *_unlocked to prevent race window.
    if cfg.ufcs_enable != old_ufcs || cfg.vooc_enable != old_vooc || cfg.pps_enable != old_pps {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = sync_protocol_disables_unlocked(
                env,
                cfg.ufcs_enable,
                cfg.vooc_enable,
                cfg.pps_enable,
            );
        }
        if read_trimmed(&env.usb_online_file).as_deref() == Some("1") {
            replug = 1;
        }
    }

    if cfg.bypass_force_buck != old_bypass_buck {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = sync_plc_force_buck_unlocked(env, cfg.bypass_force_buck == 1);
        }
    }

    if cfg.svooc_cv_enable != old_svooc_cv
        || cfg.svooc_cap_max != old_svooc_cap
        || cfg.vooc_enable != old_vooc
    {
        if ht_hold {
            deferred_ht = 1;
        } else if pids.ctl_pid == 0 {
            let _ = crate::service::sync_svooc_init_cap_for(env, &cfg, &policy);
        }
    }

    if cfg.gauge_rate != old_gauge && pids.ctl_pid == 0 {
        let _ = set_gauge_update_unlocked(env, cfg.gauge_rate);
    }

    if cfg.shell_temp_inject == 0 && pids.ctl_pid == 0 {
        shell_temp_inject_clear(env);
    }

    let mut out = format!(
        "RESULT=ok\nCODE=ok\nREPLUG_REQUIRED={}\nDEFERRED_HIGH_TEMP={}\n",
        replug, deferred_ht
    );
    if !uv_policy_warn.is_empty() {
        out.push_str(&format!("UV_POLICY_WARN={}\n", uv_policy_warn));
    }
    (0, out)
}

pub fn cmd_reset_conf(env: &SysEnv) -> (i32, String) {
    let _lock = match DirLock::acquire(env.conf_lock_dir(), 40) {
        Some(l) => l,
        None => return (1, err_out("lock_busy", None)),
    };
    let _uv_lock = match DirLock::acquire(env.uv_lock_dir(), 40) {
        Some(l) => l,
        None => return (1, err_out("lock_busy", Some("uv_lock"))),
    };
    let (old, old_policy) = load_config_and_policy(env);
    let default_uv = crate::uv_unlock::UvConfig {
        enable: false,
        target_mv: 0,
        no_super_ps: true,
    };
    // Reconcile hardware release BEFORE overwriting `cvchg.conf` so low-voltage rejection
    // or votable write errors never silently leave config reset while hardware remains forced.
    if let Err(e) = crate::uv_unlock::reconcile_from_conf_unlocked(
        env,
        crate::uv_unlock::UvReconcileReq {
            cfg: default_uv,
            cell_series: old_policy.cell_series,
            allow_low_volt: false,
            policy_wait_secs: 2,
            stop_flag: None,
        },
    ) {
        return (1, err_out(e.code, Some(&e.detail)));
    }
    if !conf_write_default(env, true) {
        let _ = crate::uv_unlock::reconcile_from_conf_unlocked(
            env,
            crate::uv_unlock::UvReconcileReq {
                cfg: old.uv_config(),
                cell_series: old_policy.cell_series,
                allow_low_volt: true,
                policy_wait_secs: 1,
                stop_flag: None,
            },
        );
        return (1, err_out("write_failed", None));
    }
    let (cfg, policy) = load_config_and_policy(env);
    let pids = find_module_pids_fast(env);
    let ht_active = read_ht_active_fast(env, pids.ctl_pid);
    let ht_hold = ht_hold_status(env, &cfg, &policy, None, None, pids.ctl_pid, ht_active);

    let mut deferred_ht = 0u8;
    if ht_hold {
        deferred_ht = 1;
    } else if pids.ctl_pid == 0 {
        let _ = sync_protocol_disables_unlocked(env, 1, 1, 1);
        let _ = sync_plc_force_buck_unlocked(env, false);
    }
    if pids.ctl_pid == 0 {
        let _ = set_gauge_update_unlocked(env, cfg.gauge_rate);
        clear_kernel_hooks(env);
        shell_temp_inject_clear(env);
        if !ht_hold {
            let _ = crate::service::sync_svooc_init_cap_for(env, &cfg, &policy);
        }
    }
    let replug = if (old.ufcs_enable != 1 || old.vooc_enable != 1 || old.pps_enable != 1)
        && read_trimmed(&env.usb_online_file).as_deref() == Some("1")
    {
        1
    } else {
        0
    };
    (
        0,
        format!(
            "RESULT=ok\nCODE=ok\nREPLUG_REQUIRED={}\nDEFERRED_HIGH_TEMP={}\n",
            replug, deferred_ht
        ),
    )
}

pub fn cmd_set_hook(env: &SysEnv, param: &str, val: &str) -> (i32, String) {
    let node = match param {
        "full" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "full_hook"
        }
        "ladder" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "ladder_hook"
        }
        "warm" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "warm_hook"
        }
        "pdo" => {
            if val != "0" && val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "pdo_hook"
        }
        "reset" => {
            if val != "1" {
                return (1, err_out("invalid_value", None));
            }
            "ladder_reset"
        }
        _ => return (1, err_out("invalid_arg", None)),
    };
    if !cvchg_loaded(env) {
        return (1, err_out("cvchg_not_loaded", None));
    }
    if param != "reset" && val == "1" {
        return (1, err_out("use_set_conf", None));
    }
    if write_raw_line(&env.cvchg_param_dir.join(node), val).is_err() {
        return (1, err_out("write_failed", None));
    }
    (0, "RESULT=ok\nCODE=ok\n".to_string())
}
