// SPDX-License-Identifier: GPL-2.0-only
// Service daemon, HAL/sysfs, config, KMI guard, bundle & adv_info tests.

use std::collections::HashMap;
use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::PathBuf;

use super::make_temp_env;
use crate::config::{conf_update_keys, load_config_and_policy, Config};
use crate::control::{file_meta_sig, parse_warm_stat};
use crate::device::{run_recon, KoSelection, PlatformCaps, ProtoDisableMode};
use crate::netlink::uevent_is_power_supply;
use crate::service::{
    classify_insmod_error, clear_ko_last_err, harden_ko_sysfs_dir, ko_guard_signature,
    plan_ko_load, record_ko_last_err, should_skip_insmod, wait_child_interruptible, KoLoadPlan,
};
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, find_shell_back_tz,
    has_other_service_in_tree, normalize_dir, parse_tz_offset_hhmm, plc_bypass_status,
    set_disable_node, set_gauge_update, sync_protocol_disables, unix_to_civil_with_offset,
    SysEnvOverrides, CONTROL_VOT_NODES, EXPECTED_KO_ABI, PROTO_DISABLE_NODES, VOT_NODES,
};
use crate::units::Temp01C;
use crate::webui::{dispatch_webui, validate_csv_name};

#[test]
fn test_local_timezone_parser_and_civil_conversion() {
    assert_eq!(parse_tz_offset_hhmm("+0800"), Some(28800));
    assert_eq!(parse_tz_offset_hhmm("-0530"), Some(-19800));
    assert_eq!(parse_tz_offset_hhmm("+0000"), Some(0));
    assert_eq!(parse_tz_offset_hhmm("UTC"), None);
    assert_eq!(parse_tz_offset_hhmm("+1500"), None);
    assert_eq!(parse_tz_offset_hhmm("+0860"), None);

    // 2026-01-01 00:30:00 UTC -> 2026-01-01 08:30:00 UTC+8
    let ts = 1767227400u64;
    assert_eq!(unix_to_civil_with_offset(ts, 0), (2026, 1, 1, 0, 30, 0));
    assert_eq!(
        unix_to_civil_with_offset(ts, 28800),
        (2026, 1, 1, 8, 30, 0)
    );
    // 2026-01-01 00:30:00 UTC -> 2025-12-31 19:30:00 UTC-5
    assert_eq!(
        unix_to_civil_with_offset(ts, -18000),
        (2025, 12, 31, 19, 30, 0)
    );
}

#[test]
fn test_op13_defaults_and_comment_preserving_update() {
    let (base, env) = make_temp_env("cfg");
    let cfg = Config::parse_file(&env.conf_path);
    assert!(cfg.validate().is_ok());
    // OnePlus 13 defaults: full_hook enabled by default
    assert_eq!(cfg.full_hook_enable, 1);
    assert_eq!(cfg.ladder_hook_enable, 1);

    // All protocols disabled rejected
    let mut bad = cfg.clone();
    bad.ufcs_enable = 0;
    bad.vooc_enable = 0;
    bad.pps_enable = 0;
    assert_eq!(bad.validate().unwrap_err().code, "all_protocols_disabled");
    assert!(!bad.enforce_protocol_safety());
    assert_eq!(bad.pps_enable, 1);

    // PPS setpoint > 4490 without ladder hook rejected; sanitize clamps to 4480mV on OP13
    let mut bad2 = cfg.clone();
    bad2.ladder_hook_enable = 0;
    bad2.pps_setpoint = 4550;
    assert_eq!(bad2.validate().unwrap_err().code, "pps_sp_needs_ladder");
    bad2.sanitize();
    assert_eq!(bad2.pps_setpoint, 4480);

    // Comment-preserving in-place update
    assert!(conf_update_keys(
        &env,
        &[
            "THERMAL_TARGET=435".to_string(),
            "BYPASS_FORCE_BUCK=1".to_string()
        ],
        false
    ));
    let txt = fs::read_to_string(&env.conf_path).unwrap();
    assert!(txt.contains("THERMAL_TARGET=435\n"));
    assert!(txt.contains("BYPASS_FORCE_BUCK=1\n"));
    assert!(txt.contains("# ---- 智能温控"));
    let reparsed = Config::parse_file(&env.conf_path);
    assert_eq!(reparsed.thermal_target, 435);
    assert_eq!(reparsed.bypass_force_buck, 1);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_conf_meta_sig_detects_change() {
    let (base, env) = make_temp_env("meta");
    let sig1 = file_meta_sig(&env.conf_path);
    assert!(sig1.is_some());
    assert!(conf_update_keys(
        &env,
        &["THERMAL_TARGET=430".to_string(), "CAP_MAX=9100".to_string()],
        false
    ));
    let sig2 = file_meta_sig(&env.conf_path);
    assert!(sig2.is_some());
    assert_ne!(sig1, sig2);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_votable_idempotent_no_blind_write_storm() {
    let (base, env) = make_temp_env("idemp");
    let fa = env.vot_dir.join("UFCS_DISABLE/force_active");
    let fv = env.vot_dir.join("UFCS_DISABLE/force_val");
    // Set read-only 0444; since values are already 0/0, set_disable_node(0) must skip write & chmod
    fs::set_permissions(&fa, fs::Permissions::from_mode(0o444)).unwrap();
    fs::set_permissions(&fv, fs::Permissions::from_mode(0o444)).unwrap();
    assert!(set_disable_node(&env, "UFCS_DISABLE", 0));

    // Transition 0 -> 1 writes and leaves 0444
    assert!(set_disable_node(&env, "UFCS_DISABLE", 1));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1");
    assert_eq!(fs::metadata(&fa).unwrap().permissions().mode() & 0o777, 0o444);

    // clear_all_forces resets UFCS_DISABLE back to 0/0 while respecting keep_chg_disable
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));
    clear_all_forces(&env, true, None);
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "0");
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    clear_all_forces(&env, false, None);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_gauge_rate_restored_after_unplug_release() {
    let (base, env) = make_temp_env("gauge_release");
    let fa = env.vot_dir.join("GAUGE_UPDATE/force_active");
    let fv = env.vot_dir.join("GAUGE_UPDATE/force_val");
    let mode_of = |p: &std::path::Path| fs::metadata(p).unwrap().permissions().mode() & 0o777;

    // Default config `GAUGE_RATE=1000` is applied and kept across unplug/release cleanup.
    assert_eq!(load_config_and_policy(&env).0.gauge_rate, 1000);
    assert!(set_gauge_update(&env, 1000));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1000");
    assert_eq!(mode_of(&fa), 0o444);
    assert_eq!(mode_of(&fv), 0o444);

    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    clear_control_forces(&env, false, Some(1000));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1000");
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    assert_eq!(mode_of(&fa), 0o444);
    assert_eq!(mode_of(&fv), 0o444);

    // Idle WebUI `set_conf` updates `GAUGE_UPDATE` immediately; 1000 -> 500 overwrites cleanly
    // (guards against non-truncating writes leaving "500\n0" residue).
    let (rc, out) = dispatch_webui(&env, &["set_conf".into(), "GAUGE_RATE=500".into()]);
    assert_eq!(rc, 0, "set_conf failed: {}", out);
    let cfg = load_config_and_policy(&env).0;
    assert_eq!(cfg.gauge_rate, 500);
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "500");

    // Full unplug/failsafe release preserves configured rate; explicit `None` clears to 0/0.
    clear_all_forces(&env, false, Some(cfg.gauge_rate));
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "500");
    clear_all_forces(&env, false, None);
    assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "0");
    assert_eq!(mode_of(&fv), 0o444);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_back_tz_cache_and_invalidation() {
    let (base, env) = make_temp_env("tzcache");
    let tz1 = find_shell_back_tz(&env).unwrap();
    assert!(tz1.ends_with("thermal_zone42"));
    assert!(env.shell_back_cache_file().is_file());

    // Second lookup uses cache and validates type
    let tz2 = find_shell_back_tz(&env).unwrap();
    assert_eq!(tz1, tz2);

    // Invalidate zone42 type and add zone99 -> cache self-heals
    fs::write(tz1.join("type"), "other_zone\n").unwrap();
    let z99 = env.thermal_root.join("thermal_zone99");
    fs::create_dir_all(&z99).unwrap();
    fs::write(z99.join("type"), "shell_back\n").unwrap();
    fs::write(z99.join("emul_temp"), "0\n").unwrap();
    let tz3 = find_shell_back_tz(&env).unwrap();
    assert!(tz3.ends_with("thermal_zone99"));
    assert_eq!(
        fs::read_to_string(env.shell_back_cache_file())
            .unwrap()
            .trim(),
        tz3.to_string_lossy()
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_insmod_crash_loop_guard() {
    let (base, env) = make_temp_env("koguard");
    let ko = env.mod_dir.join("bin/cvchg.ko");
    fs::create_dir_all(ko.parent().unwrap()).unwrap();
    fs::write(&ko, b"fake-ko-v1").unwrap();
    let guard = env.ko_guard_file();

    let sig1 = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig1));

    // Simulate panic before insmod returned
    fs::write(&guard, format!("{}\n", sig1)).unwrap();
    assert!(should_skip_insmod(&guard, &sig1));

    // After kernel OTA or module update, signature changes -> retries insmod
    let sig_new_kernel = ko_guard_signature(&ko, "6.6.119-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_kernel));
    fs::write(&ko, b"fake-ko-v2-longer").unwrap();
    let sig_new_ko = ko_guard_signature(&ko, "6.6.118-op13");
    assert!(!should_skip_insmod(&guard, &sig_new_ko));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_plc_bypass_detection_sysfs_and_voter_fallback() {
    let (base, env) = make_temp_env("plc");
    assert_eq!(plc_bypass_status(&env), (false, "2".to_string()));
    fs::write(&env.plc_file, "status=3\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "3".to_string()));
    fs::write(&env.plc_file, "status=4\n").unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "4".to_string()));
    fs::remove_file(&env.plc_file).unwrap();
    fs::write(
        env.vot_dir.join("WIRED_CHARGING_DISABLE/status"),
        "WIRED_CHARGING_DISABLE: PLC_VOTER: en=1, v=1\n",
    )
    .unwrap();
    assert_eq!(plc_bypass_status(&env), (true, "voter".to_string()));
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_netlink_uevent_matcher_and_csv_validator() {
    let pkt = b"change@/devices/platform/usb\0ACTION=change\0SUBSYSTEM=power_supply\0POWER_SUPPLY_ONLINE=1\0";
    assert!(uevent_is_power_supply(pkt));
    let other = b"change@/devices/virtual/thermal\0SUBSYSTEM=thermal\0";
    assert!(!uevent_is_power_supply(other));

    assert!(validate_csv_name("cvchg-run-1700000000.csv"));
    assert!(validate_csv_name("cvchg-run-1700000000.csv.gz"));
    assert!(!validate_csv_name("../cvchg-run-1.csv"));
    assert!(!validate_csv_name("cvchg-run-abc.csv"));
}

#[test]
fn test_other_service_excludes_ancestors_and_descendants() {
    let mut ppid = HashMap::new();
    ppid.insert(100, 1);
    ppid.insert(200, 100);
    ppid.insert(300, 200);
    assert!(!has_other_service_in_tree(300, &[200], &ppid));
    ppid.insert(301, 300);
    assert!(!has_other_service_in_tree(300, &[200, 301], &ppid));
    ppid.insert(400, 1);
    assert!(has_other_service_in_tree(300, &[200, 400], &ppid));
}

#[test]
fn test_classify_module_argv_and_trailing_slash() {
    assert_eq!(
        normalize_dir(PathBuf::from("/data/adb/modules/cvchg/")),
        PathBuf::from("/data/adb/modules/cvchg")
    );
    assert_eq!(normalize_dir(PathBuf::from("/")), PathBuf::from("/"));

    let md = "/data/adb/modules/cvchg/";
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service".into()
            ]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "run".into()]
        ),
        Some("run")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["/data/adb/modules/cvchg/bin/cvchg".into(), "wait".into()]
        ),
        Some("wait")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "service-daemon".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "/data/adb/modules/cvchg/bin/cvchg".into(),
                "webui".into(),
                "status".into()
            ]
        ),
        None
    );
    assert_eq!(
        classify_module_argv(
            md,
            &["sh".into(), "/data/adb/modules/cvchg/service.sh".into()]
        ),
        Some("service")
    );
    assert_eq!(
        classify_module_argv(
            md,
            &[
                "sh".into(),
                "-c".into(),
                "ps | grep /data/adb/modules/cvchg/service.sh".into()
            ]
        ),
        None
    );
}

#[test]
fn test_sysenv_reprobe_candidates_respects_overrides() {
    let (base, mut env) = make_temp_env("reprobe");
    let batt0 = base.join("late_batt0");
    let batt1 = base.join("late_batt1");
    let adp0 = base.join("late_adp0");
    let adp1 = base.join("late_adp1");
    let cpa0 = base.join("late_cpa0");
    let cpa1 = base.join("late_cpa1");
    let usb0 = base.join("late_usb0");
    let usb1 = base.join("late_usb1");
    let plc0 = base.join("late_plc0");
    let plc1 = base.join("late_plc1");
    let dt0 = base.join("late_dt0");
    let dt1 = base.join("late_dt1");

    // Simulate early boot: none of the late candidate paths exist yet; fields start at cand0.
    env.batt_dir = batt0.clone();
    env.mmi_file = batt0.join("mmi_charging_enable");
    env.head_file = batt0.join("battery_log_head");
    env.content_file = batt0.join("battery_log_content");
    env.adp_file = adp0.clone();
    env.cpa_file = cpa0.clone();
    env.usb_online_file = usb0.clone();
    env.plc_file = plc0.clone();
    env.dt_root = dt0.clone();

    // Mark ONLY adp_file and mmi_file as explicitly overridden by env vars.
    env.env_overrides = SysEnvOverrides {
        adp_file: true,
        mmi_file: true,
        ..SysEnvOverrides::default()
    };
    let pinned_mmi = base.join("explicit_mmi");
    env.mmi_file = pinned_mmi.clone();

    // Drivers come online on candidate[1] paths.
    fs::create_dir_all(&batt1).unwrap();
    fs::write(&adp1, "100000\n").unwrap();
    fs::write(&cpa1, "100000\n").unwrap();
    fs::write(&usb1, "1\n").unwrap();
    fs::write(&plc1, "status=2\n").unwrap();
    fs::create_dir_all(&dt1).unwrap();

    env.reprobe_candidates_from(
        &[&batt0, &batt1],
        &[&adp0, &adp1],
        &[&cpa0, &cpa1],
        &[&usb0, &usb1],
        &[&plc0, &plc1],
        &[&dt0, &dt1],
    );

    // Non-overridden fields switch to cand1 and cascade batt_dir -> head/content.
    assert_eq!(env.batt_dir, batt1);
    assert_eq!(env.head_file, batt1.join("battery_log_head"));
    assert_eq!(env.content_file, batt1.join("battery_log_content"));
    assert_eq!(env.cpa_file, cpa1);
    assert_eq!(env.usb_online_file, usb1);
    assert_eq!(env.plc_file, plc1);
    assert_eq!(env.dt_root, dt1);

    // Explicitly overridden fields MUST stay pinned.
    assert_eq!(env.adp_file, adp0);
    assert_eq!(env.mmi_file, pinned_mmi);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase2_hal_node_groups_no_glitch_and_missing_disable_skip() {
    let (base, env) = make_temp_env("hal_groups");

    // 1. Node group partition covers all 9 VOT_NODES with zero overlap
    assert_eq!(CONTROL_VOT_NODES.len() + PROTO_DISABLE_NODES.len(), VOT_NODES.len());
    for &n in CONTROL_VOT_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!PROTO_DISABLE_NODES.contains(&n));
    }
    for &n in PROTO_DISABLE_NODES {
        assert!(VOT_NODES.contains(&n));
        assert!(!CONTROL_VOT_NODES.contains(&n));
    }

    // 2. Routine release (`clear_control_forces`) clears CONTROL_VOT_NODES without glitching PROTO_DISABLE_NODES
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    assert!(set_disable_node(&env, "COOL_DOWN", 1));
    assert!(set_disable_node(&env, "VOOC_DISABLE", 1));
    assert!(set_disable_node(&env, "PPS_DISABLE", 1));
    assert!(set_disable_node(&env, "CHG_DISABLE", 1));

    // Lock VOOC_DISABLE files as 0444 and record mtime/mode: clear_control_forces + idempotent sync
    // MUST NOT touch VOOC_DISABLE or PPS_DISABLE at all (zero 1 -> 0 -> 1 glitch).
    let vooc_fa = env.vot_dir.join("VOOC_DISABLE/force_active");
    let vooc_fv = env.vot_dir.join("VOOC_DISABLE/force_val");
    let pps_fa = env.vot_dir.join("PPS_DISABLE/force_active");
    let ufcs_fa = env.vot_dir.join("UFCS_CURR/force_active");
    let chg_fa = env.vot_dir.join("CHG_DISABLE/force_active");

    clear_control_forces(&env, true, None);
    assert_eq!(fs::read_to_string(&ufcs_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&vooc_fv).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Idempotent sync_protocol_disables keeps 1/1 without failing on 0444 files
    assert!(sync_protocol_disables(&env, 1, 0, 0));
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");

    // Full release (`clear_all_forces`) clears BOTH control and protocol-disable nodes
    clear_all_forces(&env, false, None);
    assert_eq!(fs::read_to_string(&chg_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&vooc_fa).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 3. Missing *_DISABLE nodes degrade gracefully via PlatformCaps (StockOnlySkip) without error
    fs::remove_dir_all(env.vot_dir.join("UFCS_DISABLE")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("VOOC_DISABLE")).unwrap();
    let caps = PlatformCaps::probe_votables(&env);
    assert_eq!(caps.disable_mode_for("UFCS_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("VOOC_DISABLE"), ProtoDisableMode::StockOnlySkip);
    assert_eq!(caps.disable_mode_for("PPS_DISABLE"), ProtoDisableMode::Controllable);

    assert!(
        sync_protocol_disables(&env, 0, 0, 0),
        "missing UFCS_DISABLE/VOOC_DISABLE must be skipped cleanly without returning false"
    );
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "1");
    assert!(sync_protocol_disables(&env, 1, 1, 1));
    assert_eq!(fs::read_to_string(&pps_fa).unwrap().trim(), "0");

    // 4. `webui nodes` still enumerates all 9 VOT_NODES in original order
    let (rc, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc, 0);
    assert!(nodes_out.contains("FAV=UFCS_CURR|0|0\n"));
    assert!(nodes_out.contains("FAV=PPS_DISABLE|0|0\n"));
    assert!(nodes_out.contains("FAV=CHG_DISABLE|0|0\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase2_service_wait_child_interruptible_sigterm() {
    use std::process::{Command, Stdio};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    let stop = Arc::new(AtomicBool::new(false));
    let mut child = Command::new("/bin/sleep")
        .arg("30")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn sleep");

    let stop_bg = Arc::clone(&stop);
    let handle = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(120));
        stop_bg.store(true, Ordering::SeqCst);
    });

    let t0 = Instant::now();
    let rc = wait_child_interruptible(&mut child, &stop);
    let elapsed = t0.elapsed();
    handle.join().unwrap();

    assert!(
        elapsed < Duration::from_secs(3),
        "wait_child_interruptible hung on SIGTERM stop ({:?})",
        elapsed
    );
    // Killed by SIGTERM -> exit code is None -> mapped to -1
    assert_eq!(rc, -1);
}

#[test]
fn test_diag_bundle_pure_rust_zip_crc32_and_dmesg_whitelist() {
    use crate::bundle::{crc32_ieee, filter_dmesg_charging_lines};

    // 1. Standard IEEE 802.3 CRC-32 test vector
    assert_eq!(crc32_ieee(b"123456789"), 0xcbf4_3926);
    assert_eq!(crc32_ieee(b""), 0);

    // 2. dmesg whitelist strictly keeps charging-driver lines & drops unrelated / cmdline lines
    let sample_dmesg = "\
[    0.000000] Kernel command line: androidboot.serialno=SECRET123 oplus_chg.debug=1\n\
[   10.100000] wlan0: connected to SSID_PRIVATE\n\
[  100.200000] [oplus_chg][INFO]: state_keep_update_cpa_power: cpa_power=55000\n\
[  101.300000] cvchg: warm_hook armed target=500\n\
[  102.400000] binder: 1234:5678 transaction failed\n\
[  103.500000] [oplus_pps]: wired_online=1 chg_type=8\n";
    let (filtered, count) = filter_dmesg_charging_lines(sample_dmesg, 2);
    assert_eq!(count, 2, "must cap at max_lines=2: {}", filtered);
    assert!(!filtered.contains("SECRET123"), "boot cmdline serialno must be excluded");
    assert!(!filtered.contains("SSID_PRIVATE"), "non-charging wlan line must be excluded");
    assert!(!filtered.contains("binder:"), "non-charging binder line must be excluded");
    assert!(filtered.contains("warm_hook armed"));
    assert!(filtered.contains("wired_online=1"));

    // 3. End-to-end WebUI `export bundle` builds valid PKZIP with verified CRC-32 & empty-CSV skip
    let (base, env) = make_temp_env("diag_bundle");
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_file(), "[12:00:00] ENGAGE type=15 soc=50\n").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nENGAGED=1\n").unwrap();
    // 1-row empty CSV must be skipped; valid 3-row CSV must be included
    fs::write(
        env.log_dir.join("cvchg-run-1700000001.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1700000001.0,init,,,,,,,start series=2S\n",
    )
    .unwrap();
    fs::write(
        env.log_dir.join("cvchg-run-1700000002.csv"),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
         1700000002.0,init,,,,,,,start series=2S\n\
         1700000003.0,50,4100,3000,320,8600,15,3000,adj=1 err=460 int=0\n\
         1700000004.0,50,4120,3500,321,8700,15,3500,adj=1 err=440 int=100\n",
    )
    .unwrap();

    let (rc, out) = dispatch_webui(&env, &["export".into(), "bundle".into(), "dmesg=0".into()]);
    assert_eq!(rc, 0, "export bundle failed: {}", out);
    assert!(out.contains("RESULT=ok\n"), "{}", out);
    assert!(out.contains("CSV_COUNT=1\n"), "must skip 1-row empty CSV: {}", out);
    assert!(out.contains("DMESG_LINES=0\n"), "dmesg=0 must skip dmesg: {}", out);

    let zip_path = out
        .lines()
        .find_map(|l| l.strip_prefix("PATH="))
        .expect("PATH line missing");
    let raw = fs::read(zip_path).expect("zip file must exist");
    assert!(raw.len() > 100);
    // Verify PKZIP local header magic & EOCD signature
    assert_eq!(&raw[0..4], b"PK\x03\x04");
    assert_eq!(&raw[raw.len() - 22..raw.len() - 18], b"PK\x05\x06");

    // Walk all local file headers, verifying CRC-32 and collecting archive filenames
    let mut off = 0usize;
    let mut names = Vec::new();
    while off + 30 <= raw.len() && &raw[off..off + 4] == b"PK\x03\x04" {
        let method = u16::from_le_bytes([raw[off + 8], raw[off + 9]]);
        let crc = u32::from_le_bytes([raw[off + 14], raw[off + 15], raw[off + 16], raw[off + 17]]);
        let sz = u32::from_le_bytes([raw[off + 18], raw[off + 19], raw[off + 20], raw[off + 21]]) as usize;
        let nlen = u16::from_le_bytes([raw[off + 26], raw[off + 27]]) as usize;
        let elen = u16::from_le_bytes([raw[off + 28], raw[off + 29]]) as usize;
        assert_eq!(method, 0, "expected STORE method");
        let name = std::str::from_utf8(&raw[off + 30..off + 30 + nlen]).unwrap().to_string();
        let payload_start = off + 30 + nlen + elen;
        let payload = &raw[payload_start..payload_start + sz];
        assert_eq!(crc32_ieee(payload), crc, "CRC-32 mismatch for {}", name);
        names.push(name);
        off = payload_start + sz;
    }
    assert!(names.contains(&"manifest.txt".to_string()));
    assert!(names.contains(&"recon.txt".to_string()));
    assert!(names.contains(&"nodes.txt".to_string()));
    assert!(names.contains(&"cvchg.conf".to_string()));
    assert!(names.contains(&"state.txt".to_string()));
    assert!(names.contains(&"logs/cvchg.log".to_string()));
    assert!(names.contains(&"csv/cvchg-run-1700000002.csv".to_string()));
    assert!(!names.contains(&"csv/cvchg-run-1700000001.csv".to_string()));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_stale_ko_hot_replace_plan_gates() {
    let (base, env) = make_temp_env("stale_ko_hot_replace");
    let osrel = "6.1.141-android14-11-o-g41d58e50fc53";
    let ko_dir = env.mod_dir.join("bin/ko");
    fs::create_dir_all(&ko_dir).unwrap();
    let ko_path = ko_dir.join("6.1-android14-11-4k.ko");
    fs::write(&ko_path, b"fake-ko-payload").unwrap();

    // 1. Module not loaded -> FreshLoad
    fs::write(&env.proc_modules, "oplus_chg_v2 100000 0 - Live 0x0\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::FreshLoad(KoSelection::MatchedKmi { .. })
    ));

    // 2. Module loaded with matching ko_abi -> AlreadyCurrent
    fs::write(&env.proc_modules, "cvchg 65536 0 - Live 0x0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("ko_abi"),
        format!("{}\n", EXPECTED_KO_ABI),
    )
    .unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::AlreadyCurrent(EXPECTED_KO_ABI)
    );

    // 3. Stale module (missing ko_abi, e.g. v2.2.0 / v2.4.0-beta.1) -> HotReplace
    let _ = fs::remove_file(env.cvchg_param_dir.join("ko_abi"));
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: None,
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 4. Stale module with older numeric ko_abi=1 -> HotReplace
    fs::write(env.cvchg_param_dir.join("ko_abi"), "1\n").unwrap();
    assert!(matches!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::HotReplace {
            loaded_abi: Some(1),
            selection: KoSelection::MatchedKmi { .. }
        }
    ));

    // 5. Controller actively running -> KeepStale (never rmmod underneath live controller)
    assert_eq!(
        plan_ko_load(&env, osrel, true),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "controller_running",
        }
    );

    // 6. Crash-loop guard blocks replacement candidate -> KeepStale
    let sig = ko_guard_signature(&ko_path, osrel);
    fs::write(env.ko_guard_file(), format!("{}\n", sig)).unwrap();
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "insmod_guard",
        }
    );
    let _ = fs::remove_file(env.ko_guard_file());

    // 7. No matching ko on disk -> KeepStale (never unload working old ko with nothing to load)
    let _ = fs::remove_file(&ko_path);
    assert_eq!(
        plan_ko_load(&env, osrel, false),
        KoLoadPlan::KeepStale {
            loaded_abi: Some(1),
            reason: "no_replacement_ko",
        }
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_ufcs_cap_max_migration_and_legacy_alias() {
    use crate::config::conf_update_keys;

    let (base, env) = make_temp_env("ufcs_cap_max_migration");

    // 1. Legacy CAP_MAX reads cleanly into ufcs_cap_max
    fs::write(&env.conf_path, "# user comment\nCAP_MAX=7300\nTHERMAL_TARGET=440\n").unwrap();
    let cfg_legacy = Config::parse_file(&env.conf_path);
    assert_eq!(cfg_legacy.ufcs_cap_max, 7300);

    // 2. UFCS_CAP_MAX takes precedence over legacy CAP_MAX regardless of key ordering
    fs::write(&env.conf_path, "UFCS_CAP_MAX=8500\nCAP_MAX=5000\n").unwrap();
    assert_eq!(Config::parse_file(&env.conf_path).ufcs_cap_max, 8500);
    fs::write(&env.conf_path, "CAP_MAX=5000\nUFCS_CAP_MAX=8500\n").unwrap();
    assert_eq!(Config::parse_file(&env.conf_path).ufcs_cap_max, 8500);

    // 3. conf_update_keys migrates CAP_MAX= in-place to UFCS_CAP_MAX= without leaving duplicates
    fs::write(&env.conf_path, "# keep comment\nCAP_MAX=7300\nPPS_CAP_MAX=5000\n").unwrap();
    assert!(conf_update_keys(&env, &["UFCS_CAP_MAX=8000".into()], false));
    let migrated = fs::read_to_string(&env.conf_path).unwrap();
    assert!(migrated.contains("# keep comment\n"));
    assert!(migrated.contains("UFCS_CAP_MAX=8000\n"));
    assert!(!migrated.contains("\nCAP_MAX="));

    // 4. WebUI set_conf / status use UFCS_CAP_MAX and POLICY_UFCS_CAP_MAX
    let (rc, out) = dispatch_webui(&env, &["set_conf".into(), "UFCS_CAP_MAX=8800".into()]);
    assert_eq!(rc, 0, "{}", out);
    let (rc_s, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_s, 0);
    assert!(st.contains("CFG_UFCS_CAP_MAX=8800\n"), "{}", st);
    assert!(st.contains("POLICY_UFCS_CAP_MAX=9100\n"), "{}", st);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_insmod_error_classification_and_ko_sysfs_hardening() {
    use std::os::unix::fs::PermissionsExt;

    let osrel = "6.12.69-android16-6-gdeadbeef-4k";

    // 1. module_layout CRC mismatch (dmesg priority over stderr)
    let (code, reason) = classify_insmod_error(
        "insmod: failed to load cvchg.ko: Invalid argument",
        "[  12.3] cvchg: disagrees about version of symbol module_layout\n",
        osrel,
    );
    assert_eq!(code, "kmi_layout_mismatch");
    assert!(reason.contains("module_layout") && reason.contains(osrel), "{}", reason);

    // 2. Protected symbol & Unknown symbol (including adjacent GKI Protected symbol line)
    let (code, reason) = classify_insmod_error(
        "insmod: failed: Unknown symbol in module",
        "[  14.1] Protected symbol: kmalloc_caches\n[  14.1] cvchg: Unknown symbol kmalloc_caches (err -13)\n[  14.1] cvchg: Unknown symbol foo_missing (err -2)\n",
        osrel,
    );
    assert_eq!(code, "missing_or_protected_symbol");
    assert!(reason.contains("kmalloc_caches"), "{}", reason);
    assert!(reason.contains("foo_missing"), "{}", reason);

    // 3. Protected symbol directly on cvchg line
    let (code, reason) = classify_insmod_error(
        "",
        "[  15.0] cvchg: Protected symbol: register_kretprobe\n",
        osrel,
    );
    assert_eq!(code, "missing_or_protected_symbol");
    assert!(reason.contains("register_kretprobe"), "{}", reason);

    // 4. vermagic mismatch
    let (code, reason) = classify_insmod_error(
        "insmod: Exec format error",
        "[  16.0] cvchg: version magic '6.6.118-android15-8' should be '6.12.69-android16-6'\n",
        osrel,
    );
    assert_eq!(code, "vermagic_mismatch");
    assert!(reason.contains("version magic") && reason.contains(osrel), "{}", reason);

    // 5. non-module_layout symbol CRC mismatch
    let (code, reason) = classify_insmod_error(
        "",
        "[  17.0] cvchg: disagrees about version of symbol register_kprobe\n",
        osrel,
    );
    assert_eq!(code, "symbol_crc_mismatch");
    assert!(reason.contains("register_kprobe"), "{}", reason);

    // 6. Unrelated module dmesg lines & sensitive androidboot lines must be ignored -> stderr fallback
    let (code, reason) = classify_insmod_error(
        "insmod: failed to load cvchg.ko: Exec format error",
        "[   0.0] Kernel command line: androidboot.serialno=SECRET123 cvchg=1\n[  18.0] other_mod: Unknown symbol bar_sym (err -2)\n",
        osrel,
    );
    assert_eq!(code, "invalid_format");
    assert!(!reason.contains("SECRET123") && !reason.contains("bar_sym"), "{}", reason);

    let (code, _) = classify_insmod_error("invalid module format", "", osrel);
    assert_eq!(code, "invalid_format");

    // 7. Permission denied / Required key not available
    let (code, _) = classify_insmod_error("insmod: Permission denied", "", osrel);
    assert_eq!(code, "permission_or_sig");
    let (code, _) = classify_insmod_error("Required key not available", "", osrel);
    assert_eq!(code, "permission_or_sig");

    // 8. File exists
    let (code, _) = classify_insmod_error("insmod: init_module failed: File exists", "", osrel);
    assert_eq!(code, "already_loaded");

    // 9. Unknown & empty stderr
    let (code, reason) = classify_insmod_error("strange error\nline2", "", osrel);
    assert_eq!(code, "unknown");
    assert_eq!(reason, "strange error line2");
    let (code, reason) = classify_insmod_error("", "", osrel);
    assert_eq!(code, "unknown");
    assert!(reason.contains("dmesg"), "{}", reason);

    // 10. harden_ko_sysfs_dir sets 0700 on both /sys/module/cvchg and /sys/module/cvchg/parameters
    let (base, mut env) = make_temp_env("ko_harden_and_err");
    let sys_mod_dir = base.join("sys_module_cvchg");
    let sys_param_dir = sys_mod_dir.join("parameters");
    fs::create_dir_all(&sys_param_dir).unwrap();
    fs::set_permissions(&sys_mod_dir, fs::Permissions::from_mode(0o755)).unwrap();
    fs::set_permissions(&sys_param_dir, fs::Permissions::from_mode(0o755)).unwrap();
    env.cvchg_param_dir = sys_param_dir.clone();

    env.dry_run = true;
    harden_ko_sysfs_dir(&env);
    assert_eq!(fs::metadata(&sys_mod_dir).unwrap().permissions().mode() & 0o777, 0o755);
    assert_eq!(fs::metadata(&sys_param_dir).unwrap().permissions().mode() & 0o777, 0o755);

    env.dry_run = false;
    harden_ko_sysfs_dir(&env);
    assert_eq!(fs::metadata(&sys_mod_dir).unwrap().permissions().mode() & 0o777, 0o700);
    assert_eq!(fs::metadata(&sys_param_dir).unwrap().permissions().mode() & 0o777, 0o700);

    // 11. KO_LAST_ERR persistence, exposure in LIVE_STATUS + recon, and cleanup on success
    record_ko_last_err(&env, "kmi_layout_mismatch", "module_layout CRC mismatch\nsecond");
    let (rc1, st1) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc1, 0);
    assert!(
        st1.contains("KO_LAST_ERR=kmi_layout_mismatch: module_layout CRC mismatch second\n"),
        "{}",
        st1
    );
    let recon1 = run_recon(&env);
    assert!(
        recon1.contains("ko_last_err=kmi_layout_mismatch: module_layout CRC mismatch second\n"),
        "{}",
        recon1
    );

    clear_ko_last_err(&env);
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("KO_LAST_ERR=\n"), "{}", st2);
    let recon2 = run_recon(&env);
    assert!(!recon2.contains("ko_last_err="), "{}", recon2);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_ko_abi9_canary_recon_and_stat_compat() {
    let (base, env) = make_temp_env("ko_abi9_canary");
    assert_eq!(EXPECTED_KO_ABI, 10);

    // 1. 9-col puc_stat (with orig_last_vbat) remains 100% compatible with existing 8-col consumers
    fs::write(
        env.cvchg_param_dir.join("puc_stat"),
        "12 3 1 0 1 888 0 0 4480\n",
    )
    .unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("PUC_STAT=12 3 1 0 1 888 0 0 4480\n"), "{}", st);
    assert!(st.contains("PUC_PATCHED=3\n"), "{}", st);
    assert!(st.contains("PUC_SKIPPED=0\n"), "{}", st);

    // 2. 18-col svooc_stat & 15-col warm_stat unchanged; svooc_canary exported in recon when present
    let sv = crate::control::parse_svooc_stat("1 1 1 500 73 0 480 0 1 1 440 495 500 1 1 1 50 1")
        .expect("18-col svooc_stat");
    assert!(sv.curr_ok && sv.full_ok && sv.warm_ok && sv.pcc_bypass && sv.vphy_warm_act);
    assert!(sv.txbuff_ok && sv.init_orig == 50 && sv.init_sent);

    let ws = parse_warm_stat("1 1 1 440 1 0 0 0 20 2 1 495 510 0 0").expect("15-col warm_stat");
    assert_eq!(ws.skipped, 1);
    assert_eq!(ws.captured_target_temp(Some(15)), Some(Temp01C(495)));
    assert_eq!(ws.captured_over_high_temp(Some(15)), Some(Temp01C(510)));

    let recon_no_canary = run_recon(&env);
    assert!(!recon_no_canary.contains("svooc_canary="));
    fs::write(env.cvchg_param_dir.join("svooc_canary"), "1\n").unwrap();
    let recon_canary = run_recon(&env);
    assert!(recon_canary.contains("svooc_canary=1\n"), "{}", recon_canary);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_adv_info_real_4proto_parse_session_isolation_and_webui() {
    use crate::adv_info::{
        parse_dmesg_adv_info, AdvCaptureAction, AdvCaptureTracker, AdvSessionInfo,
    };

    // Real sanitized 4-protocol capture excerpts (100W UFCS -> 33W UFCS -> 55W PPS -> 100W SVOOC)
    let log_4proto = concat!(
        "[   0.0] Kernel command line: androidboot.serialno=SECRET123 OPLUS_CHG=1\n",
        "[10275.045575] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200964344 ts:1798200964794 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:dcp last_adapter_t:unknow adapter_id:0x0 power:10000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[10275.123902] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=17986\n",
        "[10275.336210] [ERROR]: OPLUS_CHG[UFCS]([oplus_chg_ufcs_get_emark_info][1293]): emark_info=0x2aa07d004b0\n",
        "[10275.336215] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_deal_emark_info][2456]): emark: cable_type=oplus, hw_ver=170, curr_max=12000 mA, vol_max=20000mV,\n",
        "[10275.433895] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[0]: voltage[3600-5000mV, step:20mV], current[500-6000mA, step:50mA]\n",
        "[10275.433898] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[1]: voltage[5000-11000mV, step:20mV], current[500-9100mA, step:50mA]\n",
        "[10275.434171] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200964344 ts:1798200965183 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:ufcs_oplus last_adapter_t:unknow adapter_id:0x4642 power:100000 emark_power:132000 match_power:1 dock_type: ufcs_emark:oplus=1,id=0x4642,adapter_power=100000,emark_power=132000 pps_adapter_info:]\n",
        "[10277.041807] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 176, vchg = 8530, vbatt = 4155, batt_num = 2, iin = 1250\n",
        "[10277.630979] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 25, vchg = 8330, vbatt = 4154, batt_num = 2, iin = 850\n",
        "[10278.730311] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 100, vchg = 8620, vbatt = 4216, batt_num = 2, iin = 1880\n",
        "[10280.354009] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 109, vchg = 8690, vbatt = 4240, batt_num = 2, iin = 1920\n",
        "[10281.445363] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 95, vchg = 8690, vbatt = 4254, batt_num = 2, iin = 1910\n",
        // 33W third-party UFCS
        "[10295.125368] [INFO]: OPLUS_CHG[ADSP]([handle_notification][3752]): PD_SOURCECAP_DONE\n",
        "[10295.125739] [INFO]: OPLUS_CHG[ADSP]([oplus_get_max_current_from_fixed_pdo][1522]): SourceCap[0]: 0801912C, FixedSupply PDO V=5000 mV, I=3000 mA,UsbCommCapable=0, USBSuspendSupported:0\n",
        "[10295.600413] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=1\n",
        "[10295.706111] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[0]: voltage[5000-11000mV, step:10mV], current[500-3000mA, step:20mA]\n",
        "[10295.706121] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_switch_get_pdo_and_powerbank_info][2929]): pdo[1]: voltage[11000-20000mV, step:10mV], current[500-1650mA, step:20mA]\n",
        "[10295.712693] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798200984944 ts:1798200985461 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:ufcs_vivo last_adapter_t:unknow adapter_id:0x1 power:33000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x1,adapter_power=33000,emark_power=0 pps_adapter_info:]\n",
        "[10299.544690] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 132, vchg = 8800, vbatt = 4268, batt_num = 2, iin = 2000\n",
        "[10300.090132] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 136, vchg = 8800, vbatt = 4261, batt_num = 2, iin = 2030\n",
        "[10301.724451] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 137, vchg = 8830, vbatt = 4275, batt_num = 2, iin = 2030\n",
        // 55W third-party PPS
        "[10330.418748] [INFO]: OPLUS_CHG[ADSP]([handle_notification][3752]): PD_SOURCECAP_DONE\n",
        "[10330.419027] [INFO]: OPLUS_CHG[ADSP]([oplus_get_max_current_from_fixed_pdo][1522]): SourceCap[0]: 0801912C, FixedSupply PDO V=5000 mV, I=3000 mA,UsbCommCapable=0, USBSuspendSupported:0\n",
        "[10331.009007] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201020226 ts:1798201020758 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:pps last_adapter_t:unknow adapter_id:0x0 power:30000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[10331.591875] [ERROR]: OPLUS_CHG[PPS]([oplus_pps_switch_check_work][2158]): pdo[5]: voltage[5000-20000mV,  max current[5000mA]\n",
        // 100W SVOOC (carrying stale pps_adapter_info from previous PPS charger!)
        "[10355.417452] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201044708 ts:1798201045166 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:dcp last_adapter_t:unknow adapter_id:0x0 power:10000 emark_power:0 match_power:0 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:(0 5000mV 3000mA)(0 9000mV 3000mA)(0 12000mV 3000mA)(0 15000mV 3000mA)(0 20000mV 5000mA)(3 5000-20000mV 5000mA)]\n",
        "[10356.959221] [INFO]: OPLUS_CHG[CPA]([oplus_cpa_get_adapter_power][2667]): cur_sid = 0x69006413\n",
        "[10356.960076] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798201044708 ts:1798201046709 stat[battery_type:silicon_p_770 power_mode:wired adapter_t:svooc last_adapter_t:unknow adapter_id:0x69 power:100000 emark_power:0 match_power:1 dock_type: ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:(0 5000mV 3000mA)(0 9000mV 3000mA)(0 12000mV 3000mA)(0 15000mV 3000mA)(0 20000mV 5000mA)(3 5000-20000mV 5000mA)]\n",
    );

    // 1. First session (100W UFCS) when bounded before second session
    let s1_raw: String = log_4proto
        .lines()
        .take(13)
        .map(|l| format!("{}\n", l))
        .collect();
    let s1 = parse_dmesg_adv_info(&s1_raw, Some(10275.0));
    assert!(s1.captured);
    assert_eq!(s1.adapter_t, "ufcs_oplus");
    assert_eq!(s1.adapter_id, "0x4642");
    assert_eq!(s1.adapter_power_mw, 100_000);
    assert_eq!(s1.match_power, Some(true));
    assert_eq!(s1.emark_cable_type, "oplus");
    assert_eq!(s1.emark_hw_ver, "170");
    assert_eq!(s1.emark_curr_max_ma, 12_000);
    assert_eq!(s1.emark_vol_max_mv, 20_000);
    assert_eq!(s1.emark_power_mw, 132_000);
    assert_eq!(s1.emark_raw, "0x2aa07d004b0");
    assert_eq!(s1.ufcs_pdos.len(), 2);
    // Low-iin samples (25@850mA, 176@1250mA) filtered out; median of [95, 100, 109] = 100
    assert_eq!(s1.mos_r_mohm, Some(100));
    assert_eq!(s1.mos_r_samples, 3);
    assert!(!s1.serialize_kv().contains("SECRET123"));

    // 2. Second session (33W UFCS): must NOT retain 100W EMark or 100W PDOs
    let s2_raw: String = log_4proto
        .lines()
        .take(22)
        .map(|l| format!("{}\n", l))
        .collect();
    let s2 = parse_dmesg_adv_info(&s2_raw, Some(10295.0));
    assert_eq!(s2.adapter_t, "ufcs_vivo");
    assert_eq!(s2.adapter_id, "0x1");
    assert_eq!(s2.adapter_power_mw, 33_000);
    assert_eq!(s2.match_power, Some(false));
    assert_eq!(s2.emark_cable_type, "");
    assert_eq!(s2.emark_power_mw, 0);
    assert_eq!(s2.ufcs_pdos.len(), 2);
    assert!(s2.ufcs_pdos[1].contains("11000-20000mV"));
    assert_eq!(s2.pd_source_caps.len(), 1);
    assert_eq!(s2.mos_r_mohm, Some(136));

    // 3. Third session (55W PPS): missing `]` after `voltage[...` in OEM dmesg is normalized
    let s3_raw: String = log_4proto
        .lines()
        .take(26)
        .map(|l| format!("{}\n", l))
        .collect();
    let s3 = parse_dmesg_adv_info(&s3_raw, Some(10330.0));
    assert_eq!(s3.adapter_t, "pps");
    assert_eq!(s3.pps_pdo_active, "pdo[5]: voltage[5000-20000mV], max current[5000mA]");
    assert_eq!(s3.mos_r_mohm, None);

    // 4. Fourth session (100W SVOOC): stale pps_adapter_info on dcp/svooc MUST be ignored!
    let s4 = parse_dmesg_adv_info(log_4proto, None);
    assert_eq!(s4.adapter_t, "svooc");
    assert_eq!(s4.adapter_id, "0x69");
    assert_eq!(s4.cur_sid, "0x69006413");
    assert_eq!(s4.adapter_power_mw, 100_000);
    assert_eq!(s4.match_power, Some(true));
    assert!(s4.pps_pdos.is_empty(), "stale pps_adapter_info must not leak into SVOOC");
    assert!(s4.ufcs_pdos.is_empty());
    assert!(s4.emark_cable_type.is_empty());

    // 5. KV round-trip & AdvCaptureTracker lifecycle + WebUI `adv_info`
    let rt = AdvSessionInfo::parse_kv(&s1.serialize_kv());
    assert_eq!(rt, s1);

    let mut tr = AdvCaptureTracker::default();
    assert_eq!(tr.observe(Some(false), 0, 1000, Some(10.0)), AdvCaptureAction::Clear);
    assert_eq!(tr.observe(Some(false), 0, 1200, Some(10.2)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 4, 2000, Some(11.0)), AdvCaptureAction::Clear);
    assert_eq!(tr.observe(Some(true), 15, 2500, Some(11.5)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 5500, Some(14.5)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(11.0),
            is_retry: false
        }
    );
    tr.note_capture_result(15, 5500, &AdvSessionInfo::default());
    assert_eq!(
        tr.observe(Some(true), 15, 15_500, Some(24.5)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(11.0),
            is_retry: true
        }
    );
    assert_eq!(tr.observe(Some(false), 0, 16_000, Some(25.0)), AdvCaptureAction::Clear);

    let (base, env) = make_temp_env("adv_info_webui");
    fs::write(env.session_adv_file(), s1.serialize_kv()).unwrap();
    fs::write(env.ps_batt_dir.join("resistance"), "85000\n").unwrap();
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER: en=1 v=9100\nUFCS_CURR: BASE_MAX_VOTER: en=1 v=9100\nUFCS_CURR: CABLE_MAX_VOTER: en=1 v=12000\n",
    )
    .unwrap();
    let (rc, out) = dispatch_webui(&env, &["adv_info".into()]);
    assert_eq!(rc, 0);
    assert!(out.contains("RESULT=ok\n"), "{}", out);
    assert!(out.contains("ADAPTER_T=ufcs_oplus\n"), "{}", out);
    assert!(out.contains("EMARK_CURR_MAX_MA=12000\n"), "{}", out);
    assert!(out.contains("BATT_RESISTANCE_RAW=85000\n"), "{}", out);
    assert!(out.contains("CABLE_MAX_VOTER="), "{}", out);
    assert!(out.contains("ADV_REFRESH_MISS=0\n"), "{}", out);
    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_adv_info_audit_regressions_streaming_utf8_boundaries_and_tracker() {
    use crate::adv_info::{
        collect_oplus_dmesg_tail_from_reader, parse_dmesg_adv_info, AdvCaptureAction,
        AdvCaptureTracker, AdvSessionInfo,
    };
    use std::io::Cursor;

    // 1. P0 + P1 #2: >60,000 filler lines + invalid UTF-8 byte sequence must NOT drop latest handshake
    let mut stream: Vec<u8> = Vec::with_capacity(2_500_000);
    for i in 0..65_000u32 {
        stream.extend_from_slice(format!("[{}.0] unrelated kernel log line\n", i).as_bytes());
    }
    stream.extend_from_slice(b"[65001.0] binary garbage \xff\xfe\x80 line\n");
    stream.extend_from_slice(
        b"<6>[65002.100] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_handle_wired_type_info][11963]): battery_type:silicon_p, power_mode:wired, type:ufcs_oplus, adapter_id:0x4642, emark_power:132000, power:100000\n",
    );
    stream.extend_from_slice(
        b"<3>[65002.200] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_deal_emark_info][2456]): emark: cable_type=oplus, hw_ver=170, curr_max=12000 mA, vol_max=20000mv,\n",
    );
    stream.extend_from_slice(
        b"[65003.000] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 99, min_iin = 2500\n",
    );
    stream.extend_from_slice(
        b"[65003.500] [ERROR]: OPLUS_CHG[UFCS]([oplus_ufcs_get_mos_node_impedance][8591]): r_mohm = 112, min_iin = 500, iin = 2200\n",
    );
    stream.extend_from_slice(
        b"[65004.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let tail = collect_oplus_dmesg_tail_from_reader(Cursor::new(stream));
    assert!(tail.contains("ufcs_oplus"), "{}", tail);
    assert!(tail.contains("adapter_id=0"), "{}", tail);

    // Strip final reset line to check field boundary & <6> ktime & lowercase mv & missing iin
    let pre_reset: String = tail
        .lines()
        .take(tail.lines().count() - 1)
        .map(|l| format!("{}\n", l))
        .collect();
    let parsed = parse_dmesg_adv_info(&pre_reset, Some(65002.0));
    assert_eq!(parsed.adapter_t, "ufcs_oplus", "must not match battery_type:");
    assert_eq!(parsed.adapter_power_mw, 100_000, "must not match emark_power:");
    assert_eq!(parsed.emark_power_mw, 132_000);
    assert_eq!(parsed.emark_vol_max_mv, 20_000, "lowercase mv must parse");
    // Missing `iin =` sample (r=99, only min_iin=2500) MUST be rejected; only r=112@iin=2200 kept
    assert_eq!(parsed.mos_r_mohm, Some(112));
    assert_eq!(parsed.mos_r_samples, 1);

    // Trailing `set adapter_id=0` clears UFCS sessions (`ufcs_oplus`/`ufcs_vivo`) completely
    let after_reset = parse_dmesg_adv_info(&tail, Some(65002.0));
    assert!(!after_reset.captured);
    assert!(after_reset.session_id.is_empty());
    assert!(after_reset.adapter_t.is_empty());

    // P1-2: Trailing UFCS `adapter_id=0` must NOT wipe an already-parsed PPS or SVOOC session
    let pps_with_ufcs_zero = concat!(
        "[70001.000] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): ",
        "chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798209677243 ts:1798209677778 ",
        "stat[battery_type:silicon_p_770 power_mode:wired adapter_t:pps last_adapter_t:unknow ",
        "adapter_id:0x0 power:30000 emark_power:0 match_power:0 dock_type: ",
        "ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 ",
        "pps_adapter_info:(3 5000-20000mV 5000mA)]\n",
        "[70002.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let pps_kept = parse_dmesg_adv_info(pps_with_ufcs_zero, Some(70000.0));
    assert!(pps_kept.captured);
    assert_eq!(pps_kept.adapter_t, "pps");
    assert_eq!(pps_kept.pps_pdos.len(), 1);

    let svooc_with_ufcs_zero = concat!(
        "[70011.000] [INFO]: OPLUS_CHG[TRACK]([oplus_chg_track_stats_emit_adapter][5092]): ",
        "chg_stats_info adapter_stat type:general_record flag:AdapterInfo session:1798209157222 ts:1798209157500 ",
        "stat[battery_type:silicon_p_770 power_mode:wired adapter_t:svooc last_adapter_t:unknow ",
        "adapter_id:0x69 power:100000 emark_power:0 match_power:1 dock_type: ",
        "ufcs_emark:oplus=0,id=0x0,adapter_power=0,emark_power=0 pps_adapter_info:]\n",
        "[70012.000] [INFO]: OPLUS_CHG[UFCS]([oplus_ufcs_set_adapter_id][665]): set adapter_id=0\n",
    );
    let svooc_kept = parse_dmesg_adv_info(svooc_with_ufcs_zero, Some(70010.0));
    assert!(svooc_kept.captured);
    assert_eq!(svooc_kept.adapter_t, "svooc");
    assert_eq!(svooc_kept.adapter_id, "0x69");

    // 2. P1 #8 + P2 #7 + P2-4 cold-start preserve + P1-1 PD(6)->PPS/UFCS keep plug_ktime_s
    let mut tr = AdvCaptureTracker::default();
    // Cold startup while already online must NOT clear existing `.session_adv`
    assert_eq!(tr.observe(Some(true), 15, 1000, Some(10.0)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 4500, Some(13.5)),
        AdvCaptureAction::Capture { plug_ktime_s: None, is_retry: false }
    );
    // Transient sysfs glitch `None` -> must return None and preserve online state
    assert_eq!(tr.observe(None, 0, 5000, Some(14.0)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 15, 5500, Some(14.5)), AdvCaptureAction::None);
    // Drop to 5V DCP then back to UFCS re-arms capture
    assert_eq!(tr.observe(Some(true), 4, 6000, Some(15.0)), AdvCaptureAction::None);
    assert_eq!(tr.observe(Some(true), 15, 6500, Some(15.5)), AdvCaptureAction::None);
    assert_eq!(
        tr.observe(Some(true), 15, 9600, Some(18.6)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(15.0), is_retry: false }
    );
    // Real unplug -> plug clears cache, and PD(6) -> PPS(8) preserves original plug_ktime_s!
    let mut tr_pd = AdvCaptureTracker::default();
    let _ = tr_pd.observe(Some(false), 0, 100, Some(1.0));
    assert_eq!(tr_pd.observe(Some(true), 6, 1000, Some(20.0)), AdvCaptureAction::Clear);
    assert_eq!(tr_pd.observe(Some(true), 8, 3000, Some(22.0)), AdvCaptureAction::None);
    assert_eq!(
        tr_pd.observe(Some(true), 8, 6100, Some(25.1)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(20.0), is_retry: false }
    );
    // PD(6) -> UFCS(15) likewise preserves original plug_ktime_s
    let mut tr_pd_u = AdvCaptureTracker::default();
    let _ = tr_pd_u.observe(Some(false), 0, 100, Some(1.0));
    assert_eq!(tr_pd_u.observe(Some(true), 6, 1000, Some(30.0)), AdvCaptureAction::Clear);
    assert_eq!(tr_pd_u.observe(Some(true), 15, 3200, Some(32.2)), AdvCaptureAction::None);
    assert_eq!(
        tr_pd_u.observe(Some(true), 15, 6300, Some(35.3)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(30.0), is_retry: false }
    );
    // SVOOC retries once when first capture missed
    let mut tr_sv = AdvCaptureTracker::default();
    let _ = tr_sv.observe(Some(false), 0, 100, Some(1.0));
    let _ = tr_sv.observe(Some(true), 14, 1000, Some(2.0));
    let _ = tr_sv.observe(Some(true), 14, 4100, Some(5.1));
    tr_sv.note_capture_result(14, 4100, &AdvSessionInfo::default());
    assert_eq!(
        tr_sv.observe(Some(true), 14, 14_200, Some(15.2)),
        AdvCaptureAction::Capture { plug_ktime_s: Some(2.0), is_retry: true }
    );

    // Service handoff (`with_initial_plug_ktime`): fresh `cvchg run` clears stale cache on tick 1
    // and anchors `plug_ktime_s` so prior charger dmesg never bleeds into the new session!
    let mut tr_handoff = AdvCaptureTracker::with_initial_plug_ktime(Some(500.0));
    assert_eq!(
        tr_handoff.observe(Some(true), 4, 1000, Some(503.0)),
        AdvCaptureAction::Clear
    );
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 1500, Some(503.5)),
        AdvCaptureAction::None
    );
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 4600, Some(506.6)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(500.0),
            is_retry: false
        }
    );
    // TIMER_RESET renegotiation preserves original plug_ktime_s so plug-in EMark/SourceCap survive
    tr_handoff.schedule_renegotiation(10_000, Some(600.0), 15);
    assert_eq!(
        tr_handoff.observe(Some(true), 15, 13_100, Some(603.1)),
        AdvCaptureAction::Capture {
            plug_ktime_s: Some(500.0),
            is_retry: false
        }
    );

    // Same-session merge_missing_from preserves rotated-out EMark/PD caps, refuses cross-session merge
    let prior = AdvSessionInfo {
        captured: true,
        session_id: "s1".to_string(),
        plug_ktime_ms: 500_000,
        adapter_t: "ufcs_oplus".to_string(),
        adapter_id: "0x4642".to_string(),
        emark_cable_type: "oplus".to_string(),
        emark_curr_max_ma: 12_000,
        pd_source_caps: vec!["SourceCap[0]: 5000mV / 3000mA".to_string()],
        ..Default::default()
    };
    let mut post_tr = AdvSessionInfo {
        captured: true,
        plug_ktime_ms: 500_000,
        mos_r_mohm: Some(98),
        mos_r_samples: 3,
        mos_r_last_iin_ma: 2500,
        ..Default::default()
    };
    post_tr.merge_missing_from(&prior);
    assert_eq!(post_tr.adapter_t, "ufcs_oplus");
    assert_eq!(post_tr.emark_cable_type, "oplus");
    assert_eq!(post_tr.pd_source_caps.len(), 1);
    assert_eq!(post_tr.mos_r_mohm, Some(98));

    let mut other_plug = AdvSessionInfo {
        captured: true,
        plug_ktime_ms: 600_000,
        adapter_t: "dcp".to_string(),
        ..Default::default()
    };
    other_plug.merge_missing_from(&prior);
    assert!(other_plug.emark_cable_type.is_empty());
    assert!(other_plug.pd_source_caps.is_empty());

    // Unplugged `webui adv_info` must fail-closed (CAPTURED=0) even if stale `.session_adv` exists
    let (ubase, uenv) = make_temp_env("adv_info_unplugged");
    fs::write(&uenv.usb_online_file, "0\n").unwrap();
    fs::write(uenv.session_adv_file(), prior.serialize_kv()).unwrap();
    let (rc_u, out_u) = dispatch_webui(&uenv, &["adv_info".into()]);
    assert_eq!(rc_u, 0);
    assert!(out_u.contains("ONLINE=0\n"), "{}", out_u);
    assert!(out_u.contains("CAPTURED=0\n"), "{}", out_u);
    assert!(out_u.contains("UFCS_VOTERS=\n"), "{}", out_u);
    assert!(out_u.contains("PPS_VOTERS=\n"), "{}", out_u);
    assert!(!out_u.contains("ufcs_oplus"), "{}", out_u);
    let _ = fs::remove_dir_all(ubase);

    // Real PJZ110 bug regression tests:
    // (a) Non-VOOC (PPS/PD) must NOT leak sticky battery_log `adapter_id=105 (0x69)` or `vooc_sid`,
    //     and must NOT mix stale `UFCS BASE_MAX_VOTER=3000` into PPS/PD/SVOOC voter output!
    // (b) `oplus_chg/usb/{fast_chg_type,typec_cc_orientation}` & `oplus_chg/battery/ppschg_power`
    //     (in integer Watts -> normalized to mW, gated by `ppschg_ing`) must resolve properly.
    let (pbase, penv) = make_temp_env("adv_info_pjz110_nodes");
    let usb_dir = pbase.join("usb");
    fs::create_dir_all(&usb_dir).unwrap();
    fs::write(usb_dir.join("fast_chg_type"), "5\n").unwrap();
    fs::write(usb_dir.join("typec_cc_orientation"), "2\n").unwrap();
    fs::write(penv.batt_dir.join("ppschg_ing"), "1\n").unwrap();
    fs::write(penv.batt_dir.join("ppschg_power"), "55\n").unwrap();
    fs::write(
        penv.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: MAX_VOTER: en=1 v=9100\nUFCS_CURR: BASE_MAX_VOTER: en=1 v=3000\n",
    )
    .unwrap();
    fs::write(
        penv.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER: en=1 v=5000\nPPS_CURR: CABLE_MAX_VOTER: en=1 v=5000\n",
    )
    .unwrap();
    fs::write(
        &penv.head_file,
        ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,vooc_sid,adapter_id\n",
    )
    .unwrap();
    // PPS (charge_type=8) with stale SVOOC vooc_sid=0x69006413 & adapter_id=105 (0x69) in battery_log
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-878,84,88,1,8,8777,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pps, out_pps) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pps, 0);
    assert!(out_pps.contains("BLOG_ADAPTER_ID=\n"), "PPS must not leak sticky SVOOC 0x69: {}", out_pps);
    assert!(out_pps.contains("BLOG_VOOC_SID=\n"), "PPS must not leak sticky SVOOC sid: {}", out_pps);
    assert!(out_pps.contains("FAST_CHG_TYPE=5\n"), "must read oplus_chg/usb/fast_chg_type: {}", out_pps);
    assert!(out_pps.contains("CC_ORIENTATION=2\n"), "must read oplus_chg/usb/typec_cc_orientation: {}", out_pps);
    assert!(out_pps.contains("LIVE_PPS_POWER_MW=55000\n"), "must normalize battery/ppschg_power W->mW: {}", out_pps);
    assert!(out_pps.contains("UFCS_VOTERS=\n"), "PPS must not emit stale UFCS voters: {}", out_pps);
    assert!(out_pps.contains("PPS_VOTERS=MAX_VOTER=en=1 v=5000|CABLE_MAX_VOTER=en=1 v=5000\n"), "{}", out_pps);

    // SVOOC (charge_type=14): DOES emit BLOG_ADAPTER_ID=0x69 & BLOG_VOOC_SID, hides UFCS/PPS voters & ppschg_power
    fs::write(
        &penv.content_file,
        ",315,315,4450,4450,-2423,83,88,1,14,9056,0x69006413,105\n",
    )
    .unwrap();
    let (rc_sv, out_sv) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_sv, 0);
    assert!(out_sv.contains("BLOG_ADAPTER_ID=0x69\n"), "{}", out_sv);
    assert!(out_sv.contains("BLOG_VOOC_SID=0x69006413\n"), "{}", out_sv);
    assert!(out_sv.contains("LIVE_PPS_POWER_MW=\n"), "SVOOC must not bleed stale ppschg_power: {}", out_sv);
    assert!(out_sv.contains("UFCS_VOTERS=\n"), "SVOOC must not bleed stale UFCS voters: {}", out_sv);
    assert!(out_sv.contains("PPS_VOTERS=\n"), "SVOOC must not bleed stale PPS voters: {}", out_sv);

    // PD (charge_type=6): hides sticky SVOOC 0x69, hides UFCS/PPS voters & ppschg_power
    fs::write(
        &penv.content_file,
        ",324,324,4309,4309,-451,84,89,1,6,8750,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pd, out_pd) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pd, 0);
    assert!(out_pd.contains("BLOG_ADAPTER_ID=\n"), "PD must not leak sticky SVOOC 0x69: {}", out_pd);
    assert!(out_pd.contains("LIVE_PPS_POWER_MW=\n"), "PD must not bleed stale ppschg_power: {}", out_pd);
    assert!(out_pd.contains("UFCS_VOTERS=\n"), "PD must not bleed stale UFCS voters: {}", out_pd);
    assert!(out_pd.contains("PPS_VOTERS=\n"), "PD must not bleed stale PPS voters: {}", out_pd);

    // PPS with ppschg_ing=0: suppresses stale ppschg_power while still emitting PPS_VOTERS
    fs::write(penv.batt_dir.join("ppschg_ing"), "0\n").unwrap();
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-878,84,88,1,8,8777,0x69006413,105\n",
    )
    .unwrap();
    let (rc_pps0, out_pps0) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_pps0, 0);
    assert!(out_pps0.contains("LIVE_PPS_POWER_MW=\n"), "ppschg_ing=0 must suppress ppschg_power: {}", out_pps0);
    assert!(out_pps0.contains("PPS_VOTERS=MAX_VOTER=en=1 v=5000|CABLE_MAX_VOTER=en=1 v=5000\n"), "{}", out_pps0);

    // UFCS (charge_type=15): when ppschg_ing node is absent, must NOT bleed stale PPS ppschg_power;
    // when ppschg_ing=1 explicitly, emits normalized LIVE_PPS_POWER_MW alongside UFCS_VOTERS.
    let _ = fs::remove_file(penv.batt_dir.join("ppschg_ing"));
    fs::write(
        &penv.content_file,
        ",320,320,4355,4355,-2000,84,88,1,15,9000,0x69006413,105\n",
    )
    .unwrap();
    let (rc_u_noing, out_u_noing) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_u_noing, 0);
    assert!(out_u_noing.contains("LIVE_PPS_POWER_MW=\n"), "UFCS without ppschg_ing must not bleed stale ppschg_power: {}", out_u_noing);
    assert!(out_u_noing.contains("UFCS_VOTERS=MAX_VOTER=en=1 v=9100|BASE_MAX_VOTER=en=1 v=3000\n"), "{}", out_u_noing);
    assert!(out_u_noing.contains("PPS_VOTERS=\n"), "UFCS must not emit PPS voters: {}", out_u_noing);

    fs::write(penv.batt_dir.join("ppschg_ing"), "1\n").unwrap();
    let (rc_u_ing1, out_u_ing1) = dispatch_webui(&penv, &["adv_info".into()]);
    assert_eq!(rc_u_ing1, 0);
    assert!(out_u_ing1.contains("LIVE_PPS_POWER_MW=55000\n"), "UFCS with ppschg_ing=1 may emit active power: {}", out_u_ing1);

    // normalize_pps_power_mw unit coverage (W -> mW, mW pass-through, 0/invalid -> empty)
    assert_eq!(crate::adv_info::normalize_pps_power_mw("55"), "55000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("100"), "100000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("55000"), "55000");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("0"), "");
    assert_eq!(crate::adv_info::normalize_pps_power_mw("-1"), "");
    let _ = fs::remove_dir_all(pbase);

    // 3. P2 #9: ACTIVE_CSV rejects any value containing `/` or `\`
    let (base, env) = make_temp_env("active_csv_slash");
    fs::write(&env.proc_modules, "").unwrap();
    fs::write(env.state_file(), "PHASE=engaged\nCSV_FILE=../cvchg-run-123.csv\n").unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("ACTIVE_CSV=\n"), "{}", st);
    let _ = fs::remove_dir_all(base);

    // 4. Real-device clock check: uptime_secs() reads CLOCK_MONOTONIC (matches dmesg printk),
    // never exceeding /proc/uptime (CLOCK_BOOTTIME) plus a small rounding margin.
    let mono = crate::sys::uptime_secs().expect("CLOCK_MONOTONIC uptime_secs");
    assert!(mono >= 0.0);
    if let Ok(proc_up) = fs::read_to_string("/proc/uptime") {
        if let Some(boottime) = proc_up
            .split_whitespace()
            .next()
            .and_then(|s| s.parse::<f64>().ok())
        {
            assert!(
                mono <= boottime + 1.0,
                "mono={} should not exceed boottime={}",
                mono,
                boottime
            );
        }
    }
}
