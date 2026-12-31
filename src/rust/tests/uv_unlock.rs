// SPDX-License-Identifier: GPL-2.0-only
// Mode A1 shutdown-voltage unlock (`uv_unlock`) DT, policy, conflict & WebUI tests.

use std::fs;

use super::make_temp_env;
use crate::config::load_config_and_policy;
use crate::device::run_recon;
use crate::sys::{clear_all_forces, clear_control_forces, is_valid_cell_vbat_mv, SysEnv};
use crate::units::{CellMv, CellSeries};
use crate::webui::dispatch_webui;

// ============================================================================
// Mode A1 Shutdown-Voltage Unlock (`uv_unlock`) Test Suite
// ============================================================================

pub(super) fn uv_be_u32s(vals: &[u32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(vals.len() * 4);
    for &v in vals {
        out.extend_from_slice(&v.to_be_bytes());
    }
    out
}

pub(super) fn uv_be_i32s(vals: &[i32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(vals.len() * 4);
    for &v in vals {
        out.extend_from_slice(&v.to_be_bytes());
    }
    out
}

pub(super) fn uv_be_rows(rows: &[(u32, u32, u32, u32)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(rows.len() * 16);
    for &(a, b, c, d) in rows {
        out.extend_from_slice(&a.to_be_bytes());
        out.extend_from_slice(&b.to_be_bytes());
        out.extend_from_slice(&c.to_be_bytes());
        out.extend_from_slice(&d.to_be_bytes());
    }
    out
}

fn install_op13_ddrc_fixture(env: &SysEnv) {
    let gauge = env.dt_root.join("soc/oplus,mms_gauge");
    let sil = gauge.join("silicon_p_770");
    let ddrc = sil.join("ddrc_strategy");
    fs::create_dir_all(ddrc.join("strategy_ratio_range_min")).unwrap();
    fs::create_dir_all(ddrc.join("strategy_ratio_range_mid_low")).unwrap();
    fs::create_dir_all(ddrc.join("strategy_ratio_range_mid")).unwrap();
    fs::write(sil.join("deep_spec,uv_thr"), uv_be_u32s(&[2800])).unwrap();
    fs::write(ddrc.join("oplus,ratio_range"), uv_be_u32s(&[20, 30, 50, 70, 90])).unwrap();
    fs::write(ddrc.join("oplus,temp_range"), uv_be_i32s(&[-50, 100, 350])).unwrap();
    fs::write(
        ddrc.join("strategy_ratio_range_min/strategy_temp_normal"),
        uv_be_rows(&[(0, 3100, 3100, 0), (15, 3000, 3060, 1), (500, 3100, 3100, 2)]),
    )
    .unwrap();
    fs::write(
        ddrc.join("strategy_ratio_range_mid_low/strategy_temp_normal"),
        uv_be_rows(&[(0, 3000, 3060, 0), (15, 3000, 3060, 1), (300, 3050, 3100, 2)]),
    )
    .unwrap();
    fs::write(
        ddrc.join("strategy_ratio_range_mid/strategy_temp_normal"),
        uv_be_rows(&[(0, 3000, 3060, 0), (100, 3100, 3150, 1), (300, 3200, 3250, 2)]),
    )
    .unwrap();
    fs::write(
        ddrc.join("strategy_ratio_range_mid/strategy_temp_warm"),
        uv_be_rows(&[(0, 3000, 3060, 0), (100, 3100, 3150, 1), (300, 3200, 3250, 2)]),
    )
    .unwrap();
    fs::write(
        ddrc.join("strategy_ratio_range_mid/strategy_temp_cold"),
        uv_be_rows(&[(0, 2800, 3000, 0), (300, 2950, 3050, 1)]),
    )
    .unwrap();

    // Top-level decoy table that MUST be ignored when battery_type="silicon_p_770" matches.
    let decoy = gauge.join("ddrc_strategy");
    fs::create_dir_all(decoy.join("strategy_ratio_range_min")).unwrap();
    fs::write(decoy.join("oplus,ratio_range"), uv_be_u32s(&[20, 30, 50, 70, 90])).unwrap();
    fs::write(decoy.join("oplus,temp_range"), uv_be_i32s(&[-50, 100, 350])).unwrap();
    fs::write(
        decoy.join("strategy_ratio_range_min/strategy_temp_normal"),
        uv_be_rows(&[(0, 3300, 3350, 0)]),
    )
    .unwrap();

    fs::write(env.batt_dir.join("battery_type"), "silicon_p_770\n").unwrap();
    fs::write(env.batt_dir.join("vbat_uv"), "3200\n").unwrap();
    fs::write(env.batt_dir.join("battery_cc"), "344\n").unwrap();
    let common = env.common_dir();
    fs::write(common.join("deep_dischg_counts"), "1758\n").unwrap();
    fs::write(common.join("deep_dischg_count_cali"), "0\n").unwrap();
    fs::write(env.ps_batt_dir.join("temp"), "280\n").unwrap();
    fs::write(env.ps_batt_dir.join("voltage_now"), "3850000\n").unwrap();

    for name in [
        crate::uv_unlock::VOT_GAUGE_SHUTDOWN,
        crate::uv_unlock::VOT_TARGET_SHUTDOWN,
        "GAUGE_TERM_VOLTAGE",
    ] {
        let dir = env.vot_dir.join(name);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("force_active"), "0\n").unwrap();
        fs::write(dir.join("force_val"), "0\n").unwrap();
        fs::write(
            dir.join("status"),
            format!(
                "{n}: SPEC_VOTER:\t\ten=1 v=2800\n\
                 {n}: DEEP_COUNT_VOTER:\ten=1 v=3200\n\
                 {n}: effective=DEEP_COUNT_VOTER type=Max v=3200\n",
                n = name
            ),
        )
        .unwrap();
    }
    let _ = fs::remove_file(env.dt_ddrc_cache_file());
}

#[test]
fn test_uv_dt_ddrc_4band_decoy_6band_mtk_and_poison_guards() {
    use crate::uv_unlock::dt::{
        eval_ddrc_with_spec, parse_ddrc_table, probe_dt_spec, DdrcEvalInput,
    };

    let (base, env) = make_temp_env("uv_dt_4band");
    install_op13_ddrc_fixture(&env);

    let spec = probe_dt_spec(&env.dt_root, Some("silicon_p_770")).unwrap();
    assert_eq!(spec.uv_thr_mv, Some(CellMv(2800)));
    assert_eq!(spec.fresh_vbat0_mv, CellMv(3000));
    assert_eq!(spec.fresh_vbat1_mv, CellMv(3060));
    assert!(!spec.is_top_level);

    // cc=344, counts=1758 -> ratio=51 (mid) -> 3200 / 3250
    let ev1 = eval_ddrc_with_spec(
        &spec,
        DdrcEvalInput {
            counts: 1758,
            cc: 344,
            cali: 0,
            temp_01c: Some(280),
        },
    )
    .unwrap();
    assert_eq!(ev1.region, 3);
    assert_eq!((ev1.vbat0_mv, ev1.vbat1_mv), (CellMv(3200), CellMv(3250)));

    // cc=395, counts=1964 -> ratio=49 (mid_low) -> 3050 / 3100
    let ev2 = eval_ddrc_with_spec(
        &spec,
        DdrcEvalInput {
            counts: 1964,
            cc: 395,
            cali: 0,
            temp_01c: Some(331),
        },
    )
    .unwrap();
    assert_eq!(ev2.region, 2);
    assert_eq!((ev2.vbat0_mv, ev2.vbat1_mv), (CellMv(3050), CellMv(3100)));

    // Negative cold temperature -6.0°C (-60 <= -50 -> cold)
    let ev3 = eval_ddrc_with_spec(
        &spec,
        DdrcEvalInput {
            counts: 1758,
            cc: 344,
            cali: 0,
            temp_01c: Some(-60),
        },
    )
    .unwrap();
    assert_eq!(ev3.temp_idx, 0);
    assert_eq!(ev3.vbat0_mv, CellMv(2950));

    // G5 (OEM `oplus_get_node_by_type`): unknown battery_type falls back to parent `ddrc_strategy`
    // when top-level exists, and fails closed once top-level is absent.
    let fb_spec = probe_dt_spec(&env.dt_root, Some("wrong_batt")).unwrap();
    assert!(fb_spec.is_top_level);
    let top_ddrc = env.dt_root.join("soc/oplus,mms_gauge/ddrc_strategy");
    let top_backup = env.dt_root.join("soc/oplus,mms_gauge/.ddrc_strategy_bak");
    fs::rename(&top_ddrc, &top_backup).unwrap();
    assert!(probe_dt_spec(&env.dt_root, Some("wrong_batt")).is_err());
    fs::rename(&top_backup, &top_ddrc).unwrap();

    // Poison guards
    assert!(parse_ddrc_table(&[]).is_err());
    assert!(parse_ddrc_table(&[0u8; 12]).is_err());
    assert!(parse_ddrc_table(&uv_be_rows(&[(10, 3000, 3060, 0)])).is_err());
    assert!(
        parse_ddrc_table(&uv_be_rows(&[(0, 3000, 3060, 0), (100, 3100, 3150, 1), (50, 3200, 3250, 2)]))
            .is_err()
    );
    assert!(parse_ddrc_table(&uv_be_rows(&[(0, 1500, 3060, 0)])).is_err());
    assert!(
        eval_ddrc_with_spec(
            &spec,
            DdrcEvalInput {
                counts: 1_000_001,
                cc: 10,
                cali: 0,
                temp_01c: Some(250),
            }
        )
        .is_err()
    );

    // MediaTek layout: top-level `dt_root/oplus,mms_gauge` (not under `soc/`), 6-band, 1x scale,
    // and disabled `soc/oplus,mms_gauge` overlay properly skipped.
    let (base2, env2) = make_temp_env("uv_dt_mtk_6band");
    let dis_soc = env2.dt_root.join("soc/oplus,mms_gauge");
    fs::create_dir_all(dis_soc.join("ddrc_strategy")).unwrap();
    fs::write(dis_soc.join("status"), b"disabled\0").unwrap();

    let mtk_gauge = env2.dt_root.join("oplus,mms_gauge");
    let ddrc6 = mtk_gauge.join("ddrc_strategy");
    fs::create_dir_all(ddrc6.join("strategy_ratio_range_min")).unwrap();
    fs::create_dir_all(ddrc6.join("strategy_ratio_range_high")).unwrap();
    fs::write(mtk_gauge.join("deep_spec,uv_thr"), uv_be_u32s(&[2500])).unwrap();
    fs::write(ddrc6.join("oplus,ratio_range"), uv_be_u32s(&[2, 3, 5, 7, 9])).unwrap();
    fs::write(
        ddrc6.join("oplus,temp_range"),
        uv_be_i32s(&[-100, 0, 100, 200, 350]),
    )
    .unwrap();
    fs::write(
        ddrc6.join("strategy_ratio_range_min/strategy_temp_4"),
        uv_be_rows(&[(0, 2500, 2700, 0), (500, 2700, 2700, 1)]),
    )
    .unwrap();
    fs::write(
        ddrc6.join("strategy_ratio_range_high/strategy_temp_4"),
        uv_be_rows(&[(0, 2700, 2850, 0), (300, 3100, 3100, 1)]),
    )
    .unwrap();

    let spec6 = probe_dt_spec(&env2.dt_root, Some("silicon_9000")).unwrap();
    assert!(spec6.is_top_level);
    assert_eq!(spec6.uv_thr_mv, Some(CellMv(2500)));
    assert_eq!(
        (spec6.fresh_vbat0_mv, spec6.fresh_vbat1_mv),
        (CellMv(2500), CellMv(2700))
    );
    // 1x scale: counts=100, cc=10 -> ratio=10 >= 9 -> region=5 (high)
    let ev6 = eval_ddrc_with_spec(
        &spec6,
        DdrcEvalInput {
            counts: 100,
            cc: 10,
            cali: 0,
            temp_01c: Some(250),
        },
    )
    .unwrap();
    assert_eq!(ev6.region, 5);
    assert_eq!(ev6.temp_name, "strategy_temp_4");
    assert_eq!((ev6.vbat0_mv, ev6.vbat1_mv), (CellMv(2700), CellMv(2850)));

    let _ = fs::remove_dir_all(&base);
    let _ = fs::remove_dir_all(&base2);
}

#[test]
fn test_uv_policy_derivation_all_silicon_tiers_and_cache_roundtrip() {
    use crate::uv_unlock::policy::{derive_uv_policy, DtDdrcSummary};

    // Non-DDRC (graphite / tablet) fails closed
    assert_eq!(derive_uv_policy(&DtDdrcSummary::default()), None);

    // All 5 audited OPlus silicon-carbon uv_thr tiers -> exact min_mv + conservative default_target
    let cases = [
        (2450, 2750, 2750, 2450, 2750, 2450), // K15 Pro+ / Find X10 E
        (2500, 2500, 2700, 2500, 2700, 2500), // Find X9 / X10 / Canoe
        (2750, 2750, 2900, 2750, 2900, 2750), // OP15 / Ace 6 / 15T
        (2800, 3000, 3060, 2800, 3060, 2800), // OP13
        (3000, 3000, 3060, 2800, 3060, 3000), // Early Si-C (GT7 Pro / Ace 5 Pro / Find X8)
        (3100, 3100, 3200, 3100, 3200, 3100), // P3-2: uv_thr > 3000 stays anchored to uv_thr
    ];
    for (uv, f0, f1, exp_min, exp_max, exp_def) in cases {
        let sum = DtDdrcSummary {
            has_ddrc: true,
            uv_thr_mv: Some(CellMv(uv)),
            fresh_vbat0_mv: Some(CellMv(f0)),
            fresh_vbat1_mv: Some(CellMv(f1)),
            ddrc_rel: "soc/oplus,mms_gauge/ddrc_strategy".to_string(),
        };
        let line = sum.to_cache_line();
        assert_eq!(DtDdrcSummary::from_cache_line(&line), Some(sum.clone()));
        let pol = derive_uv_policy(&sum).expect("valid silicon-carbon tier");
        assert_eq!(pol.min_mv, CellMv(exp_min), "uv={}", uv);
        assert_eq!(pol.max_mv, CellMv(exp_max), "uv={}", uv);
        assert_eq!(pol.default_target, CellMv(exp_def), "uv={}", uv);
    }

    let neg = DtDdrcSummary::default();
    assert_eq!(
        DtDdrcSummary::from_cache_line(&neg.to_cache_line()),
        Some(neg)
    );
}

#[test]
fn test_uv_pure_decision_guards_low_voltage_conflict_and_raising_threshold() {
    use crate::uv_unlock::policy::{
        decide_uv_hw, parse_shutdown_status, DesiredUvHw, UvCapState, UvConfig, UvConflict,
        UvDecisionError, UvObs, UvPolicy, UvUnsupportedReason, UvVotableSnap,
    };

    let pol = UvPolicy {
        uv_thr: CellMv(2800),
        fresh_vbat0: CellMv(3000),
        fresh_vbat1: CellMv(3060),
        min_mv: CellMv(2800),
        max_mv: CellMv(3060),
        default_target: CellMv(2800),
    };
    let status = parse_shutdown_status(
        "GAUGE_SHUTDOWN_VOLTAGE: SPEC_VOTER:\t\ten=1 v=2800\n\
         GAUGE_SHUTDOWN_VOLTAGE: DEEP_COUNT_VOTER:\ten=1 v=3200\n\
         GAUGE_SHUTDOWN_VOLTAGE: DISABLED_VOTER:\ten=0 v=3500\n\
         GAUGE_SHUTDOWN_VOLTAGE: effective=DEBUG_FORCE_CLIENT type=Max v=2800\n",
    );
    assert_eq!(status.spec_val, Some(2800));
    assert_eq!(status.deep_count_val, Some(3200));
    assert_eq!(status.effective_val, Some(2800));

    let obs_active_lowv = UvObs {
        gauge_shutdown: UvVotableSnap {
            exists: true,
            force_active: true,
            force_val: 2800,
            status,
        },
        target_shutdown_exists: true,
        target_shutdown_forced: true,
        vbat_now: Some(CellMv(2950)),
        vbat_uv: Some(CellMv(2800)),
        orig_vbat0_dt: None,
        policy_applied: false,
    };

    // 1. Conflict blocks enable AND returns NoOp on disable (never clears uvctl's votables!)
    assert_eq!(
        decide_uv_hw(
            UvCapState::Conflict(UvConflict::Uvctl),
            UvConfig {
                enable: true,
                target_mv: 2800,
                no_super_ps: true,
            },
            &obs_active_lowv,
            false,
        ),
        Err(UvDecisionError::ConflictModule(UvConflict::Uvctl))
    );
    assert_eq!(
        decide_uv_hw(
            UvCapState::Conflict(UvConflict::Uvctl),
            UvConfig {
                enable: false,
                target_mv: 0,
                no_super_ps: true,
            },
            &obs_active_lowv,
            false,
        ),
        Ok(DesiredUvHw::NoOp)
    );

    // 2. Unsupported fails closed on enable, NoOp on disable
    assert_eq!(
        decide_uv_hw(
            UvCapState::Unsupported(UvUnsupportedReason::NoDdrcTable),
            UvConfig {
                enable: true,
                target_mv: 0,
                no_super_ps: false,
            },
            &obs_active_lowv,
            false,
        ),
        Err(UvDecisionError::Unsupported(
            UvUnsupportedReason::NoDdrcTable
        ))
    );

    // 3. Disabling at 2950 mV when vendor threshold is 3200 mV (need >= 3250) -> blocked!
    let err_dis = decide_uv_hw(
        UvCapState::Ready(pol),
        UvConfig {
            enable: false,
            target_mv: 0,
            no_super_ps: true,
        },
        &obs_active_lowv,
        false,
    )
    .unwrap_err();
    assert_eq!(err_dis.code(), "uv_low_voltage");

    // 4. Raising target from 2800 -> 3000 at 2950 mV (need >= 3050) -> blocked!
    let err_raise = decide_uv_hw(
        UvCapState::Ready(pol),
        UvConfig {
            enable: true,
            target_mv: 3000,
            no_super_ps: false,
        },
        &obs_active_lowv,
        false,
    )
    .unwrap_err();
    assert_eq!(err_raise.code(), "uv_low_voltage");

    // 5. Explicit allow_low_volt=true allows disabling
    assert_eq!(
        decide_uv_hw(
            UvCapState::Ready(pol),
            UvConfig {
                enable: false,
                target_mv: 0,
                no_super_ps: true,
            },
            &obs_active_lowv,
            true,
        ),
        Ok(DesiredUvHw::Disabled {
            clear_shutdown_votables: true,
            restore_super_ps: false,
        })
    );
}

#[test]
fn test_uv_webui_set_conf_low_volt_guard_reset_and_charging_isolation() {
    use std::os::unix::fs::PermissionsExt;

    let (base, env) = make_temp_env("uv_e2e_a1");
    install_op13_ddrc_fixture(&env);

    // 1. Initial status: supported=1, active=0, stock orig=3200
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("UV_SUPPORTED=1\n"), "got: {}", st);
    assert!(st.contains("UV_MIN_MV=2800\n"));
    assert!(st.contains("UV_MAX_MV=3060\n"));
    assert!(st.contains("UV_ACTIVE=0\n"));
    assert!(st.contains("UV_ORIG_VBAT0_MV=3200\n"));

    // 2. Out-of-range target rejected before writing cvchg.conf
    let (rc_bad, out_bad) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "UV_UNLOCK_ENABLE=1".into(),
            "UV_TARGET_MV=2500".into(),
        ],
    );
    assert_eq!(rc_bad, 1);
    assert!(out_bad.contains("CODE=uv_target_out_of_range"));
    assert_eq!(load_config_and_policy(&env).0.uv_unlock_enable, 0);

    // 3. Valid Mode A1 activation (UV_NO_SUPER_PS=0 to avoid invoking host `su` in unit tests)
    let (rc_on, out_on) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "UV_UNLOCK_ENABLE=1".into(),
            "UV_TARGET_MV=2800".into(),
            "UV_NO_SUPER_PS=0".into(),
        ],
    );
    assert_eq!(rc_on, 0, "enable failed: {}", out_on);
    let gsd = env.vot_dir.join(crate::uv_unlock::VOT_GAUGE_SHUTDOWN);
    let tsd = env.vot_dir.join(crate::uv_unlock::VOT_TARGET_SHUTDOWN);
    let gtm = env.vot_dir.join("GAUGE_TERM_VOLTAGE");
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(gsd.join("force_val")).unwrap().trim(),
        "2800"
    );
    assert_eq!(
        fs::read_to_string(tsd.join("force_active")).unwrap().trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(tsd.join("force_val")).unwrap().trim(),
        "2800"
    );
    // Mode A1 MUST NEVER touch GAUGE_TERM_VOLTAGE (strictly zero gauge chip writes)
    assert_eq!(
        fs::read_to_string(gtm.join("force_active")).unwrap().trim(),
        "0"
    );
    // force_active permission restored to 0444
    let mode = fs::metadata(gsd.join("force_active"))
        .unwrap()
        .permissions()
        .mode()
        & 0o777;
    assert_eq!(mode, 0o444);

    // 4. Charging lifecycle operations MUST NEVER disturb Mode A1 shutdown votables
    clear_control_forces(&env, false, None);
    clear_all_forces(&env, false, None);
    let (rc_sc, _) = dispatch_webui(&env, &["stop_and_clear".into()]);
    assert_eq!(rc_sc, 0);
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(gsd.join("force_val")).unwrap().trim(),
        "2800"
    );
    assert_eq!(
        fs::read_to_string(tsd.join("force_active")).unwrap().trim(),
        "1"
    );

    // 5. `webui nodes` & `recon` include shutdown votable & [UV_SHUTDOWN]
    let (rc_n, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc_n, 0);
    assert!(nodes_out.contains("FAV=GAUGE_SHUTDOWN_VOLTAGE|1|2800\n"));
    let recon = run_recon(&env);
    assert!(recon.contains("[UV_SHUTDOWN]\n"));
    assert!(recon.contains("uv_supported=1 reason=none conflict=none\n"));
    assert!(recon.contains("ddrc_eval: node=silicon_p_770 ratio=51"));

    // 6. Low battery voltage (2950mV < 3200+50) blocks BOTH disabling & reset_conf, preserving cvchg.conf
    fs::write(env.ps_batt_dir.join("voltage_now"), "2950000\n").unwrap();
    let (rc_low, out_low) = dispatch_webui(
        &env,
        &["set_conf".into(), "UV_UNLOCK_ENABLE=0".into()],
    );
    assert_eq!(rc_low, 1);
    assert!(out_low.contains("CODE=uv_low_voltage"));
    assert_eq!(load_config_and_policy(&env).0.uv_unlock_enable, 1);
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "1"
    );

    let (rc_rst_low, out_rst_low) = dispatch_webui(&env, &["reset_conf".into()]);
    assert_eq!(rc_rst_low, 1);
    assert!(out_rst_low.contains("CODE=uv_low_voltage"));
    assert_eq!(load_config_and_policy(&env).0.uv_unlock_enable, 1);

    // 7. Explicit UV_FORCE=1 overrides low-voltage guard and does NOT persist UV_FORCE in cvchg.conf
    let (rc_off, out_off) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "UV_UNLOCK_ENABLE=0".into(),
            "UV_FORCE=1".into(),
        ],
    );
    assert_eq!(rc_off, 0, "forced disable failed: {}", out_off);
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "0"
    );
    assert_eq!(
        fs::read_to_string(tsd.join("force_active")).unwrap().trim(),
        "0"
    );
    let raw_conf = fs::read_to_string(&env.conf_path).unwrap();
    assert!(!raw_conf.contains("UV_FORCE"));

    // 8. Re-enable at safe voltage then verify uninstall releases shutdown votables with 0 residue
    fs::write(env.ps_batt_dir.join("voltage_now"), "3850000\n").unwrap();
    let (rc_on2, _) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "UV_UNLOCK_ENABLE=1".into(),
            "UV_NO_SUPER_PS=0".into(),
        ],
    );
    assert_eq!(rc_on2, 0);
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "1"
    );
    let uninst = crate::uv_unlock::cleanup_on_uninstall(&env);
    assert!(uninst.contains("conflict=none vot_cleared=1"));
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "0"
    );
    assert_eq!(
        fs::read_to_string(tsd.join("force_active")).unwrap().trim(),
        "0"
    );
    assert!(!env.dt_ddrc_cache_file().exists());
    assert!(!env.uv_policy_state_file().exists());

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_uv_conflict_with_uvctl_blocks_writes_and_protects_uninstall() {
    use std::sync::atomic::AtomicBool;

    let (base, env) = make_temp_env("uv_conflict");
    install_op13_ddrc_fixture(&env);

    // Simulate active standalone `uvctl` module holding GAUGE_SHUTDOWN_VOLTAGE=2800
    let uvctl_dir = env.modules_root.join("uvctl");
    fs::create_dir_all(&uvctl_dir).unwrap();
    let gsd = env.vot_dir.join(crate::uv_unlock::VOT_GAUGE_SHUTDOWN);
    fs::write(gsd.join("force_val"), "2800\n").unwrap();
    fs::write(gsd.join("force_active"), "1\n").unwrap();

    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("UV_SUPPORTED=0\n"));
    assert!(st.contains("UV_CONFLICT=uvctl\n"));
    assert!(st.contains("UV_ACTIVE=0\n"));

    // Enabling in cvchg fails closed and does NOT touch cvchg.conf
    let (rc_en, out_en) = dispatch_webui(
        &env,
        &["set_conf".into(), "UV_UNLOCK_ENABLE=1".into()],
    );
    assert_eq!(rc_en, 1);
    assert!(out_en.contains("CODE=uv_conflict_module"));
    assert_eq!(load_config_and_policy(&env).0.uv_unlock_enable, 0);

    // Both boot sync and uninstall MUST leave uvctl's GAUGE_SHUTDOWN_VOLTAGE completely intact!
    let stop = AtomicBool::new(false);
    let _ = crate::uv_unlock::sync_on_boot(
        &env,
        crate::uv_unlock::UvConfig {
            enable: false,
            target_mv: 0,
            no_super_ps: true,
        },
        CellSeries::S2,
        &stop,
    );
    let uninst = crate::uv_unlock::cleanup_on_uninstall(&env);
    assert!(uninst.contains("conflict=uvctl vot_cleared=0"));
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "1"
    );
    assert_eq!(
        fs::read_to_string(gsd.join("force_val")).unwrap().trim(),
        "2800"
    );

    // Disabling standalone `uvctl` clears conflict cleanly
    fs::write(uvctl_dir.join("disable"), "").unwrap();
    let (rc2, st2) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc2, 0);
    assert!(st2.contains("UV_SUPPORTED=1\n"));
    assert!(st2.contains("UV_CONFLICT=none\n"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_uv_low_vbat_plug_in_and_non_ddrc_fail_closed() {
    use crate::device::normalize_mv;
    use crate::uv_unlock::policy::{PolicyOrigState, UvPolicyState};

    // Deep-discharged 2450mV silicon-carbon first-tick plug-in accepted
    assert!(is_valid_cell_vbat_mv(2450));
    assert!(is_valid_cell_vbat_mv(2350));
    assert!(!is_valid_cell_vbat_mv(2349));
    assert_eq!(normalize_mv(2_450_000), Some(2450));
    assert_eq!(normalize_mv(2_000_000), None);

    // Policy state round-trip
    let pst = UvPolicyState {
        orig: PolicyOrigState::Existed,
        applied: true,
        last_warn: "warn_1".to_string(),
    };
    assert!(!pst.is_clean());
    assert_eq!(UvPolicyState::parse_str(&pst.serialize()), pst);

    // Non-DDRC phone (graphite battery without ddrc_strategy) rejects Mode A1 fail-closed
    let (base, env) = make_temp_env("uv_noddr");
    let gsd = env.vot_dir.join(crate::uv_unlock::VOT_GAUGE_SHUTDOWN);
    fs::create_dir_all(&gsd).unwrap();
    fs::write(gsd.join("force_active"), "0\n").unwrap();
    fs::write(gsd.join("force_val"), "0\n").unwrap();
    let _ = fs::remove_file(env.dt_ddrc_cache_file());

    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("UV_SUPPORTED=0\n"));
    assert!(st.contains("UV_UNSUPPORTED_REASON=no_ddrc_table\n"));

    let (rc_en, out_en) = dispatch_webui(
        &env,
        &["set_conf".into(), "UV_UNLOCK_ENABLE=1".into()],
    );
    assert_eq!(rc_en, 1);
    assert!(out_en.contains("CODE=uv_unsupported_device"));
    assert_eq!(
        fs::read_to_string(gsd.join("force_active")).unwrap().trim(),
        "0"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_uv_audit_p1_p2_p3_fixes_complete_regression() {
    use crate::uv_unlock::dt::probe_dt_spec;
    use crate::uv_unlock::policy::{
        decide_uv_hw, is_binder_parcel_ok, parse_shutdown_status, UvCapState, UvConfig,
        UvDecisionError, UvObs, UvPolicy, UvVotableSnap,
    };
    use crate::uv_unlock::{
        cleanup_on_uninstall, probe_ddrc_summary, read_live_vbat_mv, VOT_GAUGE_SHUTDOWN,
    };

    // ---- P1-1: Strict Android `service call` Parcel EX_NONE (00000000) parser ----
    assert!(is_binder_parcel_ok(
        "Result: Parcel(\t 0x00000000: 00000000 00000004 00720074 00650075 '........t.r.u.e.' 0x00000010: 00000000 )"
    ));
    assert!(is_binder_parcel_ok("Result: Parcel(00000000    '....')"));
    // UTF-16LE SecurityException MUST be rejected (EX_SECURITY = ffffffff, ASCII preview has dots)
    assert!(!is_binder_parcel_ok(
        "Result: Parcel(\n  0x00000000: ffffffff 00000011 00650053 00750063 '....S.e.c.u.r.i.t.y.E.x.c.e.p.t.i.o.n.'\n)"
    ));
    assert!(!is_binder_parcel_ok(
        "Result: Parcel(  0x00000000: fffffffd 00000000 '........')"
    ));
    assert!(!is_binder_parcel_ok("Result: Parcel()"));
    assert!(!is_binder_parcel_ok("Result: Parcel(NULL)"));
    assert!(!is_binder_parcel_ok("Result: Parcel(Error: -1)"));
    assert!(!is_binder_parcel_ok(
        "Transaction too large\nResult: Parcel(00000000    '....')"
    ));
    assert!(!is_binder_parcel_ok(""));

    // ---- P2-4a: `obs.vbat_now == None` fails closed on raise & disable ----
    let pol = UvPolicy {
        uv_thr: CellMv(2800),
        fresh_vbat0: CellMv(3000),
        fresh_vbat1: CellMv(3060),
        min_mv: CellMv(2800),
        max_mv: CellMv(3060),
        default_target: CellMv(2800),
    };
    // ---- P2-4b: parse_shutdown_status aggregates ALL en=1 non-force voters (e.g. 3rd AGING_VOTER) ----
    let st3 = parse_shutdown_status(
        "GAUGE_SHUTDOWN_VOLTAGE: SPEC_VOTER:\t\ten=1 v=2800\n\
         GAUGE_SHUTDOWN_VOLTAGE: DEEP_COUNT_VOTER:\ten=1 v=3200\n\
         GAUGE_SHUTDOWN_VOLTAGE: AGING_SHUTDOWN_VOTER:\ten=1 v=3350\n\
         GAUGE_SHUTDOWN_VOLTAGE: DEBUG_FORCE_CLIENT:\ten=1 v=2800\n\
         GAUGE_SHUTDOWN_VOLTAGE: effective=DEBUG_FORCE_CLIENT type=Max v=2800\n",
    );
    let snap3 = UvVotableSnap {
        exists: true,
        force_active: true,
        force_val: 2800,
        status: st3,
    };
    assert_eq!(snap3.vendor_shutdown_mv(), Some(CellMv(3350)));

    let obs_no_vbat = UvObs {
        gauge_shutdown: snap3,
        target_shutdown_exists: true,
        target_shutdown_forced: true,
        vbat_now: None,
        vbat_uv: None,
        orig_vbat0_dt: None,
        policy_applied: false,
    };
    let err_no_vbat_dis = decide_uv_hw(
        UvCapState::Ready(pol),
        UvConfig {
            enable: false,
            target_mv: 0,
            no_super_ps: true,
        },
        &obs_no_vbat,
        false,
    )
    .unwrap_err();
    assert_eq!(err_no_vbat_dis.code(), "uv_voltage_unavailable");
    assert!(matches!(
        err_no_vbat_dis,
        UvDecisionError::VoltageUnavailable {
            target_mv: CellMv(3350)
        }
    ));
    let err_no_vbat_raise = decide_uv_hw(
        UvCapState::Ready(pol),
        UvConfig {
            enable: true,
            target_mv: 2950,
            no_super_ps: false,
        },
        &obs_no_vbat,
        false,
    )
    .unwrap_err();
    assert_eq!(err_no_vbat_raise.code(), "uv_voltage_unavailable");
    // Explicit allow_low_volt overrides
    assert!(decide_uv_hw(
        UvCapState::Ready(pol),
        UvConfig {
            enable: false,
            target_mv: 0,
            no_super_ps: true,
        },
        &obs_no_vbat,
        true,
    )
    .is_ok());

    // ---- P2-4c: 2S pack 5100mV (deep-discharged 2550mV/cell) is halved, NOT mistaken for 5100mV single cell ----
    let (base_v, env_v) = make_temp_env("uv_audit_2s_pack");
    fs::write(env_v.ps_batt_dir.join("voltage_now"), "5100000\n").unwrap();
    assert_eq!(
        read_live_vbat_mv(&env_v, CellSeries::S2, None),
        Some(CellMv(2550))
    );
    // On 1S, 5100mV is out-of-range for single cell -> falls back to battery_log (4420mV)
    assert_eq!(
        read_live_vbat_mv(&env_v, CellSeries::S1, Some(4420)),
        Some(CellMv(4420))
    );
    let _ = fs::remove_dir_all(&base_v);

    // ---- P1-3: Atomic multi-key set_conf (no partial THERMAL_TARGET write on UV failure) ----
    let (base_tx, env_tx) = make_temp_env("uv_audit_tx");
    install_op13_ddrc_fixture(&env_tx);
    let (rc_en, _) = dispatch_webui(
        &env_tx,
        &[
            "set_conf".into(),
            "UV_UNLOCK_ENABLE=1".into(),
            "UV_TARGET_MV=2800".into(),
            "UV_NO_SUPER_PS=0".into(),
        ],
    );
    assert_eq!(rc_en, 0);
    // Simulate deep-discharged 2S pack 5100mV (2550mV/cell < 3250mV): mixed batch MUST roll back ALL keys!
    fs::write(env_tx.ps_batt_dir.join("voltage_now"), "5100000\n").unwrap();
    let (rc_mix, out_mix) = dispatch_webui(
        &env_tx,
        &[
            "set_conf".into(),
            "THERMAL_TARGET=420".into(),
            "UV_UNLOCK_ENABLE=0".into(),
        ],
    );
    assert_eq!(rc_mix, 1);
    assert!(out_mix.contains("CODE=uv_low_voltage"), "got: {}", out_mix);
    let cfg_after_fail = load_config_and_policy(&env_tx).0;
    assert_eq!(
        cfg_after_fail.thermal_target, 450,
        "failed UV batch must NOT partially persist THERMAL_TARGET"
    );
    assert_eq!(cfg_after_fail.uv_unlock_enable, 1);

    // ---- P1-2: Cached ddrc_rel O(1) fallback when GAUGE_SHUTDOWN_VOLTAGE/status lacks voter lines ----
    fs::write(env_tx.vot_dir.join(VOT_GAUGE_SHUTDOWN).join("status"), "").unwrap();
    let (rc_st, st_out) = dispatch_webui(&env_tx, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(
        st_out.contains("UV_ORIG_VBAT0_MV=3200\n"),
        "expected cached-dir O(1) fallback orig_vbat0=3200, got:\n{}",
        st_out
    );
    let _ = fs::remove_dir_all(&base_tx);

    // ---- P2-5: Early-boot ambiguous battery_type must NOT negative-cache `has_ddrc=0` ----
    let (base_amb, env_amb) = make_temp_env("uv_audit_amb");
    install_op13_ddrc_fixture(&env_amb);
    // Add a second battery_type child under soc/oplus,mms_gauge and remove battery_type sysfs
    let sil2 = env_amb.dt_root.join("soc/oplus,mms_gauge/silicon_p_880/ddrc_strategy");
    fs::create_dir_all(sil2.join("strategy_ratio_range_min")).unwrap();
    let _ = fs::remove_file(env_amb.batt_dir.join("battery_type"));
    let _ = fs::remove_file(env_amb.dt_ddrc_cache_file());
    let sum_early = probe_ddrc_summary(&env_amb);
    assert!(!sum_early.has_ddrc);
    assert!(
        !env_amb.dt_ddrc_cache_file().exists(),
        "transient early-boot battery_type absence must NOT write negative cache"
    );
    // Once battery_type appears, next probe immediately succeeds
    fs::write(env_amb.batt_dir.join("battery_type"), "silicon_p_770\n").unwrap();
    let sum_ready = probe_ddrc_summary(&env_amb);
    assert!(sum_ready.has_ddrc);
    assert_eq!(sum_ready.uv_thr_mv, Some(CellMv(2800)));
    let _ = fs::remove_dir_all(&base_amb);

    // ---- P2-6a: Conflict uninstall must NOT touch policy_xml owned by standalone uvctl ----
    let (base_cf, env_cf) = make_temp_env("uv_audit_conflict_policy");
    install_op13_ddrc_fixture(&env_cf);
    fs::create_dir_all(env_cf.modules_root.join("uvctl")).unwrap();
    fs::write(&env_cf.policy_xml, "<policy>uvctl_owned</policy>\n").unwrap();
    fs::write(
        env_cf.uv_policy_state_file(),
        "POLICY_ORIG=absent\nPOLICY_APPLIED=1\nPOLICY_WARN=\n",
    )
    .unwrap();
    let _ = cleanup_on_uninstall(&env_cf);
    assert!(
        env_cf.policy_xml.is_file(),
        "conflict uninstall must NOT delete policy_xml when uvctl is active"
    );
    let _ = fs::remove_dir_all(&base_cf);

    // ---- P2-6b: Migrated `UV_UNLOCK_ENABLE=1` on non-DDRC must NOT block saving unrelated keys ----
    let (base_mig, env_mig) = make_temp_env("uv_audit_migrated_noddr");
    let gsd = env_mig.vot_dir.join(VOT_GAUGE_SHUTDOWN);
    fs::create_dir_all(&gsd).unwrap();
    fs::write(gsd.join("force_active"), "0\n").unwrap();
    fs::write(gsd.join("force_val"), "0\n").unwrap();
    // Simulate migrated conf with UV_UNLOCK_ENABLE=1 on a graphite (non-DDRC) phone
    let mut conf_txt = fs::read_to_string(&env_mig.conf_path).unwrap();
    conf_txt.push_str("\nUV_UNLOCK_ENABLE=1\n");
    fs::write(&env_mig.conf_path, conf_txt).unwrap();
    let _ = fs::remove_file(env_mig.dt_ddrc_cache_file());
    let (rc_th, out_th) = dispatch_webui(&env_mig, &["set_conf".into(), "THERMAL_TARGET=420".into()]);
    assert_eq!(
        rc_th, 0,
        "migrated UV_UNLOCK_ENABLE=1 on non-DDRC must NOT block saving THERMAL_TARGET: {}",
        out_th
    );
    assert_eq!(load_config_and_policy(&env_mig).0.thermal_target, 420);
    // Explicitly touching UV_UNLOCK_ENABLE=1 still fails closed
    let (rc_uv, out_uv) =
        dispatch_webui(&env_mig, &["set_conf".into(), "UV_UNLOCK_ENABLE=1".into()]);
    assert_eq!(rc_uv, 1);
    assert!(out_uv.contains("CODE=uv_unsupported_device"));
    let _ = fs::remove_dir_all(&base_mig);

    // ---- P3-1: Fast-path skips placeholder `soc/oplus,mms_gauge` without ddrc_strategy & rejects traversal ----
    let (base_p3, env_p3) = make_temp_env("uv_audit_p3_dt");
    // Empty placeholder at soc/oplus,mms_gauge (no ddrc_strategy inside)
    fs::create_dir_all(env_p3.dt_root.join("soc/oplus,mms_gauge")).unwrap();
    // Real ddrc_strategy at top-level oplus,mms_gauge
    let real_g = env_p3.dt_root.join("oplus,mms_gauge");
    let real_ddrc = real_g.join("ddrc_strategy");
    fs::create_dir_all(real_ddrc.join("strategy_ratio_range_min")).unwrap();
    fs::write(real_g.join("deep_spec,uv_thr"), uv_be_u32s(&[2750])).unwrap();
    fs::write(real_ddrc.join("oplus,ratio_range"), uv_be_u32s(&[20, 30, 50, 70, 90])).unwrap();
    fs::write(real_ddrc.join("oplus,temp_range"), uv_be_i32s(&[-50, 100, 350])).unwrap();
    fs::write(
        real_ddrc.join("strategy_ratio_range_min/strategy_temp_normal"),
        uv_be_rows(&[(0, 2750, 2900, 0)]),
    )
    .unwrap();
    let spec_p3 = probe_dt_spec(&env_p3.dt_root, None).expect("must skip empty placeholder");
    assert_eq!(spec_p3.uv_thr_mv, Some(CellMv(2750)));
    assert!(
        probe_dt_spec(&env_p3.dt_root, Some("../escape")).is_err(),
        "path traversal in battery_type must be rejected"
    );
    let _ = fs::remove_dir_all(&base_p3);
}
