// SPDX-License-Identifier: GPL-2.0-only
// Control engine, PID/CV voter, arbiter, pacer, thermal, SVOOC/PPS/UFCS & TR tests.

use std::fs;

use super::{
    clear_mock_dt_and_caches, configure_mock_hw, make_temp_env, write_fdt_u32_arr, GaugeTestExt,
    MockHwSpec, PidStepContext, PidTestExt, OP13_HW, PJD110_HW, PKB110_HW, PKG110_HW, PKX110_HW,
    PLG110_HW, PMB110_HW,
};
use crate::config::{conf_update_keys, load_config_and_policy, Config};
use crate::control::{
    compute_eff_thresholds, compute_eff_thresholds_full, compute_failsafe_derate_cap,
    desired_ladder_mode, effective_temp_bounds, effective_temp_bounds_for_proto,
    eval_timer_reset_throttle, ibat_to_ibus_ma, need_ladder_hook, parse_kernel_safety_votes,
    parse_warm_stat, post_timer_reset_target, pps_floor_stall_min_target,
    quantize_vooc_curr_ceiling_safe, should_conservative_engage, thermal_anti_windup_margin,
    timer_reset_floor, timer_reset_peak_drop_req, update_cool_mode, ActuatorPacer, ActuatorProfile,
    ArbiterReq, ChargePhase, Controller, CvInput, DynamicsObs, EffThresholds, FailsafeCutReq,
    FastProto, FullTermOutcome, FullTermSample, FullTermTracker, GaugeTracker,
    KernelSafetyShadowTracker, LadderMode, MinArbiter, MinVotes, OvervoltCutReq, PacerInput,
    PpsFloorObs, StockCsvSample, StockCsvTracker, SustainedPeakTracker, TfgGuardState,
    ThermalInput, ThermalState, TickObs, TimerResetPollTracker, TrPollBreak, TrPollObs,
    TrThrottleObs, TrThrottleTracker, VoltageCvVoter, VoteSource, COOL_ENTER_01C, COOL_EXIT_01C,
    FAILSAFE_MAX_TRIPS, HIGH_R_CLEAR_MOHM, HIGH_R_COARSE_CAP_MA, HIGH_R_MIN_CELL_IBAT_MA,
    LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C, POST_CUT_CALM_MS, POST_DROP_CALM_MS,
    QCOM_PPS_MOS_WD_GUARD_MS, SHELL_GATE_OFF_01C, SHELL_GATE_ON_01C, SHELL_GATE_SVOOC_OFF_01C,
    SHELL_GATE_SVOOC_ON_01C, STOCK_CSV_INTERVAL_MS, STOCK_CSV_QUIET_MAX_IBAT_MA,
    STOCK_CSV_QUIET_STOP_MS, STOCK_CSV_RESUME_IBAT_MA, SUSTAINED_PEAK_WINDOW_MS,
    TFG_HARD_FLOOR_01C, TR_DIP_RECOVERY_GRACE_MS, TR_POLL_STEP_MS, TR_RECOVERY_RISE_MA,
    UFCS_PR_FULL_TABLE_MIN_TEMP_01C, VOOC_TYPE2_CURR_TABLE, VOOC_TYPE3_CURR_TABLE,
    WIDE_R_MIN_DI_MA, WIDE_R_MOHM_THRESH,
};
use crate::device::{
    detect_ufcs_pr, probe_ufcs_pr_from_dt, run_recon, test_fixture_policy, DevicePolicy,
    PlatformCaps,
};
use crate::sys::{read_battery_log, read_ufcs_cap_voters, set_disable_node, BatteryLog};
use crate::units::{BusMa, CellMa, CellMv, CellSeries, Temp01C};
use crate::webui::dispatch_webui;

#[test]
fn test_thermal_velocity_pi_control() {
    let mut th = ThermalState::default();
    let mk = |temp: i64, now_ms: u64| ThermalInput {
        temp: Temp01C(temp),
        cap: BusMa(9100),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms,
        lock_raise: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(6000),
        bypass_anti_windup: false,
    };
    let c1 = th.step(mk(380, 10_000));
    assert_eq!(c1, BusMa(9100));
    for step in 1..=5 {
        let ts = 10_000 + step * 5000;
        let temp = 380 + (step as i64) * 17; // 397..465
        th.step(mk(temp, ts));
    }
    assert!(th.ceil < 9100, "thermal ceiling must derate on overheat");
    assert!(th.pred >= 465, "predicted temp must extrapolate upward only");
}

#[test]
fn test_pid_and_pps_envelope_and_thresholds() {
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    assert_eq!(eff_pps.setpoint, 4550);
    assert_eq!(eff_pps.ladder_mv, 4565);

    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff_ufcs.setpoint, 4560);
    assert_eq!(eff_ufcs.ladder_mv, 4570);

    let mut g = GaugeTracker::default();
    g.update(4535, 3200, 1000);
    g.update(4548, 3200, 2000); // fresh, dv=+13 >= 8, 4548+13 > 4550 -> predictive stop-zone brake

    let mut cv = VoltageCvVoter::default();
    let out = cv.t_step_ctx(
        &cfg,
        &eff_pps,
        &g,
        8,
        2,
        4548,
        3200,
        80,
        false,
        true,
        5000,
        5000,
        2000,
        1000,
        3500,
        3500,
        PidStepContext::default(),
    );
    assert!(out.target_current <= 2950, "expected predictive stop-zone brake <=2950, got {}", out.target_current);
    assert!(out.should_write);
    assert_eq!(out.adjust, -1);
}

#[test]
fn test_ufcs_ramp_suppresses_low_v_kd_and_mid_coarse() {
    let cfg = Config::default();
    assert_eq!(cfg.ramp_coarse_below_pct, 100);
    let eff = compute_eff_thresholds(&cfg, 15);
    assert_eq!(eff.setpoint, 4560);
    assert_eq!(eff.warn, 4500);

    // 100W UFCS: normal IR voltage jump (+43mV at 4065 -> 4108mV) in deep CC must raise smoothly by coarse_ma.
    let mut g = GaugeTracker::default();
    g.update(4065, 2059, 1000);
    g.update(4108, 2793, 2006);
    let mut cv = VoltageCvVoter::default();
    let out = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4108,
        2793,
        48,
        false,
        true,
        9100,
        9100,
        2006,
        1006,
        3108,
        3108,
        PidStepContext::default(),
    );
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 3608);
    assert!(out.should_write);

    // UFCS approach zone (vbat=4454 < eff.warn): steps gently upward on fresh frame
    g.update(4448, 7900, 2500);
    g.update(4454, 8124, 3006);
    let out_mid = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4454,
        8124,
        49,
        false,
        true,
        9100,
        9100,
        3006,
        1000,
        8108,
        8108,
        PidStepContext::default(),
    );
    assert_eq!(out_mid.adjust, 1);
    assert!(
        out_mid.target_current > 8108 && out_mid.target_current <= 8408,
        "mid-approach step must be gentle <=300mA, got {}",
        out_mid.target_current
    );
    assert!(out_mid.should_write);

    // Near WARN_ZONE: sharp upward jump (+45mV at 4460 -> v_pred=4487) respects interval & predictive brake.
    g.update(4460, 8400, 3500);
    g.dv_mv = 45;
    let out_brake = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4460,
        8400,
        50,
        false,
        true,
        9100,
        9100,
        3500,
        500,
        8600,
        8600,
        PidStepContext::default(),
    );
    assert_eq!(out_brake.adjust, 0);
    assert_eq!(out_brake.target_current, 8600);

    // 33W UFCS (cap=3000): deep CC ramp reaches 3000mA cap in 2 ticks.
    let mut g33 = GaugeTracker::default();
    g33.update(3901, 0, 1000);
    g33.update(4079, 2476, 3000);
    let mut cv33 = VoltageCvVoter::default();
    let o1 = cv33.t_step_ctx(
        &cfg,
        &eff,
        &g33,
        15,
        2,
        4079,
        2476,
        47,
        false,
        true,
        3000,
        3000,
        3000,
        1000,
        2476,
        2476,
        PidStepContext::default(),
    );
    assert_eq!(o1.target_current, 2976);
    let o2 = cv33.t_step_ctx(
        &cfg,
        &eff,
        &g33,
        15,
        2,
        4082,
        2600,
        47,
        false,
        true,
        3000,
        3000,
        4000,
        1000,
        o1.target_current,
        o1.target_current,
        PidStepContext::default(),
    );
    assert_eq!(o2.target_current, 3000);
}

#[test]
fn test_pps_low_v_lookahead_hold_and_jitter_immunity() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);
    let mut g = GaugeTracker::default();
    g.update(3925, 171, 1000);
    g.update(3978, 1376, 3000);
    let mut cv = VoltageCvVoter::default();

    // Screen-on open CC (< eff.warn - 60): climbs smoothly without collapsing on shunt jitter.
    let o1 = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        3978,
        1376,
        43,
        false,
        true,
        5000,
        5000,
        3000,
        1000,
        1500,
        1500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o1.target_current, 2500);
    assert!(o1.should_write);

    // Within 1000ms PPS raise interval (at 3500ms) with minor ibat downward jitter: holds 2500mA with no write.
    g.update(3978, 1340, 3500);
    let o_jit = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        3978,
        1340,
        43,
        false,
        true,
        5000,
        5000,
        3500,
        500,
        2500,
        2500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_jit.target_current, 2500);
    assert!(!o_jit.should_write);

    // After 1000ms interval expires (at 4200ms): raises cleanly to 3500mA even while screen-on ibat lags.
    g.update(4015, 1850, 4200);
    let o_next = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        4015,
        1850,
        44,
        false,
        true,
        5000,
        5000,
        4200,
        700,
        2500,
        2500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_next.target_current, 3500);
    assert!(o_next.should_write);

    // Thermal ceiling drop MUST immediately clamp and write (unconditional MinArbiter).
    g.update(4026, 1950, 4700);
    let o_th = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        4026,
        1950,
        44,
        false,
        true,
        5000,
        2200,
        4700,
        500,
        3500,
        3500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_th.target_current, 2200);
    assert!(o_th.should_write);
    assert_eq!(o_th.win_voter, VoteSource::Thermal);
}

#[test]
fn test_pps_high_soc_slow_mode_and_warn_safety_regression() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8);

    // ENGAGE freshness policy: low-V/low-SOC positive current keeps freshness; high-V/high-SOC/0mA clears.
    assert!(!should_conservative_engage(&eff, 3978, 1376, 43, false));
    assert!(should_conservative_engage(&eff, 4224, 0, 80, false));
    assert!(should_conservative_engage(&eff, 4340, 1500, 50, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 75, false));
    assert!(should_conservative_engage(&eff, 4100, 1500, 40, true));

    //    - Screen-off entering WARN_ZONE (4498mV) trims excess target tightly to ibat+250 (2950mA).
    let mut g = GaugeTracker::default();
    g.update(4490, 2700, 1000);
    g.update(4498, 2700, 2000);
    let mut cv = VoltageCvVoter::default();
    let o_warn = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        4498,
        2700,
        70,
        false,
        true,
        5000,
        5000,
        2000,
        1000,
        3200,
        3200,
        PidStepContext::default(),
    );
    assert_eq!(o_warn.target_current, 2950);
    assert!(o_warn.should_write);

    // Slow-mode (5s gauge): caps upward step gently (<= HIGH_R_COARSE_CAP_MA=150mA) and honors tight lead.
    g.slow_mode = true;
    let o_slow = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        8,
        2,
        4100,
        2000,
        45,
        false,
        true,
        5000,
        5000,
        4000,
        1000,
        2100,
        2100,
        PidStepContext::default(),
    );
    assert!(
        o_slow.target_current > 2100 && o_slow.target_current <= 2100 + HIGH_R_COARSE_CAP_MA,
        "slow_mode must cap PPS upward step <= 150mA, got {}",
        o_slow.target_current
    );
}

#[test]
fn test_v_high_gate_and_ir_drop_collapse_guard() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // Case 1 (GT7 Pro #1): Steady at 4554mV (>= warn), then transient 5V sag + 0mA drop.
    let mut g = GaugeTracker::default();
    g.update(4554, 2766, 1000);
    g.update(4554, 2780, 2000);
    let mut cv = VoltageCvVoter::default();
    let o0 = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4554,
        2780,
        57,
        false,
        true,
        10909,
        10909,
        2000,
        200,
        2955,
        2955,
        PidStepContext::default(),
    );
    assert!(!cv.calm_active(2000));
    assert_eq!(o0.target_current, 2955);

    // VBUS drops to 5173mV (v_high_ok=false), vbat=4242, ibat=0: MUST NOT raise and arms bounded 4.0s calm.
    g.update(4242, 0, 2200);
    assert_eq!(g.dv_mv, -312);
    assert_eq!(g.di_ma, -2780);
    let o1 = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4242,
        0,
        57,
        false,
        false,
        10909,
        10909,
        2200,
        200,
        2955,
        2955,
        PidStepContext::default(),
    );
    assert_eq!(o1.adjust, 0);
    assert_eq!(o1.target_current, 2955);
    assert!(cv.calm_active(2200));

    // Within 4.0s calm window after VBUS returns (3200ms < 6200ms): holds safely without jumping +500mA.
    g.update(4157, 296, 3200);
    let o2 = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4157,
        296,
        57,
        false,
        true,
        10909,
        10909,
        3200,
        1000,
        2955,
        2955,
        PidStepContext::default(),
    );
    assert_eq!(o2.adjust, 0);
    assert_eq!(o2.target_current, 2955);

    // After 4.0s bounded calm expires (6500ms >= 6200ms): calm clears automatically & upward regulation resumes!
    g.update(4285, 2800, 6500);
    let o3 = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4285,
        2800,
        57,
        false,
        true,
        10909,
        10909,
        6500,
        1000,
        2955,
        2955,
        PidStepContext::default(),
    );
    assert!(!cv.calm_active(6500));
    assert!(o3.target_current > 2955, "must recover automatically once 4.0s calm expires");

    // Case 2 (OP13 / GT7 Pro #2): High-VBUS screen-off IR collapse (4544 -> 4395, 2661 -> 1709) arms bounded calm.
    let mut g2 = GaugeTracker::default();
    g2.update(4544, 2661, 1000);
    let mut cv2 = VoltageCvVoter::default();
    g2.update(4395, 1709, 1400);
    let r1 = cv2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        15,
        2,
        4395,
        1709,
        70,
        false,
        true,
        9100,
        9100,
        1400,
        200,
        2833,
        2833,
        PidStepContext::default(),
    );
    assert!(cv2.calm_active(1400));
    assert_eq!(r1.target_current, 2833, "must hold during post-drop calm, NOT jump +500mA");
}

#[test]
fn test_timer_reset_clears_ir_drop_and_resyncs_gauge() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    let mut g = GaugeTracker {
        engage_ms: 1000,
        ..GaugeTracker::default()
    };
    g.update(4505, 9000, 10_000);
    g.update(4450, 7200, 11_000);
    assert!(g.seen_fresh);
    assert!(!g.slow_mode);

    let mut cv = VoltageCvVoter::default();
    cv.record_protection_cut(BusMa(6500), true, 11_000);
    assert!(cv.calm_active(11_000));

    // 6s later, TIMER_RESET finishes at vbat=4005mV, ibat=0mA (re-negotiated to 8.16V).
    let now_end = 17_000;
    g.resync_baseline(4005, 0, now_end);
    cv.reset_after_timer_reset(&eff, CellMv(4005), now_end);

    assert!(g.seen_fresh);
    assert!(!g.stale);
    assert!(!g.slow_mode);
    assert!(!cv.calm_active(now_end));
    assert_eq!(cv.ov_soft_cap, None);
    assert_eq!(cv.last_error, eff.setpoint - 4005);

    // Next loop tick (1s later): vbat climbs 4005 -> 4042, ibat 0 -> 1279.
    g.update(4042, 1279, now_end + 1000);
    assert!(!g.slow_mode);
    let out = cv.t_step_ctx(
        &cfg,
        &eff,
        &g,
        15,
        2,
        4042,
        1279,
        54,
        false,
        true,
        9100,
        9100,
        now_end + 1000,
        1000,
        6500,
        -1,
        PidStepContext::default(),
    );
    assert!(!cv.calm_active(now_end + 1000));
    assert_eq!(out.adjust, 1);
    assert_eq!(out.target_current, 7000); // full +500mA coarse ramp intact
    assert!(out.should_write);
}

#[test]
fn test_1s_ibat_to_ibus_scaling_and_guardrails() {
    // 1S high-V 2:1 CP halves cell current; 1S low-V 5V buck and all 2S keep 1:1.
    assert_eq!(ibat_to_ibus_ma(14600, 1, true), 7300);
    assert_eq!(ibat_to_ibus_ma(2100, 1, false), 2100);
    assert_eq!(ibat_to_ibus_ma(9100, 2, true), 9100);
    assert_eq!(ibat_to_ibus_ma(2100, 2, false), 2100);
    assert_eq!(ibat_to_ibus_ma(-900, 1, true), -450);
    assert_eq!(ibat_to_ibus_ma(-500, 1, true), -250);

    // 1S PPS screen-off near-warn trims excess target using IBUS-scaled current (6000mA cell = 3000mA IBUS -> 3300mA).
    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8);
    let mut g_pps = GaugeTracker::default();
    g_pps.update_sample(CellMv(4490), CellMa(6000), CellSeries::S1, true, 1000);
    g_pps.update_sample(CellMv(4498), CellMa(6000), CellSeries::S1, true, 2000);
    let ibus = ibat_to_ibus_ma(6000, 1, true);
    assert_eq!(ibus, 3000);
    let mut cv_pps = VoltageCvVoter::default();
    let out_1s = cv_pps.t_step_ctx(
        &cfg,
        &eff_pps,
        &g_pps,
        8,
        1,
        4498,
        ibus,
        70,
        false,
        true,
        5000,
        5000,
        2000,
        1000,
        4000,
        4000,
        PidStepContext::default(),
    );
    assert_eq!(out_1s.target_current, 3250);

    // 1S UFCS IR-drop calm threshold scales with 2:1 CP:
    // -500mA cell drop (-250mA IBUS) does NOT arm calm; -900mA cell drop (-450mA IBUS) DOES arm bounded calm.
    let eff_ufcs = compute_eff_thresholds(&cfg, 15);
    let mut g1 = GaugeTracker::default();
    g1.update_sample(CellMv(4540), CellMa(14000), CellSeries::S1, true, 1000);
    g1.update_sample(CellMv(4470), CellMa(13500), CellSeries::S1, true, 2000); // dv=-70, di_ibus=-250 (> -400)
    let mut cv1 = VoltageCvVoter::default();
    let _ = cv1.t_step_ctx(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4470,
        ibat_to_ibus_ma(13500, 1, true),
        65,
        false,
        true,
        7300,
        7300,
        2000,
        1000,
        7000,
        7000,
        PidStepContext::default(),
    );
    assert!(!cv1.calm_active(2000));

    g1.update_sample(CellMv(4540), CellMa(14000), CellSeries::S1, true, 3000);
    g1.update_sample(CellMv(4450), CellMa(13100), CellSeries::S1, true, 4000); // dv=-90, di_ibus=-450 (<= -400)
    let r_1s = cv1.t_step_ctx(
        &cfg,
        &eff_ufcs,
        &g1,
        15,
        1,
        4450,
        ibat_to_ibus_ma(13100, 1, true),
        65,
        false,
        true,
        7300,
        7300,
        4000,
        1000,
        7000,
        7000,
        PidStepContext::default(),
    );
    assert!(cv1.calm_active(4000));
    assert_eq!(r_1s.target_current, 7000);
}

#[test]
fn test_phase3_two_stage_arbiter_priority_and_op13_differential_replay() {
    // 1. Unconditional MinArbiter tie-break priority (zero privilege bypasses):
    //    KernelSafety > Failsafe > CpHeadroom > Cap > TfgProtect > Thermal > OverVoltCut > VoltageCv
    let base_req = |votes: MinVotes, wants_write: bool, force_write: bool, last_written: i64| {
        ArbiterReq {
            votes,
            adjust: 1,
            wants_write,
            force_write,
            last_written: BusMa(last_written),
        }
    };

    let d_ks = MinArbiter::arbitrate(base_req(
        MinVotes {
            kernel_safety: Some(BusMa(5000)),
            failsafe: Some(BusMa(5000)),
            cp_headroom: Some(BusMa(5000)),
            tfg_protect: Some(BusMa(5000)),
            thermal: Some(BusMa(5000)),
            overvolt_cut: Some(BusMa(5000)),
            voltage_cv: Some(BusMa(5000)),
            cap: Some(BusMa(5000)),
        },
        true,
        false,
        4500,
    ));
    assert_eq!(
        (d_ks.target, d_ks.win_voter, d_ks.should_write),
        (BusMa(5000), VoteSource::KernelSafety, true)
    );

    let d_fs = MinArbiter::arbitrate(base_req(
        MinVotes {
            failsafe: Some(BusMa(5000)),
            cp_headroom: Some(BusMa(5000)),
            cap: Some(BusMa(5000)),
            ..MinVotes::default()
        },
        true,
        true,
        4500,
    ));
    assert_eq!(d_fs.win_voter, VoteSource::Failsafe);

    let d_cp = MinArbiter::arbitrate(base_req(
        MinVotes {
            cp_headroom: Some(BusMa(5000)),
            cap: Some(BusMa(5000)),
            thermal: Some(BusMa(5000)),
            ..MinVotes::default()
        },
        true,
        true,
        4500,
    ));
    assert_eq!(d_cp.win_voter, VoteSource::CpHeadroom);

    // Non-derating thermal resting at cap attributes cleanly to Cap (never false Thermal)
    let d_cap = MinArbiter::arbitrate(base_req(
        MinVotes {
            cap: Some(BusMa(5000)),
            thermal: Some(BusMa(5000)),
            voltage_cv: Some(BusMa(5000)),
            ..MinVotes::default()
        },
        true,
        false,
        4500,
    ));
    assert_eq!(d_cap.win_voter, VoteSource::Cap);

    // Active thermal derate (< cap) unconditionally wins over VoltageCv/OverVoltCut
    let d_th = MinArbiter::arbitrate(base_req(
        MinVotes {
            cap: Some(BusMa(6000)),
            thermal: Some(BusMa(5000)),
            voltage_cv: Some(BusMa(5000)),
            ..MinVotes::default()
        },
        true,
        false,
        4500,
    ));
    assert_eq!(d_th.win_voter, VoteSource::Thermal);

    // OverVoltCut wins over higher cap/thermal, while lower thermal wins unconditionally
    let d_ov = MinArbiter::arbitrate(base_req(
        MinVotes {
            cap: Some(BusMa(5000)),
            thermal: Some(BusMa(5000)),
            overvolt_cut: Some(BusMa(4200)),
            ..MinVotes::default()
        },
        true,
        true,
        4500,
    ));
    assert_eq!((d_ov.target, d_ov.win_voter), (BusMa(4200), VoteSource::OverVoltCut));

    let d_hold_ok = MinArbiter::arbitrate(base_req(
        MinVotes {
            cap: Some(BusMa(5000)),
            thermal: Some(BusMa(5000)),
            voltage_cv: Some(BusMa(2376)),
            ..MinVotes::default()
        },
        true,
        false,
        2376,
    ));
    assert_eq!((d_hold_ok.target, d_hold_ok.should_write), (BusMa(2376), false));
    let d_hold_th = MinArbiter::arbitrate(base_req(
        MinVotes {
            cap: Some(BusMa(5000)),
            thermal: Some(BusMa(2200)),
            voltage_cv: Some(BusMa(2376)),
            ..MinVotes::default()
        },
        true,
        false,
        2376,
    ));
    assert_eq!(
        (d_hold_th.target, d_hold_th.should_write, d_hold_th.win_voter),
        (BusMa(2200), true, VoteSource::Thermal)
    );

    // 2. Behavioral trajectory checks for continuous physics VoltageCvVoter + unconditional MinArbiter
    //    across 100W UFCS, 55W PPS, and 33W UFCS sequences.
    let cfg = Config::default();

    // Replay A: 100W UFCS (cap=9100) ramp -> CV taper -> thermal derate
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let mut g_n = GaugeTracker::default();
    let mut newp = VoltageCvVoter::default();
    let mut tgt_n = 2100;
    let mut wr_n = 2100;
    g_n.update_sample(CellMv(4020), CellMa(1800), CellSeries::S2, true, 1000);
    let frames_100w: &[(i64, i64, i64, i64)] = &[
        (4060, 2100, 30, 9100),
        (4110, 2800, 31, 9100),
        (4190, 4200, 33, 9100),
        (4310, 6200, 40, 9100),
        (4562, 6500, 86, 9100),
        (4550, 5200, 88, 3500),
    ];
    for (i, &(vbat, ibat, soc, ceil)) in frames_100w.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_n.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let out = newp.t_step_ctx(
            &cfg,
            &eff15,
            &g_n,
            15,
            2,
            vbat,
            ibat,
            soc,
            false,
            true,
            9100,
            ceil,
            ts,
            1000,
            tgt_n,
            wr_n,
            PidStepContext::default(),
        );
        match i.cmp(&4) {
            std::cmp::Ordering::Less => {
                assert!(out.target_current > tgt_n, "100W UFCS CC must climb at tick {}", i);
            }
            std::cmp::Ordering::Equal => {
                assert_eq!(out.adjust, -1, "100W UFCS over-setpoint must taper down");
            }
            std::cmp::Ordering::Greater => {
                assert_eq!(out.target_current, 3500, "thermal ceiling must clamp immediately");
                assert_eq!(out.win_voter, VoteSource::Thermal);
            }
        }
        tgt_n = out.target_current;
        if out.should_write {
            wr_n = out.target_current;
        }
    }

    // Replay B: 55W PPS (cap=5000) screen-on CC ramp -> warn trim -> predictive stop brake -> thermal drop
    let eff8 = compute_eff_thresholds(&cfg, 8);
    let mut g_p = GaugeTracker::default();
    let mut cv_p = VoltageCvVoter::default();
    g_p.update_sample(CellMv(3925), CellMa(171), CellSeries::S2, true, 1000);
    g_p.update_sample(CellMv(3978), CellMa(1376), CellSeries::S2, true, 2000);
    let o_cc = cv_p.t_step_ctx(
        &cfg, &eff8, &g_p, 8, 2, 3978, 1376, 43, false, true, 5000, 5000, 2000, 1000, 1500, 1500,
        PidStepContext { led_on: true, cool_mode: false, kernel_safety: None },
    );
    assert_eq!(o_cc.target_current, 2500);
    g_p.update_sample(CellMv(4498), CellMa(2700), CellSeries::S2, true, 4000);
    let o_w = cv_p.t_step_ctx(
        &cfg, &eff8, &g_p, 8, 2, 4498, 2700, 70, false, true, 5000, 5000, 4000, 1000, 3500, 3500,
        PidStepContext::default(),
    );
    assert_eq!(o_w.target_current, 2950);
    g_p.update_sample(CellMv(4548), CellMa(3200), CellSeries::S2, true, 5000);
    let o_pb = cv_p.t_step_ctx(
        &cfg, &eff8, &g_p, 8, 2, 4548, 3200, 80, false, true, 5000, 5000, 5000, 1000, 3000, 3000,
        PidStepContext::default(),
    );
    assert!(o_pb.target_current <= 2950 && o_pb.adjust == -1);
    g_p.update_sample(CellMv(4540), CellMa(2900), CellSeries::S2, true, 6000);
    let o_th = cv_p.t_step_ctx(
        &cfg, &eff8, &g_p, 8, 2, 4540, 2900, 82, false, true, 5000, 2400, 6000, 1000, o_pb.target_current, o_pb.target_current,
        PidStepContext::default(),
    );
    assert_eq!(o_th.target_current, 2400);
    assert_eq!(o_th.win_voter, VoteSource::Thermal);

    // Replay C: 33W UFCS (cap=3000) 2-tick coarse ramp -> steady cap
    let mut g_33 = GaugeTracker::default();
    let mut cv_33 = VoltageCvVoter::default();
    g_33.update_sample(CellMv(3901), CellMa(0), CellSeries::S2, true, 1000);
    let mut t33 = 2476;
    let mut w33 = 2476;
    for (i, &(vbat, ibat)) in [(4079, 2476), (4082, 2600), (4120, 2980)].iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g_33.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        let out = cv_33.t_step_ctx(
            &cfg, &eff15, &g_33, 15, 2, vbat, ibat, 47, false, true, 3000, 3000, ts, 1000, t33, w33,
            PidStepContext::default(),
        );
        t33 = out.target_current;
        if out.should_write {
            w33 = out.target_current;
        }
    }
    assert_eq!(t33, 3000);
}

#[test]
fn test_phase3_warm_stat_15col_and_unified_temp_bounds_mt6993() {
    // 1. Parse 15-col extended warm_stat & legacy 11-col warm_stat
    let ws15 = parse_warm_stat("1 1 1 440 1 1 1 440 50 2 0 495 500 495 500").unwrap();
    assert_eq!(ws15.u_tgt, Temp01C(495));
    assert_eq!(ws15.u_hi, Temp01C(500));
    assert_eq!(ws15.p_tgt, Temp01C(495));
    assert_eq!(ws15.p_hi, Temp01C(500));
    assert_eq!(ws15.captured_target_temp(Some(15)), Some(Temp01C(495)));
    assert_eq!(ws15.captured_target_temp(Some(8)), Some(Temp01C(495)));

    let ws11 = parse_warm_stat("1 1 1 440 1 0 0 0 20 2 0").unwrap();
    assert_eq!(ws11.u_tgt, Temp01C(0));
    assert_eq!(ws11.captured_target_temp(Some(15)), None);
    assert!(parse_warm_stat("short 1 2").is_none());

    // 2. MT6993 (PLG110, OVER_HIGH=500) eliminates 49.5-50.0C conflict band even if raw cfg=500
    let (base, env) = make_temp_env("mt6993_temp");
    configure_mock_hw(&env, PLG110_HW);
    let pol_plg = DevicePolicy::resolve(&env, 0);
    let cfg_high = Config {
        engage_max_temp: 500,
        engage_resume_temp: 490,
        full_hook_max_temp: 500,
        ..Config::default()
    };

    let tb_no_ws = effective_temp_bounds(&cfg_high, &pol_plg, None);
    assert_eq!(tb_no_ws.engage_max, Temp01C(495));
    assert_eq!(tb_no_ws.full_hook_max, Temp01C(495));
    assert_eq!(tb_no_ws.engage_resume, Temp01C(485)); // clamped to engage_max - 10

    let tb_15 = effective_temp_bounds_for_proto(&cfg_high, &pol_plg, Some(&ws15), Some(15));
    assert_eq!(tb_15.engage_max, Temp01C(495));
    assert_eq!(tb_15.full_hook_max, Temp01C(495));

    // 3. Unknown device (unified policy default=495) honors kernel-captured warm_stat target=495
    let _ = fs::remove_file(env.device_model_cache_file());
    fs::write(env.device_model_cache_file(), "UNKNOWN_MTK\n").unwrap();
    let pol_unk = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_unk.default_engage_max_temp_01c(), Temp01C(495));
    let tb_unk_from_ko = effective_temp_bounds(&cfg_high, &pol_unk, Some(&ws15));
    assert_eq!(tb_unk_from_ko.engage_max, Temp01C(495));

    // 4. WebUI status uses unified effective_temp_bounds: at batt_temp=495, HT_HOLD=1
    fs::write(
        env.cvchg_param_dir.join("warm_stat"),
        "1 1 1 440 1 1 1 440 50 2 0 495 500 495 500\n",
    )
    .unwrap();
    fs::write(
        &env.content_file,
        ",495,480,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4550,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("HT_HOLD=1\n"), "expected HT_HOLD=1 at 49.5C on warm_stat target=495");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_low_fv_ladder_hook_and_single_proto_caps() {
    let (base, env) = make_temp_env("low_fv_ladder");

    // Low-FV 4470mV device (PJD110): PPS setpoint=4460 > clamp=4450 -> MUST enable ladder_hook!
    configure_mock_hw(&env, PJD110_HW);
    let pol_op12 = DevicePolicy::resolve(&env, 0);
    let cfg_op12 = Config::default_for(&pol_op12);
    let eff_pps = compute_eff_thresholds_full(&cfg_op12, 8, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_pps.setpoint, 4460);
    assert!(need_ladder_hook(eff_pps.setpoint_mv(), &pol_op12, 8));
    let eff_ufcs = compute_eff_thresholds_full(&cfg_op12, 15, true, pol_op12.pps_no_ladder_clamp.0);
    assert_eq!(eff_ufcs.setpoint, 4470);
    assert!(need_ladder_hook(eff_ufcs.setpoint_mv(), &pol_op12, 15));

    // High-clamp device (PMB110, pps_clamp=4550): PPS 4550 needs NO ladder_hook, UFCS 4560 DOES.
    configure_mock_hw(&env, PMB110_HW);
    let pol_pmb = DevicePolicy::resolve(&env, 0);
    assert!(!need_ladder_hook(CellMv(4550), &pol_pmb, 8));
    assert!(need_ladder_hook(CellMv(4560), &pol_pmb, 15));

    // Single-protocol trimmed caps
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let caps = PlatformCaps::probe(&env);
    assert!(caps.is_supported());
    assert!(caps.supports_proto(15));
    assert!(!caps.supports_proto(8));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_timer_reset_relative_thresholds_and_anti_glitch_peak() {
    // 1. Floor & peak-drop scaling
    assert_eq!(timer_reset_floor(BusMa(10909)), BusMa(5800)); // 120W GT7 Pro
    assert_eq!(timer_reset_floor(BusMa(9100)), BusMa(5005));  // 100W
    assert_eq!(timer_reset_floor(BusMa(7300)), BusMa(4500));  // 80W
    assert_eq!(timer_reset_floor(BusMa(3000)), BusMa(4500));  // 33W blocked
    assert_eq!(timer_reset_peak_drop_req(BusMa(9100)), 1092);
    assert_eq!(timer_reset_peak_drop_req(BusMa(10500)), 1200);
    assert_eq!(timer_reset_peak_drop_req(BusMa(7000)), 900);

    // 2. GT7 Pro 120W (cap=10909, peak=9100, target=10909): previously deadlocked by peak >= target - 800!
    assert!(eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(7800), // drop=1300 >= 1092, tgt-cur=3109 >= 1000
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(10909),
        BusMa(10909),
        BusMa(10909),
        BusMa(9100),
        BusMa(8100), // drop=1000 < 1092 -> no trigger
    ));

    // 3. 80W UFCS triggers cleanly when adapter throttles from 7000 -> 5800
    assert!(eval_timer_reset_throttle(
        BusMa(7300),
        BusMa(7300),
        BusMa(7300),
        BusMa(7000),
        BusMa(5800),
    ));

    // 4. 33W and 44W adapters NEVER trigger Timer Reset
    assert!(!eval_timer_reset_throttle(
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(3000),
        BusMa(1800),
    ));
    assert!(!eval_timer_reset_throttle(
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(4000),
        BusMa(2500),
    ));

    // 5. Time-window sustained peak tracker rejects 1-tick spikes and <20s bursts
    let mut pt = SustainedPeakTracker::default();
    assert_eq!(pt.observe(BusMa(7000), 0), BusMa(0));
    assert_eq!(pt.observe(BusMa(12_000), 1000), BusMa(0)); // 1-tick glitch does NOT pollute peak!
    for s in 2..=19u64 {
        assert_eq!(pt.observe(BusMa(7100), s * 1000), BusMa(0));
    }
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS), BusMa(7000));
    assert_eq!(pt.observe(BusMa(7100), SUSTAINED_PEAK_WINDOW_MS + 1000), BusMa(7100));
    // 15s burst at 10800mA followed by 8900mA plateau must NOT latch 10800mA!
    let base_t = 30_000u64;
    for s in 0..15u64 {
        pt.observe(BusMa(10_800), base_t + s * 1000);
    }
    for s in 15..=40u64 {
        pt.observe(BusMa(8900), base_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8900), "15s burst must not pollute sustained peak");
    // Genuine 20s sustained plateau at 9100mA DOES update peak to 9100mA
    let plat_t = 80_000u64;
    for s in 0..=20u64 {
        pt.observe(BusMa(9100), plat_t + s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(9100));

    // 6. Post-TIMER_RESET target re-clamp prevents tick-1 surge back to pre-pulse high current
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(0), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(2000)
    );
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(4200), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(4700)
    );
}

#[test]
fn test_phase3_kernel_safety_vote_parser_and_adapter_imax_en1() {
    // Real kernel tab format + summary + DEBUG_FORCE_CLIENT + ADAPTER_IMAX + non-safety voters
    let status_norm = "\
UFCS_CURR: DEBUG_FORCE_CLIENT:\t\t\ten=1 v=9100\n\
UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n\
UFCS_CURR: COOL_DOWN_VOTER:\t\t\ten=1 v=3000\n\
UFCS_CURR: SKIN_VOTER:\t\t\ten=1 v=2500\n\
UFCS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=0 v=1000\n\
UFCS_CURR: effective=DEBUG_FORCE_CLIENT type=MIN v=9100\n";
    let r0 = parse_kernel_safety_votes(status_norm);
    assert_eq!(r0.vote, None);
    assert_eq!(r0.malformed_lines, 0);

    // Active OEM hardware safety voters: lowest positive wins; SUB_BTB matched; en=1 v=0 is hard_stop
    let status_active = "\
UFCS_CURR: CABLE_MAX_VOTER:\t\t\ten=1 v=5000\n\
UFCS_CURR: SUB_BTB_TEMP_VOTER: en=1, v=3200\n\
UFCS_CURR: USBTEMP_VOTER:\t\t\ten=0 v=0\n\
UFCS_CURR: effective=SUB_BTB_TEMP_VOTER type=MIN v=3200\n";
    let r1 = parse_kernel_safety_votes(status_active);
    let v1 = r1.vote.as_ref().unwrap();
    assert_eq!(v1.voter, "SUB_BTB_TEMP_VOTER");
    assert_eq!(v1.limit, BusMa(3200));
    assert!(!v1.hard_stop);

    let status_stop = "\
PPS_CURR: VERITY_VOTER:\t\t\ten=1 v=4000\n\
PPS_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=1 v=0\n";
    let r2 = parse_kernel_safety_votes(status_stop);
    let v2 = r2.vote.as_ref().unwrap();
    assert_eq!(v2.voter, "BTB_TEMP_OVER_VOTER");
    assert_eq!(v2.limit, BusMa(0));
    assert!(v2.hard_stop);

    // Malformed lines fail-open (count malformed, never freeze charging)
    let r_bad = parse_kernel_safety_votes("GARBAGE LINE\nUFCS_CURR: BTB_TEMP_OVER_VOTER: en=2 v=abc\n");
    assert_eq!(r_bad.vote, None);
    assert_eq!(r_bad.malformed_lines, 2);

    // Active tracker deduplicates identical observations & logs KERNEL_SAFETY_ACTIVE
    let mut tracker = KernelSafetyShadowTracker::default();
    let l1 = tracker.observe(15, &r1, BusMa(8000));
    assert_eq!(l1.len(), 1);
    assert!(l1[0].contains("KERNEL_SAFETY_ACTIVE") && l1[0].contains("SUB_BTB_TEMP_VOTER"));
    assert!(tracker.observe(15, &r1, BusMa(7500)).is_empty());
    let l_clr = tracker.observe(15, &r0, BusMa(7500));
    assert_eq!(l_clr.len(), 1);
    assert!(l_clr[0].contains("cleared"));

    // Promoted Stage B integration: active KernelSafety vote caps PID output & enforces hard_stop=0
    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let mut g_ks = GaugeTracker::default();
    g_ks.update_sample(CellMv(4000), CellMa(3000), CellSeries::S2, true, 1000);
    g_ks.update_sample(CellMv(4050), CellMa(5000), CellSeries::S2, true, 2000);
    let mut cv_ks = VoltageCvVoter::default();
    let out_cap = cv_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        5000,
        50,
        false,
        true,
        9100,
        9100,
        2000,
        1000,
        5000,
        5000,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(3200)),
        },
    );
    assert_eq!(out_cap.target_current, 3200);
    assert!(out_cap.should_write);
    assert_eq!(out_cap.win_voter, VoteSource::KernelSafety);

    let out_stop = cv_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        3200,
        50,
        false,
        true,
        9100,
        9100,
        3000,
        1000,
        3200,
        3200,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(0)),
        },
    );
    assert_eq!(out_stop.target_current, 0);
    assert!(out_stop.should_write);
    assert_eq!(out_stop.win_voter, VoteSource::KernelSafety);

    // Normal high CABLE_MAX_VOTER=12000mA never interferes with 9100mA CAP
    let out_cable = cv_ks.t_step_ctx(
        &cfg,
        &eff15,
        &g_ks,
        15,
        2,
        4050,
        8800,
        50,
        false,
        true,
        9100,
        9100,
        4000,
        1000,
        8800,
        8800,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: Some(BusMa(12000)),
        },
    );
    assert_eq!(out_cable.target_current, 9100);
    assert_eq!(out_cable.win_voter, VoteSource::Cap);

    // read_ufcs_cap_voters & read_proto_status_votes enforce en=1 && v>0 check in one snapshot read
    let (base, env) = make_temp_env("imax_en1");
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=0 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=0 v=4100\n",
    )
    .unwrap();
    assert_eq!(read_ufcs_cap_voters(&env), (0, 0));
    let v0 = crate::control::read_proto_status_votes(&env, 15);
    assert_eq!((v0.adapter_imax, v0.ufcs_base_max), (0, 0));
    assert!(v0.kernel_safety.vote.is_none());
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n\
         UFCS_CURR: CABLE_MAX_VOTER:\t\t\ten=1 v=10000\n",
    )
    .unwrap();
    assert_eq!(read_ufcs_cap_voters(&env), (9100, 4100));
    let v1 = crate::control::read_proto_status_votes(&env, 15);
    assert_eq!((v1.adapter_imax, v1.ufcs_base_max), (9100, 4100));
    assert_eq!(
        v1.kernel_safety.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("CABLE_MAX_VOTER", BusMa(10_000)))
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_phase3_cv_deadband_soft_ratchet_dual_term_and_1s_di_ibus() {
    // 1. Quantization-aware CV steady-state deadband suppresses upward raise near setpoint
    let cfg = Config {
        stop_zone: 4558,
        ..Config::default()
    };
    let eff = compute_eff_thresholds(&cfg, 15);
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4550), CellMa(3000), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4556), CellMa(3000), CellSeries::S2, true, 2000);
    let mut cv = VoltageCvVoter::default();
    let out_db = cv.t_step_ctx(
        &cfg, &eff, &g, 15, 2, 4556, 3000, 70, false, true, 9100, 9100, 2000, 1000, 3000, 3000,
        PidStepContext::default(),
    );
    assert_eq!(out_db.adjust, 0);
    assert_eq!(out_db.target_current, 3000);
    assert!(!out_db.should_write);

    // Above setpoint still steps down normally
    g.update_sample(CellMv(4562), CellMa(3000), CellSeries::S2, true, 3000);
    let out_dn = cv.t_step_ctx(
        &cfg, &eff, &g, 15, 2, 4562, 3000, 70, false, true, 9100, 9100, 3000, 1000, 3000, 3000,
        PidStepContext::default(),
    );
    assert_eq!(out_dn.adjust, -1);
    assert!(out_dn.target_current < 3000);

    // 2. Post-cut recovering ov_soft_cap: holds during calm, then lifts smoothly once calm expires
    let cfg_std = Config::default();
    let eff_std = compute_eff_thresholds(&cfg_std, 15);
    let mut cv_r = VoltageCvVoter::default();
    cv_r.record_protection_cut(BusMa(4500), false, 1000);
    assert_eq!(cv_r.ov_soft_cap, Some(BusMa(4500)));
    let mut gr = GaugeTracker::default();
    gr.update_sample(CellMv(4440), CellMa(4200), CellSeries::S2, true, 1000);
    // Inside 4.5s calm window (2000ms < 5500ms): cap stays at 4500
    gr.update_sample(CellMv(4450), CellMa(4250), CellSeries::S2, true, 2000);
    let r1 = cv_r.t_step_ctx(
        &cfg_std, &eff_std, &gr, 15, 2, 4450, 4250, 50, false, true, 9100, 9100, 2000, 1000, 4480, 4480,
        PidStepContext::default(),
    );
    assert!(r1.target_current <= 4500);
    // After 4.5s calm expires (6000ms >= 5500ms): ov_soft_cap smoothly lifts above 4500mA
    gr.update_sample(CellMv(4455), CellMa(4300), CellSeries::S2, true, 6000);
    let _ = cv_r.t_step_ctx(
        &cfg_std, &eff_std, &gr, 15, 2, 4455, 4300, 50, false, true, 9100, 9100, 6000, 1000, r1.target_current, r1.target_current,
        PidStepContext::default(),
    );
    assert!(
        cv_r.ov_soft_cap.is_none() || cv_r.ov_soft_cap.unwrap().0 > 4500,
        "ov_soft_cap must lift smoothly after calm expires: {:?}",
        cv_r.ov_soft_cap
    );

    // 3. Dual-condition full-charge termination (Scheme A unified ibat_ibus + 30s CV tail fallback)
    let mut ft = FullTermTracker::default();
    // 1S cell 2600mA -> ibat_ibus=1300 > 1100 -> no primary cutoff
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1300), sample_seq: 1, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 1000 }),
        FullTermOutcome::None
    );
    // 1S cell 2000mA -> ibat_ibus=1000 <= 1100 -> Primary after 3 fresh/spaced ticks
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), sample_seq: 2, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 2000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), sample_seq: 3, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 3000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 100, discharging: false, vbat: CellMv(4555), ibat_ibus: BusMa(1000), sample_seq: 4, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 4000 }), FullTermOutcome::Primary);

    // Tail fallback at SOC=98, cv_only=true, vbat >= setpoint - 15, ibat_ibus <= 350 for 30s
    ft = FullTermTracker::default();
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 98, discharging: false, vbat: CellMv(4545), ibat_ibus: BusMa(340), sample_seq: 1, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 10_000 }), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 98, discharging: false, vbat: CellMv(4548), ibat_ibus: BusMa(320), sample_seq: 2, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 39_000 }), FullTermOutcome::None);
    assert_eq!(
        ft.step(&cfg_std, &eff_std, FullTermSample { in_cv_zone: true, ui_soc: 98, discharging: false, vbat: CellMv(4550), ibat_ibus: BusMa(310), sample_seq: 3, tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA, now_ms: 40_000 }),
        FullTermOutcome::TailFallback { duration_ms: 30_000 }
    );

    // 4. 1S GaugeTracker cross-regime 5V <-> 11V transition produces exact di_ibus=0
    let mut g1s = GaugeTracker::default();
    g1s.update_sample(CellMv(4100), CellMa(2000), CellSeries::S1, false, 1000); // 5V buck: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    g1s.update_sample(CellMv(4150), CellMa(4000), CellSeries::S1, true, 2000);  // 11V 2:1 CP: ibus=2000
    assert_eq!(g1s.last_ibus, BusMa(2000));
    assert_eq!(g1s.di_ma, 2000);
    assert_eq!(g1s.di_ibus, 0);

    // 5. Relative thermal anti-windup margin
    assert_eq!(thermal_anti_windup_margin(BusMa(9100)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(5000)), 600);
    assert_eq!(thermal_anti_windup_margin(BusMa(3000)), 360);
    assert_eq!(thermal_anti_windup_margin(BusMa(2000)), 300);
}

#[test]
fn test_phase3_proto_switch_and_cell_series_hot_reload() {
    let (base, env) = make_temp_env("p3_state_trans");
    let mut ctl = Controller::new(env.clone());
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S2);

    // Engage UFCS 15 via step_tick first so ActiveSession owns gauge/pid/target cleanly
    let t0 = crate::sys::now_ms();
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: t0,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            vbat_mv: 4300,
            ibat_ma: 6000,
            wired_vbus_mv: 9_000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(6000));

    // 1. Hot-reload CELL_SERIES=0 -> CELL_SERIES=1 updates policy, eff, resets peak & resyncs gauge
    std::thread::sleep(std::time::Duration::from_millis(15));
    assert!(conf_update_keys(&env, &["CELL_SERIES=1".to_string()], false));
    ctl.reload_conf_if_changed();
    assert_eq!(ctl.engine.policy.cell_series, CellSeries::S1);
    assert_eq!(ctl.engine.policy.cell_series_source, "conf");
    assert_eq!(ctl.engine.active().unwrap().gauge.last_ibus, BusMa(3000));
    assert_eq!(ctl.engine.active().unwrap().gauge.di_ibus, 0);

    // 2. Direct PROTO_SWITCH (UFCS 15 -> PPS 8) clears UFCS_CURR, drops old ActiveSession & re-initializes PPS
    //    Drive slow_mode, integral_mvs, ov_soft_cap & calm_window purely via external TickObs (zero active_mut).
    assert!(set_disable_node(&env, "UFCS_CURR", 1));
    let t_base = crate::sys::now_ms();
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: t_base + 7_000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            vbat_mv: 4520,
            ibat_ma: 6000,
            wired_vbus_mv: 9_000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    {
        let a_pre = ctl.engine.active().unwrap();
        assert!(a_pre.gauge.slow_mode, "dt=7000ms after >6s engaged must enter slow_mode");
        assert!(a_pre.cv.integral_mvs > 0, "below-setpoint tick must accumulate integral_mvs");
    }
    let emerg_mv = ctl.engine.eff.volt_max + 2;
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: t_base + 48_000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            vbat_mv: emerg_mv,
            ibat_ma: 5000,
            wired_vbus_mv: 9_000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    {
        let a_pre = ctl.engine.active().unwrap();
        assert!(a_pre.cv.calm_active(t_base + 48_000), "EMERG tick must arm calm window");
        assert!(a_pre.cv.ov_soft_cap.is_some(), "EMERG tick must arm ov_soft_cap");
        assert!(a_pre.gauge.slow_mode);
    }
    let out_sw = ctl.engine.step_tick(&TickObs {
        now_ms: t_base + 49_000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            vbat_mv: 4320,
            ibat_ma: 2400, // 1S high-V => ibat_ibus=1200 => init=(1200+500)=1700
            wired_vbus_mv: 9000,
            ui_soc: 50,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl.apply_tick_output(out_sw);
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active"))
            .unwrap()
            .trim(),
        "0"
    );
    assert_eq!(
        fs::read_to_string(env.vot_dir.join("PPS_CURR/force_active"))
            .unwrap()
            .trim(),
        "1"
    );
    assert_eq!(ctl.engine.eff.setpoint, 4550);
    let a = ctl.engine.active().unwrap();
    assert_eq!(a.proto, FastProto::Pps);
    assert_eq!(a.cv.integral_mvs, 0);
    assert!(!a.cv.calm_active(t_base + 49_000));
    assert_eq!(a.cv.ov_soft_cap, None);
    assert!(!a.gauge.slow_mode);
    assert!(a.target.0 >= 1700);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_issue2_pps_screen_on_shunt_and_zone2_transitions() {
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 8); // OP13 PPS: sp=4550, warn=4495, stop=4530

    // 1. Issue #2 replay: OP13 55W PPS screen-on (led_on=true), vbat=4000..4350mV,
    // heavy load shunting ibat down to 49..1200mA + transient discharge spike.
    // Target MUST NOT collapse to 1200-1500mA and MUST climb smoothly to 5000mA.
    let mut g = GaugeTracker::default();
    let mut cv = VoltageCvVoter::default();
    g.update_sample(CellMv(4171), CellMa(3760), CellSeries::S2, true, 1000);
    let mut tgt = 4090;
    let mut wr = 4090;
    let issue2_ticks: &[(i64, i64, i64, bool)] = &[
        (4058, 900, 45, false),
        (4020, 49, 45, false),
        (4000, 0, 45, true), // transient discharging spike
        (4018, 197, 45, false),
        (4045, 650, 46, false),
        (4310, 480, 76, false), // vbat >= 4300 && soc >= 75: must NOT slam to 1200mA!
        (4350, 320, 78, false),
    ];
    for (i, &(vbat, ibat, soc, disch)) in issue2_ticks.iter().enumerate() {
        let ts = 2000 + (i as u64) * 1000;
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        cv.observe_dynamics(DynamicsObs {
            eff: &eff,
            gauge: &g,
            series: CellSeries::S2,
            vbat: CellMv(vbat),
            v_high_ok: true,
            discharging: disch,
            led_on: true,
            now_ms: ts,
        });
        let out = cv.t_step_ctx_raw(
            &cfg,
            &eff,
            &g,
            8,
            2,
            vbat,
            ibat,
            soc,
            disch,
            true,
            5000,
            5000,
            ts,
            1000,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 4090,
            "Issue #2 regression: target dropped to {} at tick {}",
            out.target_current,
            i
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }
    assert_eq!(tgt, 5000, "screen-on 55W PPS must still ramp cleanly to 5000mA cap");

    // 2. Near-warn behavior under screen-on vs screen-off load:
    //    - Small +8mV jitter at 4450mV with screen-on holds target at 4500mA (no pullback, no further raise).
    let mut g2 = GaugeTracker::default();
    let mut cv2 = VoltageCvVoter::default();
    g2.update_sample(CellMv(4442), CellMa(1780), CellSeries::S2, true, 1000);
    g2.update_sample(CellMv(4450), CellMa(1800), CellSeries::S2, true, 2000);
    let o_z2 = cv2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4450,
        1800,
        78,
        false,
        true,
        5000,
        5000,
        2000,
        1000,
        4500,
        4500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_z2.target_current, 4500, "screen-on near-warn must freeze without pulling back to 2300mA");
    assert!(!o_z2.should_write);

    //    - Sudden screen-off load relief pushing vbat 4450 -> 4480 (+30mV): trims excess virtual target to ibat+500.
    g2.update_sample(CellMv(4480), CellMa(3100), CellSeries::S2, true, 3000);
    let o_relief = cv2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4480,
        3100,
        78,
        false,
        true,
        5000,
        5000,
        3000,
        1000,
        4500,
        4500,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_relief.target_current, 3600);
    assert!(o_relief.should_write);

    //    - Screen-off tight near-warn (4470mV >= eff.warn - 30) trims excess target to ibat+500.
    g2.update_sample(CellMv(4470), CellMa(2600), CellSeries::S2, true, 4000);
    let o_tight = cv2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4470,
        2600,
        78,
        false,
        true,
        5000,
        5000,
        4000,
        1000,
        4500,
        4500,
        PidStepContext {
            led_on: false,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_tight.target_current, 3100);

    //    - Crossing eff.warn (4498mV) trims target tightly to ibat+250 even with led_on=true (Zone 3 protection).
    g2.update_sample(CellMv(4498), CellMa(3200), CellSeries::S2, true, 5000);
    let o_z3 = cv2.t_step_ctx(
        &cfg,
        &eff,
        &g2,
        8,
        2,
        4498,
        3200,
        78,
        false,
        true,
        5000,
        5000,
        5000,
        1000,
        4500,
        4500,
        PidStepContext {
            led_on: true,
            cool_mode: false,
            kernel_safety: None,
        },
    );
    assert_eq!(o_z3.target_current, 3450);

    // 3. ThermalState anti-windup bypass when screen-on shunt depresses ibat while Thermal is limiting.
    let mut th_norm = ThermalState::default();
    let mut th_byp = ThermalState::default();
    th_norm.init = true;
    th_norm.ith_cur = 3000;
    th_norm.reset_window(450, 1000);
    th_byp.init = true;
    th_byp.ith_cur = 3000;
    th_byp.reset_window(450, 1000);
    // After 20s cooling to 42.0C (err = -30, slope < 0) with low ibat=800 (< 3000-600):
    let c_norm = th_norm.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        lock_raise: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: false,
    });
    let c_byp = th_byp.step(ThermalInput {
        temp: Temp01C(420),
        cap: BusMa(5000),
        floor: BusMa(910),
        target: Temp01C(450),
        now_ms: 21_000,
        lock_raise: false,
        discharging: false,
        v_high_ok: true,
        ibat_ibus: BusMa(800),
        bypass_anti_windup: true,
    });
    assert_eq!(c_norm.0, 3000, "screen-off anti-windup must hold ceiling when ibat << ith_cur");
    assert!(c_byp.0 > 3000, "screen-on Thermal-limited bypass must allow ceiling recovery");

    // 4. BatteryLog led_on parsing + screen-on high-SOC low-V protection via real step_tick.
    let (base, env) = make_temp_env("scheme_c_cv_led");
    let blog = read_battery_log(&env).unwrap();
    assert!(blog.led_on, "fixture led_on=1 must parse as true");

    let mut ctl = Controller::new(env.clone());
    // Engage at SOC=84 with target ramped via real ticks, then cross SOC=86 while led_on=true at 4250mV
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 84,
            vbat_mv: 4240,
            ibat_ma: 4200,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let pre_target = ctl.engine.active().unwrap().target.0;
    assert!(pre_target >= 2000);
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 86,
            vbat_mv: 4250,
            ibat_ma: 900,
            batt_temp: 350,
            led_on: true,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let a = ctl.engine.active().unwrap();
    assert!(
        a.target.0 >= pre_target,
        "screen-on high-SOC at low vbat must never slash target to ibat=900 (was {}, got {})",
        pre_target,
        a.target.0
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_scheme_c_plus_low_temp_cool_mode_and_online_high_r_replays() {
    assert_eq!(LOW_TEMP_HOLD_01C, 150);
    assert_eq!(LOW_TEMP_RESUME_01C, 170);
    assert_eq!(COOL_ENTER_01C, 210);
    assert_eq!(COOL_EXIT_01C, 250);
    assert_eq!(HIGH_R_COARSE_CAP_MA, 150);
    assert!(!update_cool_mode(false, 220));
    assert!(update_cool_mode(false, 210));
    assert!(update_cool_mode(true, 249));
    assert!(!update_cool_mode(true, 250));

    let cfg = Config::default();
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500

    // 1. WebUI phase recognizes `low_temp` state cleanly.
    let (base, env) = make_temp_env("scheme_c_low_temp");
    fs::write(env.state_file(), "PHASE=low_temp\nENGAGED=0\n").unwrap();
    let (rc, st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st.contains("BATT_TEMP="));
    let _ = fs::remove_dir_all(&base);

    // 2. Community replay A: Realme GT7 Pro 17C cool UFCS high-IR log (cvchg-run-1797560864 rows 240..243)
    //    High resistance (167 mOhm + 102 mOhm at vbat >= 4200mV, |di| >= 500mA within 15s) latches high_r_mode;
    //    cool_mode + predictive v_pred prevents +500mA jump at 4492mV (+95mV) and caps step <= 150mA.
    let mut g_gt = GaugeTracker::default();
    let mut cv_gt = VoltageCvVoter::default();
    g_gt.update_sample(CellMv(4285), CellMa(680), CellSeries::S2, true, 1000);
    g_gt.update_sample(CellMv(4397), CellMa(1348), CellSeries::S2, true, 2000); // dv=+112, di=+668 -> 167 mOhm (hit 1)
    cv_gt.observe_dynamics(DynamicsObs {
        eff: &eff15,
        gauge: &g_gt,
        series: CellSeries::S2,
        vbat: CellMv(4397),
        v_high_ok: true,
        discharging: false,
        led_on: false,
        now_ms: 2000,
    });
    assert!(!cv_gt.dcir.high_r_mode);
    assert_eq!(cv_gt.dcir.hits, 1);

    // Next tick: 4397 -> 4492 (+95mV), 1348 -> 2272 (+924mA) -> 102 mOhm (hit 2 within 15s => high_r_mode latched!)
    // v_pred = 4492 + 45 = 4537 >= sp - eff_dv_dead => must NOT raise!
    g_gt.update_sample(CellMv(4492), CellMa(2272), CellSeries::S2, true, 3000);
    let o_gt = cv_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4492,
        2272,
        57,
        false,
        true,
        10909,
        10909,
        3000,
        1000,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert!(cv_gt.dcir.high_r_mode, "GT7Pro 17C high-IR must latch high_r_mode");
    assert!(
        o_gt.target_current <= 2525,
        "v_pred must prevent +500mA jump at 4492mV (+95mV), got {}",
        o_gt.target_current
    );

    // Even at low voltage (4100mV) with steady dv=0, cool_mode / high_r_mode caps UFCS step <= 150mA.
    g_gt.update_sample(CellMv(4100), CellMa(2400), CellSeries::S2, true, 5000);
    let o_cool_step = cv_gt.t_step_ctx(
        &cfg,
        &eff15,
        &g_gt,
        15,
        2,
        4100,
        2400,
        55,
        false,
        true,
        10909,
        10909,
        5000,
        1000,
        2500,
        2500,
        PidStepContext {
            led_on: false,
            cool_mode: true,
            kernel_safety: None,
        },
    );
    assert!(
        o_cool_step.target_current > 2500 && o_cool_step.target_current <= 2650,
        "cool/high_r upward step must be bounded to (0, +150mA], got {}",
        o_cool_step.target_current
    );

    // 2b. Real-device 33W UFCS false-positive guard (OP13 34.8C low-V load jitter at 3870/3933mV, 23s apart)
    //     plus >15s hit-window decay at high voltage MUST NOT falsely latch high_r_mode.
    let mut g_33 = GaugeTracker::default();
    let mut cv_33 = VoltageCvVoter::default();
    g_33.update_sample(CellMv(3931), CellMa(2907), CellSeries::S2, true, 1000);
    g_33.update_sample(CellMv(3870), CellMa(2376), CellSeries::S2, true, 2000); // vbat < 4200 -> ignored
    cv_33.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_33, series: CellSeries::S2, vbat: CellMv(3870), v_high_ok: true, discharging: false, led_on: false, now_ms: 2000 });
    g_33.update_sample(CellMv(3893), CellMa(2225), CellSeries::S2, true, 24_000);
    g_33.update_sample(CellMv(3933), CellMa(2650), CellSeries::S2, true, 25_000); // vbat < 4200, |di|<500 -> ignored
    cv_33.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_33, series: CellSeries::S2, vbat: CellMv(3933), v_high_ok: true, discharging: false, led_on: false, now_ms: 25_000 });
    assert!(!cv_33.dcir.high_r_mode);
    assert_eq!(cv_33.dcir.hits, 0);

    // Even at high-V >= 4200mV, two isolated spikes > 15s apart decay hit counter back to 1 (no latch).
    g_33.update_sample(CellMv(4250), CellMa(2000), CellSeries::S2, true, 30_000);
    g_33.update_sample(CellMv(4310), CellMa(2550), CellSeries::S2, true, 31_000); // dv=+60, di=+550 -> 109 mOhm (hit 1)
    cv_33.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_33, series: CellSeries::S2, vbat: CellMv(4310), v_high_ok: true, discharging: false, led_on: false, now_ms: 31_000 });
    assert_eq!(cv_33.dcir.hits, 1);
    g_33.update_sample(CellMv(4260), CellMa(2000), CellSeries::S2, true, 50_000);
    g_33.update_sample(CellMv(4320), CellMa(2550), CellSeries::S2, true, 51_000); // 20s later (>15s) -> resets to hit 1
    cv_33.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_33, series: CellSeries::S2, vbat: CellMv(4320), v_high_ok: true, discharging: false, led_on: false, now_ms: 51_000 });
    assert!(!cv_33.dcir.high_r_mode);
    assert_eq!(cv_33.dcir.hits, 1);

    // Timer Reset default vbat margin is 25mV (4560 - 25 = 4535mV covers 100W 180s throttle plateau at 4510..4535mV)
    assert_eq!(cfg.timer_reset_vbat_margin, 25);
    assert!(4511 <= eff15.setpoint - cfg.timer_reset_vbat_margin);
    assert!(4535 <= eff15.setpoint - cfg.timer_reset_vbat_margin);

    // 3. Community replay B: OP13 700-cycle aging battery at 27.7C (cool_mode=false, r ~ 156 mOhm)
    //    Proves online high_r_mode latches at room temp, persists across TIMER_RESET, and clears on PROTO_SWITCH.
    let mut g_age = GaugeTracker::default();
    let mut cv_age = VoltageCvVoter::default();
    g_age.update_sample(CellMv(4544), CellMa(2661), CellSeries::S2, true, 1000);
    g_age.update_sample(CellMv(4395), CellMa(1709), CellSeries::S2, true, 2000); // dv=-149, di=-952 -> 156 mOhm (hit 1)
    cv_age.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_age, series: CellSeries::S2, vbat: CellMv(4395), v_high_ok: true, discharging: false, led_on: false, now_ms: 2000 });
    g_age.update_sample(CellMv(4475), CellMa(2220), CellSeries::S2, true, 3000); // dv=+80, di=+511 -> 156 mOhm (hit 2)
    cv_age.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_age, series: CellSeries::S2, vbat: CellMv(4475), v_high_ok: true, discharging: false, led_on: false, now_ms: 3000 });
    assert!(cv_age.dcir.high_r_mode);
    assert!(cv_age.dcir.last_r_mohm >= 150);

    // Persists across TIMER_RESET, resets on PROTO_SWITCH.
    cv_age.reset_after_timer_reset(&eff15, CellMv(4100), 4000);
    assert!(cv_age.dcir.high_r_mode);
    cv_age.reset_for_proto_switch(5000);
    assert!(!cv_age.dcir.high_r_mode);
    assert_eq!(cv_age.dcir.hits, 0);

    // 4. Healthy room-temp battery (30-50 mOhm, both 2S and 1S) NEVER falsely latches high_r_mode.
    let mut g_ok = GaugeTracker::default();
    let mut cv_ok = VoltageCvVoter::default();
    g_ok.update_sample(CellMv(4000), CellMa(1500), CellSeries::S2, true, 1000);
    g_ok.update_sample(CellMv(4045), CellMa(2500), CellSeries::S2, true, 2000); // 45 mOhm
    cv_ok.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_ok, series: CellSeries::S2, vbat: CellMv(4045), v_high_ok: true, discharging: false, led_on: false, now_ms: 2000 });
    g_ok.update_sample(CellMv(4085), CellMa(3500), CellSeries::S2, true, 3000); // 40 mOhm
    cv_ok.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_ok, series: CellSeries::S2, vbat: CellMv(4085), v_high_ok: true, discharging: false, led_on: false, now_ms: 3000 });
    assert!(!cv_ok.dcir.high_r_mode);

    let mut g_1s = GaugeTracker::default();
    let mut cv_1s = VoltageCvVoter::default();
    g_1s.update_sample(CellMv(4000), CellMa(4000), CellSeries::S1, true, 1000);
    g_1s.update_sample(CellMv(4060), CellMa(6000), CellSeries::S1, true, 2000); // 60mV / 2000mA cell = 30 mOhm
    cv_1s.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_1s, series: CellSeries::S1, vbat: CellMv(4060), v_high_ok: true, discharging: false, led_on: false, now_ms: 2000 });
    g_1s.update_sample(CellMv(4120), CellMa(8000), CellSeries::S1, true, 3000); // 30 mOhm
    cv_1s.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_1s, series: CellSeries::S1, vbat: CellMv(4120), v_high_ok: true, discharging: false, led_on: false, now_ms: 3000 });
    assert!(!cv_1s.dcir.high_r_mode);
}

#[test]
fn test_v230_real_device_replays_3dmark_ir_drop_high_soc_ramp_and_100w_tr_plateau() {
    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530
    let eff15 = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    // ---- Replay #1: 3DMark SNL heavy GPU shunt at 83% PPS (cvchg-run-1797779940, 23:25:02..23:25:46) ----
    // Heavy GPU load pulls ibat 1923->1138 (-785mA) and vbat 4494->4430 (-64mV) while screen is ON (`led_on=true`).
    let mut g_3d = GaugeTracker::default();
    let mut cv_3d = VoltageCvVoter::default();
    g_3d.update_sample(CellMv(4494), CellMa(1923), CellSeries::S2, true, 1000);
    g_3d.update_sample(CellMv(4430), CellMa(1138), CellSeries::S2, true, 2000); // dv=-64, di=-785
    cv_3d.observe_dynamics(DynamicsObs {
        eff: &eff8,
        gauge: &g_3d,
        series: CellSeries::S2,
        vbat: CellMv(4430),
        v_high_ok: true,
        discharging: false,
        led_on: true,
        now_ms: 2000,
    });
    assert!(
        !cv_3d.calm_active(2000),
        "screen-on GPU load shunt at high VBUS must NOT arm calm window"
    );

    let mut tgt = 2619;
    let mut wr = 2619;
    let snl_ticks: &[(i64, i64)] = &[
        (4430, 1138),
        (4423, 522),
        (4414, 565),
        (4405, 552),
        (4370, 48),
    ];
    for (idx, &(vbat, ibat)) in snl_ticks.iter().enumerate() {
        let ts = 3000 + (idx as u64) * 1000;
        g_3d.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, ts);
        cv_3d.observe_dynamics(DynamicsObs {
            eff: &eff8,
            gauge: &g_3d,
            series: CellSeries::S2,
            vbat: CellMv(vbat),
            v_high_ok: true,
            discharging: false,
            led_on: true,
            now_ms: ts,
        });
        let out = cv_3d.t_step_ctx_raw(
            &cfg,
            &eff8,
            &g_3d,
            8,
            2,
            vbat,
            ibat,
            83,
            false,
            true,
            5000,
            4986,
            ts,
            1000,
            tgt,
            wr,
            PidStepContext {
                led_on: true,
                cool_mode: false,
                kernel_safety: None,
            },
        );
        assert!(
            out.target_current >= 2619,
            "3DMark SNL heavy load must NOT slash PPS target to 1200mA at tick {}: got {}",
            idx,
            out.target_current
        );
        tgt = out.target_current;
        if out.should_write {
            wr = out.target_current;
        }
    }

    // Screen-off genuine IR collapse arms bounded POST_DROP_CALM_MS (4000ms) and auto-expires cleanly.
    let mut cv_off = VoltageCvVoter::default();
    let mut g_off = GaugeTracker::default();
    g_off.update_sample(CellMv(4540), CellMa(2600), CellSeries::S2, true, 1000);
    g_off.update_sample(CellMv(4440), CellMa(1700), CellSeries::S2, true, 2000);
    cv_off.observe_dynamics(DynamicsObs {
        eff: &eff8,
        gauge: &g_off,
        series: CellSeries::S2,
        vbat: CellMv(4440),
        v_high_ok: true,
        discharging: false,
        led_on: false,
        now_ms: 2000,
    });
    assert!(cv_off.calm_active(2000));
    assert!(cv_off.calm_active(2000 + POST_DROP_CALM_MS - 1));
    assert!(!cv_off.calm_active(2000 + POST_DROP_CALM_MS));

    // ---- Replay #2: 89% high-SOC low-vbat plug-in gentle continuous ramp (via real step_tick) ----
    let (base, env) = make_temp_env("v230_high_soc_ramp");
    let mut ctl = Controller::new(env.clone());
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8953,
            ui_soc: 89,
            vbat_mv: 4482,
            ibat_ma: 1201,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let init_t = ctl.engine.target_ma();
    assert!((1200..=1350).contains(&init_t), "high-SOC conservative engage should start gently near 1201mA, got {}", init_t);

    // Next fresh frame below eff.warn (4484mV) after 1.5s: continuous high-SOC ramp steps gently (<= +150mA)
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 2600,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 8960,
            ui_soc: 89,
            vbat_mv: 4484,
            ibat_ma: 1205,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    let next_t = ctl.engine.target_ma();
    assert!(
        next_t > init_t && next_t <= init_t + 150,
        "high-SOC ramp must step gently by <=150mA (was {} -> {})",
        init_t,
        next_t
    );

    // Touching eff.setpoint+2 (4562mV) smoothly pulls down without locking permanent CV_ONLY
    let _ = ctl.engine.step_tick(&TickObs {
        now_ms: 4200,
        adapter_power: 100_000,
        cpa_power: 100_000,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9050,
            ui_soc: 89,
            vbat_mv: 4562,
            ibat_ma: 2300,
            batt_temp: 431,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(ctl.engine.state_snapshot().in_cv_zone, "telemetry cv_only reflects CV zone at 4562mV");
    assert!(ctl.engine.target_ma() < 2300, "over-setpoint must cut below live 2300mA");
    let _ = fs::remove_dir_all(&base);

    // ---- Replay #3: OP13 100W 180s throttle plateau at 4510..4535mV (cvchg-run-1797763407) ----
    let mut pk = SustainedPeakTracker::default();
    for s in 0..=20u64 {
        pk.observe(BusMa(9100), s * 1000);
    }
    assert_eq!(pk.peak_ibus, BusMa(9100));
    let mut tr_hits = 0u32;
    for &vbat in &[4510_i64, 4511, 4521, 4535] {
        let vbat_ok = vbat <= eff15.setpoint - cfg.timer_reset_vbat_margin;
        let throttle_ok = eval_timer_reset_throttle(
            BusMa(9100),
            BusMa(9100),
            BusMa(9100),
            pk.peak_ibus,
            BusMa(7312),
        );
        assert!(vbat_ok && throttle_ok, "must qualify for TIMER_RESET at vbat={}", vbat);
        tr_hits += 1;
    }
    assert!(tr_hits >= 3, "3-tick debounce must trigger on 4510..4535mV plateau");
    assert!(
        4536 > eff15.setpoint - cfg.timer_reset_vbat_margin,
        "4536mV must remain suppressed to protect CV tail"
    );
}

#[test]
fn test_wide_r_25se_slow_ramp_and_healthy_regressions() {
    assert_eq!(WIDE_R_MIN_DI_MA, 1500);
    assert_eq!(WIDE_R_MOHM_THRESH, 90);

    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495

    // 1. Aging OP13 2S + CUKTECH 25SE slow PPS ramp (~250mA/s, 100 mOhm).
    let mut g_25se = GaugeTracker::default();
    let mut cv_25se = VoltageCvVoter::default();
    let ramp_25se: &[(i64, i64, u64)] = &[
        (4075, 750, 500),
        (4100, 1000, 1000),
        (4125, 1250, 2000),
        (4150, 1500, 3000),
        (4175, 1750, 4000),
        (4200, 2000, 5000),
        (4225, 2250, 6000),
        (4250, 2500, 7000), // di=1500, dv=150, span=6000ms, vbat=4250 -> 100 mOhm => latch!
    ];
    for &(vbat, ibat, t) in ramp_25se {
        g_25se.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S2, true, t);
        cv_25se.observe_dynamics(DynamicsObs {
            eff: &eff8,
            gauge: &g_25se,
            series: CellSeries::S2,
            vbat: CellMv(vbat),
            v_high_ok: true,
            discharging: false,
            led_on: false,
            now_ms: t,
        });
    }
    assert_eq!(cv_25se.dcir.hits, 0, "single-frame |di|=250mA must bypass single-frame detector");
    assert!(cv_25se.dcir.high_r_mode, "wide-window DCIR must latch aging 100mOhm slow ramp");
    assert_eq!(cv_25se.dcir.last_r_mohm, 100);

    // Once latched, high_r_mode caps upward step to <= HIGH_R_COARSE_CAP_MA (150mA) and enforces lead cap.
    let o_hr = cv_25se.t_step_ctx_raw(
        &cfg,
        &eff8,
        &g_25se,
        8,
        2,
        4385,
        2500,
        72,
        false,
        true,
        5000,
        5000,
        8000,
        1000,
        2600,
        2600,
        PidStepContext::default(),
    );
    assert!(
        o_hr.target_current <= 2600 + HIGH_R_COARSE_CAP_MA,
        "high_r_mode must keep PPS ramp gentle <= +150mA, got {}",
        o_hr.target_current
    );

    // 2. Boundary guards: below 4250mV, span < 2000ms, !v_high_ok, and non-monotonic dip must NOT latch.
    let mut g_lo = GaugeTracker::default();
    let mut cv_lo = VoltageCvVoter::default();
    g_lo.update_sample(CellMv(3975), CellMa(800), CellSeries::S2, true, 500);
    g_lo.update_sample(CellMv(4000), CellMa(1000), CellSeries::S2, true, 1000);
    cv_lo.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_lo, series: CellSeries::S2, vbat: CellMv(4000), v_high_ok: true, discharging: false, led_on: false, now_ms: 1000 });
    g_lo.update_sample(CellMv(4180), CellMa(2600), CellSeries::S2, true, 5000); // vbat=4180 < 4250
    cv_lo.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_lo, series: CellSeries::S2, vbat: CellMv(4180), v_high_ok: true, discharging: false, led_on: false, now_ms: 5000 });
    assert!(!cv_lo.dcir.high_r_mode, "vbat < 4250mV must not trigger wide-window latch");

    let mut g_fast = GaugeTracker::default();
    let mut cv_fast = VoltageCvVoter::default();
    g_fast.update_sample(CellMv(4120), CellMa(800), CellSeries::S2, true, 500);
    g_fast.update_sample(CellMv(4150), CellMa(1000), CellSeries::S2, true, 1000);
    cv_fast.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_fast, series: CellSeries::S2, vbat: CellMv(4150), v_high_ok: true, discharging: false, led_on: false, now_ms: 1000 });
    g_fast.update_sample(CellMv(4320), CellMa(2600), CellSeries::S2, true, 2500); // span=1500ms < 2000ms
    cv_fast.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_fast, series: CellSeries::S2, vbat: CellMv(4320), v_high_ok: true, discharging: false, led_on: false, now_ms: 2500 });
    assert!(!cv_fast.dcir.high_r_mode, "span < 2000ms must not trigger wide-window latch");

    let mut g_dip = GaugeTracker::default();
    let mut cv_dip = VoltageCvVoter::default();
    let dip_seq: &[(i64, i64, u64)] = &[
        (4080, 800, 500),
        (4100, 1000, 1000),
        (4140, 1400, 2000),
        (4180, 1800, 3000),
        (4220, 2200, 4000),
        (4200, 2000, 5000), // dip resets anchor to 2000@4200
        (4240, 2400, 6000),
        (4280, 2800, 7000),
    ];
    for &(v, ib, t) in dip_seq {
        g_dip.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        cv_dip.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_dip, series: CellSeries::S2, vbat: CellMv(v), v_high_ok: true, discharging: false, led_on: false, now_ms: t });
    }
    assert_eq!(cv_dip.dcir.hits, 0);
    assert!(!cv_dip.dcir.high_r_mode, "non-monotonic current dip must reset wide-window anchor");

    let mut g_5v = GaugeTracker::default();
    let mut cv_5v = VoltageCvVoter::default();
    g_5v.update_sample(CellMv(4080), CellMa(800), CellSeries::S2, false, 500);
    g_5v.update_sample(CellMv(4100), CellMa(1000), CellSeries::S2, false, 1000);
    cv_5v.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_5v, series: CellSeries::S2, vbat: CellMv(4100), v_high_ok: false, discharging: false, led_on: false, now_ms: 1000 });
    g_5v.update_sample(CellMv(4300), CellMa(2600), CellSeries::S2, false, 5000);
    cv_5v.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_5v, series: CellSeries::S2, vbat: CellMv(4300), v_high_ok: false, discharging: false, led_on: false, now_ms: 5000 });
    assert!(!cv_5v.dcir.high_r_mode, "5V buck (!v_high_ok) must not trigger wide-window latch");

    // 3. Healthy 2S OP13 slow ramp (~44 mOhm, crossing vbat >= 4250mV) MUST evaluate DCIR and NOT latch.
    let mut g_ok2 = GaugeTracker::default();
    let mut cv_ok2 = VoltageCvVoter::default();
    for i in 0..=8 {
        let v = 4200 + i * 11;
        let ib = 1000 + i * 250;
        let t = 1000 + (i as u64) * 1000;
        g_ok2.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, t);
        cv_ok2.observe_dynamics(DynamicsObs { eff: &eff8, gauge: &g_ok2, series: CellSeries::S2, vbat: CellMv(v), v_high_ok: true, discharging: false, led_on: false, now_ms: t });
    }
    assert_eq!(cv_ok2.dcir.last_r_mohm, 44, "healthy 2S wide-window test must actually evaluate DCIR");
    assert!(!cv_ok2.dcir.high_r_mode, "healthy 2S (~44mOhm) must not latch high_r_mode");
}

#[test]
fn test_failsafe_memory_derate_and_two_trip_breaker() {
    assert_eq!(FAILSAFE_MAX_TRIPS, 2);

    // 1. Pure helper edge cases.
    assert_eq!(compute_failsafe_derate_cap(4602, 4500, 910, 5000, None), BusMa(3681));
    assert_eq!(compute_failsafe_derate_cap(0, 3588, 910, 5000, None), BusMa(2870));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 5000, None), BusMa(910));
    assert_eq!(compute_failsafe_derate_cap(600, 600, 910, 700, None), BusMa(700));
    // Monotonic tightening: never rises above prev_ovp_cap.
    assert_eq!(
        compute_failsafe_derate_cap(4800, 4800, 910, 5000, Some(BusMa(3681))),
        BusMa(3681)
    );
    assert_eq!(
        compute_failsafe_derate_cap(3500, 3500, 910, 5000, Some(BusMa(3681))),
        BusMa(2800)
    );

    // 2. Real step_tick lifecycle: 1st FAILSAFE -> derate & conservative PPS survive recover;
    //    2nd FAILSAFE -> session breaker latches `PHASE=failsafe_latched`.
    let (base, env) = make_temp_env("fs_memory_breaker");
    let mut ctl = Controller::new(env.clone());
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
        now_ms,
        adapter_power: 55_000,
        cpa_power: 55_000,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 235,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    // Engage normally at 4300mV, then hit instant FAILSAFE (>= 4610mV) at 4602mA
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4300, 4602));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4610, 4602));
    assert!(ctl.engine.is_failsafe_latched());
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(3681)));
    // Recover below failsafe_recover_mv (4200mV)
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 1);
    assert!(ctl.engine.session.conservative_cell);
    assert_eq!(ctl.engine.effective_cap_ma(), 3681);

    ctl.write_state_file();
    let st1 = fs::read_to_string(env.state_file()).unwrap();
    assert!(!st1.contains("PHASE=failsafe_latched\n"));

    // Re-engage respects derated cap (<= 3681mA)
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4180, 4200));
    assert!(
        ctl.engine.target_ma() <= 3681,
        "re-engage after 1st FAILSAFE must respect derated cap 3681mA, got {}",
        ctl.engine.target_ma()
    );

    // 2nd FAILSAFE latch -> circuit breaker trips on recovery
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4610, 3500));
    assert!(ctl.engine.is_failsafe_latched());
    let _ = ctl.engine.step_tick(&mk_obs(9000, 4180, 0));
    assert_eq!(ctl.engine.session.failsafe_trip_count, 2);
    assert_eq!(ctl.engine.session.ovp_cap_ma, Some(BusMa(2800)));

    ctl.write_state_file();
    let st2 = fs::read_to_string(env.state_file()).unwrap();
    assert!(
        st2.contains("PHASE=failsafe_latched\n"),
        "2nd FAILSAFE recovery must report PHASE=failsafe_latched, got:\n{}",
        st2
    );

    // WebUI CSV summary counts FAILSAFE_BREAKER under PROTECT_HITS.
    let csv_name = "cvchg-run-1799999999.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999999.0,init,,,,,,,start series=2S\n\
1799999999.5,72,4605,4602,235,9200,8,4000,FAILSAFE\n\
1799999999.9,72,4180,0,235,4930,8,0,FAILSAFE_BREAKER\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", out);
    assert!(out.contains("PROTECT_HITS=2\n"), "expected PROTECT_HITS=2, got:\n{}", out);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_repeat_hard_red_uses_bounded_calm_and_recovers_without_permanent_lock() {
    let cfg = Config::default();
    let eff8 = compute_eff_thresholds(&cfg, 8); // sp=4550, warn=4495, stop=4530

    // 1. Protection cuts arm bounded 4.5s calm window and recovering ov_soft_cap (NO permanent lock!)
    let mut cv = VoltageCvVoter::default();
    let mut g = GaugeTracker::default();
    cv.record_protection_cut(BusMa(3800), true, 10_000);
    cv.record_protection_cut(BusMa(3200), true, 12_000);
    assert_eq!(cv.ov_episodes, 2);
    assert_eq!(cv.ov_soft_cap, Some(BusMa(3200)));
    assert!(cv.calm_active(12_000 + POST_CUT_CALM_MS - 1));

    // During bounded calm window, upward recovery stays held at 3200mA.
    g.update_sample(CellMv(4415), CellMa(2800), CellSeries::S2, true, 13_000);
    g.update_sample(CellMv(4420), CellMa(2820), CellSeries::S2, true, 14_000);
    let out_calm = cv.t_step_ctx(
        &cfg,
        &eff8,
        &g,
        8,
        2,
        4420,
        2820,
        71,
        false,
        true,
        5000,
        5000,
        14_000,
        1000,
        3200,
        3200,
        PidStepContext::default(),
    );
    assert_eq!(out_calm.target_current, 3200, "must hold during 4.5s calm window");
    assert_eq!(cv.ov_soft_cap, Some(BusMa(3200)));

    // After bounded calm expires, fresh below-deadband samples recover ov_soft_cap & target smoothly (zero permanent lock!).
    let mut tgt = 3200;
    for i in 0..5_u64 {
        let ts = 12_000 + POST_CUT_CALM_MS + 1000 + i * 1500;
        let v = 4420 + (i as i64) * 2;
        let ib = tgt - 50;
        g.update_sample(CellMv(v), CellMa(ib), CellSeries::S2, true, ts);
        let out = cv.t_step_ctx(
            &cfg,
            &eff8,
            &g,
            8,
            2,
            v,
            ib,
            71,
            false,
            true,
            5000,
            5000,
            ts,
            1500,
            tgt,
            tgt,
            PidStepContext::default(),
        );
        tgt = out.target_current;
    }
    assert!(
        tgt > 3200,
        "after 4.5s calm expires, continuous VoltageCvVoter must recover above 3200mA without permanent lock, got {}",
        tgt
    );

    // TIMER_RESET & PROTO_SWITCH clear ov_soft_cap cleanly.
    cv.record_protection_cut(BusMa(2900), true, 30_000);
    cv.reset_after_timer_reset(&eff8, CellMv(4300), 31_000);
    assert_eq!(cv.ov_soft_cap, None);
    assert!(!cv.calm_active(31_000));

    cv.record_protection_cut(BusMa(2900), true, 32_000);
    cv.reset_for_proto_switch(33_000);
    assert_eq!(cv.ov_episodes, 0);
    assert_eq!(cv.ov_soft_cap, None);
}

#[test]
fn test_pkx110_1s_pps_ibus_guard_and_wide_r_zero_fp() {
    let cfg = Config::default();
    let dev = test_fixture_policy("PKX110", "6.6-android15-8-4k").expect("PKX110 fixture");
    assert_eq!(dev.cell_series, CellSeries::S1);

    let mut cfg_pkx = cfg.clone();
    cfg_pkx.setpoint = dev.setpoint.0;
    cfg_pkx.pps_setpoint = dev.pps_setpoint.0;
    cfg_pkx.volt_max = dev.volt_max.0;
    cfg_pkx.hard_red = dev.hard_red.0;
    cfg_pkx.failsafe = dev.failsafe.0;
    let eff_pkx = compute_eff_thresholds(&cfg_pkx, 8); // sp=4540, warn=4485, stop=4520

    // 1. Replay actual PKX110 + Lenovo MC-688 ramp (02:09:20..02:09:58): ~51..68 mOhm -> MUST NOT latch high_r_mode.
    let mut g = GaugeTracker::default();
    let mut cv = VoltageCvVoter::default();
    let pkx_ramp: &[(i64, i64, u64)] = &[
        (4248, 3479, 20_000),
        (4285, 4024, 31_000),
        (4372, 5532, 41_000),
        (4470, 7171, 51_000),
        (4529, 8395, 55_000),
        (4539, 8533, 57_000),
        (4551, 8761, 58_000),
    ];
    for &(vbat, ibat, t) in pkx_ramp {
        g.update_sample(CellMv(vbat), CellMa(ibat), CellSeries::S1, true, t);
        cv.observe_dynamics(DynamicsObs {
            eff: &eff_pkx,
            gauge: &g,
            series: CellSeries::S1,
            vbat: CellMv(vbat),
            v_high_ok: true,
            discharging: false,
            led_on: false,
            now_ms: t,
        });
    }
    assert!(!cv.dcir.high_r_mode, "healthy PKX110 1S MC-688 ramp must not latch high_r_mode");

    // 2. Verify 1S 2:1 CP scaling restores tight predictive PPS brake & Ohm's-law HARD_RED cutback.
    let ibus_0958 = CellSeries::S1.cell_to_bus(CellMa(8761), true);
    let ibus_1631 = CellSeries::S1.cell_to_bus(CellMa(6395), true);
    assert_eq!(ibus_0958, BusMa(4380));
    assert_eq!(ibus_1631, BusMa(3197));

    let out_stop = cv.step(&CvInput {
        cfg: &cfg_pkx,
        eff: &eff_pkx,
        gauge: &g,
        proto: FastProto::Pps,
        has_ufcs_pr: false,
        pacer_step_ma: 25,
        series: CellSeries::S1,
        vbat: CellMv(4551),
        vbus_mv: 9600,
        vbus_warn_mv: 0,
        ibat_ibus: ibus_0958,
        soc: 67,
        discharging: false,
        v_high_ok: true,
        led_on: false,
        cap: BusMa(5000),
        tfg_protect: None,
        thermal_ceil: BusMa(5000),
        kernel_safety: None,
        now_ms: 58_000,
        dt_ms: 1000,
        target: BusMa(4600),
        last_written: BusMa(4600),
        cool_mode: false,
    });
    assert!(
        out_stop.target_current.0 <= 4255,
        "1S STOP_ZONE fast-rise must brake cell-side >=250mA (<= 4255mA bus), got {}",
        out_stop.target_current.0
    );

    let cut = MinArbiter::build_hard_red_cut(OvervoltCutReq {
        proto: FastProto::Pps,
        discharging: false,
        ibat_ibus: ibus_1631,
        target: BusMa(4464),
        last_written: BusMa(4464),
        r_bus_mohm: cv.dcir.r_bus_mohm(CellSeries::S1, true, false),
        exceed_sp_mv: 20,
        min_bus_ma: 300,
        pps_stall_floor: None,
    });
    assert!(
        cut.0 <= ibus_1631.0 - 250,
        "1S HARD_RED must cut below ibus-250 ({}), got {}",
        ibus_1631.0 - 250,
        cut.0
    );
}

#[test]
fn test_audit_fixes_failsafe_failclosed_last_written_and_single_observe() {
    use crate::control::{ControlOut, CvInput, TickEvent, VoltageCvVoter};

    // 1a. FAILSAFE latch (Option 1A): uses enter_phase(), releases control forces while keeping CHG_DISABLE=1
    {
        let (base, env) = make_temp_env("audit_fs_latch_1a");
        let mut ctl = Controller::new(env.clone());
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200, 3000));
        ctl.apply_tick_output(out1);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(ctl.engine.last_chgtype, 15);
        assert!(!ctl.engine.session.thermal.hist.is_empty());

        // Instant FAILSAFE (>= 4610mV) latches immediately
        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610, 3000));
        assert!(ctl.engine.is_failsafe_latched());
        assert_eq!(ctl.engine.last_chgtype, 0, "latch must run enter_phase() and clear last_chgtype");
        assert!(ctl.engine.session.thermal.hist.is_empty(), "latch must clear thermal history");
        let logs: Vec<&str> = out2
            .events
            .iter()
            .filter_map(|e| match e {
                TickEvent::Log(s) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        assert!(
            logs.iter().any(|l| l.contains("control forces released, CHG_DISABLE kept")),
            "latch log must match Option 1A behavior: {:?}",
            logs
        );
        assert!(!logs.iter().any(|l| l.contains("(no release)")));

        ctl.apply_tick_output(out2);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_val")).unwrap().trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "0"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "0"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 1b. FAILSAFE fail-closed: if CHG_DISABLE write fails, must NOT release *_CURR / FV_MAX
    {
        let (base, env) = make_temp_env("audit_fs_failclosed");
        let mut ctl = Controller::new(env.clone());
        let mk_obs = |now_ms: u64, vbat_mv: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma: 3000,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        let out1 = ctl.engine.step_tick(&mk_obs(1000, 4200));
        ctl.apply_tick_output(out1);
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "1",
                "{} should be active after engage",
                hk
            );
        }
        // Force CHG_DISABLE/force_val write to fail regardless of UID (directory cannot be written as file)
        let fv = env.vot_dir.join("CHG_DISABLE/force_val");
        let _ = fs::remove_file(&fv);
        fs::create_dir(&fv).unwrap();

        let out2 = ctl.engine.step_tick(&mk_obs(2000, 4610));
        ctl.apply_tick_output(out2);
        assert!(ctl.engine.write_fail, "CHG_DISABLE write failure must mark write_fail");
        for hk in ["full_hook", "warm_hook", "pdo_hook"] {
            assert_eq!(
                fs::read_to_string(env.cvchg_param_dir.join(hk)).unwrap().trim(),
                "0",
                "fail-closed: {} must be cleared when CHG_DISABLE failed",
                hk
            );
        }
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("UFCS_CURR/force_active")).unwrap().trim(),
            "1",
            "fail-closed: must NOT release UFCS_CURR when CHG_DISABLE failed"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(),
            "1"
        );
        let _ = fs::remove_dir_all(&base);
    }

    // 2. Pre-latch FAILSAFE syncs a.last_written so next-tick light EMERG steps down a full 50mA UFCS quantum,
    //    and finish_timer_reset(-1) propagates force_write=true through PidOutput into ControlOut::Active.
    {
        let (base, env) = make_temp_env("audit_last_written_sync");
        let mut ctl = Controller::new(env.clone());
        let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64| TickObs {
            now_ms,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            batt: Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv,
                ibat_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            ..TickObs::default()
        };
        // Engage at 4200mV / 4000mA
        let _ = ctl.engine.step_tick(&mk_obs(1000, 4200, 4000));
        let lw_before = ctl.engine.active().unwrap().last_written;
        assert!(lw_before.0 >= 3000, "initial last_written should be synced: {:?}", lw_before);

        // Hit 1/3 FAILSAFE (exactly cfg.failsafe, below fs_instant) -> graded tick-1 pullback (NOT 910mA cliff slam!)
        let fs_mv = ctl.engine.cfg.failsafe;
        let out_fs = ctl.engine.step_tick(&mk_obs(2000, fs_mv, 4000));
        assert!(!ctl.engine.is_failsafe_latched());
        let fs_bus_ma = match out_fs.hw.control {
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma, force_write: true } => bus_ma,
            other => panic!("expected Active UFCS force_write on tick-1 FAILSAFE, got {:?}", other),
        };
        assert!(
            fs_bus_ma > 1500 && fs_bus_ma <= 2600,
            "tick-1 FAILSAFE must perform physics-graded pullback (~65% of 4000mA, NOT 910mA slam), got {}",
            fs_bus_ma
        );
        assert_eq!(
            ctl.engine.active().unwrap().last_written,
            BusMa(fs_bus_ma),
            "pre-latch FAILSAFE must sync a.last_written to quantized {}",
            fs_bus_ma
        );

        // Next tick drops slightly to light EMERG (volt_max + 2mV): steps cleanly below synced last_written
        let emerg_mv = ctl.engine.eff.volt_max + 2;
        let out_em = ctl.engine.step_tick(&mk_obs(3000, emerg_mv, fs_bus_ma));
        let em_bus_ma = match out_em.hw.control {
            ControlOut::Active { proto: FastProto::Ufcs, bus_ma, force_write: true } => bus_ma,
            other => panic!("expected Active UFCS force_write on EMERG, got {:?}", other),
        };
        assert!(
            em_bus_ma <= fs_bus_ma - 50,
            "UFCS EMERG overvolt_pullback must step bus_ma down at least 50mA below synced last_written ({}), got {}",
            fs_bus_ma,
            em_bus_ma
        );
        assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(em_bus_ma));

        // Trigger real post-TIMER_RESET transition which resets engine.active.last_written to -1
        let sp_mv = ctl.engine.eff.setpoint;
        let _ = ctl.engine.finish_timer_reset(
            Some(BatteryLog {
                charge_type: 15,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 50,
                vbat_mv: sp_mv,
                ibat_ma: em_bus_ma,
                batt_temp: 330,
                ..Default::default()
            }),
            3500,
            true,
            1500,
            2,
            true,
        );
        assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(-1));
        let out_fw = ctl.engine.step_tick(&mk_obs(4000, sp_mv, em_bus_ma));
        match out_fw.hw.control {
            ControlOut::Active { force_write, bus_ma, .. } => {
                assert!(force_write, "CvOutput must propagate force_write=true when last_written < 0");
                assert_eq!(ctl.engine.active().unwrap().last_written, BusMa(bus_ma));
            }
            other => panic!("expected Active control output, got {:?}", other),
        }
        let _ = fs::remove_dir_all(&base);
    }

    // 3. VoltageCvVoter::step() does NOT redundantly call observe_dynamics() internally
    {
        let cfg = Config::default();
        let eff = compute_eff_thresholds(&cfg, 8);
        let mut g = GaugeTracker::default();
        g.update_sample(CellMv(4200), CellMa(1000), CellSeries::S2, true, 1000);
        g.update_sample(CellMv(4380), CellMa(2000), CellSeries::S2, true, 2000); // 180mOhm >= HIGH_R_MIN_VBAT_MV

        let mut cv = VoltageCvVoter::default();
        let _ = cv.step(&CvInput {
            cfg: &cfg,
            eff: &eff,
            gauge: &g,
            proto: FastProto::Pps,
            has_ufcs_pr: false,
            pacer_step_ma: 25,
            series: CellSeries::S2,
            vbat: CellMv(4380),
            vbus_mv: 9000,
            vbus_warn_mv: 0,
            ibat_ibus: BusMa(2000),
            soc: 50,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(5000),
            kernel_safety: None,
            now_ms: 2000,
            dt_ms: 1000,
            target: BusMa(2000),
            last_written: BusMa(2000),
            cool_mode: false,
        });
        assert!(
            cv.dcir.last_r_mohm == 0 && cv.dcir.r_est_mohm == 0,
            "VoltageCvVoter::step() must not call observe_dynamics() internally"
        );

        cv.observe_dynamics(DynamicsObs {
            eff: &eff,
            gauge: &g,
            series: CellSeries::S2,
            vbat: CellMv(4380),
            v_high_ok: true,
            discharging: false,
            led_on: false,
            now_ms: 2000,
        });
        assert_eq!(
            cv.dcir.last_r_mohm, 180,
            "explicit observe_dynamics() must compute 180mOhm cell DCIR"
        );
        assert!(cv.dcir.r_est_mohm > 0);
    }
}

#[test]
fn test_svooc_ap_unit_gates_quantization_cap_and_cleanup() {
    use crate::control::{parse_svooc_stat, read_kernel_safety};
    use crate::device::detect_ap_voocphy;
    use crate::power::{cap_for_proto_req, ProtoCapReq};
    use crate::sys::{clear_kernel_hooks, read_trimmed};

    // 1. 13-col svooc_stat parser + cp_fault & warm target extraction
    let st = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500").unwrap();
    assert!(st.hooks_ready());
    assert_eq!(st.ap_seen, 42);
    assert_eq!(st.cp_fault_cap_ma(), Some(BusMa(3000)));
    assert_eq!(st.captured_warm_target(), Some(Temp01C(495)));
    assert!(parse_svooc_stat("1 1 1 short").is_none());

    // 2. FastProto::Svooc 100mA quantization & overvolt pullback
    assert_eq!(FastProto::from_chgtype(14), Some(FastProto::Svooc));
    assert_eq!(ActuatorProfile::NonAdspSvooc.quantize(7380, false, Some(7300)), 7300);
    assert_eq!(ActuatorProfile::NonAdspSvooc.quantize(4190, false, Some(7300)), 4100);
    assert_eq!(ActuatorProfile::NonAdspSvooc.quantize(450, false, Some(7300)), 500);
    assert_eq!(ActuatorProfile::NonAdspSvooc.quantize(250, true, Some(7300)), 300);
    assert_eq!(
        FastProto::Svooc.overvolt_pullback(5000, false, BusMa(5000), BusMa(5000), false),
        4900
    );

    // 3. SVOOC cap decoupled from low-UFCS ufcs_cap_max (Find X8: 44W UFCS=4000mA, 80W SVOOC=7300mA)
    let pc = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 80_000,
        cpa_mw: 80_000,
        ufcs_cap_max: 4000,
        pps_cap_max: 5000,
        svooc_cap_max: 7300,
        adapter_imax: 0,
        ufcs_base_max: 0,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pc.cap_ma, 7300);
    let pc_hi = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 150_000,
        cpa_mw: 150_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 12700,
        adapter_imax: 0,
        ufcs_base_max: 0,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pc_hi.cap_ma, 12700);

    // 4. DT big-endian oplus,voocphy_support detection (1=ADSP false, 2/3=AP true) + cleanup
    let (base, env) = make_temp_env("svooc_ap_unit");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();

    // ADSP (1) -> false even if svooc_stat has ap_seen > 0
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_stat"), "1 1 1 10 0 0 0 0 0 0 0 0 0\n").unwrap();
    assert!(!detect_ap_voocphy(&env));

    // AP dual-CP (3) -> true (clear cache first)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(detect_ap_voocphy(&env));

    // VOOC_CURR KernelSafety parser catches BAD_SUBBOARD_VOTER
    let vooc_curr_dir = env.vot_dir.join("VOOC_CURR");
    fs::create_dir_all(&vooc_curr_dir).unwrap();
    fs::write(
        vooc_curr_dir.join("status"),
        "VOOC_CURR: DEF_VOTER:\t\ten=1 v=9500\nVOOC_CURR: BAD_SUBBOARD_VOTER:\t\ten=1 v=2500\nVOOC_CURR: effective=BAD_SUBBOARD_VOTER type=Min v=2500\n",
    )
    .unwrap();
    let ks = read_kernel_safety(&env, 14);
    assert_eq!(ks.vote.as_ref().map(|v| v.voter.as_str()), Some("BAD_SUBBOARD_VOTER"));
    assert_eq!(ks.vote.as_ref().map(|v| v.limit), Some(BusMa(2500)));

    // clear_kernel_hooks resets svooc_ibus_ma / svooc_init_cap_ma / svooc_full_hook / svooc_warm_hook to 0
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "7300\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_full_hook"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_warm_hook"), "1\n").unwrap();
    clear_kernel_hooks(&env);
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_ibus_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_full_hook")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.cvchg_param_dir.join("svooc_warm_hook")).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_txbuff_stat_19col_and_init_cap_sync() {
    use crate::config::Config;
    use crate::control::parse_svooc_stat;
    use crate::device::test_fixture_policy;
    use crate::service::sync_svooc_init_cap_for;
    use crate::sys::read_trimmed;

    // 1. 18-col ABI=7 svooc_stat parsing + backward compat with legacy 19/16/13-col layouts
    let st18 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 0 1 1 25 1").unwrap();
    assert!(st18.txbuff_ok && st18.vphy_warm_act && !st18.pcc_bypass);
    assert_eq!(st18.init_orig, 25);
    assert!(st18.init_sent);
    let st19 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1 1 25 1").unwrap();
    assert!(st19.txbuff_ok && st19.vphy_warm_act && !st19.pcc_bypass);
    assert_eq!(st19.init_orig, 25);
    assert!(st19.init_sent);
    let st16 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500 1 0 1").unwrap();
    assert!(!st16.txbuff_ok && st16.init_orig == 0 && !st16.init_sent);
    let st13 = parse_svooc_stat("1 1 1 42 73 0 120 0 1 1 440 495 500").unwrap();
    assert!(!st13.txbuff_ok && st13.init_orig == 0 && !st13.init_sent);

    // 2. sync_svooc_init_cap_for gates: AP vs ADSP, enable/vooc switches, cap fallback & clamp
    let (base, env) = make_temp_env("svooc_init_cap_sync");
    let param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(&param, "0\n").unwrap();
    let policy = test_fixture_policy("PKG110", "6.1-android14-11-4k").unwrap();
    let mut cfg = Config::default_for(&policy);

    // AP dual-CP (3) + default SVOOC_CV_ENABLE=1 -> pre-arms policy 7300mA automatically
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("7300"));

    // Explicit SVOOC_CV_ENABLE=0 escape hatch -> clears to 0
    cfg.svooc_cv_enable = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // AP dual-CP (3) + SVOOC_CV_ENABLE=1 -> writes configured 6000
    cfg.svooc_cv_enable = 1;
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 6000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));

    // SVOOC_CAP_MAX=0 falls back to policy.svooc_cap_max() (7300 for PKG110)
    cfg.svooc_cap_max = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("7300"));

    // SVOOC_CAP_MAX > 12700 clamps to 12700; non-100mA step quantizes down cleanly
    cfg.svooc_cap_max = 6050;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("6000"));
    cfg.svooc_cap_max = 15000;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("12700"));

    // VOOC_ENABLE=0 -> clears to 0
    cfg.vooc_enable = 0;
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    // ADSP (1) -> always 0 even when enabled
    cfg.vooc_enable = 1;
    cfg.svooc_cap_max = 7300;
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(vooc_dt.join("oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    assert!(sync_svooc_init_cap_for(&env, &cfg, &policy));
    assert_eq!(read_trimmed(&param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_init_cap_lifecycle_startup_protolost_hold_and_status() {
    use crate::control::SvoocStat;
    use crate::control::{ControllerGuard, StartupObs, TickObs, TickOutput};
    use crate::sys::{read_trimmed, BatteryLog};
    use crate::webui::dispatch_webui;

    let (base, env) = make_temp_env("svooc_init_cap_lifecycle");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let init_param = env.cvchg_param_dir.join("svooc_init_cap_ma");
    let ibus_param = env.cvchg_param_dir.join("svooc_ibus_ma");
    // Distinct whitespace sentinel ("7300 \n") verifies startup reconcile silently syncs shadow
    // without issuing a redundant sysfs write when service.rs already pre-armed 7300.
    fs::write(&init_param, "7300 \n").unwrap();
    fs::write(&ibus_param, "0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 12 73 0 5 0 1 1 440 495 500 1 0 1 1 25 1\n",
    )
    .unwrap();

    // 1. P1 regression: Controller startup `init_session` + first `reconcile(Released)` MUST NOT
    //    wipe pre-armed `svooc_init_cap_ma` back to 0 when AP VOOCPHY + SVOOC_CV_ENABLE=1,
    //    and MUST silently adopt matching pre-armed value without redundant sysfs write.
    let mut ctl = ControllerGuard::new(env.clone());
    let (init_hw, init_ev) = ctl.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    assert_eq!(init_hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(TickOutput {
        hw: init_hw,
        events: init_ev,
        sleep_ms: 0,
        exit_code: None,
    });
    assert_eq!(
        fs::read_to_string(&init_param).unwrap(),
        "7300 \n",
        "startup reconcile must silently adopt matching pre-armed svooc_init_cap_ma without redundant write"
    );

    // 1b. Transient FETCH_FAIL x1 before the first valid BatteryLog must keep svooc_init_cap_ma armed
    let out_ff1 = ctl.engine.step_tick(&TickObs {
        now_ms: 1500,
        usb_online: Some(true),
        cvchg_loaded: true,
        batt: None,
        ..Default::default()
    });
    assert_eq!(
        out_ff1.hw.hooks.svooc_init_cap_ma, 7300,
        "transient startup FETCH_FAIL x1 must not zero pre-armed svooc_init_cap_ma"
    );
    ctl.apply_tick_output(out_ff1);
    assert_eq!(fs::read_to_string(&init_param).unwrap(), "7300 \n");

    // 2. WebUI status exposes SVOOC_INIT_CAP_MA for diagnostics
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(
        st_out.contains("SVOOC_INIT_CAP_MA=7300\n"),
        "status must report SVOOC_INIT_CAP_MA=7300:\n{}",
        st_out
    );

    // 3. Engage AP SVOOC, then drop to PROTO_LOST (usb_online=1, wired_online=0):
    //    svooc_init_cap_ma must remain armed for mid-session SVOOC re-handshake.
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    ctl.apply_tick_output(out_eng);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("7300"));

    let out_lost = ctl.engine.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4180,
            ibat_ma: 0,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 0,
            charge_type: 0,
            wired_vbus_mv: 5000,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_lost.hw.hooks.svooc_init_cap_ma, 7300);
    ctl.apply_tick_output(out_lost);
    assert_eq!(
        read_trimmed(&init_param).as_deref(),
        Some("7300"),
        "PROTO_LOST release must keep svooc_init_cap_ma armed for re-handshake"
    );

    // 4. Hot-config update SVOOC_CAP_MAX=6500 updates live param; HighTemp Hold clears to 0
    let mut cfg2 = ctl.engine.cfg.clone();
    cfg2.svooc_cap_max = 6500;
    let pol2 = ctl.engine.policy.clone();
    let _ = ctl.engine.apply_config_update(cfg2, pol2, 5000, true);
    let out_cfg = ctl.engine.step_tick(&TickObs {
        now_ms: 5500,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 340,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_cfg.hw.hooks.svooc_init_cap_ma, 6500);
    ctl.apply_tick_output(out_cfg);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("6500"));

    // High-temp handover (>= 495) must clear svooc_init_cap_ma to 0
    let out_ht = ctl.engine.step_tick(&TickObs {
        now_ms: 7000,
        usb_online: Some(true),
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            vbat_mv: 4200,
            ibat_ma: 4800,
            ui_soc: 60,
            batt_temp: 496,
            wired_online: 1,
            charge_type: 14,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        ..Default::default()
    });
    assert_eq!(out_ht.hw.hooks.svooc_init_cap_ma, 0);
    assert!(!out_ht.hw.hooks.any_kernel_hook());
    ctl.apply_tick_output(out_ht);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    // 5. Controller Drop cleanup clears svooc_init_cap_ma to 0
    fs::write(&init_param, "7300\n").unwrap();
    drop(ctl);
    assert_eq!(read_trimmed(&init_param).as_deref(), Some("0"));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_p0_p1_p2_audit_fixes() {
    use crate::control::{KernelSafetyParseResult, KernelSafetyVote, SvoocStat};
    use crate::control::{
        parse_svooc_stat, read_effective_temp_bounds, ControlOut, CurrentActuator,
    };
    use crate::device::detect_voocphy_mode;

    // 1. 18-col, legacy 16-col & 13-col svooc_stat parsing (pcc_bypass, vphy_warm_act, warm_hi)
    let st16 = parse_svooc_stat("1 1 1 42 73 30 120 4 1 1 440 495 500 1 1 1").unwrap();
    assert!(st16.hooks_ready() && st16.pcc_bypass && st16.vphy_warm_act);
    assert_eq!(st16.captured_warm_target(), Some(Temp01C(495)));
    assert_eq!(st16.captured_warm_hi(), Some(Temp01C(500)));

    let st13 = parse_svooc_stat("1 1 1 42 73 0 10 0 1 1 440 495 500").unwrap();
    assert!(!st13.pcc_bypass && !st13.vphy_warm_act);
    assert_eq!(st13.captured_warm_hi(), Some(Temp01C(500)));

    // 2. First-class CurrentActuator & min_active_bus_ma decoupling
    assert_eq!(FastProto::Ufcs.current_actuator(), CurrentActuator::Votable("UFCS_CURR"));
    assert_eq!(FastProto::Pps.current_actuator(), CurrentActuator::Votable("PPS_CURR"));
    assert_eq!(
        FastProto::Svooc.current_actuator(),
        CurrentActuator::KernelParam("svooc_ibus_ma")
    );
    assert_eq!(FastProto::Svooc.min_active_bus_ma(), 300);
    assert_eq!(FastProto::Ufcs.min_active_bus_ma(), 0);

    // 3. Config validation: SVOOC acceleration is governed uniformly by VOOC_ENABLE=0 without rejecting config save
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    assert_eq!(cfg.svooc_cv_enable, 1, "SVOOC acceleration must default to enabled");
    cfg.vooc_enable = 0;
    assert!(
        cfg.validate_for(&pol).is_ok(),
        "toggling VOOC_ENABLE=0 must validate cleanly even with default SVOOC_CV_ENABLE=1"
    );

    // 4. Recursive DT probe skips 0-byte boolean flags (like qcom,battery_charger) & finds nested 4-byte u32
    let (base, env) = make_temp_env("svooc_p0_p1_p2");
    fs::create_dir_all(env.dt_root.join("soc/qcom,battery_charger")).unwrap();
    fs::write(env.dt_root.join("soc/qcom,battery_charger/oplus,voocphy_support"), []).unwrap();
    fs::create_dir_all(env.dt_root.join("vendor_custom/nested_vooc")).unwrap();
    fs::write(
        env.dt_root.join("vendor_custom/nested_vooc/oplus,voocphy_support"),
        2u32.to_be_bytes(),
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT=1 (ADSP) explicitly sets known_adsp=true even when svooc_stat reports ap_seen>0
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("vendor_custom"));
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 50 0 0 0 0 1 1 440 495 500 1 0 1\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, true));

    // DT absent + svooc_stat ap_seen>0 -> runtime fallback detects (true, false)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let _ = fs::remove_dir_all(env.dt_root.join("soc/oplus,vooc"));
    assert_eq!(detect_voocphy_mode(&env), (true, false));

    // DT absent + ap_seen=0 -> (false, false), leaving runtime ap_seen>0 fallback unblocked in proto_eligible
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0\n",
    )
    .unwrap();
    assert_eq!(detect_voocphy_mode(&env), (false, false));

    // 5. Controller::check_nodes succeeds on AP-VOOCPHY-only device (no UFCS_CURR / PPS_CURR)
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::remove_dir_all(env.vot_dir.join("UFCS_CURR")).unwrap();
    fs::remove_dir_all(env.vot_dir.join("PPS_CURR")).unwrap();
    let mut ctl_ap = Controller::new(env.clone());
    assert!(
        ctl_ap.check_nodes(),
        "AP-VOOCPHY-only device must pass check_nodes() without UFCS_CURR/PPS_CURR"
    );

    // 6. read_effective_temp_bounds honors svooc_stat 49.5C & WebUI status reports HT_HOLD=1 at 495
    configure_mock_hw(&env, PKB110_HW);
    fs::write(
        env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        2u32.to_be_bytes(),
    )
    .unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("svooc_stat"),
        "1 1 1 20 73 0 10 0 1 1 440 495 500 1 1 1\n",
    )
    .unwrap();
    let (cfg_pkb, pol_pkb) = load_config_and_policy(&env);
    let tb_sv = read_effective_temp_bounds(&env, &cfg_pkb, &pol_pkb, Some(14));
    assert_eq!(tb_sv.engage_max, Temp01C(495));
    assert_eq!(tb_sv.full_hook_max, Temp01C(495));

    fs::write(
        &env.content_file,
        ",495,480,4350,4348,-8000,55,55,1,14,0,4000,9200,55,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (rc, st_out) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_out.contains("HT_HOLD=1\n"), "SVOOC at 49.5C must report HT_HOLD=1:\n{}", st_out);
    assert!(st_out.contains("POLICY_WARM_TARGET=495\n"), "SVOOC takeover must report 495 warm target:\n{}", st_out);

    // 7. ENGAGE merges cp_fault_cap_ma on tick 1; KernelSafety 0mA / 200mA releases SVOOC; 400mA does NOT round up to 500mA
    let mut ctl = Controller::new(env.clone());
    let sv_fault = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        req_lvl: 30,
        cp_fault: 30,
        curr_patched: 1,
        full_blocked: 0,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        pcc_bypass: false,
        vphy_warm_act: true,
        ..Default::default()
    });
    let mk_sv_obs = |now_ms: u64, sv: Option<SvoocStat>, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BTB_TEMP_OVER_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4150,
            ibat_ma: 9000,
            batt_temp: 330,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Tick 1 ENGAGE with cp_fault=30 (3000mA) while ibat=9000mA (4500mA bus on 1S) -> initial target must be <= 3000mA!
    let out1 = ctl.engine.step_tick(&mk_sv_obs(1000, sv_fault, None));
    match out1.hw.control {
        ControlOut::Active { proto: FastProto::Svooc, bus_ma, .. } => {
            assert!(
                (300..=3000).contains(&bus_ma),
                "ENGAGE tick 1 must apply cp_fault_cap_ma (<=3000mA), got {}",
                bus_ma
            );
        }
        other => panic!("expected Active SVOOC on ENGAGE, got {:?}", other),
    }

    // KernelSafety = 400mA in CC must write 400mA (NOT round up to 500mA!)
    let out400 = ctl.engine.step_tick(&mk_sv_obs(2000, sv_fault, Some(400)));
    assert_eq!(
        out400.hw.control,
        ControlOut::Active { proto: FastProto::Svooc, bus_ma: 400, force_write: false }
    );

    // KernelSafety = 200mA (< 300mA SVOOC wire min) must release to stock & turn off SVOOC hooks
    let out200 = ctl.engine.step_tick(&mk_sv_obs(3000, sv_fault, Some(200)));
    assert!(
        matches!(out200.hw.control, ControlOut::Released { .. }),
        "SVOOC KernelSafety=200mA must release to stock, got {:?}",
        out200.hw.control
    );
    assert!(!out200.hw.hooks.svooc_full && !out200.hw.hooks.svooc_warm);

    // KernelSafety = 0mA hard stop must also release to stock & turn off SVOOC hooks
    let out0 = ctl.engine.step_tick(&mk_sv_obs(4000, sv_fault, Some(0)));
    assert!(matches!(out0.hw.control, ControlOut::Released { .. }));
    assert!(!out0.hw.hooks.svooc_full && !out0.hw.hooks.svooc_warm);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_tfg_guard_adsp_assist_and_unified_495_temp_bounds() {
    use crate::control::{KernelSafetyParseResult, KernelSafetyVote, TfgStat};
    use crate::control::{parse_tfg_stat, ControlOut, TfgGuardState, ADSP_VOOC_RATCHET_SOC};

    // 1. parse_tfg_stat + TfgGuardState smooth derate, hysteresis release & staleness guard
    let st = parse_tfg_stat("1 752 14").unwrap();
    assert!(st.ok && st.temp_01c == Temp01C(752) && st.seq == 14);
    assert!(parse_tfg_stat("1 2000 1").is_none());
    assert!(parse_tfg_stat("1 500 -1").is_none());

    let mut tg = TfgGuardState::default();
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(650), seq: 1 }), BusMa(13_600), BusMa(910), 1000),
        None
    );
    let _ = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(725), seq: 2 }), BusMa(13_600), BusMa(910), 3000);
    assert!(tg.active);
    let c1 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(760), seq: 3 }), BusMa(13_600), BusMa(910), 5000).unwrap();
    assert!(c1.0 < 13_600, "T_FG=76.0°C must cut ceiling below 13600mA, got {}", c1.0);
    let c2 = tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 7000).unwrap();
    assert!(c2.0 <= c1.0 - 1000, "T_FG=78.0°C must rapidly pull back, c1={} c2={}", c1.0, c2.0);
    assert_eq!(
        tg.step(Some(TfgStat { ok: true, temp_01c: Temp01C(780), seq: 4 }), BusMa(13_600), BusMa(910), 25_000),
        None
    );
    assert!(!tg.active);

    // 2. Unified 49.5°C (495) ceiling across BOTH OP13 (OVER_HIGH=510) and MT6993 (OVER_HIGH=500)
    for model in ["PJZ110", "PLG110"] {
        let pol = test_fixture_policy(model, "6.6-android15-8-4k").unwrap();
        let mut cfg = Config::default_for(&pol);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.engage_resume_temp, 475);
        assert_eq!(cfg.full_hook_max_temp, 495);
        cfg.thermal_target = 500;
        assert_eq!(cfg.validate_for(&pol).unwrap_err().detail, "THERMAL_TARGET");
        cfg.thermal_target = 495;
        assert!(cfg.validate_for(&pol).is_ok());
        // Legacy v2.3.0 config migration: 500 auto-clamps cleanly to 495 on sanitize_for
        cfg.thermal_target = 500;
        cfg.engage_max_temp = 500;
        cfg.full_hook_max_temp = 500;
        cfg.sanitize_for(&pol);
        assert_eq!(cfg.thermal_target, 450);
        assert_eq!(cfg.engage_max_temp, 495);
        assert_eq!(cfg.full_hook_max_temp, 495);
    }

    // 3. Unified SVOOC_CV_ENABLE=1 on ADSP PJZ110:
    //    - Enters AdspVoocAssist (VOOC_CURR + COOL_DOWN=0 + svooc_warm=49.5C + shell_back), NEVER touches FV_MAX or svooc_full
    //    - Anti-windup anchors ith_cur near live ibat_ibus when warming toward THERMAL_TARGET
    //    - At SOC >= 76%, ceiling is strictly non-increasing (matching stock pre_ret_info ratchet)
    //    - Releases ALL cleanly at 49.5°C (495) and resumes at <= 47.5°C (475)
    let (base, env) = make_temp_env("adsp_vooc_unified_495");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(
        &env.conf_path,
        "THERMAL_TARGET=460\nVOOC_ENABLE=1\nSVOOC_CV_ENABLE=1\nSHELL_TEMP_INJECT=1\nSHELL_TEMP_INJECT_VAL=360\n",
    )
    .unwrap();

    fs::write(env.cvchg_param_dir.join("tfg_stat"), "1 695 8\n").unwrap();
    let (rc, st_txt) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc, 0);
    assert!(st_txt.contains("CAPS_ADSP_VOOC_ASSIST=1\n"), "{}", st_txt);
    assert!(st_txt.contains("TFG_STAT=1 695 8\n"), "{}", st_txt);
    assert!(st_txt.contains("POLICY_ENGAGE_MAX_TEMP=495\n"), "{}", st_txt);

    let mut ctl = Controller::new(env.clone());
    assert!(ctl.engine.caps.supports_adsp_vooc_assist());

    let mk_obs = |now_ms: u64, soc: i64, temp: i64, ibat: i64, ks: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|ma| KernelSafetyVote {
                voter: "BAD_SUBBOARD_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: soc,
            vbat_mv: 4200,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Cold plug-in at 45.5°C while still at 5V (both pre-negotiation DCP type=4 and SVOOC 5V type=14)
    // MUST proactively arm svooc_warm_hook + shell_back BEFORE v_high_ok so OEM 44°C WARM never blocks handshake.
    let mut cold_dcp = mk_obs(500, 50, 455, 0, None);
    cold_dcp.batt.as_mut().unwrap().charge_type = 4;
    cold_dcp.batt.as_mut().unwrap().wired_vbus_mv = 5150;
    let out_cold_dcp = ctl.engine.step_tick(&cold_dcp);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_dcp.hw.hooks.svooc_warm, "45.5°C 5V pre-negotiation must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_dcp.hw.hooks.shell_inject_val, Some(360));

    let mut cold_sv5v = mk_obs(750, 50, 455, 0, None);
    cold_sv5v.batt.as_mut().unwrap().wired_vbus_mv = 5170;
    let out_cold_sv5v = ctl.engine.step_tick(&cold_sv5v);
    assert!(!ctl.engine.is_adsp_assist());
    assert!(out_cold_sv5v.hw.hooks.svooc_warm, "45.5°C SVOOC 5V must pre-arm svooc_warm_hook");
    assert_eq!(out_cold_sv5v.hw.hooks.shell_inject_val, Some(360));

    // At 45.0°C on SVOOC(14) (above old 43.8°C cap, below unified 49.5°C): active AdspVoocAssist + svooc_warm + shell_inject + CSV row!
    let out1 = ctl.engine.step_tick(&mk_obs(1000, 50, 450, 6000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(out1.hw.hooks.svooc_warm, "ADSP assist must arm svooc_warm_hook (49.5°C)");
    assert!(
        !out1.hw.hooks.svooc_full && !out1.hw.hooks.full && !out1.hw.hooks.ladder.is_active()
    );
    assert_eq!(out1.hw.hooks.shell_inject_val, Some(360));
    let csv_row = out1.events.iter().find_map(|e| match e {
        crate::control::TickEvent::Csv(r) => Some(r),
        _ => None,
    }).expect("AdspVoocAssist must emit CSV curve point each tick");
    assert_eq!(csv_row.chgtype, 14);
    assert!(csv_row.target_ma >= 8000 && csv_row.note.starts_with("adsp_assist"));
    match out1.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => assert!(vooc_curr_ma >= 8000),
        other => panic!("expected AdspAssist, got {:?}", other),
    }
    ctl.apply_tick_output(out1);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "1");
    assert_eq!(fs::read_to_string(env.vot_dir.join("FV_MAX/force_active")).unwrap().trim(), "0");

    // Anti-windup anchor: when live ibat drops to 4000mA (ADSP curve) and temp approaches 46.0°C, ith_cur anchors near 4600mA
    let out_aw = ctl.engine.step_tick(&mk_obs(2000, 70, 456, 4000, None));
    match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => {
            assert!(
                vooc_curr_ma <= 4600,
                "anti-windup must anchor ADSP VOOC_CURR near ibat+600 (<=4600mA), got {}",
                vooc_curr_ma
            );
        }
        other => panic!("expected AdspAssist, got {:?}", other),
    }

    // At SOC >= 76% (ratchet zone), cooling down does NOT raise VOOC_CURR ceiling back up
    let mut prev_ma = match out_aw.hw.control {
        ControlOut::AdspAssist { vooc_curr_ma } => vooc_curr_ma,
        _ => unreachable!(),
    };
    for step in 1..=25u64 {
        let out_r = ctl.engine.step_tick(&mk_obs(2000 + step * 1000, ADSP_VOOC_RATCHET_SOC + 4, 410, prev_ma, None));
        if let ControlOut::AdspAssist { vooc_curr_ma } = out_r.hw.control {
            assert!(
                vooc_curr_ma <= prev_ma,
                "at SOC>=76% ADSP thermal ceiling must never creep up ({} -> {})",
                prev_ma,
                vooc_curr_ma
            );
            prev_ma = vooc_curr_ma;
        }
    }

    // VOOC_CURR KernelSafety=2500mA clamps vooc_curr_ma <= 2500
    let out_ks = ctl.engine.step_tick(&mk_obs(30_000, 60, 430, 4000, Some(2500)));
    assert_eq!(out_ks.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 2500 });

    // At 49.5°C (495): global step_holds releases ALL (VOOC_CURR, COOL_DOWN, svooc_warm, shell_back) to stock ADSP
    let out_ht = ctl.engine.step_tick(&mk_obs(31_000, 60, 495, 4000, None));
    assert!(ctl.engine.is_high_temp_hold());
    assert!(matches!(out_ht.hw.control, ControlOut::Released { .. }));
    assert!(!out_ht.hw.hooks.svooc_warm);
    assert!(out_ht.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_ht);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");

    // Resumes cleanly once cooled <= 47.5°C (475)
    let out_res = ctl.engine.step_tick(&mk_obs(36_000, 60, 475, 4000, None));
    assert!(ctl.engine.is_adsp_assist());
    assert!(matches!(out_res.hw.control, ControlOut::AdspAssist { .. }));

    // Regression: wired_online=0 while usb_online=true (protocol drop/re-negotiation) MUST release AdspVoocAssist!
    let mut offline_obs = mk_obs(37_000, 60, 460, 0, None);
    offline_obs.batt.as_mut().unwrap().wired_online = 0;
    let out_drop = ctl.engine.step_tick(&offline_obs);
    assert!(
        !ctl.engine.is_adsp_assist(),
        "step_offline must release AdspVoocAssist on wired_online=0 && usb_online=true"
    );
    assert!(matches!(out_drop.hw.control, ControlOut::Released { .. }));
    assert!(!out_drop.hw.hooks.svooc_warm && out_drop.hw.hooks.shell_inject_val.is_none());
    ctl.apply_tick_output(out_drop);
    assert_eq!(fs::read_to_string(env.vot_dir.join("VOOC_CURR/force_active")).unwrap().trim(), "0");
    assert_eq!(fs::read_to_string(env.vot_dir.join("COOL_DOWN/force_active")).unwrap().trim(), "0");

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_temp_default_gate_hysteresis_ufcs_and_svooc() {
    // 1. Default config now enables SHELL_TEMP_INJECT=1 with batt_temp hysteresis gate
    let (base, env) = make_temp_env("shell_gate_hysteresis");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(&env.conf_path, "THERMAL_TARGET=450\nSVOOC_CV_ENABLE=1\n").unwrap();

    let mut ctl = Controller::new(env.clone());
    assert_eq!(ctl.engine.cfg.shell_temp_inject, 1);

    let mk = |now_ms: u64, ct: i64, temp: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 30,
            vbat_mv: 4100,
            ibat_ma: 6000,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // UFCS: cold 30.0°C -> real skin temp (no inject); 36.9°C -> still off
    let o1 = ctl.engine.step_tick(&mk(1000, 15, 300));
    assert_eq!(o1.hw.hooks.shell_inject_val, None);
    let o2 = ctl.engine.step_tick(&mk(2000, 15, SHELL_GATE_ON_01C - 1));
    assert_eq!(o2.hw.hooks.shell_inject_val, None);
    // UFCS hits 37.0°C -> arms 36.0°C inject; stays armed inside hysteresis band (36.0°C)
    let o3 = ctl.engine.step_tick(&mk(3000, 15, SHELL_GATE_ON_01C));
    assert_eq!(o3.hw.hooks.shell_inject_val, Some(360));
    let o4 = ctl.engine.step_tick(&mk(4000, 15, 360));
    assert_eq!(o4.hw.hooks.shell_inject_val, Some(360));
    // UFCS cools to <=35.0°C -> releases inject
    let o5 = ctl.engine.step_tick(&mk(5000, 15, SHELL_GATE_OFF_01C));
    assert_eq!(o5.hw.hooks.shell_inject_val, None);

    // SVOOC (SVOOC_CV_ENABLE=1): 32.9°C -> off; 33.0°C -> on; 32.0°C -> stays on; 31.5°C -> off
    let s1 = ctl.engine.step_tick(&mk(6000, 14, SHELL_GATE_SVOOC_ON_01C - 1));
    assert_eq!(s1.hw.hooks.shell_inject_val, None);
    let s2 = ctl.engine.step_tick(&mk(7000, 14, SHELL_GATE_SVOOC_ON_01C));
    assert_eq!(s2.hw.hooks.shell_inject_val, Some(360));
    let s3 = ctl.engine.step_tick(&mk(8000, 14, 320));
    assert_eq!(s3.hw.hooks.shell_inject_val, Some(360));
    let s4 = ctl.engine.step_tick(&mk(9000, 14, SHELL_GATE_SVOOC_OFF_01C));
    assert_eq!(s4.hw.hooks.shell_inject_val, None);

    // Explicit SHELL_TEMP_INJECT=0 disables injection even at 43.5°C
    ctl.engine.cfg.shell_temp_inject = 0;
    let off = ctl.engine.step_tick(&mk(10_000, 15, 435));
    assert_eq!(off.hw.hooks.shell_inject_val, None);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_timer_reset_poll_debounce_and_plk110_burst_rejection() {
    let mk_o = |usb: Option<bool>, wired: Option<i64>, ct: i64, check_fb: bool, now_ms: u64| TrPollObs {
        usb_online: usb,
        wired_online: wired,
        charge_type: ct,
        check_fallback_proto: check_fb,
        now_ms,
    };
    // 1a. Single transient wired_online=0 (< 3.0s) while usb/online=1 (normal adapter hard reset)
    //     MUST NOT break; recovering to wired_online=1 clears offline timer.
    let mut tr = TimerResetPollTracker::new(1);
    for i in 0..6u64 {
        assert_eq!(
            tr.step(mk_o(Some(true), Some(0), 0, true, 1_000 + i * TR_POLL_STEP_MS)),
            TrPollBreak::Continue
        );
    }
    assert_eq!(tr.step(mk_o(Some(true), Some(1), 4, true, 2_500)), TrPollBreak::Continue);
    // 1a-bis. Transient fetch_valid_batt() == None (wired_online: None) with usb_online=Some(true)
    //         after 1 real drop edge MUST NOT falsely add a 2nd drop edge and trigger Hiccup!
    assert_eq!(tr.step(mk_o(Some(true), None, 0, false, 2_750)), TrPollBreak::Continue);
    assert_eq!(tr.step(mk_o(Some(true), Some(1), 4, true, 3_000)), TrPollBreak::Continue);
    // 1b. Second independent real 1->0 drop edge (PJZ110 TR#3 hiccup) immediately returns Hiccup
    //     so VOOC_DISABLE=1 / UFCS_DISABLE=1 is released before kernel state_keep switches!
    assert_eq!(tr.step(mk_o(Some(true), Some(0), 0, true, 3_250)), TrPollBreak::Hiccup);

    // 1c. Continuous wired_online=0 (or continuous fetch failure None) >= 3000ms breaks as Hiccup
    let mut tr_stuck = TimerResetPollTracker::new(1);
    assert_eq!(tr_stuck.step(mk_o(Some(true), Some(0), 0, true, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_stuck.step(mk_o(Some(true), Some(0), 0, true, 3_750)), TrPollBreak::Continue);
    assert_eq!(tr_stuck.step(mk_o(Some(true), Some(0), 0, true, 4_000)), TrPollBreak::Hiccup);
    let mut tr_none_stuck = TimerResetPollTracker::new(1);
    assert_eq!(tr_none_stuck.step(mk_o(Some(true), None, 0, false, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_none_stuck.step(mk_o(Some(true), None, 0, false, 4_000)), TrPollBreak::Hiccup);

    // 1d. True unplug (usb_online=Some(false) && wired_online=0/None) breaks on 2nd poll;
    //     missing usb_online breaks on 3rd poll.
    let mut tr_unp = TimerResetPollTracker::new(1);
    assert_eq!(tr_unp.step(mk_o(Some(false), None, 0, false, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_unp.step(mk_o(Some(false), None, 0, false, 1_250)), TrPollBreak::Unplug);
    let mut tr_none = TimerResetPollTracker::new(1);
    assert_eq!(tr_none.step(mk_o(None, Some(0), 0, true, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_none.step(mk_o(None, Some(0), 0, true, 1_250)), TrPollBreak::Continue);
    assert_eq!(tr_none.step(mk_o(None, Some(0), 0, true, 1_500)), TrPollBreak::Unplug);

    // 1e. Stable QC/PD (6/11/12) debounced for 1250ms: brief PD->UFCS C-to-C transition (<1.25s)
    //     does NOT break, while sustained QC2 (ct=11) breaks cleanly at >=1250ms; DCP(4) never breaks.
    let mut tr_fb = TimerResetPollTracker::new(1);
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 6, true, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 6, true, 2_000)), TrPollBreak::Continue);
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 4, true, 2_250)), TrPollBreak::Continue); // reset
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 11, true, 3_000)), TrPollBreak::Continue);
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 11, true, 4_000)), TrPollBreak::Continue);
    assert_eq!(tr_fb.step(mk_o(Some(true), Some(1), 11, true, 4_250)), TrPollBreak::FallbackProto);
    // Stage 2 (check_fallback_proto=false) never breaks on PD/QC
    let mut tr_s2 = TimerResetPollTracker::new(1);
    assert_eq!(tr_s2.step(mk_o(Some(true), Some(1), 6, false, 1_000)), TrPollBreak::Continue);
    assert_eq!(tr_s2.step(mk_o(Some(true), Some(1), 6, false, 5_000)), TrPollBreak::Continue);

    // 2. PLK110 120W replay pattern: 15s burst at 10.75A followed by 8.85A plateau must NOT trigger throttle
    let mut pt = SustainedPeakTracker::default();
    for s in 0..15u64 {
        pt.observe(BusMa(10_750), s * 1000);
    }
    for s in 15..=160u64 {
        pt.observe(BusMa(8850), s * 1000);
    }
    assert_eq!(pt.peak_ibus, BusMa(8850));
    assert!(!eval_timer_reset_throttle(
        BusMa(10_900),
        BusMa(10_900),
        BusMa(10_900),
        pt.peak_ibus,
        BusMa(8850),
    ));
}

#[test]
fn test_kernel_param_watchdog_compares_committed_last_hw_ma() {
    use crate::control::kernel_param_integrity_ok;

    // Uncommitted / cleared actuator (<=0) never triggers false FORCE_REARM
    assert!(kernel_param_integrity_ok(-1, Some("0")));
    assert!(kernel_param_integrity_ok(0, None));
    // Matches previously committed value even when new tick steps target up/down
    assert!(kernel_param_integrity_ok(3500, Some("3500")));
    // External overwrite / reset / missing sysfs param is caught
    assert!(!kernel_param_integrity_ok(3500, Some("0")));
    assert!(!kernel_param_integrity_ok(3500, Some("2500")));
    assert!(!kernel_param_integrity_ok(3500, None));
}

#[test]
fn test_ufcs_adapter_imax_and_oem_ocp_voters_respected() {
    use crate::control::parse_kernel_safety_votes;
    use crate::power::{cap_for_proto_req, ProtoCapReq};

    // 1. Respect ADAPTER_IMAX_VOTER without bypassing OEM OCP on 100W DTBO models
    let op13_100w = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 13_700,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 9100,
        ufcs_base_max: 9100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(op13_100w.cap_ma, 9100);

    // Native 120W models reporting higher adapter_imax & power_mw naturally reach 10900mA
    let op15_120w = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 120_000,
        cpa_mw: 120_000,
        ufcs_cap_max: 10_900,
        pps_cap_max: 5000,
        svooc_cap_max: 10_900,
        adapter_imax: 10_900,
        ufcs_base_max: 10_950,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(op15_120w.cap_ma, 10_900);

    // 1b. Power bank over-reporting 100W / ADAPTER_IMAX=10950 while UFCS PDO BASE_MAX_VOTER=4100:
    // UFCS must clamp to BASE_MAX_VOTER (4100mA); PPS/SVOOC paths must remain untouched.
    let pb_ufcs = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 10_950,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pb_ufcs.cap_ma, 4100);
    // Above 100W (>100_000 mW) still respects BASE_MAX_VOTER (pure PDO truth, no DTBO truncation)
    let pb_ufcs_hi = cap_for_proto_req(ProtoCapReq {
        chgtype: 15,
        adp_mw: 150_000,
        cpa_mw: 150_000,
        ufcs_cap_max: 13_700,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 9100,
        ufcs_base_max: 10_950,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pb_ufcs_hi.cap_ma, 10_950);
    // PPS & SVOOC ignore ufcs_base_max
    let pps_untouched = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 55_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 4100,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(pps_untouched.cap_ma, 5000);
    let svooc_untouched = cap_for_proto_req(ProtoCapReq {
        chgtype: 14,
        adp_mw: 100_000,
        cpa_mw: 100_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        adapter_imax: 4100,
        ufcs_base_max: 4100,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(svooc_untouched.cap_ma, 9100);

    // 2. OEM OCP safety voters (IBUS_OVER_VOTER, IBAT_OVER_VOTER, SVOOC_CURR_OCP_VOTER) are recognized,
    // while BASE_MAX_VOTER & ADAPTER_IMAX_VOTER are handled by power.rs and skipped here.
    let u_base_only = parse_kernel_safety_votes(
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\ten=1 v=10950\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\ten=1 v=4100\n",
    );
    assert!(u_base_only.vote.is_none());
    assert_eq!(u_base_only.malformed_lines, 0);

    let u_ocp = parse_kernel_safety_votes(
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\ten=1 v=9100\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\ten=1 v=4100\n\
         UFCS_CURR: IBUS_OVER_VOTER:\t\ten=1 v=2000\n",
    );
    assert_eq!(u_ocp.vote.as_ref().map(|v| v.voter.as_str()), Some("IBUS_OVER_VOTER"));
    assert_eq!(u_ocp.vote.as_ref().map(|v| v.limit), Some(BusMa(2000)));

    let u_ibat = parse_kernel_safety_votes("UFCS_CURR: IBAT_OVER_VOTER:\t\ten=1 v=0\n");
    assert_eq!(u_ibat.vote.as_ref().map(|v| v.voter.as_str()), Some("IBAT_OVER_VOTER"));
    assert!(u_ibat.vote.as_ref().is_some_and(|v| v.hard_stop));

    let v_ocp = parse_kernel_safety_votes("VOOC_CURR: SVOOC_CURR_OCP_VOTER:\t\ten=1 v=3000\n");
    assert_eq!(
        v_ocp.vote.as_ref().map(|v| v.voter.as_str()),
        Some("SVOOC_CURR_OCP_VOTER")
    );
    assert_eq!(v_ocp.vote.as_ref().map(|v| v.limit), Some(BusMa(3000)));

    // 3. recon.txt exports both ufcs_adapter_imax_line and ufcs_base_max_line side-by-side
    let (base, env) = make_temp_env("recon_ufcs_base_max");
    fs::write(
        env.vot_dir.join("UFCS_CURR/status"),
        "UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=10950\n\
         UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n\
         UFCS_CURR: effective=BASE_MAX_VOTER type=Min v=4100\n",
    )
    .unwrap();
    let recon = crate::device::run_recon(&env);
    assert!(
        recon.contains("ufcs_adapter_imax_line=UFCS_CURR: ADAPTER_IMAX_VOTER:\t\t\ten=1 v=10950\n"),
        "recon missing ufcs_adapter_imax_line: {}",
        recon
    );
    assert!(
        recon.contains("ufcs_base_max_line=UFCS_CURR: BASE_MAX_VOTER:\t\t\ten=1 v=4100\n"),
        "recon missing ufcs_base_max_line: {}",
        recon
    );
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_universal_cp_vbus_headroom_and_hw_trip_protection() {
    use crate::control::{
        cp_vbus_headroom_bounds, is_cp_vbus_in_11v_band, ControlOut, CvInput, HwTripDetector,
        HwTripObs, TickEvent, VoltageCvVoter,
    };
    use crate::webui::dispatch_webui;

    // 1. Fixed 11V rail VBUS headroom bounds (9780/9850mV); 20V & 0V/5V/spike are out of band
    assert_eq!(cp_vbus_headroom_bounds(), (9780, 9850));
    assert!(!is_cp_vbus_in_11v_band(0));
    assert!(!is_cp_vbus_in_11v_band(5150));
    assert!(is_cp_vbus_in_11v_band(6500));
    assert!(is_cp_vbus_in_11v_band(9850));
    assert!(!is_cp_vbus_in_11v_band(10_400));
    assert!(!is_cp_vbus_in_11v_band(10_980));
    assert!(!is_cp_vbus_in_11v_band(20_000));

    // 2. HwTripDetector: 11V rail spike + collapse (0V & GT7Pro partial collapse) & zero-FP gates
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 14);
    let mut det = HwTripDetector::default();
    let obs = |vbus_mv, vbat_mv, ibus, v_high_ok, now_ms| HwTripObs {
        vbus_mv,
        vbat_mv,
        ibat_ibus: BusMa(ibus),
        discharging: false,
        v_high_ok,
        saw_high_v: true,
        now_ms,
    };
    // Startup ibat=0 spike must NEVER fire
    assert!(det.observe(obs(8200, 3800, 0, true, 1000)).is_none());
    assert!(det.observe(obs(10_980, 3800, 0, true, 2000)).is_none());
    assert!(det.observe(obs(50, 3800, 0, false, 3000)).is_none());

    // GT8Pro mid-VBUS/mid-VBAT protocol switch drop (8535mV, 4197mV -> 8mV) must NEVER fire
    assert!(det.observe(obs(8535, 4197, 6784, true, 10_000)).is_none());
    assert!(det.observe(obs(8, 4198, 6799, false, 11_000)).is_none());

    // PKG110 11V rail spike (9935 -> 10991 -> 54mV) MUST fire
    assert!(det.observe(obs(9935, 4504, 7229, true, 20_000)).is_none());
    assert!(det.observe(obs(10_991, 4504, 7224, true, 21_000)).is_none());
    assert!(det.is_armed());
    let ev1 = det
        .observe(obs(54, 3889, 0, false, 22_000))
        .expect("11V spike + 0V drop must fire HwTripEvent");
    assert_eq!(ev1.pre_ibus, BusMa(7229));
    assert_eq!(ev1.spike_vbus_mv, 10_991);

    // GT7Pro 2S UFCS partial collapse (9113 -> 10945 -> 6965mV & 45mA) MUST also fire
    assert!(det.observe(obs(9113, 4546, 2646, true, 30_000)).is_none());
    assert!(det.observe(obs(10_945, 4548, 2403, true, 31_000)).is_none());
    let ev2 = det
        .observe(obs(6965, 4249, 45, true, 32_500))
        .expect("11V spike + 7V/45mA collapse must fire HwTripEvent");
    assert_eq!(ev2.pre_ibus, BusMa(2646));

    // Direct 0V drop without prior 11V open-circuit spike (e.g. normal unplug race) must NOT fire
    assert!(det.observe(obs(9620, 4450, 5800, true, 40_000)).is_none());
    assert!(
        det.observe(obs(80, 3920, 0, false, 41_000)).is_none(),
        "direct 0V without 11V open-circuit spike must not false-trigger HW_TRIP"
    );

    // 3. ov_soft_cap recovery MUST pause during bounded calm window and when `vbus >= vbus_warn - 120mV`
    let mut cv = VoltageCvVoter::default();
    cv.record_protection_cut(BusMa(5500), false, 1000);
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4350), CellMa(4500), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4360), CellMa(4550), CellSeries::S2, true, 2000);
    let step_at_vbus = |cv: &mut VoltageCvVoter, vbus: i64, now_ms: u64, gg: &GaugeTracker| {
        cv.step(&CvInput {
            cfg: &cfg,
            eff: &eff,
            gauge: gg,
            proto: FastProto::Svooc,
            has_ufcs_pr: false,
            pacer_step_ma: 100,
            series: CellSeries::S2,
            vbat: CellMv(4360),
            vbus_mv: vbus,
            vbus_warn_mv: 0,
            ibat_ibus: BusMa(4550),
            soc: 40,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            kernel_safety: None,
            now_ms,
            dt_ms: 1000,
            target: BusMa(5500),
            last_written: BusMa(5500),
            cool_mode: false,
        })
    };
    // Within 4.5s calm window (now_ms=2000, 3000 < 5500), recovery is paused
    let _ = step_at_vbus(&mut cv, 9000, 2000, &g);
    g.update_sample(CellMv(4365), CellMa(4560), CellSeries::S2, true, 3000);
    let _ = step_at_vbus(&mut cv, 9000, 3000, &g);
    assert_eq!(
        cv.ov_soft_cap,
        Some(BusMa(5500)),
        "bounded calm window must pause ov_soft_cap recovery"
    );

    // After calm expires (now_ms=7000, 8000), vbus=9790 >= vbus_warn(9780) still blocks both upward raise and recovery
    g.update_sample(CellMv(4370), CellMa(4570), CellSeries::S2, true, 7000);
    let out_warn = step_at_vbus(&mut cv, 9790, 7000, &g);
    assert_eq!(out_warn.adjust, 0, "vbus >= vbus_warn must freeze upward raise");
    g.update_sample(CellMv(4375), CellMa(4580), CellSeries::S2, true, 8000);
    let _ = step_at_vbus(&mut cv, 9790, 8000, &g);
    assert_eq!(
        cv.ov_soft_cap,
        Some(BusMa(5500)),
        "vbus near warn must pause ov_soft_cap recovery"
    );

    // reset_after_timer_reset clears HwTripDetector armed state
    let _ = cv.hw_trip.observe(obs(9600, 4450, 4000, true, 9000));
    let _ = cv.hw_trip.observe(obs(10_980, 4450, 4000, true, 10_000));
    assert!(cv.hw_trip.is_armed());
    cv.reset_after_timer_reset(&eff, CellMv(4100), 11_000);
    assert!(!cv.hw_trip.is_armed());

    // 4. ControlEngine end-to-end: 20V immune, CP_HEADROOM step-down + 500ms fast poll,
    //    and 2x HW_TRIP persists derated ovp_cap_ma across BUS_DROP.
    let (base, env) = make_temp_env("cp_headroom_hw_trip");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "SVOOC_CV_ENABLE=1\nVOOC_ENABLE=1\nSVOOC_CAP_MAX=7300\n").unwrap();

    let sv_ok = Some(crate::control::SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 10,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let mut ctl = Controller::new(env.clone());
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 30,
            vbat_mv,
            ibat_ma,
            batt_temp: 390,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // Engage and verify 20V rail never triggers CP_HEADROOM
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4050, 8000, 9000));
    let out_20v = ctl.engine.step_tick(&mk_obs(2000, 4100, 12_000, 20_000));
    assert!(
        !out_20v
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM" || r.note == "HW_TRIP")),
        "20V rail must not trigger 11V CP_HEADROOM or HW_TRIP"
    );

    // Fast polling (500ms) when vbus >= vbus_warn - 180 (9600mV) even while vbat < warn
    let out_fast = ctl.engine.step_tick(&mk_obs(3000, 4350, 11_000, 9650));
    assert_eq!(out_fast.sleep_ms, 500, "near-warn VBUS must accelerate poll to 500ms");

    // Proactive CP_HEADROOM step-down at vbus=9860 >= 9850mV
    let out_cp = ctl.engine.step_tick(&mk_obs(4000, 4440, 12_000, 9860));
    assert!(
        out_cp
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Csv(r) if r.note == "CP_HEADROOM")),
        "vbus=9860mV must trigger proactive CP_HEADROOM step-down"
    );
    assert!(matches!(out_cp.hw.control, ControlOut::Active { bus_ma, .. } if bus_ma < 6000));

    // Episode 1 & 2 HW_TRIP -> persists derated ovp_cap_ma into SessionMemory
    let _ = ctl.engine.step_tick(&mk_obs(6000, 4460, 11_000, 9750));
    let _ = ctl.engine.step_tick(&mk_obs(7000, 4460, 11_000, 10_990));
    let out_t1 = ctl.engine.step_tick(&mk_obs(8000, 3900, 0, 54));
    assert!(out_t1.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "HW_TRIP")));
    assert!(ctl.engine.target_ma() <= 4700, "1st HW_TRIP must derate to ~85% of 5500mA, got {}", ctl.engine.target_ma());

    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4420, 9000, 9600));
    let _ = ctl.engine.step_tick(&mk_obs(16_000, 4420, 9000, 10_985));
    let out_t2 = ctl.engine.step_tick(&mk_obs(17_000, 3910, 0, 62));
    assert!(
        out_t2.events.iter().any(|e| matches!(e, TickEvent::Csv(r) if r.note == "HW_TRIP")),
        "2nd HW_TRIP must emit HW_TRIP cut"
    );
    assert!(
        ctl.engine.session.ovp_cap_ma.is_some_and(|c| c.0 <= 3900),
        "2nd HW_TRIP must persist derated cap into SessionMemory.ovp_cap_ma, got {:?}",
        ctl.engine.session.ovp_cap_ma
    );
    assert!(ctl.engine.session.conservative_cell);

    // WebUI csv_read counts HW_TRIP under PROTECT_HITS
    let csv_name = "cvchg-run-1799999998.csv";
    let csv_body = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
1799999998.0,init,,,,,,,start series=1S\n\
1799999998.5,35,4460,11000,390,9860,14,5600,CP_HEADROOM\n\
1799999999.0,35,3900,0,390,54,14,4700,HW_TRIP\n";
    fs::create_dir_all(&env.log_dir).unwrap();
    fs::write(env.log_dir.join(csv_name), csv_body).unwrap();
    let (rc, wout) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
    assert_eq!(rc, 0, "{}", wout);
    assert!(wout.contains("PROTECT_HITS=1\n"), "HW_TRIP must count in PROTECT_HITS:\n{}", wout);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_high_soc_coarse_lead_guards_and_calm_ocv_failsafe_recover() {
    use crate::control::{ControlOut, CvInput, TickEvent, VoltageCvVoter};

    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15); // sp=4560, warn=4500, stop=4530

    let step_cv = |cv: &mut VoltageCvVoter,
                   g: &GaugeTracker,
                   proto: FastProto,
                   series: CellSeries,
                   vbat: i64,
                   ibat_ibus: i64,
                   soc: i64,
                   now_ms: u64,
                   target: i64| {
        cv.step(&CvInput {
            cfg: &cfg,
            eff: &eff,
            gauge: g,
            proto,
            has_ufcs_pr: false,
            pacer_step_ma: proto.fine_step_ma(),
            series,
            vbat: CellMv(vbat),
            vbus_mv: 9200,
            vbus_warn_mv: 0,
            ibat_ibus: BusMa(ibat_ibus),
            soc,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(7300),
            tfg_protect: None,
            thermal_ceil: BusMa(7300),
            kernel_safety: None,
            now_ms,
            dt_ms: 1000,
            target: BusMa(target),
            last_written: BusMa(target),
            cool_mode: false,
        })
    };

    // 1. Unchanged gauge frame (`!g.fresh`) near warn / high SOC must NOT jump blindly on UFCS
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4440), CellMa(3500), CellSeries::S1, true, 1000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 2000);
    g.update_sample(CellMv(4465), CellMa(3600), CellSeries::S1, true, 3000); // !fresh, !stale
    assert!(!g.fresh && !g.stale && g.seen_fresh);
    let mut cv = VoltageCvVoter::default();
    let out_unfresh = step_cv(&mut cv, &g, FastProto::Ufcs, CellSeries::S1, 4465, 1800, 70, 3000, 2000);
    assert_eq!(
        out_unfresh.target_current,
        BusMa(2000),
        "unchanged gauge frame near warn/high SOC must hold steady until fresh gauge feedback"
    );

    // 2. 1S high-SOC UFCS lead headroom cap (max +350mA bus over ibat_ibus) prevents runaway pre-command
    g.update_sample(CellMv(4390), CellMa(3800), CellSeries::S1, true, 5000);
    let mut cv_lead = VoltageCvVoter::default();
    // ibat_ibus=1900, target=2100 -> remaining lead = 1900 + 350 - 2100 = 150mA (not +500mA)
    let out_lead = step_cv(&mut cv_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 5000, 2100);
    assert!(
        out_lead.target_current.0 > 2100 && out_lead.target_current.0 <= 2250,
        "1S high-SOC UFCS step must respect +350mA bus lead cap (<=2250), got {}",
        out_lead.target_current.0
    );
    // When target already exceeds ibat_ibus + 350mA, raise is suppressed completely
    let out_over = step_cv(&mut cv_lead, &g, FastProto::Ufcs, CellSeries::S1, 4390, 1900, 71, 6000, 2500);
    assert_eq!(
        out_over.target_current,
        BusMa(2500),
        "target already ahead of 1S lead cap must not raise further"
    );

    // 4. High-SOC FAILSAFE_HOLD calm-OCV recovery: resting OCV 4235mV (> 4200mV) recovers after 5s zero current
    let (base, env) = make_temp_env("calm_ocv_recover");
    configure_mock_hw(&env, PKX110_HW);
    let _ = fs::remove_file(&env.conf_path);
    let mut ctl = Controller::new(env.clone());
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 72,
            vbat_mv,
            ibat_ma,
            batt_temp: 365,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4350, 4500, 9200));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4595, 5800, 9450)); // instant failsafe latch
    assert!(ctl.engine.is_failsafe_latched());

    // Active current (ibat=1400 > 50) at 4235mV must NOT start calm timer
    let _ = ctl.engine.step_tick(&mk_obs(3000, 4235, 1400, 5200));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4450mV (> warn 4490 - 60 = 4430mV) must NOT recover in 5s
    let _ = ctl.engine.step_tick(&mk_obs(4000, 4450, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(10_000, 4450, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched());

    // Zero current at 4380mV (<= 4430mV, realistic ~90% SOC OCV): stays latched at +4s, recovers cleanly at +5s
    let _ = ctl.engine.step_tick(&mk_obs(11_000, 4380, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(15_000, 4380, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched(), "must wait full 5s calm window");
    let out_rec = ctl.engine.step_tick(&mk_obs(16_000, 4380, 0, 5000));
    assert!(!ctl.engine.is_failsafe_latched(), "calm-OCV must recover after 5s zero-current rest");
    assert!(
        out_rec.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("calm_ocv"))),
        "recovery log must report calm_ocv"
    );
    assert!(matches!(out_rec.hw.control, ControlOut::Released { .. }));

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_hook_gates_zero_leak_on_5v_dcp_pd_and_post_full_trickle() {
    use crate::control::SvoocStat;

    let (base, env) = make_temp_env("hook_gates_zero_leak");
    configure_mock_hw(&env, PKG110_HW);
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 3u32.to_be_bytes()).unwrap();
    fs::write(&env.conf_path, "VOOC_ENABLE=1\nSHELL_TEMP_INJECT=1\n").unwrap();

    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let mut ctl = Controller::new(env.clone());

    let mk = |now_ms: u64, ct: i64, vbus: i64, temp: i64, soc: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: soc,
            vbat_mv: 4200,
            ibat_ma: 1500,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // 1. Steady 5V DCP (<41°C) must NOT arm warm / svooc_warm / shell_inject
    let o_dcp = ctl.engine.step_tick(&mk(1000, 4, 5150, 385, 50));
    assert!(!o_dcp.hw.hooks.warm && !o_dcp.hw.hooks.svooc_warm);
    assert_eq!(o_dcp.hw.hooks.shell_inject_val, None);

    // 2. 18W PD (type=6) even at 43.0°C must NOT leak warm / svooc_warm / shell_inject
    let o_pd = ctl.engine.step_tick(&mk(2000, 6, 9000, 430, 50));
    assert!(!o_pd.hw.hooks.warm && !o_pd.hw.hooks.svooc_warm);
    assert_eq!(o_pd.hw.hooks.shell_inject_val, None);

    // 3. Post-100% 5V trickle (DCP 5.15V & SVOOC 5.15V) must NOT arm warm / svooc_warm / shell_inject
    let o_full_dcp = ctl.engine.step_tick(&mk(3000, 4, 5150, 440, 100));
    assert!(!o_full_dcp.hw.hooks.warm && !o_full_dcp.hw.hooks.svooc_warm);
    assert_eq!(o_full_dcp.hw.hooks.shell_inject_val, None);

    let o_full_sv = ctl.engine.step_tick(&mk(4000, 14, 5150, 440, 100));
    assert!(!o_full_sv.hw.hooks.warm && !o_full_sv.hw.hooks.svooc_warm);
    assert_eq!(o_full_sv.hw.hooks.shell_inject_val, None);

    // 4. Hot cold-plug SVOOC pre-neg (DCP 5V at 45.5°C, soc=50) DOES pre-arm svooc_warm & shell_inject
    let o_hot = ctl.engine.step_tick(&mk(5000, 4, 5150, 455, 50));
    assert!(o_hot.hw.hooks.svooc_warm);
    assert_eq!(o_hot.hw.hooks.shell_inject_val, Some(360));

    // 5. desired_hw(&self) purity: repeated calls return identical snapshots without mutating state
    let hw_a = ctl.engine.desired_hw(None, sv_ok.as_ref(), None, true, false);
    let hw_b = ctl.engine.desired_hw(None, sv_ok.as_ref(), None, true, false);
    assert_eq!(hw_a, hw_b);

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_adsp_vooc_assist_tfg_guard_ocp_and_vooc_curr_nodes() {
    use crate::control::{KernelSafetyParseResult, KernelSafetyVote, TfgStat};
    use crate::control::{ControlOut, TickEvent};

    let (base, env) = make_temp_env("adsp_tfg_ocp_nodes");
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), 1u32.to_be_bytes()).unwrap();
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(
        env.vot_dir.join("VOOC_CURR/status"),
        "VOOC_CURR: SVOOC_CURR_OCP_VOTER:\t\ten=1 v=3000\nVOOC_CURR: effective=SVOOC_CURR_OCP_VOTER type=Min v=3000\n",
    )
    .unwrap();
    fs::write(&env.conf_path, "THERMAL_TARGET=480\nVOOC_ENABLE=1\n").unwrap();

    // 1. webui nodes exposes VOOC_CURR when present
    let (rc_n, nodes_out) = dispatch_webui(&env, &["nodes".into()]);
    assert_eq!(rc_n, 0);
    assert!(nodes_out.contains("FAV=VOOC_CURR|0|0\n"), "{}", nodes_out);
    assert!(nodes_out.contains("EFF=VOOC_CURR|"), "{}", nodes_out);

    // 2. AdspVoocAssist enforces TfgGuardState & SVOOC_CURR_OCP_VOTER
    let mut ctl = Controller::new(env.clone());
    let mk = |now_ms: u64, tfg_t: i64, seq: u32, ks_ma: Option<i64>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        tfg_stat: Some(TfgStat {
            ok: true,
            temp_01c: Temp01C(tfg_t),
            seq,
        }),
        kernel_safety: KernelSafetyParseResult {
            vote: ks_ma.map(|ma| KernelSafetyVote {
                voter: "SVOOC_CURR_OCP_VOTER".to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 35,
            vbat_mv: 4180,
            ibat_ma: 8500,
            batt_temp: 370,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    let o1 = ctl.engine.step_tick(&mk(1000, 680, 1, None));
    // Ceiling-safe quantization: type=2 VOOC_CURR snaps 9100 -> 9000 mA (prevents kernel round-UP to 9500 mA!)
    assert_eq!(o1.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 9000 });
    let snap_adsp = ctl.engine.state_snapshot();
    assert_eq!(snap_adsp.phase, "adsp_assist");
    assert_eq!(snap_adsp.target_ma, 9000, "AdspVoocAssist state_snapshot target_ma must match vooc_curr_ma");
    assert_eq!(snap_adsp.ceiling_ma, 9100);

    // recon includes VOOC_CURR and legacy C14/C15 SVOOC fallback symbols
    let recon_txt = crate::device::run_recon(&env);
    assert!(recon_txt.contains("VOOC_CURR=ok"), "recon must report VOOC_CURR:\n{}", recon_txt);
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_query_temp_range"));
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_get_temp_range"));
    assert!(crate::device::OPLUS_CHG_V2_SYMS.contains(&"oplus_vooc_is_allow_fast_chg"));

    // Hot T_FG ramp (74.0°C -> 77.5°C) must engage TFG_PROTECT and pull VOOC_CURR well below 9100mA
    let mut saw_tfg_log = false;
    let mut last_ma = 9100i64;
    for step in 1..=8u64 {
        let out = ctl.engine.step_tick(&mk(1000 + step * 1000, 735 + (step as i64) * 5, 1 + step as u32, None));
        if out.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TFG_PROTECT on"))) {
            saw_tfg_log = true;
        }
        if let ControlOut::AdspAssist { vooc_curr_ma } = out.hw.control {
            last_ma = vooc_curr_ma;
        }
    }
    assert!(saw_tfg_log, "AdspVoocAssist must engage TfgGuardState when T_FG rises");
    assert!(last_ma < 7500, "T_FG guard must derate ADSP VOOC_CURR below 7500mA, got {}", last_ma);

    // SVOOC_CURR_OCP_VOTER=3000mA must hard-cap ADSP VOOC_CURR <= 3000mA
    let o_ocp = ctl.engine.step_tick(&mk(12_000, 680, 20, Some(3000)));
    assert_eq!(o_ocp.hw.control, ControlOut::AdspAssist { vooc_curr_ma: 3000 });

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_shell_inject_state_matrix_and_failsafe_high_soc_30s_handover() {
    use crate::control::{ControlOut, TickEvent};

    // 1. WebUI SHELL_INJECT_STATE & SHELL_INJECT_GATE_TEMP semantic matrix
    let (base, env) = make_temp_env("shell_state_and_30s_rest");
    // Unplugged (wired_online=0, charge_type=0)
    fs::write(
        &env.content_file,
        ",320,310,4100,4098,100,60,60,0,0,0,0,0,60,0,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_unplug) = dispatch_webui(&env, &["status".into()]);
    assert!(s_unplug.contains("SHELL_INJECT_STATE=unplugged\n"), "{}", s_unplug);

    // UFCS below 37.0°C -> standby with gate 370
    fs::write(
        &env.content_file,
        ",340,330,4200,4198,-5000,60,60,1,15,0,4000,9500,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_ufcs) = dispatch_webui(&env, &["status".into()]);
    assert!(s_ufcs.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_ufcs);
    assert!(s_ufcs.contains("SHELL_INJECT_GATE_TEMP=370\n"), "{}", s_ufcs);

    // SVOOC without AP/ADSP SVOOC capability -> idle_proto; with ADSP VOOC_CURR -> standby with gate 330
    fs::write(
        &env.content_file,
        ",310,300,4200,4198,-5000,60,60,1,14,0,4000,9200,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_sv_nocap) = dispatch_webui(&env, &["status".into()]);
    assert!(s_sv_nocap.contains("SHELL_INJECT_STATE=idle_proto\n"), "{}", s_sv_nocap);

    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(
        env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        1u32.to_be_bytes(),
    )
    .unwrap();
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    let (_, s_sv) = dispatch_webui(&env, &["status".into()]);
    assert!(s_sv.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_sv);
    assert!(s_sv.contains("SHELL_INJECT_GATE_TEMP=330\n"), "{}", s_sv);

    // Non-fastchg 5V DCP (type=4, normal temp <41°C) -> idle_proto; hot cold-plug DCP (>=41°C) -> standby
    fs::write(
        &env.content_file,
        ",340,330,4200,4198,-1500,60,60,1,4,0,1500,5100,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_dcp) = dispatch_webui(&env, &["status".into()]);
    assert!(s_dcp.contains("SHELL_INJECT_STATE=idle_proto\n"), "{}", s_dcp);

    fs::write(
        &env.content_file,
        ",425,410,4200,4198,-1500,60,60,1,4,0,1500,5100,60,1,4500,6000,3000,1,98,3800,5900\n",
    )
    .unwrap();
    let (_, s_hot_dcp) = dispatch_webui(&env, &["status".into()]);
    assert!(s_hot_dcp.contains("SHELL_INJECT_STATE=standby\n"), "{}", s_hot_dcp);

    // Active injection -> active (marker + thermal_zone42/temp match 36000mC)
    let tz42 = env.thermal_root.join("thermal_zone42");
    fs::write(env.shell_inject_file(), "360\n").unwrap();
    fs::write(tz42.join("temp"), "36000\n").unwrap();
    let (_, s_act) = dispatch_webui(&env, &["status".into()]);
    assert!(s_act.contains("SHELL_INJECT_STATE=active\n"), "{}", s_act);
    let _ = fs::remove_file(env.shell_inject_file());
    fs::write(tz42.join("temp"), "33000\n").unwrap();

    // Explicit SHELL_TEMP_INJECT=0 -> off
    fs::write(&env.conf_path, "SHELL_TEMP_INJECT=0\n").unwrap();
    let (_, s_off) = dispatch_webui(&env, &["status".into()]);
    assert!(s_off.contains("SHELL_INJECT_STATE=off\n"), "{}", s_off);

    // 1b. SHELL_INJECT rearm log deduplication (MTK horae 12s overwrite throttling)
    {
        use crate::control::{
            ShellInjectLogAction, ShellInjectTracker, SHELL_INJECT_REARM_LOG_INTERVAL_MS,
        };
        let mut tracker = ShellInjectTracker::default();
        assert_eq!(tracker.record_write(360, 1_000), ShellInjectLogAction::On);
        assert_eq!(tracker.rearm_count, 0);
        // 1st external overwrite -> log immediately as Rearm(1)
        assert_eq!(tracker.record_write(360, 13_000), ShellInjectLogAction::Rearm(1));
        // Subsequent 12s overwrites within 5-minute throttle window -> Silent while counting
        assert_eq!(tracker.record_write(360, 25_000), ShellInjectLogAction::Silent);
        assert_eq!(
            tracker.record_write(360, 13_000 + SHELL_INJECT_REARM_LOG_INTERVAL_MS - 1),
            ShellInjectLogAction::Silent
        );
        assert_eq!(tracker.rearm_count, 3);
        // Once throttle window elapses -> emit periodic summary Rearm(4)
        assert_eq!(
            tracker.record_write(360, 13_000 + SHELL_INJECT_REARM_LOG_INTERVAL_MS),
            ShellInjectLogAction::Rearm(4)
        );
        // Unplug / clear_hooks() returns accumulated count and resets cleanly
        assert_eq!(tracker.clear(), 4);
        assert!(!tracker.is_active());
        assert_eq!(tracker.rearm_count, 0);
        // Re-activate and change target value -> emit On and reset rearm counter
        assert_eq!(tracker.record_write(360, 350_000), ShellInjectLogAction::On);
        assert_eq!(tracker.record_write(360, 362_000), ShellInjectLogAction::Rearm(1));
        assert_eq!(tracker.record_write(380, 400_000), ShellInjectLogAction::On);
        assert_eq!(tracker.rearm_count, 0);
        assert_eq!(tracker.last_rearm_log_ms, 0);
    }

    // 2. High-SOC 30s resting FAILSAFE_HOLD handover (prevents late-CV deadlock when OCV > warn-60mV)
    configure_mock_hw(&env, PKX110_HW);
    let _ = fs::remove_file(&env.conf_path);
    let mut ctl = Controller::new(env.clone());
    let mk_obs = |now_ms: u64, vbat_mv: i64, ibat_ma: i64, vbus_mv: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus_mv,
            ui_soc: 94,
            vbat_mv,
            ibat_ma,
            batt_temp: 360,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = ctl.engine.step_tick(&mk_obs(1000, 4460, 2200, 9200));
    let _ = ctl.engine.step_tick(&mk_obs(2000, 4595, 2200, 9200)); // instant failsafe latch
    assert!(ctl.engine.is_failsafe_latched());

    // PKX110: warn=4490 -> calm_vbat_max=4430, stop=4520 -> rest_vbat_max=4490.
    // Resting OCV=4470mV at 94% SOC stays latched for 29s, then cleanly hands over to stock at 30s!
    let _ = ctl.engine.step_tick(&mk_obs(10_000, 4470, 0, 5000));
    let _ = ctl.engine.step_tick(&mk_obs(39_000, 4470, 0, 5000));
    assert!(ctl.engine.is_failsafe_latched(), "must wait full 30s before high_soc_rest handover");
    let out_ho = ctl.engine.step_tick(&mk_obs(40_000, 4470, 0, 5000));
    assert!(!ctl.engine.is_failsafe_latched(), "30s quiescent rest must unlock CHG_DISABLE");
    assert!(!out_ho.hw.chg_disable);
    assert!(matches!(out_ho.hw.control, ControlOut::Released { .. }));
    assert!(
        out_ho.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("high_soc_rest"))),
        "handover log must report high_soc_rest"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_timer_reset_strategy_isolation_fault_guards_and_renego_deadlock_fix() {
    use crate::control::{
        KernelSafetyParseResult, KernelSafetyVote, SvoocSoftExitTracker, SvoocStat, TrVerify,
        TrVerifyOutcome, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS,
    };
    use crate::control::{eval_timer_reset_poll, TickEvent, TimerResetPoll, TimerResetStrategy};
    use crate::device::PlatformCaps;
    use crate::sys::read_trimmed;

    // 0. FastProto declarative strategy invariants (UFCS=MmiPulse, SVOOC=VoocDisableCycle, PPS=None)
    assert_eq!(FastProto::Ufcs.timer_reset_strategy(), TimerResetStrategy::MmiPulse);
    assert_eq!(FastProto::Svooc.timer_reset_strategy(), TimerResetStrategy::VoocDisableCycle);
    assert_eq!(FastProto::Pps.timer_reset_strategy(), TimerResetStrategy::None);
    assert!(FastProto::Ufcs.supports_timer_reset());
    assert!(FastProto::Svooc.supports_timer_reset());
    assert!(!FastProto::Pps.supports_timer_reset());
    assert_eq!(FastProto::Ufcs.tr_isolate_protos(), &[FastProto::Svooc]);
    assert_eq!(FastProto::Svooc.tr_isolate_protos(), &[FastProto::Ufcs, FastProto::Pps]);
    assert_eq!(FastProto::Pps.tr_isolate_protos(), &[]);
    assert!(FastProto::Ufcs.is_tr_crosstalk(14));
    assert!(!FastProto::Ufcs.is_tr_crosstalk(8));
    assert!(FastProto::Svooc.is_tr_crosstalk(15));
    assert!(FastProto::Svooc.is_tr_crosstalk(8));
    assert!(!FastProto::Svooc.is_tr_crosstalk(14));

    // Pure stateful Stage 2 soft-exit tracker tests (deterministic virtual clock, no sleep):
    let mk_b = |ct: i64, vbus: i64, st: Option<bool>, chg: Option<bool>, keep: Option<bool>| {
        BatteryLog {
            wired_online: 1,
            charge_type: ct,
            wired_vbus_mv: vbus,
            vooc_started: st,
            vooc_charging: chg,
            vooc_online_keep: keep,
            ..Default::default()
        }
    };
    // Classic path: ct != 14 && vbus < 6000
    assert!(SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(2, 4900, None, None, None), 100));
    assert!(SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(6, 5100, None, None, None), 100));
    assert!(!SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(14, 4900, None, None, None), 100));
    assert!(!SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS).step(&mk_b(2, 6500, None, None, None), 5000));
    // PKJ110 vooc_online_keep soft-exit path: ct stays 14 while vbus < 6V, keep 1 -> 0
    let mut t_keep = SvoocSoftExitTracker::new(Some(true), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_keep.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 1000));
    assert!(!t_keep.step(&mk_b(14, 8600, Some(false), Some(false), Some(false)), 2000));
    assert!(t_keep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 2500));
    // Never observed keep=true -> keep=false alone must wait fallback_ms
    let mut t_nokeep = SvoocSoftExitTracker::new(Some(false), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 1000));
    assert!(!t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 4499));
    assert!(t_nokeep.step(&mk_b(14, 5153, Some(false), Some(false), Some(false)), 4500));
    // Sustained low-VBUS fallback (>=3.5s) when vooc_* columns are missing or keep stays 1
    let mut t_none = SvoocSoftExitTracker::new(None, SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_none.step(&mk_b(14, 5153, None, None, None), 1000));
    assert!(!t_none.step(&mk_b(14, 5153, None, None, None), 4499));
    assert!(t_none.step(&mk_b(14, 5153, None, None, None), 4500));
    // Fallback timer must NOT accumulate while vooc_started or vooc_charging is still true
    let mut t_active = SvoocSoftExitTracker::new(Some(true), SVOOC_EXIT_LOW_VBUS_FALLBACK_MS);
    assert!(!t_active.step(&mk_b(14, 5153, Some(true), Some(false), Some(true)), 1000));
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(true), Some(true)), 5000));
    // Only once both clear at t=6000 does the 3.5s fallback clock start -> ready at t=9500
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 6000));
    assert!(!t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 9499));
    assert!(t_active.step(&mk_b(14, 5153, Some(false), Some(false), Some(true)), 9500));

    let caps_all = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_ap_voocphy: true,
        ..Default::default()
    };
    // Symmetric poll evaluator: UFCS vs SVOOC (including ap_seen & PPS/UFCS crosstalk)
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 15, 9200, 0, 0, &caps_all), TimerResetPoll::Renegotiated);
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 15, 5100, 0, 0, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Ufcs, 14, 9200, 0, 0, &caps_all), TimerResetPoll::CompetingProto);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 9100, 101, 100, &caps_all), TimerResetPoll::Renegotiated);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 9100, 100, 100, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 14, 6800, 105, 100, &caps_all), TimerResetPoll::Continue);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 15, 9200, 105, 100, &caps_all), TimerResetPoll::CompetingProto);
    assert_eq!(eval_timer_reset_poll(FastProto::Svooc, 8, 9200, 105, 100, &caps_all), TimerResetPoll::CompetingProto);

    // 1. TrVerify matrix: 40s no-recovery latch, 3-tick relapse debounce, own-limit cancel, 60s pass, 8s startup grace
    let mut v_norec = TrVerify::new(BusMa(9000), 1000);
    assert!(v_norec.in_startup_grace(8_999));
    assert!(!v_norec.in_startup_grace(9_000));
    assert_eq!(v_norec.step(39_000, BusMa(7200), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_norec.step(41_000, BusMa(7200), false, false), TrVerifyOutcome::LatchFailed("no_recovery_40s"));

    let mut v_rel = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_rel.step(15_000, BusMa(8500), false, false), TrVerifyOutcome::Pending);
    assert!(!v_rel.in_startup_grace(15_000));
    assert_eq!(v_rel.step(20_000, BusMa(7200), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(21_000, BusMa(7200), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(22_000, BusMa(8500), false, false), TrVerifyOutcome::Pending); // glitch cleared
    assert_eq!(v_rel.step(30_000, BusMa(7200), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(31_000, BusMa(7200), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_rel.step(32_000, BusMa(7200), false, false), TrVerifyOutcome::LatchFailed("relapse_under_60s"));

    let mut v_cancel = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_cancel.step(10_000, BusMa(6000), true, false), TrVerifyOutcome::Cancelled);

    let mut v_ok = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_ok.step(15_000, BusMa(8100), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_ok.step(74_000, BusMa(8900), false, false), TrVerifyOutcome::Pending);
    assert_eq!(v_ok.step(75_000, BusMa(8900), false, false), TrVerifyOutcome::Passed);

    // Slow-ramp pause suspends 40s countdown while controller ramps slowly, with 180s total cap -> Cancelled
    let mut v_slow = TrVerify::new(BusMa(9000), 1000);
    assert_eq!(v_slow.step(55_000, BusMa(5000), false, true), TrVerifyOutcome::Pending);
    assert_eq!(v_slow.active_recovery_ms, 0);
    assert_eq!(v_slow.step(180_999, BusMa(7500), false, true), TrVerifyOutcome::Pending);
    assert_eq!(v_slow.step(181_000, BusMa(7500), false, true), TrVerifyOutcome::Cancelled);

    let (base, mut env) = make_temp_env("svooc_vooc_disable_tr");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 2u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKJ110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();

    // 2. REAL (dry_run=false) multi-node atomic isolation & clean_unplug_exit cleanup recovery
    let mut ctl_io = Controller::new(env.clone());
    ctl_io.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_io.temp_isolate_disable_node("VOOC_DISABLE"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("1"));
    // Stage 3 single release clears only VOOC_DISABLE while keeping UFCS/PPS isolated
    assert!(ctl_io.release_single_temp_disable("VOOC_DISABLE"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("1"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    // Re-hold VOOC_DISABLE and simulate unplug exit mid-Stage-2: restore_temp_proto_disable clears all 3
    assert!(ctl_io.temp_isolate_disable_node("VOOC_DISABLE"));
    ctl_io.engine.clean_unplug_exit = true;
    ctl_io.restore_temp_proto_disable();
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));

    // Respect user-disabled protocol (PPS_ENABLE=0 stays disabled after restore)
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=0\nTIMER_RESET_ENABLE=1\n").unwrap();
    let mut ctl_dis = Controller::new(env.clone());
    assert!(crate::sys::set_disable_node(&env, "PPS_DISABLE", 1));
    ctl_dis.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_dis.temp_isolate_disable_node("VOOC_DISABLE"));
    ctl_dis.restore_temp_proto_disable();
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("1"));
    assert!(crate::sys::set_disable_node(&env, "PPS_DISABLE", 0));

    // 3. SVOOC gates: cp_fault>0, vphy_warm_act=0 @ >=43.0°C block TR; healthy 9A->7.2A fires;
    //    renego=0 immediately exits Active -> Idle and latches session.
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();
    env.dry_run = true;
    let sv_base = SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 25,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        vphy_warm_act: true,
        txbuff_ok: true,
        ..Default::default()
    };
    let mut ctl_sv = Controller::new(env.clone());
    let mk_sv = |now_ms: u64, ibat: i64, temp: i64, st: SvoocStat| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        svooc_stat: Some(st),
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4420,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 8900, 420, sv_base));
        ctl_sv.apply_tick_output(out);
    }
    let sv_fault = SvoocStat { cp_fault: 35, ..sv_base };
    for sec in 176u64..=179 {
        let out = ctl_sv.engine.step_tick(&mk_sv(sec * 1000, 2400, 420, sv_fault));
        assert!(!out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))));
    }
    let sv_no_vphy = SvoocStat { vphy_warm_act: false, ..sv_base };
    let mut ctl_sv_ok = Controller::new(env.clone());
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl_sv_ok.engine.step_tick(&mk_sv(sec * 1000, 8900, 420, sv_base));
        ctl_sv_ok.apply_tick_output(out);
    }
    for sec in 180u64..=183 {
        let out = ctl_sv_ok.engine.step_tick(&mk_sv(sec * 1000, 7200, 435, sv_no_vphy));
        assert!(
            !out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))),
            "vphy_warm_act=0 at 43.5C must block SVOOC Timer Reset"
        );
    }
    // Re-trigger healthy SVOOC TR at 42.0C (even without vphy_warm_act) and simulate renego=0
    let mut sv_fired = false;
    for sec in 185u64..=190 {
        let out = ctl_sv_ok.engine.step_tick(&mk_sv(sec * 1000, 7200, 420, sv_no_vphy));
        if out.events.iter().any(|e| matches!(e, TickEvent::TimerReset("adapter_throttle"))) {
            sv_fired = true;
            break;
        }
    }
    assert!(sv_fired, "healthy SVOOC 9A->7.2A drop at 42.0C must trigger VOOC_DISABLE TR");
    let _ = ctl_sv_ok.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 4780,
            ui_soc: 45,
            vbat_mv: 4000,
            ibat_ma: 1000,
            batt_temp: 420,
            ..Default::default()
        }),
        200_000,
        false,
        8000,
        12,
        true,
    );
    assert!(!ctl_sv_ok.engine.is_engaged(), "SVOOC renego=0 must exit Active to Idle immediately");
    assert!(
        ctl_sv_ok.engine.session.is_tr_latched(FastProto::Svooc),
        "SVOOC renego=0 must latch SVOOC session TR off"
    );
    assert!(
        !ctl_sv_ok.engine.session.is_tr_latched(FastProto::Ufcs),
        "SVOOC TR latch must not cross-contaminate UFCS TR"
    );

    // 4. UFCS TR: non-cable OEM safety voter blocks TR; CABLE_MAX_VOTER allows;
    //    renego=0 at 5V exits Active cleanly after 8s grace window (no deadlock).
    let mk_ufcs = |now_ms: u64, vbus: i64, ibat: i64, ks: Option<(&str, i64)>| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        kernel_safety: KernelSafetyParseResult {
            vote: ks.map(|(voter, ma)| KernelSafetyVote {
                voter: voter.to_string(),
                limit: BusMa(ma),
                hard_stop: ma == 0,
            }),
            malformed_lines: 0,
            node_missing: false,
        },
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 45,
            vbat_mv: 4450,
            ibat_ma: ibat,
            batt_temp: 420,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let mut ctl_bad = Controller::new(env.clone());
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl_bad.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 8900, None));
        ctl_bad.apply_tick_output(out);
    }
    for sec in 176u64..=179 {
        let out = ctl_bad.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 2400, Some(("BAD_SUBBOARD_VOTER", 3500))));
        assert!(
            !out.events.iter().any(|e| matches!(e, TickEvent::TimerReset(_))),
            "BAD_SUBBOARD_VOTER must block UFCS Timer Reset"
        );
    }
    let mut ctl = Controller::new(env.clone());
    for sec in [1u64, 15, 30, 160, 175] {
        let out = ctl.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 8900, None));
        ctl.apply_tick_output(out);
    }
    let mut fired = false;
    for sec in 185u64..=192 {
        let out = ctl.engine.step_tick(&mk_ufcs(sec * 1000, 9200, 7200, Some(("CABLE_MAX_VOTER", 10_000))));
        if out.events.iter().any(|e| matches!(e, TickEvent::TimerReset("adapter_throttle"))) {
            fired = true;
            break;
        }
    }
    assert!(fired, "UFCS throttle with healthy CABLE_MAX_VOTER must trigger Timer Reset");

    // 4a. UFCS TR finishing on competing SVOOC (ct=14) must not arm 8s grace window
    let _ = ctl.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 3000,
            batt_temp: 420,
            ..Default::default()
        }),
        210_000,
        false,
        2000,
        2,
        true,
    );
    assert_eq!(ctl.engine.active().unwrap().renegotiate_until_ms, 0);

    // 4b. UFCS renego=0 stuck at 5V (ct=15, saw_high_v=false) must exit Active after 8s grace expires
    let _ = ctl.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 4800,
            ui_soc: 45,
            vbat_mv: 4000,
            ibat_ma: 900,
            batt_temp: 420,
            ..Default::default()
        }),
        220_000,
        false,
        2000,
        12,
        true,
    );
    assert_eq!(ctl.engine.active().unwrap().renegotiate_until_ms, 228_000);
    let out_grace = ctl.engine.step_tick(&mk_ufcs(229_000, 4800, 900, None));
    assert!(!ctl.engine.is_engaged(), "UFCS renego=0 grace expiry at 5V must exit Active to Idle");
    assert!(
        ctl.engine.session.is_tr_latched(FastProto::Ufcs),
        "UFCS grace expiry at 5V must latch UFCS session TR off"
    );
    assert!(
        !ctl.engine.session.is_tr_latched(FastProto::Svooc),
        "UFCS TR latch must not cross-contaminate SVOOC TR"
    );
    assert!(
        out_grace.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TIMER_RESET_GRACE_EXPIRED"))),
        "must log TIMER_RESET_GRACE_EXPIRED"
    );

    // 4c. UFCS unified TrVerify: 8s startup grace ignores transient discharging=true, then
    //     40s thermal-saturation non-recovery latches TR_LATCH and blocks further resets.
    let mut ctl_u = Controller::new(env.clone());
    for sec in (1u64..=25).step_by(2) {
        let _ = ctl_u.engine.step_tick(&mk_ufcs(sec * 1000, 9100, 8900, None));
    }
    let done_ev = ctl_u.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 7800,
            ui_soc: 45,
            vbat_mv: 4100,
            ibat_ma: 1500,
            batt_temp: 410,
            ..Default::default()
        }),
        200_000,
        true,
        2000,
        3,
        true,
    );
    assert!(
        done_ev.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY armed proto=15"))),
        "UFCS renego=1 must arm unified TrVerify"
    );
    assert!(ctl_u.engine.active().unwrap().tr_verify.is_some());
    // Transient discharging=true at +2s (within 8s CP startup grace) must NOT cancel TrVerify
    let mut dis_obs = mk_ufcs(202_000, 8100, 0, None);
    dis_obs.batt.as_mut().unwrap().discharging = true;
    let _ = ctl_u.engine.step_tick(&dis_obs);
    assert!(
        ctl_u.engine.active().unwrap().tr_verify.is_some(),
        "transient discharging during 8s UFCS CP startup grace must not cancel TrVerify"
    );
    // Let target ramp naturally via fresh external TickObs while adapter stays thermally saturated at ~5900mA until +41s -> TR_LATCH
    for sec in 204u64..=230 {
        let mut obs = mk_ufcs(sec * 1000, 9100, 5900 + (sec % 2) as i64 * 10, None);
        obs.batt.as_mut().unwrap().vbat_mv = 4350 + (sec % 2) as i64;
        let _ = ctl_u.engine.step_tick(&obs);
    }
    assert!(
        ctl_u.engine.target_ma() >= 8100,
        "external low-V ticks must ramp target above req before 40s deadline, got {}",
        ctl_u.engine.target_ma()
    );
    assert!(!ctl_u.engine.session.is_tr_latched(FastProto::Ufcs));
    let out_latch = ctl_u.engine.step_tick(&mk_ufcs(241_000, 9100, 5900, None));
    assert!(
        ctl_u.engine.session.is_tr_latched(FastProto::Ufcs),
        "UFCS 40s non-recovery must latch UFCS session TR"
    );
    assert!(
        !ctl_u.engine.session.is_tr_latched(FastProto::Svooc),
        "UFCS TR latch must remain isolated from SVOOC"
    );
    assert!(ctl_u.engine.active().unwrap().tr_verify.is_none());
    assert!(
        out_latch.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_LATCH proto=15 reason=no_recovery_40s"))),
        "must log TR_LATCH proto=15 reason=no_recovery_40s"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_svooc_tr_audit_fixes_restore_retry_pre_ap_seen_and_self_limits() {
    use crate::control::SvoocStat;
    use crate::control::TickEvent;
    use crate::sys::{read_trimmed, set_disable_node};

    let (base, mut env) = make_temp_env("svooc_tr_audit_fixes");
    let vooc_dt = env.dt_root.join("soc/oplus,vooc");
    fs::create_dir_all(&vooc_dt).unwrap();
    fs::write(vooc_dt.join("oplus,voocphy_support"), 2u32.to_be_bytes()).unwrap();
    fs::write(env.device_model_cache_file(), "PKJ110\n").unwrap();
    fs::write(&env.proc_modules, "cvchg 145808 0 - Live 0x0\n").unwrap();
    fs::write(&env.conf_path, "UFCS_ENABLE=1\nVOOC_ENABLE=1\nPPS_ENABLE=1\nTIMER_RESET_ENABLE=1\n").unwrap();
    fs::write(&env.usb_online_file, "1\n").unwrap();
    let head = ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc\n";
    let sv_param = env.cvchg_param_dir.join("svooc_stat");
    fs::create_dir_all(&env.cvchg_param_dir).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_full_hook"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "9100\n").unwrap();

    // 1. restore_temp_proto_disable() retains nodes on failure & succeeds on retry (normal + HT hold)
    let mut ctl_r = Controller::new(env.clone());
    ctl_r.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_r.temp_isolate_disable_node("VOOC_DISABLE"));
    let ufcs_fa = env.vot_dir.join("UFCS_DISABLE/force_active");
    let ufcs_orig = fs::read_to_string(&ufcs_fa).unwrap();
    fs::remove_file(&ufcs_fa).unwrap();
    fs::create_dir(&ufcs_fa).unwrap(); // triggers instant EISDIR on write -> sync returns false
    assert!(!ctl_r.restore_temp_proto_disable(), "failed sync must return false");
    assert_eq!(ctl_r.temp_disabled_nodes.len(), 3, "all 3 nodes must be retained for retry");
    fs::remove_dir(&ufcs_fa).unwrap();
    fs::write(&ufcs_fa, ufcs_orig).unwrap();
    ctl_r.run_tick_housekeeping();
    assert!(ctl_r.temp_disabled_nodes.is_empty(), "run_loop housekeeping must retry and clear retained nodes");
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));

    // 1b. HT-hold restore retains only the node that failed to clear while releasing others
    ctl_r.isolate_competing_proto_for_tr(FastProto::Svooc);
    assert!(ctl_r.temp_isolate_disable_node("VOOC_DISABLE"));
    let pps_fa = env.vot_dir.join("PPS_DISABLE/force_active");
    let pps_orig = fs::read_to_string(&pps_fa).unwrap();
    fs::remove_file(&pps_fa).unwrap();
    fs::create_dir(&pps_fa).unwrap();
    ctl_r.engine.phase = ChargePhase::Hold(crate::control::HoldState::HighTemp);
    assert!(!ctl_r.restore_temp_proto_disable());
    assert_eq!(ctl_r.temp_disabled_nodes, vec!["PPS_DISABLE"]);
    assert_eq!(read_trimmed(&env.vot_dir.join("UFCS_DISABLE/force_active")).as_deref(), Some("0"));
    assert_eq!(read_trimmed(&env.vot_dir.join("VOOC_DISABLE/force_active")).as_deref(), Some("0"));
    fs::remove_dir(&pps_fa).unwrap();
    fs::write(&pps_fa, pps_orig).unwrap();
    ctl_r.run_tick_housekeeping();
    assert!(ctl_r.temp_disabled_nodes.is_empty(), "run_loop housekeeping must also retry HT-hold restores");
    assert_eq!(read_trimmed(&env.vot_dir.join("PPS_DISABLE/force_active")).as_deref(), Some("0"));
    ctl_r.engine.phase = ChargePhase::Idle;

    // 2. Stage 2 transient VOOC_DISABLE=1 write failure keeps Active, does NOT latch or bump count
    let sv_base = SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 100,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        vphy_warm_act: true,
        txbuff_ok: true,
        ..Default::default()
    };
    let mk_sv = |now_ms: u64, vbus: i64, ibat: i64, vbat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        svooc_stat: Some(sv_base),
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 45,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 400,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for sec in [1u64, 15, 30] {
        let out = ctl_r.engine.step_tick(&mk_sv(sec * 1000, 9200, 8900, 4400));
        ctl_r.apply_tick_output(out);
    }
    let vooc_fa = env.vot_dir.join("VOOC_DISABLE/force_active");
    let vooc_orig = fs::read_to_string(&vooc_fa).unwrap();
    fs::remove_file(&vooc_fa).unwrap();
    fs::create_dir(&vooc_fa).unwrap();
    ctl_r.run_svooc_disable_timer_reset_io(FastProto::Svooc, "adapter_throttle");
    assert!(ctl_r.engine.is_engaged(), "transient VOOC_DISABLE=1 failure must keep Active");
    assert_eq!(ctl_r.engine.session.timer_reset_count, 0);
    assert!(!ctl_r.engine.session.is_tr_latched(FastProto::Svooc));
    fs::remove_dir(&vooc_fa).unwrap();
    fs::write(&vooc_fa, vooc_orig).unwrap();
    assert!(ctl_r.restore_temp_proto_disable());

    // 3. Stage 2 -> pre_ap_seen -> Stage 3 ordering rejects old-session tail frames
    fs::write(&env.head_file, head).unwrap();
    let write_batt = |ct: i64, vbus: i64| {
        let row = format!(",400,350,4350,4348,-4000,45,45,1,{},0,4000,{},45,0,4560,9100,4000,1,100,2500,5500\n", ct, vbus);
        fs::write(&env.content_file, row).unwrap();
    };
    let write_sv_ap = |ap_seen: i64| {
        fs::write(&sv_param, format!("1 1 1 {} 91 0 10 0 1 1 440 495 500 0 1 1 50 1\n", ap_seen)).unwrap();
    };
    write_sv_ap(100);
    write_batt(14, 9100);
    let content_bg = env.content_file.clone();
    let sv_bg = sv_param.clone();
    let bg = std::thread::spawn(move || {
        // Old session tail frame increments ap_seen 100 -> 105 before exiting to ct=2 / 4800mV
        fs::write(&sv_bg, "1 1 1 105 91 0 10 0 1 1 440 495 500 0 1 1 50 1\n").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(30));
        let row = ",400,350,4100,4098,-1000,45,45,1,2,0,1000,4800,45,0,4560,9100,2000,1,100,2500,5500\n";
        fs::write(&content_bg, row).unwrap();
    });
    let (exit_ok, _) = ctl_r.wait_svooc_soft_exit(500, 15, 20);
    bg.join().unwrap();
    assert!(exit_ok, "Stage 2 must succeed once ct=2 && vbus=4800");
    let pre_ap_seen = crate::control::read_svooc_stat(&env).unwrap().ap_seen;
    assert_eq!(pre_ap_seen, 105, "pre_ap_seen sampled post-exit must capture tail frame count 105");
    write_batt(14, 9100);
    let (stale_ok, _, _) = ctl_r.poll_svooc_renegotiation(FastProto::Svooc, pre_ap_seen, 100, 20);
    assert!(!stale_ok, "ap_seen==pre_ap_seen (105) must not pass as fresh re-handshake");
    write_sv_ap(106);
    let (fresh_ok, _, _) = ctl_r.poll_svooc_renegotiation(FastProto::Svooc, pre_ap_seen, 100, 20);
    assert!(fresh_ok, "fresh ap_seen (106 > 105) at ct=14 && vbus=9100 must succeed");

    // 3b. PKJ110 vooc_online_keep soft-exit sequence: ct stays 14 while vbus drops to 5153mV;
    //     must wait while vooc_online_keep=1 and succeed once check_charger_out_work clears keep -> 0.
    let head_keep = ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc,vooc_online,vooc_started,vooc_charging,vooc_online_keep\n";
    fs::write(&env.head_file, head_keep).unwrap();
    let write_keep_row = |vbus: i64, started: u8, charging: u8, keep: u8| {
        let row = format!(
            ",366,360,4246,4240,-1077,19,19,1,14,0,1077,{},19,0,4560,9100,2000,1,100,1100,6100,1,{},{},{}\n",
            vbus, started, charging, keep
        );
        fs::write(&env.content_file, row).unwrap();
    };
    write_keep_row(8637, 1, 1, 1);
    let parsed_active = crate::sys::read_battery_log(&env).unwrap();
    assert_eq!(parsed_active.vooc_started, Some(true));
    assert_eq!(parsed_active.vooc_charging, Some(true));
    assert_eq!(parsed_active.vooc_online_keep, Some(true));
    // Stay in ct=14, vbus=5153, started=0, charging=0, keep=1 -> must NOT exit early
    write_keep_row(5153, 0, 0, 1);
    let (early_ok, _) = ctl_r.wait_svooc_soft_exit(80, 15, 10);
    assert!(!early_ok, "must wait while vooc_online_keep=1 before check_charger_out_work finishes");
    // Transition keep: 1 -> 0 in background while ct stays 14 -> must succeed promptly
    let content_bg2 = env.content_file.clone();
    let bg2 = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(35));
        let row = ",361,360,3890,3888,-1077,19,19,1,14,0,1077,5153,19,0,4560,9100,2000,1,100,1100,6100,1,0,0,0\n";
        fs::write(&content_bg2, row).unwrap();
    });
    let (keep_ok, keep_batt) = ctl_r.wait_svooc_soft_exit(500, 15, 20);
    bg2.join().unwrap();
    assert!(keep_ok, "PKJ110 soft exit (ct=14, vbus=5153, keep 1->0) must succeed");
    assert_eq!(keep_batt.unwrap().vooc_online_keep, Some(false));
    fs::write(&env.head_file, head).unwrap();
    write_batt(14, 8900);
    let (hv_ok, _) = ctl_r.wait_svooc_soft_exit(80, 15, 15);
    assert!(!hv_ok, "high VBUS (>=6000mV) must never satisfy soft-exit");

    // 4. Stage 2 HV exit timeout (renego=0 while still ct=14 && vbus=8900) keeps Active & thermal.ith_cur
    ctl_r.engine.session.thermal.ith_cur = 6500;
    ctl_r.engine.session.thermal.ceil = 6500;
    let _ = ctl_r.engine.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 8900,
            ui_soc: 45,
            vbat_mv: 4350,
            ibat_ma: 7200,
            batt_temp: 420,
            ..Default::default()
        }),
        40_000,
        false,
        8000,
        8,
        true,
    );
    assert!(ctl_r.engine.is_engaged(), "HV ct=14 exit timeout must stay Active");
    assert_eq!(ctl_r.engine.session.thermal.ith_cur, 6500, "thermal.ith_cur must be preserved");
    assert!(ctl_r.engine.active().unwrap().saw_high_v);
    assert!(ctl_r.engine.session.is_tr_latched(FastProto::Svooc));

    // 5. TrVerify self-limit cancellations driven purely by external TickObs + finish_timer_reset (zero active_mut)
    env.dry_run = true;
    let arm_svooc_tr = |start_ms: u64, post_ibat: i64| -> Controller {
        let mut ctl = Controller::new(env.clone());
        for sec in [1u64, 15, 25] {
            let out = ctl.engine.step_tick(&mk_sv(sec * 1000, 9200, 9000, 4350));
            ctl.apply_tick_output(out);
        }
        let _ = ctl.engine.finish_timer_reset(
            Some(BatteryLog {
                charge_type: 14,
                wired_online: 1,
                wired_vbus_mv: 9200,
                ui_soc: 45,
                vbat_mv: 4350,
                ibat_ma: post_ibat,
                batt_temp: 420,
                ..Default::default()
            }),
            start_ms,
            true,
            2000,
            2,
            true,
        );
        assert!(ctl.engine.active().unwrap().tr_verify.is_some());
        ctl
    };

    // 5a: ov_soft_cap < req (armed by tick-1 pre-latch FAILSAFE) cancels without latching
    let mut ctl_a = arm_svooc_tr(30_000, 8500);
    let fs_mv = ctl_a.engine.cfg.failsafe;
    let _ = ctl_a.engine.step_tick(&mk_sv(31_000, 9200, 8500, fs_mv));
    assert!(
        ctl_a
            .engine
            .active()
            .unwrap()
            .cv
            .ov_soft_cap
            .is_some_and(|c| c.0 < 8100),
        "tick-1 FAILSAFE must arm ov_soft_cap < req"
    );
    assert!(ctl_a.engine.active().unwrap().tr_verify.is_some());
    let out_r = ctl_a.engine.step_tick(&mk_sv(32_000, 9200, 6800, 4400));
    assert!(ctl_a.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_a.engine.session.is_tr_latched(FastProto::Svooc));
    assert!(out_r.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY cancelled"))));

    // 5b: vbat >= eff.stop cancels without latching
    let mut ctl_b = arm_svooc_tr(32_000, 8500);
    let stop_mv = ctl_b.engine.eff.stop;
    let _ = ctl_b.engine.step_tick(&mk_sv(33_000, 9200, 7200, stop_mv));
    assert!(ctl_b.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_b.engine.session.is_tr_latched(FastProto::Svooc));

    // 5c: same-tick ordering inversion — CP_HEADROOM on the 3rd relapse tick (ibat=7200 < req=8100)
    //     must cancel TrVerify before TrVerify::step() can latch `relapse_under_60s`.
    let mut ctl_c = arm_svooc_tr(30_000, 8500);
    let _ = ctl_c.engine.step_tick(&mk_sv(31_000, 9200, 8500, 4400)); // recovered_at_ms = Some(31_000)
    let _ = ctl_c.engine.step_tick(&mk_sv(32_000, 9200, 7200, 4400)); // relapse_hits = 1
    let _ = ctl_c.engine.step_tick(&mk_sv(33_000, 9200, 7200, 4400)); // relapse_hits = 2
    assert_eq!(ctl_c.engine.active().unwrap().tr_verify.unwrap().relapse_hits, 2);
    let out_cp = ctl_c.engine.step_tick(&mk_sv(35_000, 9900, 7200, 4400));
    assert!(
        out_cp.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY cancelled (cut=CP_HEADROOM"))),
        "CP_HEADROOM cut must cancel TrVerify on the same tick even on 3rd relapse hit"
    );
    assert!(ctl_c.engine.active().unwrap().tr_verify.is_none());
    assert!(!ctl_c.engine.session.is_tr_latched(FastProto::Svooc));

    // 5d: CV raise limiters (vbat >= eff.warn, calm_active, vbus_hold_raise) cancel when target < req
    //     even past the 40s recovery deadline.
    let (vbus_warn, _) = crate::control::cp_vbus_headroom_bounds();
    let mut ctl_d1 = arm_svooc_tr(10_000, 6500);
    let warn_mv = ctl_d1.engine.eff.warn;
    assert!(ctl_d1.engine.target_ma() < 8100);
    let _ = ctl_d1.engine.step_tick(&mk_sv(60_000, 9200, 7000, warn_mv));
    assert!(ctl_d1.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_d1.engine.session.is_tr_latched(FastProto::Svooc),
        "vbat>=eff.warn must cancel instead of latching"
    );

    let mut ctl_d2 = arm_svooc_tr(10_000, 6500);
    assert!(ctl_d2.engine.target_ma() < 8100);
    // Sudden IR drop (dv=-70mV <= -60mV, di=-500mA <= -400mA) arms calm_window externally via observe_dynamics
    let _ = ctl_d2.engine.step_tick(&mk_sv(60_000, 9200, 6000, 4280));
    assert!(ctl_d2.engine.active().unwrap().cv.calm_active(60_000));
    assert!(ctl_d2.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_d2.engine.session.is_tr_latched(FastProto::Svooc),
        "calm_active must cancel instead of latching"
    );

    let mut ctl_d3 = arm_svooc_tr(10_000, 6500);
    assert!(ctl_d3.engine.target_ma() < 8100);
    let _ = ctl_d3.engine.step_tick(&mk_sv(62_000, vbus_warn, 7000, 4400));
    assert!(ctl_d3.engine.active().unwrap().tr_verify.is_none());
    assert!(
        !ctl_d3.engine.session.is_tr_latched(FastProto::Svooc),
        "vbus_hold_raise must cancel instead of latching"
    );

    // 6. PROTO_SWITCH (14 -> 15 -> 14 after >40s) auto-drops old ActiveSession::tr_verify
    let mut ctl_sw = arm_svooc_tr(62_000, 6500);
    let mut ufcs_obs = mk_sv(63_000, 9200, 7000, 4400);
    ufcs_obs.batt.as_mut().unwrap().charge_type = 15;
    let _ = ctl_sw.engine.step_tick(&ufcs_obs);
    assert!(
        ctl_sw.engine.active().unwrap().tr_verify.is_none(),
        "PROTO_SWITCH 14->15 must auto-drop stale ActiveSession::tr_verify"
    );
    let _ = ctl_sw.engine.step_tick(&mk_sv(120_000, 9200, 7000, 4400));
    assert!(
        !ctl_sw.engine.session.is_tr_latched(FastProto::Svooc),
        "returning to SVOOC >40s after PROTO_SWITCH must not falsely latch no_recovery_40s"
    );

    let _ = set_disable_node(&env, "VOOC_DISABLE", 0);
    let _ = fs::remove_dir_all(&base);
}

#[test]
fn test_pps_stop_brake_series_scaling_and_vbus_floor_guard() {
    use crate::control::{
        PpsVbusFloorGuard, PPS_FLOOR_RELIEF_OFFSET_CELL_MA, PPS_KERNEL_DEADBAND_CELL_MA,
        PPS_STOP_BRAKE_CELL_MA, PPS_VBUS_FLOOR_DROP_RESET_MV, PPS_VBUS_FLOOR_HOLD_MS,
        PPS_VBUS_FLOOR_MARGIN_MV,
    };

    assert_eq!(PPS_VBUS_FLOOR_MARGIN_MV, 160);
    assert_eq!(PPS_VBUS_FLOOR_HOLD_MS, 1500);

    let cfg = Config::default();
    let eff_pps = compute_eff_thresholds(&cfg, 8); // setpoint=4550, stop=4530, warn=4495

    // 1. Predictive PPS stop-zone brake scales with CellSeries (cell-side -250mA):
    //    2S 1:1 -> ibus - 250, 1S 2:1 CP -> ibus - 125 (avoids 1S cell -500mA fast-cut trip).
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4530), CellMa(2000), CellSeries::S2, true, 1000);
    g.update_sample(CellMv(4542), CellMa(2000), CellSeries::S2, true, 2000); // dv=+12, 4542+12>4550
    let mut cv2 = VoltageCvVoter::default();
    let out_2s = cv2.step(&CvInput {
        cfg: &cfg,
        eff: &eff_pps,
        gauge: &g,
        proto: FastProto::Pps,
        has_ufcs_pr: false,
        pacer_step_ma: 25,
        series: CellSeries::S2,
        vbat: CellMv(4542),
        vbus_mv: 9600, // above floor
        vbus_warn_mv: 0,
        ibat_ibus: BusMa(2000),
        soc: 85,
        discharging: false,
        v_high_ok: true,
        led_on: false,
        cap: BusMa(5000),
        tfg_protect: None,
        thermal_ceil: BusMa(5000),
        kernel_safety: None,
        now_ms: 2000,
        dt_ms: 1000,
        target: BusMa(2100),
        last_written: BusMa(2100),
        cool_mode: false,
    });
    assert_eq!(out_2s.target_current, BusMa(2000 - PPS_STOP_BRAKE_CELL_MA));

    let mut cv1 = VoltageCvVoter::default();
    let out_1s = cv1.step(&CvInput {
        cfg: &cfg,
        eff: &eff_pps,
        gauge: &g,
        proto: FastProto::Pps,
        has_ufcs_pr: false,
        pacer_step_ma: 25,
        series: CellSeries::S1,
        vbat: CellMv(4542),
        vbus_mv: 9600,
        vbus_warn_mv: 0,
        ibat_ibus: BusMa(2000),
        soc: 85,
        discharging: false,
        v_high_ok: true,
        led_on: false,
        cap: BusMa(5000),
        tfg_protect: None,
        thermal_ceil: BusMa(5000),
        kernel_safety: None,
        now_ms: 2000,
        dt_ms: 1000,
        target: BusMa(2100),
        last_written: BusMa(2100),
        cool_mode: false,
    });
    assert_eq!(out_1s.target_current, BusMa(2000 - PPS_STOP_BRAKE_CELL_MA / 2));

    // 2. PpsVbusFloorGuard 2S & 1S direct unit verification (covers both bb0==0 and bb0!=0 +100mV floor!)
    let mut g_steady = GaugeTracker::default();
    g_steady.update_sample(CellMv(4447), CellMa(1190), CellSeries::S2, true, 10_000);
    g_steady.update_sample(CellMv(4448), CellMa(1200), CellSeries::S2, true, 11_000);

    let pjd_cfg = Config {
        setpoint: 4470,
        pps_setpoint: 4460,
        stop_zone: 4440,
        warn_zone: 4410,
        volt_max: 4475,
        hard_red: 4480,
        failsafe: 4490,
        ..Config::default()
    };
    let eff_pjd = compute_eff_thresholds(&pjd_cfg, 8);
    assert_eq!(eff_pjd.setpoint, 4460);

    #[allow(clippy::too_many_arguments)]
    fn mk_cv<'a>(
        cfg: &'a Config,
        eff: &'a EffThresholds,
        gauge: &'a GaugeTracker,
        series: CellSeries,
        vbat: i64,
        vbus: i64,
        ibat_ibus: i64,
        target: i64,
        thermal: i64,
        ks: Option<BusMa>,
    ) -> CvInput<'a> {
        CvInput {
            cfg,
            eff,
            gauge,
            proto: FastProto::Pps,
            has_ufcs_pr: false,
            pacer_step_ma: 25,
            series,
            vbat: CellMv(vbat),
            vbus_mv: vbus,
            vbus_warn_mv: 0,
            ibat_ibus: BusMa(ibat_ibus),
            soc: 93,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(thermal),
            kernel_safety: ks,
            now_ms: 11_000,
            dt_ms: 500,
            target: BusMa(target),
            last_written: BusMa(target),
            cool_mode: false,
        }
    }

    let to_floor_obs = |inp: &CvInput<'_>| PpsFloorObs {
        proto: inp.proto,
        series: inp.series,
        vbat: inp.vbat,
        vbus_mv: inp.vbus_mv,
        ibat_ibus: inp.ibat_ibus,
        target: inp.target,
        discharging: inp.discharging,
        v_high_ok: inp.v_high_ok,
        eff_setpoint: inp.eff.setpoint,
        gauge_fresh: inp.gauge.fresh,
        gauge_seen_fresh: inp.gauge.seen_fresh,
        gauge_stale: inp.gauge.stale,
        gauge_dv_mv: inp.gauge.dv_mv,
    };

    // 2a. 2S: armed at tick 0, accumulates 1500ms (3 x 500ms), aligns to ibat_ibus - 100
    //     Also covers bb0!=0 (+100mV floor, e.g. vbus = 2*4448 + 100 = 8996mV <= 2*4448 + 160)!
    let mut guard = PpsVbusFloorGuard::default();
    let inp_2s = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8996, 1200, 890, 5000, None);
    let obs_2s = to_floor_obs(&inp_2s);
    assert_eq!(guard.evaluate(obs_2s, 500, false, None), None); // arm (elapsed=0)
    assert!(guard.armed);
    assert_eq!(guard.evaluate(obs_2s, 500, false, None), None); // 500ms
    assert_eq!(guard.evaluate(obs_2s, 500, false, None), None); // 1000ms
    let r2s = guard.evaluate(obs_2s, 500, false, None); // 1500ms -> fire!
    assert_eq!(r2s, Some(BusMa(1200 - PPS_FLOOR_RELIEF_OFFSET_CELL_MA)));
    assert!(!guard.armed, "guard must clear after issuing relief");

    // 2b. 1S 2:1 CP: bus deadband is 100mA (>100mA triggers), relief offset is 50mA
    let inp_1s_in_db = mk_cv(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S1,
        4448,
        8896,
        1000,
        1000 - PPS_KERNEL_DEADBAND_CELL_MA / 2,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(to_floor_obs(&inp_1s_in_db), 500, false, None), None);
    assert!(!guard.armed, "1S diff == 100mA bus (200mA cell) is inside deadband");

    let inp_1s_stuck = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S1, 4448, 8896, 1000, 870, 5000, None);
    let obs_1s_stuck = to_floor_obs(&inp_1s_stuck);
    assert_eq!(guard.evaluate(obs_1s_stuck, 500, false, None), None); // arm
    assert_eq!(
        guard.evaluate(obs_1s_stuck, PPS_VBUS_FLOOR_HOLD_MS as i64, false, None),
        Some(BusMa(1000 - PPS_FLOOR_RELIEF_OFFSET_CELL_MA / 2))
    );

    // 2c. VBUS actively dropping >= 30mV resets elapsed timer & re-anchors (not stuck!)
    let inp_hi = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 9020, 1200, 890, 5000, None);
    let obs_hi = to_floor_obs(&inp_hi);
    assert_eq!(guard.evaluate(obs_hi, 500, false, None), None); // arm @ 9020
    assert_eq!(guard.evaluate(obs_hi, 1000, false, None), None); // 1000ms
    let inp_dropped = mk_cv(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S2,
        4448,
        9020 - PPS_VBUS_FLOOR_DROP_RESET_MV,
        1200,
        890,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(to_floor_obs(&inp_dropped), 600, false, None), None); // reset!
    assert_eq!(guard.elapsed_ms, 0, "actual VBUS drop >= 30mV must reset floor-stall timer");
    assert_eq!(guard.anchor_vbus_mv, 8990);

    // 2d. Strict gate invariants: vbat > setpoint-5, vbus > 2*vbat+160, rising_to_sp, ov_soft_cap
    guard.clear();
    let inp_near_sp = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4456, 8912, 1200, 890, 5000, None);
    assert_eq!(guard.evaluate(to_floor_obs(&inp_near_sp), 2000, false, None), None);
    assert!(!guard.armed, "must not arm within 5mV of setpoint (4456 > 4455)");

    let inp_vbus_headroom = mk_cv(
        &pjd_cfg,
        &eff_pjd,
        &g_steady,
        CellSeries::S2,
        4448,
        4448 * 2 + PPS_VBUS_FLOOR_MARGIN_MV + 1,
        1200,
        890,
        5000,
        None,
    );
    assert_eq!(guard.evaluate(to_floor_obs(&inp_vbus_headroom), 2000, false, None), None);
    assert!(!guard.armed, "must not arm when VBUS has >160mV headroom above 2*vbat");

    let mut g_rise = GaugeTracker::default();
    g_rise.update_sample(CellMv(4440), CellMa(1200), CellSeries::S2, true, 10_000);
    g_rise.update_sample(CellMv(4452), CellMa(1200), CellSeries::S2, true, 11_000); // dv=+12, 4452+12>=4460
    let inp_rise = mk_cv(&pjd_cfg, &eff_pjd, &g_rise, CellSeries::S2, 4452, 8904, 1200, 890, 5000, None);
    assert_eq!(guard.evaluate(to_floor_obs(&inp_rise), 2000, false, None), None);
    assert!(!guard.armed, "must not arm on rising edge toward setpoint");

    // ov_soft_cap <= target blocks relief
    guard.clear();
    assert_eq!(guard.evaluate(obs_2s, 500, false, Some(BusMa(890))), None);
    assert_eq!(
        guard.evaluate(obs_2s, 2000, false, Some(BusMa(890))),
        None,
        "ov_soft_cap <= target must suppress floor relief"
    );

    // 3. Unconditional MinArbiter strictly enforces thermal & KernelSafety over floor relief
    let mut cv = VoltageCvVoter::default();
    cv.arm_calm_window(11_000, POST_CUT_CALM_MS); // hold normal raise so relief branch is exercised directly
    let inp_th = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, 890, None);
    let _ = cv.step(&inp_th); // arm
    let out_th = cv.step(&CvInput { dt_ms: 2000, ..inp_th });
    assert_eq!(out_th.target_current, BusMa(890), "thermal ceiling must still cap relief");
    assert!(!out_th.pps_floor_relief, "suppressed relief must not report pps_floor_relief");
    assert!(!out_th.should_write, "unchanged thermal-capped target must not rewrite");

    let inp_ks = mk_cv(&pjd_cfg, &eff_pjd, &g_steady, CellSeries::S2, 4448, 8896, 1200, 890, 5000, Some(BusMa(800)));
    let _ = cv.step(&inp_ks);
    let out_ks = cv.step(&CvInput { dt_ms: 2000, ..inp_ks });
    assert_eq!(out_ks.target_current, BusMa(800), "KernelSafety must strictly win over relief");
    assert!(!out_ks.pps_floor_relief);
}

#[test]
fn test_pjd110_pps_cv_only_vbus_floor_deadlock_relief_end_to_end() {
    use crate::control::{ControlEngine, StartupObs, TickEvent};

    // Reproduces the exact real-device PJD110 (4470mV / pps_sp=4460 / stop=4440) tail sequence
    // from cvchg-diag-PJD110-20261224-063543/csv/cvchg-run-1798065065.csv rows [812..948]:
    // Layer 1 (anti-windup): predictive stop-zone brake on VBUS floor refuses to cut below `ibat - 200mA`;
    // Layer 2 (PpsVbusFloorGuard): if an overvolt cut occurred above floor and VBUS later pins at `2*vbat`
    // with `ibat - target > 200mA`, after `1.5s` engine emits `PPS_FLOOR_RELIEF` aligning to `ibat - 100mA`.
    let policy = test_fixture_policy("PJD110", "6.1-android14-11-4k").expect("PJD110 fixture");
    let mut cfg = Config::default_for(&policy);
    cfg.pps_cap_max = 6000;
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: false,
        ap_voocphy_known_adsp: true,
        has_ufcs_pr: false,
        has_ufcs_disable: true,
        has_vooc_disable: true,
        has_pps_disable: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        has_plc_force_buck: true,
        has_shell_back_tz: true,
    };
    let (mut engine, _) = ControlEngine::new(cfg, policy, caps, true);
    let _ = engine.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(353),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });

    let mk_obs = |now_ms: u64, soc: i64, vbat: i64, ibat: i64, vbus: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        batt: Some(BatteryLog {
            batt_temp: 353,
            shell_temp: 353,
            vbat_mv: vbat,
            ibat_ma: ibat,
            discharging: false,
            ui_soc: soc,
            wired_online: 1,
            charge_type: 8,
            wired_vbus_mv: vbus,
            led_on: false,
            batt_rm: 3940,
            batt_fcc: 4420,
            batt_soh: 90,
            ..BatteryLog::default()
        }),
        adapter_power: 55_000,
        cpa_power: 55_000,
        cvchg_loaded: true,
        ..TickObs::default()
    };

    // Engage at SOC 92, then touch vbat=4460 (in CV zone)
    let _ = engine.step_tick(&mk_obs(1_000, 92, 4445, 1320, 8910));
    let _ = engine.step_tick(&mk_obs(2_000, 92, 4450, 1327, 8915));
    let _ = engine.step_tick(&mk_obs(3_000, 92, 4460, 1327, 8925));
    assert!(engine.state_snapshot().in_cv_zone, "telemetry cv_only reflects CV zone at vbat=4460");

    // Rebound from 4423 -> 4447 while VBUS is STILL above floor (9200mV) triggers predictive brake below 950mA,
    // and then VBUS drops onto the `2*vbat` floor (8894mV) with `ibat=1181..1214mA` (> target + 200mA).
    let _ = engine.step_tick(&mk_obs(4_000, 92, 4423, 920, 9200));
    let _ = engine.step_tick(&mk_obs(5_000, 93, 4447, 1181, 9200));
    let cut_tgt = engine.active().unwrap().target.0;
    assert!(
        cut_tgt <= 950,
        "rebound fast-brake above floor should cut target <=950mA, got {}",
        cut_tgt
    );

    // Hold 200ms ticks stuck at vbus=8894..8898mV (2*vbat) while vbat sits inside the upward deadband
    // (4453..4454mV, sp=4460, eff_dv_dead=8 => normal raise held) with ibat=1181..1214mA (> cut_tgt+200mA):
    // PpsVbusFloorGuard MUST fire at 1.5s and realign target to ibat-100mA.
    let mut saw_relief_log = false;
    let mut relief_at_ms = 0u64;
    for step in 1..=15u64 {
        let t = 5_000 + step * 200;
        let (vbat, ibat, vbus) = if step < 6 {
            (4453, 1181, 8906)
        } else if step < 11 {
            (4453, 1179, 8908)
        } else {
            (4454, 1214, 8908)
        };
        let out = engine.step_tick(&mk_obs(t, 93, vbat, ibat, vbus));
        for ev in &out.events {
            if let TickEvent::Log(msg) = ev {
                if msg.contains("PPS_FLOOR_RELIEF") {
                    saw_relief_log = true;
                    relief_at_ms = t;
                }
            }
        }
        if saw_relief_log {
            break;
        }
    }

    assert!(saw_relief_log, "engine must emit PPS_FLOOR_RELIEF after >=1.5s stuck at 2*vbat floor");
    assert!(
        (6_600..=7_200).contains(&relief_at_ms),
        "relief should fire right after 1.5s hold (expected 6600..7200ms, got {}ms)",
        relief_at_ms
    );
    let new_tgt = engine.active().unwrap().target.0;
    assert!(
        (1070..=1120).contains(&new_tgt),
        "relief target must align inside kernel deadband (~ibat-100mA), got {}",
        new_tgt
    );
}

#[test]
fn test_ufcs_pr_dt_probe_ladder_mode_and_reconciler() {
    use crate::control::{StartupObs, TickEvent};

    // 1. LadderMode kernel string parsing & param encoding
    assert_eq!(LadderMode::from_kernel_str("0"), LadderMode::Off);
    assert_eq!(LadderMode::from_kernel_str("N"), LadderMode::Off);
    assert_eq!(LadderMode::from_kernel_str("1"), LadderMode::LastRow);
    assert_eq!(LadderMode::from_kernel_str("Y"), LadderMode::LastRow);
    assert_eq!(LadderMode::from_kernel_str("2\n"), LadderMode::AllRows);
    assert_eq!(LadderMode::from_kernel_str("3"), LadderMode::Off);
    assert_eq!(LadderMode::AllRows.as_param(), "2");
    assert_eq!(LadderMode::AllRows.as_u8(), 2);

    // 2. Fail-closed DT probe for oplus,support_pr (only matches *ufcs* parent node)
    let (base_neg, env_neg) = make_temp_env("ufcs_pr_dt_neg");
    fs::create_dir_all(env_neg.dt_root.join("soc/oplus,display")).unwrap();
    fs::write(env_neg.dt_root.join("soc/oplus,display/oplus,support_pr"), b"").unwrap();
    assert!(!probe_ufcs_pr_from_dt(&env_neg));
    assert!(!detect_ufcs_pr(&env_neg));
    assert_eq!(
        fs::read_to_string(env_neg.ufcs_pr_cache_file()).unwrap().trim(),
        "0"
    );

    let (base_pos, env_pos) = make_temp_env("ufcs_pr_dt_pos");
    fs::create_dir_all(env_pos.dt_root.join("soc/oplus_chg/oplus,ufcs_charge")).unwrap();
    fs::write(
        env_pos.dt_root.join("soc/oplus_chg/oplus,ufcs_charge/oplus,support_pr"),
        b"",
    )
    .unwrap();
    assert!(probe_ufcs_pr_from_dt(&env_pos));
    assert!(detect_ufcs_pr(&env_pos));
    assert_eq!(
        fs::read_to_string(env_pos.ufcs_pr_cache_file()).unwrap().trim(),
        "1"
    );
    let recon_txt = run_recon(&env_pos);
    assert!(recon_txt.contains("ufcs_support_pr=1\n"), "{}", recon_txt);

    // 3. desired_ladder_mode matrix across PMS110 (PR) vs PJZ110 (non-PR) vs PPS vs SVOOC vs cold temp
    let pol_pms = test_fixture_policy("PMS110", "6.12-android16-6-4k").unwrap();
    let pol_op13 = test_fixture_policy("PJZ110", "6.6-android15-8-4k").unwrap();
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 15, true, UFCS_PR_FULL_TABLE_MIN_TEMP_01C),
        LadderMode::AllRows
    );
    // Even with user-lowered setpoint 4540 <= 4550 clamp, PR UFCS must still use AllRows(2)
    assert_eq!(
        desired_ladder_mode(CellMv(4540), &pol_pms, 15, true, 250),
        LadderMode::AllRows
    );
    // Cold <20.0°C falls back to LastRow(1) on PR UFCS
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 15, true, UFCS_PR_FULL_TABLE_MIN_TEMP_01C - 1),
        LadderMode::LastRow
    );
    // PPS(8) never uses AllRows(2) even on a PR device
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 8, true, 280),
        LadderMode::LastRow
    );
    // SVOOC(14) always Off
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_pms, 14, true, 280),
        LadderMode::Off
    );
    // Legacy non-PR PJZ110 UFCS stays strictly LastRow(1)
    assert_eq!(
        desired_ladder_mode(CellMv(4560), &pol_op13, 15, false, 300),
        LadderMode::LastRow
    );

    // 4. End-to-end HwReconciler & WebUI status: PR UFCS writes ladder_hook=2, switches to 1 on PPS, 0 on unplug
    fs::create_dir_all(&env_pos.cvchg_param_dir).unwrap();
    for p in ["full_hook", "ladder_hook", "warm_hook", "pdo_hook"] {
        fs::write(env_pos.cvchg_param_dir.join(p), "0\n").unwrap();
    }
    fs::write(env_pos.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(env_pos.cvchg_param_dir.join("puc_stat"), "10 4 1 0 1 1096 0 0\n").unwrap();
    fs::write(&env_pos.proc_modules, "cvchg 65536 0 - Live 0x0000000000000000\n").unwrap();
    for node in [
        "UFCS_CURR",
        "PPS_CURR",
        "VOOC_CURR",
        "COOL_DOWN",
        "FV_MAX",
        "GAUGE_UPDATE",
        "UFCS_DISABLE",
        "VOOC_DISABLE",
        "PPS_DISABLE",
        "CHG_DISABLE",
    ] {
        let d = env_pos.vot_dir.join(node);
        fs::create_dir_all(&d).unwrap();
        fs::write(d.join("force_active"), "0\n").unwrap();
        fs::write(d.join("force_val"), "0\n").unwrap();
        fs::write(d.join("status"), "effective=MAX_VOTER type=Min v=9100\n").unwrap();
    }
    fs::write(
        &env_pos.head_file,
        ",batt_temp,shell_temp,vbat_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,wired_vbus_mv,led_on,fv_mv,batt_rm,batt_fcc,batt_soh\n",
    )
    .unwrap();
    fs::write(
        &env_pos.content_file,
        ",250,250,4350,-9000,60,60,1,15,9200,0,4560,5400,9000,100\n",
    )
    .unwrap();

    let caps = PlatformCaps::probe(&env_pos);
    assert!(caps.has_ufcs_pr);
    let mut ctl = Controller::new(env_pos.clone());
    assert!(ctl.engine.caps.has_ufcs_pr);
    let (init_hw, _) = ctl.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(250),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "2".into(),
        warm_stat: None,
        svooc_stat: None,
    });
    ctl.apply_tick_output(crate::control::TickOutput {
        hw: init_hw,
        events: Vec::new(),
        sleep_ms: 0,
        exit_code: None,
    });

    let mut obs_ufcs = TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        batt: Some(BatteryLog {
            vbat_mv: 4350,
            ibat_ma: 9000,
            ui_soc: 60,
            batt_soc: 60,
            batt_temp: 250,
            shell_temp: 250,
            wired_online: 1,
            charge_type: 15,
            wired_vbus_mv: 9200,
            ..Default::default()
        }),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        ..Default::default()
    };
    let out_ufcs = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_ufcs.hw.hooks.ladder, LadderMode::AllRows);
    ctl.apply_tick_output(out_ufcs);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "2"
    );
    let (rc_st, st_txt) = dispatch_webui(&env_pos, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(st_txt.contains("LADDER_HOOK=2\n"), "{}", st_txt);
    assert!(st_txt.contains("CAPS_UFCS_PR=1\n"), "{}", st_txt);

    // Switch to PPS(8) with setpoint 4560 > 4550 -> reconciler downgrades ladder_hook 2 -> 1
    ctl.engine.cfg.pps_setpoint = 4560;
    obs_ufcs.now_ms = 3000;
    obs_ufcs.batt.as_mut().unwrap().charge_type = 8;
    obs_ufcs.adapter_power = 55_000;
    obs_ufcs.cpa_power = 55_000;
    let out_pps = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_pps.hw.hooks.ladder, LadderMode::LastRow);
    ctl.apply_tick_output(out_pps);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "1"
    );

    // Unplug -> reconciler resets ladder_hook to 0
    obs_ufcs.now_ms = 4000;
    obs_ufcs.usb_online = Some(false);
    obs_ufcs.batt.as_mut().unwrap().wired_online = 0;
    let out_off = ctl.engine.step_tick(&obs_ufcs);
    assert_eq!(out_off.hw.hooks.ladder, LadderMode::Off);
    assert!(out_off.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("unplugged"))));
    ctl.apply_tick_output(out_off);
    assert_eq!(
        fs::read_to_string(env_pos.cvchg_param_dir.join("ladder_hook")).unwrap().trim(),
        "0"
    );

    let _ = fs::remove_dir_all(base_neg);
    let _ = fs::remove_dir_all(base_pos);
}

#[test]
fn test_tr_throttle_tracker_suppresses_temp_switch_dip_and_rising_ramp() {
    let mk = |now_ms: u64, eligible: bool, v_high: bool, cur_ibus: i64| TrThrottleObs {
        now_ms,
        eligible,
        v_high,
        discharging: false,
        cap: BusMa(9100),
        target: BusMa(9100),
        ceiling: BusMa(9100),
        peak_ibus: BusMa(7900),
        cur_ibus: BusMa(cur_ibus),
    };

    // 1. Reproduce Issue #9 PMS110 11:27:02 (25°C temp-range switch dip -> recovery ramp):
    //    7500 -> 0 -> 1419 -> 3885 -> 3870 -> 4954 -> 6500 -> 7500 must NOT false-trigger TR.
    let mut trk = TrThrottleTracker::default();
    assert!(!trk.step(mk(200_000, true, true, 7500)));
    assert!(!trk.step(mk(201_000, true, true, 0))); // dip arms 15s grace
    assert!(!trk.step(mk(205_000, true, true, 1419))); // still <2000 extends grace to 220_000
    assert!(!trk.step(mk(208_000, true, true, 3885)));
    assert!(!trk.step(mk(209_000, true, true, 3870)));
    assert!(!trk.step(mk(210_000, true, true, 4954)));
    assert_eq!(trk.hits, 0, "post-dip recovery ramp inside 15s grace must not accumulate TR hits");

    // 2. Once 15s grace expires, the upward step 4954 -> 5900 still resets hits (rising);
    //    then 3 settled ticks at the 5900mA throttled plateau trigger TR cleanly.
    assert!(!trk.step(mk(220_000, true, true, 5900)));
    assert_eq!(trk.hits, 0, "rising step 4954 -> 5900 resets throttle hits");
    assert!(!trk.step(mk(221_000, true, true, 5900)));
    assert_eq!(trk.hits, 1);
    assert!(!trk.step(mk(222_000, true, true, 5900)));
    assert_eq!(trk.hits, 2);
    assert!(trk.step(mk(223_000, true, true, 5900)));
    assert_eq!(trk.hits, 3);

    // 3. Outside dip grace, active upward ramp (+150mA/tick) still resets throttle hits.
    trk.reset();
    assert!(!trk.step(mk(300_000, true, true, 7500)));
    assert!(!trk.step(mk(301_000, true, true, 5000)));
    assert_eq!(trk.hits, 1);
    assert!(!trk.step(mk(302_000, true, true, 5000)));
    assert_eq!(trk.hits, 2);
    assert!(!trk.step(mk(303_000, true, true, 5000 + TR_RECOVERY_RISE_MA)));
    assert_eq!(trk.hits, 0, "active upward recovery rise must reset throttle hits");

    // 4. Genuine 3-tick steady adapter throttle without dip triggers immediately (zero added delay).
    trk.reset();
    assert!(!trk.step(mk(400_000, true, true, 7500)));
    assert!(!trk.step(mk(401_000, true, true, 5900)));
    assert!(!trk.step(mk(402_000, true, true, 5900)));
    assert!(trk.step(mk(403_000, true, true, 5900)));

    // 5. Dip observed while eligible=false (just before min_ms) still protects ticks right after min_ms.
    trk.reset();
    assert!(!trk.step(mk(500_000, false, false, 3000))); // !v_high dip
    assert_eq!(trk.dip_until_ms, 500_000 + TR_DIP_RECOVERY_GRACE_MS);
    assert!(!trk.step(mk(505_000, true, true, 4500)));
    assert!(!trk.step(mk(506_000, true, true, 4500)));
    assert!(!trk.step(mk(507_000, true, true, 4500)));
    assert_eq!(trk.hits, 0);
}

#[test]
fn test_audit_fixes_stale_ko_ladder_fallback_dt_neg_cache_svooc_canary_and_fs_piecewise() {
    use crate::control::SvoocStat;
    use crate::control::{StartupObs, TickObs};
    use crate::service::sync_svooc_init_cap_for;
    use crate::sys::read_trimmed;

    // 1. Piecewise FAILSAFE parity: fv <= 4540 => sp + 20; fv >= 4550 => sp + 15
    let (base, env) = make_temp_env("audit_fixes_all5");
    for &(fv_sw, want_fv, want_fs) in &[
        (4470u32, 4470i64, 4490i64),
        (4485, 4485, 4505),
        (4500, 4500, 4520),
        (4520, 4520, 4540),
        (4540, 4540, 4560),
        (4550, 4550, 4565),
        (4560, 4560, 4575),
        (4600, 4560, 4575),
    ] {
        configure_mock_hw(
            &env,
            MockHwSpec {
                ufcs_sw_vbat: fv_sw,
                ..OP13_HW
            },
        );
        let pol = DevicePolicy::resolve(&env, 0);
        assert_eq!(pol.fv_default, CellMv(want_fv), "fv_sw={}", fv_sw);
        assert_eq!(pol.failsafe, CellMv(want_fs), "fv_sw={}", fv_sw);
        assert!(pol.is_valid_voltage_hierarchy());
    }

    // 2. cached_dt_chg_cal writes negative cache when dt_root exists but contains no charging props
    clear_mock_dt_and_caches(&env);
    assert!(!env.dt_chg_fv_cache_file().exists());
    let _ = DevicePolicy::resolve(&env, 0);
    assert!(
        env.dt_chg_fv_cache_file().is_file(),
        "empty existing dt_root must write negative cache to avoid repeated walks"
    );
    let neg_txt = fs::read_to_string(env.dt_chg_fv_cache_file()).unwrap();
    assert!(neg_txt.contains("ufcs_sw=0") && neg_txt.contains("over_hi=0"), "{}", neg_txt);
    // Subsequent resolve hits negative cache instead of re-walking DT
    write_fdt_u32_arr(
        &env.dt_root
            .join("soc/oplus,ufcs_charge/oplus,ufcs_full_normal_sw_vbat"),
        &[4560],
    );
    let pol_cached_neg = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_cached_neg.fv_default, CellMv(4560)); // from battery_log fallback, NOT DT
    let recon_dt = run_recon(&env); // run_recon probes fresh DT directly
    assert!(recon_dt.contains("dt_ufcs_sw_vbat=4560\n"), "{}", recon_dt);

    // 3. Stale v2.4.2 ko (ko_abi=7): UFCS PR AllRows(2) immediately latches fallback LastRow(1)
    configure_mock_hw(&env, OP13_HW);
    fs::write(
        env.dt_root.join("soc/oplus,ufcs_charge/oplus,support_pr"),
        b"",
    )
    .unwrap();
    let _ = fs::remove_file(env.ufcs_pr_cache_file());
    fs::write(env.cvchg_param_dir.join("ko_abi"), "7\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("puc_stat"),
        "10 2 1 0 1 888 0 0\n",
    )
    .unwrap();
    let mut ctl_stale = Controller::new(env.clone());
    let (hw0, _) = ctl_stale.engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(300),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    ctl_stale.apply_tick_output(crate::control::TickOutput {
        hw: hw0,
        events: Vec::new(),
        sleep_ms: 0,
        exit_code: None,
    });
    let out_pr = ctl_stale.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 5000,
            batt_temp: 300,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert_eq!(out_pr.hw.hooks.ladder, LadderMode::AllRows);
    ctl_stale.apply_tick_output(out_pr);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("ladder_hook")).as_deref(),
        Some("1"),
        "stale KO_ABI=7 must fall back to ladder_hook=1 instead of writing 2"
    );

    // 4. svooc_canary=1 short-circuits sync_svooc_init_cap_for & HwReconciler SVOOC writes cleanly
    configure_mock_hw(&env, PKG110_HW);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"),
        &[3],
    );
    let _ = fs::remove_file(env.voocphy_support_cache_file());
    fs::write(env.cvchg_param_dir.join("svooc_canary"), "1\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_init_cap_ma"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_ibus_ma"), "0\n").unwrap();
    let (cfg_sv, pol_sv) = load_config_and_policy(&env);
    assert!(sync_svooc_init_cap_for(&env, &cfg_sv, &pol_sv));
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(),
        Some("0"),
        "svooc_canary=1 must prevent sync_svooc_init_cap_for from writing non-zero cap"
    );
    let mut ctl_sv = Controller::new(env.clone());
    let sv_ok = Some(SvoocStat {
        curr_ok: true,
        full_ok: true,
        warm_ok: true,
        ap_seen: 12,
        warm_cap: true,
        warm_act: true,
        warm_orig: Temp01C(440),
        warm_tgt: Temp01C(495),
        warm_hi: Temp01C(500),
        txbuff_ok: true,
        ..Default::default()
    });
    let out_sv = ctl_sv.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: sv_ok,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 45,
            vbat_mv: 4200,
            ibat_ma: 8000,
            batt_temp: 330,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    ctl_sv.apply_tick_output(out_sv);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_init_cap_ma")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("svooc_ibus_ma")).as_deref(),
        Some("0")
    );

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_night_thermal_window_config_and_engine_smooth_switch() {
    use crate::config::{is_night_window, is_valid_hhmm};
    use crate::control::{ControlEngine, StartupObs, TickObs};

    // 1. Pure HHMM validation and cross-midnight / daytime window semantics
    assert!(is_valid_hhmm(0));
    assert!(is_valid_hhmm(700));
    assert!(is_valid_hhmm(2359));
    assert!(!is_valid_hhmm(-1));
    assert!(!is_valid_hhmm(2360));
    assert!(!is_valid_hhmm(2400));

    // Cross-midnight: 23:00 -> 07:00
    assert!(is_night_window(Some(2300), 2300, 700));
    assert!(is_night_window(Some(2359), 2300, 700));
    assert!(is_night_window(Some(0), 2300, 700));
    assert!(is_night_window(Some(659), 2300, 700));
    assert!(!is_night_window(Some(700), 2300, 700));
    assert!(!is_night_window(Some(2259), 2300, 700));
    assert!(!is_night_window(Some(1200), 2300, 700));
    // Same-day: 01:00 -> 05:30
    assert!(is_night_window(Some(100), 100, 530));
    assert!(is_night_window(Some(529), 100, 530));
    assert!(!is_night_window(Some(530), 100, 530));
    assert!(!is_night_window(Some(59), 100, 530));
    // Fail-safe on unlocked timezone or equal/invalid bounds
    assert!(!is_night_window(None, 2300, 700));
    assert!(!is_night_window(Some(2330), 2300, 2300));
    assert!(!is_night_window(Some(2330), 2500, 700));

    // 2. Config round-trip, validation & sanitize
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    assert_eq!(cfg.night_thermal_enable, 0);
    assert_eq!(cfg.effective_thermal_target(true), 450);
    cfg.set_var("NIGHT_THERMAL_ENABLE", "1").unwrap();
    cfg.set_var("NIGHT_THERMAL_START", "2230").unwrap();
    cfg.set_var("NIGHT_THERMAL_END", "630").unwrap();
    cfg.set_var("NIGHT_THERMAL_TARGET", "380").unwrap();
    assert!(cfg.validate_for(&pol).is_ok());
    assert_eq!(cfg.effective_thermal_target(false), 450);
    assert_eq!(cfg.effective_thermal_target(true), 380);

    let mut bad_win = cfg.clone();
    bad_win.night_thermal_end = 2230;
    assert_eq!(
        bad_win.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_WINDOW"
    );
    // Equal start/end window is rejected when enabled or when explicitly updated via cmd_set_conf,
    // while sanitize_for resets both window bounds to 2300/700 to avoid self-deadlock when disabled.
    let mut bad_win_off = bad_win.clone();
    bad_win_off.night_thermal_enable = 0;
    assert!(bad_win_off.validate_for(&pol).is_ok());
    bad_win.sanitize_for(&pol);
    assert_eq!(bad_win.night_thermal_enable, 0);
    assert_eq!(bad_win.night_thermal_start, 2300);
    assert_eq!(bad_win.night_thermal_end, 700);

    let (wbase, wenv) = make_temp_env("night_win_deadlock");
    fs::write(
        &wenv.conf_path,
        "THERMAL_TARGET=450\nNIGHT_THERMAL_ENABLE=0\nNIGHT_THERMAL_START=2200\nNIGHT_THERMAL_END=2200\n",
    )
    .unwrap();
    // Unrelated edits must NOT be deadlocked by pre-existing equal disabled window.
    let (rc_ok, out_ok) = dispatch_webui(&wenv, &["set_conf".into(), "THERMAL_TARGET=440".into()]);
    assert_eq!(rc_ok, 0, "{}", out_ok);
    // Explicitly submitting equal start/end must still be rejected even when switch is off.
    let (rc_bad, out_bad) = dispatch_webui(
        &wenv,
        &[
            "set_conf".into(),
            "NIGHT_THERMAL_START=2100".into(),
            "NIGHT_THERMAL_END=2100".into(),
        ],
    );
    assert_ne!(rc_bad, 0);
    assert!(out_bad.contains("NIGHT_THERMAL_WINDOW"), "{}", out_bad);
    let _ = fs::remove_dir_all(wbase);

    let mut bad_min = cfg.clone();
    bad_min.night_thermal_start = 1299;
    assert_eq!(
        bad_min.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_START"
    );

    let mut bad_tgt = cfg.clone();
    bad_tgt.night_thermal_target = 510;
    assert_eq!(
        bad_tgt.validate_for(&pol).unwrap_err().detail,
        "NIGHT_THERMAL_TARGET"
    );

    // 3. ControlEngine switches thermal target smoothly day -> night -> day without dropping ActiveSession
    let (tbase, tenv) = make_temp_env("night_thermal_eng");
    let caps = PlatformCaps::probe(&tenv);
    let (mut eng, _) = ControlEngine::new(cfg, pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(360),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_batt = |temp: i64| BatteryLog {
        charge_type: 15,
        wired_online: 1,
        wired_vbus_mv: 9200,
        ui_soc: 45,
        vbat_mv: 4200,
        ibat_ma: 8000,
        batt_temp: temp,
        ..Default::default()
    };
    let o_day = eng.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(390)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.active().is_some());
    assert!(!eng.session.night_active);
    let _ = o_day;

    let o_night = eng.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(405)),
        night_active: true,
        ..TickObs::default()
    });
    assert!(eng.active().is_some(), "night switch must keep ActiveSession alive");
    assert!(eng.session.night_active);
    assert!(
        o_night
            .events
            .iter()
            .any(|e| matches!(e, crate::control::TickEvent::Log(s) if s.contains("NIGHT_THERMAL active=1 eff_tgt=380"))),
        "{:?}",
        o_night.events
    );
    assert!(eng.active().unwrap().target.0 < 9100 || eng.session.thermal.ceil < 9100);

    let o_day2 = eng.step_tick(&TickObs {
        now_ms: 4000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(405)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.active().is_some());
    assert!(!eng.session.night_active);
    assert!(
        o_day2
            .events
            .iter()
            .any(|e| matches!(e, crate::control::TickEvent::Log(s) if s.contains("NIGHT_THERMAL active=0 eff_tgt=450"))),
        "{:?}",
        o_day2.events
    );
    let _ = fs::remove_dir_all(tbase);
}

#[test]
fn test_thermal_drop_anchors_live_current_and_night_to_day_recovers_cv() {
    use crate::control::{ControlEngine, StartupObs, TickEvent, TickObs};

    let (tbase, tenv) = make_temp_env("thermal_anchor_recover");
    let caps = PlatformCaps::probe(&tenv);
    let pol = DevicePolicy::op13_baseline();
    let mut cfg = Config::default_for(&pol);
    cfg.thermal_target = 495;
    cfg.engage_max_temp = 495;
    cfg.engage_resume_temp = 475;
    cfg.night_thermal_enable = 1;
    cfg.night_thermal_target = 350;
    cfg.soc_cv_only = 85;

    let (mut eng, _) = ControlEngine::new(cfg, pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(365),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });

    let mk_batt = |soc: i64, vbat: i64, ibat_ma: i64, temp: i64| BatteryLog {
        charge_type: 15,
        ui_soc: soc,
        batt_soc: soc,
        vbat_mv: vbat,
        ibat_ma,
        ibat_raw: -ibat_ma,
        batt_temp: temp,
        shell_temp: temp,
        wired_online: 1,
        wired_vbus_mv: 9000,
        discharging: false,
        led_on: false,
        ..Default::default()
    };

    // 1. Engage in daytime (`49.5°C`), then reach CV zone at `vbat=4560` with `ibat≈2800mA`
    let _ = eng.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(84, 4560, 2800, 373)),
        night_active: false,
        ..TickObs::default()
    });
    assert!(eng.state_snapshot().in_cv_zone);
    assert_eq!(eng.session.thermal.ith_cur, 9100);

    // 2. Enter night thermal (`35.0°C`) while `temp=37.3°C >= 35.0°C` -> must anchor immediately
    //    to live charging current (`<= 2800mA`), NOT slew down from `9100mA`!
    let o_drop = eng.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(86, 4555, 2700, 373)),
        night_active: true,
        ..TickObs::default()
    });
    assert!(
        o_drop
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_ANCHOR 9100->"))),
        "{:?}",
        o_drop.events
    );
    assert!(
        eng.session.thermal.ith_cur <= 2700,
        "ith_cur={} should anchor immediately to <=2700mA",
        eng.session.thermal.ith_cur
    );

    // 3. Drive real night-thermal derate via external TickObs (ZERO active_mut() tampering!)
    let mut now = 4000u64;
    for i in 0..45i64 {
        let v = (4555 - i * 4).max(4380);
        let ib = (2700 - i * 45).max(910);
        let _ = eng.step_tick(&TickObs {
            now_ms: now,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(87, v, ib, 390)),
            night_active: true,
            ..TickObs::default()
        });
        now += 1000;
    }
    let ith_night_low = eng.session.thermal.ith_cur;
    let tgt_night_low = eng.active().unwrap().target.0;
    assert!(ith_night_low < 1500 && tgt_night_low < 1500, "night thermal must derate below 1500mA: ith={} tgt={}", ith_night_low, tgt_night_low);

    // 4. Discharging edge tick preserves `last_target`; then night -> day (`35.0°C -> 49.5°C`)
    //    recovers both thermal ceiling and continuous VoltageCvVoter smoothly at SOC=87%!
    now += 1000;
    let mut dis_batt = mk_batt(87, 4380, 0, 372);
    dis_batt.discharging = true;
    let _ = eng.step_tick(&TickObs {
        now_ms: now,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(dis_batt),
        night_active: false,
        ..TickObs::default()
    });
    assert_eq!(
        eng.session.thermal.last_target,
        Some(350),
        "discharging tick must preserve prev thermal target for next charging tick"
    );
    for i in 1..=16u64 {
        now += 1500;
        let _ = eng.step_tick(&TickObs {
            now_ms: now,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(87, 4380 + (i as i64), tgt_night_low + (i as i64) * 30, 372)),
            night_active: false,
            ..TickObs::default()
        });
    }
    assert!(
        eng.session.thermal.ith_cur > ith_night_low + 100
            && eng.active().unwrap().target.0 > tgt_night_low,
        "expected continuous night->day recovery at SOC=87%, got ith {}->{} target {}->{}",
        ith_night_low,
        eng.session.thermal.ith_cur,
        tgt_night_low,
        eng.active().unwrap().target.0
    );

    // 5. Steady CV at temp == eff_tgt with screen-off background load dip must NOT
    //    ratchet ith_cur down or emit THERMAL_ANCHOR.
    let (tbase2, tenv2) = make_temp_env("cv_steady_no_ratchet");
    let caps2 = PlatformCaps::probe(&tenv2);
    let pol2 = DevicePolicy::op13_baseline();
    let mut cfg2 = Config::default_for(&pol2);
    cfg2.thermal_target = 400;
    cfg2.night_thermal_enable = 0;
    cfg2.soc_cv_only = 85;
    let (mut eng2, _) = ControlEngine::new(cfg2, pol2, caps2, true);
    let _ = eng2.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(400),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let _ = eng2.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4560, 2600, 400)),
        night_active: false,
        ..TickObs::default()
    });
    let ith2_before = eng2.session.thermal.ith_cur;
    let o_dip = eng2.step_tick(&TickObs {
        now_ms: 3000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4520, 1300, 400)),
        night_active: false,
        ..TickObs::default()
    });
    assert_eq!(
        eng2.session.thermal.ith_cur, ith2_before,
        "steady CV screen-off dip must not ratchet ith_cur down"
    );
    assert!(
        !o_dip
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(s) if s.contains("THERMAL_ANCHOR"))),
        "{:?}",
        o_dip.events
    );

    // 6. Multi-tick recovery survives transient vbat == stop on transition tick,
    //    and rising slope60 > 0 far below target (`err <= -20 && pred <= target - 10`) still climbs.
    let (tbase3, tenv3) = make_temp_env("thermal_multitick_recover");
    let caps3 = PlatformCaps::probe(&tenv3);
    let pol3 = DevicePolicy::op13_baseline();
    let mut cfg3 = Config::default_for(&pol3);
    cfg3.thermal_target = 450;
    cfg3.night_thermal_enable = 1;
    cfg3.night_thermal_target = 350;
    let (mut eng3, _) = ControlEngine::new(cfg3, pol3, caps3, true);
    let _ = eng3.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(360),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mut t3 = 2000u64;
    for i in 0..45i64 {
        let _ = eng3.step_tick(&TickObs {
            now_ms: t3,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(88, 4560 - i.min(30), 1500 - (i * 12).min(590), 385)),
            night_active: true,
            ..TickObs::default()
        });
        t3 += 1000;
    }
    let ith3_low = eng3.session.thermal.ith_cur;
    let tgt3_low = eng3.active().unwrap().target.0;
    assert!(ith3_low < 1500, "night thermal must derate naturally: {}", ith3_low);
    let _ = eng3.step_tick(&TickObs {
        now_ms: t3,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4530, tgt3_low, 360)),
        night_active: false,
        ..TickObs::default()
    });
    t3 += 1000;
    let _ = eng3.step_tick(&TickObs {
        now_ms: t3,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(mk_batt(88, 4420, tgt3_low, 360)),
        night_active: false,
        ..TickObs::default()
    });
    let ith_before = eng3.session.thermal.ith_cur;
    for i in 1..=20u64 {
        let _ = eng3.step_tick(&TickObs {
            now_ms: t3 + i * 1500,
            usb_online: Some(true),
            adapter_power: 100_000,
            cpa_power: 100_000,
            cvchg_loaded: true,
            batt: Some(mk_batt(88, 4425 + (i as i64) % 5, tgt3_low + (i as i64) * 10, 360 + (i / 5) as i64)),
            night_active: false,
            ..TickObs::default()
        });
    }
    assert!(
        eng3.session.thermal.ith_cur > ith_before + 100 && eng3.active().unwrap().target.0 > tgt3_low,
        "expected recovery even with gentle slope60 > 0 well below target: ith {} -> {}, target {} -> {}",
        ith_before,
        eng3.session.thermal.ith_cur,
        tgt3_low,
        eng3.active().unwrap().target.0
    );

    let _ = fs::remove_dir_all(tbase);
    let _ = fs::remove_dir_all(tbase2);
    let _ = fs::remove_dir_all(tbase3);
}

#[test]
fn test_pps_55w_runtime_unlock_dt_gate_power_reconciler_and_webui() {
    use crate::control::{parse_pps_unlock_stat, Controller, PpsUnlockStat, TickObs};
    use crate::device::{run_recon, DevicePolicy};
    use crate::power::{cap_for_proto_req, ProtoCapReq};
    use crate::sys::{clear_kernel_hooks, read_trimmed, BatteryLog};
    use crate::webui::dispatch_webui;

    let (base, env) = make_temp_env("pps_55w_unlock");

    // 1. PpsUnlockStat 8-col parser & fail-closed readiness gate
    let st_ok = parse_pps_unlock_stat("1 1 1 4400 6400 6400 0 1").unwrap();
    assert!(st_ok.is_ready_for_target(6400));
    assert!(!st_ok.is_ready_for_target(11400));
    let st_native = parse_pps_unlock_stat("1 1 0 6400 6400 0 0 0").unwrap();
    assert!(st_native.is_ready_for_target(6400));
    let st_cur_low = parse_pps_unlock_stat("1 1 0 6400 4400 0 0 0").unwrap();
    assert!(!st_cur_low.is_ready_for_target(6400));
    let st_canary = parse_pps_unlock_stat("1 1 0 4400 4400 6400 1 1").unwrap();
    assert!(!st_canary.is_ready_for_target(6400));
    let st_noscan = parse_pps_unlock_stat("0 0 0 0 0 6400 0 0").unwrap();
    assert!(!st_noscan.is_ready_for_target(6400));
    assert!(parse_pps_unlock_stat("1 1 1").is_none());

    // 2. ProtoCapReq power decoupling & 3A anti-overdrive + 55W envelope clamp
    let unlocked_5a = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_5a.power_mw, unlocked_5a.cap_ma), (55_000, 5000));

    let unlocked_3a_cable = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 33_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_3a_cable.power_mw, unlocked_3a_cable.cap_ma), (33_000, 3000));

    let unlocked_65w_clamped = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 65_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 6000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: true,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((unlocked_65w_clamped.power_mw, unlocked_65w_clamped.cap_ma), (55_000, 5000));

    let locked_stock = cap_for_proto_req(ProtoCapReq {
        chgtype: 8,
        adp_mw: 55_000,
        cpa_mw: 33_000,
        ufcs_cap_max: 9100,
        pps_cap_max: 5000,
        svooc_cap_max: 9100,
        pps_55w_unlock_active: false,
        ..Default::default()
    })
    .unwrap();
    assert_eq!((locked_stock.power_mw, locked_stock.cap_ma), (33_000, 3000));

    // 3. Runtime DT phandle probe for pps_cp_max_ma & pps_55w_unlockable
    // 3a. PKR110-like (2S, PPS=3000mA, virtual_cp=[13700, 0], VOOC=100W) -> unlockable, target=6400
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x76]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,ufcs_virtual_cp/phandle"), &[0x76]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,ufcs_virtual_cp/oplus,input_curr_max_ma"),
        &[13700, 0],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_2s = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_2s.pps_cp_max_ma, Some(13700));
    assert!(pol_2s.pps_55w_unlockable);
    assert_eq!(pol_2s.pps_ibat_over_target_ma(), 6400);

    // Legacy cache without `pps_cp_ma=` must auto-invalidate and re-probe DT
    fs::write(
        env.dt_chg_fv_cache_file(),
        "ufcs_sw=4560 pps_sw=4500 pps_nh=4480 ufcs_ma=9100 pps_ma=3000 vooc_w=100 over_hi=510\n",
    )
    .unwrap();
    let pol_reprobed = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_reprobed.pps_cp_max_ma, Some(13700));
    assert!(pol_reprobed.pps_55w_unlockable);
    assert!(
        fs::read_to_string(env.dt_chg_fv_cache_file())
            .unwrap()
            .contains("pps_cp_ma=13700")
    );

    // 3b. Single-3A CP SKU (PHZ110-like: input_curr_max_ma=[3000]) -> NOT unlockable
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x05]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,virtual_cp/phandle"), &[0x05]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,virtual_cp/oplus,input_curr_max_ma"),
        &[3000],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_3a = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_3a.pps_cp_max_ma, Some(3000));
    assert!(!pol_3a.pps_55w_unlockable);

    // 3c. Dual-4A CP 1S SKU (PLF110-like: input_curr_max_ma=[4000, 4000]) -> unlockable, target=11400
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[1]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x81]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,virtual_cp/phandle"), &[0x81]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,virtual_cp/oplus,input_curr_max_ma"),
        &[4000, 4000],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[80]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    let pol_1s = DevicePolicy::resolve(&env, 0);
    assert_eq!(pol_1s.pps_cp_max_ma, Some(8000));
    assert!(pol_1s.pps_55w_unlockable);
    assert_eq!(pol_1s.pps_ibat_over_target_ma(), 11400);

    // 4. End-to-end WebUI set_conf + status + recon + HwReconciler sync & clear on unlockable 2S SKU
    clear_mock_dt_and_caches(&env);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus_chg/oplus,batt_num"), &[2]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,curr_max_ma"), &[3000]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,pps_charge/oplus,cp_ic"), &[0x76]);
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,ufcs_virtual_cp/phandle"), &[0x76]);
    write_fdt_u32_arr(
        &env.dt_root.join("soc/oplus,ufcs_virtual_cp/oplus,input_curr_max_ma"),
        &[13700],
    );
    write_fdt_u32_arr(&env.dt_root.join("soc/oplus,vooc/oplus,vooc_power_max_w"), &[100]);
    fs::write(
        env.vot_dir.join("PPS_CURR/status"),
        "PPS_CURR: MAX_VOTER:\t\ten=1 v=3000\nPPS_CURR: effective=MAX_VOTER type=Min v=3000\n",
    )
    .unwrap();
    fs::create_dir_all(&env.cvchg_param_dir).unwrap();
    fs::write(env.cvchg_param_dir.join("ko_abi"), "10\n").unwrap();
    fs::write(env.cvchg_param_dir.join("full_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("ladder_vbat"), "4570\n").unwrap();
    fs::write(env.cvchg_param_dir.join("warm_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pdo_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pps_unlock_55w"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("pps_ibat_target_ma"), "0\n").unwrap();
    fs::write(
        env.cvchg_param_dir.join("pps_unlock_stat"),
        "1 1 1 4400 6400 6400 0 1\n",
    )
    .unwrap();
    fs::write(&env.adp_file, "55000\n").unwrap();
    fs::write(&env.cpa_file, "33000\n").unwrap();
    fs::write(
        &env.content_file,
        ",350,350,4050,4045,-3000,45,45,1,8,0,0,8200,0,4560,0,0,0,0,0,0,0,0,0,0,0,0\n",
    )
    .unwrap();

    let (rc_set, out_set) = dispatch_webui(
        &env,
        &[
            "set_conf".into(),
            "PPS_55W_UNLOCK=1".into(),
            "PPS_CAP_MAX=5000".into(),
        ],
    );
    assert_eq!(rc_set, 0, "set_conf PPS_55W_UNLOCK=1 failed: {}", out_set);

    let (rc_st, out_st) = dispatch_webui(&env, &["status".into()]);
    assert_eq!(rc_st, 0);
    assert!(out_st.contains("POLICY_PPS_55W_UNLOCKABLE=1\n"), "{}", out_st);
    assert!(out_st.contains("POLICY_PPS_CP_MAX_MA=13700\n"), "{}", out_st);
    assert!(out_st.contains("POLICY_PPS_IBAT_TARGET_MA=6400\n"), "{}", out_st);
    assert!(out_st.contains("CFG_PPS_55W_UNLOCK=1\n"), "{}", out_st);
    assert!(out_st.contains("DYN_CAP=5000\n"), "{}", out_st);
    assert!(out_st.contains("PPS_UNLOCK_STAT=1 1 1 4400 6400 6400 0 1\n"), "{}", out_st);

    // 3A cable (adp=33000) -> WebUI DYN_CAP drops back to 3000
    fs::write(&env.adp_file, "33000\n").unwrap();
    let (_, out_st_3a) = dispatch_webui(&env, &["status".into()]);
    assert!(out_st_3a.contains("DYN_CAP=3000\n"), "{}", out_st_3a);
    fs::write(&env.adp_file, "55000\n").unwrap();

    let recon = run_recon(&env);
    assert!(recon.contains("dt_pps_cp_max_ma=13700\n"), "{}", recon);
    assert!(recon.contains("pps_55w_unlockable=1\n"), "{}", recon);
    assert!(recon.contains("pps_unlock_stat=1 1 1 4400 6400 6400 0 1\n"), "{}", recon);

    // Controller + HwReconciler writes pps_ibat_target_ma=6400 & pps_unlock_55w=1 on PPS engage, clears on unplug
    let mut ctl = Controller::new(env.clone());
    let out_eng = ctl.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: Some(PpsUnlockStat {
            scan_ok: true,
            captured: true,
            active: true,
            orig_ma: 4400,
            cur_ma: 6400,
            target_ma: 6400,
            canary: false,
            patched: 1,
        }),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(out_eng.hw.hooks.pps_unlock_55w);
    assert_eq!(out_eng.hw.hooks.pps_ibat_target_ma, 6400);
    assert_eq!(ctl.engine.effective_cap_ma(), 5000);
    ctl.apply_tick_output(out_eng);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("6400")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("1")
    );

    // 5. Kernel canary trip must disarm pps_unlock_55w purely from `obs.pps_unlock_stat`
    //    WITHOUT HwReconciler re-reading `pps_unlock_stat` from sysfs (single-read invariant!).
    let _ = fs::remove_file(env.cvchg_param_dir.join("pps_unlock_stat"));
    let out_canary = ctl.engine.step_tick(&TickObs {
        now_ms: 2000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: parse_pps_unlock_stat("1 1 0 4400 4400 6400 1 1"),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(out_canary.hw.hooks.pps_unlock_canary);
    assert!(!out_canary.hw.hooks.pps_unlock_55w);
    assert_eq!(out_canary.hw.hooks.pps_ibat_target_ma, 0);
    assert_eq!(ctl.engine.effective_cap_ma(), 3000);
    ctl.apply_tick_output(out_canary);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("0")
    );

    // 6. PPS_ENABLE=0 with PPS_55W_UNLOCK=1 must NOT arm pps_unlock_55w or raise DYN_CAP
    fs::write(
        env.cvchg_param_dir.join("pps_unlock_stat"),
        "1 1 1 4400 6400 6400 0 1\n",
    )
    .unwrap();
    let (rc_dis, out_dis) = dispatch_webui(&env, &["set_conf".into(), "PPS_ENABLE=0".into()]);
    assert_eq!(rc_dis, 0, "set_conf PPS_ENABLE=0 failed: {}", out_dis);
    let (_, out_st_dis) = dispatch_webui(&env, &["status".into()]);
    assert!(out_st_dis.contains("DYN_CAP=3000\n"), "{}", out_st_dis);
    let mut ctl_dis = Controller::new(env.clone());
    let out_dis_tick = ctl_dis.engine.step_tick(&TickObs {
        now_ms: 1000,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 33_000,
        cvchg_loaded: true,
        pps_unlock_stat: parse_pps_unlock_stat("1 1 1 4400 6400 6400 0 1"),
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 8200,
            ui_soc: 45,
            vbat_mv: 4050,
            ibat_ma: 3000,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(
        !out_dis_tick.hw.hooks.pps_unlock_55w,
        "PPS_ENABLE=0 must never arm pps_unlock_55w"
    );
    assert_eq!(out_dis_tick.hw.hooks.pps_ibat_target_ma, 0);

    clear_kernel_hooks(&env);
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_unlock_55w")).as_deref(),
        Some("0")
    );
    assert_eq!(
        read_trimmed(&env.cvchg_param_dir.join("pps_ibat_target_ma")).as_deref(),
        Some("0")
    );

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_stock_csv_tracker_throttle_and_triggers() {
    let mk = |now_ms: u64, ui_soc: i64, ibat_ma: i64, discharging: bool, phase: &'static str| {
        StockCsvSample {
            now_ms,
            ui_soc,
            ibat_ma,
            discharging,
            phase,
        }
    };

    let mut tr = StockCsvTracker::default();
    assert!(!tr.step_tail(mk(0, 50, 1200, false, "idle")));
    assert!(!tr.step_tail(mk(100_000, 51, 1200, false, "done_full")));

    tr.arm();
    assert!(tr.step_tail(mk(10_000, 86, 1400, false, "idle")));

    // Strictly throttled below STOCK_CSV_INTERVAL_MS when soc & phase are unchanged
    assert!(!tr.step_tail(mk(10_000, 86, 1400, false, "idle")));
    assert!(!tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS - 1, 86, 1400, false, "idle")));
    // Fires exactly at STOCK_CSV_INTERVAL_MS
    assert!(tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS, 86, 1400, false, "idle")));
    assert!(!tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS + 2000, 86, 1400, false, "idle")));

    // Fires immediately on ui_soc change even within throttle interval
    assert!(tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS + 2000, 87, 1300, false, "idle")));
    assert!(!tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS + 4000, 87, 1300, false, "idle")));

    // Fires immediately on phase change even within throttle interval
    assert!(tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS + 4000, 87, 800, false, "done_full")));
    assert!(!tr.step_tail(mk(10_000 + STOCK_CSV_INTERVAL_MS + 4200, 87, 800, false, "done_full")));

    // Full-charge 100% still tapering at 400mA (> 50mA) must NOT quiesce
    let t_base = 100_000u64;
    tr.observe_emitted(t_base, 100, "done_full");
    for step in 1..=10u64 {
        let t = t_base + step * STOCK_CSV_INTERVAL_MS;
        assert!(
            tr.step_tail(mk(t, 100, 400, false, "done_full")),
            "active 100% trickle taper (400mA) must keep recording at step={}",
            step
        );
        assert!(!tr.quiesced);
    }

    // Once current drops <= STOCK_CSV_QUIET_MAX_IBAT_MA (50mA) at 100% for STOCK_CSV_QUIET_STOP_MS (60s),
    // tracker quiesces and stays silent across overnight plug-in (even with minor <150mA gauge jitter).
    let t_q0 = t_base + 11 * STOCK_CSV_INTERVAL_MS;
    assert!(tr.step_tail(mk(t_q0, 100, STOCK_CSV_QUIET_MAX_IBAT_MA, false, "done_full")));
    assert!(!tr.quiesced);
    // Intermediate ticks before 60s still emit at 10s cadence
    for step in 1..=(STOCK_CSV_QUIET_STOP_MS / STOCK_CSV_INTERVAL_MS - 1) {
        let t = t_q0 + step * STOCK_CSV_INTERVAL_MS;
        assert!(tr.step_tail(mk(t, 100, 0, false, "done_full")));
        assert!(!tr.quiesced);
    }
    // At t_q0 + 60s -> latches quiesced and suppresses further 0W rows
    let t_stop = t_q0 + STOCK_CSV_QUIET_STOP_MS;
    assert!(!tr.step_tail(mk(t_stop, 100, 0, false, "done_full")));
    assert!(tr.quiesced);
    // 7 hours overnight + minor 80mA jitter (< STOCK_CSV_RESUME_IBAT_MA) -> 0 rows!
    for hour in 1..=7u64 {
        let t = t_stop + hour * 3_600_000;
        let jitter = if hour % 2 == 0 { 80 } else { 0 };
        assert!(
            !tr.step_tail(mk(t, 100, jitter, false, "done_full")),
            "quiesced overnight plug-in must emit 0 rows at hour={} (ibat={})",
            hour,
            jitter
        );
    }

    // Wakes immediately on real charging resumption (>= 150mA)
    let t_wake_curr = t_stop + 8 * 3_600_000;
    assert!(tr.step_tail(mk(t_wake_curr, 100, STOCK_CSV_RESUME_IBAT_MA, false, "done_full")));
    assert!(!tr.quiesced);

    // Re-quiesce and verify waking on SOC drop (100 -> 99)
    assert!(tr.step_tail(mk(t_wake_curr + 10_000, 100, 0, false, "done_full")));
    assert!(!tr.step_tail(mk(
        t_wake_curr + 10_000 + STOCK_CSV_QUIET_STOP_MS,
        100,
        0,
        false,
        "done_full"
    )));
    assert!(tr.quiesced);
    assert!(tr.step_tail(mk(
        t_wake_curr + 20_000 + STOCK_CSV_QUIET_STOP_MS,
        99,
        0,
        true,
        "done_full"
    )));
    assert!(!tr.quiesced);

    // Long PlcBypass gaming at 80% SOC & 0mA also quiesces after 60s and wakes on phase change
    let t_bp = 50_000_000u64;
    tr.observe_emitted(t_bp, 80, "bypass");
    assert!(tr.step_tail(mk(t_bp + 10_000, 80, 0, false, "bypass")));
    assert!(!tr.step_tail(mk(t_bp + 10_000 + STOCK_CSV_QUIET_STOP_MS, 80, 0, false, "bypass")));
    assert!(tr.quiesced);
    assert!(!tr.step_tail(mk(t_bp + 3_600_000, 80, 0, false, "bypass")));
    assert!(tr.step_tail(mk(t_bp + 3_610_000, 80, 0, false, "idle")));
    assert!(!tr.quiesced);
}

#[test]
fn test_issue16_adsp_5v_tail_temp_holds_pure_dcp_compress_and_webui_csv_read() {
    use crate::control::{ControlEngine, CsvRowData, TickEvent};

    let (base, env) = make_temp_env("issue16_adsp_csv_tail");
    // Qualcomm ADSP platform (e.g. RMX3888 / OP13): VOOC_CURR present, AP VOOCPHY absent
    fs::create_dir_all(env.vot_dir.join("VOOC_CURR")).unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_active"), "0\n").unwrap();
    fs::write(env.vot_dir.join("VOOC_CURR/force_val"), "0\n").unwrap();
    fs::create_dir_all(env.dt_root.join("soc/oplus,vooc")).unwrap();
    fs::write(env.dt_root.join("soc/oplus,vooc/oplus,voocphy_support"), [0u8, 0, 0, 1]).unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_warm_hook"), "0\n").unwrap();
    fs::write(env.cvchg_param_dir.join("svooc_stat"), "0 0 1 0 0 0 0 0 1 0 435 495 500\n").unwrap();

    let policy = test_fixture_policy("PJZ110", "6.6-android15-8-4k").unwrap();
    let cfg = Config::default_for(&policy);
    let caps = PlatformCaps::probe(&env);
    assert!(caps.supports_adsp_vooc_assist());

    let csv_of = |events: &[TickEvent]| -> Vec<CsvRowData> {
        events
            .iter()
            .filter_map(|e| match e {
                TickEvent::Csv(r) => Some(r.clone()),
                _ => None,
            })
            .collect()
    };
    let mk_obs = |now_ms: u64, ct: i64, vbus: i64, soc: i64, temp: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: if ct == 14 { 100_000 } else { 18_000 },
        cpa_power: if ct == 14 { 100_000 } else { 18_000 },
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: soc,
            vbat_mv: 4350,
            ibat_ma: ibat,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // 1. Pure DCP(4) and PD(6) sessions must NEVER emit CSV rows even over 60s and SOC increments.
    let (mut eng_pure, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    for step in 0..12u64 {
        let ct = if step < 6 { 4 } else { 6 };
        let vbus = if ct == 4 { 5000 } else { 9000 };
        let out = eng_pure.step_tick(&mk_obs(1000 + step * 5000, ct, vbus, 50 + step as i64, 320, 1800));
        assert!(
            csv_of(&out.events).is_empty(),
            "pure proto={} step={} must emit 0 CSV rows",
            ct,
            step
        );
    }

    // 2. ADSP-SVOOC engages at 86%, drops to 5V -> emits ADSP_RELEASE, then throttled stock_tail to 100%.
    let (mut eng, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let out_on = eng.step_tick(&mk_obs(1000, 14, 10_000, 86, 380, 5000));
    assert!(eng.is_adsp_assist());
    let rows_on = csv_of(&out_on.events);
    assert_eq!(rows_on.len(), 1);
    assert!(rows_on[0].note.starts_with("adsp_assist"));

    // Single-tick low-VBUS dip at t=2000ms (< 3.5s debounce, e.g. RMX5200 SOC=1% vbus=29mV):
    // holds AdspVoocAssist without prematurely resetting pacer/thermal.
    let out_dip = eng.step_tick(&mk_obs(2000, 14, 5000, 86, 375, 1400));
    assert!(eng.is_adsp_assist(), "transient <3.5s low-VBUS dip must not tear down AdspVoocAssist");
    assert!(csv_of(&out_dip.events).is_empty());

    // Sustained 5V drop >= 3.5s (t=5500ms) -> exactly 1 ADSP_RELEASE row with target_ma=0 (no duplicate stock_tail)
    let out_rel = eng.step_tick(&mk_obs(5500, 14, 5000, 86, 375, 1400));
    assert!(!eng.is_adsp_assist());
    let rows_rel = csv_of(&out_rel.events);
    assert_eq!(rows_rel.len(), 1, "release tick must emit exactly 1 row: {:?}", rows_rel);
    assert_eq!(rows_rel[0].note, "ADSP_RELEASE");
    assert_eq!(rows_rel[0].target_ma, 0);

    // Next 4 ticks (7.5s..13.5s, dt=2s..8s < 10s since ADSP_RELEASE, same SOC=86) -> 0 rows
    for t in [7500u64, 9500, 11_500, 13_500] {
        let out = eng.step_tick(&mk_obs(t, 14, 5000, 86, 370, 1300));
        assert!(csv_of(&out.events).is_empty(), "expected throttle at t={}", t);
    }

    // At t=15_500ms (10s since ADSP_RELEASE) -> 1 `stock_tail` row with target_ma=0
    let out_10s = eng.step_tick(&mk_obs(15_500, 14, 5000, 86, 365, 1200));
    let rows_10s = csv_of(&out_10s.events);
    assert_eq!(rows_10s.len(), 1);
    assert_eq!(rows_10s[0].note, "stock_tail");
    assert_eq!(rows_10s[0].target_ma, 0);

    // At t=17_500ms (only 2s later), SOC increments 86 -> 87 -> immediate `stock_tail` row!
    let out_soc = eng.step_tick(&mk_obs(17_500, 14, 5000, 87, 362, 1150));
    let rows_soc = csv_of(&out_soc.events);
    assert_eq!(rows_soc.len(), 1);
    assert_eq!(rows_soc[0].note, "stock_tail");
    assert_eq!(rows_soc[0].soc, 87);
    assert_eq!(rows_soc[0].target_ma, 0);

    // At t=19_500ms (same SOC=87, dt=2s) -> throttled
    assert!(csv_of(&eng.step_tick(&mk_obs(19_500, 14, 5000, 87, 360, 1100)).events).is_empty());

    // Even if charger switches to DCP(4) 5V during tail, continues to 100%
    let out_100 = eng.step_tick(&mk_obs(21_500, 4, 5000, 100, 340, 120));
    let rows_100 = csv_of(&out_100.events);
    assert_eq!(rows_100.len(), 1);
    assert_eq!(rows_100[0].note, "stock_tail");
    assert_eq!(rows_100[0].soc, 100);
    assert_eq!(rows_100[0].chgtype, 4);

    // Unplug exits cleanly with 0 trailing CSV rows
    let mut unplug = mk_obs(23_500, 0, 0, 100, 340, 0);
    unplug.usb_online = Some(false);
    unplug.batt.as_mut().unwrap().wired_online = 0;
    let out_unplug = eng.step_tick(&unplug);
    assert_eq!(out_unplug.exit_code, Some(0));
    assert!(csv_of(&out_unplug.events).is_empty());

    // 3. ADSP symmetric LowTemp & HighTemp release semantics (single *_RELEASE row, no *_HOLD dup)
    let (mut eng_t, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_t.step_tick(&mk_obs(1000, 14, 10_000, 50, 300, 5000));
    assert!(eng_t.is_adsp_assist());
    let out_lt = eng_t.step_tick(&mk_obs(2000, 14, 10_000, 50, 145, 3000));
    let lt_rows = csv_of(&out_lt.events);
    assert_eq!(lt_rows.len(), 1, "ADSP low-temp release must emit single CSV row: {:?}", lt_rows);
    assert_eq!(lt_rows[0].note, "LOW_TEMP_RELEASE");
    assert!(
        out_lt.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("LOW_TEMP_RELEASE") && m.contains("adsp_vooc_assist"))),
        "ADSP low-temp must log adsp_vooc_assist release: {:?}",
        out_lt.events
    );
    assert!(csv_of(&eng_t.step_tick(&mk_obs(7000, 14, 5000, 50, 145, 1000)).events).is_empty());
    let lt_tail = csv_of(&eng_t.step_tick(&mk_obs(12_000, 14, 5000, 50, 145, 1000)).events);
    assert_eq!(lt_tail.len(), 1);
    assert_eq!(lt_tail[0].note, "stock_tail");
    assert_eq!(lt_tail[0].target_ma, 0);

    // Warm up -> re-enter AdspVoocAssist -> HighTemp release (single HIGH_TEMP_RELEASE, no HIGH_TEMP_HOLD dup)
    let _ = eng_t.step_tick(&mk_obs(17_000, 14, 10_000, 51, 200, 5000));
    assert!(eng_t.is_adsp_assist());
    let out_ht = eng_t.step_tick(&mk_obs(18_000, 14, 10_000, 51, 495, 5000));
    assert!(out_ht.hw.ht_hold, "HighTemp hold must assert ht_hold marker");
    let ht_rows = csv_of(&out_ht.events);
    assert_eq!(ht_rows.len(), 1, "ADSP high-temp release must not emit duplicate HIGH_TEMP_HOLD: {:?}", ht_rows);
    assert_eq!(ht_rows[0].note, "HIGH_TEMP_RELEASE");
    let mut ht_hold_obs_5s = mk_obs(23_000, 14, 5000, 51, 496, 800);
    ht_hold_obs_5s.ht_hold_exists = true;
    assert!(csv_of(&eng_t.step_tick(&ht_hold_obs_5s).events).is_empty());
    let mut ht_hold_obs_10s = mk_obs(28_000, 14, 5000, 51, 496, 800);
    ht_hold_obs_10s.ht_hold_exists = true;
    let ht_tail = csv_of(&eng_t.step_tick(&ht_hold_obs_10s).events);
    assert_eq!(ht_tail.len(), 1);
    assert_eq!(ht_tail[0].note, "stock_tail");
    assert_eq!(ht_tail[0].target_ma, 0);

    // 4. ADSP direct switch to DCP(4) & KernelSafety hard-stop release both emit ADSP_RELEASE
    let (mut eng_dcp, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_dcp.step_tick(&mk_obs(1000, 14, 10_000, 88, 350, 4000));
    assert!(eng_dcp.is_adsp_assist());
    let out_dcp_rel = eng_dcp.step_tick(&mk_obs(2000, 4, 5000, 88, 350, 1200));
    let dcp_rel_rows = csv_of(&out_dcp_rel.events);
    assert_eq!(dcp_rel_rows.len(), 1);
    assert_eq!(dcp_rel_rows[0].note, "ADSP_RELEASE");
    assert_eq!(dcp_rel_rows[0].target_ma, 0);

    let (mut eng_ks, _) = ControlEngine::new(cfg, policy, caps, true);
    let _ = eng_ks.step_tick(&mk_obs(1000, 14, 10_000, 70, 350, 4000));
    assert!(eng_ks.is_adsp_assist());
    let mut ks_obs = mk_obs(2000, 14, 10_000, 70, 350, 0);
    ks_obs.kernel_safety =
        parse_kernel_safety_votes("VOOC_CURR: BTB_TEMP_OVER_VOTER:\t\ten=1 v=0\n");
    let out_ks_rel = eng_ks.step_tick(&ks_obs);
    let ks_rel_rows = csv_of(&out_ks_rel.events);
    assert_eq!(ks_rel_rows.len(), 1);
    assert_eq!(ks_rel_rows[0].note, "ADSP_RELEASE");
    assert_eq!(ks_rel_rows[0].target_ma, 0);

    // 5. compress_old_csvs() removes empty 2-line pure-DCP CSV and preserves engaged tail CSV
    let empty_csv = env.log_dir.join("cvchg-run-1700000100.csv");
    let valid_csv = env.log_dir.join("cvchg-run-1700000200.csv");
    fs::write(
        &empty_csv,
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1700000100.0,init,,,,,,,start series=2S\n",
    )
    .unwrap();
    fs::write(
        &valid_csv,
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
         1700000200.0,init,,,,,,,start series=2S\n\
         1700000201.0,86,4400,5000,380,10000,14,9100,adsp_assist ceil=9100\n\
         1700000202.0,86,4380,1400,375,5000,14,0,ADSP_RELEASE\n\
         1700000212.0,87,4390,1300,370,5000,4,0,stock_tail\n",
    )
    .unwrap();
    let ctl = Controller::new(env.clone());
    ctl.compress_old_csvs();
    assert!(!empty_csv.exists(), "2-line empty CSV must be removed by compress_old_csvs()");
    assert!(
        valid_csv.exists() || env.log_dir.join("cvchg-run-1700000200.csv.gz").exists(),
        "engaged CSV with stock_tail must be preserved/compressed by compress_old_csvs()"
    );

    // 6. WebUI cmd_csv_read parses >200-row ADSP + stock_tail CSV cleanly:
    //    preserves PROTO=14 (not overwritten by trailing 5V VOOC=13 or DCP=4), preserves ADSP_RELEASE
    //    during 160-point downsampling, handles target_ma=0 without breaking peaks/stats/PROTECT_HITS.
    let big_name = "cvchg-run-1799999916.csv";
    let mut big = String::from(
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n1799999916.0,init,,,,,,,start series=2S\n",
    );
    for i in 0..150usize {
        let ceil = 9100 - ((i % 45) as i64) * 100;
        let soc = 30 + (i * 56 / 150);
        big.push_str(&format!(
            "{}.0,{},4350,6000,380,10000,14,{},adsp_assist ceil={}\n",
            1799999917 + i,
            soc,
            ceil,
            ceil
        ));
    }
    big.push_str("1800000067.0,86,4400,1500,375,5000,14,0,ADSP_RELEASE\n");
    for j in 0..60usize {
        let soc = (86 + (j * 14 / 59)).min(100);
        let ibat = 1400 - (j as i64) * 20;
        let tail_ct = if j < 30 { 13 } else { 4 };
        big.push_str(&format!(
            "{}.0,{},4450,{},360,5000,{},0,stock_tail\n",
            1800000077 + j * 10,
            soc,
            ibat,
            tail_ct
        ));
    }
    fs::write(env.log_dir.join(big_name), &big).unwrap();
    let (rc, wout) = dispatch_webui(&env, &["csv_read".into(), big_name.into()]);
    assert_eq!(rc, 0, "csv_read failed: {}", wout);
    assert!(wout.contains("RESULT=ok\n"), "{}", wout);
    assert!(wout.contains("BAD_ROWS=0\n"), "{}", wout);
    assert!(wout.contains("ROWS=211\n"), "{}", wout);
    assert!(wout.contains("START_SOC=30\n"), "{}", wout);
    assert!(wout.contains("END_SOC=100\n"), "{}", wout);
    assert!(
        wout.contains("PROTO=14\n"),
        "trailing VOOC(13)/DCP(4) stock_tail must not overwrite session PROTO=14: {}",
        wout
    );
    assert!(wout.contains("PEAK_MA=6000\n"), "{}", wout);
    assert!(wout.contains("PROTECT_HITS=0\n"), "{}", wout);
    assert!(
        wout.contains(",ADSP_RELEASE\n"),
        "160-point downsampling must retain ADSP_RELEASE (not crowded out by adsp_assist ceil=*)"
    );
    assert!(
        wout.contains(",100,4450,220,360,5000,4,0,stock_tail\n"),
        "160-point downsampling must retain final 100% stock_tail row"
    );

    // Pure unmanaged VOOC(13) CSV without FastProto still reports PROTO=13 cleanly
    let vooc_only = "cvchg-run-1799999917.csv";
    fs::write(
        env.log_dir.join(vooc_only),
        "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n\
         1799999917.0,init,,,,,,,start series=2S\n\
         1799999918.0,50,4100,2000,320,5000,13,0,stock_tail\n",
    )
    .unwrap();
    let (rc_v, wout_v) = dispatch_webui(&env, &["csv_read".into(), vooc_only.into()]);
    assert_eq!(rc_v, 0, "{}", wout_v);
    assert!(wout_v.contains("PROTO=13\n"), "{}", wout_v);

    let _ = fs::remove_dir_all(base);
}

#[test]
fn test_issue16_active_protos_terminate_tr_grace_plc_and_no_active_duplication() {
    use crate::control::{ControlEngine, CsvRowData, TickEvent};

    let policy = test_fixture_policy("PJZ110", "6.6-android15-8-4k").unwrap();
    let cfg = Config::default_for(&policy);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: false,
        ap_voocphy_known_adsp: true,
        has_ufcs_pr: false,
        has_ufcs_disable: true,
        has_vooc_disable: true,
        has_pps_disable: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        has_plc_force_buck: true,
        has_shell_back_tz: true,
    };

    let csv_of = |events: &[TickEvent]| -> Vec<CsvRowData> {
        events
            .iter()
            .filter_map(|e| match e {
                TickEvent::Csv(r) => Some(r.clone()),
                _ => None,
            })
            .collect()
    };

    let mk_ufcs = |now_ms: u64, vbus: i64, soc: i64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: soc,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 350,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // 1. TERMINATE -> DoneFull (sleep_ms=0 immediate spin must NOT duplicate CSV; +10s writes stock_tail)
    let (mut eng_term, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let out1 = eng_term.step_tick(&mk_ufcs(1000, 9100, 100, 4555, 900));
    assert!(eng_term.is_engaged());
    assert!(csv_of(&out1.events).iter().all(|r| r.note != "stock_tail"));

    let out2 = eng_term.step_tick(&mk_ufcs(2000, 9100, 100, 4555, 900));
    assert_eq!(csv_of(&out2.events).len(), 1);
    assert!(csv_of(&out2.events)[0].note.starts_with("adj="));

    // Tick 3 (term_count=3) triggers TERMINATE -> enters DoneFull with sleep_ms=0 and emits TERMINATE
    let out3 = eng_term.step_tick(&mk_ufcs(3000, 9100, 100, 4555, 900));
    assert_eq!(eng_term.phase_name(), "done_full");
    assert_eq!(out3.sleep_ms, 0);
    let r3 = csv_of(&out3.events);
    assert_eq!(r3.len(), 1);
    assert_eq!(r3[0].note, "TERMINATE");
    assert_eq!(r3[0].target_ma, 0);

    // Immediate next tick (t=3100ms): same phase "done_full", same SOC -> 0 duplicate rows!
    let out4 = eng_term.step_tick(&mk_ufcs(3100, 5000, 100, 4520, 100));
    assert!(csv_of(&out4.events).is_empty(), "immediate DoneFull tick must not duplicate CSV");
    // +5s (t=8000ms): still throttled
    assert!(csv_of(&eng_term.step_tick(&mk_ufcs(8000, 5000, 100, 4520, 80)).events).is_empty());
    // +10s (t=13_000ms): emits stock_tail!
    let r5 = csv_of(&eng_term.step_tick(&mk_ufcs(13_000, 5000, 100, 4520, 50)).events);
    assert_eq!(r5.len(), 1);
    assert_eq!(r5[0].note, "stock_tail");
    assert_eq!(r5[0].target_ma, 0);

    // 1b. TERMINATE_TAIL fallback (SOC=99, ibat<=350mA for 30s) -> TERMINATE_TAIL then throttled stock_tail
    let (mut eng_tail, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_tail.step_tick(&mk_ufcs(1000, 9100, 99, 4555, 300));
    let out_tt = eng_tail.step_tick(&mk_ufcs(32_000, 9100, 99, 4555, 300));
    assert_eq!(eng_tail.phase_name(), "done_full");
    let r_tt = csv_of(&out_tt.events);
    assert_eq!(r_tt.len(), 1);
    assert_eq!(r_tt[0].note, "TERMINATE_TAIL");
    assert_eq!(r_tt[0].target_ma, 0);
    assert!(csv_of(&eng_tail.step_tick(&mk_ufcs(32_100, 5000, 99, 4530, 150)).events).is_empty());
    let r_tt_soc = csv_of(&eng_tail.step_tick(&mk_ufcs(35_000, 5000, 100, 4530, 100)).events);
    assert_eq!(r_tt_soc.len(), 1);
    assert_eq!(r_tt_soc[0].note, "stock_tail");
    assert_eq!(r_tt_soc[0].soc, 100);

    // 2. TR_GRACE_EXIT (UFCS ct=15 still at 5V when 8s ramp grace expires) -> Idle -> low-freq stock_tail
    let (mut eng_tr, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_tr.step_tick(&mk_ufcs(1000, 9000, 40, 4100, 4000));
    assert!(eng_tr.is_engaged());
    let _ = eng_tr.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 5000,
            ui_soc: 40,
            vbat_mv: 4050,
            ibat_ma: 1000,
            batt_temp: 350,
            ..Default::default()
        }),
        6000,
        false,
        2000,
        12,
        true,
    );
    let out_grace = eng_tr.step_tick(&mk_ufcs(14_500, 5000, 40, 4050, 1000));
    let rg = csv_of(&out_grace.events);
    assert_eq!(rg.len(), 1);
    assert_eq!(rg[0].note, "TR_GRACE_EXIT");
    assert_eq!(eng_tr.phase_name(), "idle");
    assert!(csv_of(&eng_tr.step_tick(&mk_ufcs(18_500, 5000, 40, 4050, 1000)).events).is_empty());
    let rg_tail = csv_of(&eng_tr.step_tick(&mk_ufcs(24_500, 5000, 40, 4060, 1000)).events);
    assert_eq!(rg_tail.len(), 1);
    assert_eq!(rg_tail[0].note, "stock_tail");
    assert_eq!(rg_tail[0].target_ma, 0);

    // 3. PlcBypass after engage (with wired_online=0, usb_online=Some(true)) -> PLC_BYPASS then stock_tail
    let (mut eng_plc, _) = ControlEngine::new(cfg, policy, caps, true);
    let _ = eng_plc.step_tick(&mk_ufcs(1000, 9000, 60, 4200, 4000));
    assert!(eng_plc.is_engaged());
    let mk_plc = |now_ms: u64| {
        let mut o = mk_ufcs(now_ms, 5000, 60, 4150, 0);
        o.batt.as_mut().unwrap().wired_online = 0;
        o.plc_on = true;
        o.plc_status = "2".to_string();
        o
    };
    let out_plc = eng_plc.step_tick(&mk_plc(2000));
    let rp = csv_of(&out_plc.events);
    assert_eq!(rp.len(), 1);
    assert_eq!(rp[0].note, "PLC_BYPASS");
    assert!(csv_of(&eng_plc.step_tick(&mk_plc(6000)).events).is_empty());
    let rp_tail = csv_of(&eng_plc.step_tick(&mk_plc(12_000)).events);
    assert_eq!(rp_tail.len(), 1);
    assert_eq!(rp_tail[0].note, "stock_tail");
    assert_eq!(rp_tail[0].target_ma, 0);
}

#[test]
fn test_term_fresh_dedup_low_curr_bus_drop_and_expanded_voters() {
    use crate::control::parse_kernel_safety_votes;
    use crate::control::{ControlEngine, TickEvent, TickObs};
    use crate::sys::{parse_ufcs_cap_voters, BatteryLog};

    // 1. Cat E: PLC110 R1/R3 200ms CV ticks reading a single 1s stale gauge sample MUST NOT
    //    falsely terminate in 0.4s; recovery resets counter, while 3 distinct 1s frames terminate cleanly.
    let cfg = Config::default();
    let eff = compute_eff_thresholds(&cfg, 15);
    let mut ft = FullTermTracker::default();
    let mk_s = |now_ms: u64, ibat: i64, sample_seq: u64| FullTermSample {
        in_cv_zone: true,
        ui_soc: 100,
        discharging: false,
        vbat: CellMv(4532),
        ibat_ibus: BusMa(ibat),
        sample_seq,
        tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_MA,
        now_ms,
    };
    // PLC110 R3 replay: 3 ticks over 408ms on 1 stale frame (710 mA) -> stays at 1/3, then 1394 mA resets!
    assert_eq!(ft.step(&cfg, &eff, mk_s(10_000, 710, 1)), FullTermOutcome::None);
    assert_eq!(ft.primary_hits, 1);
    assert_eq!(ft.step(&cfg, &eff, mk_s(10_204, 710, 1)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(10_408, 710, 1)), FullTermOutcome::None);
    assert_eq!(ft.primary_hits, 1, "stale 200ms ticks must not double-count single 1s frame");
    // Even 200ms async vbat wiggle (new seq at +200ms) must not double-count inside 500ms min_fresh_ms
    assert_eq!(ft.step(&cfg, &eff, mk_s(10_600, 710, 1)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(10_800, 1394, 2)), FullTermOutcome::None);
    assert_eq!(ft.primary_hits, 0, "current bounce above term_curr must reset primary_hits");

    // Genuine termination across 3 distinct 1s gauge cycles (~2.0s) succeeds
    assert_eq!(ft.step(&cfg, &eff, mk_s(20_000, 889, 3)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(20_200, 889, 3)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(21_000, 885, 4)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(21_200, 885, 4)), FullTermOutcome::None);
    assert_eq!(ft.step(&cfg, &eff, mk_s(22_000, 880, 5)), FullTermOutcome::Primary);

    // UFCS PR=1 550mA tail fallback succeeds where 350mA would hang above 500mA hardware floor
    let mut ft_pr = FullTermTracker::default();
    let mk_pr = |now_ms: u64| FullTermSample {
        in_cv_zone: true,
        ui_soc: 99,
        discharging: false,
        vbat: CellMv(4550),
        ibat_ibus: BusMa(520),
        sample_seq: now_ms / 1000,
        tail_max_ibus_ma: FullTermTracker::TAIL_MAX_IBUS_UFCS_PR_MA,
        now_ms,
    };
    assert_eq!(ft_pr.step(&cfg, &eff, mk_pr(10_000)), FullTermOutcome::None);
    assert_eq!(
        ft_pr.step(&cfg, &eff, mk_pr(40_000)),
        FullTermOutcome::TailFallback { duration_ms: 30_000 }
    );

    // 2. Cat G: Low-current CV sustained 5V drop
    let policy = DevicePolicy::op13_baseline();
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        has_ufcs_disable: true,
        has_vooc_disable: true,
        has_pps_disable: true,
        ..PlatformCaps::default()
    };
    let mk_obs = |now_ms: u64, soc: i64, vbus: i64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: soc,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    // 2a. PLC110 R2 scenario: SOC=97% CV low-current (target<=2000mA) drops to 5131mV >= 3.5s
    //     -> clean DoneFull tail handover with drop_count == 0 (never latched as fault)!
    let (mut eng_hi, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_hi.step_tick(&mk_obs(1000, 97, 9010, 4555, 1400));
    assert!(eng_hi.is_engaged());
    // Transient 2s dip must NOT trigger handover
    let _ = eng_hi.step_tick(&mk_obs(2000, 97, 5131, 4500, 900));
    let _ = eng_hi.step_tick(&mk_obs(4000, 97, 5131, 4500, 900));
    assert!(eng_hi.is_engaged(), "2s dip must survive 3.5s debounce");
    // Sustained >=3.5s at 5131mV -> clean TERMINATE_TAIL -> DoneFull, drop_count stays 0
    let out_tail = eng_hi.step_tick(&mk_obs(5600, 97, 5131, 4500, 900));
    assert_eq!(eng_hi.phase_name(), "done_full");
    assert_eq!(eng_hi.state_snapshot().drop_count, 0);
    assert!(
        out_tail
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("TERMINATE_TAIL (high_soc_5v)"))),
        "expected clean high_soc_5v handover log: {:?}",
        out_tail.events
    );

    // 2b. PJX110 #13 scenario: SOC=93% (<95%) CV low-current (target=600mA <= 2000mA) drops to 5121mV >= 3.5s
    //     -> MUST release via BUS_DROP and increment drop_count!
    let (mut eng_lo, _) = ControlEngine::new(cfg.clone(), policy.clone(), caps, true);
    let _ = eng_lo.step_tick(&mk_obs(1000, 93, 8663, 4555, 600));
    assert!(eng_lo.is_engaged());
    let _ = eng_lo.step_tick(&mk_obs(2000, 93, 5121, 4480, 400));
    let out_drop = eng_lo.step_tick(&mk_obs(5600, 93, 5121, 4480, 400));
    assert_eq!(eng_lo.phase_name(), "idle");
    assert_eq!(eng_lo.state_snapshot().drop_count, 1);
    assert!(
        out_drop
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("BUS_DROP high->5V"))),
        "SOC<95 low-current 5V drop must emit BUS_DROP: {:?}",
        out_drop.events
    );

    // 2c. SOC=10% transient 2s VBUS dip (PLC110 R3 / RMX5200 1%) survives with zero BUS_DROP
    let (mut eng_dip, _) = ControlEngine::new(cfg, policy, caps, true);
    let _ = eng_dip.step_tick(&mk_obs(1000, 10, 8200, 3900, 8000));
    let _ = eng_dip.step_tick(&mk_obs(2000, 10, 5314, 3850, 2000));
    let _ = eng_dip.step_tick(&mk_obs(3500, 10, 4771, 3820, 1500));
    let _ = eng_dip.step_tick(&mk_obs(4500, 10, 7857, 3880, 7500));
    assert!(eng_dip.is_engaged());
    assert_eq!(eng_dip.state_snapshot().drop_count, 0);

    // 3. Expanded OEM voters: PR_ADAPTER_LIMIT_VOTER as cap voter; PPS_IBAT_ABNOR / VBUS_ADJ_RETRY / OCPB as safety
    let ufcs_st = "\
UFCS_CURR: ADAPTER_IMAX_VOTER:\t\ten=1 v=9100\n\
UFCS_CURR: BASE_MAX_VOTER:\t\ten=1 v=7500\n\
UFCS_CURR: PR_ADAPTER_LIMIT_VOTER:\ten=1 v=5000\n\
UFCS_CURR: OCPB_OPLUS_STG_VOTER:\ten=1 v=4200\n";
    assert_eq!(parse_ufcs_cap_voters(ufcs_st), (9100, 5000));
    let ks_ufcs = parse_kernel_safety_votes(ufcs_st);
    assert_eq!(
        ks_ufcs.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("OCPB_OPLUS_STG_VOTER", BusMa(4200)))
    );

    let pps_st = "PPS_CURR: PPS_IBAT_ABNOR_VOTER:\ten=1 v=2000\n";
    let ks_pps = parse_kernel_safety_votes(pps_st);
    assert_eq!(
        ks_pps.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("PPS_IBAT_ABNOR_VOTER", BusMa(2000)))
    );

    let vooc_st = "VOOC_CURR: VBUS_ADJ_RETRY_VOTER:\ten=1 v=3000\n";
    let ks_vooc = parse_kernel_safety_votes(vooc_st);
    assert_eq!(
        ks_vooc.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("VBUS_ADJ_RETRY_VOTER", BusMa(3000)))
    );

    // DUAL_CELLS_PROTECTION_VOTER (RMX3800) IS a true hardware safety voter;
    // PR_VOTER (sticky UFCS PR rising-plateau vote on UFCS_CURR) MUST remain excluded.
    let dual_st = "UFCS_CURR: DUAL_CELLS_PROTECTION_VOTER:\ten=1 v=2000\n";
    let ks_dual = parse_kernel_safety_votes(dual_st);
    assert_eq!(
        ks_dual.vote.as_ref().map(|v| (v.voter.as_str(), v.limit)),
        Some(("DUAL_CELLS_PROTECTION_VOTER", BusMa(2000)))
    );
    let pr_only_st = "UFCS_CURR: PR_VOTER:\ten=1 v=3500\n";
    assert_eq!(parse_kernel_safety_votes(pr_only_st).vote, None);
}

#[test]
fn test_min_arbiter_pacer_vooc_ceiling_safety_and_dt_cp_headroom() {
    use crate::control::{ControlEngine, ControlOut, TickEvent, TickObs};
    use crate::sys::BatteryLog;

    // 1. Binary-verified VOOC_CURR ceiling-safe tables:
    //    - type=2 (2S): skips 7300 (7400->7000), prevents round-UP overshoot (9100->9000, 2400->2000)
    //    - type=3 (1S): exact cp_curr_table/2 floor (1650->1500, 2100->2000, 6400->6300)
    assert!(!VOOC_TYPE2_CURR_TABLE.contains(&7300));
    assert_eq!(quantize_vooc_curr_ceiling_safe(7400, Some(10000), Some(2), CellSeries::S2), 7000);
    assert_eq!(quantize_vooc_curr_ceiling_safe(7500, Some(10000), Some(2), CellSeries::S2), 7500);
    assert_eq!(quantize_vooc_curr_ceiling_safe(9100, Some(9100), Some(2), CellSeries::S2), 9000);
    assert_eq!(quantize_vooc_curr_ceiling_safe(2400, Some(9100), Some(2), CellSeries::S2), 2000);
    assert_eq!(quantize_vooc_curr_ceiling_safe(1650, Some(8000), Some(3), CellSeries::S1), 1500);
    assert_eq!(quantize_vooc_curr_ceiling_safe(2100, Some(8000), Some(3), CellSeries::S1), 2000);
    assert_eq!(quantize_vooc_curr_ceiling_safe(6400, Some(8000), Some(3), CellSeries::S1), 6300);
    assert_eq!(VOOC_TYPE3_CURR_TABLE.first().copied(), Some(1000));

    // 2. UFCS PR=0 direct raw mA (50 mA step, NOT coarse curr_table) vs UFCS PR=1 (10 mA step, 500 mA floor)
    assert_eq!(ActuatorProfile::UfcsLegacy.quantize(4670, false, Some(9100)), 4650);
    assert_eq!(ActuatorProfile::UfcsPr.quantize(4678, false, Some(9100)), 4670);
    assert_eq!(ActuatorProfile::UfcsPr.quantize(380, true, Some(9100)), 500);
    assert_eq!(ActuatorProfile::UfcsPr.quantize(300, true, Some(300)), 300);

    // 3. Non-ADSP AP-SVOOC boundary cliff hysteresis (`598 -> 500 mA` PKG110 fix):
    //    time-bounded (`1200 ms`) so 500 ms polling on a 1000 ms frozen frame holds 600 mA,
    //    then drops cleanly once >= 1200 ms elapse (or immediately when hard_cap_ma < 600 / urgent_cut).
    let mut sv_pacer = ActuatorPacer::new(ActuatorProfile::NonAdspSvooc);
    let p0 = sv_pacer.commit(PacerInput {
        raw_ma: 600,
        hard_cap_ma: Some(3000),
        in_cv_zone: true, urgent_cut: false,
        now_ms: 1000,
    });
    assert_eq!(p0.committed_ma, 600);
    let p1 = sv_pacer.commit(PacerInput {
        raw_ma: 598,
        hard_cap_ma: Some(3000),
        in_cv_zone: true, urgent_cut: false,
        now_ms: 1500,
    });
    assert_eq!(p1.committed_ma, 600, "t=0ms near 600mA cliff must hold 600mA");
    let p2 = sv_pacer.commit(PacerInput {
        raw_ma: 598,
        hard_cap_ma: Some(3000),
        in_cv_zone: true, urgent_cut: false,
        now_ms: 2000,
    });
    assert_eq!(p2.committed_ma, 600, "t=+500ms frozen near 600mA cliff still holds 600mA");
    let p3 = sv_pacer.commit(PacerInput {
        raw_ma: 598,
        hard_cap_ma: Some(3000),
        in_cv_zone: true, urgent_cut: false,
        now_ms: 2500,
    });
    assert_eq!(p3.committed_ma, 600, "t=+1000ms frozen 1s gauge frame must still hold 600mA");
    let p4 = sv_pacer.commit(PacerInput {
        raw_ma: 595,
        hard_cap_ma: Some(3000),
        in_cv_zone: true, urgent_cut: false,
        now_ms: 2700,
    });
    assert_eq!(p4.committed_ma, 500, "sustained sub-600mA >= 1200ms drops cleanly to 500mA");

    // Cap violation or urgent_cut bypasses cliff hysteresis immediately
    let mut sv_urgent = ActuatorPacer::new(ActuatorProfile::NonAdspSvooc);
    let _ = sv_urgent.commit(PacerInput { raw_ma: 600, hard_cap_ma: Some(3000), in_cv_zone: true, urgent_cut: false, now_ms: 1000 });
    let pu = sv_urgent.commit(PacerInput { raw_ma: 595, hard_cap_ma: Some(580), in_cv_zone: true, urgent_cut: false, now_ms: 1500 });
    assert_eq!(pu.committed_ma, 500, "cliff hold must never exceed hard_cap_ma");

    // 4. ThirdPps 500 ms upward dwell (aligned to 500ms oplus_pps_monitor_work) + immediate downward cut bypass
    let mut pps_pacer = ActuatorPacer::new(ActuatorProfile::ThirdPps);
    assert_eq!(pps_pacer.commit(PacerInput { raw_ma: 2000, hard_cap_ma: Some(5000), in_cv_zone: false, urgent_cut: false, now_ms: 1000 }).committed_ma, 2000);
    // +200ms upward move held for 500ms monitor_work dwell
    let pps_hold = pps_pacer.commit(PacerInput { raw_ma: 2500, hard_cap_ma: Some(5000), in_cv_zone: false, urgent_cut: false, now_ms: 1200 });
    assert_eq!((pps_hold.committed_ma, pps_hold.changed, pps_hold.dwell_held), (2000, false, true));
    // +500ms upward move commits
    let pps_up = pps_pacer.commit(PacerInput { raw_ma: 2500, hard_cap_ma: Some(5000), in_cv_zone: false, urgent_cut: false, now_ms: 1500 });
    assert_eq!((pps_up.committed_ma, pps_up.changed, pps_up.dwell_held), (2500, true, false));
    // +200ms downward cut commits immediately
    let pps_dn = pps_pacer.commit(PacerInput { raw_ma: 2200, hard_cap_ma: Some(5000), in_cv_zone: false, urgent_cut: false, now_ms: 1700 });
    assert_eq!((pps_dn.committed_ma, pps_dn.changed, pps_dn.dwell_held), (2200, true, false));

    // 5. CoprocSvooc 2000ms initial / 6000ms steady upward AP slot pacing + immediate downward bypass
    let mut coproc_pacer = ActuatorPacer::new(ActuatorProfile::for_coproc_svooc(Some(2), CellSeries::S2));
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 5200, hard_cap_ma: Some(9100), in_cv_zone: false, urgent_cut: false, now_ms: 1000 }).committed_ma, 5000);
    // +1000ms upward held (first slot 2000ms)
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 6200, hard_cap_ma: Some(9100), in_cv_zone: false, urgent_cut: false, now_ms: 2000 }).committed_ma, 5000);
    // +2000ms upward commits to exact table entry 6000
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 6200, hard_cap_ma: Some(9100), in_cv_zone: false, urgent_cut: false, now_ms: 3000 }).committed_ma, 6000);
    // +4000ms steady upward held (steady slot 6000ms)
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 7400, hard_cap_ma: Some(9100), in_cv_zone: false, urgent_cut: false, now_ms: 7000 }).committed_ma, 6000);
    // +6000ms steady upward commits 7400 -> 7000 (skips 7300!)
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 7400, hard_cap_ma: Some(9100), in_cv_zone: false, urgent_cut: false, now_ms: 9000 }).committed_ma, 7000);
    // +500ms downward thermal cut commits immediately
    assert_eq!(coproc_pacer.commit(PacerInput { raw_ma: 4600, hard_cap_ma: Some(4600), in_cv_zone: false, urgent_cut: true, now_ms: 9500 }).committed_ma, 4500);

    // 6. DT-driven CP_HEADROOM on 10.5V VBUS OVP DTBO (e.g. PKB110[07] / PLF110[03] -> 9280/9350 mV)
    let mut pol_105 = test_fixture_policy("PKB110", "6.6-android15-8-4k").unwrap();
    pol_105.vbus_ov_thr_mv = 10_500;
    assert_eq!(pol_105.cp_vbus_headroom_bounds(), (9280, 9350));
    let cfg_105 = Config::default_for(&pol_105);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        ..PlatformCaps::default()
    };
    let (mut eng_105, _) = ControlEngine::new(cfg_105, pol_105, caps, true);
    let mk_1s = |now_ms: u64, vbus: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 80_000,
        cpa_power: 80_000,
        cvchg_loaded: true,
        svooc_stat: crate::control::parse_svooc_stat(
            "1 1 1 20 73 0 10 0 1 1 435 495 500 0 1 1 80 1",
        ),
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 40,
            vbat_mv: 4250,
            ibat_ma: 10_000, // 5000 mA bus on 1S 2:1
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_105.step_tick(&mk_1s(1000, 9000));
    assert!(eng_105.is_engaged());
    // At vbus=9360 mV (>= 9350 mV DT-driven cut, well below 9850 mV fixed constant!), CP_HEADROOM MUST fire!
    let out_cp = eng_105.step_tick(&mk_1s(2500, 9360));
    assert!(
        out_cp
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("CP_HEADROOM vbus=9360 >= 9350"))),
        "10.5V DTBO must trigger CP_HEADROOM at 9360 mV: {:?}",
        out_cp.events
    );
    assert!(matches!(out_cp.hw.control, ControlOut::Active { bus_ma, .. } if bus_ma < 5000));
}

#[test]
fn test_continuous_physics_cv_eliminates_cat_a_cat_b_deadlocks_and_protects_tfg_pps_wd() {
    use crate::control::{ControlEngine, ControlOut, StartupObs, TickEvent};

    // 1. Cat A (PLC110 R4 / GH #21): transient tick-1 FAILSAFE + -177mV IR drop across SOC=85%
    //    must perform graded pullback (NOT slam to 910mA) and smoothly recover > 3000mA once calm expires!
    let pol = DevicePolicy::op13_baseline();
    let cfg = Config::default_for(&pol);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        ..PlatformCaps::default()
    };
    let (mut eng, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(360),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_ufcs = |now_ms: u64, soc: i64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: soc,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 360,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng.step_tick(&mk_ufcs(1_000, 84, 4430, 5000));
    let _ = eng.step_tick(&mk_ufcs(2_000, 84, 4440, 5000));
    // Tick-1 pre-latch FAILSAFE spike (cfg.failsafe=4590 <= 4592 < fs_instant=4600) -> graded cut (NOT 910mA cliff!)
    let out_fs1 = eng.step_tick(&mk_ufcs(3_000, 84, 4592, 5000));
    let fs1_ma = match out_fs1.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on tick-1 FAILSAFE, got {:?}", other),
    };
    assert!(
        (2500..=3400).contains(&fs1_ma),
        "Cat A: tick-1 FAILSAFE must grade cleanly (~3250mA), NOT slam to 910mA, got {}",
        fs1_ma
    );
    // Followed by -177mV IR drop (4602 -> 4425mV) and crossing SOC=85% (formerly locked CV_ONLY + IR_DROP_HOLD!)
    let _ = eng.step_tick(&mk_ufcs(4_000, 85, 4425, fs1_ma));
    // After 4.5s calm window expires, feed fresh below-setpoint frames at SOC=85% -> must recover smoothly > 3500mA!
    let mut cur_ma = fs1_ma;
    for i in 1..=14u64 {
        let ts = 8_500 + i * 1_600;
        let v = 4425 + (i as i64) * 4;
        let out = eng.step_tick(&mk_ufcs(ts, 85, v, cur_ma));
        if let ControlOut::Active { bus_ma, .. } = out.hw.control {
            cur_ma = bus_ma;
        }
    }
    assert!(
        cur_ma > 3500,
        "Cat A: must recover >3500mA after bounded 4.5s calm even at SOC=85%, got {}",
        cur_ma
    );

    // 2. Cat B (RMX6688 [eff.warn, sp-35] deadlock + PKR110 floor anti-windup + PKG110 0A DCIR glitch):
    //    2a. Post-EMERG cell hovering at 4512mV (STRICTLY between eff.warn=4500 and sp-35=4525 — the exact
    //        zone where `algo`'s `freeze_raise` permanently locked `CV_REANCHOR`!) MUST recover smoothly!
    let (mut eng_b, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng_b.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let _ = eng_b.step_tick(&mk_ufcs(1_000, 91, 4520, 1200));
    let _ = eng_b.step_tick(&mk_ufcs(2_000, 91, 4522, 1200));
    // Transient EMERG spike (4572mV > volt_max=4570) cuts below 1200mA
    let out_em = eng_b.step_tick(&mk_ufcs(3_000, 91, 4572, 1200));
    let em_ma = match out_em.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on EMERG, got {:?}", other),
    };
    assert!(em_ma < 1200);
    // Voltage settles at 4512mV (eff.warn=4500 <= 4512 <= sp-35=4525) at SOC=91%:
    // after 4.5s calm expires, continuous VoltageCvVoter MUST recover above em_ma (zero freeze_raise lock!).
    let mut b_ma = em_ma;
    for i in 1..=10u64 {
        let ts = 8_000 + i * 1_600;
        let out = eng_b.step_tick(&mk_ufcs(ts, 91, 4512 + (i as i64 % 2), b_ma));
        if let ControlOut::Active { bus_ma, .. } = out.hw.control {
            b_ma = bus_ma;
        }
    }
    assert!(
        b_ma > em_ma + 150,
        "Cat B: post-EMERG cell in [eff.warn, sp-35] must recover cleanly without freeze_raise deadlock ({} -> {})",
        em_ma,
        b_ma
    );

    //    2b. PKR110 floor anti-windup helper + graded FailsafeCutReq direct checks
    assert_eq!(
        pps_floor_stall_min_target(
            FastProto::Pps,
            CellSeries::S2,
            true,
            false,
            CellMv(4448),
            8996, // bb0!=0 (+100mV) floor!
            BusMa(1200),
        ),
        Some(1000)
    );
    assert_eq!(
        FastProto::Ufcs.failsafe_cut_target(FailsafeCutReq {
            cur_target: 5000,
            ibat_ibus: 5000,
            discharging: false,
            derate_floor_ma: 910,
            min_bus_ma: 300,
            r_bus_mohm: 45,
            hits_so_far: 0,
            allow_step_cut: true,
        }),
        3250
    );

    //    2c. PKG110 753 -> 0 mA glitch immunity + bidirectional high_r_mode clear on warm low-R samples
    assert_eq!(HIGH_R_MIN_CELL_IBAT_MA, 200);
    assert_eq!(HIGH_R_CLEAR_MOHM, 80);
    let eff15 = compute_eff_thresholds(&cfg, 15);
    let mut g_gl = GaugeTracker::default();
    let mut cv_gl = VoltageCvVoter::default();
    g_gl.update_sample(CellMv(4480), CellMa(753), CellSeries::S1, true, 1000);
    g_gl.update_sample(CellMv(4350), CellMa(0), CellSeries::S1, true, 2000); // 753->0mA glitch (172 mOhm)
    cv_gl.observe_dynamics(DynamicsObs {
        eff: &eff15,
        gauge: &g_gl,
        series: CellSeries::S1,
        vbat: CellMv(4350),
        v_high_ok: true,
        discharging: false,
        led_on: false,
        now_ms: 2000,
    });
    assert_eq!(cv_gl.dcir.hits, 0, "0A drop glitch (<200mA endpoint) must not feed DCIR");
    // Latch high_r_mode on two genuine cold 140mOhm impulses, then clear via 3 warm 55mOhm impulses
    g_gl.update_sample(CellMv(4250), CellMa(1000), CellSeries::S2, true, 3000);
    g_gl.update_sample(CellMv(4390), CellMa(2000), CellSeries::S2, true, 4000); // 140 mOhm hit 1
    cv_gl.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_gl, series: CellSeries::S2, vbat: CellMv(4390), v_high_ok: true, discharging: false, led_on: false, now_ms: 4000 });
    g_gl.update_sample(CellMv(4250), CellMa(1000), CellSeries::S2, true, 5000);
    g_gl.update_sample(CellMv(4390), CellMa(2000), CellSeries::S2, true, 6000); // 140 mOhm hit 2 -> latch!
    cv_gl.observe_dynamics(DynamicsObs { eff: &eff15, gauge: &g_gl, series: CellSeries::S2, vbat: CellMv(4390), v_high_ok: true, discharging: false, led_on: false, now_ms: 6000 });
    assert!(cv_gl.dcir.high_r_mode);
    // Warm up: feed low-R 45mOhm impulses until EWMA <= 80mOhm for 3 consecutive samples -> clears high_r_mode!
    for step in 0..10u64 {
        let t0 = 10_000 + step * 2000;
        let (v0, i0, v1, i1) = if step % 2 == 0 {
            (4250, 1000, 4295, 2000)
        } else {
            (4295, 2000, 4250, 1000)
        };
        g_gl.update_sample(CellMv(v0), CellMa(i0), CellSeries::S2, true, t0);
        g_gl.update_sample(CellMv(v1), CellMa(i1), CellSeries::S2, true, t0 + 1000);
        cv_gl.observe_dynamics(DynamicsObs {
            eff: &eff15,
            gauge: &g_gl,
            series: CellSeries::S2,
            vbat: CellMv(v1),
            v_high_ok: true,
            discharging: false,
            led_on: false,
            now_ms: t0 + 1000,
        });
    }
    assert!(!cv_gl.dcir.high_r_mode, "warm low-R cell must clear high_r_mode bidirectionally");

    // 3. T_FG >= 78.5°C immediate floor drop (`TFG_HARD_FLOOR_01C`)
    assert_eq!(TFG_HARD_FLOOR_01C, 785);
    let mut tfg = TfgGuardState::default();
    let st_785 = crate::control::parse_tfg_stat("1 785 10").unwrap();
    let hard_cut = tfg.step(Some(st_785), BusMa(9100), BusMa(910), 1000);
    assert_eq!(hard_cut, Some(BusMa(910)), "T_FG >= 78.5°C must drop immediately to floor");

    // 4. QCOM coprocessor PPS >= 2600ms zero-current watchdog guard (`QCOM_PPS_MOS_WD_GUARD_MS`)
    assert_eq!(QCOM_PPS_MOS_WD_GUARD_MS, 2600);
    let mut pol_qcom = pol.clone();
    pol_qcom.soccp_support = true;
    let mut caps_qcom = caps;
    caps_qcom.ap_voocphy_known_adsp = true;
    let (mut eng_wd, _) = ControlEngine::new(cfg, pol_qcom, caps_qcom, true);
    let _ = eng_wd.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_pps = |now_ms: u64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 55_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 60,
            vbat_mv: 4250,
            ibat_ma: ibat,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_wd.step_tick(&mk_pps(1_000, 3000));
    assert!(eng_wd.is_engaged());
    // Zero ibat at 2000ms -> arms watchdog; at 4000ms (+2000ms < 2600ms) still active; at 4700ms (+2700ms >= 2600ms) releases!
    let _ = eng_wd.step_tick(&mk_pps(2_000, 0));
    assert!(eng_wd.is_engaged());
    let _ = eng_wd.step_tick(&mk_pps(4_000, 0));
    assert!(eng_wd.is_engaged(), "must not release before 2600ms QCOM MOS watchdog guard");
    let out_wd = eng_wd.step_tick(&mk_pps(4_700, 0));
    assert!(!eng_wd.is_engaged(), "must release cleanly ahead of 3000ms QCOM PPS MOS_TIMEOUT");
    assert!(
        out_wd
            .events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("PPS_MOS_WD_GUARD"))),
        "expected PPS_MOS_WD_GUARD log, got {:?}",
        out_wd.events
    );
}

#[test]
fn test_failsafe_stale_gauge_syncs_step_cut_and_hit_counting() {
    use crate::control::{ControlEngine, ControlOut, StartupObs, TickEvent};

    let pol = DevicePolicy::op13_baseline();
    let cfg = Config {
        failsafe_hold_ticks: 3,
        gauge_rate: 1000,
        ..Config::default_for(&pol)
    };
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        ..PlatformCaps::default()
    };
    let (mut eng, _) = ControlEngine::new(cfg.clone(), pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_ufcs = |now_ms: u64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 80,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };

    let _ = eng.step_tick(&mk_ufcs(1_000, 4430, 5000));
    let _ = eng.step_tick(&mk_ufcs(2_000, 4440, 5000));

    // Tick 1: [fs_mv=4590, fs_instant=4610) -> graded pullback (~3250mA), hits=1/3.
    let out1 = eng.step_tick(&mk_ufcs(3_000, 4595, 5000));
    let fs1_ma = match out1.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on FAILSAFE tick 1, got {:?}", other),
    };
    assert!(
        (2500..=3400).contains(&fs1_ma),
        "Tick 1 FAILSAFE must grade cleanly (~3250mA), got {}",
        fs1_ma
    );
    assert!(out1.events.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("hits=1/3"))));
    assert_eq!(eng.active().unwrap().cv.ov_episodes, 1);

    // Intermediate frozen repeat ticks inside the 3.5s safety fallback window:
    // identical (vbat=4595, ibat=5000) keeps `sample_seq` unchanged -> MUST neither cut,
    // count hits, inflate `ov_episodes`, nor repeatedly extend `post_cut_calm_until_ms`!
    let calm_after_tick1 = eng.active().unwrap().cv.post_cut_calm_until_ms;
    assert_eq!(calm_after_tick1, 3_000 + POST_CUT_CALM_MS);
    for ts in [3_500u64, 4_200u64, 5_500u64, 6_000u64] {
        let out_mid = eng.step_tick(&mk_ufcs(ts, 4595, 5000));
        let mid_ma = match out_mid.hw.control {
            ControlOut::Active { bus_ma, .. } => bus_ma,
            other => panic!("expected Active on intermediate stale tick {}, got {:?}", ts, other),
        };
        assert_eq!(
            mid_ma, fs1_ma,
            "intermediate frozen tick {} must not blindly cut before 3.5s fallback window",
            ts
        );
        assert!(
            !out_mid
                .events
                .iter()
                .any(|e| matches!(e, TickEvent::Log(m) if m.contains("FAILSAFE vbat="))),
            "intermediate frozen tick {} must not increment FAILSAFE hits: {:?}",
            ts,
            out_mid.events
        );
        let cv = &eng.active().unwrap().cv;
        assert_eq!(
            cv.ov_episodes, 1,
            "intermediate frozen tick {} must not inflate ov_episodes",
            ts
        );
        assert_eq!(
            cv.post_cut_calm_until_ms,
            calm_after_tick1,
            "intermediate frozen tick {} must not keep pushing calm window forward",
            ts
        );
    }

    // Tick 2 at 6500ms (elapsed=3500ms >= 3500ms safety fallback, still frozen fresh=0):
    // MUST BOTH increment hits=2/3 AND actually execute 50%/floor pullback (<= derate_floor_ma),
    // without inflating `ov_episodes` twice on the same frozen `sample_seq`!
    let out2 = eng.step_tick(&mk_ufcs(6_500, 4595, 5000));
    let fs2_ma = match out2.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on FAILSAFE tick 2, got {:?}", other),
    };
    assert!(
        fs2_ma < fs1_ma && fs2_ma <= cfg.derate_floor_ma,
        "stale Tick 2 must execute 50%/floor relief alongside hit count ({} -> {}, floor={})",
        fs1_ma,
        fs2_ma,
        cfg.derate_floor_ma
    );
    assert!(
        out2.events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("hits=2/3 fresh=0"))),
        "expected stale Tick 2 hits=2/3 log, got {:?}",
        out2.events
    );
    assert_eq!(
        eng.active().unwrap().cv.ov_episodes,
        1,
        "same frozen sample_seq fallback must not double-count ov_episodes"
    );
    assert!(!out2.hw.chg_disable, "hits=2/3 must not latch CHG_DISABLE yet");

    // Tick 3 at 10000ms (another >=3500ms stale fallback) -> hits=3/3 latches CHG_DISABLE.
    let out3 = eng.step_tick(&mk_ufcs(10_000, 4595, 5000));
    assert!(out3.hw.chg_disable, "hits=3/3 must latch CHG_DISABLE");
    assert!(
        out3.events
            .iter()
            .any(|e| matches!(e, TickEvent::Log(m) if m.contains("FAILSAFE latch 3 >= 3"))),
        "expected FAILSAFE latch log, got {:?}",
        out3.events
    );
}

#[test]
fn test_freeze_frame_guards_hard_red_cv_down_neg_integral_and_bounded_stale_probe() {
    use crate::control::{ControlEngine, ControlOut, StartupObs};

    // 1. PKC110-class frozen HARD_RED (4572mV/1900mA held for 3s at 500ms ticks):
    //    cuts ONCE, keeps ov_episodes=1, does NOT slash 6 times to 300mA.
    let pol = DevicePolicy::op13_baseline();
    let cfg = Config::default_for(&pol);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        ..PlatformCaps::default()
    };
    let (mut eng, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(300),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_u = |now_ms: u64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 84,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 280,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng.step_tick(&mk_u(1_000, 4420, 4000));
    let _ = eng.step_tick(&mk_u(2_000, 4440, 4000));
    let hr0 = eng.step_tick(&mk_u(3_000, 4572, 4000));
    let hr0_ma = match hr0.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on HARD_RED, got {:?}", other),
    };
    assert_eq!(eng.active().unwrap().cv.ov_episodes, 1);
    for ts in [3_500u64, 4_000, 4_500, 5_000, 5_500, 6_000] {
        let out = eng.step_tick(&mk_u(ts, 4572, 4000));
        let ma = match out.hw.control {
            ControlOut::Active { bus_ma, .. } => bus_ma,
            other => panic!("expected Active on frozen HARD_RED tick {}, got {:?}", ts, other),
        };
        assert_eq!(ma, hr0_ma, "frozen HARD_RED at {}ms must not repeatedly slash", ts);
        assert_eq!(eng.active().unwrap().cv.ov_episodes, 1, "frozen HARD_RED must not inflate ov_episodes");
    }
    // At >= 3500ms stale fallback (6500ms), safety fallback cuts once MORE without inflating ov_episodes.
    let hr_fb = eng.step_tick(&mk_u(6_500, 4572, 4000));
    let hr_fb_ma = match hr_fb.hw.control {
        ControlOut::Active { bus_ma, .. } => bus_ma,
        other => panic!("expected Active on HARD_RED fallback, got {:?}", other),
    };
    assert!(hr_fb_ma < hr0_ma, "3.5s stale fallback must still execute safety cut ({} -> {})", hr0_ma, hr_fb_ma);
    assert_eq!(eng.active().unwrap().cv.ov_episodes, 1, "stale fallback on same seq must not inflate ov_episodes");

    // 2. VoltageCvVoter regular over-setpoint (+2mV) frozen frame does NOT cut every 500ms,
    //    and frozen +1mV does NOT wind negative integral down every 200ms.
    let eff = compute_eff_thresholds(&cfg, 15);
    let mut g = GaugeTracker::default();
    g.update_sample(CellMv(4550), CellMa(3000), CellSeries::S2, true, 1_000);
    g.update_sample(CellMv(eff.setpoint + 2), CellMa(3000), CellSeries::S2, true, 2_000);
    let mut cv = VoltageCvVoter::default();
    let step_cv = |cv: &mut VoltageCvVoter, g: &GaugeTracker, vbat: i64, now_ms: u64, tgt: i64| {
        cv.step(&CvInput {
            cfg: &cfg,
            eff: &eff,
            gauge: g,
            proto: FastProto::Ufcs,
            has_ufcs_pr: false,
            pacer_step_ma: 50,
            series: CellSeries::S2,
            vbat: CellMv(vbat),
            vbus_mv: 9200,
            vbus_warn_mv: 9780,
            ibat_ibus: BusMa(3000),
            soc: 70,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(9100),
            tfg_protect: None,
            thermal_ceil: BusMa(9100),
            kernel_safety: None,
            now_ms,
            dt_ms: 500,
            target: BusMa(tgt),
            last_written: BusMa(tgt),
            cool_mode: false,
        })
    };
    let d1 = step_cv(&mut cv, &g, eff.setpoint + 2, 2_000, 3000);
    assert!(d1.target_current.0 < 3000, "fresh +2mV tick must step down");
    let mut cur_t = d1.target_current.0;
    for ts in [2_500u64, 3_000, 3_500, 4_000, 4_500, 5_000] {
        g.update_sample(CellMv(eff.setpoint + 2), CellMa(3000), CellSeries::S2, true, ts);
        let d = step_cv(&mut cv, &g, eff.setpoint + 2, ts, cur_t);
        assert_eq!(d.target_current.0, cur_t, "frozen +2mV tick {}ms must NOT re-cut", ts);
        cur_t = d.target_current.0;
    }
    // Frozen +1mV at 200ms ticks must not wind negative integral below -20 to defeat jitter_only
    let mut g_jit = GaugeTracker::default();
    g_jit.update_sample(CellMv(4550), CellMa(3000), CellSeries::S2, true, 1_000);
    g_jit.update_sample(CellMv(eff.setpoint + 1), CellMa(3000), CellSeries::S2, true, 2_000);
    let mut cv_jit = VoltageCvVoter::default();
    for i in 1..=25u64 {
        let ts = 2_000 + i * 200;
        g_jit.update_sample(CellMv(eff.setpoint + 1), CellMa(3000), CellSeries::S2, true, ts);
        let _ = step_cv(&mut cv_jit, &g_jit, eff.setpoint + 1, ts, 3000);
    }
    assert!(
        cv_jit.integral_mvs > -20,
        "frozen +1mV must not wind negative integral down every 200ms, got {}",
        cv_jit.integral_mvs
    );

    // 3. Bounded stale steady-state probe: below eff.warn allows at most 2 fine steps (>=4s apart)
    //    and then stops; above eff.warn NEVER probes blindly.
    let mut g_st = GaugeTracker::default();
    g_st.update_sample(CellMv(4200), CellMa(3000), CellSeries::S2, true, 1_000);
    g_st.update_sample(CellMv(4210), CellMa(3000), CellSeries::S2, true, 2_000);
    let mut cv_st = VoltageCvVoter::default();
    let mut tgt = 3000;
    // Unchanged until 6000ms (age=4000ms >= 3500ms stale & >= 4000ms probe interval): probe #1 (+50mA)
    g_st.update_sample(CellMv(4210), CellMa(3000), CellSeries::S2, true, 6_000);
    assert!(g_st.stale);
    let p1 = step_cv(&mut cv_st, &g_st, 4210, 6_000, tgt);
    assert_eq!(p1.target_current.0, 3050, "stale probe #1 below warn should nudge +fine_step");
    tgt = p1.target_current.0;
    // 10000ms (+4000ms): probe #2 (+50mA)
    g_st.update_sample(CellMv(4210), CellMa(3000), CellSeries::S2, true, 10_000);
    let p2 = step_cv(&mut cv_st, &g_st, 4210, 10_000, tgt);
    assert_eq!(p2.target_current.0, 3100, "stale probe #2 below warn should nudge +fine_step");
    tgt = p2.target_current.0;
    // 14000ms, 20000ms: hung gauge STILL unchanged -> MUST stop probing after 2 blind steps!
    for ts in [14_000u64, 20_000] {
        g_st.update_sample(CellMv(4210), CellMa(3000), CellSeries::S2, true, ts);
        let p = step_cv(&mut cv_st, &g_st, 4210, ts, tgt);
        assert_eq!(p.target_current.0, 3100, "hung gauge must stop blind stale probing after 2 steps");
    }
    // Stale at vbat >= eff.warn NEVER blind-probes
    let mut g_warn = GaugeTracker::default();
    g_warn.update_sample(CellMv(eff.warn - 5), CellMa(3000), CellSeries::S2, true, 1_000);
    g_warn.update_sample(CellMv(eff.warn), CellMa(3000), CellSeries::S2, true, 2_000);
    g_warn.update_sample(CellMv(eff.warn), CellMa(3000), CellSeries::S2, true, 7_000);
    assert!(g_warn.stale);
    let mut cv_warn = VoltageCvVoter::default();
    let pw = step_cv(&mut cv_warn, &g_warn, eff.warn, 7_000, 3000);
    assert_eq!(pw.target_current.0, 3000, "stale gauge at vbat >= eff.warn must NEVER blind-probe");
}

#[test]
fn test_cap_sanity_placeholders_debounce_adsp_vbus_and_thermal_clamp_safety() {
    use crate::control::{ControlEngine, ControlOut, StartupObs, TfgGuardState, TfgStat};
    use crate::power::{cap_sample_is_placeholder, CapSanityObs};

    // 1. CapSanity unit checks:
    //    - <=10W placeholder rejected unconditionally under HV direct charge (even at low CV current!)
    assert!(cap_sample_is_placeholder(CapSanityObs {
        chgtype: 15, v_high_ok: true, discharging: false, engaged: false,
        vbus_mv: 9116, ibat_ibus_ma: 800, adp_mw: 100_000, cpa_mw: 10_000,
        adapter_imax: 9100, pps_55w_unlock_active: false,
    }));
    //    - Idle->ENGAGE contradicts 32W live HV load vs 15W stale report -> rejected
    assert!(cap_sample_is_placeholder(CapSanityObs {
        chgtype: 15, v_high_ok: true, discharging: false, engaged: false,
        vbus_mv: 9116, ibat_ibus_ma: 3531, adp_mw: 100_000, cpa_mw: 15_000,
        adapter_imax: 9100, pps_55w_unlock_active: false,
    }));
    //    - Active legitimate mid-session adapter thermal derate (100W->45W, ADAPTER_IMAX 9100->5000
    //      while force_active=1 still holds 8500mA) MUST NOT be blocked!
    assert!(!cap_sample_is_placeholder(CapSanityObs {
        chgtype: 15, v_high_ok: true, discharging: false, engaged: true,
        vbus_mv: 9100, ibat_ibus_ma: 8500, adp_mw: 100_000, cpa_mw: 45_000,
        adapter_imax: 5000, pps_55w_unlock_active: false,
    }));
    //    - Active extreme placeholder (adapter_imax=500 while ibat_ibus=3500) IS rejected
    assert!(cap_sample_is_placeholder(CapSanityObs {
        chgtype: 15, v_high_ok: true, discharging: false, engaged: true,
        vbus_mv: 9100, ibat_ibus_ma: 3500, adp_mw: 100_000, cpa_mw: 100_000,
        adapter_imax: 500, pps_55w_unlock_active: false,
    }));

    // 2. End-to-end PLC110-1458 scenario: Idle refuses ENGAGE on cpa_power=10000 (no 909mA lock!),
    //    engages once cpa_power=100000, rides through transient cpa_power=0 (<3.5s) without tearing
    //    down ActiveSession, and releases cleanly once invalid persists >= 3.5s.
    let pol = DevicePolicy::op13_baseline();
    let cfg = Config::default_for(&pol);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        ..PlatformCaps::default()
    };
    let (mut eng, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(210),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_ufcs = |now_ms: u64, cpa_mw: i64, adp_mw: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: adp_mw,
        cpa_power: cpa_mw,
        adapter_imax: 9100,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9116,
            ui_soc: 69,
            vbat_mv: 4500,
            ibat_ma: ibat,
            batt_temp: 210,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng.step_tick(&mk_ufcs(1_000, 10_000, 100_000, 3531));
    assert!(!eng.is_engaged(), "Idle must refuse ENGAGE on 10000 mW placeholder (no 909mA lock)");
    let _ = eng.step_tick(&mk_ufcs(2_000, 100_000, 100_000, 3531));
    assert!(eng.is_engaged());
    assert!(eng.effective_cap_ma() >= 9000);
    // Transient cpa_power=0 at 3000ms and 5000ms (< 3500ms) holds prior cap & ActiveSession
    let _ = eng.step_tick(&mk_ufcs(3_000, 0, 100_000, 3531));
    let _ = eng.step_tick(&mk_ufcs(5_000, 0, 100_000, 3531));
    assert!(eng.is_engaged(), "transient <3.5s cpa_power=0 must not destroy ActiveSession");
    assert!(eng.effective_cap_ma() >= 9000);
    // Recovery at 6000ms resets debounce timer
    let _ = eng.step_tick(&mk_ufcs(6_000, 100_000, 100_000, 3531));
    assert!(eng.is_engaged());
    // Sustained cpa_power=0 for >= 3500ms releases cleanly
    let _ = eng.step_tick(&mk_ufcs(7_000, 0, 100_000, 3531));
    let _ = eng.step_tick(&mk_ufcs(10_500, 0, 100_000, 3531));
    assert!(!eng.is_engaged(), "sustained >=3.5s cpa_power=0 must release to stock");

    // 3. Thermal clamp safety: both `ThermalState::anchor_for_drop` (cap < floor) and
    //    `TfgGuardState::step` (0 < cap < 300) MUST NOT panic!
    let (mut eng_c, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng_c.init_session(&StartupObs {
        now_ms: 500, dry_run: false, cvchg_loaded: true, init_temp: Some(455),
        ht_hold_exists: false, plc_on: false, plc_status: "0".to_string(),
        warm_stat: None, svooc_stat: None,
    });
    let mut obs_hi = mk_ufcs(1_000, 100_000, 100_000, 2000);
    obs_hi.batt.as_mut().unwrap().batt_temp = 455;
    obs_hi.batt.as_mut().unwrap().ui_soc = 90;
    let _ = eng_c.step_tick(&obs_hi);
    // Drop cap below default derate_floor_ma (910) via ufcs_base_max=800 while temp >= target+2
    let mut obs_lo = obs_hi.clone();
    obs_lo.now_ms = 2_000;
    obs_lo.ufcs_base_max = 800;
    let _ = eng_c.step_tick(&obs_lo); // must not panic in anchor_for_drop

    // TfgGuardState::step with 0 < cap < 300 (e.g. 227 mA) and hot T_FG (75.0C) must not panic
    let mut tfg = TfgGuardState::default();
    let res = tfg.step(
        Some(TfgStat { ok: true, temp_01c: Temp01C(750), seq: 1 }),
        BusMa(227),
        BusMa(910),
        1_000,
    );
    assert_eq!(res, Some(BusMa(227)));
    let res2 = tfg.step(
        Some(TfgStat { ok: true, temp_01c: Temp01C(760), seq: 2 }),
        BusMa(227),
        BusMa(910),
        2_000,
    );
    assert_eq!(res2, Some(BusMa(227)));

    // 4. RMX5200-class single-tick ADSP_VOOC_ASSIST vbus=29mV glitch does NOT release
    let mut pol_adsp = DevicePolicy::op13_baseline();
    pol_adsp.soccp_support = true;
    let cfg_adsp = Config::default_for(&pol_adsp);
    let caps_adsp = PlatformCaps {
        has_vooc_curr: true,
        has_cool_down: true,
        ap_voocphy_known_adsp: true,
        ..PlatformCaps::default()
    };
    let (mut eng_a, _) = ControlEngine::new(cfg_adsp, pol_adsp, caps_adsp, true);
    let mk_adsp = |now_ms: u64, vbus: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: vbus,
            ui_soc: 1,
            vbat_mv: 3879,
            ibat_ma: 3682,
            batt_temp: 210,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_a.step_tick(&mk_adsp(1_000, 7823));
    assert!(eng_a.is_adsp_assist());
    let _ = eng_a.step_tick(&mk_adsp(2_000, 29)); // single-tick vbus=29mV glitch
    assert!(eng_a.is_adsp_assist(), "single-tick vbus=29mV must not drop AdspVoocAssist");
    let out_rec = eng_a.step_tick(&mk_adsp(3_000, 7381));
    assert!(eng_a.is_adsp_assist());
    assert!(matches!(out_rec.hw.control, ControlOut::AdspAssist { .. }));
}

#[test]
fn test_tr_qc_exit_offline_failsafe_recovery_and_proto_switch_ovp_retention() {
    use crate::control::{ControlEngine, ControlOut, StartupObs, TickEvent};

    let pol = DevicePolicy::op13_baseline();
    let cfg = Config::default_for(&pol);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        ..PlatformCaps::default()
    };

    // 1. PJZ110 TR#3 regression: UFCS finish_timer_reset landing on QC2 (ct=11) with renego=0
    //    must immediately release to Idle + latch UFCS TR without arming 8s grace or TrVerify!
    let (mut eng_tr, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let mk_u = |now_ms: u64, ct: i64, onl: i64, vbus: i64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: ct,
            wired_online: onl,
            wired_vbus_mv: vbus,
            ui_soc: 50,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 340,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_tr.step_tick(&mk_u(1_000, 15, 1, 9000, 4200, 9000));
    let _ = eng_tr.step_tick(&mk_u(22_000, 15, 1, 9000, 4250, 9000));
    assert!(eng_tr.is_engaged());
    let done_qc = eng_tr.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 11,
            wired_online: 1,
            wired_vbus_mv: 8738,
            ui_soc: 50,
            vbat_mv: 4200,
            ibat_ma: 967,
            batt_temp: 340,
            ..Default::default()
        }),
        25_000,
        false,
        2000,
        4,
        true,
    );
    assert!(!eng_tr.is_engaged(), "UFCS TR landing on QC2 (ct=11) must release immediately to Idle");
    assert!(eng_tr.session.is_tr_latched(FastProto::Ufcs));
    assert!(
        !done_qc.iter().any(|e| matches!(e, TickEvent::Log(m) if m.contains("TR_VERIFY armed"))),
        "QC2 fallback must not arm TrVerify: {:?}",
        done_qc
    );

    // 2. Offline FailsafeLatch recovery + PROTO_SWITCH OVP retention:
    //    - Instant FAILSAFE latches CHG_DISABLE=1 with derated ovp_cap_ma / backoff=-20mV / conservative_cell.
    //    - Kernel drives `wired_online=0` while `usb_online=Some(true)` -> MUST still run calm_ocv 5s
    //      recovery (no permanent deadlock in step_offline!).
    //    - After recovery, charger briefly shows DCP(4) then returns to UFCS(15) (`PROTO_SWITCH 4 -> 15`):
    //      `ovp_cap_ma`, `ovp_backoff_mv`, and `conservative_cell` MUST remain intact!
    let (mut eng_fs, _) = ControlEngine::new(cfg.clone(), pol.clone(), caps, true);
    let _ = eng_fs.init_session(&StartupObs {
        now_ms: 500, dry_run: false, cvchg_loaded: true, init_temp: Some(320),
        ht_hold_exists: false, plc_on: false, plc_status: "0".to_string(),
        warm_stat: None, svooc_stat: None,
    });
    let _ = eng_fs.step_tick(&mk_u(1_000, 15, 1, 9200, 4400, 5000));
    let out_latch = eng_fs.step_tick(&mk_u(2_000, 15, 1, 9200, 4615, 5000));
    assert!(eng_fs.is_failsafe_latched());
    assert!(out_latch.hw.chg_disable);
    let saved_ovp_cap = eng_fs.session.ovp_cap_ma.expect("ovp_cap_ma set");
    assert_eq!(eng_fs.session.ovp_backoff_mv, 20);
    assert!(eng_fs.session.conservative_cell);

    // CHG_DISABLE=1 drives wired_online=0 while usb_online=Some(true): calm rest at 4350mV / 0mA for 5s
    let out_h1 = eng_fs.step_tick(&mk_u(3_000, 0, 0, 5000, 4350, 0));
    assert!(eng_fs.is_failsafe_latched());
    assert!(out_h1.hw.chg_disable);
    let out_rec = eng_fs.step_tick(&mk_u(8_500, 0, 0, 5000, 4350, 0));
    assert!(!eng_fs.is_failsafe_latched(), "wired_online=0 with usb_online=1 must still recover after 5s calm");
    assert!(!out_rec.hw.chg_disable, "recovery must clear CHG_DISABLE");

    // Transient DCP(4) -> UFCS(15) (`PROTO_SWITCH 4 -> 15`) must preserve all cell OVP state!
    let _ = eng_fs.step_tick(&mk_u(10_000, 4, 1, 5100, 4350, 500));
    let out_re = eng_fs.step_tick(&mk_u(11_000, 15, 1, 9200, 4350, 3000));
    assert!(eng_fs.is_engaged());
    assert_eq!(eng_fs.session.ovp_cap_ma, Some(saved_ovp_cap));
    assert_eq!(eng_fs.session.ovp_backoff_mv, 20);
    assert!(eng_fs.session.conservative_cell);
    assert!(eng_fs.active().unwrap().cv.dcir.pinned_conservative);
    assert!(matches!(out_re.hw.control, ControlOut::Active { bus_ma, .. } if bus_ma <= saved_ovp_cap.0));

    // Also verify high-SOC 30s resting handover (`FailsafeBreaker`) works while `wired_online == 0`
    let _ = eng_fs.step_tick(&mk_u(12_000, 15, 1, 9200, 4615, 3000)); // 2nd trip
    assert!(eng_fs.is_failsafe_latched());
    // Resting OCV 4490mV (> calm_vbat_max=4440, <= rest_vbat_max=4500) at 0mA with wired_online=0
    let _ = eng_fs.step_tick(&mk_u(13_000, 0, 0, 5000, 4490, 0));
    assert!(eng_fs.is_failsafe_latched());
    let out_brk = eng_fs.step_tick(&mk_u(44_000, 0, 0, 5000, 4490, 0));
    assert!(!out_brk.hw.chg_disable, "30s high-SOC rest at wired_online=0 must hand over to stock breaker");
    assert_eq!(eng_fs.phase_name(), "failsafe_latched");
    // Unplug while wired_online=0 && usb_online=Some(false) still exits cleanly
    let mut unplug = mk_u(45_000, 0, 0, 0, 4490, 0);
    unplug.usb_online = Some(false);
    assert_eq!(eng_fs.step_tick(&unplug).exit_code, Some(0));
}

#[test]
fn test_ramp_coarse_zero_and_low_bounds_no_panic_post_tr_and_tr_verify_slow_ramp() {
    use crate::control::{ControlEngine, StartupObs};

    let pol = DevicePolicy::op13_baseline();
    let eff_pps = compute_eff_thresholds(&Config::default_for(&pol), 8);
    let eff_ufcs = compute_eff_thresholds(&Config::default_for(&pol), 15);

    // 1. RAMP_COARSE_MA in 0..=12 on PPS MUST NOT panic on `clamp(fine_step=25, max_step)`!
    //    `0` disables `deep_cc` (falls through to regular fresh-gated ramp <= 300 mA);
    //    `1..=12` clamps safely to >= fine_step (25 mA); `150` on UFCS caps at 150 (not 300).
    for rcm in [0i64, 1, 10, 12, 50, 150] {
        let mut cfg = Config::default_for(&pol);
        cfg.ramp_coarse_ma = rcm;
        let mut g = GaugeTracker::default();
        g.update_sample(CellMv(3900), CellMa(1800), CellSeries::S2, true, 1_000);
        g.update_sample(CellMv(3910), CellMa(1900), CellSeries::S2, true, 2_000);
        let mut cv_p = VoltageCvVoter::default();
        let out_p = cv_p.step(&CvInput {
            cfg: &cfg,
            eff: &eff_pps,
            gauge: &g,
            proto: FastProto::Pps,
            has_ufcs_pr: false,
            pacer_step_ma: 50,
            series: CellSeries::S2,
            vbat: CellMv(3910),
            vbus_mv: 8500,
            vbus_warn_mv: 9780,
            ibat_ibus: BusMa(1900),
            soc: 30,
            discharging: false,
            v_high_ok: true,
            led_on: false,
            cap: BusMa(5000),
            tfg_protect: None,
            thermal_ceil: BusMa(5000),
            kernel_safety: None,
            now_ms: 2_000,
            dt_ms: 1000,
            target: BusMa(1900),
            last_written: BusMa(1900),
            cool_mode: false,
        });
        assert!(out_p.target_current.0 > 1900, "PPS ramp_coarse_ma={} must step cleanly without panic", rcm);
        if rcm == 0 {
            // deep_cc disabled -> regular ramp caps at <= 300mA and requires fresh gauge (no unfresh jump)
            assert!(out_p.target_current.0 <= 2200);
            g.update_sample(CellMv(3910), CellMa(1900), CellSeries::S2, true, 3_000); // unfresh
            let out_unfresh = cv_p.step(&CvInput {
                cfg: &cfg,
                eff: &eff_pps,
                gauge: &g,
                proto: FastProto::Pps,
                has_ufcs_pr: false,
                pacer_step_ma: 50,
                series: CellSeries::S2,
                vbat: CellMv(3910),
                vbus_mv: 8500,
                vbus_warn_mv: 9780,
                ibat_ibus: BusMa(1900),
                soc: 30,
                discharging: false,
                v_high_ok: true,
                led_on: false,
                cap: BusMa(5000),
                tfg_protect: None,
                thermal_ceil: BusMa(5000),
                kernel_safety: None,
                now_ms: 3_000,
                dt_ms: 1000,
                target: out_p.target_current,
                last_written: out_p.target_current,
                cool_mode: false,
            });
            assert_eq!(out_unfresh.target_current, out_p.target_current, "RAMP_COARSE_MA=0 must disable deep_cc unfresh bypass");
        }
        if rcm == 150 {
            let mut cv_u = VoltageCvVoter::default();
            let mut gu = GaugeTracker::default();
            gu.update_sample(CellMv(3900), CellMa(2000), CellSeries::S2, true, 1_000);
            gu.update_sample(CellMv(3910), CellMa(2100), CellSeries::S2, true, 2_000);
            let out_u = cv_u.step(&CvInput {
                cfg: &cfg,
                eff: &eff_ufcs,
                gauge: &gu,
                proto: FastProto::Ufcs,
                has_ufcs_pr: false,
                pacer_step_ma: 50,
                series: CellSeries::S2,
                vbat: CellMv(3910),
                vbus_mv: 8500,
                vbus_warn_mv: 9780,
                ibat_ibus: BusMa(2100),
                soc: 30,
                discharging: false,
                v_high_ok: true,
                led_on: false,
                cap: BusMa(9100),
                tfg_protect: None,
                thermal_ceil: BusMa(9100),
                kernel_safety: None,
                now_ms: 2_000,
                dt_ms: 1000,
                target: BusMa(2100),
                last_written: BusMa(2100),
                cool_mode: false,
            });
            assert_eq!(out_u.target_current.0, 2250, "UFCS ramp_coarse_ma=150 must cap at +150mA (not forced 300mA)");
        }
    }

    // 2. post_timer_reset_target respects RAMP_COARSE_MA=0 (+100mA margin instead of +500mA)
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(3000), false, 0, BusMa(9100), BusMa(9100)),
        BusMa(3100)
    );
    assert_eq!(
        post_timer_reset_target(BusMa(9100), BusMa(3000), false, 500, BusMa(9100), BusMa(9100)),
        BusMa(3500)
    );

    // 3. TrVerify with RAMP_COARSE_MA=0:
    //    (a) Adapter faithfully follows slow ramp past 40s -> does NOT falsely TR_LATCH; passes after recovery!
    //    (b) High-SOC adapter truly throttled at 4500mA while lead_headroom caps target at 5100mA
    //        (cur_tgt - cur_ibus = 600 > 250) -> does NOT pause 40s timer -> accurately latches TR_LATCH!
    let mut cfg0 = Config::default_for(&pol);
    cfg0.ramp_coarse_ma = 0;
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        ..PlatformCaps::default()
    };
    let (mut eng_ok, _) = ControlEngine::new(cfg0.clone(), pol.clone(), caps, true);
    let _ = eng_ok.init_session(&StartupObs {
        now_ms: 500, dry_run: false, cvchg_loaded: true, init_temp: Some(300),
        ht_hold_exists: false, plc_on: false, plc_status: "0".to_string(),
        warm_stat: None, svooc_stat: None,
    });
    let mk_u = |now_ms: u64, soc: i64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: soc,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 300,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    for s in 1..=25u64 {
        let _ = eng_ok.step_tick(&mk_u(s * 1000, 40, 4100 + (s % 2) as i64, 9000));
    }
    let _ = eng_ok.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15, wired_online: 1, wired_vbus_mv: 8500,
            ui_soc: 40, vbat_mv: 4100, ibat_ma: 2000, batt_temp: 300, ..Default::default()
        }),
        100_000, true, 2000, 3, true,
    );
    // Simulate 50s of slow ramp (4s gauge updates -> +300mA every 4s) where adapter tracks cur_tgt closely
    for i in 1..=13u64 {
        let ts = 100_000 + i * 4_000;
        let cur_t = eng_ok.target_ma();
        let _ = eng_ok.step_tick(&mk_u(ts, 40, 4100 + (i % 2) as i64 * 2, cur_t.saturating_sub(50)));
    }
    assert!(
        !eng_ok.session.is_tr_latched(FastProto::Ufcs),
        "RAMP_COARSE_MA=0 slow ramp tracking target must NOT falsely latch TR_LATCH at >40s"
    );

    // (b) High-SOC (soc=70, lead_headroom active) adapter genuinely throttled at 4500mA:
    //     target climbs to ~5100mA (cur_tgt - cur_ibus = 600 > 250) -> MUST NOT pause -> TR_LATCH!
    let (mut eng_fail, _) = ControlEngine::new(cfg0, pol, caps, true);
    for s in 1..=25u64 {
        let _ = eng_fail.step_tick(&mk_u(s * 1000, 70, 4200 + (s % 2) as i64, 9000));
    }
    let _ = eng_fail.finish_timer_reset(
        Some(BatteryLog {
            charge_type: 15, wired_online: 1, wired_vbus_mv: 8500,
            ui_soc: 70, vbat_mv: 4200, ibat_ma: 4500, batt_temp: 300, ..Default::default()
        }),
        100_000, true, 2000, 3, true,
    );
    for s in 1..=55u64 {
        let _ = eng_fail.step_tick(&mk_u(100_000 + s * 1000, 70, 4200 + (s % 2) as i64, 4500));
    }
    assert!(
        eng_fail.session.is_tr_latched(FastProto::Ufcs),
        "high-SOC throttled adapter under RAMP_COARSE_MA=0 (cur_tgt - cur_ibus > 250) must still latch TR_LATCH"
    );
}

#[test]
fn test_adsp_vooc_assist_low_ovp_cap_under_500_no_panic_and_clean_release() {
    use crate::control::{ControlEngine, ControlOut, StartupObs};

    let mut pol = DevicePolicy::op13_baseline();
    pol.soccp_support = true;
    let cfg = Config::default_for(&pol);
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_vooc_curr: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        ap_voocphy_known_adsp: true,
        ..PlatformCaps::default()
    };
    let (mut eng, _) = ControlEngine::new(cfg, pol, caps, true);
    let _ = eng.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });

    // Step 1: Engage UFCS with BASE_MAX_VOTER = 350mA and trip instant FAILSAFE -> session.ovp_cap_ma = Some(350mA).
    let mk_ufcs_low = |now_ms: u64, vbat: i64, ibat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        ufcs_base_max: 350,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 70,
            vbat_mv: vbat,
            ibat_ma: ibat,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng.step_tick(&mk_ufcs_low(1_000, 4400, 350));
    assert!(eng.is_engaged());
    let out_fs = eng.step_tick(&mk_ufcs_low(2_000, 4615, 350));
    assert!(out_fs.hw.chg_disable, "instant FAILSAFE must latch");

    // Step 2: Rest below calm threshold at 0 mA for >= 5s so FailsafeLatch recovers to Idle while keeping ovp_cap_ma=350mA.
    let _ = eng.step_tick(&mk_ufcs_low(3_000, 4300, 0));
    let out_rec = eng.step_tick(&mk_ufcs_low(9_000, 4300, 0));
    assert!(!out_rec.hw.chg_disable, "calm rest must recover from FailsafeLatch to Idle");
    assert_eq!(eng.effective_cap_ma(), 350);

    // Step 3: Switch same plug-in session to 100W ADSP SVOOC (`cap_current=9100 >= 500`, `effective_cap_ma()=350 < 500`):
    // MUST NOT panic on `clamp(500, cap)` and MUST remain cleanly released (`Idle`, never emitting 500mA)!
    let out_adsp = eng.step_tick(&TickObs {
        now_ms: 10_000,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 70,
            vbat_mv: 4300,
            ibat_ma: 5000,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    });
    assert!(
        !eng.is_adsp_assist(),
        "effective_cap_ma() < 500 must not enter AdspVoocAssist"
    );
    assert!(
        matches!(out_adsp.hw.control, ControlOut::Released { .. }),
        "low ovp_cap_ma ADSP SVOOC must stay Released (never emit 500mA), got {:?}",
        out_adsp.hw.control
    );
}

#[test]
fn test_pacer_hard_cap_some_zero_strictly_stops_all_profiles() {
    assert_eq!(quantize_vooc_curr_ceiling_safe(5000, Some(0), Some(2), CellSeries::S2), 0);
    assert_eq!(quantize_vooc_curr_ceiling_safe(5000, Some(0), Some(3), CellSeries::S1), 0);
    assert_eq!(quantize_vooc_curr_ceiling_safe(7400, None, Some(2), CellSeries::S2), 7000);

    let profiles = [
        ActuatorProfile::for_coproc_svooc(Some(2), CellSeries::S2),
        ActuatorProfile::for_coproc_svooc(Some(3), CellSeries::S1),
        ActuatorProfile::UfcsLegacy,
        ActuatorProfile::UfcsPr,
        ActuatorProfile::ThirdPps,
        ActuatorProfile::NonAdspSvooc,
    ];
    for profile in profiles {
        assert_eq!(profile.quantize(5000, false, Some(0)), 0, "{:?} false", profile);
        assert_eq!(profile.quantize(5000, true, Some(0)), 0, "{:?} true", profile);

        let mut pacer = ActuatorPacer::new(profile);
        let first = pacer.commit(PacerInput {
            raw_ma: 3000,
            hard_cap_ma: Some(5000),
            in_cv_zone: false, urgent_cut: false,
            now_ms: 1_000,
        });
        assert!(first.committed_ma >= 1000, "{:?} initial write failed", profile);

        let stop = pacer.commit(PacerInput {
            raw_ma: 3000,
            hard_cap_ma: Some(0),
            in_cv_zone: true, urgent_cut: false,
            now_ms: 1_500,
        });
        assert_eq!(
            stop.committed_ma, 0,
            "{:?} with hard_cap_ma=Some(0) must strictly output 0 mA (never leak 300/500 mA)",
            profile
        );
    }
}

#[test]
fn test_commit_cut_decision_low_eff_cap_ufcs_pps_vs_svooc_floor() {
    use crate::control::{ControlEngine, ControlOut, StartupObs};

    let pol = DevicePolicy::op13_baseline();
    let caps = PlatformCaps {
        has_ufcs_curr: true,
        has_pps_curr: true,
        has_vooc_curr: true,
        has_ap_voocphy: true,
        has_fv_max: true,
        has_cool_down: true,
        has_gauge_update: true,
        has_chg_disable: true,
        ..PlatformCaps::default()
    };

    // 1. UFCS with eff_cap = 200 mA: EMERG cut must NOT raise target back to 300 mA.
    let cfg_ufcs = Config::default_for(&pol);
    let (mut eng_u, _) = ControlEngine::new(cfg_ufcs, pol.clone(), caps, true);
    let _ = eng_u.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_ufcs = |now_ms: u64, vbat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 100_000,
        cpa_power: 100_000,
        ufcs_base_max: 200,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 15,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 60,
            vbat_mv: vbat,
            ibat_ma: 200,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_u.step_tick(&mk_ufcs(1_000, 4400));
    let out_u = eng_u.step_tick(&mk_ufcs(2_000, 4575)); // > volt_max=4570 -> EMERG -> commit_cut_decision
    assert_eq!(
        eng_u.target_ma(),
        200,
        "UFCS commit_cut_decision must not inflate eff_cap=200mA up to 300mA"
    );
    assert!(
        matches!(out_u.hw.control, ControlOut::Active { bus_ma: 200, .. }),
        "UFCS Active output must obey 200mA cap, got {:?}",
        out_u.hw.control
    );

    // 2. PPS with eff_cap = 200 mA: EMERG cut must NOT raise target back to 300 mA.
    let cfg_pps = Config {
        pps_cap_max: 200,
        ..Config::default_for(&pol)
    };
    let (mut eng_p, _) = ControlEngine::new(cfg_pps, pol.clone(), caps, true);
    let _ = eng_p.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(320),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_pps = |now_ms: u64, vbat: i64| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 55_000,
        cvchg_loaded: true,
        batt: Some(BatteryLog {
            charge_type: 8,
            wired_online: 1,
            wired_vbus_mv: 9000,
            ui_soc: 60,
            vbat_mv: vbat,
            ibat_ma: 200,
            batt_temp: 320,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_p.step_tick(&mk_pps(1_000, 4400));
    let out_p = eng_p.step_tick(&mk_pps(2_000, 4565)); // > pps volt_max=4560 -> EMERG -> commit_cut_decision
    assert_eq!(
        eng_p.target_ma(),
        200,
        "PPS commit_cut_decision must not inflate eff_cap=200mA up to 300mA"
    );
    assert!(
        matches!(out_p.hw.control, ControlOut::Active { bus_ma: 200, .. }),
        "PPS Active output must obey 200mA cap, got {:?}",
        out_p.hw.control
    );

    // 3. AP-SVOOC with normal eff_cap = 5000 mA and derate_floor_ma = 300 mA:
    //    - EMERG/HARD_RED cut in commit_cut_decision MUST preserve the 300 mA SVOOC hardware floor
    //      (`svooc_ibus_ma` rejects 1..299);
    //    - KernelSafety hard-stop (0 mA) MUST bypass the 300 mA floor and cleanly release to stock.
    let cfg_sv = Config {
        derate_floor_ma: 300,
        thermal_target: 300,
        ..Config::default_for(&pol)
    };
    let (mut eng_s, _) = ControlEngine::new(cfg_sv, pol, caps, true);
    let _ = eng_s.init_session(&StartupObs {
        now_ms: 500,
        dry_run: false,
        cvchg_loaded: true,
        init_temp: Some(430),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
        svooc_stat: None,
    });
    let mk_sv = |now_ms: u64, vbat: i64, temp: i64, ks: crate::control::KernelSafetyParseResult| TickObs {
        now_ms,
        usb_online: Some(true),
        adapter_power: 55_000,
        cpa_power: 55_000,
        cvchg_loaded: true,
        svooc_stat: crate::control::parse_svooc_stat(
            "1 1 1 20 73 0 10 0 1 1 435 495 500 0 1 1 80 1",
        ),
        kernel_safety: ks,
        batt: Some(BatteryLog {
            charge_type: 14,
            wired_online: 1,
            wired_vbus_mv: 9200,
            ui_soc: 60,
            vbat_mv: vbat,
            ibat_ma: 400,
            batt_temp: temp,
            ..Default::default()
        }),
        ..TickObs::default()
    };
    let _ = eng_s.step_tick(&mk_sv(1_000, 4400, 430, Default::default()));
    // Drive thermal ceiling down to derate_floor_ma=300mA over hot ticks
    for i in 1..=20u64 {
        let _ = eng_s.step_tick(&mk_sv(1_000 + i * 2_000, 4400, 430, Default::default()));
    }
    let out_s = eng_s.step_tick(&mk_sv(45_000, 4575, 430, Default::default())); // EMERG -> commit_cut_decision
    assert_eq!(
        eng_s.target_ma(),
        300,
        "SVOOC commit_cut_decision must preserve 300mA hardware floor when eff_cap>=300"
    );
    assert!(
        matches!(out_s.hw.control, ControlOut::Active { bus_ma: 300, .. }),
        "SVOOC Active output must stay at 300mA hardware floor, got {:?}",
        out_s.hw.control
    );

    let ks_stop = crate::control::parse_kernel_safety_votes(
        "VOOC_CURR: BTB_TEMP_OVER_VOTER:\t\t\ten=1 v=0\n",
    );
    assert!(ks_stop.vote.as_ref().is_some_and(|v| v.hard_stop));
    let out_ks = eng_s.step_tick(&mk_sv(46_000, 4575, 430, ks_stop));
    assert_eq!(eng_s.target_ma(), 0, "KernelSafety=0 must bypass SVOOC 300mA floor");
    assert!(
        matches!(out_ks.hw.control, ControlOut::Released { .. }),
        "SVOOC KernelSafety=0 must release cleanly to stock, got {:?}",
        out_ks.hw.control
    );
}
