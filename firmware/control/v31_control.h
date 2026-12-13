#ifndef V32_CONTROL_H
#define V32_CONTROL_H
#include <stdint.h>

/* Wire-compatible observation packet (identical layout to v3.1 / v31_wire.h). */
typedef struct {
    uint16_t source, seq;
    int16_t e_mm, psi_mrad, clear_mm;
    uint8_t support, quality, flags, age_ms;
    int16_t wall_mrad;
} V31Obs;

enum {
    V31_LANE = 1, V31_WALL = 2, V31_EAVE = 4, V31_ENTRY = 8,
    V31_EXIT = 16, V31_STARTUP = 32, V31_FINISH = 64, V31_EXIT_LATE_ONLY = 128
};
enum {
    V31_STOPPED = 0, V31_ARMING, V31_TRACK, V31_APPROACH, V31_ARC_TURN, V31_WAIT_LANE
};
enum {
    V31_OK = 0, V31_STOP_USER, V31_LOSS, V31_CLOCK, V31_ENCODER,
    V31_STALL, V31_REVERSE, V31_ARC_LIMIT, V31_CAMERA_REVOKE, V31_FINISH_STOP, V331_EXPIRED, V331_DISTANCE
};

typedef struct {
    int16_t pwm_l, pwm_r, v_l, v_r, target_l, target_r;
    uint8_t state, reason;
} V31Out;

/* Struct size is verified on each target (fits effortlessly in STM32F103C8T6 20 KB SRAM). */
typedef struct {
    /* Public outputs & fault snapshots (drop-in compatible with board_main.c) */
    int16_t pwm_l, pwm_r, v_l, v_r, target_l, target_r;
    uint8_t state, reason, first_state;
    uint32_t generation, clock_ms, evidence_ms, arm_ms, rx_ms, turn_ms, sample_ms;
    uint32_t run_start_ms, turn_act_ms, wait_ms, restart_ms, lane_ms, wall_ms, wall_rx_ms;

    /* 200 Hz quadrature encoder odometry (Q16/wheel, Q17/center) & 240 ms history ring */
    uint16_t counter[2], source, seq;
    int32_t integral[2], turn_ticks[2], diff_q16, finish_travel_mm, finish_q17;
    int16_t hist[2][4], applied[2];
    uint16_t hist_dt[4], stall_ms[2], reverse_ticks[2];
    int8_t last_dir[2], req_dir[2];
    uint32_t zero_since[2], odo_q17, ht[48], ho[48];
    int32_t hd[48];
    uint8_t launched[2], pulse_n[2], fast_loss[2], index, has_seq, verified;
    uint8_t lane_votes, exit_votes, arc_completed, finish_latched, turn_active, hn, hidx;

    /* v3.2 Rolling wall anchor, age-invariant b_eff self-ID & pentagon leg odometry */
    uint8_t wall_locked, wall_votes, leg_idx, leg_valid, is_b3;
    uint8_t arc_lane_seen, arc_wall_valid, wait_block, b_cal_cnt;
    /* Use three former padding bytes. Existing offsets and total size stay fixed. */
    uint8_t wait_zero_ack, wait_still_ms, odo_finish_invalid;
    uint32_t wall_exp_odo, arc_odo0, leg_odo0, wait_abs_q17;
    int32_t wall_exp_diff, arc_diff0, arc_opt_s;
    int16_t arc_opt_th, wall_clear_mm, wall_mrad_ref, bend_extra, arc_wall0, arc_in_psi;
    int16_t arc_r_mm, arc_phi_mrad, arc_ramp_mm, b_est_mm;
    int16_t guide_v, guide_diff, straight_v, old_psi, rate_psi, last_lane_psi;
    int16_t leg_err_mm;
    V31Obs obs; uint8_t b3_votes, last_out_valid, near90; uint32_t evidence_rx_ms; uint32_t arc_odo_exp; int32_t arc_diff_exec; int16_t arc_start_clear_mm;
    uint8_t turn_pattern, finish_source;
    uint32_t forward_q17; /* cumulative positive center increments, excludes WAIT */
} V31Control;

/* Standard board_main.c & simulator API (zero floating point) */
uint32_t v31_size(void);
void v31_init(V31Control *c, uint32_t now, uint16_t cl, uint16_t cr);
void v31_arm(V31Control *c, uint32_t now);
void v31_stop(V31Control *c);
void v31_applied(V31Control *c, int16_t l, int16_t r, uint32_t now);
int v31_observe(V31Control *c, const V31Obs *p, uint32_t rx);
int v31_observe_slot(V31Control *c, const V31Obs *p, uint32_t rx, uint32_t now);
void v31_tick(V31Control *c, uint32_t now, uint16_t cl, uint16_t cr);
void v31_output(const V31Control *c, V31Out *o);
#endif