/* v3.2 ApexFlow: Carrying-Speed Wide-Tube G2 Cornering Controller.
 * Pure fixed-point C99 (zero float/double) for STM32F103C8T6 (72 MHz, 20 KB RAM).
 * SI integer units: mm, ms, mrad, PWM per mille (0..1000 forward-only).
 * Verified clean under: gcc -O2 -Wall -Wextra -Werror (ABI size bounded below). */
#include "v31_control.h"
/* v3.2.5 university racecar. B: encoder + clearance + bounded optical assist.
 * Unchanged camera, packet and map authority. */
#include <string.h>

/* 7.4 V stock motor feed-forward. FAST changes straight speed only. */
#ifndef V333_B1
#define V333_B1 0
#endif
#ifndef V333_B3
#define V333_B3 0
#endif
#ifndef V332_MODE
#define V332_MODE 0 /* 0: final v331 P; 1: lateral reference; 2: heading floor */
#endif
#ifndef V332_MM
#define V332_MM 0 /* A: mm, B: mrad */
#endif
#if V332_MODE < 0 || V332_MODE > 2 || V332_MM < 0 || V332_MM > 120
#error invalid V332 parameters
#endif
#ifndef V321_FAST
#define V321_FAST 0
#endif
#if V321_FAST != 0 && V321_FAST != 1
#error invalid V321_FAST
#endif
#ifndef V322_OPTICAL
#define V322_OPTICAL 1
#endif
#ifndef V322_FLOOR
#define V322_FLOOR 1260
#endif
#define STRAIGHT_FLOOR V322_FLOOR
#ifndef V32_PROFILE
#define V32_PROFILE 1
#endif
#ifndef V32_PWM_MAX
#define V32_PWM_MAX 1000 /* Set board_main.c cap->1000u for full duty, or 950 stock */
#endif
#ifndef V32_FF_VMAX
#define V32_FF_VMAX 1220
#endif
#ifndef V32_V_MAX
#define V32_V_MAX 1300
#endif
#ifndef V32_A_BRAKE
#define V32_A_BRAKE 1050
#endif
#ifndef V32_A_LAT
#define V32_A_LAT 3850
#endif
#ifndef V32_B_INIT
#define V32_B_INIT 208
#endif
#ifndef V32_E_BIAS
#define V32_E_BIAS 0
#endif

/* G2 Wide-Tube Arc Geometry (04_WideTube / 01_LongLink family) */
#ifndef V322_CLEAR
#define V322_CLEAR 285
#endif
#ifndef ARC_R_90
#define ARC_R_90 401
#endif
#ifndef ARC_R_B3
#define ARC_R_B3 337
#endif
#ifndef V322_ARC_CAP
#define V322_ARC_CAP 1000
#endif
#ifndef V322_LEAD_MS
#define V322_LEAD_MS 67 /* actuator/feed-forward horizon, separate from image travel */
#endif
#define V323_ARC_CAP_B3 835
#define ARC_RAMP_90 65
#define ARC_RAMP_B3 55
#ifndef TRIG_CLR_90
#define TRIG_CLR_90 445
#endif
#ifndef TRIG_CLR_B3
#define TRIG_CLR_B3 465
#endif
#define FINISH_TRAVEL_MM 560
/* Angles are paired at one exposure: -wall-psi. No map votes. */
#define B3_MIN_MRAD 125
#define NEAR90_MAX_MRAD 100
#define B3_FAR_MRAD 130
#define B_ID_MIN_MM 200
#define PHI_90      1571 /* 90.00 deg in mrad */
#define PHI_B3      1792 /* 102.68 deg in mrad */
#define INNER_V_MIN 95   /* Forward-only inner wheel floor (mm/s) */

/* Pentagon leg lengths from sharp-bend exit tangent to next sharp-bend vertex (mm) */
static const int16_t LEG_LEN_MM[4] = { 2895, 3420, 3450, 3035 };

static int mn(int a, int b) { return a < b ? a : b; }
static int mx(int a, int b) { return a > b ? a : b; }
static int lim(int x, int lo, int hi) { return mn(mx(x, lo), hi); }
static int ab(int x) { return x < 0 ? -x : x; }
static int d16(uint16_t a, uint16_t b) { return (int16_t)(uint16_t)(a - b); }
static int mm17(uint32_t a, uint32_t b) { return (int32_t)(a - b) / 131072; }
static int isqrt_u(uint32_t x) {
    uint32_t r = 0, b = 1u << 30;
    while (b > x) b >>= 2;
    while (b) { if (x >= r + b) { x -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; }
    return (int)r;
}
static int is_lane(const V31Obs *p) { return (p->flags & V31_LANE) && p->support && p->quality >= 65; }
static int is_eave(const V31Obs *p) { return (p->flags & V31_EAVE) && p->support && p->quality >= 65; }
static int is_wall(const V31Obs *p) {
    return (p->flags & V31_WALL) && !(p->flags & V31_EAVE) &&
           p->clear_mm >= 100 && p->clear_mm <= 1050 && p->wall_mrad != -32768;
}
static void hold_zero(V31Control *c) {
    c->pwm_l = c->pwm_r = c->target_l = c->target_r = c->guide_v = c->guide_diff = c->straight_v = 0;
}
static void fatal(V31Control *c, int r) {
    if (c->state == V31_STOPPED && c->reason) return;
    c->first_state = c->state; c->reason = (uint8_t)r; c->state = V31_STOPPED;
    c->generation++; hold_zero(c);
    c->wall_locked = c->wall_votes = c->exit_votes = c->finish_latched = 0;
    c->arc_completed = 0; c->finish_q17 = c->finish_travel_mm = 0;
    c->integral[0] = c->integral[1] = 0;
}
static int past_odo(const V31Control *c, uint32_t t, uint32_t *o, int32_t *d) {
    for (int k = 0; k < c->hn; k++) {
        unsigned i = (c->hidx + 47u - (unsigned)k) % 48u;
        if (t - c->ht[i] < 0x80000000u) { *o = c->ho[i]; *d = c->hd[i]; return 1; }
    }
    return 0;
}
/* WAIT has an absolute lease, independent of continuing UART traffic. */
static int expired(const V31Control *c, uint32_t now) {
    return (c->state == V31_WAIT_LANE && (c->wait_block || now-c->wait_ms >= 380u)) ||
           (c->state == V31_ARMING && now-c->arm_ms >= 1000u);
}
static void enter_wait_lane(V31Control *c, uint32_t now) {
    if (c->state == V31_WAIT_LANE) return;
    if (c->finish_latched) { fatal(c, V331_EXPIRED); return; }
    c->finish_source = 0;
    c->wait_zero_ack = c->wait_still_ms = 0;
    c->state = V31_WAIT_LANE; c->wait_ms = now; c->wait_abs_q17 = 0; c->wait_block = 0;
    c->wall_locked = c->wall_votes = c->lane_votes = c->exit_votes = c->verified = 0;
    c->integral[0] = c->integral[1] = 0; hold_zero(c);
}
/* Identification uses only lane headings at both exposure endpoints, and never
 * a wall normal. One completed qualified corner, at most one limited update. */
static int delta_diff(int32_t x, int32_t base) {
    return ((int32_t)((uint32_t)x-(uint32_t)base))/65536;
}
static void identify_exit(V31Control *c, const V31Obs *p, int32_t diff_exp) {
    int phi=c->arc_phi_mrad+c->arc_in_psi-p->psi_mrad;
    if(c->arc_in_psi==-32768 || (!(p->support==3 || (p->flags & V31_EXIT))) || (p->flags & V31_EXIT_LATE_ONLY) ||
       phi<950 || phi>2240) return;
    int delta=delta_diff(diff_exp,c->arc_diff0), m=(int)((int64_t)delta*1000/phi);
    if (m<135 || m>390) return;
    c->b_est_mm=(int16_t)lim(c->b_est_mm+lim((m-c->b_est_mm)/2,-64,64),B_ID_MIN_MM,360);
    if(c->b_cal_cnt<255)c->b_cal_cnt++;
}
/* Project measured center travel, not v*70 or a double-counted camera lead.
 * The raw age defines safety; predictor caps only implausible travel at the
 * rated forward speed plus encoder rounding. History spans 240 ms. */
static int advance_mm(const V31Control *c,uint32_t od,uint32_t t,uint32_t now) {
    uint32_t dt=now-t;
    if(dt>400u)return 0;
    return lim(mm17(c->odo_q17,od),0,(int)(dt*(V32_V_MAX+65)/1000u)+3);
}
static int arc_v_limit(int b_mm, int k_mrad_m) {
    int k = mx(k_mrad_m, 400);
    int v_lat = isqrt_u((uint32_t)((int64_t)V32_A_LAT * 1000000 / k));
    int v_ow = (int)((int64_t)1320 * 2000000 / (2000000 + (int64_t)b_mm * k));
    return mn(V32_V_MAX, mn(v_lat, v_ow));
}
static int ref_theta(int s_mm, int k_max, int lr) {
    if (s_mm <= 0) return 0;
    if (s_mm < lr) return (int)((int64_t)k_max * s_mm * s_mm / (2000 * lr));
    return (int)((int64_t)k_max * (s_mm - lr / 2) / 1000);
}

typedef char control_size_limit[(sizeof(V31Control)<=920)?1:-1];
uint32_t v31_size(void) { return (uint32_t)sizeof(V31Control); }
void v31_stop(V31Control *c) { fatal(c, V31_STOP_USER); }
void v31_init(V31Control *c, uint32_t now, uint16_t cl, uint16_t cr) {
    memset(c, 0, sizeof *c);
    c->clock_ms = now; c->counter[0] = cl; c->counter[1] = cr;
    c->ht[0] = now; c->hn = 1; c->hidx = 1; c->b_est_mm = V32_B_INIT;
}
void v31_arm(V31Control *c, uint32_t now) {
    if (c->state != V31_STOPPED) return;
    uint16_t cl = c->counter[0], cr = c->counter[1], src = c->source, seq = c->seq;
    uint8_t has = c->has_seq, bc = c->b_cal_cnt; uint32_t gen = c->generation; int16_t bk = c->b_est_mm;
    v31_init(c, now, cl, cr);
    c->generation = gen + 1; c->has_seq = has; c->source = src; c->seq = seq;
    c->b_est_mm = (bk >= B_ID_MIN_MM && bk <= 360) ? bk : V32_B_INIT; c->b_cal_cnt = bc;
    c->state = V31_ARMING; c->arm_ms = c->rx_ms = c->sample_ms = c->evidence_ms = now;
}
void v31_applied(V31Control *c, int16_t l, int16_t r, uint32_t now) {
    for (int i = 0; i < 2; i++) {
        int a = i ? r : l;
        if (!a && c->applied[i]) c->zero_since[i] = now;
        c->applied[i] = (int16_t)a;
    }
    if (c->state == V31_WAIT_LANE) {
        /* Only actual post-commit feedback can start the stationary window. */
        c->wait_zero_ack = (uint8_t)(!l && !r);
        if (!c->wait_zero_ack) c->wait_still_ms = c->lane_votes = 0;
    }
    if (c->state == V31_ARC_TURN && !c->turn_active && (l > 0 || r > 0)) { c->turn_active = 1; c->turn_act_ms = now; }
}

static void start_arc(V31Control *c, const V31Obs *p, uint32_t od_exp, int32_t diff_exp, uint32_t now) {
    int b3 = (c->b3_votes >= 2);
    c->is_b3 = (uint8_t)b3; c->arc_r_mm = (int16_t)(b3 ? ARC_R_B3 : ARC_R_90);
#if V333_B1 == 1
    /* First ordinary arc only: compensate missed turn-in distance once,
     * after admission. Use the same encoder travel and lead as the gate. */
    if (!b3 && c->leg_valid && !c->leg_idx && !c->arc_completed &&
        !c->odo_finish_invalid && !c->finish_latched && !c->finish_source) {
        int v = mx(0, (c->v_l + c->v_r) / 2);
        int est = c->wall_clear_mm - advance_mm(c,c->wall_exp_odo,c->wall_ms,now);
        int late = lim(TRIG_CLR_90 + lim(v * V322_LEAD_MS / 1000, 0, 110) - est, 0, 55);
        c->arc_r_mm = (int16_t)(ARC_R_90 - late);
    }
#endif
    c->arc_ramp_mm = (int16_t)(b3 ? ARC_RAMP_B3 : ARC_RAMP_90);
    c->arc_phi_mrad = (int16_t)(b3 ? PHI_B3 : PHI_90);
    if (!c->finish_latched) c->finish_source = 0; /* pending FIN belongs to its original segment */
    c->state = V31_ARC_TURN; c->turn_ms = now; c->turn_active = 0; c->turn_ticks[0] = c->turn_ticks[1] = 0;
    c->arc_wall0 = (p && is_wall(p)) ? p->wall_mrad : c->wall_mrad_ref;
    c->arc_start_clear_mm=c->wall_clear_mm;
    c->arc_wall_valid = (uint8_t)(c->arc_wall0 != -32768);
    c->arc_odo0 = c->odo_q17; c->arc_diff_exec=c->diff_q16; c->arc_odo_exp = (p && is_wall(p)) ? od_exp : c->wall_exp_odo;
    if (p && is_wall(p)) { c->arc_diff0 = diff_exp; c->wall_exp_odo = od_exp; c->wall_exp_diff = diff_exp; }
    else c->arc_diff0 = c->wall_exp_diff;
    /* arc_diff0 and wall angle share the start-wall exposure. Lane heading
     * for self-ID must be that SAME exposure, never a convenient older lane. */
    c->arc_in_psi = p && is_lane(p) ? p->psi_mrad :
        (!p && c->lane_ms==c->wall_ms && c->lane_ms ? c->last_lane_psi : -32768);
    c->arc_opt_th = 0; c->arc_opt_s = 0; c->last_out_valid=0; c->arc_lane_seen = 0; c->exit_votes = 0;
    c->wall_locked = 0; c->wall_votes = 0;
}
static void finish_arc(V31Control *c, const V31Obs *p, int32_t diff_exp, uint32_t now) {
    identify_exit(c,p,diff_exp);
    c->turn_pattern = (uint8_t)((c->turn_pattern << 1) | c->is_b3);
    if (c->arc_completed < 255) c->arc_completed++;
    c->leg_idx = c->is_b3 ? 2u : (!c->leg_valid ? 1u : (uint8_t)(c->leg_idx == 2 ? 3 : 1));
    c->leg_valid = 1; c->leg_odo0 = c->odo_q17; c->leg_err_mm = 75;
    c->state = V31_TRACK; c->exit_votes = 0; c->wall_locked = 0; c->wall_votes = 0;
    c->rate_psi = 0; c->bend_extra = 0; (void)now; /* caller records actual packet exposure, not processing time */
}

static int terminal_segment(const V31Control *c, int from_turn) {
    int lap = mm17(c->odo_q17,0);
    return c->arc_completed == 3 && c->leg_valid &&
        lap >= 7000 && lap <= 14500 && from_turn <= 1500;
}

static int clean_auto(const V31Obs *p) {
    return (p->flags == 17 || p->flags == 81) && p->support == 3 &&
        p->quality >= 65 && ab(p->psi_mrad) <= 250 && !p->clear_mm && p->wall_mrad == -32767;
}
static int after_ms(uint32_t a, uint32_t b) { return a != b && a-b < 0x80000000u; }

int v31_observe_slot(V31Control *c, const V31Obs *p, uint32_t rx, uint32_t now) {
    uint32_t t = rx - p->age_ms, gap = t - c->sample_ms, rg = rx - c->rx_ms;
    uint16_t ds = (uint16_t)(p->seq - c->seq);
    if (c->state == V31_STOPPED || !p->source || p->age_ms >= 180 || p->quality > 100 || p->support > 3 ||
        ab(p->e_mm) > 1500 || ab(p->psi_mrad) > 2000 || p->clear_mm < 0 || p->clear_mm > 2000) return 0;
    if (t - c->arm_ms >= 0x80000000u || gap >= 0x80000000u || rg >= 0x80000000u) return 0;
    int revoke = (p->flags & V31_STARTUP) || ((p->flags & V31_FINISH) && !is_lane(p));
    if (c->has_seq && p->source == c->source && (!ds || ds >= 32768u)) return 0;
    if (c->has_seq && p->source != c->source && !revoke && (c->state != V31_ARMING || c->lane_votes)) return 0;
    if (revoke) { fatal(c, V31_CAMERA_REVOKE); return 0; }
    if (c->state >= V31_ARMING && (rx - c->rx_ms >= 380u || now - rx >= 380u)) { fatal(c, V31_LOSS); return 0; }

    if (expired(c,now)) { fatal(c,V331_EXPIRED); return 0; }

    uint32_t od_exp = c->odo_q17; int32_t diff_exp = c->diff_q16;
    int have_past = past_odo(c, t, &od_exp, &diff_exp);
    int ln = is_lane(p), ev = is_eave(p), wl = is_wall(p);
    if (ln && wl && (-p->wall_mrad - p->psi_mrad) < -360) wl = 0;
    if (!ln && wl && c->lane_ms && t-c->lane_ms<180u && -p->wall_mrad-c->last_lane_psi < -360) wl=0;

    /* In ARC an unproved solitary right rail can be the far side
     * of the outside tape. It is not a lane, a steering vote, or
     * fresh exit evidence. A separately measured wall is unaffected. */
    if (c->state == V31_ARC_TURN && p->support == 2 && !(p->flags & V31_EXIT))
        ln = ev = 0;

    /* v325 AUTO uses the local distance since B5 entry. Defer runout
     * until clear of the exit correction. A normal FIN is still honored
     * without a tag. 0x31 START/END and any user stop remain immediate. */
    if (c->odo_finish_invalid) {
        /* Recovery cannot restore the old leg, delayed FIN or mileage permit.
         * Require independent measured progression between clean exposures. */
        uint32_t prev_od; int32_t prev_diff;
        int from_turn = mm17(c->odo_q17,c->arc_odo0);
        if (c->state == V31_TRACK && !c->finish_latched &&
            from_turn >= 0 && terminal_segment(c,from_turn) &&
            c->forward_q17 >= 9000u*131072u && c->forward_q17 <= 14500u*131072u &&
            t-c->run_start_ms >= 7000u && after_ms(c->sample_ms,c->restart_ms) &&
            ds == 1 && p->source == c->obs.source && gap && gap <= 150u &&
            p->flags == 81 && clean_auto(p) && clean_auto(&c->obs) &&
            have_past && past_odo(c,c->sample_ms,&prev_od,&prev_diff) && mm17(od_exp,prev_od) >= 10) {
            c->finish_source = 1; c->finish_latched = 1;
            c->finish_q17 = c->finish_travel_mm = 0;
        }
    } else if (ln && c->state == V31_TRACK && c->arc_completed >= 3 &&
        t - c->run_start_ms >= 7000u && !c->finish_latched) {
        int stripe = p->flags & V31_FINISH;
        int from_turn = mm17(c->odo_q17,c->arc_odo0);
        int terminal = terminal_segment(c, from_turn);
        if (!terminal) c->finish_source = 0; /* a fresh FIN below still counts */
        int tagged = (p->flags & ~V31_FINISH) == (V31_LANE | V31_EXIT) &&
            p->support == 3 && !p->clear_mm && p->wall_mrad == -32767;
        if (stripe) c->finish_source = 1;
        int backup = !c->odo_finish_invalid && tagged && terminal && from_turn >= 1120;
        if ((c->finish_source && (!terminal || from_turn >= 1120 ||
              (stripe && !tagged))) || backup) {
            if (!c->finish_source) c->finish_source = 2;
            c->finish_latched = 1; c->finish_q17 = 0; c->finish_travel_mm = 0;
        }
    }

    if (c->state==V31_TRACK && c->leg_valid && c->arc_completed && !ln && wl) {
      int mm=mm17(od_exp,c->leg_odo0);
      int rem=LEG_LEN_MM[c->leg_idx]-mm-c->leg_err_mm-mx(0,mm)/30;
      if (rem>1200 && ab(p->wall_mrad)>360) wl=0; /* map never grants authority */
    }
    if (c->state == V31_ARMING) {
        int ok = ln && p->support == 3 && !(p->flags & (V31_ENTRY | V31_EAVE)) && !wl;
        c->lane_votes = (uint8_t)(ok ? mn(3, 1 + (gap <= 120u ? c->lane_votes : 0)) : 0);
        if (c->lane_votes == 3) {
            c->run_start_ms = t; c->state = V31_TRACK; c->reason = V31_OK;
            c->leg_idx = 0; c->leg_valid = 1; c->leg_odo0 = c->odo_q17; c->leg_err_mm = 220;
        }
    } else if (c->state == V31_WAIT_LANE) {
        /* The candidate is consumed only after sampling this slot's counters. */
        int ok = c->wait_zero_ack && c->wait_still_ms >= 20 && ln && p->support == 3 &&
                 !(p->flags & (V31_WALL | V31_ENTRY | V31_EAVE | V31_EXIT_LATE_ONLY)) &&
                 ab(p->e_mm) <= 180 && ab(p->psi_mrad) <= 400 &&
                 after_ms(t,c->wait_ms) && gap && now-t < 180u &&
                 after_ms(t,c->clock_ms-c->wait_still_ms);
        int pair = c->lane_votes && ds == 1 && gap <= 150u && p->source == c->obs.source &&
                   ab(p->e_mm-c->obs.e_mm) <= 140 && ab(p->psi_mrad-c->obs.psi_mrad) <= 260;
        c->lane_votes = (uint8_t)(ok ? 1 + pair : 0);
    } else if (c->state == V31_TRACK || c->state == V31_APPROACH) {
        if (ev) { c->state = V31_TRACK; c->wall_locked = 0; c->wall_votes = 0; }
        else if (wl && have_past && (ln || (p->flags & V31_ENTRY) || (c->wall_locked && c->state == V31_APPROACH) || (c->lane_ms && t-c->lane_ms <= 140u))) {
            int travel_mm = mm17(od_exp, c->wall_exp_odo), closure_mm = c->wall_clear_mm - p->clear_mm;
            int same = c->wall_votes > 0 && (t - c->wall_ms <= 240u) && travel_mm >= -15 &&
                       ab(closure_mm - travel_mm) <= 115 && ab(p->wall_mrad - c->wall_mrad_ref) <= 250;
            /* v323: qualify the immediately preceding exposure BEFORE replacing
             * the anchor. Never combine old lane yaw with another wall packet. */
            const V31Obs *prev = &c->obs;
            int adjacent = same && ln && ds == 1 && gap > 0u &&
                prev->source == p->source && c->wall_ms == c->sample_ms &&
                c->wall_rx_ms == c->rx_ms && is_lane(prev) && is_wall(prev) &&
                prev->clear_mm == c->wall_clear_mm && prev->wall_mrad == c->wall_mrad_ref;
            int far_pair = adjacent &&
                prev->clear_mm > 660 && prev->clear_mm <= 800 && p->clear_mm <= 660 &&
                -prev->wall_mrad - prev->psi_mrad >= B3_FAR_MRAD && -p->wall_mrad - p->psi_mrad >= B3_FAR_MRAD;
            if (same) {
                c->wall_votes = (uint8_t)mn(3, c->wall_votes + 1);
                c->wall_locked = (uint8_t)(c->wall_votes >= 2);
            } else if ((p->flags & V31_ENTRY) || (ln && p->clear_mm <= 930) || p->clear_mm <= 660) {
                c->wall_votes = 1; c->wall_locked = 0;
            } else { c->wall_votes = 0; c->wall_locked = 0; }
            if (c->wall_votes > 0) {
                c->wall_clear_mm = p->clear_mm; c->wall_mrad_ref = p->wall_mrad;
                c->wall_exp_odo = od_exp; c->wall_exp_diff = diff_exp; c->wall_ms = t; c->wall_rx_ms = rx;
                if (!same) {c->b3_votes=0; c->bend_extra=0;c->near90=0;}
                if (ln) {
                    int be=lim(-p->wall_mrad-p->psi_mrad,-200,350);
                    if(c->b3_votes<2) {
                        int pair=(same && c->b3_votes && p->clear_mm<=660);
                        int previous=c->bend_extra;
                        int ref=lim(-c->arc_wall0-c->arc_in_psi,-110,0);
                        int rawprev=-prev->wall_mrad-prev->psi_mrad;
                        int rel=pair && adjacent && c->arc_completed==1 && c->leg_valid &&
                            !c->odo_finish_invalid && !c->is_b3 && c->arc_wall_valid &&
                            c->arc_in_psi!=-32768 && ref<=-75 && prev->clear_mm<=660 &&
                            rawprev>=25 && be>=25 && rawprev+be>=2*(B3_MIN_MRAD+ref);
                        c->near90=(uint8_t)(pair && !rel && (be+c->bend_extra)<=2*NEAR90_MAX_MRAD);
                        c->b3_votes=(uint8_t)(p->clear_mm>660 ? 0 :
                            (far_pair || rel || (pair && (be+previous)>=2*B3_MIN_MRAD) ? 2 : 1));
                        /* Original near/near memory; far_pair never reuses it. */
                        c->bend_extra=(int16_t)(pair ? mx(be,previous) : be);
                    }
                }
                if (!ln && c->b3_votes<2) {c->b3_votes=0; c->near90=0;}
                if (c->wall_locked) c->state = V31_APPROACH;
            }
            if (c->wall_locked) {
                int b3 = (c->b3_votes >= 2);
                int trig = b3 ? TRIG_CLR_B3 : TRIG_CLR_90, v_cur = mx(0, (c->v_l + c->v_r) / 2);
                int adv_lim = advance_mm(c,od_exp,t,now);
                if ((c->b3_votes>=2 || c->near90 || c->bend_extra<150 || c->wall_clear_mm<=460) && now-rx <= 260u && p->clear_mm - adv_lim <= trig + lim(v_cur * V322_LEAD_MS / 1000, 0, 110))
                    start_arc(c, p, od_exp, diff_exp, now);
            }
        } else if (ln && !wl && c->state == V31_APPROACH && (now - c->wall_rx_ms > 260u)) {
            c->state = V31_TRACK; c->wall_locked = 0; c->wall_votes = 0;
        }
    } else if (c->state == V31_ARC_TURN) {
        /* Two displacements: optical displacement is exposure -> exposure;
         * planned physical progress is command -> exposure. Do not confuse them. */
        int s_arc_exp = have_past ? mx(0,mm17(od_exp,c->arc_odo_exp)) : 0;
        int s_exec_at_exp = have_past ? mx(0,mm17(od_exp,c->arc_odo0)) : 0;
        if (wl && have_past && c->arc_wall_valid && p->clear_mm >= 150 && s_exec_at_exp < 580) {
            int dth = p->wall_mrad - c->arc_wall0;
            if (dth >= -80 && dth <= 1350) {
                c->arc_opt_th = (int16_t)dth; c->arc_opt_s = s_arc_exp;
                c->wall_clear_mm = p->clear_mm; c->wall_exp_odo = od_exp; c->wall_exp_diff = diff_exp;
                c->wall_ms = t; c->wall_rx_ms = rx;
            }
        }
        int clean_out = ln && !wl && !(p->flags & (V31_ENTRY | V31_EAVE)) && ab(p->e_mm) < 460 && ab(p->psi_mrad) < 960;
        int exl_single=(p->flags & V31_EXIT_LATE_ONLY) && p->support!=3;
        int candidate=s_exec_at_exp>=200 && clean_out && have_past && !exl_single;
        c->arc_lane_seen=(uint8_t)(candidate && c->last_out_valid && gap>0u && gap<=140u &&
            (p->support & c->obs.support) && ab(p->e_mm-c->obs.e_mm)<=140 &&
            ab(p->psi_mrad-c->obs.psi_mrad)<=260);
        c->last_out_valid=(uint8_t)candidate;
        if (c->arc_lane_seen) {
            int aligned = ab(p->psi_mrad) < 380 && ab(p->e_mm) < 210 &&
                          ((p->flags & V31_EXIT) || p->support == 3);
            if (aligned) {
                c->exit_votes = (uint8_t)mn(2, 1 + (gap <= 140u ? c->exit_votes : 0));
                if (c->exit_votes >= 2 || (p->support == 3 && ab(p->psi_mrad) < 240 && s_exec_at_exp >= 380))
                    finish_arc(c, p, diff_exp, now);
            } else c->exit_votes = 0;
        } else c->exit_votes = 0;
    }

    if (ln) {
        if (is_lane(&c->obs) && c->obs.support==p->support && gap > 0 && gap <= 140u) {
            int rt = lim((p->psi_mrad - c->old_psi) * 1000 / (int)gap, -1800, 1800);
            c->rate_psi = (int16_t)((c->rate_psi + rt) / 2);
        } else c->rate_psi = 0;
        c->old_psi = p->psi_mrad; c->last_lane_psi = p->psi_mrad; c->lane_ms = t;
    }
    c->verified = (uint8_t)((ln && !(c->state==V31_ARC_TURN && p->support!=3 && (p->flags & V31_EXIT_LATE_ONLY))) || ev || (wl && ((c->state == V31_APPROACH && c->wall_locked) || c->state == V31_ARC_TURN)));
    if (c->verified) {c->evidence_ms=t; c->evidence_rx_ms=rx;} /* stored anchor alone is not a fresh measurement */
    c->source = p->source; c->seq = p->seq; c->has_seq = 1; c->rx_ms = rx; c->sample_ms = t; c->obs = *p;
    return 1;
}
int v31_observe(V31Control *c, const V31Obs *p, uint32_t rx) { return v31_observe_slot(c, p, rx, rx); }

static void plan(V31Control *c, uint32_t now, int dt) {
    const V31Obs *p = &c->obs;
    int finish_k = 0;
    int s_spd = (c->v_l + c->v_r) / 2, v = V32_V_MAX, d = 0, brake_both = 0;
    if(V32_PROFILE==2 && c->state!=V31_ARC_TURN) v=v*94/100;
    int b = c->b_est_mm, b_plan = (c->b_cal_cnt == 0) ? mx(b, 220) : b;

    if (c->state == V31_ARC_TURN) {
        int s_arc = mx(0, mm17(c->odo_q17, c->arc_odo0));
        int th_enc = (int)((int64_t)(((int32_t)((uint32_t)c->diff_q16 - (uint32_t)c->arc_diff_exec)) / 65536) * 1000 / b);
        if (now - c->turn_ms >= 1800u || s_arc > 1450 || th_enc > 2600) { enter_wait_lane(c, now); return; }
        int k_max = 1000000 / c->arc_r_mm, lr = c->arc_ramp_mm;
        int k_ref = (s_arc < lr) ? (k_max * s_arc / lr) : k_max, k_cmd = k_ref;
        if (c->arc_lane_seen && is_lane(p) && now - c->lane_ms <= 160u) {
            int L = lim(290 + mx(0, s_spd) / 8, 290, 420);
            int pred=lim((c->v_l-c->v_r)*105/b,-490,490); int eh=p->e_mm-400*pred/1000; int ph=p->psi_mrad-pred;
            int e_ref = (p->e_mm > 80 || p->psi_mrad > 250) ? 0 : V32_E_BIAS;
            int ey = (eh - e_ref) + (L - 400) * ph / 1000;
            k_cmd = lim((int)((int64_t)ey * 2000000 / (L * L)) + ph * 1200 / L, 0, k_max * 20 / 10);
            v = arc_v_limit(b, k_cmd);
            d = (int)((int64_t)v * b * k_cmd / 2000000);
            if (p->e_mm > 220 || p->psi_mrad > 480) {
                v = mn(v, 860); d = lim((int)((int64_t)v * b * k_cmd / 2000000), 0, mx(0, v - INNER_V_MIN));
            }
        } else {
            /* A: encoder yaw residual on execution timebase; the fresh wall
             * range supplies one-sided, near-wall anti-collision assistance.
             * No biased normal can lower commanded curvature in A. */
            int err=ref_theta(s_arc,k_max,lr)-th_enc;
            k_cmd=lim(k_ref+lim(err*3,-600,1400),k_ref*85/100,k_max*16/10);
            if(th_enc >= c->arc_phi_mrad+90) { k_cmd=0; v=500; }
            /* Distinguish encoder fallback from wall assistance. Optics are an
             * independent, bounded yaw measurement, never a b calibration.
             * On losing the wall, carry its recent yaw with wheel increments. */
            if(c->arc_wall_valid && c->arc_opt_s>0 && k_cmd) {
                int age=(int)(now-c->wall_ms);
#if V322_OPTICAL
                if(age<=300 && c->arc_opt_s>80 && c->wall_clear_mm>=150) {
                    int ds=mx(0,c->arc_start_clear_mm-c->wall_clear_mm);
                    int pre=lim(delta_diff(c->arc_diff_exec,c->arc_diff0)*1000/b,-280,280);
                    int carry=lim(delta_diff(c->diff_q16,c->wall_exp_diff)*1000/b,-320,950);
                    int obs=c->arc_opt_th+carry-pre;
                    /* Bias drop slope bounded 0..0.30 mrad/mm; no trusted
                     * absolute wall angle or training on the current bend. */
                    int opt_lo=obs-mn(170,ds*30/100)-25, opt_hi=obs+25;
                    int ideal=ref_theta(s_arc,k_max,lr);
                    int err_o=ideal>opt_hi?ideal-opt_hi:(ideal<opt_lo?ideal-opt_lo:0);
                    int plaus=delta_diff(c->wall_exp_diff,c->arc_diff0)*1000/b;
                    if(ab(c->arc_opt_th-plaus)<=480) {
                      int clr_est=c->wall_clear_mm-advance_mm(c,c->wall_exp_odo,c->wall_ms,now);
                      int reduction=(clr_est>335 && err_o<0 && ideal<opt_lo) ? 32 : 15;
                      k_cmd=lim(k_cmd+lim(8*err_o,-k_ref*reduction/100,k_ref*80/100),k_ref*(100-reduction)/100,k_max*19/10);
                    }
                }
#endif
                if(age<=240 && now-c->wall_rx_ms<=145u){
                    int clr=c->wall_clear_mm-advance_mm(c,c->wall_exp_odo,c->wall_ms,now);
                    int soft_clr=V322_CLEAR + (V333_B3 && c->is_b3 ? 20 : 0);
                    if(clr<soft_clr && th_enc<1250) k_cmd+=lim((soft_clr-clr)*24,0,k_max*90/100);
                }
            }
            if (k_cmd > 0) {
                int k_spd = (k_cmd > k_max * 13 / 10) ? k_cmd : mn(k_cmd, k_max);
                v = arc_v_limit(b_plan, k_spd);
                if (!c->is_b3 && s_arc < 350) v = mn(v, V322_ARC_CAP);
                d = (int)((int64_t)v * b * k_cmd / 2000000);
                if (v - d < INNER_V_MIN) d = mx(0, v - INNER_V_MIN);
            }
        }
        /* Same B3 envelope on both yaw guidance branches. Keep curvature
         * when lowering speed; a positive target is not a PWM floor. */
        if (c->is_b3 && s_arc < 450 && v > V323_ARC_CAP_B3) {
            v = V323_ARC_CAP_B3;
            d = lim((int)((int64_t)v * b * k_cmd / 2000000), 0, v - INNER_V_MIN);
        }
        /* B3 only. When overspeed exhausts common-mode braking authority,
         * allocate remaining positive wheel budget to yaw, not equal braking.
         * Saturate differentially, without increasing the center command. */
        if (c->is_b3 && s_arc < 450 && !c->arc_lane_seen && th_enc < c->arc_phi_mrad) {
            int headroom = mx(0, s_spd - 900);
            d = mn(v - INNER_V_MIN, d + headroom * 3);
        }
    } else if (c->state == V31_TRACK || c->state == V31_APPROACH) {
        /* Unidentified wheelbase is not a measurement. Before the first qualified
         * identification run at the configured straight floor, then release the
         * original measured-wheelbase speed schedule without a timer. */
        v=mn(v,c->b_cal_cnt ? lim(V32_V_MAX-mx(0,b-225)*3,STRAIGHT_FLOOR,V32_V_MAX) : STRAIGHT_FLOOR);
        if (c->leg_valid) {
            int s_leg = mx(0, mm17(c->odo_q17, c->leg_odo0));
            int d_rem_lo = (int)LEG_LEN_MM[c->leg_idx] - (s_leg + c->leg_err_mm + s_leg / 40);
            int next_b3 = (c->leg_idx == 1), tan_next = next_b3 ? TRIG_CLR_B3 : TRIG_CLR_90;
            int v_arc_est = arc_v_limit(b_plan, 1000000 / (next_b3 ? ARC_R_B3 : ARC_R_90));
#if V333_B1 == 2
            /* Alternative, mutually exclusive first-leg speed ceiling. */
            if (!c->leg_idx && !c->arc_completed && !c->odo_finish_invalid &&
                !c->finish_latched && !c->finish_source && s_leg >= 1300) {
                v = mn(v, 1000);
                if (s_spd > v + 65) brake_both = 1;
            }
#endif
            if (d_rem_lo < tan_next + 260) {
                int v_odo = isqrt_u((uint32_t)((int64_t)v_arc_est * v_arc_est + 2LL * V32_A_BRAKE * mx(0, d_rem_lo - tan_next)));
                v = mn(v, mx(v_arc_est + 90, v_odo));
            }
            /* B1 execution anchor scales the pre-brake distance after B1 exit.
             * A speed ceiling only: no invented steering, wall or recovery vote. */
            if (c->leg_idx == 2 && c->arc_completed == 2 && s_leg >= lim(3 * mm17(c->arc_odo0, 0) / 5 - 690, 1850, 3000)) {
                v = mn(v, 975);
                if (s_spd > v + 65) brake_both = 1;
            }
            if (next_b3 && c->arc_completed == 1 &&
                s_leg >= lim(2 * mm17(c->arc_odo0, 0) - 1700, 1900, LEG_LEN_MM[1] - 355)) {
                v = mn(v, 840);
                if (s_spd > v + 65) brake_both = 1;
            }
        }
        if (c->wall_votes && now-c->wall_rx_ms <= (c->wall_locked ? 260u : 180u) && !is_eave(p) && c->wall_clear_mm>=100 && c->wall_clear_mm<=930 && c->lane_ms && now-c->lane_ms<=280u) {
            int room=mx(0,c->wall_clear_mm-mm17(c->odo_q17,c->wall_exp_odo)-520);
            int vpre=mn(805,isqrt_u((uint32_t)(750*750+2LL*V32_A_BRAKE*room)));v=mn(v,vpre);
            /* One strong paired lane/wall can lower speed only. The
             * identity latch is usable only on this live wall, not after
             * exit: b3_votes can outlive both wall_votes and wall_locked. */
            int sharp = (c->wall_locked && c->b3_votes >= 2) ||
                (is_lane(p) && is_wall(p) && p->clear_mm <= 850 &&
                 -p->wall_mrad - p->psi_mrad >= B3_FAR_MRAD);
            if (sharp) v = mn(v, V323_ARC_CAP_B3);
            if (s_spd>v+65) brake_both=1;
        }
        if (c->state == V31_APPROACH && c->wall_locked) {
            int b3 = (c->b3_votes >= 2);
            int trig = b3 ? TRIG_CLR_B3 : TRIG_CLR_90;
            int v_arc_est = arc_v_limit(b_plan, 1000000 / (b3 ? ARC_R_B3 : ARC_R_90));
            uint32_t since=now-c->wall_rx_ms;
            int adv_lim = advance_mm(c,c->wall_exp_odo,c->wall_ms,now);
            int est_clr = c->wall_clear_mm - adv_lim, lead = lim(mx(0, s_spd) * V322_LEAD_MS / 1000, 0, 110);
            if ((c->b3_votes>=2 || c->near90 || c->bend_extra<150 || c->wall_clear_mm<=460) && since<=260u && now-c->rx_ms<380u && est_clr <= trig + lead) {
                start_arc(c, NULL, c->wall_exp_odo, c->wall_exp_diff, now); plan(c, now, dt); return;
            }
            int room = est_clr - (trig + lead) - mx(0, s_spd) * 18 / 1000;
            v = mn(v, room > 0 ? isqrt_u((uint32_t)((int64_t)v_arc_est * v_arc_est + 2LL * V32_A_BRAKE * room)) : v_arc_est);
            if (s_spd > v + 60) brake_both = 1;
        }
        if (is_lane(p) || is_eave(p)) {
            if (terminal_segment(c, mm17(c->odo_q17,c->arc_odo0))) v=mn(v,1060);
            int b_track=mn(b,240);
            int e_bias = V32_E_BIAS;
#if V332_MODE
            int rw = 0;
#endif
            if (c->leg_valid && !c->odo_finish_invalid && c->arc_completed < 3 && !c->finish_latched && !c->finish_source) {
                e_bias = -18 * lim(p->psi_mrad, 0, 300) / 300;
#if V332_MODE
                /* Only a fresh dual straight after B1. Fade at both ends and
                 * require left error at both rear axle and preview point. */
                if (c->state == V31_TRACK && c->arc_completed == 1 && c->leg_idx == 1 &&
                    !c->wall_votes && !c->wall_locked && is_lane(p) && p->flags == 17 &&
                    p->support == 3 && p->quality >= 75 && ab(p->psi_mrad) <= 120 &&
                    now - c->sample_ms <= 150u && now - c->rx_ms <= 85u) {
                    int s = mm17(c->odo_q17, c->leg_odo0);
                    int w = lim(mn(s - 650, 1550 - s), 0, 200);
                    int left = mn(p->e_mm, p->e_mm - p->psi_mrad * 400 / 1000);
                    rw = w * lim(left - 25, 0, 20);
                }
#if V332_MODE == 1
                e_bias -= (V332_MM * rw + 2000) / 4000;
#endif
#endif
            }
            if(c->wall_votes && now-c->wall_rx_ms<=180u && !is_eave(p)) e_bias=mn(e_bias,12);
            if(p->psi_mrad>120) e_bias=mn(e_bias,lim(15-(p->psi_mrad-120)/12,0,15));
            if(ab(p->psi_mrad)>320) v=mn(v,1000);
            int hpred=lim((int)(c->v_l-c->v_r)*98/mx(b,120),-330,330);
            int psi=lim(p->psi_mrad-hpred,-1300,1300);
            int e=p->e_mm - hpred*400/1000 + (mx(0,s_spd)*65/1000)*p->psi_mrad/1000;
            if(c->arc_completed && now-c->turn_ms<1250u) v=mn(v,1170);
            int L_base = lim(315 + mx(0, s_spd) / 7, 315, 480);
            int L = lim(L_base - mx(0, ab(e - e_bias) - 55) - mx(0, ab(psi) - 220) / 4, 275, 480);
            int ey = (e - e_bias) + (L - 400) * psi / 1000;
            int k_tot = lim((int)((int64_t)ey * 2000000 / (L * L)) + psi * 1080 / L + c->rate_psi * 200 / L, -4400, 4400);
#if V332_MODE == 2
            if (rw) {
                int floor_k = lim((psi + V332_MM) * 12, 0, 1000);
                int add = lim(floor_k - mx(k_tot, 0), 0, 600);
                k_tot += (add * rw + 2000) / 4000;
            }
#endif
            int v_cap = (ab(k_tot) > 650) ? (int)((int64_t)(V32_V_MAX - 30) * 2000000 / (2000000 + (int64_t)b * ab(k_tot))) : V32_V_MAX;
            if (ab(k_tot) > 1550) v_cap = mn(v_cap, isqrt_u((uint32_t)((int64_t)V32_A_LAT * 1000000 / ab(k_tot))));
            v = mn(v, mx(420, v_cap));
            if (c->finish_latched) finish_k = k_tot;
            else d = lim((int)((int64_t)v * b_track * k_tot / 2000000), -660, 660);
        } else if (c->state==V31_TRACK && !c->verified && now-c->evidence_ms>=100u && now-c->evidence_rx_ms>=100u) {
             /* When sight is gone, arrest wheel-rate mismatch before simultaneous H/H.
              * No yaw setpoint or geometric authority is invented by wheel feedback. */
             int lo=mx(0,mn(c->v_l,c->v_r)); c->guide_v=c->straight_v=(int16_t)lo; c->guide_diff=0;
             c->target_l=(int16_t)(c->v_r-c->v_l>12?lo:0); c->target_r=(int16_t)(c->v_l-c->v_r>12?lo:0); return;
         } else d = c->guide_diff;
        if (!c->verified || now - c->rx_ms > 100u) v = mn(v, mx(0, c->straight_v - dt * 2));
        if (now - c->restart_ms < 160u) v = mn(v, 580);
    } else { hold_zero(c); return; }

    if (c->finish_latched) {
        /* Re-plan only automatic runout. Fixed distance limit below always
         * preempts planning; external stops never wait for this ramp. */
        int rem = lim(FINISH_TRAVEL_MM - c->finish_travel_mm, 0, FINISH_TRAVEL_MM);
        int cap = 380 + 220 * mx(0, rem - 180) / (FINISH_TRAVEL_MM - 180);
        v = mn(v, cap);
        if (c->state != V31_ARC_TURN) {
            if (is_lane(p) || is_eave(p))
                d = lim((int)((int64_t)v * mn(b,240) * finish_k / 2000000), -660, 660);
            else d = 0;
            d = d * lim(rem - 60, 0, 120) / 120;
        }
    }
    c->guide_v = (int16_t)v; c->guide_diff = (int16_t)d;
    if (brake_both && c->state != V31_ARC_TURN) { c->straight_v = (int16_t)mn(c->straight_v, v); c->target_l = c->target_r = 0; return; }
    c->straight_v = (int16_t)(c->straight_v + lim(v - c->straight_v, -dt * (c->state == V31_ARC_TURN ? 20 : 16), dt * (c->state == V31_ARC_TURN ? 14 : 12)));
    int vc = c->straight_v;
    if (vc + ab(d) > V32_V_MAX) vc = mx(INNER_V_MIN, V32_V_MAX - ab(d));
    c->target_l = (int16_t)lim(vc + d, (c->state==V31_ARC_TURN ? INNER_V_MIN : 0), V32_V_MAX + 60);
    c->target_r = (int16_t)lim(vc - d, (c->state==V31_ARC_TURN ? INNER_V_MIN : 0), V32_V_MAX + 60);
}

static int wheel_pi(V31Control *c, int i, int target, int v, int cnt, int dt) {
    int prev = i ? c->pwm_r : c->pwm_l;
    if (target < 5) { if (ab(v) <= 60) c->launched[i] = c->pulse_n[i] = 0; c->stall_ms[i] = c->reverse_ticks[i] = 0; c->integral[i] = 0; return 0; }
    if (cnt > 0) c->reverse_ticks[i] = 0;
    if (cnt < 0 && prev > 120) c->reverse_ticks[i] = (uint16_t)mn(255, c->reverse_ticks[i] - cnt);
    if (c->reverse_ticks[i] >= 5) { fatal(c, V31_REVERSE); return 0; }
    int held = c->launched[i] && prev == 0;
    if (held) { c->stall_ms[i] = 0; if (v < 150) c->fast_loss[i] = 0; }
    else c->stall_ms[i] = (uint16_t)mn(1000, (int)c->stall_ms[i] + dt);
    if (cnt > 0) {
        c->pulse_n[i] = (uint8_t)mn(4, c->pulse_n[i] + cnt);
        if (c->pulse_n[i] >= 4) c->launched[i] = 1;
        if (c->launched[i]) { c->stall_ms[i] = 0; c->fast_loss[i] = (uint8_t)(v >= 150); }
    }
    if (c->stall_ms[i] >= (c->launched[i] ? (c->fast_loss[i] ? 25 : 55) : 185)) { fatal(c, V31_STALL); return 0; }
    /* Outer short brake only for measured overspeed with a moving inner wheel. */
    int outer_ok = c->is_b3 ? (v > target + 65 && c->v_r > 150) :
                             (v > target + 110 && c->v_r > 180 && target >= 450);
    if (((c->state != V31_ARC_TURN) || (i == 1) || outer_ok) && c->launched[i] && v > target + (c->state == V31_ARC_TURN ? 40 : 65)) {
        c->integral[i] = mn(c->integral[i], 0); return 0;
    }
    int ff_vmax = i ? V32_FF_VMAX * 1037 / 1000 : V32_FF_VMAX;
    int err = target - v, ff = 125 + target * (1000 - 125) / ff_vmax;
    int raw = ff + err * 3 / 5 + c->integral[i] / 1024, suspect = c->launched[i] && c->stall_ms[i] >= 12;
    if (c->launched[i] && !held && !suspect && ((raw < V32_PWM_MAX && err > 0) || (raw > 0 && err < 0)))
        c->integral[i] = lim(c->integral[i] + err * dt, -220 * 1024, 220 * 1024);
    /* A saturated PI must not silently short-brake the outer wheel outside its brake envelope. */
    int outer_floor=(c->state==V31_ARC_TURN && i==0 && !outer_ok);
    raw = lim(raw, outer_floor, V32_PWM_MAX);
    if (!c->launched[i]) { raw = mn(raw, 360); if (c->stall_ms[i] >= 55) raw = mx(raw, 265); }
    return suspect ? mn(raw, prev) : raw;
}

void v31_tick(V31Control *c, uint32_t now, uint16_t cl, uint16_t cr) {
    uint32_t dt = now - c->clock_ms; if (!dt) return;
    c->clock_ms = now;
    int n[2] = { -d16(cl, c->counter[0]), d16(cr, c->counter[1]) };
    c->counter[0] = cl; c->counter[1] = cr;
    if (dt > 20u || ab(n[0]) > 35 * (int)dt || ab(n[1]) > 35 * (int)dt) {
        if (c->state >= V31_ARMING) fatal(c, dt > 20u ? V31_CLOCK : V31_ENCODER);
        return;
    }
    int32_t dq = n[0] * 9621 + n[1] * 9445;
    c->odo_q17 += (uint32_t)dq; c->diff_q16 = (int32_t)((uint32_t)c->diff_q16 + (uint32_t)(n[0]*9621-n[1]*9445));
    int sp[2], hs = 0; c->hist_dt[c->index] = (uint16_t)dt;
    for (int k = 0; k < 4; k++) hs += c->hist_dt[k];
    for (int i = 0; i < 2; i++) {
        c->hist[i][c->index] = (int16_t)n[i]; int sum = 0;
        for (int k = 0; k < 4; k++) sum += c->hist[i][k];
        sp[i] = (sum * (i ? 9445 : 9621) / 8 * 125) / (1024 * hs);
        if (c->state == V31_ARC_TURN) c->turn_ticks[i] += n[i];
    }
    c->index = (uint8_t)((c->index + 1u) % 4u); c->v_l = (int16_t)sp[0]; c->v_r = (int16_t)sp[1];
    c->ht[c->hidx] = now; c->ho[c->hidx] = c->odo_q17; c->hd[c->hidx] = c->diff_q16;
    c->hidx = (uint8_t)((c->hidx + 1u) % 48u); if (c->hn < 48) c->hn++;

    if (c->state < V31_ARMING) return;
    if (now - c->rx_ms >= 380u) { fatal(c, V31_LOSS); return; } /* Hard fault ONLY on UART dead-link, including ARMING. */
    if (expired(c,now)) { fatal(c,V331_EXPIRED); return; }
    if (c->state == V31_ARMING) return;
    if (c->state != V31_WAIT_LANE && dq > 0) {
        const uint32_t cap = 15500u*131072u;
        if (c->forward_q17 >= cap-(uint32_t)dq) {
            c->forward_q17 = cap; fatal(c,V331_DISTANCE); return;
        }
        c->forward_q17 += (uint32_t)dq;
    }
    if (c->finish_source && !c->finish_latched &&
        !terminal_segment(c, mm17(c->odo_q17, c->arc_odo0))) c->finish_source = 0;
    if ((c->state == V31_TRACK || c->state == V31_APPROACH || c->state == V31_ARC_TURN) && now - c->evidence_ms >= 380u) enter_wait_lane(c, now);
    if (c->state == V31_STOPPED) return;
    if (c->state == V31_WAIT_LANE) {
        if (ab(sp[0]) <= 40 && ab(sp[1]) <= 40 && c->wait_abs_q17 < 100 * 131072)
            c->wait_abs_q17 += (uint32_t)(ab(n[0] * 9621) + ab(n[1] * 9445));
        if (c->wait_abs_q17 >= 35 * 131072) { c->wait_block = 1; fatal(c,V331_EXPIRED); return; }
        /* Consecutive encoder intervals, not merely net zero displacement.
         * No pre-WAIT H/H time, stale launch credit or single-wheel reset. */
        if (c->wait_zero_ack && !n[0] && !n[1] && ab(sp[0]) <= 40 && ab(sp[1]) <= 40) {
            /* Saturation still covers every accepted exposure (<180 ms). */
            c->wait_still_ms = (uint8_t)mn(255, c->wait_still_ms + (int)dt);
            if (c->wait_still_ms >= 20) {
                for (int i = 0; i < 2; i++) {
                    c->launched[i] = c->pulse_n[i] = c->fast_loss[i] = 0;
                    c->stall_ms[i] = c->reverse_ticks[i] = 0;
                }
            }
        } else c->wait_still_ms = c->lane_votes = 0;
        if (c->lane_votes != 2 || c->wait_still_ms < 20) { hold_zero(c); return; }
        c->odo_finish_invalid = 1; c->leg_valid = 0;
        c->state = V31_TRACK; c->restart_ms = now; c->verified = 1;
        c->evidence_ms = c->sample_ms; c->rate_psi = 0;
    }
    if (c->finish_latched) {
        c->finish_q17 = mx(-131072000, c->finish_q17 + dq); c->finish_travel_mm = c->finish_q17 / 131072;
        if (c->finish_q17 >= FINISH_TRAVEL_MM * 131072) { fatal(c, V31_FINISH_STOP); return; }
    }
    plan(c, now, (int)dt);
    if (c->state < V31_TRACK || c->state == V31_WAIT_LANE) return;
    int pl = wheel_pi(c, 0, c->target_l, sp[0], n[0], (int)dt); if (c->state < V31_TRACK) return;
    int pr = wheel_pi(c, 1, c->target_r, sp[1], n[1], (int)dt); if (c->state < V31_TRACK) return;
    c->pwm_l = (int16_t)pl; c->pwm_r = (int16_t)pr;
}
void v31_output(const V31Control *c, V31Out *o) {
    o->pwm_l = c->pwm_l; o->pwm_r = c->pwm_r; o->v_l = c->v_l; o->v_r = c->v_r;
    o->target_l = c->target_l; o->target_r = c->target_r; o->state = c->state; o->reason = c->reason;
}