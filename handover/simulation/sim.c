/* Host simulation: the real line_follow.c (included below) driven by a
 * kinematic robot on a drawn track.  Motion and vehicle logic are a faithful
 * re-implementation of the relevant parts of motion.c and vehicle.c.
 * Variant flags: OLD_LINE (team-branch offset logic), JUNCTION_STRAIGHT,
 * SWEEP_SIDE.  Gains and LINE_LOST_MS come from the robot_cfg.h on the path.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "line_follow.c"

/* ---------------- stubs for the line task's dependencies -------------- */
static uint32_t g_now_us;
static uint32_t g_raw;
static bool     g_left;
static uint32_t g_events;
static uint32_t g_word;
uint32_t board_hw_time_us(void) { return g_now_us; }
void ir_hw_init(void) {}
uint32_t ir_hw_read_centre(void) { return g_raw; }
bool ir_hw_is_left_black(void) { return g_left; }
void robot_ipc_flag_set(robot_ipc_flag_t f, uint32_t b) { (void) f; g_events |= b; }
void robot_ipc_raise_fault(uint32_t b) { (void) b; }
int32_t robot_ipc_start_task(robot_ipc_task_fn_t p, int32_t pr, uint64_t * s, uint32_t n)
{ (void) p; (void) pr; (void) s; (void) n; return 1; }
bool period_tick_register(int32_t h, uint32_t d) { (void) h; (void) d; return true; }
uint32_t period_tick_wait(void) { return 0u; }
void sys_status_write(sys_status_word_t w, uint32_t v) { if (SYS_STATUS_LINE == w) g_word = v; }
uint32_t sys_status_read(sys_status_word_t w) { (void) w; return g_word; }
void telemetry_post_event(telemetry_evt_t t, uint32_t d) { (void) t; (void) d; }

/* ---------------- world ------------------------------------------------ */
#define MAXP 4000
static double px[MAXP], py[MAXP], ps[MAXP];
static int    np;
static double arc_end_s, total_s;
static double LINE_HALF = 9.0, SPOT_R = 5.0, D_AHEAD = 60.0, S_LEFT = 25.0;
static const double TRACK = 120.0;

static void add_pt(double x, double y)
{
    if (np > 0) ps[np] = ps[np - 1] + hypot(x - px[np - 1], y - py[np - 1]);
    else ps[np] = 0.0;
    px[np] = x; py[np] = y; np++;
}

static void build_track(double radius, double angle_deg, int dir)
{
    np = 0;
    for (double x = -500.0; x <= 0.0; x += 5.0) add_pt(x, 0.0);
    double cy = dir * radius;            /* centre to the left (+) or right */
    double a  = angle_deg * M_PI / 180.0;
    int    n  = (int) (radius * a / 3.0) + 2;
    for (int i = 1; i <= n; i++)
    {
        double t = a * i / n;
        add_pt(radius * sin(t), cy - dir * radius * cos(t));
    }
    arc_end_s = ps[np - 1];
    double hx = cos(a), hy = dir * sin(a);
    double x0 = px[np - 1], y0 = py[np - 1];
    for (double d = 5.0; d <= 700.0; d += 5.0) add_pt(x0 + hx * d, y0 + hy * d);
    total_s = ps[np - 1];
}

static double nearest(double x, double y, double * p_s, double * p_th)
{
    double best = 1e18, bs = 0, bth = 0;
    for (int i = 0; i + 1 < np; i++)
    {
        double ax = px[i], ay = py[i], bx = px[i + 1], by = py[i + 1];
        double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        double t = ((x - ax) * dx + (y - ay) * dy) / l2;
        if (t < 0) t = 0; if (t > 1) t = 1;
        double qx = ax + t * dx - x, qy = ay + t * dy - y, d2 = qx * qx + qy * qy;
        if (d2 < best) { best = d2; bs = ps[i] + t * sqrt(l2); bth = atan2(dy, dx); }
    }
    if (p_s) *p_s = bs;
    if (p_th) *p_th = bth;
    return sqrt(best);
}

static int g_branch; static double g_arm_r = 150; /* 0 none, 1 right-only, 2 left-only, 3 cross, 4 T-right-turn-style branch at 45 deg right */
static double branch_dist(double x, double y)
{
    double best = 1e9;
    if (g_branch == 1 || g_branch == 3) { if (y <= 0 && y >= -300) best = fmin(best, fabs(x)); }
    if (g_branch == 2 || g_branch == 3) { if (y >= 0 && y <= 300) best = fmin(best, fabs(x)); }
    if (g_branch == 4) { /* 45 degree branch to the right from (0,0) */
        double t = (x * 0.7071 - y * 0.7071); if (t >= 0 && t <= 400) best = fmin(best, fabs(x * 0.7071 + y * 0.7071)); }
    if (g_branch == 5) { /* left arm of a loop fork: arc from (0,0) turning left, radius g_arm_r */
        double cx = 0, cy = g_arm_r, dx = x - cx, dy = y - cy;
        double ang = atan2(dx, -dy); /* 0 at the fork point, positive towards the left arm */
        if (ang >= 0 && ang <= 2.0) best = fmin(best, fabs(hypot(dx, dy) - g_arm_r)); }
    return best;
}

static double coverage(double d)
{
    double lo = d - SPOT_R, hi = d + SPOT_R;
    double a = (lo > -LINE_HALF) ? lo : -LINE_HALF;
    double b = (hi < LINE_HALF) ? hi : LINE_HALF;
    return (b > a) ? (b - a) / (2.0 * SPOT_R) : 0.0;
}

/* ---------------- robot, motion, vehicle -------------------------------- */
static double rx, ry, rth, vl, vr;
enum { M_IDLE, M_FOLLOW, M_TURN, M_MOVE };
enum { V_FOLLOW, V_REACQ, V_JUNC, V_STOP };
static int    mmode, vstate;
static int    base_speed, prev_off;
static double goal, done;     /* turn degrees or move mm */
static int    turn_sign;
static uint32_t follow_t0;
static int    steps[5], nsteps, istep;
static int    n_lost, n_junc, n_wrong;

static void motion_follow(int speed) { mmode = M_FOLLOW; base_speed = speed; prev_off = 0; }
static void motion_turn(int deg) { mmode = M_TURN; goal = fabs((double) deg); done = 0; turn_sign = (deg > 0) ? 1 : -1; }
static void motion_move(int mm) { mmode = M_MOVE; goal = mm; done = 0; }

static void follow(void)
{
    line_follow_clear_junction();
    vstate = V_FOLLOW;
    follow_t0 = g_now_us;
    motion_follow((int) SPEED_SLOW_MM_S);
}

static void begin_reacquire(void)
{
    int side = 1;
#ifdef SWEEP_SIDE
    side = (line_follow_offset(line_follow_read()) > 0) ? -1 : 1;
#endif
    int u = 30;
    steps[0] = side * u; steps[1] = -side * 2 * u; steps[2] = side * 3 * u;
    steps[3] = -side * 4 * u; steps[4] = side * 2 * u;
    nsteps = 5; istep = 0;
    vstate = V_REACQ;
    motion_turn(steps[0]);
}

static void vehicle_step(bool b_move_done)
{
    uint32_t ev = g_events; g_events = 0;
    switch (vstate)
    {
    case V_FOLLOW:
        if ((g_now_us - follow_t0) > 600000u && base_speed != (int) SPEED_FOLLOW_MM_S)
            base_speed = (int) SPEED_FOLLOW_MM_S;
        if (ev & ROBOT_EVT_JUNCTION)
        {
            n_junc++;
#ifdef JUNCTION_STRAIGHT
            vstate = V_JUNC; motion_move(100);
#else
            line_follow_clear_junction();
#endif
        }
        else if (ev & ROBOT_EVT_LINE_LOST) { n_lost++; begin_reacquire(); }
        break;
    case V_REACQ:
        if (ev & ROBOT_EVT_LINE_FOUND) follow();
        else if (b_move_done)
        {
            if (++istep < nsteps) motion_turn(steps[istep]);
            else { vstate = V_STOP; mmode = M_IDLE; }
        }
        break;
    case V_JUNC:
        if (b_move_done) follow();
        break;
    default: break;
    }
}

static void motion_step(double * p_tl, double * p_tr)
{
    double tl = 0, tr = 0;
    if (mmode == M_FOLLOW)
    {
        int32_t off = (int32_t) STEER_DIRECTION * line_follow_offset(line_follow_read());
        int32_t raw = ((STEER_KP_MILLI * off) + (STEER_KD_MILLI * (off - prev_off))) / 1000;
        int32_t steer = fix_math_clamp(raw, -base_speed, base_speed);
        tl = base_speed + steer; tr = base_speed - steer; prev_off = off;
    }
    else if (mmode == M_TURN) { tl = -turn_sign * (double) SPEED_TURN_MM_S; tr = -tl; }
    else if (mmode == M_MOVE) { tl = tr = (double) SPEED_SLOW_MM_S; }
    *p_tl = tl; *p_tr = tr;
}

static void line_step(void)
{
    uint32_t raw = g_raw;
    bool     b_left = g_left;
    int32_t  norm = normalise((int32_t) raw);
    int32_t  offset;
#ifdef OLD_LINE
    offset = norm - NORM_HALF;
    if (b_left && (norm < NORM_WHITE)) offset = -LINE_OFFSET_LIMIT;
#else
    offset = shape_offset(norm - NORM_HALF, norm, b_left);
#endif
    update_events(norm, b_left);
    publish(offset, raw, b_left);
}

/* Returns outcome code: 0 ok, 1 ok after sweep, 2 safe stop, 3 lost/off. */
static int run(double radius, double angle, int dir, unsigned seed, int verbose)
{
    srand(seed);
    build_track(radius, angle, dir);
    memset(&g_ctx, 0, sizeof g_ctx);
    (void) line_follow_start();
    g_ctx.white_raw = 250; g_ctx.black_raw = 3600;
    g_events = 0; g_now_us = 0;
    rx = -450.0; ry = -LINE_HALF; rth = 0.0; vl = vr = 0.0;
    n_lost = n_junc = n_wrong = 0;
    follow();
    double max_s = 0, final_d = 1e9;
    int T = (int) ((total_s / 100.0 + 15.0) * 100.0);  /* 10 ms periods */
    for (int k = 0; k < T && vstate != V_STOP; k++)
    {
        double cxs = rx + D_AHEAD * cos(rth), cys = ry + D_AHEAD * sin(rth);
        double lxs = cxs - S_LEFT * sin(rth), lys = cys + S_LEFT * cos(rth);
        double dc = fmin(nearest(cxs, cys, NULL, NULL), branch_dist(cxs, cys));
        double dl = fmin(nearest(lxs, lys, NULL, NULL), branch_dist(lxs, lys));
        double f  = coverage(dc);
        int noise = (rand() % 81) - 40;
        g_raw  = (uint32_t) (250 + f * 3350 + noise);
        g_left = coverage(dl) > 0.5;
        line_step();
        bool b_done = false;
        if ((mmode == M_TURN || mmode == M_MOVE) && done >= goal) { b_done = true; mmode = M_IDLE; }
        vehicle_step(b_done);
        double tl, tr;
        motion_step(&tl, &tr);
        for (int j = 0; j < 10; j++)   /* 1 ms integration */
        {
            vl += (tl - vl) * 0.001 / 0.08; vr += (tr - vr) * 0.001 / 0.08;
            if (vl > 220) vl = 220; if (vl < -220) vl = -220;
            if (vr > 220) vr = 220; if (vr < -220) vr = -220;
            double v = (vl + vr) / 2.0, w = (vr - vl) / TRACK;
            rx += v * cos(rth) * 0.001; ry += v * sin(rth) * 0.001; rth += w * 0.001;
            if (mmode == M_TURN) done += fabs(w) * 0.001 * 180.0 / M_PI;
            if (mmode == M_MOVE) done += fabs(v) * 0.001;
        }
        g_now_us += 10000u;
        double s, th;
        double d = nearest(rx, ry, &s, &th);
        if (s > max_s) max_s = s;
        final_d = d;
        if (verbose && (k % 10 == 0))
            printf("t=%5.2f s=%6.0f d=%5.1f st=%d m=%d off=%5d norm_raw=%4u L=%d vl=%4.0f vr=%4.0f\n",
                   k / 100.0, s, d, vstate, mmode, (int) line_follow_offset(line_follow_read()), g_raw, g_left, vl, vr);
        if (max_s > arc_end_s + 400.0) break;
    }
    if (vstate == V_STOP) return 2;
    if (max_s > arc_end_s + 400.0 && final_d < 40.0) return n_lost ? 1 : 0;
    return 3;
}

int main(int argc, char ** argv)
{
    if (argc > 1 && argv[1][0] == 'F')   /* loop fork: right arm is the main track */
    {
        g_branch = 5;
        double Rs2[] = { 200, 150, 120, 100 };
        for (int r = 0; r < 4; r++)
        {
            g_arm_r = Rs2[r];
            printf("fork radius %3.0f:", Rs2[r]);
            for (int di = 0; di < 3; di++) for (int si = 0; si < 3; si++)
            {
                double Ds2[] = { 40, 60, 80 }, Ss2[] = { 15, 25, 35 };
                D_AHEAD = Ds2[di]; S_LEFT = Ss2[si];
                char c[4] = { 0 };
                for (unsigned seed = 1; seed <= 3; seed++) c[seed - 1] = "o~SX"[run(Rs2[r], 180, -1, seed, 0)];
                printf(" %s", c);
            }
            printf("\n");
        }
        return 0;
    }
    if (argc > 1 && argv[1][0] == 'J')   /* junction tests on a straight */
    {
        const char * names[] = { "", "right-only branch", "left-only branch", "cross junction", "45-deg right branch" };
        for (g_branch = 1; g_branch <= 4; g_branch++)
        {
            printf("%-20s", names[g_branch]);
            for (int di = 0; di < 3; di++) for (int si = 0; si < 3; si++)
            {
                double Ds2[] = { 40, 60, 80 }, Ss2[] = { 15, 25, 35 };
                D_AHEAD = Ds2[di]; S_LEFT = Ss2[si];
                char c[4] = { 0 };
                for (unsigned seed = 1; seed <= 3; seed++) c[seed - 1] = "o~SX"[run(1e6, 0.0001, -1, seed, 0)];
                printf(" %s", c);
            }
            printf("\n");
        }
        return 0;
    }
    if (argc > 7) g_branch = atoi(argv[7]);
    if (argc > 1)   /* single verbose run: R angle dir D S seed */
    {
        D_AHEAD = atof(argv[4]); S_LEFT = atof(argv[5]);
        int r = run(atof(argv[1]), atof(argv[2]), atoi(argv[3]), (unsigned) atoi(argv[6]), 1);
        printf("outcome %d lost %d junc %d\n", r, n_lost, n_junc);
        return 0;
    }
    double Ds[] = { 40, 60, 80 }, Ss[] = { 15, 25, 35 };
    double Rs[] = { 500, 300, 200, 150, 120, 100, 80, 60 };
    const char * sym = "o~SX";
    printf("kp=%d kd=%d lost_ms=%u   o=ok ~=ok after sweep S=safe stop X=off line\n",
           (int) STEER_KP_MILLI, (int) STEER_KD_MILLI, (unsigned) LINE_LOST_MS);
    for (int dir = -1; dir <= 1; dir += 2)
    {
        printf("%s 180-degree turn, radius:", dir < 0 ? "RIGHT" : "LEFT ");
        for (int r = 0; r < 8; r++) printf(" %4.0f", Rs[r]);
        printf("\n");
        for (int di = 0; di < 3; di++) for (int si = 0; si < 3; si++)
        {
            D_AHEAD = Ds[di]; S_LEFT = Ss[si];
            printf("  D=%2.0f S=%2.0f                ", D_AHEAD, S_LEFT);
            for (int r = 0; r < 8; r++)
            {
                char c[4] = { 0 };
                for (unsigned seed = 1; seed <= 3; seed++) c[seed - 1] = sym[run(Rs[r], 180, dir, seed, 0)];
                printf(" %s ", c);
            }
            printf("\n");
        }
    }
    return 0;
}
