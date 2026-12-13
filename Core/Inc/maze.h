/* Continuous OGM navigation and LiDAR collision-gate adapter. */

#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>

#include "pose.h"
#include "path.h"
#include "path_smooth.h"
#include "ogm.h"
#include "lidar_guard.h"

#define MAZE_FIELD_MAX_CELLS   32U
#define MAZE_FIELD_MIN_MM     300U
#define MAZE_FIELD_MAX_MM    1000U

typedef enum
{
  MAZE_NORTH = 0,
  MAZE_EAST,
  MAZE_SOUTH,
  MAZE_WEST
} maze_heading_t;

typedef struct
{
  uint16_t col;
  uint16_t row;
} maze_cell_t;

typedef struct
{
  uint16_t cols;
  uint16_t rows;
  uint16_t cell_mm;
  maze_cell_t start;
  maze_cell_t goal;
  uint8_t initial_heading;
} maze_field_t;

typedef enum
{
  MAZE_FIELD_OK = 0,
  MAZE_FIELD_NULL,
  MAZE_FIELD_SIZE,
  MAZE_FIELD_CELL_SIZE,
  MAZE_FIELD_CELL,
  MAZE_FIELD_HEADING
} maze_field_result_t;

/* ========================================================================== */
/* 2. Chassis geometry and tolerances                                         */
/* ========================================================================== */
/* Confirmed on the real chassis: round body, radius 100 mm, body centre 45 mm
 * in front of the axle midpoint (= the LiDAR origin = the pose reference). */
#define MAZE_BODY_RADIUS_MM      100.0f
#define MAZE_CENTER_FORWARD_MM    45.0f

/* Cell centre tolerance. Same 30 mm the
 * controller uses for a waypoint, so "arrived" means the same thing in both
 * layers instead of two tolerances that disagree. */
#define MAZE_CENTER_TOL_MM        PATH_ARRIVE_MM
/* "Stopped": below this the car has finished braking.  The PID task stops the
 * motor on the final waypoint, so this is a coast-down test, not a control
 * target. */
#define MAZE_STOPPED_MM_S          5.0f
#define MAZE_STOPPED_DPS          10.0f

/* A leg that produces no new target for this long is a stuck car, not a slow
 * one: 120 mm/s over 700 mm is under 6 s. */
#define MAZE_SETTLE_TIMEOUT_MS     20000U

/* ========================================================================== */
/* 3. LiDAR guard policy                                                      */
/* ========================================================================== */
/* The guard needs a verdict for EVERY one of the 360 bins, so two policies have
 * to be settled here, not inside the module (the module refuses to guess):
 *
 * (a) A bin with no return at all.  The RPLidar C1 reports distance 0 when it
 *     got no echo - which can mean "nothing within 12 m" or "a dark, tilted or
 *     absorbing surface".  Treating that as MISSING would make the guard
 *     refuse motion in any real room, so a no-return bin is fed in as CLEAR
 *     with an ASSUMED free range.  The assumption is bounded, is visible in the
 *     'nr' counter of the 1 Hz line, and is the price of a first working
 *     version: a black chair leg inside MAZE_NORETURN_FREE_MM defeats it.
 * (b) A bin older than MAZE_GUARD_MAX_AGE_MS is STALE.  The 360-bin map is
 *     rolling, so a bin keeps its last distance; only the per-bin timestamp
 *     (lidar_get_scan_aged) makes the difference between "fresh" and "left
 *     over from two turns ago" observable.
 */
#define MAZE_NORETURN_FREE_MM   2000.0f  /* ASSUMPTION, see (a) above          */
/* LiDAR handedness: 1 = the RPLidar's bin angle grows CLOCKWISE (measured
 * 2026-11-28).  One value for every consumer: guard, observer, OGM, ICP. */
#define MAZE_LIDAR_CW_FLAG      1U
#define MAZE_SCAN_MAX_AGE_MS     200U    /* one revolution at 10 Hz is 100 ms  */
#define MAZE_GUARD_MAX_AGE_MS    150U    /* verdict older than this = no trust */

/* Envelope tuning of lidar_guard (2026-12-06, host closed-loop sweep).
 *
 * WHY THE GUARD COULD NOT DRIVE THE MAZE
 * --------------------------------------
 * Self-occlusion was fixed on 11-28 (MAZE_SELF_RANGE_MM).  What stopped the
 * guarded 12-06 run ("giving up after 12 refused legs", body still ~290 mm
 * from every wall) was the envelope itself: reaction 200 ms + scan age
 * 200 ms with a 200 mm/s^2 / 180 deg/s^2 brake turns a 70 deg/s rolling turn
 * into ~160 mm of yaw padding, and with the 40 + 40 mm margin of that morning
 * the envelope reached both walls of a 700 mm corridor.  Host sweep
 * (test_maze.c, guard ENFORCED, MAZE5 Start->Exit, 240 mm/s):
 *   margin 40+40, react 200, brake 200/180 : never finishes (382 vetoes)
 *   margin 20+30, react 200, brake 200/180 : 40.6 s, 5 vetoes
 *   margin 30+30, react 160, brake 300/180 : 34.2 s, 3 vetoes
 *   margin 30+30, react 160, brake 400/270 : 32.8 s, 2 vetoes   <- chosen
 *   margin 30+30, react 160, brake 600/360 : 32.6 s, 2 vetoes
 *   margin 40+40, react 160, brake 400/270 : never finishes
 *
 * WHERE THE NUMBERS COME FROM
 *   reaction 160 ms  = MAZE_GUARD_MAX_AGE_MS (the PID task accepts a verdict
 *                      that old) + one 10 ms PID period.  Not a guess: it is
 *                      the worst case the firmware allows.
 *   scan age 200 ms  = MAZE_SCAN_MAX_AGE_MS, unchanged.
 *   margin 30 + 30   = above the module's reference 20 + 30 (150 mm envelope
 *                      -> 160 mm), below the 40 + 40 that cannot turn.
 *   brake 400 mm/s^2, 270 deg/s^2: STILL PLACEHOLDERS - 2x the module default,
 *                      i.e. 240 mm/s stops in 0.6 s / 72 mm.  Measure them with
 *                      the console brake test ('w' straight, 'q' pivot) and put
 *                      the measured value x 0.7 here. */
#ifndef MAZE_GUARD_CLEARANCE_MM
#define MAZE_GUARD_CLEARANCE_MM  30.0f
#endif
#ifndef MAZE_GUARD_RANGE_ERR_MM
#define MAZE_GUARD_RANGE_ERR_MM  30.0f
#endif
#ifndef MAZE_GUARD_REACTION_MS
#define MAZE_GUARD_REACTION_MS   ((float)MAZE_GUARD_MAX_AGE_MS + 10.0f)
#endif
#ifndef MAZE_GUARD_BRAKE_MM_S2
#define MAZE_GUARD_BRAKE_MM_S2   400.0f   /* PLACEHOLDER until 'w' is measured */
#endif
#ifndef MAZE_GUARD_BRAKE_DEG_S2
#define MAZE_GUARD_BRAKE_DEG_S2  270.0f   /* PLACEHOLDER until 'q' is measured */
#endif
#ifndef MAZE_GUARD_SCAN_AGE_MS
#define MAZE_GUARD_SCAN_AGE_MS   MAZE_SCAN_MAX_AGE_MS
#endif
/* How long a run waits for the guard's first fresh verdict before it starts
 * moving.  One LiDAR revolution is ~100 ms; this is the "sensor is alive" test,
 * and if it expires the first leg is refused (no data = no permission). */
#define MAZE_GUARD_WARMUP_MS    1000U
/* The guard is evaluated by the LiDAR task once per DMA block (~22 ms).  At
 * 120 mm/s that is 2.6 mm of travel between two checks, i.e. well inside the
 * 200 ms reaction budget the module already debits. */

/* ========================================================================== */
/* 4. Types                                                                   */
/* ========================================================================== */
typedef enum
{
  MAZE_STATE_IDLE = 0,   /* no run has been started                        */
  MAZE_STATE_RUNNING,    /* a run owns the waypoint stream                 */
  MAZE_STATE_DONE,       /* goal cell centre reached and stopped           */
  MAZE_STATE_BLOCKED,    /* the guard refused motion; car is stopped       */
  MAZE_STATE_NO_PATH,    /* the map has no route to the goal               */
  MAZE_STATE_TIMEOUT,    /* timed out while settling                  */
  MAZE_STATE_ERROR       /* refused configuration or lost location         */
} maze_state_t;

typedef struct
{
  uint32_t blocked;         /* PID task refused a motion (guard veto)      */
  uint32_t guard_checks;    /* lidar_guard_evaluate() calls                */
  uint32_t guard_stops;     /* of those, anything but ALLOW                */
  uint32_t guard_us_max;    /* worst-case guard evaluation, measured       */
  uint32_t no_return_bins;  /* no-echo bins in the last evaluation         */
  int32_t  guard_result;    /* last lidar_guard_evaluate() value           */
  uint32_t guard_age_ms;    /* age of that verdict when last read          */
  uint8_t  state;           /* maze_state_t                                */
  uint8_t  goal_col;
  uint8_t  goal_row;
} maze_stats_t;

/* ========================================================================== */
/* 5. Planner side - called from the PathGen task only                        */
/* ========================================================================== */
/* Clear all adapter state.  Call once from app_rtos_init(), before the
 * scheduler starts. */
void maze_init(void);

maze_field_result_t maze_field_validate(const maze_field_t *cfg);
int maze_begin(const maze_field_t *cfg);
#define MAZE_OGM_MARGIN_MM  250
int maze_ogm_window(ogm_config_t *out, uint8_t *clipped);

/* Centre of the goal cell in the POSE frame (millimetres).  For the 5x5 with
 * start (1,5) and heading N that is (2800, 2800).  Used by the A* probe: the
 * planner works in the pose frame, not in maze cells.  Returns 0, or -1 when no
 * field is configured. */
int maze_goal_point(float *x_mm, float *y_mm);

void maze_stop(maze_state_t reason);

/* Conversion the guard needs and path.c does not expose: the controller emits
 * wheel RPM, the guard thinks in mm/s and deg/s.  Same wheel geometry as
 * path.c (BOARD_*), so there is one source of truth. */
void maze_motion_from_rpm(int16_t rpm_l, int16_t rpm_r,
                         float *v_mm_s, float *w_dps);

/* Straight escape uses only fresh evidence and a bounded displacement. */
#define MAZE_ESCAPE_TRAVEL_MM 50.0f
int16_t maze_escape_speed_rpm(float cruise_mm_s);
uint8_t maze_escape_clear(const pose_t *pose, float travel_mm, uint8_t require_exit,
                          const uint16_t *dist, const uint32_t *age, const uint8_t *returns);

/* Arm/disarm the navigation collision veto. */
void maze_guard_arm(uint8_t on);
uint8_t maze_guard_armed(void);

/* Evaluate one snapshot and publish the verdict for the PID task.
 * Returns the lidar_guard_result_t value (0 = ALLOW).  The verdict carries a
 * timestamp: an OLD verdict is not permission, it is silence, and the PID task
 * treats silence as STOP. */
int32_t maze_guard_evaluate(const pose_t *pose, float req_v_mm_s,
                           float req_w_dps, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return,
                           uint32_t now_ms);

/* Latest verdict + its age.  Double-reads the timestamp so a verdict cannot be
 * paired with the wrong moment (the writer stores the value first). */
int32_t maze_guard_last(uint32_t now_ms, uint32_t *age_ms);

/* Bookkeeping from the two tasks that own the events. */
void maze_note_blocked(void);       /* PID task refused a motion          */
void maze_note_guard_us(uint32_t us); /* measured evaluation time          */

/* ---- diagnostics for the field log (2026-12-08) ---------------------------
 * Nearest wall to the left, right and front, from the raw scan, in mm from the
 * LiDAR centre.  Angles are the guard frame (0 = forward, counter-clockwise, so
 * +90 = left): left = 90 +/- MAZE_SIDE_HALF_DEG, right = -90 +/- the same,
 * front = 0 +/- MAZE_FRONT_HALF_DEG.  Only fresh (<= MAZE_GUARD_SCAN_AGE_MS)
 * echoes outside the self-occlusion shell (MAZE_SELF_RANGE_MM) count; 0 means
 * "no echo in that sector".  Same sensor -> guard mirror as the guard itself. */
#define MAZE_SIDE_HALF_DEG   20
#define MAZE_FRONT_HALF_DEG  10
typedef struct
{
  uint16_t left_mm;
  uint16_t right_mm;
  uint16_t front_mm;
} maze_sides_t;
void maze_side_ranges(const uint16_t *dist_mm, const uint32_t *age_ms,
                      const uint8_t *has_return, maze_sides_t *out);

/* What the guard saw when it vetoed.  Captured inside maze_guard_evaluate() on
 * the FIRST non-ALLOW verdict and whenever the reason changes (an ALLOW in
 * between re-arms it), never on every 22 ms repeat.  For OBSTACLE / COVERAGE
 * the bin that triggered is found by re-running lidar_guard_evaluate() on
 * halves of the scan (the component returns only a code and is not modified);
 * for STALE it is the oldest bin; ERR_ARGUMENT has no bin (beam_deg = -999). */
typedef struct
{
  uint32_t seq;          /* bumps on every capture; 0 = nothing yet         */
  uint32_t t_ms;         /* when it was captured                            */
  int32_t  result;       /* lidar_guard_result_t                            */
  int16_t  beam_deg;     /* guard frame, -179..180 (+ = left); -999 none    */
  uint16_t beam_mm;      /* that bin's range as the guard was given it      */
  uint32_t beam_age_ms;  /* that bin's data age                             */
  float    req_v_mm_s;   /* requested motion (from the controller)          */
  float    req_w_dps;
  float    meas_v_mm_s;  /* measured motion (pose)                          */
  float    meas_w_dps;
  maze_sides_t sides;    /* nearest left / right / front at that moment     */
} maze_guard_diag_t;
void maze_guard_diag(maze_guard_diag_t *out);

#define MAZE_MAX_ABANDONS  12U

/* Returns closer than this are the robot itself, not the world.
 *
 * MEASURED, not derived.  tools/scan_dump.cmd on the real chassis returns
 * 81-142 mm from the robot's own bracket, screws and ribbon cable, and a
 * rotation test (car turned 62.6 deg with its position unchanged, closest
 * return stayed in the same bin) proved those returns are body-fixed.  The
 * value is the measured maximum rounded up: 150 mm.
 *
 * The first attempt used 120 (= body radius 100 + clearance 20), on the theory
 * that anything inside the body radius must be the chassis.  That theory was
 * wrong for this build: the sensor is not at the geometric centre of the
 * chassis, so its own structure extends past the nominal 100 mm radius.  With
 * 120 the gate still vetoed, because a turn-in-place inflates the envelope
 * (padding grows with yaw) to ~200 mm and caught the 140 mm returns.
 *
 * Consequence, recorded on purpose: a GENUINE external obstacle closer than
 * 150 mm is invisible to the gate.  That is tolerable only because the gate
 * decides at ~150-200 mm and stops the car before anything is that close - and
 * it is a blind zone, so it belongs in the documentation rather than in
 * someone's memory.  Raising the LiDAR above the chassis remains the clean fix
 * and removes the blind zone entirely. */
#define MAZE_SELF_RANGE_MM  150.0f

void maze_get_stats(maze_stats_t *out);

/* ========================================================================== */
/* 7. Continuous mode: A* on the OGM + smoothed path + receding horizon        */
/* ========================================================================== */
/* 【中文】连续模式：每 MAZE_CONT_PERIOD_MS 一次，从当前位姿到终点格用 A* 在
 * OGM 上规划整条路 -> 视线简化 + 拐角圆弧 + 60 mm 重采样 -> 只把前方 16 个点
 * （约 0.96 m）发进 Q_Path。车不在格心停，边走边转。
 * 只有三种情况停：A* 无路、防撞门否决、到终点。
 *
 * HYSTERESIS - why the car does not flip between two equal routes
 * ----------------------------------------------------------------
 * A 4-neighbour grid has many equal-cost paths, and a fresh plan every 200 ms
 * would pick a different one whenever a single OGM cell changes.  The path the
 * car is on is therefore KEPT unless
 *   - it is blocked on the current grid (psm_cost == PSM_COST_BLOCKED), or
 *   - the car is more than MAZE_CONT_OFFPATH_MM away from it, or
 *   - the new plan is cheaper by MAZE_CONT_SWITCH_PCT percent AND by
 *     MAZE_CONT_SWITCH_MM (both, so neither a long nor a short path flips on
 *     noise).
 * Costs are A*-consistent (psm_cost: unknown samples weighted x3).
 *
 * PROGRESS - why the projection is windowed
 * -----------------------------------------
 * The car's position on the path is the nearest point within the next
 * MAZE_CONT_PROJ_WINDOW points after the last one.  A path that runs into a
 * dead end and back passes the same floor twice; an unwindowed nearest-point
 * search would jump the car onto its own return leg. */
#define MAZE_CONT_PERIOD_MS     200U   /* re-plan period, 待实测 (A* cost)      */
#define MAZE_CONT_HORIZON       Q_PATH_CAPACITY
#define MAZE_CONT_REFILL_AT     8U     /* re-send when Q_Path holds fewer       */
#define MAZE_CONT_PROJ_WINDOW   20U    /* 1.2 m of path ahead                   */
#define MAZE_CONT_OFFPATH_MM    200.0f
#define MAZE_CONT_SWITCH_PCT    15U
#define MAZE_CONT_SWITCH_MM     150U
#define MAZE_CONT_ASTAR_POINTS  64U    /* turn points per plan                  */
#define MAZE_CONT_NO_PATH_LIMIT 10U    /* consecutive NO_PATH before ending */
#define MAZE_CONT_STUCK_MS      8000U  /* no 50 mm of progress -> refused       */
#define MAZE_CONT_REFUSE_WAIT_MS 300U  /* after a veto: let the OGM absorb it   */
/* DEBOUNCE WHEN THE KEPT PATH IS BLOCKED
 * --------------------------------------
 * A blocked kept path used to be replaced on the very same plan, whatever the
 * replacement looked like.  When the replacement points the other way (a
 * U-turn), one noisy OGM frame is enough to make the car pivot 180 deg, and
 * the next frame - block gone - pivots it back; every pivot adds heading
 * error.  Two rules:
 *   - a fresh plan whose first MAZE_CONT_DIR_PROBE_MM leave the car more than
 *     ~120 deg (cos < MAZE_CONT_REVERSE_COS) from the kept path's direction
 *     replaces a BLOCKED kept path only after MAZE_CONT_FLIP_CONFIRM
 *     consecutive plans agree; until then the call returns MAZE_CONT_HOLD and
 *     the car waits;
 *   - after such a switch the point where the old path was blocked is tabu for
 *     MAZE_CONT_TABU_PLANS plans: a fresh plan that passes within
 *     MAZE_CONT_TABU_RADIUS_MM of it is charged MAZE_CONT_TABU_PENALTY_MM extra
 *     in the hysteresis, so the car does not turn straight back. */
#define MAZE_CONT_FLIP_CONFIRM    3U      /* 3 plans = 600 ms                  */
#define MAZE_CONT_REVERSE_COS     (-0.5f)
#define MAZE_CONT_DIR_PROBE_MM    150.0f
#define MAZE_CONT_TABU_PLANS      25U     /* 5 s at MAZE_CONT_PERIOD_MS        */
#define MAZE_CONT_TABU_RADIUS_MM  250.0f
#define MAZE_CONT_TABU_PENALTY_MM 5000U

typedef enum
{
  MAZE_CONT_DRIVE = 0,     /* pts[] holds the horizon to send               */
  MAZE_CONT_FINISHED,      /* body at the goal centre and stopped           */
  MAZE_CONT_WAIT,          /* at the goal centre, still braking             */
  MAZE_CONT_NO_PATH,       /* A* found nothing and no kept path is usable   */
  MAZE_CONT_HOLD,          /* kept path blocked, a reversal is being
                            * confirmed: stop and call again next period    */
  MAZE_CONT_ERROR = -1
} maze_cont_result_t;

/* Why a plan produced no route (2026-12-08, field log).  Every return of
 * maze_plan_continuous() sets it, so the caller never prints stale values. */
typedef enum
{
  MAZE_WHY_OK = 0,
  MAZE_WHY_MAP_EMPTY,      /* no OGM window, or nothing integrated yet      */
  MAZE_WHY_POSE_INVALID,   /* the pose is not valid yet                     */
  MAZE_WHY_START_BLOCKED,  /* start inside inflation, release impossible    */
  MAZE_WHY_SEARCH_NO_PATH, /* A* exhausted the grid                         */
  MAZE_WHY_PATH_REJECTED,  /* A* found one, smoothing/keep logic refused it */
  MAZE_WHY_OUTSIDE,        /* pose or goal outside the field / OGM          */
  MAZE_WHY_GRID_ERROR      /* bad arguments or the grid could not be built  */
} maze_why_t;
const char *maze_why_text(uint8_t why);   /* "map_empty", "start_blocked", ... */

typedef struct
{
  uint8_t        changed;       /* a new path was adopted this call        */
  uint8_t        ends_at_goal;  /* the path reaches the goal (not truncated)*/
  uint16_t       path_points;
  uint16_t       progress;      /* index of the car's projection           */
  uint32_t       remaining_mm;  /* path length from the projection         */
  uint32_t       cost_kept;     /* cost of the kept path (or BLOCKED)      */
  uint32_t       cost_new;      /* cost of the fresh plan (or BLOCKED)     */
  int32_t        astar;         /* astar_result_t of the fresh plan        */
  uint16_t       expanded;      /* 0 unless A* actually ran                */
  uint16_t       arcs;
  float          offpath_mm;
  uint8_t        hold;          /* reversal confirmations so far (HOLD)     */
  uint8_t        tabu;          /* fresh plan charged the tabu penalty      */
  /* no-route diagnostics (2026-12-08) */
  uint8_t        why;           /* maze_why_t                              */
  uint8_t        start_blocked; /* 1 blocked, 0 free, 255 = not evaluated   */
  uint8_t        goal_blocked;  /* same                                    */
  uint32_t       ogm_version;   /* ogm_version() at this plan              */
  int16_t        start_pc;      /* planning-grid cell (100 mm) col, -1 n/a */
  int16_t        start_pr;
  int16_t        goal_pc;
  int16_t        goal_pr;
} maze_cont_info_t;

typedef struct
{
  uint32_t plans;      /* maze_plan_continuous() calls that ran A*      */
  uint32_t switches;   /* new path adopted                              */
  uint32_t kept;       /* fresh plan rejected by the hysteresis         */
  uint32_t no_path;
  uint32_t refused;    /* guard vetoes / stuck in continuous mode       */
  uint32_t holds;      /* plans answered MAZE_CONT_HOLD                 */
  uint32_t tabu_kept;  /* switches prevented only by the tabu penalty   */
} maze_cont_stats_t;


maze_cont_result_t maze_plan_continuous(const pose_t *pose, path_point_t *pts,
                                        uint16_t cap, uint16_t *n,
                                        maze_cont_info_t *info);

/* Drop the kept path: the next call adopts whatever A* returns (after a guard
 * veto, a stuck timeout, or at the start of a run). */
void maze_cont_reset(void);

/* The kept path, for the dashboard / tests.  Returns its point count. */
uint16_t maze_cont_path(const psm_point_t **pts);

void maze_cont_get_stats(maze_cont_stats_t *out);
void maze_cont_note_refused(void);

/* Speed governor (0.1..1): scales the cruise cap of every horizon.  The run
 * lowers it after a guard veto and raises it back while no veto follows, so a
 * guard envelope that is too wide for 240 mm/s slows the car instead of
 * stopping it over and over. */
void maze_cont_set_speed_scale(float scale);

#endif /* MAZE_H */
