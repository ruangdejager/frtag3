/*
 * Movement_Config.h
 *
 * Movement algorithm configuration — sensor health thresholds,
 * algorithm buffer sizes and alarm setting defaults.
 */

#ifndef WORKER_MOVEMENT_MOVEMENT_CONFIG_H_
#define WORKER_MOVEMENT_MOVEMENT_CONFIG_H_

/* Sensor health check #1: device ID — consecutive failure alert limit */
#define MOVE_SENSOR_ID_ERR_CNT_ALERT            10

/* Sensor health check #2: no sample — reset / alert thresholds */
#define MOVE_SENSOR_SAMPLE_ERR_CNT_RESET        10
#define MOVE_SENSOR_SAMPLE_ERR_CNT_ALERT        20

/* Sensor health check #3: no delta — reset / alert thresholds (at 25 Hz) */
#define MOVE_SENSOR_DELTA_ERR_CNT_RESET         (25 * 10)
#define MOVE_SENSOR_DELTA_ERR_CNT_ALERT         (25 * 20)

/* Max cumulative sensor health alerts */
#define MOVE_SENSOR_ALERT_COUNT_MAX             3

/* LIS3DH raw axis scale factor (±2g, same resolution as MMA7260) */
#define MOVE_ACC_RAW_SCALE_VALUE                192

/* DC buffer size (HPF window) */
#define MOVE_ALG_DC_BUF_SIZE                    32

/* Envelope buffer size */
#define MOVE_ALG_ENV_BUF_SIZE                   8

/* Accelerometer axis mask (movementAlarm.accelerometerAxes): which axes feed
 * the envelope that is compared with maxLevel. bit0 = X, bit1 = Y, bit2 = Z.
 *
 * Y only (2026-12-17), the fr9's default (conf_move.h). frtag2 had changed it
 * to all three axes, and frtag3 inherited that: the envelope is the SUM of
 * |sample - DC| over the enabled axes, so with three axes the same movement
 * reads two to three times higher against maxLevel defaults (25/30) that were
 * set for one axis. On the bench the secondaries triggered on barely moving
 * the tag. A slow tilt alone does it - gravity shifts across all three axes
 * faster than the 32-sample DC average follows - which a single axis mostly
 * does not see.
 *
 * Only the envelope is masked. The DC levels always track all three axes,
 * because the 5-position wake sequence reads them (MOVE_bCheckPosition); see
 * MOVE_bUpdateMovementLevel. */
#define MOVE_SENSOR_AXIS_MIN                    0b00000000
#define MOVE_SENSOR_AXIS_DEF                    0b00000010   /* Y only, as the fr9 */
#define MOVE_SENSOR_AXIS_MAX                    0b00000111

#define MOVE_ALARM_TRACKING_UPDATE_INTERVAL     30

/* Time-of-day active bitmask defaults. Bit (4 * dayOfWeek + DTZ), Sunday = 0,
 * MORNING = 0 .. NIGHT = 3. Every zone of every day (2026-12-10): triggers
 * count around the clock. It was 0x0CCCCCCC, the fr9's afternoon-and-night
 * default, which left the tag blind to activity from 05:00 to 19:00 (summer). */
#define MOVE_ALARM_TIME_OF_DAY_ACT_MIN          UINT32_C(0)
#define MOVE_ALARM_TIME_OF_DAY_ACT_DEF          UINT32_C(0x0FFFFFFF)
#define MOVE_ALARM_TIME_OF_DAY_ACT_MAX          UINT32_C(0x0FFFFFFF)

/* Move alarm level settings (min / def / max) */
#define MOVE_ALARM_SETTING_ENABLED_MIN          0
#define MOVE_ALARM_SETTING_ENABLED_DEF          40
#define MOVE_ALARM_SETTING_ENABLED_MAX          254

/* Window A/B times (fixed) */
#define MOVE_ALARM_WINDOW_A_TIME_MIN            300
#define MOVE_ALARM_WINDOW_A_TIME_DEF            300
#define MOVE_ALARM_WINDOW_A_TIME_MAX            300
#define MOVE_ALARM_WINDOW_B_TIME_MIN            10
#define MOVE_ALARM_WINDOW_B_TIME_DEF            10
#define MOVE_ALARM_WINDOW_B_TIME_MAX            10

#define MOVE_HIGH_ACT_ALERTS_MAX_MIN            20
#define MOVE_HIGH_ACT_ALERTS_MAX_DEF            20
#define MOVE_HIGH_ACT_ALERTS_MAX_MAX            20

/* Max level (per time-of-day zone) */
#define MOVE_MAX_LEVEL_MIN                      5
#define MOVE_MAX_LEVEL_DTZ0_DEF                 30
#define MOVE_MAX_LEVEL_DTZ1_DEF                 30
#define MOVE_MAX_LEVEL_DTZ2_DEF                 25
#define MOVE_MAX_LEVEL_DTZ3_DEF                 25
#define MOVE_MAX_LEVEL_MAX                      254

/* Max window */
#define MOVE_MAX_WINDOW_MIN                     1
#define MOVE_MAX_WINDOW_DTZ0_DEF                15
#define MOVE_MAX_WINDOW_DTZ1_DEF                15
#define MOVE_MAX_WINDOW_DTZ2_DEF                15
#define MOVE_MAX_WINDOW_DTZ3_DEF                15
#define MOVE_MAX_WINDOW_MAX                     254

/* Hold-first-call */
#define MOVE_MAX_HOLD_FIRST_MIN                 0
#define MOVE_MAX_HOLD_FIRST_DTZ0_DEF            1
#define MOVE_MAX_HOLD_FIRST_DTZ1_DEF            1
#define MOVE_MAX_HOLD_FIRST_DTZ2_DEF            1
#define MOVE_MAX_HOLD_FIRST_DTZ3_DEF            1
#define MOVE_MAX_HOLD_FIRST_MAX                 1

/* Hold-second-call */
#define MOVE_MAX_HOLD_SECOND_MIN                0
#define MOVE_MAX_HOLD_SECOND_DTZ0_DEF           1
#define MOVE_MAX_HOLD_SECOND_DTZ1_DEF           1
#define MOVE_MAX_HOLD_SECOND_DTZ2_DEF           1
#define MOVE_MAX_HOLD_SECOND_DTZ3_DEF           0
#define MOVE_MAX_HOLD_SECOND_MAX                1

/* Min level */
#define MOVE_MIN_LEVEL_MIN                      0
#define MOVE_MIN_LEVEL_DTZ0_DEF                 3
#define MOVE_MIN_LEVEL_DTZ1_DEF                 3
#define MOVE_MIN_LEVEL_DTZ2_DEF                 3
#define MOVE_MIN_LEVEL_DTZ3_DEF                 3
#define MOVE_MIN_LEVEL_MAX                      0b00111111   /* 63 */

/* Min window */
#define MOVE_MIN_WINDOW_MIN                     1
#define MOVE_MIN_WINDOW_DTZ0_DEF                60
#define MOVE_MIN_WINDOW_DTZ1_DEF                60
#define MOVE_MIN_WINDOW_DTZ2_DEF                60
#define MOVE_MIN_WINDOW_DTZ3_DEF                60
#define MOVE_MIN_WINDOW_MAX                     254

/* Accelerometer output data rate the trigger algorithm counts in. Must match
 * the ODR that ACC.c programs into CTRL_REG1 (25 Hz). The fr9's move.c
 * hard-codes the same 25 as a literal; it is named here because maxWindow is
 * a setting in SECONDS that the algorithm compares against a SAMPLE count. */
#define MOVE_ACC_SAMPLE_RATE_HZ       25U

/* RTOS state machine — STILL detection.
 *
 * 15 min (was 5 min). Counted in 1 Hz heartbeat ticks, so it is wall time while
 * the task is being woken every second. Five minutes flagged an animal that was
 * merely lying down or grazing quietly as STILL, which is not what the beacon's
 * still bit is meant to report. */
#define MOVE_STILL_TIMEOUT_S        900U   /* 15 min of envelope ≤ threshold → STILL */
#define MOVE_STILL_ENV_THRESHOLD      3U   /* envelope ≤ this counts as no motion    */

/* Filtered-output stream (kernel 'g', see MOVE_vStartStream).
 *
 * A running stream counts as kernel activity, so it keeps the UART session -
 * and with it the whole device - out of its schedule for as long as it runs.
 * The limit is what stops a stream left running on the bench from holding a
 * tag off its campaigns indefinitely; an hour covers any tuning run, and a
 * longer one is just "g" again. */
#define MOVE_STREAM_DEFAULT_MIN      10U
#define MOVE_STREAM_MAX_MIN          60U

/* Trigger LED (ENABLE_MOVE_TRIGGER_LED, build_config.h): seconds blue stays
 * lit after a high-activity trigger. Counted in 1 Hz wakes, so it is exactly
 * this many seconds of light, up to a second after the triggering sample.
 * Long enough to catch from across the bench, short enough that the next
 * trigger - at least maxWindow (1 s minimum, 15 s default) of high level
 * later - shows as a new flash. */
#define MOVE_TRIGGER_LED_ON_S        2U

/* Gravity sequence detector */
#define MOVE_SEQ_GRAV_TH              50    /* |dcLevel| > this → axis carries gravity  */
#define MOVE_SEQ_GRAV_NULL            10    /* |dcLevel| < this → axis is free          */
#define MOVE_SEQ_HOLD_TICKS           1U   /* consecutive 1 Hz ticks to accept a step  */
#define MOVE_SEQ_TRANSITION_TICKS     6U   /* grace ticks to move into the next position
                                             * before the sequence resets               */

#endif /* WORKER_MOVEMENT_MOVEMENT_CONFIG_H_ */
