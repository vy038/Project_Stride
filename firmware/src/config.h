#pragma once

// ---------- motor and supply ----------
#define SUPPLY_V     22.0f
#define POLE_PAIRS   7
#define CLOSEDLOOP_V 3.0f
#define VLIMIT_MIN_V 0.5f
#define ALIGN_V      2.0f
#define CALIB_SETTLE_MS 700   // per hold, same as SimpleFOC's alignSensor
#define CALIB_MOVE_MS   250
#define CALIB_STEP_E    1.5707963f // nudge, electrical rad: 13 deg of shaft at 7 pole pairs
#define PWM_HZ       25000

// ---------- loop rates ----------
#define FOC_HZ      5000
#define CFC_CTRL_HZ 500
#define TICK_TIM    TIM2
#define TIM_CLK_HZ  84000000 // APB1 timer clock, 2 x 42 MHz
#define TICK_CNT_HZ 1000000  // tick timer count rate after the prescaler
#define PWM_ARR     (TIM_CLK_HZ / (2 * PWM_HZ)) // center-aligned: period is 2 x ARR counts, 1680

_Static_assert(TIM_CLK_HZ % (2 * PWM_HZ) == 0, "PWM period must be a whole number of counts");
_Static_assert(PWM_ARR <= 0xFFFF, "TIM3 is 16-bit");

_Static_assert(FOC_HZ % CFC_CTRL_HZ == 0, "PendSV fires every FOC_HZ / CFC_CTRL_HZ ticks, must be whole");
_Static_assert(TICK_CNT_HZ % FOC_HZ == 0, "tick period must be a whole number of counts");

// ---------- joint behaviour ----------
#define TRAVEL_RAD  0.5f
#define CFC_MAX_ERR 0.3f

// ---------- PID, angle cascade (bring-up values, PORTING.md section 3) ----------
#ifndef PID_ANGLE_P
#define PID_ANGLE_P 32.0f // -D override for pc/autotune.py. bring-up had 20, retuned on the leg 2026-12-20
#endif
#ifndef VEL_LIMIT // angle loop's speed cap, rad/s
#define VEL_LIMIT 10.0f
#endif
#ifndef PID_VEL_P
#define PID_VEL_P 0.2f // -D override for pc/autotune.py
#endif
#ifndef PID_VEL_I
#define PID_VEL_I 5.12f // -D override for pc/autotune.py. bring-up had 2.0
#endif
#define PID_VEL_RAMP 1000.0f
// the bring-up's velocity PI was clamped at +-2 V, not CLOSEDLOOP_V: SimpleFOC copied voltage_limit into
// PID_velocity.limit at motor.init(), while voltage_limit was still OPENLOOP_V (2 V). integral and output
#define PID_VEL_LIMIT 2.0f

// gravity feedforward added to the PID's uq: GRAV_K * sin(angle + GRAV_PHI). measured on the leg with
// -DJOINT_TEST=3, 0 until then. the CfC gets none, it learned gravity from sin/cos of the angle
#ifndef GRAV_K
#define GRAV_K 0.352f // volts. fit 2026-11-26, 13 holds, residual 152 mV (friction is about as big)
#endif
#ifndef GRAV_PHI
#define GRAV_PHI 0.187f // rad, the zero pose isn't necessarily vertical
#endif

// ---------- encoder ----------
#define I2C_HZ         400000
#define I2C_TIMEOUT_US 2000
// blind time before encoder-lost. at the 10 rad/s limit a 10 ms stale angle is 0.1 rad, 0.7 rad
// (40 deg) electrical, so torque keeps the right sign. long enough to ride through one recovery
#define ENC_LOST_MS    10
#define ENC_LOST_N     (ENC_LOST_MS * FOC_HZ / 1000) // consecutive failed tick reads, 50 at 5 kHz
// min time between recovery attempts. must stay well under ENC_LOST_MS so a failed attempt gets a
// retry before the joint faults. runs in PendSV, so a dead sensor costs ~130 us every 2 ms at most
#define I2C_RECOVER_MS 2

_Static_assert(ENC_LOST_MS * FOC_HZ % 1000 == 0, "ENC_LOST_MS must be a whole number of ticks");

// velocity estimate, runs at CFC_CTRL_HZ. lag ~ N*dt/2 + Tf = 3 ms, quantum 1.534 mrad / 6 ms = 0.26 rad/s.
// keep the lag small: the leg accelerates at ~620 rad/s^2 per volt, so the velocity loop crosses over near 20 Hz,
// where each ms costs 7 deg of phase. N = 5, Tf = 5 ms (10 ms lag) rang at 18 Hz, 207 mrad p2p, on a 0.4 rad step
// with these same gains, and friction hid it on small steps. fixed 2026-12-20. the CfC trains on this signal: retrain
#ifndef VEL_WINDOW_N
#define VEL_WINDOW_N 3
#endif
#ifndef VEL_TF_S
#define VEL_TF_S 0.0f
#endif
#define VEL_DT       (1.0f / CFC_CTRL_HZ)

// ---------- safety ----------
#define WDG_TIMEOUT_MS  150
#define HOST_TIMEOUT_MS 500

// ---------- CAN, MCP2515 on SPI2 ----------
#define MCP2515_XTAL_HZ 8000000
#define SPI_HZ          2625000 // 42 MHz / 16. the bring-up asked for 4 MHz and STM32duino rounded down to this
#define STATUS_MS       100
#define FEEDBACK_MS     20

#define CAN_CS_PORT   GPIOB
#define CAN_CS_PIN    12
#define CAN_SCK_PORT  GPIOB
#define CAN_SCK_PIN   13
#define CAN_MISO_PORT GPIOB
#define CAN_MISO_PIN  14
#define CAN_MOSI_PORT GPIOB
#define CAN_MOSI_PIN  15
#define CAN_INT_PORT  GPIOC
#define CAN_INT_PIN   7

// ---------- this node: knee ----------
#define CAN_NODE     CAN_NODE_KNEE
#define ENC_ZERO_RAD 0.478f // raw angle at the zero pose, re-measured 2026-11-26 (raw 311-312). bring-up had 5.470
#define ENC_DIR      (1.0f) // flipped 2026-11-26 so lifting the knee reads positive. bring-up had -1

#define PWM_TIM    TIM3
#define PWM_A_PORT GPIOA
#define PWM_A_PIN  6
#define PWM_B_PORT GPIOA
#define PWM_B_PIN  7
#define PWM_C_PORT GPIOB
#define PWM_C_PIN  0
#define EN_PORT    GPIOB
#define EN_PIN     5
#define OTHER_EN_PIN 4 // hip driver EN, same port. never driven high by this build
#define EN_ALL_RESET ((1u << (EN_PIN + 16)) | (1u << (OTHER_EN_PIN + 16))) // BSRR value clearing both

#define ENC_I2C  I2C1
#define SCL_PORT GPIOB
#define SCL_PIN  8
#define SDA_PORT GPIOB
#define SDA_PIN  9
