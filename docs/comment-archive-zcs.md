# Comment archive

Original multi-line comments removed or condensed when comments were cut to two lines or fewer. Generated mechanically from the pre-edit file copies; each entry names the original line and the code line it preceded. Process later.

79 blocks.

### `gemmini_ubench/prj.conf`  (1 blocks)

**original line 1, before `CONFIG_MAIN_STACK_SIZE=4194304`**

```
# Gemmini conv microbenchmark — Zephyr config.
# Mirrors the working FPGA hetero build (gemmini_q31_rvv backend + mb_fpga.conf):
# picolibc (sqrt for tiled_matmul_auto's tile-size macros), 4 MB main stack,
# Saturn RVV enabled but restricted to kernel/bench code, single hart.
```


### `gemmini_ubench/src/bench.c`  (2 blocks)

**original line 79, before `static void transpose_nchw_nhwc(const elem_t *input, int IC, int IH, int IW)`**

```
/* NCHW -> NHWC transpose (scalar), N==1, into ws_input.
 * dst[(h*IW+w)*IC + c] = input[(c*IH+h)*IW + w].  Both A and B pay this cost,
 * exactly as every DroNet conv layer does. */
```

**original line 210, before `enum { R_MULT = 0x60000000, R_SHIFT = 1, R_OFF = 0, R_MIN = -128, R_MAX = 127 };`**

```
/* Requant params (fixed; symmetric per-tensor, offsets 0 for the HW paths).
 * shift=1 exercises the two-stage rounding that makes tiled_conv (folded
 * Q0.31) drift <=1 LSB while the CPU-requant im2col paths stay bit-exact. */
```


### `lib/microros_local/src/broker.c`  (3 blocks)

**original line 714, before `static void send_data(int target_session_idx, const uint8_t dr_id[2],`**

```
/* Build and queue one DATA submessage delivering `payload[0..payload_len)` to
 * the subscriber identified by `dr_id` on session `target_session_idx`.
 * The header session_id, key, and seq counter all come from that target's
 * session_state — that's how cross-session pub/sub works: WRITE_DATA in on
 * session A, DATA out on session B with B's session metadata. */
```

**original line 783, before `log_topic_emit(src_topic->name, payload, payload_len);`**

```
	/* Side-channel: dump the topic write to the HTIF log frame for off-target
	 * capture (host-side script decodes via tools/microros/topic_log_decoder.py).
	 * Done once per WRITE_DATA, regardless of how many subscribers exist locally. */
```

**original line 995, before `k_tid_t tid = k_thread_create(&broker_thread_data, broker_stack,`**

```
	/* Spawn suspended (K_FOREVER) so we can pin BEFORE the thread runs.
	 * The cpu_pin call is illegal on a runnable thread under
	 * CONFIG_SCHED_CPU_MASK_PIN_ONLY=y, which is what the existing
	 * SMP samples in this repo use. */
```


### `platform/k3_ap/include/k3ap.h`  (1 blocks)

**original line 95, before `static inline void k3ap_test_exit(int status)`**

```
/* End of a test image.
 * - Models (CONFIG_K3AP_EXIT_POWEROFF): SBI SRST shutdown, so QEMU/Spike exit.
 * - Board with CONFIG_K3AP_EXIT_REBOOT_DELAY_S > 0: wait that long, then SBI
 *   SRST cold reboot; the board comes back up through the default boot
 *   (Linux) with nobody at the power switch.
 * - Otherwise return: the harts idle and the board stays in Zephyr until
 *   power-cycled. */
```


### `platform/k3_ap/tools/make_bundle.sh`  (1 blocks)

**original line 2, before `set -euo pipefail`**

```
# Build the on-site image bundle for the K3 application cores (DEPLOY.md).
#   make_bundle.sh <out-dir> [ModelBlaster dir]
# Every image auto-reboots (SBI SRST cold reboot -> default Linux boot) 60 s
# after its test ends (CONFIG_K3AP_EXIT_REBOOT_DELAY_S=60).
```


### `platform/k3_ap/tools/test_models.sh`  (1 blocks)

**original line 2, before `set -u`**

```
# Off-board regression for the k3_ap target: QEMU (virt, AIA, 16 harts, VLEN 1024,
# OpenSBI) and Spike (1 hart, VLEN 1024, upstream OpenSBI v1.6 fw_jump, IME model).
#   test_models.sh <work-dir>
# Needs (see platform/k3_ap/README.md "Off-board tests"):
#   ZEPHYR_BASE etc. (/scratch/dima/k3_zephyr_ap/env.sh), qemu-system-riscv64 >= 8
#   MB_DIR        ModelBlaster checkout            (default /scratch2/dima/k3_kernopt8/modelblaster)
#   SPIKE         spike binary with --extlib        (default /scratch/dima/spike_timing/install/bin/spike)
#   SPIKE_PREFIX  spike install prefix (headers)    (default dirname of bin/..)
#   FW_JUMP       OpenSBI generic fw_jump.elf, FW_JUMP_ADDR=0x80200000
#   UBOOT_QEMU    u-boot.bin of the K3 U-Boot tree (spacemit-com/uboot-2022.10 289dc2b),
#                 qemu-riscv64_smode_defconfig + AUTOBOOT_KEYED "s", BOOTDELAY 0, CMD_MD5SUM
# Prints one line per test and a summary; logs in <work-dir>/*.log.
```


### `platform/k3_ap/zephyr/module.yml`  (1 blocks)

**original line 1, before `name: k3_ap`**

```
# Zephyr module: SpacemiT K3 application cores (X100 + A100 clusters) running
# Zephyr in S-mode under the board's OpenSBI, loaded by U-Boot in place of Linux.
# Use with: scripts/build_k3_ap.sh (ZEPHYR_MODULES=<repo>/platform/k3_ap)
```


### `platform/ventuno_ap/zephyr/module.yml`  (1 blocks)

**original line 1, before `name: ventuno_ap`**

```
# Zephyr module for the Arduino VENTUNO Q application cores (Qualcomm QCS8275, 4x Cortex-A78C +
# 4x Cortex-A55), booted from GRUB at EL1 under Gunyah through the EFI loader in efi/.
# Use with: cmake ... -DZEPHYR_MODULES=<repo>/platform/ventuno_ap (scripts/build_ventuno_ap.sh)
```


### `samples/executorch/executor_runner/CMakeLists.txt`  (1 blocks)

**original line 71, before `if(MB_TACIT_TRACE_MODEL)`**

```
# Opt-in: TACIT / L-Trace of the (warm) method->execute() iteration. Pass
# -DMB_TACIT_TRACE_MODEL=1 and run on the TACIT spike with `--trace=l`.
# See samples/tacit/TACIT_TRACING.md.
```


### `samples/executorch/executor_runner/firesim.conf`  (1 blocks)

**original line 1, before `CONFIG_MP_MAX_NUM_CPUS=2`**

```
# FireSim (chipyard_riscv64/rocketchip_virt_riscv64) overlay for the ExecuTorch
# runner. Splice via `west build ... -- -DEXTRA_CONF_FILE=firesim.conf`.
# Mirrors modelblaster/harness/backends/firesim_chipyard.conf:
#  - HTIF-backed console so the runner's printf/ET_LOG reach the uartlog that
#    firesim_runner tails (spike used a different console path).
#  - MP_MAX_NUM_CPUS=2 to match the dual-rocket bitstream — Zephyr SMP waits
#    for all configured harts at boot, so 4 (the spike value) would hang on a
#    2-hart target.
#  - Larger main stack for the ExecuTorch runtime + XNNPACK setup.
```


### `samples/executorch/executor_runner/riscv_executor_runner.cpp`  (2 blocks)

**original line 322, before `static const void *const *g_in_data = nullptr;`**

```
/* Baked real inputs for the model about to run (set by the MB_MULTI_MODEL loop).
 * NULL => fall back to the historical all-ones fill. Feeding the SAME input the
 * PyTorch/ModelBlaster golden was computed from is what makes the on-hardware
 * output comparable to that golden at all. */
```

**original line 550, before `#ifdef MB_ET_FULL_OUTPUT`**

```
		// The output might be collected and parsed so printf() is used instead
		// of ET_LOG() here.
		// FireSim's HTIF console costs ~millions of cycles per char, so dumping
		// every element (KernelBench outputs reach ~50k) dominates wall time and
		// hits the run timeout. By default emit a checksum + the first few
		// elements (enough to sanity-check / diff against the golden); define
		// MB_ET_FULL_OUTPUT to restore the full per-element dump.
```


### `samples/k3_ap/xs_periodic/include/xs_os.h`  (1 blocks)

**original line 4, before `#ifndef XS_OS_H`**

```
/* xs_os.h -- the OS-facing operations of the static XPU-RT walker
 * (generate_xpurt_main --walker static) and of the pool's static gangs.
 *
 * One header, two implementations: hosted Linux (MODELBLASTER_PLATFORM_LINUX)
 * and Zephyr. Everything the walker does to the OS goes through here:
 *
 *   xs_os_evt_wait(w, expect, timeout)  sleep while *w == expect (event word)
 *   xs_os_evt_wake(w, all)              wake sleepers on an event word
 *   xs_os_db_*                          the per-worker doorbell (counting)
 *   xs_os_sleep_until(target)           coarse sleep to an absolute tick
 *                                       (the caller spins the last stretch)
 *   xs_os_set_rt_prio(prio)             real-time priority for this process/thread
 *   xs_os_cpu()                         current CPU
 *   xs_os_getenv(name)                  run-time switches
 *
 * Ticks are k_cycle_get_64() ticks (XPURT_TICKS_PER_SEC) on both platforms.
 * Publishing progress and the register/re-check handshake use C11 seq_cst
 * atomics directly in the walker; they need no OS call.
 *
 * Linux: futex event words, sem_t or futex-count doorbells, clock_nanosleep
 * TIMER_ABSTIME, SCHED_FIFO. Zephyr: no futex without CONFIG_USERSPACE, so an
 * event word is waited on by spinning (one walker thread per hart, nothing
 * else to run there); the doorbell is a k_sem; sleep_until is
 * k_sleep(K_TIMEOUT_ABS_TICKS(...)); priority is a cooperative priority
 * (K_PRIO_COOP), which keeps other threads off the hart but does NOT mask
 * interrupts -- the dispatch guard (arch_irq_lock for single-hart dispatches,
 * commit d4fe81e) stays as it is.
 *
 * Added 2026-11-26 for the static walker.
 */
```


### `samples/rose/drone_control/prj.conf`  (1 blocks)

**original line 13, before `CONFIG_BOOT_BANNER=n`**

```
# Enable RVV here (and set -DRISCV_VECTOR in the build) only if the target/board
# supports the vector extension; the default spike_riscv64 build is scalar.
# CONFIG_RISCV_ISA_EXT_V=y
# CONFIG_RISCV_VECTOR_MAX_LEN=512
```


### `samples/rose_flight_controller/CMakeLists.txt`  (5 blocks)

**original line 60, before `set(ROSE_ACTUATE_TIMEOUT_MS 0 CACHE STRING "stop motor actuation N ms after boot (0=never)`**

```
# Bench safety: stop driving motors this many ms after boot (0 = never). Real-HW bench
# bring-up builds with 10000 so the props auto-stop 10 s after reset. Keep 0 for flight.
#
# READ THE DEFAULT. It is 0, which is DISABLED, in every build that does not override it -- and
# nothing in tools/rb/boards.py overrides it for any mode. main.cpp guards the feature with
# `#if ROSE_ACTUATE_TIMEOUT_MS > 0`, so with the default the whole cutoff is preprocessed out of
# the image. There is no "#ifndef" fallback in the source; this line is the only definition, and
# it turns the feature off. That is why the commitment gate below exists and is NOT defaulted off.
```

**original line 70, before `set(ROSE_FLIGHT_COMMIT   0     CACHE STRING "1=build CAN be committed to a flight test at `**

```
# ---- Commitment gate ---------------------------------------------------------------------------
# How long motors may run without a deliberate commitment, and what committing takes.
#
# ROSE_FLIGHT_COMMIT is the BUILD-TIME half of a two-part interlock and is deliberately NOT set by
# any --mode in tools/rb/boards.py: no mode name may quietly imply permission to fly. It has to be
# typed, as RB_CMAKE_ARGS="-DROSE_FLIGHT_COMMIT=1". With it at 0 the run-time commit variable is not
# compiled into the image at all, so hardware/flight/commit.gdb fails with "No symbol" -- the
# absence of that symbol is the proof that the image cannot be made to fly.
#
# The RUN-TIME half is the operator writing the key from a debugger, on the bench. Neither act alone
# does anything.
```

**original line 96, before `set(CS_GPIO_PIN "" CACHE STRING "PMW3901 chip-select override (empty: FPGA 0, ESP32 19)")`**

```
# Which pin on the `gpio0` controller is the PMW3901's software chip-select.
#
# 19 is the ESP32-C6's, and is the value the untethered hops in docs/FLIGHT_BUILD.md flew with,
# so the default changes no existing build. The RiskyBird FPGA carrier's DroneLogic GPIO block is
# a different controller with its own numbering and puts the flow CS at index 0 -- see
# hardware/zephyr/targets/fpga/workloads/pmw3901_test.overlay in the riskybird tree, which is the
# wiring the standalone PMW3901 bring-up reads the chip ID through.
#
# Declared here for the same reason as PID_MASS_KG below: flight_controller-flow.overlay and
# docs/flight-on-fpga.md both instruct the operator to pass -DCS_GPIO_PIN=0 for an FPGA flow
# build, and until flow.c grew an #ifndef around its default that -D was silently discarded. A
# bare -D on the CMake line is STILL discarded unless the name is listed in
# target_compile_definitions, which is what this pair of lines fixes -- so a --mode can now carry
# the right chip-select instead of it being a remembered command-line flag.
```

**original line 171, before `set(PID_MASS_KG         0.032f CACHE STRING "airframe mass for the PID altitude feedforwar`**

```
# Airframe mass, in kg, feeding the PID cascade's altitude thrust feedforward.
#
# This is the SAME class of trap as ROSE_AUTOFLIGHT above, and it caught the flight build:
# PID_MASS_KG existed ONLY as an `#ifndef` inside controller_pid.cpp and appeared nowhere in
# target_compile_definitions, so `-DPID_MASS_KG=0.060f` on the CMake line set a cache variable
# that nothing read and the image silently kept the 32 g Crazyflie default. docs/FLIGHT_BUILD.md
# works around that by smuggling it through EXTRA_CPPFLAGS, under a heading that says in capitals
# that these are NOT CMake knobs. Declaring it here makes it one, so a --mode can set it.
#
# It matters because the altitude loop is a PD with no integrator: the feedforward IS how the
# loop reaches hover thrust, and a mass that is half the truth cannot get there at all. riskybird
# v3 measures ~60 g against the 32 g default.
#
# The default below matches controller_pid.cpp's #ifndef exactly, so adding this changes no
# existing build.
```

**original line 341, before `set(ROSE_CAMERA_DMA "" CACHE STRING "1=upstream background camera DMA")`**

```
# Both parents used ROSE_CAMERA for different capture implementations.
# Keep still-photo ROSE_CAMERA; select upstream DMA with ROSE_CAMERA_DMA.
# Empty values preserve existing EXTRA_CPPFLAGS overrides.
```


### `samples/rose_flight_controller/boards/chipyard_riscv64.conf`  (1 blocks)

**original line 1, before `# SiFive console UART @ 50 MHz peripheral clock -> 115200 baud on /dev/ttyUSB1.`**

```
# riskybird v3 flight controller on the FPGA Rocket (chipyard_riscv64), DroneFullDDR shell.
# Real sensor drivers bound by boards/chipyard_riscv64.overlay. Telemetry goes out over the ESP
# bridge (uart1), so no WiFi here; motors are inhibited for sensor/estimator bring-up.
```


### `samples/rose_flight_controller/boards/esp32c6_devkitc_hpcore.overlay`  (1 blocks)

**original line 167, before `pwm_motors: pwm_motors {`**

```
	/* 4 motor PWM outputs for the flight controller's `motors` alias.
	 * Index maps: u[0]->M1(GPIO21) u[1]->M2(GPIO20) u[2]->M3(GPIO23) u[3]->M4(GPIO22).
	 * 20 kHz (50000 ns); app maps thrust->duty and HARD-CAPS it in send_control(). */
```


### `samples/rose_flight_controller/boards/spike_riscv64.overlay`  (1 blocks)

**original line 1, before `/ {`**

```
/* RoSE co-sim overlay for the shared flight controller.
 *
 * Declares the RoSE bridge adapter (control MMIO @0x2000, DMA-complete IRQ = PLIC src 3)
 * and the VIRTUAL sensor devices that hang off it. The app binds sensors through the
 * standard aliases (bmi088-accel/-gyro, flow, tof) exactly as on real hardware; here they
 * resolve to the ucbbar,rose-* drivers that fetch from the RoSE bridge. Command IDs /
 * reqrsp channels match config_gym_IsaacCrazyflieSensorEnv-v0.yaml.
 */
```


### `samples/rose_flight_controller/src/attitude_mahony.hpp`  (1 blocks)

**original line 55, before `void set_yaw(float psi)`**

```
	/* One-time heading calibration: seed a LEVEL quaternion at yaw = psi (roll=pitch=0).
	 * The Mahony filter has no absolute yaw reference (gyro-only), so on the co-sim spawn we
	 * calibrate the initial heading to the known takeoff yaw ONCE; the gyro then carries it
	 * forward closed-loop. Mirrors the tof-based z-init -- a one-time seed, NOT continuous GT. */
```


### `samples/rose_flight_controller/src/estimator.hpp`  (1 blocks)

**original line 34, before `/* Whether the vehicle is flying (armed). Estimators that treat a large ToF step as a floo`**

```
	/* One estimator step. The IMU + optical flow are sampled every call (fast); the ToF
	 * height is LOW-RATE (~20-40 ms) so it is only fused when a fresh sample is available.
	 *   accel:      body-frame specific force (m/s^2)   [ax, ay, az]
	 *   gyro:       body-frame angular rate   (rad/s)   [gx, gy, gz]
	 *   flow:       body-frame horizontal velocity (m/s)[vx, vy]; used only if flow_valid
	 *   flow_valid: false on a flow dropout (stale/no sample) -> run velocity predict-only
	 *   height:     downward ToF SLANT range (m); used only if tof_valid (tilt-corrected inside)
	 *   tof_valid:  true on steps where a fresh ToF sample arrived
	 *   baro_rel:   barometer altitude relative to the arm reference (m); used only if baro_valid.
	 *               OPTIONAL (ROSE_BARO): a smooth, tilt-immune altitude that fills ToF dropouts
	 *               (large tilt -> beam off-vertical) and coasts through ToF step-jumps (obstacle/
	 *               desk edge). Pass 0/false to ignore it -> the filter is unchanged (backward compat).
	 *   baro_valid: true when a fresh/valid barometer sample is available
	 *   dt:         control period (s)                                                  */
```


### `samples/rose_flight_controller/src/estimator_ekf.cpp`  (4 blocks)

**original line 77, before `tof_gate  = 0.0f;`**

```
	/* ToF position gate DISABLED (0), for exactly the reason the flow gate above is.
	 *
	 * The same latching divergence was measured on this bench in ALTITUDE: sitting
	 * motionless, z ran 0 -> +4177 m at ~80 m/s and accelerating while the ToF read a
	 * steady 0.006-0.008 m and reported valid the whole time (and -11287 m on a longer
	 * run). Once accel bias walks z past the gate, the good 0.007 m reading has a huge
	 * residual against the diverged state, is rejected as an outlier, and every
	 * subsequent good reading is rejected too -- predict-only forever, z unbounded.
	 *
	 * That is the identical mechanism written up above for flow (est-v -> 152 m/s while
	 * flow read ~0/ok), and the argument transfers verbatim: a fixed chi-square gate
	 * cannot tell "bad measurement" from "good measurement vs a diverged state". The
	 * gate was kept for position because a ToF step-jump (an obstacle passing under the
	 * vehicle) reads as an outlier -- but a step-jump costs one wrong sample, whereas a
	 * latched gate costs every sample from then on. Unbounded is worse than wrong.
	 *
	 * Safe only together with the vertical clamps added below: as with flow, the
	 * measurement is ALWAYS allowed to pull the state back, and the state itself is
	 * bounded so a garbage estimate can never reach the controller. */
```

**original line 121, before `float ctilt = R[8];`**

```
	/* Down-ToF gives a SLANT range; convert to VERTICAL height with THIS estimator's FRESH attitude:
	 * cos(tilt) = R[8] (world-z projection of the body-down beam), exact -- no cached/Gibbs approx.
	 * Past ~87 deg off vertical (R[8] <= 0.05) the beam no longer measures the floor below, so treat
	 * the sample as unavailable. This tilt/height fusion is the ToF measurement model, so it lives
	 * here (not as a main.cpp preprocessing step); main.cpp passes the raw slant. */
```

**original line 186, before `const float ZVMAX = 5.0f;    /* m/s climb/descent no brushed 1S airframe exceeds */`**

```
	/* The same backstop vertically, which kx/ky had and kz did not -- the omission that
	 * let altitude run to thousands of metres on the bench while horizontal stayed sane.
	 * The ToF is a POSITION measurement, so bound the position as well as the velocity:
	 * a rejected-then-unbounded z is what fed the controller a huge thrust command in the
	 * fly-away this vehicle already had.
	 *
	 * Bounds are deliberately far outside anything this airframe does indoors, so they
	 * never shape a real estimate -- they only stop a diverged one from being actionable.
	 * Below ground is bounded too: z is height above the start pose, and a small negative
	 * excursion is legitimate if the drone is lifted off a table, but metres of it is not. */
```

**original line 206, before `const float lim = 0.95f * rmax;`**

```
	/* Only fuse a pair when BOTH facing walls are within range (a valid two-sided reference).
	 * (d_right - d_left)/2 is the lateral position relative to the corridor center; likewise
	 * (d_back - d_front)/2 for longitudinal. These are POSITION measurements (H=[1,0,0]) that
	 * anchor kx/ky, which flow (velocity only) cannot -- removing horizontal drift and making
	 * the position observable for waypoint control. The corridor center is the estimator's
	 * origin (init pose), matching how the vehicle is placed at the corridor midline. */
```


### `samples/rose_flight_controller/src/estimator_ekf.hpp`  (1 blocks)

**original line 25, before `struct Kf3 {`**

```
/* 3-state [pos, vel, accel_bias] Kalman filter for one translational axis.
 *
 * The accel-bias state `ba` is the estimator-hardening fix (stress plan section 4, item 1):
 * a constant accelerometer bias, fed through predict, otherwise shows up as a persistent
 * measurement innovation that a 2-state filter absorbs into a *position* offset -> with the
 * no-integrator controller that becomes a steady altitude offset (the dominant L1/L2 noise
 * failure). With a bias state the filter attributes that persistent innovation to `ba`,
 * estimates it (observable via ToF position for z, optical-flow velocity for x/y), and
 * subtracts it in predict, so pos/vel are unbiased. The Kalman gain sets the sign, so this
 * is self-correcting (unlike a hand-tuned integral trim). Reduces to the old Kf2 behavior if
 * sigma_ba2 -> 0 and P22 -> 0.
 */
```


### `samples/rose_flight_controller/src/fc_rocc_fw.c`  (1 blocks)

**original line 51, before `/* ---- fixed-point helpers (integer only) ---- */`**

```
/* re-init just the pose (x,y,z,quat) if the estimator is reset in flight.
 * (reg indices: from FCR_INIT the state regs keep their boot values; to reset
 *  pose, CFG-write the pos/quat regs -- exposed via the map if needed.) */
```


### `samples/rose_flight_controller/src/fc_shared_math.h`  (1 blocks)

**original line 14, before `static inline float fc_yaw_from_gibbs(const float *r)`**

```
/* Heading (rad) of the body x axis in the world frame, from the Gibbs attitude r = state[3..5].
 * q = (1, r)/|(1, r)|, so yaw = atan2(R[1][0], R[0][0]) with the common 1/|q|^2 cancelled. Exact at
 * any tilt; for pure yaw it reduces to 2*atan(r3). */
```


### `samples/rose_flight_controller/src/flow.h`  (1 blocks)

**original line 28, before `void flow_get(float *ang_x, float *ang_y, int *squal, bool *valid);`**

```
/* Non-blocking snapshot of the latest flow sample.
 *   ang_x, ang_y : body-frame optical-flow ANGULAR rate (rad/s), remapped to the drone frame.
 *                  Body velocity (m/s) = ang * height_m.  (+x fwd, +y left)
 *   squal        : surface quality of the sample (0..~128; higher = more trustworthy)
 *   valid        : true iff the sample is fresh AND squal >= the floor (caller should also
 *                  require a valid ToF height before using it as velocity).
 */
```


### `samples/rose_flight_controller/src/main.cpp`  (26 blocks)

**original line 231, before `#ifndef CTRL_ITERS`**

```
/* Iteration count. Default 5000 suits the RoSE co-sim (~max_sim_time). On real HW the loop now
 * runs ~1 kHz, so 5000 iters is only ~7 s -- override (-DCTRL_ITERS=...) for a longer bench run.
 * CTRL_ITERS=0 -> run FOREVER (no cap): the control/telemetry loop never exits, so a tethered
 * debug session (e.g. state_viz) keeps receiving data instead of the link "dropping" when the
 * iteration cap is hit. Flight builds keep a finite cap so the loop ends + flushes the log. */
```

**original line 263, before `#ifndef ROSE_TELEM_CONSOLE`**

```
/* 0 = do not print the telemetry/flow lines on the console (uart0), only queue them to the ESP.
 * The console is a polled 115200 link, so each line cost the control loop ~47 ms; in flight the
 * console cable is not even attached. Boot banners and events still print. */
```

**original line 285, before `#ifndef ROSE_BATT_REPORT_ONLY`**

```
/* Report-only battery sense: compile the ADC read and the telemetry, but do NOT let the reading
 * reach an actuator or the estop.
 *
 * ROSE_BATT_SENSE=1 on its own makes g_vbat a CONTROL INPUT in two places -- send_control()
 * multiplies every motor duty by clamp(BATT_NOMINAL_V/g_vbat, [1, BATT_SCALE_MAX]), and
 * safety_violation() latches the emergency estop below BATT_CUTOFF_V. Both are correct once the
 * AIN5 channel and the 200k/100k scaling have been CONFIRMED against a meter on this carrier, and
 * neither is correct before then, because the failure mode is not a garbage reading (those are
 * already rejected) but a PLAUSIBLE WRONG one:
 *
 *   - a reading in [1.0, 3.8) V silently boosts commanded duty, up to +30 % at the clamp. The
 *     operator sees the duty they asked for in telemetry and the motors turn harder than that.
 *   - a reading in [1.0, 3.2) V estops a bench run that has nothing wrong with it, which reads
 *     from a remote console exactly like a real fault.
 *
 * Neither is acceptable to switch on, remotely, for a sensor nobody has yet put a meter against.
 * With this set, g_vbat is telemetry and nothing else -- so the ONE fact a remote operator needs
 * (is the pack connected, i.e. can a motor physically turn) becomes observable WITHOUT changing
 * what the motors do. Promote a mode to the full behaviour by dropping this from its entry in
 * tools/rb/boards.py, once the hardware check in the battery-sense banner below has been done.
 *
 * Defaults to 0 = full behaviour, so --mode autoflight -- which turns ROSE_BATT_SENSE on
 * deliberately, for a flight, with the arm gate and the cutoff as the point -- is unchanged. */
```

**original line 366, before `static inline float batt_thrust_scale(void)`**

```
/* Motor-duty multiplier that compensates for pack sag. Returns 1.0 (no-op) when battery sense is
 * disabled or g_vbat looks invalid (0 / absurd); otherwise clamp(BATT_NOMINAL_V/g_vbat, [1, max]).
 * Never REDUCES thrust (a fresh pack above nominal clamps to 1.0). */
```

**original line 851, before `static inline float tilt_rad_from_gibbs(const float *state)`**

```
/* Rodrigues/Gibbs magnitude of the roll+pitch part -> true tilt angle from vertical, in radians.
 * Exact for a single-axis rotation; for a combined roll/pitch it is the half-angle of the combined
 * rotation, which is what an envelope wants anyway. Saturates gracefully: r -> inf as theta -> 180,
 * and atanf() simply approaches pi/2, so a tumbling frame reads pi rather than wrapping. */
```

**original line 869, before `#ifndef SAFE_MAX_YAW_RATE_RADPS`**

```
/* Sustained YAW spin, on gyro z low-passed (tau SAFE_YAW_LP_TAU_MS) and held SAFE_YAW_DEBOUNCE_MS.
 * flight-logs T81/T82 (2026-09-25): a yaw torque larger than the YAW_AUTH_FRAC clamp spun the frame
 * at ~2 rad/s from liftoff; at 8 cm the legs caught the floor and it tipped (97 deg) a second later,
 * long before the 10 rad/s tumble limit. Replayed over every armed trial of 09-23..25: good flights
 * never held more than 0.9 rad/s for 200 ms; T02/T04/T31/T82 held 1.8..4.1. Default = the tumble
 * limit, so builds that have flown are unchanged. */
```

**original line 917, before `#ifndef SAFE_ACC_TRUST_LO_MPS2`**

```
/* Trust the accelerometer's DIRECTION only inside this band. Outside it, |a| is not gravity and the
 * two magnitude tests above own the case.
 *
 * WHETHER TO WIDEN THIS WAS THE HARDEST CALL IN THE 2026-09-21 SAFETY AUDIT, because this band is
 * the one place a test in this guard can switch itself off, and prop vibration is exactly what
 * pushes |a| out of it. The decision is NOT TO WIDEN. The reasoning, in full, so that the next
 * person to reach for these numbers argues with it rather than guessing at it:
 *
 * WHAT IS STILL TRUE OUTSIDE THE BAND. Free-fall and impact are magnitude tests evaluated BEFORE
 * this check, so they never stop. est tilt, rate, velocity and height are computed after this
 * returns, from the estimator and the gyro, and never touch this path. Exactly ONE of the seven
 * tests suspends -- the accelerometer's DIRECTION -- and the estimator's tilt covers the same
 * failure by a different route. That is not a hole; it is a degradation to six tests from seven.
 * On the bench it was the estimator test that actually fired ("47.457 deg est-tilt") precisely
 * BECAUSE hand-tilting the frame had pushed |a| out of this band. The pair works.
 *
 * WHY WIDENING WOULD NOT BUY WHAT IT LOOKS LIKE IT BUYS. Outside the band |a| is not gravity, so
 * asin(|horiz|/|a|) is not attitude. Under thrust- or vibration-dominated |a| the horizontal part
 * stays small relative to a LARGER total, so the formula UNDER-reports the tilt. A widened band
 * therefore does not gain a test that trips; it gains a test that reads a plausible small number
 * and does not trip. Against a limit, "absent" and "silently under-reporting" fail identically.
 *
 * WHY WIDENING WOULD ACTIVELY COST SOMETHING. g_guard_tilt_rad is what the telemetry line prints
 * as accNdeg, and the whole pre-flight proof that the guard is alive is "tilt the frame by hand and
 * watch acc follow" -- see docs/tethered-flight-attempt.md. Suspended, it publishes pi, which
 * prints as acc180deg: an unmistakable "I do not know". Widened, it would publish a believable
 * wrong angle instead. Trading an honest refusal for a plausible fiction is the wrong trade in a
 * device whose previous failure was a guard that looked like it was working.
 *
 * WHAT THE MEASUREMENT SAYS. Props ON, on the bench: |a| ranged 7.85 .. 12.46 m/s^2 and 0 of 44
 * samples fell outside this band. It was not being hit. The honest caveat is that this was at the
 * 10 % bench cap, and nobody has sampled |a| at the 65-75 % duty a tethered hover needs.
 *
 * SO INSTEAD OF WIDENING, MAKE IT COUNTABLE. g_guard_acc_skips counts every sample the direction
 * test sits out. At rest it stays 0; if it climbs with props spinning, the accelerometer test is
 * effectively off and the estimator test is carrying the attitude envelope alone -- which is a
 * thing to know and act on, not a thing to hide behind a wider band. The telemetry line and
 * hardware/flight/guard-check.gdb both report it. */
```

**original line 1033, before `#define ARM_MAX_TILT_RAD    0.20f   /* 11.5 deg, and now genuinely 11.5 deg */`**

```
/* TRUE radians, compared against tilt_rad_from_gibbs(), not against the raw Gibbs parameter.
 * The old 0.10 was commented "~5.7 deg" and, read as Gibbs, was really 2*atan(0.10) = 11.4 deg --
 * the same units bug that let the safety envelope sit at 90 deg while claiming 57. 0.20 rad is
 * 11.5 deg, so the gate keeps the angle it has actually been enforcing all along and only its name
 * changes. Tighten it deliberately if the bench wants a flatter start; do not tighten it by
 * accident, because arming that cannot complete is its own kind of failure. */
```

**original line 1449, before `static volatile float g_last_duty[NACTIONS];`**

```
/* Duty per motor as sent (u + 0.583, clamped to [0,1]), for the telemetry line's duty=[...]
 * field. The PWM target keeps its own copy of what it wrote; without this one the RoSE build
 * does not compile, because TELEM_LINE_ARGS names g_last_duty on both targets. */
```

**original line 1513, before `#ifndef MOTOR_DUTY_CEILING`**

```
/* ---- MOTOR_MAX_DUTY IS A SCALE, NOT A CLAMP -- and why a second knob exists.
 *
 * Read actuator_duty() below before setting either of these for a flight test.
 * On the bench (non-autoflight) path MOTOR_MAX_DUTY is applied as the LAST
 * step, as a MULTIPLIER on a duty that is already physical:
 *
 *     duty[i] = (u[i] + 0.583) ... anti-saturation cut at 1.0 ... * MOTOR_MAX_DUTY
 *
 * That is right for a propellers-off bench run -- every motor still responds
 * and the differential is visible at a duty too low to lift anything -- and it
 * is WRONG as a flight cap, for a reason that is easy to miss and expensive to
 * discover with props on:
 *
 *   the controller's output IS the physical duty it wants. u + 0.583 round-trips
 *   controller_pid.cpp's forceToVoltage() exactly. Hover on this airframe needs
 *   ~0.65-0.71 duty (FLIGHT_BUILD.md: "hover needs ~65%"; FLIGHT_TUNING_LOG.md:
 *   "~71 % hover duty"). Set MOTOR_MAX_DUTY to 0.75 "as a 75 % cap" and the
 *   motors get 0.71 * 0.75 = 0.53 at the controller's hover command -- about
 *   55 % of hover THRUST, since thrust goes as duty^2. The drone cannot hover.
 *   Worse, it does not fail cleanly: while the altitude error is large the loop
 *   saturates, the scaled command sits at 0.75 and the drone climbs hard; as it
 *   approaches the setpoint the command falls back toward 0.71, the scale bites,
 *   and thrust collapses. That is a porpoise, with props on, on a tether.
 *
 * MOTOR_DUTY_CEILING is the knob that means what "cap" sounds like. It replaces
 * the hard-coded 1.0 the bench path's ATTITUDE-PRIORITY ANTI-SATURATION cut
 * works against, so exceeding it lowers the COLLECTIVE and preserves the
 * differential -- the same semantics AUTOFLIGHT_MAX_DUTY already has on the
 * autoflight path, and the reason a per-motor clamp is the wrong tool here (a
 * clamp flattens four commands into four equal numbers = no attitude authority,
 * exactly when the vehicle is asking for the most thrust).
 *
 * Default 1.0f, so every existing build is bit-identical: the cut compares
 * against 1.0 as before and no clamp fires below it.
 *
 * FOR A TETHERED FLIGHT ATTEMPT the pair is:
 *
 *     RB_CMAKE_ARGS="-DMOTOR_MAX_DUTY=1.0f -DMOTOR_DUTY_CEILING=0.75f"
 *
 * Both are CMake cache variables listed in target_compile_definitions (see
 * CMakeLists.txt), so RB_CMAKE_ARGS is what reaches them; a bare -D of a name
 * that is NOT listed there is discarded, which is the trap that CMakeLists
 * already documents for PID_MASS_KG and CS_GPIO_PIN. Cache variables also
 * PERSIST in a build tree, so use --pristine always when switching a build tree
 * between a flight configuration and a bench one, and read the value back off
 * the DUTY CHAIN boot banner rather than trusting the command line.
 *
 * AND IT IS NOT THE LAST CEILING. workloads/esp_motors applies its own,
 * ESP_MOTORS_MAX_DUTY_PCT (default 25 %), in the last component before the
 * gate, and it does not trust this image. Raising only these two still clamps
 * at 25 % at the ESP and looks exactly like a thrust failure. See
 * docs/tethered-flight-attempt.md. */
```

**original line 1757, before `if (!blocked && k_uptime_get() >= (int64_t)ROSE_ACTUATE_TIMEOUT_MS) {`**

```
	/* Bench safety: cut all motors ROSE_ACTUATE_TIMEOUT_MS after boot. The
	 * controller/estimator keep running (still logging) -- only the actuator stops.
	 * NOTE its default is 0, i.e. DISABLED; the commitment gate below is what bounds
	 * motor run time in a default build. */
```

**original line 1809, before `static void motors_startup_pulse(void)`**

```
/* Optional boot "go" signal: pulse all motors at the safety cap for ROSE_START_PULSE_MS, then
 * stop. Used by the handheld IMU tilt test so the operator knows when the stream has started.
 * Runs once in main() BEFORE the control loop, so it is independent of the actuation timeout. */
```

**original line 2043, before `if (k_uptime_get() >= (int64_t)ROSE_ACTUATE_TIMEOUT_MS) {`**

```
	/* Bench safety: stop commanding thrust ROSE_ACTUATE_TIMEOUT_MS after boot.
	 * The controller and estimator keep running; only the actuator stops.
	 * NOTE its default is 0, i.e. DISABLED; the commitment gate below is what
	 * bounds motor run time in a default build. */
```

**original line 2339, before `static void dronet_nav_tick(float dt, int64_t t_now, bool flow_valid)`**

```
/* Latest DroNet command -> g_setpoint[5..7]. Called once per control iteration, before the solve.
 * flow_valid = this frame carried a valid optical-flow sample: without recent flow the velocity the
 * loop regulates is dead-reckoned, so DroNet is disengaged until flow returns. The gap is measured
 * from the sample's own acquisition time -- flow_get() keeps reporting a cached sample valid for
 * FLOW_STALE_MS after it. */
```

**original line 2955, before `{`**

```
	/* Real optical flow (PMW3901): body velocity (m/s) = body angular flow (rad/s) * height (m).
	 * Needs a valid ToF height; SQUAL + staleness gating is inside flow_get(). Overrides the flow=0
	 * default so the estimator gets TRUE horizontal velocity instead of a forced-zero one. */
```

**original line 2993, before `fc_flow_velocity(ax, ay, f->height, g_att_roll, g_att_pitch, g_att_yaw, f->flow);`**

```
			/* f->height is the RAW slant (the estimator tilt-corrects for altitude on its own fresh
			 * R[8]); the flow needs VERTICAL height too, so correct a local copy on the cached attitude.
			 * cos(tilt) = R_zz = (1 - qx^2 - qy^2 + qz^2)/(1 + qx^2 + qy^2 + qz^2) from the Gibbs state. */
```

**original line 3245, before `extern "C" void rose_cmd_estop(void) { g_estop = true; }   /* latched remote kill */`**

```
/* Uplink command hooks. Previously WiFi-only, which meant absent from every FPGA
 * image ever built; ROSE_UART_CMD now compiles them in for the uart1 reader too.
 *
 * telem_wifi.h, named as their declaration site, is NOT IN THIS REPOSITORY --
 * neither it nor telem_wifi.c exists on any branch, though CMakeLists.txt and
 * the include above both reference them under CONFIG_WIFI. These are the
 * definitions and they stand alone; nothing here needs that header.
 *
 * Each hook just pokes a control-loop shared flag consumed on the next
 * iteration -- no locks, no blocking. */
```

**original line 3757, before `safety_banner();`**

```
	/* Say, at boot and in real units, what will stop the motors and how long they may run.
	 * The operator's requirement is to be ACTIVELY AWARE; a state nobody printed is a state
	 * nobody knows they are in. */
```

**original line 3804, before `{`**

```
	/* One-shot ToF calibration: place a target at ROSE_TOF_CAL_MM (mm) in a dark, low-reflection
	 * setup BEFORE reset. Runs offset + crosstalk cal (the latter also enables xtalk compensation).
	 * Results persist until power cycle. Build with -DROSE_TOF_CAL_MM=<distance> to use. */
```

**original line 3833, before `k_thread_create(&tof_thread_data, tof_stack, K_THREAD_STACK_SIZEOF(tof_stack),`**

```
	/* Start the down-ToF fetcher AFTER vl53l1x_reinit so it never fetches an uninitialized device.
	 * Priority below the main control loop (higher number) -- it mostly blocks on I2C anyway, and
	 * the control loop must always preempt it. */
```

**original line 3878, before `#if HAVE_STATUS_LED`**

```
	/* Status LED: start the state-derived pattern renderer (only if the ADS7128 LED config ACK'd
	 * at board_sensor_init). Low priority + edge-only I2C writes -> negligible load on the loop.
	 *
	 * Guarded to match the definitions above: g_led_bus, led_t, led_stack,
	 * status_led_thread, PRIO_LED and STATUS_LED_CH all live inside the same
	 * HAVE_STATUS_LED block, so a board with the expander but no VL53L1X
	 * declared fails to compile here otherwise. */
```

**original line 3936, before `send_control(u);`**

```
				/* COMMAND ZERO FIRST, REPORT AFTERWARDS.
				 *
				 * Everything below this line is slow: printk on this carrier is a
				 * POLLING 115200 console that busy-waits (measured 30-60 ms stalls),
				 * flightlog_flush() writes flash, and after this block the loop still
				 * runs a full controller solve (~30 ms under TinyMPC) before it would
				 * otherwise reach send_control(). Latching g_estop and then talking
				 * would leave the motors driving for all of it. g_estop is already set,
				 * so this call forces every motor to 0 -- and on the ESP-offload path it
				 * transmits an explicit zero-duty ESTOP frame on this tick, because a
				 * flags change bypasses the frame rate limiter. `u` is not read. */
```

**original line 3968, before `static uint32_t reset_seen;`**

```
		/* Soft RESET (uplink cmd): return to the just-booted state WITHOUT a chip reset -- clear the
		 * estop latch, disarm, and re-init the estimator + controller (which clears all integrators).
		 * The gyro-bias cal is KEPT from boot (see gyro_cal_restart above): re-calibrating in the
		 * rushed post-landing window contaminated the bias and made each flight progressively worse.
		 * Runs BEFORE est.update so it takes effect this iteration. (g_reset_gen==reset_seen==0 at
		 * boot -> no spurious reset.) */
```

**original line 4012, before `{`**

```
		/* Emergency watchdog: latch a kill if the airframe leaves its envelope.
		 *
		 * EVALUATED EVERY ITERATION, ARMED OR NOT; only the LATCH is gated on g_armed. The
		 * pre-arm lift-and-place swings the board by hand, fast enough to spike tilt, rate and
		 * flow velocity, and that must not estop before takeoff -- but the guard still has to
		 * LOOK the whole time, for two reasons. The arm gate now cross-checks the
		 * accelerometer's own tilt (g_guard_tilt_rad), which is only published by evaluating
		 * this; and a guard that is not looking while disarmed publishes nothing, so a console
		 * showing 0 could mean "level" or "not running" -- the ambiguity that let a guard sit
		 * three degrees under its trip point for months without anyone noticing.
		 *
		 * Debounced in TIME, not iterations. Same guard, same behaviour, whether the loop is
		 * the PID cascade at ~1.3 ms or TinyMPC at ~35 ms -- the iteration count it used to use
		 * meant 20 ms in one build and 525 ms in the other. */
```

**original line 4050, before `send_control(u);`**

```
				/* COMMAND ZERO FIRST, REPORT AFTERWARDS.
				 *
				 * Everything below this line is slow: printk on this carrier is a
				 * POLLING 115200 console that busy-waits (measured 30-60 ms stalls),
				 * flightlog_flush() writes flash, and after this block the loop still
				 * runs a full controller solve (~30 ms under TinyMPC) before it would
				 * otherwise reach send_control(). Latching g_estop and then talking
				 * would leave the motors driving for all of it. g_estop is already set,
				 * so this call forces every motor to 0 -- and on the ESP-offload path it
				 * transmits an explicit zero-duty ESTOP frame on this tick, because a
				 * flags change bypasses the frame rate limiter. `u` is not read. */
```

**original line 4095, before `{`**

```
		/* Arming = LIFT-AND-PLACE gesture (glitch-reboot-safe): must be picked up past
		 * LIFT_ARM_THRESHOLD_M, then set down level + on-ground + still held for PLACE_CONFIRM_MS.
		 * Then fly the altitude profile until it completes or the hard cap, then disarm.
		 * send_control() gates motors on g_armed the entire time. */
```


### `samples/rose_flight_controller/src/side_tof.c`  (1 blocks)

**original line 188, before `static void dump_grid(int i)`**

```
/* Stream the full flattened grid for one sensor (uses the last read_one() fetch). One line per
 * sensor: "GRID <name>: v0 v1 ... vN" row-major, distance_mm where target_status==5 (valid) else -1.
 * For occlusion mapping via the live heatmap; enabled only in validation builds (-DROSE_BUMPER_GRID=1). */
```


### `samples/rose_flight_controller/tools/build_debug.sh`  (1 blocks)

**original line 2, before `exec "$(dirname "$0")/build.sh" viz`**

```
# Alias for the 'viz' preset (visualize-only, motors OFF, continuous -- for tethered state_viz).
# All presets now live in tools/build.sh. The motors-on continuous bench test is now the 'feel'
# preset:  tools/build.sh feel [motor_duty].
```


### `samples/rose_fused_mpc/boards/spike_riscv64.overlay`  (1 blocks)

**original line 27, before `rose_cam: rose-cam {`**

```
	/* Forward FPV camera (HM01B0-ANA-00FT870, RGB) for DroNet vision nav (ROSE_DRONET_NAV=1).
	 * Frame requested over the bridge (cmd 0x11) and delivered via DMA0. Real HW binds
	 * himax,hm01b0 on DT_ALIAS(fpv) with no app change. */
```


### `samples/rose_fused_mpc/src/main.cpp`  (2 blocks)

**original line 111, before `#ifndef NAV_MODE`**

```
/* Navigation mode (compile-time; select with -DNAV_MODE via CMake, default waypoint):
 *   0 = WAYPOINT: regulate an x POSITION setpoint that ramps 0 -> WAYPOINT_X and holds.
 *   1 = VELOCITY: command a constant forward CRUISE velocity; x-position error is dropped.
 * Both keep the same estimator + TinyMPC; only the reference/error construction differs. */
```

**original line 405, before `{`**

```
	/* Compute-vs-content discriminator, delivered over the WORKING guest->sync data channel
	 * (guest console printk is NOT captured on FPGA; a CRC-in-printk also stalls the loop).
	 * Order-sensitive FNV-1a hash of the exact model INPUTS + raw fp16 OUTPUT bits, sent as an
	 * unknown cmd 0x21 the sync logs+drops. inputs match spike + out differs => Saturn HW fp16
	 * compute; inputs differ => bridge/RTL content corruption. */
```


### `samples/rose_fused_nav/boards/spike_riscv64.overlay`  (1 blocks)

**original line 1, before `/ {`**

```
/* RoSE co-sim overlay for the fused-vision nav controller (M1 transport).
 *
 * Command IDs / reqrsp channels match config_gym_WarehouseFusedNavBridgeEnv-v0.yaml:
 *   - 0x11 DMA ch0 : front_grey int8[5400] served as a GREY 90x60 "frame" (5400 B).
 *   - 0x41 reqrsp  : tof_cross int8[256]  (channel 1) — read raw by the app.
 *   - 0x42 reqrsp  : lowdim float32[21]   (channel 2) — read raw by the app.
 *   - 0x20 action  : (yaw_rate, forward_speed) float32[2] guest->Isaac.
 * The 0x41/0x42 reqrsp reads are issued directly on the adapter (no per-sensor DT node).
 */
```


### `samples/rose_fused_nav/rvv.conf`  (1 blocks)

**original line 1, before `CONFIG_RISCV_ISA_EXT_V=y`**

```
# RVV (curated rvv_f16 kernels) overlay for rose_fused_nav. Spliced via -DROSE_RVV=1.
# Mirrors ModelBlaster harness/backends/rvv_f16.conf: enable V + Zfh (scalar half) + Zvfh
# (vector half); target_riscv.cmake threads _zfh/_zvfh and V into the global -march
# (rv64gcv_zfh_zvfh). Run spike with --isa=rv64gcv_zicntr_zihpm_zfh_zvfh.
```


### `samples/rose_nav_controller/boards/spike_riscv64.overlay`  (1 blocks)

**original line 22, before `rose_cam: rose-cam {`**

```
	/* Forward FPV camera (HM01B0-ANA-00FT870, RGB) for DroNet vision nav (ROSE_DRONET_NAV=1).
	 * Frame requested over the bridge (cmd 0x11) and delivered via DMA0. Real HW binds
	 * himax,hm01b0 on DT_ALIAS(fpv) with no app change. */
```


### `samples/rose_nav_controller/src/main.cpp`  (1 blocks)

**original line 61, before `#ifndef NAV_MODE`**

```
/* Navigation mode (compile-time; select with -DNAV_MODE via CMake, default waypoint):
 *   0 = WAYPOINT: regulate an x POSITION setpoint that ramps 0 -> WAYPOINT_X and holds.
 *   1 = VELOCITY: command a constant forward CRUISE velocity; x-position error is dropped.
 * Both keep the same estimator + TinyMPC; only the reference/error construction differs. */
```


### `samples/tinympc_fp16_bench/prj.conf`  (1 blocks)

**original line 20, before `CONFIG_FPU=y`**

```
# FP config mirrors the validated fp16 build (build_mb_rvv_f16):
#  FPU=y     -> selects RISCV_ISA_EXT_F, which Zfh/Zvfh require for -march.
#  FLOAT_HARD=n -> soft (lp64) ABI; fp16 hardware still used via -march, but no
#                  hardware fp32/fp64 in the calling convention (misa.F=0 safe).
#  FPU_SHARING=n -> no per-thread FP save/restore (no fcsr touched at switch).
```


### `samples/ventuno_ap/xs_periodic/CMakeLists.txt`  (1 blocks)

**original line 6, before `set(XS_OS_DIR "" CACHE PATH "directory containing xs_os.h")`**

```
# xs_os.h: ModelBlaster's portable OS layer (runtime/modelblaster_pool/xs_os.h). Use a copy with
# the C454 fix (xs_os_sleep_until maps the raw counter onto the kernel tick timeline), e.g.
# /scratch2/dima/k3_rt24/esos_build/xs_os_fix. With the unfixed header every release sleeps an
# extra "counter value at Zephyr start" (seconds on this board: the counter runs from SoC reset).
```


### `samples/vfp16_probe/prj.conf`  (1 blocks)

**original line 20, before `CONFIG_FPU=y`**

```
# FP config mirrors the validated fp16 build (build_mb_rvv_f16):
#  FPU=y     -> selects RISCV_ISA_EXT_F, which Zfh/Zvfh require for -march.
#  FLOAT_HARD=n -> soft (lp64) ABI; fp16 hardware still used via -march, but no
#                  hardware fp32/fp64 in the calling convention (misa.F=0 safe).
#  FPU_SHARING=n -> no per-thread FP save/restore (no fcsr touched at switch).
```


### `scripts/build_k3_ap.sh`  (1 blocks)

**original line 2, before `set -euo pipefail`**

```
# Build a sample for the K3 application cores (S-mode Zephyr under OpenSBI).
#   scripts/build_k3_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: k3_ap (default, the real K3), k3_ap/k3_ap/qemu, k3_ap/k3_ap/spike.
# ZEPHYR_BASE must be an upstream Zephyr with S-mode external-SBI support
# (validated: zephyrproject-rtos/zephyr main add26c0, 4.5.99, 2026-11-28);
# the chipyard fork (4.2.99) lacks it. Environment: /scratch/dima/k3_zephyr_ap/env.sh.
# Output: <build-dir>/zephyr/zephyr.bin is the bootable Image (RISC-V Image
# header at offset 0) for U-Boot booti, QEMU -kernel and Spike --kernel.
```


### `scripts/build_k3_rt24.sh`  (1 blocks)

**original line 2, before `set -euo pipefail`**

```
# Build a K3 RT24 sample.
#   scripts/build_k3_rt24.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: k3_rt24 (default, the real core) or k3_rt24/k3_rt24/spike (Spike model).
# Needs ZEPHYR_BASE, ZEPHYR_SDK_INSTALL_DIR, cmake and ninja (scripts/set_envvars_sdk.sh);
# plain CMake, so no west workspace is required.
# Modules: open-amp + libmetal are needed for the rpmsg samples; point
# K3_RT24_MODULES at a directory holding lib/open-amp and hal/libmetal if they are
# not in a west workspace.
```


### `scripts/build_ventuno_ap.sh`  (1 blocks)

**original line 2, before `set -euo pipefail`**

```
# Build a VENTUNO Q application-core sample (Zephyr at EL1 under Gunyah, started from GRUB).
#   scripts/build_ventuno_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: ventuno_q/qcs8275 (default, the real board) or ventuno_q/qcs8275/qemu.
# Needs ZEPHYR_BASE and ZEPHYR_SDK_INSTALL_DIR (an SDK with aarch64-zephyr-elf), cmake, ninja.
# Output: <build-dir>/zephyr/zephyr.efi (EFI loader + image), zephyr.elf, zephyr.bin.
# Alternate load base: add -DEXTRA_DTC_OVERLAY_FILE=<repo>/platform/ventuno_ap/boards/arduino/ventuno_q/overlays/base_c0000000.overlay
```


### `scripts/install_submodules.sh`  (1 blocks)

**original line 2, before `# Ensure script is not being sourced`**

```
# scripts/install_submodules.sh
# Install submodules, Python dependencies, and initialize west workspace.
# This script should be EXECUTED (not sourced) to avoid shell exit on errors.
```


### `scripts/test_ventuno_ap_all.sh`  (1 blocks)

**original line 2, before `set -uo pipefail`**

```
# Build the four VENTUNO Q samples for the QEMU stand-in and boot each through
# edk2 -> GRUB -> chainloader -> EFI loader -> Zephyr (scripts/test_ventuno_ap_qemu.sh).
#   XS_OS_DIR=<dir with C454-fixed xs_os.h> scripts/test_ventuno_ap_all.sh <outdir>
# Pass criteria (serial log): hello_all PASS, smp_test PASS, neon_smoke PASS, xs_periodic
# "sleep_until origin check ok" (no release >= 100 ms late; TCG timing says nothing about the
# board's real lateness). Screenshots of the ramfb "HDMI" in <outdir>/<sample>/screen.png.
```


### `tools/microros/install_agent.sh`  (1 blocks)

**original line 2, before `set -euo pipefail`**

```
# Install the micro-ROS Agent matching our Jazzy-aligned client (libmicroros)
# from the official ROS 2 Jazzy apt repo. Ubuntu 24.04 host required.
#
# Idempotent: skips if already installed.
```
