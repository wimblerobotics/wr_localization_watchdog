# How the localization watchdog works

The watchdog's job is to notice when AMCL's pose is wrong, stop the robot from acting on
it, and put AMCL back near the truth, **without ever turning a small error into a large
one**. Every rule below exists because something simpler failed on a real robot.
[LESSONS_LEARNED.md](LESSONS_LEARNED.md) tells those stories.

- [1. Principles](#1-principles)
- [2. The state machine](#2-the-state-machine)
- [3. Triggers](#3-triggers)
- [4. The scan-to-map fit](#4-the-scan-to-map-fit)
- [5. Anchors: remembering a pose worth trusting](#5-anchors-remembering-a-pose-worth-trusting)
- [6. The heading gyro](#6-the-heading-gyro)
- [7. Seeding AMCL](#7-seeding-amcl)
- [8. Deciding that recovery worked](#8-deciding-that-recovery-worked)
- [9. Reseeds and the failed stage](#9-reseeds-and-the-failed-stage)
- [10. Working with wr_where_am_i](#10-working-with-wr_where_am_i)
- [11. Operator poses](#11-operator-poses)
- [12. What it publishes](#12-what-it-publishes)
- [13. Cost](#13-cost)

## 1. Principles

1. **Compare like with like.** AMCL's pose (map frame) and odometry's pose (odom frame)
   cannot be subtracted, because AMCL legitimately moves the map→odom transform all the
   time. The watchdog compares *relative motions* over the same interval, each expressed
   in the robot's body frame at the start of the interval.
2. **A paused robot beats a confident wrong pose.** Recovery is local and bounded. The
   watchdog never asks AMCL for a global search.
3. **Do not let the estimator grade itself.** AMCL's covariance and likelihood can both
   look fine at a wrong pose. The independent judge is a scan-to-map fit against the
   *edges* of the map (section 4).
4. **A shock is a reason to look, not a reason to act.** Most bumps leave AMCL correct.
5. **Seed only when the sensors can be believed.** No seed while the robot is moving,
   bouncing, or tilted on a threshold.
6. **A convergence test must be stricter than the perturbation it judges.** A cloud is
   not "converged" at the width of the seed that created it.

## 2. The state machine

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> idle: shock - scan fits, covariance OK ("Shock verified")
    idle --> local: trigger (section 3)
    idle --> verify: where_am_i suspects AMCL\n(not yet repeated, or robot moving)
    verify --> idle: where_am_i agrees / stays unsure / timeout
    verify --> local: where_am_i repeats a confident guess\nwith the robot still (global seed)
    local --> local: not converged in 8 s - reseed wider\n(up to 3 seeds)
    local --> idle: converged and confirmed by the scan
    local --> failed: 3 seeds, no convergence
    failed --> idle: AMCL converges anyway,\nor an operator sets the pose
```

| Stage | Meaning | Navigation |
|---|---|---|
| `idle` | Watching. Monitors run, anchors are recorded | Allowed |
| `local` | Recovering near a known pose: seed, stationary updates, check convergence | Paused (`recovery_active = true`, goals cancelled) |
| `verify` | `wr_where_am_i` thinks AMCL is in the wrong place; stop and look again | Paused |
| `failed` | Bounded recovery did not converge | Paused until AMCL converges or a person sets the pose |

Every transition is logged and published on `/diagnostics` (section 12). The node runs a
5 Hz timer for the stage logic and reacts to messages as they arrive.

## 3. Triggers

Any of these moves the watchdog from `idle` to `local`:

| Trigger | Rule (defaults) | Catches |
|---|---|---|
| **AMCL discontinuity** | AMCL's motion between two updates differs from odometry's motion over the same interval by > 0.40 m or > 20 deg | AMCL jumping to another hallway or through a wall |
| **Odometry discontinuity** | One odometry step longer than `max(0.15 m, 0.80 m/s · dt + 0.05 m)` or turned more than `max(20 deg, 2.5 rad/s · dt + 3 deg)` | EKF jumps, encoder glitches |
| **Verified shock** | IMU shock, then within 4 s the scan fit is displaced twice (or still displaced at the end), or AMCL covariance is poor | Bumps that really moved the robot |
| **Sustained scan/map mismatch** | Scan fit displaced on 3 checks in a row, one every 2 s | Slow drift; AMCL sliding into a solid region of the map |
| **Heading disagreement** | Leaky integral of (gyro yaw − wheel yaw) reaches 30 deg, unless the scan fits AMCL well (fit ≥ 0.45, nothing better nearby, best heading within 5 deg) | Rotation the wheels did not measure: a dock or obstacle twisting the robot |
| **Poor covariance** | AMCL position variance ≥ 0.25 m² or yaw variance ≥ (20 deg)² for 3 s | AMCL saying it is lost |

Notes:

- **Shock detection.** A shock is `||a| − g| ≥ 4.0 m/s²` or `|ω| ≥ 3.5 rad/s` on 3
  consecutive samples less than 0.10 s apart. Using the magnitude minus gravity makes it
  independent of IMU mounting. Requiring three samples rejects single vibration spikes. A
  shock always produces a `Potential collision` event, also on
  `/localization/collision_event`. Without a map or a scan to verify against, a shock
  falls back to starting recovery directly.
- **Shock with no anchor.** A shock before any trusted pose exists is only logged; there
  is nothing to reseed from.
- **Why the heading check can be dismissed.** On Titania, door-lip wheel slip built up
  23 deg of disagreement during a patrol. Two docking turns then took it past 30 deg, and
  the resulting recovery cancelled docking while AMCL was right. A strong, local-optimum
  scan fit is better evidence than an integral of two drifting rates, so in that case the
  disagreement is reset with a `Heading disagreement dismissed` event.
- **No cooldown.** Two bumps in a row are two problems.

## 4. The scan-to-map fit

`scan_map_fit.py` gives the watchdog an opinion of the pose that does not come from AMCL.

**Edge distance map.** When `/map` arrives, the watchdog marks occupied cells (≥ 65)
that touch a free cell as *edges*. It then computes, for every cell, the distance to the
nearest edge, up to 0.5 m (a separable exact Euclidean transform in pure NumPy).

Why edges? AMCL's likelihood field scores a beam by its distance to the nearest
*occupied* cell. A cabinet, closet or counter drawn as a filled block is occupied all the
way through, so a pose that puts the robot slightly *inside* the block scores well.
Titania's AMCL slid 0.25 m into such a block after a threshold bump. Its own score could
not tell the difference (0.58 at both poses), but the edge fit could: 52 % against 20 % of
beams near an edge.

**Fit at a pose.** The scan is transformed into the map using the lidar's mount (from TF)
and the pose. The fit **fraction** is the share of beams (up to 180, range 0.25-8 m) that
end within `scan_fit_tolerance_m` (0.10 m) of an edge.

**Local search.** `local_fit` also scores every pose within ±0.30 m (0.05 m steps) and
±9 deg (3 deg steps), and reports the best fraction and its offset. The **deficit** is
best minus here.

**Displaced.** A pose is displaced when the deficit is ≥ 0.15 (15 % of beams) **and** the
better pose is ≥ 0.15 m away. Yaw-only improvements are ignored: during turns, scan and
pose stamps are a few milliseconds apart, which produces 6-9 deg "better" fits on correct
poses. Large heading errors are caught by the gyro instead. On Titania's recordings these
thresholds flagged every displaced pose and none of 150+ correct ones.

**Relative, not absolute.** A cluttered room lowers the fit of *every* pose, because
furniture that is not in the map returns beams. A correct pose there might fit only 40 %,
against 60 % in a hallway, but it still fits about as well as its neighbours, while a
displaced pose fits clearly worse than the best neighbour. So every test compares a pose
with its own neighbourhood.

The fit is used in five places:

| Where | How |
|---|---|
| Monitor | Every 2 s while idle; 3 displaced results in a row start recovery |
| Shock verification | Every 0.5 s from 1 s to 4 s after a shock |
| Anchors | A pose is not recorded as trusted while the last fit was displaced |
| Seed refinement | If the best fit near the seed is ≥ 0.10 better, the seed moves there |
| Convergence | A converged AMCL pose that is displaced is rejected; a loose cloud whose mean fits as well as anything nearby is accepted (section 8) |

## 5. Anchors: remembering a pose worth trusting

An **anchor** pairs an AMCL pose with the odometry poses (wheel and fused) measured at
the same moment (nearest samples within 0.25 s), and with the integrated gyro yaw and its
continuity "epoch". It is refreshed on every AMCL update that passes all of these:

- the watchdog is idle and no shock check is pending;
- the AMCL step agreed with odometry (no discontinuity);
- covariance is trusted: position variance ≤ 0.04 m² (0.2 m std), yaw ≤ (15 deg)²;
- the last scan fit was not displaced;
- the gyro/wheel heading disagreement is ≤ 10 deg;
- `wr_where_am_i` is not vetoing (section 10).

Keeping the odometry with the map pose is the key idea. An anchor from a minute ago is
still useful, because the watchdog can carry it forward by the odometry motion since then
(section 7). A plain "last good pose" without its odometry is just stale.

The trusted threshold matters too. An early version required 0.04 m² and (10 deg)², which
Titania's correctly-localized AMCL rarely met. The anchor was then 86 s old when it was
needed. The current values come from the measured distribution: median 0.05 m, p90
0.12 m, p95 0.19 m std while correct.

## 6. The heading gyro

Wheels cannot see rotation imposed from outside. If the robot is twisted while the
wheels are commanded straight (a dock catching it, a bumper against a door frame),
wheel odometry, the EKF and AMCL's motion model all believe it did not turn. A gyro sees
it.

- **Any mounting.** The yaw rate is the gyro vector projected onto the measured gravity
  direction. No axis or sign configuration is needed; the accelerometer supplies "up".
- **Bias.** While the wheels report no motion and the rate is within 0.05 rad/s of the
  current bias estimate, the bias follows the rate with a 20 s time constant. The second
  condition keeps a real external twist, with the wheels still, from being learned as
  bias.
- **Freshness.** Data older than 0.25 s is "not fresh". A gap over 0.1 s starts a new
  epoch, and a seed only uses gyro yaw from the same epoch as its anchor.
- **Disagreement.** The watchdog integrates (gyro yaw change − wheel yaw change) at each
  wheel-odometry message, leaking with a 30 s time constant so slow drift from residual
  bias and wheel scale error is forgiven. A dock twist of 90 deg in a few seconds still
  crosses 30 deg easily.
- **Tilt.** The accelerometer's gravity direction, low-passed over 0.2 s, is compared
  with a level reference learned slowly (60 s) while the wheels are still. The robot is
  "level" within 4 deg. This gates seeding (section 7).

## 7. Seeding AMCL

When recovery starts the watchdog publishes `recovery_active = true`, cancels navigation
0.25 s later, and **waits to seed** until the robot is stationary **and** level, for at
most 3 s:

- *Stationary:* fused odometry, fresh wheel odometry and the gyro all report less than
  0.03 m/s and 0.05 rad/s.
- *Level:* within 4 deg of the learned level, when a gyro is configured.

A seed taken mid-bump, with the robot pitched 7-13 deg on a door threshold, once put the
first scans AMCL integrated on the wrong pose. The 3 s limit keeps a robot stuck
vibrating on a threshold from waiting forever.

**Where the seed goes.**

```text
motion   = relative motion from odometry-at-anchor to odometry-now
           (wheel odometry if available, else fused odometry;
            after an odometry jump, the sample before the jump)
seed     = anchor_map_pose ∘ motion
seed.yaw = anchor_map_yaw + (gyro_yaw_now − gyro_yaw_at_anchor)   if the gyro was continuous
seed     = best local scan fit near the seed, if it is ≥ 0.10 better
```

**How wide.** The covariance is honest about what is known:

```text
xy_std  = min(1.0 m,  0.30 m · (1 + 0.5 · attempt) + 0.10 · distance_travelled)
yaw_std = gyro yaw: min(45 deg, 15 deg + 0.03 · |turned angle|)          # not widened per attempt
          else:     min(45 deg, 15 deg · (1 + 0.5 · attempt) + 0.10 · (|turned| + travelled))
```

The caps keep the cloud at the scale of a room feature, never of the building. A
gyro-based heading is not widened on reseeds: the measured gyro/wheel turn ratio was
0.975-1.003, and a wide yaw only lets AMCL settle on a 90 deg rotated alias of a
rectangular room.

With no anchor (nothing trusted yet), recovery does not seed. It keeps navigation paused
and requests stationary updates, and AMCL gets the chance to converge on its own.

While recovering, the watchdog calls AMCL's `request_nomotion_update` every 0.5 s, so a
stationary AMCL keeps integrating scans. It also re-cancels, at most once a second, any
goal accepted on the configured actions.

## 8. Deciding that recovery worked

Recovery completes when, at least 2 s after it started, **either**:

**A. AMCL converged and the scan agrees:**

- 5 consecutive AMCL updates with position variance ≤ 0.0225 m² (0.15 m std), yaw ≤
  (15 deg)², and consistent with odometry;
- the robot is stationary;
- the scan fit at the AMCL pose is **not displaced**. A confident AMCL pose with a
  clearly better fit nearby is a cloud that converged on the wrong pose, and it is
  rejected.

**or B. The scan confirms AMCL's mean even though the cloud is loose** (cluttered rooms),
on 3 checks 1 s apart:

- the robot is stationary, and AMCL has updated since the seed;
- AMCL's std is ≤ 0.35 m and ≤ 25 deg (a cloud, not a spread);
- AMCL's heading is within 20 deg of the seed's (gyro) heading, which rejects rotated
  aliases;
- at least 25 % of beams fit, and the fit is within 0.08 of the best nearby fit.

Path B exists because a stationary AMCL cloud tightens only about 0.03 m/s. In a room full
of furniture that is not in the map, it may never reach 0.15 m with a correct mean.
Titania once sat paused in its hobby room for exactly that reason. A confirmation streak
in progress postpones the next, wider reseed.

Neither path completes while `wr_where_am_i` vetoes the pose (section 10).

## 9. Reseeds and the failed stage

Each seed has `local_recovery_timeout_s` (8 s) to converge. Real recoveries on Titania
took 2.2-5.7 s. Then the watchdog reseeds with the next attempt's wider covariance, up to
`max_seed_attempts` (3). After that the stage is `failed`:

- navigation stays paused and an ERROR diagnostic is published once;
- stationary updates continue, so AMCL can still converge on its own, and path A or B
  then completes recovery normally;
- an operator pose (RViz "2D Pose Estimate") ends it at once.

The worst case is a paused robot asking for help, never a confident wrong pose. Your
mission should alert a person if `recovery_active` stays true for a long time
(Titania: 120 s).

## 10. Working with wr_where_am_i

[wr_where_am_i](https://github.com/wimblerobotics/wr_where_am_i) searches the **whole
map** for the pose that fits the scan best and publishes a verdict on
`/where_am_i/status` (JSON): `agrees`, `differs`, `ambiguous`, `amcl_suspect` or
`no_amcl`. The watchdog only reacts to **confident** `amcl_suspect` verdicts: fit ≥ 0.60
and a margin ≥ 0.10 over the best rival more than 1 m away, or an operator's pick.

| Situation | What the watchdog does |
|---|---|
| A confident `amcl_suspect`, any stage | **Veto** for 25 s: while the guess is more than 0.5 m from AMCL, no anchor is recorded, the heading check is not dismissed, and recovery may not complete. On Titania the local scan check once "confirmed" a seed 9 m from the robot, because it only looks ±0.3 m |
| First confident `amcl_suspect` while idle, or the robot is moving | Enter `verify`: pause navigation. Once the robot is still, call `/where_am_i/guess` every 2 s. `agrees` resumes at once; 3 unconfirmed answers or 30 s also resume. After a `verify` that ends without a seed, the next one waits `verify_cooldown_s` (60 s), so a guess that flips between two places cannot stop the robot every 10 s |
| `global_seed_count` (2) agreeing confident `amcl_suspect`s (within 0.30 m and 15 deg), robot still | **Global seed:** drop the anchor (it is part of the wrong belief), seed AMCL at the guess with 0.15 m / 5 deg std, and run the normal `local` recovery from there. At most one per 30 s (`global_seed_cooldown_s`) |
| An operator's pick (`"operator_pick": true`) | Needs no second agreeing guess and skips both cooldowns |

That is how a robot started away from its expected pose relocalizes itself. On Titania,
a bringup in a bedroom doorway, with AMCL seeded at the dock 9.2 m away, relocalized in
25 s with no operator. Details are in `wr_where_am_i`'s HOW_IT_WORKS.md.

## 11. Operator poses

A message on `/initialpose` that the watchdog did not publish is treated as an operator
pose and trusted. The watchdog remembers its last 20 seeds to tell them apart. It then:

- drops the anchor, any global guess and any where_am_i veto, so nothing from before
  argues with the operator;
- ignores AMCL jumps for 3 s (`external_pose_grace_s`), since AMCL's jump to the new pose
  is not an anomaly;
- ends any active recovery.

## 12. What it publishes

- `/localization/recovery_active` (Bool, latched): the one signal your mission needs.
- `/initialpose`: the seeds.
- `/diagnostics`: one `localization_watchdog: Health` status per second (stage, input
  ages, gyro bias, heading disagreement), plus an event for every decision: `Localization
  recovery started`, `Localization seed published`, `Localization recovery complete`,
  `Localization recovery failed`, `Shock verified`, `Heading disagreement dismissed`,
  `Localization check started`, `Localization recovery restarted`. Each carries key-value
  details (fit fractions, seed pose and width, propagation source, AMCL pose). Record
  `/diagnostics` in your bags: most tuning starts there.
- `/localization/collision_event`: the shock events alone.

[INTERFACES.md](INTERFACES.md) has the full list.

## 13. Cost

On Titania's computer, building the edge map for a 589 × 573-cell map took about 16 ms
(once per map), and one local fit about 14 ms. The monitor runs one fit every 2 s while
idle, and a few per second during recovery, so the watchdog's CPU load is small.
