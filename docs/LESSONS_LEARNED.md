# Lessons learned

These are approaches that looked reasonable and failed on the Titania house-patrol
robot, roughly in the order they were found. Each one shaped the current design. They
are worth reading even if you never use this package: most AMCL setups will meet some of
them.

## The incident that started it

Titania left its charging dock at the start of a patrol. The planner could not plan from
the docked pose, so Nav2's recovery spun the robot while it was still in the dock. The
dock caught it and twisted it about 90 deg, while the wheels reported almost no turn. An
IMU shock triggered the first watchdog. It seeded AMCL at "the last trusted pose", which
was the startup pose, 86 s old and 90 deg wrong. It then declared convergence while the
EKF still believed the robot was spinning. When the local stage timed out, it called
AMCL's global localization, and AMCL converged **confidently, 10.6 m away, in another
room**.

Every step was locally reasonable. Together they turned a dock twist into a lost robot.

## What did not work

1. **Subtracting the map pose from the odom pose.** They are in different frames, and
   AMCL moves the map→odom transform all the time. *Compare relative motions over the
   same interval instead.*
2. **Raw accelerometer magnitude as a collision detector.** A still accelerometer reads
   9.8 m/s², and some read |g| 14 % high. *Use `||a| − g|`, a threshold set from your
   IMU's own driving noise, and several consecutive samples.*
3. **AMCL random-particle injection** (`recovery_alpha_fast/slow`). When a sparse hallway
   opened into a room, the likelihood dropped, random particles landed somewhere that
   matched better, and the pose jumped metres. *Turn it off; reseed locally instead.*
4. **Escalating to global localization.** In a building of similar corridors it produced
   the confident 10.6 m error. *Never escalate automatically. Pause and ask, or use a
   whole-map search that acts only on repeated, unambiguous, confident matches
   (wr_where_am_i).*
5. **A stale, unpropagated anchor.** "The last good pose" is only good if you know how
   the robot moved since. *Store the odometry pose with the map pose, and carry it
   forward.*
6. **Trusted-pose thresholds the system never meets.** The anchor required covariance
   that correctly-localized AMCL rarely reported, so it was never refreshed. *Set
   thresholds from the distribution your system actually produces.*
7. **The EKF rejecting wheel twist.** `odom0_twist_rejection_threshold` made the EKF
   reject a "stopped" wheel reading after a collision mid-spin. It dead-reckoned the spin
   for 3 s, then jumped 1.26 rad. *If the wheels are your EKF's only input, do not let it
   reject them.*
8. **"Converged" while moving.** Covariance alone declared success while phantom odometry
   still drove AMCL's motion updates. *Require the robot to be still on every source.*
9. **Fusing a biased gyro into the EKF.** A 0.1-0.27 deg/s bias rotated the odom frame at
   rest. *Keep the gyro out of the EKF and use it where the bias can be learned (wheels
   known still).*
10. **Shrinking the robot so planning succeeds.** Hiding a localization error near a wall
    by reducing the footprint raises the collision risk. *Fix localization instead.*
11. **Mission logic fighting recovery.** The patrol treated the watchdog's seed on
    `/initialpose` as an operator relocalizing the robot, and stopped. It also re-sent its
    goal after every cancel, restarting Nav2's recovery spin each time. *A cancel during
    recovery is a pause. Ignore `/initialpose` while recovery is active.*
12. **Treating every shock as "lost".** Of ten shock-triggered recoveries in one patrol,
    all ten were unnecessary. One cancelled a docking goal; docking re-sent its staging
    goal, the robot drove 4.8 m, and it got lost for real. *A shock is a reason to check
    the scan against the map, not to reseed.*
13. **Seeding while moving or tilted.** A seed published with the robot pitched 7-13 deg
    on a door threshold fed AMCL tilted scans. *Wait for still and level (bounded by a
    timeout).*
14. **"Converged" at the seed's own width.** A convergence threshold equal to the seed's
    0.30 m std meant a seed that had not moved, or had moved the wrong way, was converged
    by definition. *The test must be clearly tighter than the perturbation.*
15. **Trusting AMCL's likelihood field near solid regions.** Furniture drawn as filled
    blocks attracts the cloud: AMCL sat 0.25 m inside a cabinet with a good score and a
    shrinking covariance. *Judge poses against map edges with an independent fit.*
16. **Waiting for a cluttered room to tighten the cloud.** Furniture not in the map
    flattens AMCL's likelihood. The cloud stayed at 0.2-0.4 m with a correct mean, and
    each wider reseed made it worse; a wide yaw let it settle on a 90 deg alias of the
    rectangular room. *Accept a loose cloud whose mean the scan confirms relative to its
    neighbours, and keep a gyro heading narrow.*
17. **A local check "confirming" a pose 9 m away.** After a start in an unexpected place,
    the local scan check, which only searches ±0.3 m, found nothing better nearby and
    confirmed AMCL at the dock pose. The robot was in a bedroom doorway. *A whole-map
    opinion (wr_where_am_i) must be able to veto the local one.*
18. **Acting on a gyro/wheel disagreement when the scan says AMCL is right.** Door-lip
    wheel slip accumulated 23 deg of disagreement; two docking turns pushed it past the
    threshold and cancelled docking with AMCL correct. *Let a strong scan fit dismiss it.*

## General rules

- Compare like with like.
- Prefer a paused robot to a confident wrong pose.
- An anchor is only as good as the motion model that carries it forward. Keep an
  independent heading.
- Calibrate thresholds from the numbers your robot produces, not the defaults you hoped
  for.
- Recovery is a coordination problem: navigation, mission logic and the localization
  monitor must agree on what "paused", "lost" and "stuck" mean.
- Do not let the estimator grade itself.
- **Record everything.** Most of this design came from reading bags line by line. Record
  `/diagnostics`, `/amcl_pose`, odometry, IMUs, `/scan` and `/tf` on every run.
