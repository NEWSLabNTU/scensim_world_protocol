//! The tracked start-and-stop case (scensim issue 246): a body SSv2 holds still, then starts
//! at its Init speed, cruises, brakes to a stop and stands, as SSv2 drives a lead car. A
//! follower that reads the lead's measured velocity sees the body, not SSv2's numbers, so the
//! body must move as SSv2 says: its measured speed within `SPEED_TOL` of SSv2's on every frame
//! from the logic start, and its pose within `POSE_TOL` of SSv2's.

/// Frames SSv2 holds the body still before its logic starts (no twist).
pub const HELD_FRAMES: usize = 10;
/// The Init speed, m/s, and the frames at it after the logic start's frame.
pub const START_SPEED: f64 = 8.0;
pub const CRUISE_FRAMES: usize = 10;
/// The braking, m/s2, to a stop, and the frames standing after it.
pub const DECEL: f64 = 4.0;
pub const STOPPED_FRAMES: usize = 20;
/// Measured speed against SSv2's, m/s (133, 2026-12-02).
pub const SPEED_TOL: f64 = 0.01;
/// The body's pose against SSv2's, m: the stop deadband (scensim_core's STOP_DEADBAND_M).
pub const POSE_TOL: f64 = 0.05;

/// SSv2's speed and distance along the heading from the spawn, per frame from the logic start
/// (k = 0). On the logic start's frame SSv2 passes the twist while its pose has not moved; from
/// the next it moves the pose by the frame's speed (x_k = x_{k-1} + v_k dt), as SSv2 does.
pub fn profile(dt: f64) -> Vec<(f64, f64)> {
    let mut out = vec![(START_SPEED, 0.0)];
    let mut x = 0.0;
    for _ in 0..CRUISE_FRAMES {
        x += START_SPEED * dt;
        out.push((START_SPEED, x));
    }
    for k in 1.. {
        let v = START_SPEED - DECEL * dt * f64::from(k);
        let v = if v < 1e-9 { 0.0 } else { v };
        x += v * dt;
        out.push((v, x));
        if v == 0.0 {
            break;
        }
    }
    for _ in 0..STOPPED_FRAMES {
        out.push((0.0, x));
    }
    out
}

/// One frame of the body as the server reports it: its speed (m/s), and its distance along
/// the heading and across it from where it stood before the logic start (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    pub speed: f64,
    pub along: f64,
    pub across: f64,
}

/// The verdict over every frame from the logic start: the worst speed and pose errors and the
/// frame of each; a failure names the frame, both values and the bound.
pub fn verdict(ssv2: &[(f64, f64)], seen: &[Seen]) -> Result<String, String> {
    if seen.len() < ssv2.len() {
        return Err(format!(
            "{} of {} frames reported the body",
            seen.len(),
            ssv2.len()
        ));
    }
    let mut worst_v = (0.0_f64, 0usize);
    let mut worst_p = (0.0_f64, 0usize);
    for (k, (&(v, x), s)) in ssv2.iter().zip(seen).enumerate() {
        let ev = (s.speed - v).abs();
        if ev > SPEED_TOL {
            return Err(format!(
                "frame {k} after the logic start: measured {:.4} m/s, SSv2's {v:.4} (bound \
                 {SPEED_TOL})",
                s.speed
            ));
        }
        let ep = (s.along - x).hypot(s.across);
        if ep > POSE_TOL {
            return Err(format!(
                "frame {k} after the logic start: {ep:.4} m from SSv2's pose (along {:.4}, \
                 SSv2's {x:.4}; across {:.4}; bound {POSE_TOL})",
                s.along, s.across
            ));
        }
        if ev > worst_v.0 {
            worst_v = (ev, k);
        }
        if ep > worst_p.0 {
            worst_p = (ep, k);
        }
    }
    Ok(format!(
        "{} frames: speed within {:.4} m/s (frame {}), pose within {:.4} m (frame {})",
        ssv2.len(),
        worst_v.0,
        worst_v.1,
        worst_p.0,
        worst_p.1
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.05;

    fn exact(p: &[(f64, f64)]) -> Vec<Seen> {
        p.iter()
            .map(|&(v, x)| Seen {
                speed: v,
                along: x,
                across: 0.0,
            })
            .collect()
    }

    #[test]
    fn the_profile_starts_in_place_cruises_brakes_and_stands() {
        let p = profile(DT);
        assert_eq!(p[0], (8.0, 0.0));
        assert!((p[1].1 - 0.4).abs() < 1e-12 && p[1].0 == 8.0);
        assert!((p[CRUISE_FRAMES].1 - 4.0).abs() < 1e-9);
        assert!((p[CRUISE_FRAMES + 1].0 - 7.8).abs() < 1e-9);
        let stop = p.iter().position(|&(v, _)| v == 0.0).unwrap();
        assert_eq!(stop, CRUISE_FRAMES + 40);
        assert_eq!(p.len(), stop + 1 + STOPPED_FRAMES);
        let last = p.last().unwrap().1;
        assert!(p[stop..].iter().all(|&(v, x)| v == 0.0 && x == last));
        // 4 m of cruise, then v^2 / 2a less the semi-implicit step's half frame
        assert!((last - (4.0 + 8.0 - 0.5 * 8.0 * DT)).abs() < 1e-9, "{last}");
    }

    #[test]
    fn a_body_that_moves_as_ssv2_says_passes() {
        let p = profile(DT);
        assert!(verdict(&p, &exact(&p)).is_ok());
        let mut s = exact(&p);
        s[30].speed += 0.009;
        s[60].along -= 0.04;
        assert!(verdict(&p, &s).is_ok());
    }

    /// platoon_town01's lead before issue 246: ramped from rest at the force bound.
    #[test]
    fn a_start_ramped_from_rest_fails_on_its_first_frame() {
        let p = profile(DT);
        let mut s = exact(&p);
        s[0].speed = 0.832;
        let e = verdict(&p, &s).unwrap_err();
        assert!(e.starts_with("frame 0 ") && e.contains("0.8320"), "{e}");
    }

    /// ... and stopped by the position term chasing a residual: 0.067 m/s after SSv2's stop.
    #[test]
    fn a_body_still_creeping_after_the_stop_fails() {
        let p = profile(DT);
        let stop = p.iter().position(|&(v, _)| v == 0.0).unwrap();
        let mut s = exact(&p);
        s[stop + 1].speed = 0.067;
        let e = verdict(&p, &s).unwrap_err();
        assert!(e.starts_with(&format!("frame {} ", stop + 1)), "{e}");
    }

    #[test]
    fn a_body_off_ssv2s_pose_fails_and_a_short_report_too() {
        let p = profile(DT);
        let mut s = exact(&p);
        s[5].across = 0.06;
        assert!(verdict(&p, &s).unwrap_err().contains("from SSv2's pose"));
        assert!(verdict(&p, &exact(&p)[..10]).is_err());
    }
}
