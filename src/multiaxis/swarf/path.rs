//! The cutter's way along a wall at one depth: smooth stretches placed by
//! `fit`, joined at corners, with its leads (`docs/multi-axis.md` 8.6).
//!
//! At an outside corner the cutter rolls round the corner's ruling. At an
//! inside corner it stops where it touches both walls, which leaves the
//! corner with the cutter's own radius, as any cutter does.
use super::{
    SwarfCorner, SwarfFit, along,
    certify::Patch,
    cross, dot,
    fit::{self, Run},
    flank::{Body, Hold, Seat},
    lerp, norm, sub, unit,
    wall::{facing, nearest, up_of},
};
use crate::{
    kinematics::{Pose, angle_between, rotate, turn_between},
    motion::{AxisLaw, Vec3},
    stock::CancelSignal,
};
use std::f64::consts::{PI, TAU};

/// Poses along the wall with the wall's normal at each.
#[derive(Clone, Debug, Default)]
pub(super) struct Track {
    pub poses: Vec<Pose>,
    pub normals: Vec<Vec3>,
}
impl Track {
    fn push(&mut self, pose: Pose, normal: Vec3) {
        self.poses.push(pose);
        self.normals.push(normal);
    }
}

/// One depth of the cut.
pub(super) struct Band {
    /// Shares of every ruling, from the foot.
    pub band: [f64; 2],
    /// How the cutter's height is held there, for each ruling.
    pub holds: Vec<Hold>,
    /// How much of the rulings over the foot the flank does not reach (mm).
    pub uncut_mm: f64,
}

/// A wall and how it is to be followed.
pub(super) struct Layout<'a> {
    pub body: &'a Body,
    /// On a closed wall the last ruling is the first again.
    pub rulings: &'a [[Vec3; 2]],
    pub closed: bool,
    pub side: f64,
    /// The wall is smooth where its normal turns by less than this at a
    /// ruling.
    pub smooth_rad: f64,
    /// Rolling round a corner, the axis' way is straight over this turn.
    pub roll_rad: f64,
    pub fit: SwarfFit,
    pub resolution_mm: f64,
}

/// A smooth stretch with the cutter on its rulings.
struct Stretch {
    /// The wall's rulings it runs over.
    ids: Vec<usize>,
    rulings: Vec<[Vec3; 2]>,
    seats: Vec<Seat>,
    x: Vec<[f64; 3]>,
    /// Place along `ids`, pose and normal; fewer than `ids` where an inside
    /// corner cuts it short.
    stations: Vec<(f64, Pose, Vec3)>,
    /// The places the inside corners at its two ends leave between them.
    reach: [f64; 2],
}

fn near(p: Vec3) -> String {
    format!("({:.3}, {:.3}, {:.3})", p[0], p[1], p[2])
}

/// How the cutter is held for each depth, the topmost first, and how many
/// of them there are: as few as the flank and `depth_mm` allow.
///
/// `foot`: the contact's height on the cutter at each ruling's foot;
/// `floor`: the hold that gave it, when it is not simply that height.
pub(super) fn bands(
    body: &Body,
    rulings: &[[Vec3; 2]],
    foot: &[f64],
    floor: Option<Hold>,
    depth_mm: Option<f64>,
) -> Result<Vec<Band>, String> {
    let flank = &body.flank;
    let slant = flank.slant();
    let step = depth_mm.unwrap_or(f64::INFINITY).min(slant);
    let mut count = 1f64;
    let mut uncut = 0f64;
    for (r, y) in rulings.iter().zip(foot) {
        let height = norm(sub(r[1], r[0]));
        let reach = (flank.y[1] - y) / flank.cos;
        if reach <= 1e-6 {
            return Err(format!(
                "near {} the cutter's end is held so far below the wall's foot that its cutting length ({:.3} mm) ends below it too; raise the end or use a longer cutter",
                near(r[0]),
                flank.y[1]
            ));
        }
        // Numeric safety: a wall as high as the flank is one pass.
        count = count.max((height / reach.min(step) - 1e-9).ceil());
        uncut = uncut.max((flank.y[0] - y) / flank.cos);
    }
    if count > 1000. {
        return Err(format!(
            "the wall needs {count} passes in depth; allow more depth per pass or use a longer cutter"
        ));
    }
    let lowest = rulings
        .iter()
        .map(|r| norm(sub(r[1], r[0])) / count)
        .fold(f64::INFINITY, f64::min);
    if uncut >= lowest {
        return Err(format!(
            "the cutter's straight flank begins {uncut:.3} mm above the wall's foot, over the whole {lowest:.3} mm it was to cut there; lower the cutter's end, or use one with a smaller corner"
        ));
    }
    let n = count as usize;
    Ok((0..n)
        .rev()
        .map(|k| {
            let band = [k as f64 / count, (k + 1) as f64 / count];
            let middle = (band[0] + band[1]) / 2.;
            let holds = rulings
                .iter()
                .zip(foot)
                .map(|(r, y)| {
                    let height = norm(sub(r[1], r[0]));
                    if k == 0 {
                        return floor.unwrap_or(Hold::Height(y + middle * height * flank.cos));
                    }
                    // Over the depth below: the flank begins a little under
                    // its own band, as far as it has length to spare.
                    let own = height / count;
                    let under = ((slant - own) / 2.).clamp(0., 0.05 * own);
                    Hold::Height(flank.y[0] + (under + own / 2.) * flank.cos)
                })
                .collect();
            Band {
                band,
                holds,
                uncut_mm: if k == 0 { uncut } else { 0. },
            }
        })
        .collect())
}

impl Layout<'_> {
    fn count(&self) -> usize {
        self.rulings.len() - 1
    }

    /// The rulings where the wall turns a corner.
    fn corners(&self) -> Vec<usize> {
        let n = self.count();
        let mut out = vec![];
        for i in 0..n {
            let before = match (i, self.closed) {
                (0, false) => continue,
                (0, true) => n - 1,
                _ => i - 1,
            };
            let r = self.rulings;
            let mut turn = 0f64;
            for v in [0., 0.5, 1.] {
                let a = facing(&r[before], &r[before + 1], 1., v, self.side);
                let b = facing(&r[i], &r[i + 1], 0., v, self.side);
                if let (Some(a), Some(b)) = (a, b) {
                    turn = turn.max(angle_between(a, b));
                }
            }
            if turn > self.smooth_rad {
                out.push(i);
            }
        }
        out
    }

    /// The wall in smooth stretches of its rulings, in order; on a closed
    /// wall with corners the last ends where the first begins.
    fn stretches(&self) -> Vec<Vec<usize>> {
        let (n, corners) = (self.count(), self.corners());
        if !self.closed {
            let mut ends = vec![0];
            ends.extend(corners);
            ends.push(n);
            return ends.windows(2).map(|w| (w[0]..=w[1]).collect()).collect();
        }
        if corners.is_empty() {
            return vec![(0..n).collect()];
        }
        (0..corners.len())
            .map(|j| {
                let from = corners[j];
                let to = corners[(j + 1) % corners.len()];
                let to = if to <= from { to + n } else { to };
                (from..=to).map(|i| i % n).collect()
            })
            .collect()
    }

    /// The cutter's seats on a stretch: the wall's normal half way up the
    /// band, from the parabola through each middle point and its neighbours.
    fn seats(&self, ids: &[usize], loops: bool, band: &Band) -> Result<Vec<Seat>, String> {
        let share = (band.band[0] + band.band[1]) / 2.;
        let points: Vec<Vec3> = ids
            .iter()
            .map(|&i| lerp(self.rulings[i][0], self.rulings[i][1], share))
            .collect();
        let count = points.len();
        let step = |k: usize| sub(points[(k + 1) % count], points[k]);
        let slope = |d: Vec3| {
            let length = norm(d);
            (d.map(|v| v / length), length)
        };
        (0..count)
            .map(|k| {
                let inside = |a: usize, b: usize| {
                    let ((da, la), (db, lb)) = (slope(step(a)), slope(step(b)));
                    lerp(da, db, la / (la + lb))
                };
                let way = if count == 2 {
                    slope(step(0)).0
                } else if loops {
                    inside((k + count - 1) % count, k)
                } else if k == 0 {
                    along(slope(step(0)).0.map(|v| 2. * v), inside(0, 1), -1.)
                } else if k == count - 1 {
                    along(
                        slope(step(k - 1)).0.map(|v| 2. * v),
                        inside(k - 2, k - 1),
                        -1.,
                    )
                } else {
                    inside(k - 1, k)
                };
                let ruling = &self.rulings[ids[k]];
                let up = up_of(ruling);
                let normal = unit(cross(up, way))
                    .filter(|n| n.iter().all(|v| v.is_finite()))
                    .ok_or_else(|| {
                        format!(
                            "near {} the wall's rulings cross or stand still, so it has no direction there; give the guides so that the rulings follow one another",
                            near(points[k])
                        )
                    })?;
                Ok(Seat {
                    point: points[k],
                    up,
                    normal: normal.map(|v| v * self.side),
                    hold: band.holds[ids[k]],
                })
            })
            .collect()
    }

    /// The patches of the wall as this depth cuts them.
    fn patches(&self, ids: &[usize], loops: bool, seats: &[Seat], band: &Band) -> Vec<Patch> {
        let count = if loops { ids.len() } else { ids.len() - 1 };
        (0..count)
            .map(|k| {
                let next = (k + 1) % ids.len();
                let (a, b) = (&self.rulings[ids[k]], &self.rulings[ids[next]]);
                patch(a, b, along(seats[k].normal, seats[next].normal, 1.), band)
            })
            .collect()
    }

    /// The cutter's way along the whole wall at one depth. `spans` keeps, for
    /// each patch, what no inside corner takes from the cut.
    pub fn track(
        &self,
        band: &Band,
        spans: &mut [[f64; 2]],
        kept: &mut Vec<SwarfCorner>,
        cancel: &impl CancelSignal,
    ) -> Result<Track, String> {
        let all = self.stretches();
        let smooth = self.closed && all.len() == 1 && all[0].len() == self.count();
        let mut stretches = vec![];
        for ids in all {
            let seats = self.seats(&ids, smooth, band)?;
            let shortest = ids
                .iter()
                .map(|&i| norm(sub(self.rulings[i][1], self.rulings[i][0])))
                .fold(f64::INFINITY, f64::min);
            let run = Run {
                patches: self.patches(&ids, smooth, &seats, band),
                seats,
                closed: smooth,
                half: shortest * (band.band[1] - band.band[0]) / 2.,
            };
            let x = fit::place(self.body, &run, self.fit, self.resolution_mm, cancel)?;
            let stations = run
                .poses(self.body, &x)
                .into_iter()
                .enumerate()
                .map(|(k, pose)| (k as f64, pose, run.seats[k % run.seats.len()].normal))
                .collect();
            stretches.push(Stretch {
                reach: [0., (ids.len() - 1) as f64],
                rulings: ids.iter().map(|&i| self.rulings[i]).collect(),
                ids,
                seats: run.seats,
                x,
                stations,
            });
        }
        let count = stretches.len();
        let joints = if self.closed && !smooth {
            count
        } else {
            count - 1
        };
        let mut between = vec![];
        for j in 0..joints {
            between.push(self.joint(&mut stretches, j, band, spans, kept)?);
        }
        for s in &stretches {
            if s.reach[0] >= s.reach[1] {
                return Err(format!(
                    "the cutter does not fit between the inside corners near {} and {}: use a smaller one, or cut that wall's ends apart",
                    near(s.rulings[0][0]),
                    near(s.rulings[s.rulings.len() - 1][0])
                ));
            }
        }
        // Where the longest stretch lies in the track, and how long its way
        // is.
        let mut longest = (0..0, 0f64);
        let mut track = Track::default();
        for (j, s) in stretches.iter().enumerate() {
            let from = track.poses.len();
            for &(_, pose, normal) in &s.stations {
                track.push(pose, normal);
            }
            let own = from..track.poses.len();
            let length = track.poses[own.clone()]
                .windows(2)
                .map(|w| norm(sub(w[1].tip, w[0].tip)))
                .sum::<f64>();
            // The first of equals.
            if length > longest.1 + 1e-6 || (longest.0.is_empty() && !own.is_empty()) {
                longest = (own, length);
            }
            if let Some(joint) = between.get(j) {
                for &(pose, normal) in joint {
                    track.push(pose, normal);
                }
            }
        }
        if self.closed && !smooth {
            // A closed cut begins and ends in the middle of its longest
            // stretch, not at a corner.
            let (own, length) = longest;
            let mut start = own.start;
            let mut way = 0.;
            for k in own {
                if way > length / 2. + 1e-6 {
                    break;
                }
                start = k;
                if let Some(next) = track.poses.get(k + 1) {
                    way += norm(sub(next.tip, track.poses[k].tip));
                }
            }
            track.poses.rotate_left(start);
            track.normals.rotate_left(start);
            track.push(track.poses[0], track.normals[0]);
        }
        Ok(track)
    }

    /// The poses between stretch `j` and the next, whose ends an inside
    /// corner cuts short.
    fn joint(
        &self,
        stretches: &mut [Stretch],
        j: usize,
        band: &Band,
        spans: &mut [[f64; 2]],
        kept: &mut Vec<SwarfCorner>,
    ) -> Result<Vec<(Pose, Vec3)>, String> {
        let next = (j + 1) % stretches.len();
        let last = stretches[j].seats.len() - 1;
        let (a, b) = (stretches[j].seats[last], stretches[next].seats[0]);
        let (xa, xb) = (stretches[j].x[last], stretches[next].x[0]);
        let turn = metallic::atan2(
            dot(a.up, cross(a.normal, b.normal)),
            dot(a.normal, b.normal),
        );
        // The wall turns toward the tool at an inside corner.
        if turn * self.side <= 0. || turn.abs() > PI - 1e-6 {
            // A sharp edge turns by half a turn, whose sign is rounding.
            let turn = if turn * self.side > 0. {
                turn - TAU * turn.signum()
            } else {
                turn
            };
            let parts = (turn.abs() / self.roll_rad).ceil().max(1.) as usize;
            return Ok((1..parts)
                .map(|k| {
                    let share = k as f64 / parts as f64;
                    let seat = Seat {
                        normal: rotate(a.up, turn * share, a.normal),
                        ..a
                    };
                    let x = lerp(xa, xb, share);
                    (self.body.pose(&seat, x), seat.normal)
                })
                .collect());
        }
        let ruling = stretches[j].rulings[last];
        let height = norm(sub(ruling[1], ruling[0]));
        let cos = self.body.flank.cos;
        let middle = self.body.contact_height(&a, xa);
        let share = (band.band[0] + band.band[1]) / 2.;
        let low = band.band[0].max(band.uncut_mm / height);
        let shift = (xa[0] + xb[0]) / 2.;
        // The same wall may be on both sides of its one corner.
        let (na, nb) = (last, stretches[next].rulings.len() - 1);
        let (ra, rb) = if next == j {
            (na / 2..na, 0..na.div_ceil(2))
        } else {
            (0..na, 0..nb)
        };
        let mut balls = [([0.; 3], 0.); 2];
        // Where the corner's pose touches each wall, along its rulings.
        let mut places = [na as f64, 0.];
        let mut left = 0f64;
        for (ball, v) in balls.iter_mut().zip([low, band.band[1]]) {
            let y = middle + (v - share) * height * cos;
            let (h, radius) = self.body.flank.ball(y);
            let radius = radius + shift;
            let edge = lerp(ruling[0], ruling[1], v);
            let sum = along(a.normal, b.normal, 1.);
            let mut p = along(edge, sum, radius / (1. + dot(a.normal, b.normal)));
            let mut found = None;
            for _ in 0..60 {
                let (Some(on_a), Some(on_b)) = (
                    nearest(&stretches[j].rulings, ra.clone(), p),
                    nearest(&stretches[next].rulings, rb.clone(), p),
                ) else {
                    break;
                };
                let (Some(ua), Some(ub)) = (unit(sub(p, on_a.point)), unit(sub(p, on_b.point)))
                else {
                    break;
                };
                let (ea, eb) = (radius - on_a.distance, radius - on_b.distance);
                if ea.abs().max(eb.abs()) < 1e-9 {
                    found = Some((on_a, on_b));
                    break;
                }
                let c = dot(ua, ub);
                let det = 1. - c * c;
                if det < 1e-12 {
                    break;
                }
                p = along(along(p, ua, (ea - c * eb) / det), ub, (eb - c * ea) / det);
            }
            let Some((on_a, on_b)) = found else {
                return Err(format!(
                    "the cutter finds no place that touches both walls of the inside corner near {}: use a smaller one, or cut the two walls in operations of their own",
                    near(edge)
                ));
            };
            places[0] = places[0].min(on_a.patch as f64 + on_a.s);
            places[1] = places[1].max(on_b.patch as f64 + on_b.s);
            left = left.max(norm(sub(p, edge)) - radius);
            *ball = (p, h);
        }
        let [(p, hp), (q, hq)] = balls;
        let axis = unit(sub(q, p)).ok_or("a wall's band has no height at its corner")?;
        let pose = Pose {
            tip: along(lerp(p, q, 0.5), axis, -(hp + hq) / 2.),
            axis,
        };
        stretches[j].reach[1] = places[0];
        stretches[next].reach[0] = places[1];
        stretches[j].stations.retain(|s| s.0 < places[0] - 1e-9);
        stretches[next].stations.retain(|s| s.0 > places[1] + 1e-9);
        shorten(&stretches[j].ids, places[0], 1, spans);
        shorten(&stretches[next].ids, places[1], 0, spans);
        kept.push(SwarfCorner {
            at_mm: ruling[0],
            left_mm: left,
        });
        Ok(vec![(
            pose,
            unit(along(a.normal, b.normal, 1.)).unwrap_or(a.normal),
        )])
    }
}

/// Keep the rest of a wall beyond `place` from being asked for: its end
/// (`end` 1) or its beginning (`end` 0).
fn shorten(ids: &[usize], place: f64, end: usize, spans: &mut [[f64; 2]]) {
    for (k, &id) in ids[..ids.len() - 1].iter().enumerate() {
        let share = (place - k as f64).clamp(0., 1.);
        let span = &mut spans[id];
        span[end] = if end == 1 {
            span[1].min(share)
        } else {
            span[0].max(share)
        };
    }
}

/// The wall between two rulings as `band` cuts it.
pub(super) fn patch(a: &[Vec3; 2], b: &[Vec3; 2], normal: Vec3, band: &Band) -> Patch {
    // The flank reaches the same height over the foot everywhere; measured
    // on the shorter ruling it is the larger share.
    let shorter = norm(sub(a[1], a[0])).min(norm(sub(b[1], b[0])));
    Patch {
        foot: [a[0], b[0]],
        head: [a[1], b[1]],
        normal: unit(normal).unwrap_or(normal),
        band: [
            band.band[0].max(band.uncut_mm / shorter).min(band.band[1]),
            band.band[1],
        ],
        span: [0., 1.],
    }
}

/// A quarter turn or less onto the wall and off it, the axis as
/// it is on the wall. On an open wall the arc runs on past the wall's end; on
/// a closed one it follows the wall while it moves away, so that a twisted
/// wall is not cut by a cutter that leaves it on a tangent. Along a floor
/// (`floor`: its normal) both ways of the lead are level with it: straight off
/// a wall that hangs over goes down.
pub(super) fn leads(
    track: &Track,
    closed: bool,
    radius_mm: f64,
    angle_rad: f64,
    chord_mm: f64,
    floor: Option<Vec3>,
) -> Result<[Vec<Pose>; 2], String> {
    let level = |v: Vec3| match floor {
        Some(f) => unit(along(v, f, -dot(v, f) / dot(f, f))).unwrap_or(v),
        None => v,
    };
    let turn = 2. * metallic::acos((1. - chord_mm / radius_mm).max(0.));
    let parts = (angle_rad / turn).ceil().max(3.) as usize;
    let count = track.poses.len();
    let mut out = [vec![], vec![]];
    for (end, poses) in out.iter_mut().enumerate() {
        // Outward along the way the lead leaves the wall by.
        let order: Vec<usize> = if (end == 0) == closed {
            // Behind the start of a closed cut is its end, and the other way
            // round.
            (0..count).rev().collect()
        } else {
            (0..count).collect()
        };
        let onset = if end == 0 { 0 } else { count - 1 };
        let (start, normal) = (track.poses[onset], track.normals[onset]);
        let beside = if end == 0 { 1 } else { count - 2 };
        let away = {
            // The way a point of the axis at this height goes at the end.
            let way = |height: f64| {
                let [a, b] = [&start, &track.poses[beside]].map(|p| along(p.tip, p.axis, height));
                let d = sub(a, b);
                let d = along(d, normal, -dot(d, normal));
                along(d, start.axis, -dot(d, start.axis))
            };
            // Where rulings meet in one point the tip may stand still while
            // the rest of the cutter goes round it.
            let d = way(0.);
            unit(if norm(d) < 1e-6 { way(1.) } else { d }).map(level)
        };
        for k in 0..=parts {
            let (sin, cos) = metallic::sincos(angle_rad * k as f64 / parts as f64);
            let (on, off) = (radius_mm * sin, radius_mm * (1. - cos));
            let (pose, normal) = if closed {
                let mut rest = on;
                let mut place = None;
                for w in order.windows(2) {
                    let (a, b) = (&track.poses[w[0]], &track.poses[w[1]]);
                    let length = norm(sub(b.tip, a.tip));
                    if rest <= length && length > 0. {
                        let s = rest / length;
                        let AxisLaw::Turn {
                            start,
                            about,
                            angle_rad,
                        } = turn_between(a.axis, b.axis)?
                        else {
                            return Err("a planned turn of the tool axis has a start".into());
                        };
                        let normal = lerp(track.normals[w[0]], track.normals[w[1]], s);
                        place = Some((
                            Pose {
                                tip: lerp(a.tip, b.tip, s),
                                axis: rotate(about, s * angle_rad, start),
                            },
                            unit(normal).unwrap_or(track.normals[w[0]]),
                        ));
                        break;
                    }
                    rest -= length;
                }
                place.ok_or_else(|| {
                    format!("the lead radius {radius_mm} mm is longer than the way round the wall; use a smaller one")
                })?
            } else {
                let away = away.ok_or(
                    "the cutter stands still at the wall's end, so its lead has no direction; give the guides so that the rulings follow one another there",
                )?;
                (
                    Pose {
                        tip: along(start.tip, away, on),
                        axis: start.axis,
                    },
                    normal,
                )
            };
            poses.push(Pose {
                tip: along(pose.tip, level(normal), off),
                axis: pose.axis,
            });
        }
        if end == 0 {
            poses.reverse();
        }
    }
    Ok(out)
}
