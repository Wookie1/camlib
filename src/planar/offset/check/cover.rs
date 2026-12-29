//! The check of what has to cover something: the union of a mesh's facets, one
//! closed over the seams between them, a region grown with square corners.
//!
//! What was covered is any number of loops that lie over and beside each other
//! as they come, the region on the left of each: a place is in it where they
//! run round it at all. All sides are straight.
//!
//! **Claim.** For the loops `U`, the distances `below` and `reach` and the
//! tolerance `t`, the result `R` holds every place of `U`, and every place
//! nearer than `below` to it, but for what is within about `2 t` of the edge of
//! that; and none farther than `reach` from `U` by more than the slack `u`
//! (twice it), but in a hole said to be filled.
//!
//! **Proof.** *It covers.* Take a part of what `R` has to hold that it does not.
//! It is bounded by the outline of `R`, or it is all of a part of `U`. For the
//! first, with `below` nothing, the line at `2 t` outside the outline of `R` is
//! followed whole: along each stretch that no side of `U` crosses, one point is
//! asked whether it is in `U`. Else no piece of the outline of `R` is nearer to
//! `U` than `below - t`, nor inside it. For the second, one point inside each
//! loop of `U` is asked of `R`.
//!
//! *It covers no more.* All of the outline of `R` is within `reach + t` of a
//! side of `U`. A part it holds that it should not is then bounded by lines at
//! `reach + 2 u` outside a side or a corner of `U`: those are followed whole,
//! and where nothing of `U` is as near one point of each stretch is asked. (A
//! side that the same two corners bound from the other side too, as those
//! inside a mesh are, has no outside.)
use super::combined::{Lines, MORE, Scale};
use super::*;
use std::collections::HashSet;

/// What a result has to cover, and may.
#[derive(Clone, Copy, Debug)]
pub(in crate::planar) struct Asked {
    /// It holds all that is nearer than this,
    pub below: f64,
    /// and nothing farther than this.
    pub reach: f64,
    pub tolerance: f64,
    pub slack: f64,
}

fn of_loops(loops: &[Vec<Point>]) -> Outline {
    let (mut edges, mut ends) = (vec![], vec![0]);
    for points in loops.iter().filter(|p| !p.is_empty()) {
        let next = points.iter().cycle().skip(1);
        edges.extend(points.iter().zip(next).map(|(&a, &b)| Edge::line(a, b)));
        ends.push(edges.len());
    }
    Outline::of(edges, ends, false)
}

/// Whether the loops of `result` cover those of `of` as asked (this module's
/// claim). `filled`: the holes it was said to have been filled in.
pub(in crate::planar) fn check(
    of: &[Vec<Point>],
    result: &[Vec<Point>],
    filled: &[Vec<Point>],
    asked: Asked,
) -> Result<(), Miss> {
    let [of, result, filled] = [of, result, filled].map(of_loops);
    if of.edges.is_empty() {
        return Ok(());
    }
    let guard = guard(&of);
    let t = asked.tolerance;
    let mut lines = Lines::new([Some(&of), None, None], guard);
    let miss = |what, at, found: &[(usize, f64); 3]| Miss {
        what,
        at,
        distance: Lines::least(found),
    };

    // It covers: along its outline,
    if asked.below > t {
        let least = asked.below - t;
        for q in &result.edges {
            let clear = of.all_near(&q.extent(), least, |_, s| q.clear_of(s, least, guard));
            if !clear {
                let m = q.middle();
                return Err(miss(NEARER, m, &lines.nearest(m)));
            }
        }
        for ends in result.loops.windows(2) {
            let p = result.edges[ends[0]].a;
            if of.winding(p) != 0 {
                return Err(miss(MISSING, p, &lines.nearest(p)));
            }
        }
    } else {
        let scale = Scale {
            cut: 1.17 * t,
            least: 1.25 * t,
            clear: 1.1 * t,
            short: t / 4.,
        };
        let mut covered = |_: &mut Lines, p: Point, found, _: &Edge| {
            if of.winding(p) != 0 && result.winding(p) == 0 {
                return Err(miss(MISSING, p, &found));
            }
            Ok(())
        };
        for i in 0..result.edges.len() {
            let line = result.beside(i, 2. * t, -1.);
            let round = result.corner(i, 2. * t, -1.).map(Edge::about);
            for line in line.into_iter().chain(round) {
                lines.along(&line, None, &scale, &mut covered)?;
            }
        }
    }
    // and one place in each loop.
    for ends in of.loops.windows(2) {
        let side = &of.edges[ends[0]..ends[1]];
        let area: f64 = side
            .iter()
            .map(|e| cross(sub(e.a, side[0].a), sub(e.b, side[0].a)))
            .sum();
        if area <= 0. {
            continue;
        }
        let within = |n: f64| {
            side.iter().map(move |e| {
                let d = sub(e.b, e.a);
                let off = n / norm(d);
                along(e.middle(), [-off * d[1], off * d[0]], 1.)
            })
        };
        // The middle of a facet; else a place just inside a side.
        let middle = (side.len() == 3).then(|| {
            let sum = side.iter().fold([0.; 2], |m, e| along(m, e.a, 1.));
            [sum[0] / 3., sum[1] / 3.]
        });
        let held = |p: &Point| result.winding(*p) != 0;
        if middle.iter().any(held) || within(2. * t).any(|p| held(&p)) {
            continue;
        }
        // Where none is held one has to be that is well inside all of it.
        let lost = middle
            .into_iter()
            .chain(within(2. * t))
            .find(|&p| of.winding(p) != 0 && Lines::least(&lines.nearest(p)) > 1.5 * t);
        if let Some(p) = lost {
            return Err(miss(MISSING, p, &lines.nearest(p)));
        }
    }

    // It covers no more.
    let most = asked.reach + t + guard;
    let mut near = 0;
    for whole in &result.edges {
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = whole.part(from, to);
            let m = q.middle();
            let (i, distance) = of.nearest(m, near);
            near = i;
            if distance > most && of.winding(m) == 0 {
                return Err(miss(FARTHER, m, &lines.nearest(m)));
            }
            let half = q.half(m);
            let small = half <= t / 64. || to - from < 1e-9;
            if small || distance + half <= most || q.farthest(&of.edges[i]) <= most {
                continue;
            }
            // Inside all of it, as far as no side of it is met.
            if distance > most && of.all_near(&q.extent(), t, |_, s| q.clear_of(s, t, guard)) {
                continue;
            }
            let middle = (from + to) / 2.;
            stack.extend([(middle, to), (from, middle)]);
        }
    }
    let bits = |p: Point| p.map(f64::to_bits);
    let sides: HashSet<_> = of.edges.iter().map(|e| (bits(e.a), bits(e.b))).collect();
    let (reach, u) = (asked.reach, asked.slack.max(t));
    let level = reach + 2. * u;
    let scale = Scale {
        cut: reach + 1.17 * u,
        least: reach + 1.25 * u,
        clear: reach + 1.1 * u,
        short: u / 4.,
    };
    let mut free = |_: &mut Lines, p: Point, found, _: &Edge| {
        if result.winding(p) != 0 && of.winding(p) == 0 && filled.winding(p) == 0 {
            return Err(miss(MORE, p, &found));
        }
        Ok(())
    };
    let shared: Vec<_> = of
        .edges
        .iter()
        .map(|e| sides.contains(&(bits(e.b), bits(e.a))))
        .collect();
    for i in 0..of.edges.len() {
        let line = of.beside(i, level, -1.).filter(|_| !shared[i]);
        // A corner on the outside of all of it is one of a side that is.
        let round = of.corner(i, level, -1.).map(Edge::about);
        let round = round.filter(|_| !(shared[i] && shared[of.next(i)]));
        for line in line.into_iter().chain(round) {
            lines.along(&line, None, &scale, &mut free)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: f64 = 1e-5;
    const UNION: Asked = Asked {
        below: 0.,
        reach: 0.,
        tolerance: T,
        slack: 0.,
    };
    fn found(
        of: &[Vec<Point>],
        result: &[Vec<Point>],
        filled: &[Vec<Point>],
        asked: Asked,
    ) -> Result<(), &'static str> {
        check(of, result, filled, asked).map_err(|m| m.what)
    }
    fn block(x: f64, y: f64, size: f64) -> Vec<Point> {
        vec![[x, y], [x + size, y], [x + size, y + size], [x, y + size]]
    }
    /// Eight blocks of 4 round a hole of 4, each of two facets, the last one
    /// off by `seam`.
    fn ring(seam: f64) -> Vec<Vec<Point>> {
        let mut facets = vec![];
        for (i, j) in [
            (0, 0),
            (1, 0),
            (2, 0),
            (2, 1),
            (2, 2),
            (1, 2),
            (0, 2),
            (0, 1),
        ] {
            let off = if (i, j) == (0, 1) { seam } else { 0. };
            let b = block(4. * f64::from(i) - off, 4. * f64::from(j), 4.);
            facets.push(vec![b[0], b[1], b[2]]);
            facets.push(vec![b[0], b[2], b[3]]);
        }
        facets
    }
    fn hole() -> Vec<Point> {
        vec![[4., 4.], [4., 8.], [8., 8.], [8., 4.]]
    }

    #[test]
    fn a_union_worked_out_by_hand_passes_and_every_fault_in_it_is_found() {
        let of = ring(0.);
        let whole = block(0., 0., 12.);
        assert_eq!(found(&of, &[whole.clone(), hole()], &[], UNION), Ok(()));
        // The hole filled: right only where it is said to be.
        assert_eq!(
            found(&of, std::slice::from_ref(&whole), &[], UNION),
            Err(MORE)
        );
        assert_eq!(
            found(&of, std::slice::from_ref(&whole), &[hole()], UNION),
            Ok(())
        );
        // A facet lost, a block, and all of it.
        let corner = vec![[0., 0.], [12., 0.], [12., 12.], [4., 12.], [0., 8.]];
        assert_eq!(found(&of, &[corner, hole()], &[], UNION), Err(MISSING));
        let open = vec![
            [4., 0.],
            [12., 0.],
            [12., 12.],
            [0., 12.],
            [0., 4.],
            [4., 4.],
        ];
        assert_eq!(found(&of, &[open, hole()], &[], UNION), Err(MISSING));
        assert_eq!(found(&of, &[], &[], UNION), Err(MISSING));
        // More than the facets by more than the tolerance; and not by less.
        for (by, right) in [(9e-6, true), (1.2e-5, false)] {
            let more = vec![[0., 0.], [12. + by, 0.], [12. + by, 12.], [0., 12.]];
            let found = found(&of, &[more, hole()], &[], UNION);
            assert_eq!(found, if right { Ok(()) } else { Err(FARTHER) });
        }
        // A part of its own that is lost, with no outline of the result near.
        let mut two = of.clone();
        two.push(block(40., 0., 1.));
        let result = [whole.clone(), hole()];
        assert_eq!(found(&two, &result, &[], UNION), Err(MISSING));
    }

    #[test]
    fn a_seam_closed_may_be_filled_and_what_is_wider_may_not() {
        // A seam of 2 um beside the last block, closed over 5 um.
        let of = ring(2e-3);
        let closing = Asked {
            reach: 8e-3,
            slack: 2e-3,
            ..UNION
        };
        let whole = vec![
            [-2e-3, 4.],
            [0., 4.],
            [0., 0.],
            [12., 0.],
            [12., 12.],
            [0., 12.],
        ];
        let mut whole = whole;
        whole.extend([[0., 8.], [-2e-3, 8.]]);
        assert_eq!(found(&of, &[whole.clone(), hole()], &[], closing), Ok(()));
        assert_eq!(
            found(&of, &[whole.clone(), hole()], &[], UNION),
            Err(FARTHER)
        );
        // The hole gone, or a corner of it filled 0.37 deep.
        assert_eq!(found(&of, &[whole.clone()], &[], closing), Err(MORE));
        let bitten = vec![[4., 4.37], [4., 8.], [8., 8.], [8., 4.], [4.37, 4.]];
        assert_eq!(
            found(&of, &[whole.clone(), bitten], &[], closing),
            Err(FARTHER)
        );
        // What a cutter may not touch left out, 17 um deep.
        let mut open = whole.clone();
        open[3] = [12. - 0.017, 0.];
        assert_eq!(found(&of, &[open, hole()], &[], closing), Err(MISSING));
    }

    #[test]
    fn a_region_grown_square_holds_all_within_the_distance() {
        let of = [block(0., 0., 10.), hole()];
        let grown = Asked {
            below: 1.,
            reach: 2f64.sqrt(),
            slack: 1. / 64.,
            ..UNION
        };
        let outer = vec![[-1., -1.], [11., -1.], [11., 11.], [-1., 11.]];
        let inner = vec![[5., 5.], [5., 7.], [7., 7.], [7., 5.]];
        let right = [outer.clone(), inner.clone()];
        assert_eq!(found(&of, &right, &[], grown), Ok(()));
        // Corners cut inside the round, one too long, and the hole lost.
        let cut = vec![[-1., 0.], [0., -1.], [11., -1.], [11., 11.], [-1., 11.]];
        assert_eq!(found(&of, &[cut, inner.clone()], &[], grown), Err(NEARER));
        let long = vec![[-1.2, -1.2], [11., -1.], [11., 11.], [-1., 11.]];
        assert_eq!(found(&of, &[long, inner], &[], grown), Err(FARTHER));
        let small = Asked {
            below: 0.4,
            reach: 0.6,
            ..grown
        };
        let outer = vec![[-0.4, -0.4], [10.4, -0.4], [10.4, 10.4], [-0.4, 10.4]];
        assert_eq!(found(&of, &[outer], &[], small), Err(MORE));
        assert_eq!(found(&of, &[], &[], grown), Err(MISSING));
    }
}
