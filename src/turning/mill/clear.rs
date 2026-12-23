//! Tools clear of the chuck, the tailstock and other solids of revolution
//! about the spindle, which look the same at every angle of C.
//!
//! A tool is a stack of cylinders about its own axis and a body a stack of
//! cylinders about the spindle's, each at least as wide as what it stands
//! for. Along a chord of the move the two are certainly apart when they are
//! apart along the spindle, or (an axial tool) their axes are farther apart
//! than their radii together, or (a radial tool) the tool's end is above the
//! body or its flank beside it. A chord that shows none of these is halved,
//! since another reason may hold on each half.
use super::{BodySection, LatheAxes, Station, nearest_to_axis};
use crate::{
    motion::Vec3,
    tool::{PreparedAssembly, rotational::ProfileRegion},
};

/// A cylinder of the tool: heights from the tip, and its radius.
#[derive(Clone, Copy, Debug)]
pub(super) struct Piece {
    pub h: [f64; 2],
    pub r: f64,
}

/// A cylinder about the spindle.
#[derive(Clone, Debug)]
pub(super) struct Body {
    pub name: String,
    pub z: [f64; 2],
    pub r: f64,
}

/// The whole tool, cutter to holder.
pub(super) fn pieces(tool: &PreparedAssembly) -> Vec<Piece> {
    let def = tool.definition();
    let c = &def.cutter;
    let mut out = vec![Piece {
        h: [0., c.cutting_length_mm],
        r: c.diameter_mm / 2.,
    }];
    if let Some(body) = tool.indexable_noncutting() {
        for region in &body.definition().regions {
            if let ProfileRegion::AnnularFrustum {
                z_mm,
                outer_radius_mm,
                ..
            } = region
            {
                out.push(Piece {
                    h: *z_mm,
                    r: outer_radius_mm[0].max(outer_radius_mm[1]),
                });
            }
        }
    }
    let mut h = c.cutting_length_mm;
    if let Some(n) = &c.neck {
        out.push(Piece {
            h: [h, h + n.length_mm],
            r: n.diameter_mm / 2.,
        });
        h += n.length_mm;
    }
    out.push(Piece {
        h: [h, def.stickout_mm],
        r: c.shank_diameter_mm / 2.,
    });
    for s in &def.holders {
        out.push(Piece {
            h: [s.z_min_mm, s.z_max_mm],
            r: s.radius_min_mm.max(s.radius_max_mm),
        });
    }
    out
}

/// How many cylinders a tapering section becomes.
const STEPS: usize = 32;

/// The chuck and the declared bodies as cylinders.
pub(super) fn bodies(machine: &LatheAxes, chuck_z_mm: f64) -> Vec<Body> {
    // Behind the chuck's face no tool goes, unless it stays outside the
    // chuck's declared radius. ±1e6 mm is past every coordinate.
    let mut out = vec![Body {
        name: "the chuck".into(),
        z: [-1e7, chuck_z_mm],
        r: machine.chuck_radius_mm.unwrap_or(1e7),
    }];
    for body in &machine.bodies {
        for BodySection { z_mm, radius_mm } in &body.sections {
            let steps = if radius_mm[0] == radius_mm[1] {
                1
            } else {
                STEPS
            };
            let at = |k: usize| {
                let t = k as f64 / steps as f64;
                (
                    z_mm[0] + t * (z_mm[1] - z_mm[0]),
                    radius_mm[0] + t * (radius_mm[1] - radius_mm[0]),
                )
            };
            for k in 0..steps {
                let ((z0, r0), (z1, r1)) = (at(k), at(k + 1));
                out.push(Body {
                    name: body.name.clone(),
                    z: [z0, z1],
                    r: r0.max(r1),
                });
            }
        }
    }
    out
}

/// Whether the tool certainly stays at least `margin` clear of the body
/// while its tip runs the line `a` to `b` (the lathe's X, Y and Z).
pub(super) fn clear_of(
    piece: &Piece,
    body: &Body,
    station: Station,
    a: Vec3,
    b: Vec3,
    margin: f64,
    halvings: u32,
) -> bool {
    let low = |k: usize| a[k].min(b[k]);
    let high = |k: usize| a[k].max(b[k]);
    let apart = match station {
        Station::Axial => {
            low(2) + piece.h[0] >= body.z[1] + margin
                || high(2) + piece.h[1] <= body.z[0] - margin
                || nearest_to_axis(a, b) >= body.r + piece.r + margin
        }
        Station::Radial => {
            let beside = if low(1) <= 0. && high(1) >= 0. {
                0.
            } else {
                low(1).abs().min(high(1).abs())
            };
            low(2) - piece.r >= body.z[1] + margin
                || high(2) + piece.r <= body.z[0] - margin
                || low(0) + piece.h[0] >= body.r + margin
                || beside - piece.r >= body.r + margin
        }
    };
    if apart {
        return true;
    }
    if halvings == 0 {
        return false;
    }
    let m = std::array::from_fn(|k| (a[k] + b[k]) / 2.);
    a != b
        && clear_of(piece, body, station, a, m, margin, halvings - 1)
        && clear_of(piece, body, station, m, b, margin, halvings - 1)
}

/// The least radius a convex shape of a lathe tool, (z, r), has between two
/// heights along the spindle; none when it is not there.
pub(super) fn least_radius(polygon: &[[f64; 2]], z: [f64; 2]) -> Option<f64> {
    let n = polygon.len();
    let mut least: Option<f64> = None;
    let mut take = |r: f64| least = Some(least.map_or(r, |l: f64| l.min(r)));
    for i in 0..n {
        let (p, q) = (polygon[i], polygon[(i + 1) % n]);
        if (z[0]..=z[1]).contains(&p[0]) {
            take(p[1]);
        }
        for bound in z {
            if (p[0] - bound) * (q[0] - bound) < 0. {
                take(p[1] + (bound - p[0]) / (q[0] - p[0]) * (q[1] - p[1]));
            }
        }
    }
    least
}
