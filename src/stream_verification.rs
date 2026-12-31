//! Optional manifest-bound, cursor-attributed partial verification. Reports are
//! passive metadata: accepting one never changes stock or the playback cursor.
use crate::{
    dexel::{DexelStockSpec, SolidAssessment, SolidReport},
    kinematics::PoseMove,
    material,
    motion::{Motion, Vec3, WorkFrame},
    multiaxis::swarf::{CertifiedWalls, SwarfOperation, SwarfWalls, WallDeviation, WallSplit},
    pocket::Operation,
    stock::{CancelSignal, Stock},
    stream::{DEFAULT_FRAME_LIMIT, RunIdentity, RunStock, StreamManifest},
    surface::oblique::{ObliqueSurface, PoseClearance},
    tool::PreparedAssembly,
    verification,
};
use serde::{Deserialize, Serialize};
use std::{collections::HashMap, sync::Arc};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneCheck {
    pub scene: verification::Scene,
    #[serde(default)]
    pub options: verification::Options,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaterialCheck<G = crate::surface::SurfaceMesh> {
    /// None means end of run; otherwise inspect stock after this operation.
    pub after_operation: Option<String>,
    pub target: material::Definition<G>,
    #[serde(default)]
    pub options: material::Options,
}
/// The finished part as a closed mesh in the stock's coordinates, for a run
/// on tri-dexel stock (#3, #5; `docs/multi-axis.md` 6.1, 8.4). Every move is
/// proven not to cut it deeper than `gouge_tolerance_mm`, whichever way the
/// tool points; and where the run leaves the finished part (the last setup of
/// a job), its stock is compared with it, undercuts included.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SolidCheck<G = crate::surface::SurfaceMesh> {
    pub id: String,
    pub revision: String,
    pub surface: G,
    /// Allowed distance of the finished stock from the part, either way.
    pub tolerance_mm: f64,
    /// Allowed depth of a cut into the part.
    pub gouge_tolerance_mm: f64,
    /// Distance the neck, shank and holder keep from the part.
    pub clearance_mm: f64,
    /// Work limit of one move's proof.
    pub max_tests: usize,
    /// The stock after this run is the finished part.
    pub compare: bool,
    /// Every move of the setups before was proven too: then a finished stock
    /// whose rays alone cannot decide a gouge is decided by the moves.
    pub history_proven: bool,
}
impl SolidCheck {
    pub(crate) fn validate(&self, stock: &DexelStockSpec) -> Result<(), String> {
        let error = self.surface.surface_error_mm;
        if !crate::tool::valid_id(&self.id)
            || self.revision.is_empty()
            || self.revision.len() > 512
            || self.surface.triangles.is_empty()
            || !(0.0..=0.1).contains(&error)
            || !(1e-7..=1.).contains(&self.tolerance_mm)
            || !(1e-7..=1.).contains(&self.gouge_tolerance_mm)
            || !(0.0..=100.).contains(&self.clearance_mm)
            || self.max_tests == 0
        {
            return Err("the finished part needs an id and revision, facets, a surface error in [0, 0.1] mm, tolerances in [1e-7, 1] mm, a clearance in [0, 100] mm and a work limit".into());
        }
        if self.gouge_tolerance_mm <= error {
            return Err(format!(
                "part {}: a gouge tolerance of {} mm leaves nothing above the mesh's own error of {error} mm: state a larger one, or mesh the part finer",
                self.id, self.gouge_tolerance_mm
            ));
        }
        // The part's frame and the stock's are one: a part outside the stock
        // is placed wrong (#546).
        let room = self.tolerance_mm + error;
        if let Some(p) = self.surface.triangles.iter().flatten().find(|p| {
            (0..3).any(|k| !(stock.min_mm[k] - room..=stock.max_mm[k] + room).contains(&p[k]))
        }) {
            return Err(format!(
                "part {} does not lie within the stock: it reaches ({:.3}, {:.3}, {:.3}), the stock is {:?} to {:?} (both in the part's coordinates): check the stock's box against the part",
                self.id, p[0], p[1], p[2], stock.min_mm, stock.max_mm
            ));
        }
        Ok(())
    }
}
/// What a run's moves were proven to do to the finished part.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartMoves {
    /// The first move seen follows this cursor (not zero in a run resumed
    /// from a checkpoint: the moves before it are unseen).
    pub from_completed: u64,
    pub proven: u64,
    /// Not shown clear of the part; not shown to cut it either.
    pub unproven: u64,
    /// Shown to cut deeper than the tolerance.
    pub gouges: u64,
    /// Moves that are not proven, in stream order: at most 64, every gouge
    /// before any that is only unproven.
    pub findings: Vec<PartMove>,
}
/// One move not proven against the finished part, where its proof stopped.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartMove {
    /// The move's stream cursor.
    pub cursor: u64,
    pub motion: u64,
    pub operation: String,
    pub tool: String,
    /// How far along the move.
    pub fraction: f64,
    /// For a gouge: how deep, and where on the part (stock coordinates).
    pub depth_mm: Option<f64>,
    pub point_mm: Option<Vec3>,
    pub reason: String,
}
/// A run's check against the finished part.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartReport {
    pub target_id: String,
    pub target_revision: String,
    pub target_sha256: String,
    pub status: verification::Status,
    /// The status in an operator's words.
    pub detail: String,
    /// As configured: the setups before were proven too.
    pub history_proven: bool,
    pub moves: PartMoves,
    /// The finished stock against the part, at the end of the job.
    pub solid: Option<SolidReport>,
    /// The certified deviations allowed on the walls of the swarf operations
    /// that cut so far, on top of the tolerances and there alone.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub deviations: Vec<WallDeviation>,
}
impl PartReport {
    fn new(
        check: &SolidCheck,
        sha256: &str,
        moves: PartMoves,
        solid: Option<SolidReport>,
        deviations: Vec<WallDeviation>,
    ) -> Self {
        let (status, detail) = part_status(check, &moves, solid.as_ref(), &deviations);
        Self {
            target_id: check.id.clone(),
            target_revision: check.revision.clone(),
            target_sha256: sha256.into(),
            status,
            detail,
            history_proven: check.history_proven,
            moves,
            solid,
            deviations,
        }
    }
}
/// The most moves not proven a report lists; its counts have them all.
const PART_FINDINGS: usize = 64;
impl PartMoves {
    /// Lists a move that is not proven clear, in the job's order. A gouge is
    /// always told where it is: with the list full, it takes the place of the
    /// last move that is only unproven.
    fn list(&mut self, found: PartMove) {
        if self.findings.len() >= PART_FINDINGS {
            let unproven = self.findings.iter().rposition(|f| f.depth_mm.is_none());
            match unproven {
                Some(last) if found.depth_mm.is_some() => {
                    self.findings.remove(last);
                }
                _ => return,
            }
        }
        self.findings.push(found);
    }
}
/// Work limit of one turning move's proof against a material target in the
/// setup's coordinates, as the fixed-axis proof's.
const TURNING_TESTS: usize = 1_000_000;

/// A definite gouge is a violation. The stock within tolerance decides the
/// whole job; short of that, moves all proven do. Material left over is
/// reported, not refused, as in the height-field check.
fn part_status(
    check: &SolidCheck,
    moves: &PartMoves,
    solid: Option<&SolidReport>,
    deviations: &[WallDeviation],
) -> (verification::Status, String) {
    use verification::Status;
    // What a clear part was allowed besides its tolerance.
    let certified: String = deviations
        .iter()
        .map(|d| {
            format!(
                "; swarf operation {} is certified to cut up to {:.4} mm into its own wall, where that is allowed too",
                d.operation, d.certified_mm
            )
        })
        .collect();
    let first = |gouge: bool| {
        moves
            .findings
            .iter()
            .find(|f| f.depth_mm.is_some() == gouge)
            .map_or(String::new(), |f| {
                format!(
                    " (first move {}, operation {}: {})",
                    f.cursor, f.operation, f.reason
                )
            })
    };
    if moves.gouges > 0 {
        return (
            Status::Violation,
            format!(
                "{} move(s) cut part {} deeper than {} mm{}",
                moves.gouges,
                check.id,
                check.gouge_tolerance_mm,
                first(true)
            ),
        );
    }
    if let Some(g) = solid.map(|s| &s.gouge)
        && g.assessment == SolidAssessment::DefiniteExcess
    {
        return (
            Status::Violation,
            format!(
                "the finished stock is cut into part {} by {:.4} mm at {:?}",
                check.id,
                g.witness_depth_mm.unwrap_or_default(),
                g.witness_mm.unwrap_or_default()
            ),
        );
    }
    let seen = moves.unproven == 0 && moves.from_completed == 0;
    let by_moves = seen && check.history_proven;
    match solid {
        // Both may hold; the tighter of the two is what the part is known by.
        Some(s)
            if s.gouge.assessment == SolidAssessment::WithinTolerance
                && !(by_moves && check.gouge_tolerance_mm < check.tolerance_mm) =>
        {
            (
                Status::Clear,
                format!(
                    "the finished stock is nowhere cut into part {} by more than {} mm{certified}",
                    check.id, check.tolerance_mm
                ),
            )
        }
        Some(_) if by_moves => (
            Status::Clear,
            format!(
                "every move of the job is proven not to cut part {} deeper than {} mm{certified}",
                check.id, check.gouge_tolerance_mm
            ),
        ),
        None if seen => (
            Status::Clear,
            format!(
                "every move of the setup is proven not to cut part {} deeper than {} mm{certified}",
                check.id, check.gouge_tolerance_mm
            ),
        ),
        _ => {
            let unseen = if moves.unproven > 0 {
                format!(
                    "{} move(s) of this run are not proven{}",
                    moves.unproven,
                    first(false)
                )
            } else if moves.from_completed > 0 {
                "the run was resumed, and the moves before are unseen".into()
            } else {
                "moves of the setups before are not proven".into()
            };
            let stock = if solid.is_some() {
                format!(
                    "the finished stock's grid does not decide {} mm, and ",
                    check.tolerance_mm
                )
            } else {
                String::new()
            };
            (
                Status::Uncertain,
                format!("part {} is not shown uncut: {stock}{unseen}", check.id),
            )
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[serde(bound(deserialize = "G: Deserialize<'de>"))]
pub struct Config<G = crate::surface::SurfaceMesh> {
    pub scene: Option<SceneCheck>,
    #[serde(default)]
    pub material: Vec<MaterialCheck<G>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_contact: Option<crate::stock_contact::Options>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solid: Option<SolidCheck<G>>,
    /// Swarf operations this run does not plan but whose certified deviation
    /// its checks are to allow on their own walls: those of a program read
    /// back, and of the setups before this one. A run's own operations need
    /// no naming here.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub swarf: Vec<SwarfWalls<G>>,
    /// How far the controller may shift the moves of operations this run does
    /// not plan, by their tool's wear register: those of a program read back.
    /// The scene is held clear of that too.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub register_wear: Vec<RegisterWear>,
}
/// An operation's bound on its tool's wear register
/// (`ContourOperation::clearance_wear_mm`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RegisterWear {
    pub operation: String,
    pub register_mm: f64,
}
/// The bounds that planned operations state.
fn stated_wear(operations: &[Operation]) -> impl Iterator<Item = RegisterWear> + '_ {
    operations.iter().filter_map(|op| match op {
        Operation::Contour(c) => c.clearance_wear_mm.map(|register_mm| RegisterWear {
            operation: c.id.clone(),
            register_mm,
        }),
        _ => None,
    })
}
impl<G> Config<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<Config<H>, E> {
        Ok(Config {
            scene: self.scene,
            stock_contact: self.stock_contact,
            material: self
                .material
                .into_iter()
                .map(|m| {
                    Ok(MaterialCheck {
                        after_operation: m.after_operation,
                        target: m.target.map_geometry(f)?,
                        options: m.options,
                    })
                })
                .collect::<Result<_, E>>()?,
            solid: self
                .solid
                .map(|s| {
                    Ok::<_, E>(SolidCheck {
                        id: s.id,
                        revision: s.revision,
                        surface: f(s.surface)?,
                        tolerance_mm: s.tolerance_mm,
                        gouge_tolerance_mm: s.gouge_tolerance_mm,
                        clearance_mm: s.clearance_mm,
                        max_tests: s.max_tests,
                        compare: s.compare,
                        history_proven: s.history_proven,
                    })
                })
                .transpose()?,
            swarf: self
                .swarf
                .into_iter()
                .map(|w| w.map_geometry(f))
                .collect::<Result<_, E>>()?,
            register_wear: self.register_wear,
        })
    }
}
impl Config {
    /// The checks of the program that `operations` were posted as: read back it
    /// has no operations, so their wear registers are named.
    pub(crate) fn of_posted(mut self, operations: &[Operation]) -> Self {
        for wear in stated_wear(operations) {
            if !(self.register_wear.iter()).any(|w| w.operation == wear.operation) {
                self.register_wear.push(wear);
            }
        }
        self
    }
    pub fn validate(&self, operations: &[Operation]) -> Result<(), String> {
        if !self.motion_checks() && self.material.is_empty() && self.solid.is_none() {
            return Err("verification needs configured checks".into());
        }
        if let Some(scene) = &self.scene {
            scene.options.validate()?;
        }
        if let Some(options) = self.stock_contact {
            options.validate()?;
        }
        if self.material.iter().any(|c| c.options.scope_to_region)
            && !self
                .material
                .iter()
                .any(|c| c.after_operation.is_none() && !c.options.scope_to_region)
        {
            return Err(
                "local material scopes require a separate full-part final material check".into(),
            );
        }
        for (i, check) in self.material.iter().enumerate() {
            check.options.validate()?;
            if check.after_operation.as_ref().is_some_and(|id| {
                !crate::tool::valid_id(id)
                    || !operations.is_empty() && !operations.iter().any(|op| op.id() == id)
            }) || self.material[..i].iter().any(|old| {
                old.after_operation == check.after_operation && old.target.id() == check.target.id()
            }) {
                return Err(
                    "material stage/target pair must be unique and name a manifest operation or end of run"
                        .into(),
                );
            }
        }
        for (i, walls) in self.swarf.iter().enumerate() {
            let id = &walls.operation.id;
            walls.frame.validate()?;
            if !crate::tool::valid_id(id)
                || !walls.earlier
                    && self.swarf[..i]
                        .iter()
                        .any(|w| !w.earlier && w.operation.id == *id)
            {
                return Err(format!(
                    "the swarf walls the checks allow a certified cut into must be named once each: {id:?}"
                ));
            }
        }
        for (i, wear) in self.register_wear.iter().enumerate() {
            if !crate::tool::valid_id(&wear.operation)
                || !(wear.register_mm.is_finite() && wear.register_mm > 0.)
                || self.register_wear[..i]
                    .iter()
                    .any(|w| w.operation == wear.operation)
            {
                return Err(format!(
                    "the wear register of an operation must be named once and be a positive length: {wear:?}"
                ));
            }
        }
        Ok(())
    }
    fn motion_checks(&self) -> bool {
        self.scene.is_some() || self.stock_contact.is_some()
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Progress {
    pub records: u64,
    /// A resumed producer makes no claim about checks before this cursor.
    pub from_completed: u64,
    pub through_completed: u64,
    pub clear: u64,
    pub violation: u64,
    pub uncertain: u64,
    pub material_reports: u64,
}
impl Progress {
    fn motion(&mut self, completed: u64, status: verification::Status) {
        self.records += 1;
        self.through_completed = completed;
        match status {
            verification::Status::Clear => self.clear += 1,
            verification::Status::Violation => self.violation += 1,
            verification::Status::Uncertain => self.uncertain += 1,
        }
    }
}
#[derive(Debug, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Check {
    Motion {
        report: Option<Box<verification::Report>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stock_contact: Option<Box<crate::stock_contact::Report>>,
    },
    MaterialStarted {
        after_operation: Option<String>,
        target_id: String,
        target_sha256: String,
    },
    Material {
        after_operation: Option<String>,
        report: Box<material::Report>,
        /// The run's per-move gouge proof against a surface target (#72):
        /// the possible-only gouge cells of `report` it decides.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sweep_proof: Option<Box<material::SweepProofReport>>,
    },
    /// The run against the finished part, at its end (`SolidCheck`).
    Solid { report: Box<PartReport> },
}
/// The internally tagged form, decoded without buffering: records are
/// written with "kind" first, so the variant is known before its fields,
/// which are then decoded straight into place (the derived decoder would
/// buffer every report into an intermediate tree first). Unknown, repeated
/// and missing required fields are refused as by the derived decoder.
impl<'de> Deserialize<'de> for Check {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Fields;
        impl<'de> serde::de::Visitor<'de> for Fields {
            type Value = Check;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("a check record with its kind first")
            }
            fn visit_map<A: serde::de::MapAccess<'de>>(
                self,
                mut map: A,
            ) -> Result<Check, A::Error> {
                use serde::de::Error;
                let key: Option<std::borrow::Cow<'de, str>> = map.next_key()?;
                let Some(key) = key else {
                    return Err(A::Error::missing_field("kind"));
                };
                if key != "kind" {
                    // Another writer's key order: buffer the record, then
                    // decode it exactly as when the kind comes first.
                    let mut record = serde_json::Map::new();
                    record.insert(key.into_owned(), map.next_value()?);
                    while let Some((k, v)) = map.next_entry::<String, serde_json::Value>()? {
                        if record.insert(k.clone(), v).is_some() {
                            return Err(A::Error::custom(format!("duplicate check field `{k}`")));
                        }
                    }
                    let kind = record
                        .remove("kind")
                        .ok_or_else(|| A::Error::missing_field("kind"))?;
                    // Kind first (serde_json maps sort their keys).
                    let mut text = format!(
                        "{{\"kind\":{}",
                        serde_json::to_string(&kind).map_err(A::Error::custom)?
                    );
                    for (k, v) in record {
                        text.push(',');
                        text.push_str(&serde_json::to_string(&k).map_err(A::Error::custom)?);
                        text.push(':');
                        text.push_str(&serde_json::to_string(&v).map_err(A::Error::custom)?);
                    }
                    text.push('}');
                    return serde_json::from_str::<Check>(&text).map_err(A::Error::custom);
                }
                let kind: std::borrow::Cow<'de, str> = map.next_value()?;
                let mut seen = std::collections::HashSet::new();
                let mut once = |name: &str| {
                    if seen.insert(name.to_string()) {
                        Ok(())
                    } else {
                        Err(A::Error::custom(format!("duplicate check field `{name}`")))
                    }
                };
                match kind.as_ref() {
                    "motion" => {
                        let (mut report, mut stock_contact) = (None, None);
                        while let Some(key) = map.next_key::<std::borrow::Cow<'de, str>>()? {
                            once(&key)?;
                            match key.as_ref() {
                                "report" => report = map.next_value()?,
                                "stock_contact" => stock_contact = map.next_value()?,
                                other => {
                                    return Err(A::Error::unknown_field(
                                        other,
                                        &["kind", "report", "stock_contact"],
                                    ));
                                }
                            }
                        }
                        Ok(Check::Motion {
                            report,
                            stock_contact,
                        })
                    }
                    "material_started" => {
                        let (mut after, mut target_id, mut target_sha256) = (None, None, None);
                        while let Some(key) = map.next_key::<std::borrow::Cow<'de, str>>()? {
                            once(&key)?;
                            match key.as_ref() {
                                "after_operation" => after = map.next_value()?,
                                "target_id" => target_id = Some(map.next_value()?),
                                "target_sha256" => target_sha256 = Some(map.next_value()?),
                                other => {
                                    return Err(A::Error::unknown_field(
                                        other,
                                        &["kind", "after_operation", "target_id", "target_sha256"],
                                    ));
                                }
                            }
                        }
                        Ok(Check::MaterialStarted {
                            after_operation: after,
                            target_id: target_id
                                .ok_or_else(|| A::Error::missing_field("target_id"))?,
                            target_sha256: target_sha256
                                .ok_or_else(|| A::Error::missing_field("target_sha256"))?,
                        })
                    }
                    "material" => {
                        let (mut after, mut report, mut proof) = (None, None, None);
                        while let Some(key) = map.next_key::<std::borrow::Cow<'de, str>>()? {
                            once(&key)?;
                            match key.as_ref() {
                                "after_operation" => after = map.next_value()?,
                                "report" => report = Some(map.next_value()?),
                                "sweep_proof" => proof = map.next_value()?,
                                other => {
                                    return Err(A::Error::unknown_field(
                                        other,
                                        &["kind", "after_operation", "report", "sweep_proof"],
                                    ));
                                }
                            }
                        }
                        Ok(Check::Material {
                            after_operation: after,
                            report: report.ok_or_else(|| A::Error::missing_field("report"))?,
                            sweep_proof: proof,
                        })
                    }
                    "solid" => {
                        let mut report = None;
                        while let Some(key) = map.next_key::<std::borrow::Cow<'de, str>>()? {
                            once(&key)?;
                            match key.as_ref() {
                                "report" => report = Some(map.next_value()?),
                                other => {
                                    return Err(A::Error::unknown_field(
                                        other,
                                        &["kind", "report"],
                                    ));
                                }
                            }
                        }
                        Ok(Check::Solid {
                            report: report.ok_or_else(|| A::Error::missing_field("report"))?,
                        })
                    }
                    other => Err(A::Error::unknown_variant(
                        other,
                        &["motion", "material_started", "material", "solid"],
                    )),
                }
            }
        }
        deserializer.deserialize_map(Fields)
    }
}
#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Record {
    pub completed: u64,
    pub progress: Progress,
    pub check: Check,
}
impl Check {
    pub fn motion_status(&self) -> Option<verification::Status> {
        let Self::Motion {
            report,
            stock_contact,
        } = self
        else {
            return None;
        };
        let mut statuses = report
            .as_ref()
            .map(|r| r.status)
            .into_iter()
            .chain(stock_contact.as_ref().map(|r| r.status));
        let initial = statuses.next()?;
        Some(statuses.fold(initial, |a, b| match (a, b) {
            (verification::Status::Violation, _) | (_, verification::Status::Violation) => {
                verification::Status::Violation
            }
            (verification::Status::Uncertain, _) | (_, verification::Status::Uncertain) => {
                verification::Status::Uncertain
            }
            _ => verification::Status::Clear,
        }))
    }
}

/// Cached metadata identities only; no stock allocation or geometry preparation.
pub struct Binding {
    config: Config,
    run: RunIdentity,
    stock: crate::stock::StockSpec,
    manifest_sha256: String,
    pub(crate) identity: Vec<u8>,
    scene_sha256: Option<String>,
    options_sha256: Option<String>,
    tool_sha256: HashMap<String, String>,
    target_sha256: Vec<String>,
    proof_source_error_mm: Vec<f64>,
    solid_sha256: Option<String>,
    raw_stock: bool,
    r_plane_operations: HashMap<String, ()>,
    /// The swarf operations known to the checks: id, whether of a setup
    /// before, and wall tolerance.
    swarf: Vec<(String, bool, f64)>,
}
impl Binding {
    pub fn new(manifest: &StreamManifest) -> Result<Self, String> {
        let config = manifest
            .verification
            .clone()
            .ok_or("run has no verification configuration")?;
        config.validate(&manifest.operations)?;
        Ok(Self {
            options_sha256: config
                .stock_contact
                .as_ref()
                .map(verification::identity)
                .transpose()?,
            scene_sha256: config
                .scene
                .as_ref()
                .map(|c| verification::identity(&(&c.scene, c.options)))
                .transpose()?,
            tool_sha256: manifest
                .tools
                .iter()
                .map(|t| Ok((t.id.clone(), verification::identity(t)?)))
                .collect::<Result<_, String>>()?,
            target_sha256: config
                .material
                .iter()
                .map(|c| verification::identity(&(&c.target, c.options)))
                .collect::<Result<_, _>>()?,
            proof_source_error_mm: config
                .material
                .iter()
                .map(|c| match &c.target {
                    material::Definition::Surface(t) => t.surface.surface_error_mm,
                    material::Definition::Prismatic(t) => {
                        // PreparedRegion's numerical guard is tolerance / 32;
                        // binding this scalar needs no geometry preparation.
                        (t.machining_region.boundary_error_mm
                            + c.options.geometry_tolerance_mm / 32.
                            + c.options.geometry_tolerance_mm)
                            .max(t.floor_error_mm)
                    }
                })
                .collect(),
            solid_sha256: config
                .solid
                .as_ref()
                .map(verification::identity)
                .transpose()?,
            raw_stock: raw_stock(manifest),
            swarf: swarf_walls(manifest, &config)
                .into_iter()
                .map(|w| (w.operation.id, w.earlier, w.operation.wall_tolerance_mm))
                .collect(),
            r_plane_operations: manifest
                .operations
                .iter()
                .filter_map(|op| match op {
                    crate::pocket::Operation::Drilling(d) if d.r_plane_travel => {
                        Some((d.id.clone(), ()))
                    }
                    _ => None,
                })
                .collect(),
            config,
            run: manifest.run.clone(),
            stock: manifest.view_spec()?,
            manifest_sha256: format!("{:x}", sha2::Sha256::digest(manifest.canonical_bytes()?)),
            identity: crate::stream::identity_bytes(manifest)?,
        })
    }
    /// A deviation a report allows is one of a swarf operation the run knows,
    /// inside that operation's own tolerance.
    fn allows(&self, d: &WallDeviation, completed: u64) -> bool {
        d.certified_mm > 0.
            && d.certified_mm <= d.wall_tolerance_mm
            && d.moves <= completed
            && self.swarf.iter().any(|(id, earlier, tolerance)| {
                *id == d.operation && *earlier == d.earlier && *tolerance == d.wall_tolerance_mm
            })
    }
    fn material_index(
        &self,
        after_operation: &Option<String>,
        target_id: &str,
    ) -> Result<usize, String> {
        self.config
            .material
            .iter()
            .position(|c| c.after_operation == *after_operation && c.target.id() == target_id)
            .ok_or_else(|| "unconfigured material verification stage".into())
    }
    fn validate_stock_contact(
        &self,
        r: &crate::stock_contact::Report,
        m: &Motion,
        motion_sha256: &str,
        completed: u64,
    ) -> Result<(), String> {
        use verification::{FindingKind, Status, ToolPart};
        let options = self
            .config
            .stock_contact
            .ok_or("unconfigured stock contact")?;
        let options_sha256 = self
            .options_sha256
            .as_deref()
            .ok_or("unconfigured stock contact")?;
        let (nx, ny, _) = self.stock.grid()?;
        if r.algorithm != "continuous_stock_contact_v1"
            || r.stock != self.stock
            || r.pre_generation != completed - 1
            || r.options_sha256 != options_sha256
            || self.tool_sha256.get(&m.tool) != Some(&r.tool_sha256)
            || r.motion_sha256 != motion_sha256
            || r.motion_id != m.id
            || r.operation != m.operation
            || r.tool != m.tool
            || r.scope != crate::stock_contact::scope(m.kind)
            || r.findings.len() > options.max_findings
            || r.stats.nodes > options.max_nodes
            || r.stats.cell_reads > options.max_cell_reads
            || r.fully_examined != (r.stats.unexamined_parts == 0 && !r.stats.work_exhausted)
            || r.findings.iter().any(|f| {
                f.finding.kind != FindingKind::StockContact
                    || f.finding.object_id != "stock"
                    || f.cell_range[0] >= f.cell_range[2]
                    || f.cell_range[1] >= f.cell_range[3]
                    || f.cell_range[2] > nx
                    || f.cell_range[3] > ny
                    || f.finding.fraction_interval[0] < 0.
                    || f.finding.fraction_interval[1] > 1.
                    || f.finding.fraction_interval[0] > f.finding.fraction_interval[1]
                    || f.finding.status == Status::Clear
                    || f.solid_lower_mm < self.stock.min_mm[2]
                    || f.possible_upper_mm > self.stock.max_mm[2]
                    || f.solid_lower_mm > f.possible_upper_mm
                    || (m.kind != crate::motion::MoveKind::Rapid
                        && !(m.kind.is_probe() && !m.kind.expects_contact())
                        && f.finding.part == Some(ToolPart::Cutter))
                    || (f.finding.status == Status::Violation
                        && (f.finding.witness.is_none() || f.contact_point_mm.is_none()))
                    || f.finding.witness.as_ref().is_some_and(|w| {
                        w.margin_lower_mm <= 0.
                            || w.fraction < f.finding.fraction_interval[0]
                            || w.fraction > f.finding.fraction_interval[1]
                    })
                    || f.contact_point_mm
                        .is_some_and(|p| p[2] <= self.stock.min_mm[2] || p[2] >= f.solid_lower_mm)
                    || f.obstruction_top_mm
                        .is_some_and(|z| !(z > self.stock.min_mm[2] && z <= self.stock.max_mm[2]))
                    || f.lowest_tip_z_mm.is_some_and(|z| !z.is_finite())
                    || f.max_clear_radius_mm
                        .is_some_and(|r| !(r.is_finite() && r >= 0.))
                    || ((f.obstruction_top_mm.is_some() || f.max_clear_radius_mm.is_some())
                        && f.lowest_tip_z_mm.is_none())
            })
            || (r.status == Status::Clear && (!r.findings.is_empty() || !r.fully_examined))
            || (r.status == Status::Violation
                && !r
                    .findings
                    .iter()
                    .any(|f| f.finding.status == Status::Violation))
        {
            return Err("stock-contact attribution, source, cursor or scope mismatch".into());
        }
        Ok(())
    }
    /// Validate attribution, source identities and scope without claiming to
    /// reexecute the checker. Useful for retained random-access report pages.
    pub fn decode(
        &self,
        bytes: &[u8],
        completed: u64,
        motion: Option<&Motion>,
    ) -> Result<Record, String> {
        let record =
            crate::stream::decode_verification(&self.identity, bytes, DEFAULT_FRAME_LIMIT)?;
        let p = &record.progress;
        let count = p
            .clear
            .checked_add(p.violation)
            .and_then(|n| n.checked_add(p.uncertain));
        if record.completed != completed
            || p.from_completed > p.through_completed
            || p.through_completed > completed
            || count != Some(p.through_completed - p.from_completed)
            || p.material_reports > self.config.material.len() as u64
            || p.records == 0
            || p.records > i64::MAX as u64
            || (!self.config.motion_checks() && p.through_completed != p.from_completed)
        {
            return Err("verification cursor/progress mismatch".into());
        }
        match &record.check {
            Check::Motion {
                report,
                stock_contact,
            } => {
                let m = motion.ok_or("motion verification needs the committed source motion")?;
                if self.r_plane_operations.contains_key(&m.operation)
                    && m.kind.is_rapid()
                    && m.curve.start()[..2] != m.curve.end()[..2]
                    && (report
                        .as_ref()
                        .is_none_or(|r| r.status != verification::Status::Clear)
                        || stock_contact
                            .as_ref()
                            .is_none_or(|r| r.status != verification::Status::Clear))
                {
                    return Err("R-plane drilling XY travel is not proven Clear against both scene and stock; use clearance travel or correct the declared scene/stock and proof budget".into());
                }
                if !self.config.motion_checks()
                    || report.is_some() != self.config.scene.is_some()
                    || stock_contact.is_some() != self.config.stock_contact.is_some()
                    || completed == 0
                    || p.through_completed != completed
                {
                    return Err("unconfigured/missing motion checker or cursor mismatch".into());
                }
                // One canonical identity per motion, shared by both checks.
                let motion_sha256 = verification::motion_identity(m);
                if let (Some(r), Some(c)) = (report.as_ref(), self.config.scene.as_ref())
                    && (completed == 0
                        || p.through_completed != completed
                        || r.motion_id != m.id
                        || r.operation != m.operation
                        || r.tool != m.tool
                        || r.motion_sha256 != motion_sha256
                        || self.tool_sha256.get(&m.tool) != Some(&r.tool_sha256)
                        || self.scene_sha256.as_ref() != Some(&r.scene_sha256)
                        || r.scene_id != c.scene.id
                        || r.revision != c.scene.revision
                        || r.findings.len() > c.options.max_findings
                        || r.coverage.configured_prism_bodies != c.scene.bodies.len()
                        || r.coverage.enclosure_only_bodies
                            != c.scene
                                .bodies
                                .iter()
                                .filter(|b| {
                                    b.representation == verification::Representation::OuterEnvelope
                                })
                                .count()
                        || r.coverage.evolving_stock_contact
                        || r.coverage.remaining_material
                        || r.coverage.controller_execution
                        || (r.coverage.machine_tip_travel_examined && c.scene.machine.is_none())
                        || (c.scene.machine.is_some()
                            && !r.coverage.machine_tip_travel_examined
                            && r.stats.unexamined_pairs == 0)
                        || r.coverage.declared_fed_rate_checked
                            != (c.scene.machine.is_some() && m.feed_mm_min.is_some())
                        || r.coverage.nominal_normal_accel_checked
                            != (c
                                .scene
                                .machine
                                .as_ref()
                                .and_then(|l| l.max_normal_accel_mm_s2)
                                .is_some()
                                && m.feed_mm_min.is_some())
                        || r.coverage.nominal_axis_feed_checked
                            != (c
                                .scene
                                .machine
                                .as_ref()
                                .and_then(|l| l.max_axis_feed_mm_min)
                                .is_some()
                                && m.feed_mm_min.is_some())
                        || r.findings.iter().any(|f| {
                            f.fraction_interval[0] < 0.
                                || f.fraction_interval[1] > 1.
                                || f.fraction_interval[0] > f.fraction_interval[1]
                                || f.witness.as_ref().is_some_and(|w| {
                                    w.fraction < f.fraction_interval[0]
                                        || w.fraction > f.fraction_interval[1]
                                        || w.margin_lower_mm <= 0.
                                })
                                || (matches!(
                                    f.kind,
                                    verification::FindingKind::FixtureContact
                                        | verification::FindingKind::Gouge
                                ) && c.scene.bodies.iter().any(|b| {
                                    b.id == f.object_id
                                        && b.representation
                                            == verification::Representation::OuterEnvelope
                                }) && (f.status == verification::Status::Violation
                                    || f.witness.is_some()))
                        })
                        || (r.status == verification::Status::Clear
                            && (!r.findings.is_empty()
                                || r.stats.unexamined_pairs != 0
                                || r.stats.budget_exhausted)))
                {
                    return Err(
                        "motion verification attribution, source or coverage mismatch".into(),
                    );
                }
                if let Some(r) = stock_contact {
                    self.validate_stock_contact(r, m, &motion_sha256, completed)?;
                }
            }
            Check::MaterialStarted {
                after_operation,
                target_id,
                target_sha256,
            } => {
                let i = self.material_index(after_operation, target_id)?;
                if *target_id != self.config.material[i].target.id()
                    || *target_sha256 != self.target_sha256[i]
                {
                    return Err("material start target identity mismatch".into());
                }
            }
            Check::Material {
                after_operation,
                report: r,
                sweep_proof,
            } => {
                let i = self.material_index(after_operation, &r.target_id)?;
                let c = &self.config.material[i];
                let binding = r
                    .context
                    .run
                    .as_ref()
                    .ok_or("material report lacks run binding")?;
                let (nx, ny, _) = self.stock.grid()?;
                let scale = self
                    .stock
                    .min_mm
                    .into_iter()
                    .chain(self.stock.max_mm)
                    .map(f64::abs)
                    .fold(1., f64::max);
                let proof_available = c.options.gouge_tolerance()
                    - self.proof_source_error_mm[i]
                    - 1024. * f64::EPSILON * scale
                    > 0.;
                let finishing_valid = match (c.target.finishing_scope(), r.finishing.as_ref()) {
                    (None, None) => true,
                    (Some(scope), Some(f)) => {
                        let material::Definition::Surface(source) = &c.target else {
                            return Err("finishing report needs a surface target".into());
                        };
                        let inner = !source.inner_patches.is_empty()
                            || source.contact_witnesses.is_some()
                            || source.surface.surface_error_mm == 0.
                            || matches!(
                                source.source_enclosure,
                                material::SurfaceEnclosure::Inscribed
                            );
                        f.valid_binding(scope, c.options, nx * ny)
                            && f.inner_contact_available == inner
                    }
                    _ => false,
                };
                if !finishing_valid
                    || r.algorithm != c.target.algorithm()
                    || r.target_id != c.target.id()
                    || r.target_revision != c.target.revision()
                    || r.target_sha256 != self.target_sha256[i]
                    || binding.run != self.run
                    || binding.manifest_sha256 != self.manifest_sha256
                    || verification::identity(&r.context.stock)?
                        != verification::identity(&self.stock)?
                    || r.context.generation != completed
                    || r.context.fraction != 0.
                    || r.comparison_tolerance_mm != c.options.comparison_tolerance_mm
                    || r.residual_tolerance_mm != c.options.residual_tolerance_mm
                    || r.gouge_tolerance_mm != c.options.gouge_tolerance_mm
                    || r.scope_to_region != c.options.scope_to_region
                    || r.findings.len() > c.options.max_findings
                    || r.stats.validated_cells != nx * ny
                    || r.stats
                        .classified_cells
                        .checked_add(r.stats.unexamined_cells)
                        != Some(nx * ny)
                    || r.complete
                        != (r.stats.unexamined_cells == 0
                            && r.finishing.as_ref().is_none_or(|f| f.complete))
                    || r.stock_sha256.len() != 64
                    || !r.stock_sha256.bytes().all(|b| b.is_ascii_hexdigit())
                    || [&r.residual, &r.gouge].iter().any(|s| {
                        s.volume_mm3[0] < 0.
                            || s.volume_mm3[1] < s.volume_mm3[0]
                            || s.definite_cells
                                .checked_add(s.possible_only_cells)
                                .is_none_or(|n| n > r.stats.classified_cells)
                            || (s.assessment == material::Assessment::WithinTolerance
                                && (s.definite_cells != 0
                                    || s.possible_only_cells != 0
                                    || r.stats.unexamined_cells != 0))
                    })
                    || r.findings.iter().any(|f| f.cell_index as usize >= nx * ny)
                    // The budgets ran with: the configured ones, within the
                    // allowed maximums, and a stop names one exactly when
                    // work was exhausted (#108).
                    || c.options
                        .max_tile_nodes
                        .is_some_and(|n| n != r.stats.max_tile_nodes)
                    || c.options
                        .max_boundary_tests
                        .is_some_and(|n| n != r.stats.max_boundary_tests)
                    || !(1..=material::MAX_TILE_NODES).contains(&r.stats.max_tile_nodes)
                    || !(1..=material::MAX_BOUNDARY_TESTS).contains(&r.stats.max_boundary_tests)
                    || r.stats.tile_nodes > r.stats.max_tile_nodes
                    || r.stats.estimated_boundary_tests > r.stats.max_boundary_tests
                    || r.stats.work_exhausted != r.stats.stopped_by.is_some()
                    // A proof decides at most the report's possible-only
                    // gouge cells, at the configured tolerance.
                    || sweep_proof.as_ref().is_some_and(|p| {
                        p.decided_cells > r.gouge.possible_only_cells
                            || p.certified_cells > r.gouge.possible_only_cells
                            || (p.certified_cells != 0 && p.certified.is_empty())
                            || !p.certified.iter().all(|d| self.allows(d, completed))
                            || p.tolerance_mm != c.options.gouge_tolerance()
                            || p.surface_error_mm != self.proof_source_error_mm[i]
                            // Complete history needs the raw stock, and then
                            // accounts for every motion since it (a resumed
                            // stream's kept proof state, #108); otherwise
                            // exactly the motions this stream replayed.
                            || (p.history_complete && !self.raw_stock)
                            || p.proven_moves.checked_add(p.unproven_moves)
                                != if p.history_complete {
                                    Some(completed)
                                } else {
                                    completed.checked_sub(record.progress.from_completed)
                                }
                            || (!proof_available && p.proven_moves != 0)
                            || ((!p.history_complete || !proof_available) && p.unavailable.is_none())
                            || (p.decided_cells != 0
                                && (!p.history_complete || !proof_available || p.unavailable.is_some() || !r.complete))
                    })
                {
                    return Err("material verification source, cursor or coverage mismatch".into());
                }
            }
            Check::Solid { report: r } => {
                let c = self
                    .config
                    .solid
                    .as_ref()
                    .ok_or("unconfigured check against the finished part")?;
                let m = &r.moves;
                let counted = [m.proven, m.unproven, m.gouges]
                    .into_iter()
                    .try_fold(m.from_completed, u64::checked_add);
                if self.solid_sha256.as_ref() != Some(&r.target_sha256)
                    || r.target_id != c.id
                    || r.target_revision != c.revision
                    || r.solid.is_some() != c.compare
                    || r.history_proven != c.history_proven
                    || r.solid.as_ref().is_some_and(|s| {
                        s.tolerance_mm != c.tolerance_mm
                            || s.surface_error_mm != c.surface.surface_error_mm
                    })
                    || counted != Some(completed)
                    || m.findings.len()
                        != usize::try_from(m.unproven + m.gouges)
                            .map_or(PART_FINDINGS, |n| n.min(PART_FINDINGS))
                    || m.findings.iter().any(|f| {
                        f.cursor <= m.from_completed
                            || f.cursor > completed
                            || !(0. ..=1.).contains(&f.fraction)
                    })
                    || !r.deviations.iter().all(|d| self.allows(d, completed))
                    || part_status(c, m, r.solid.as_ref(), &r.deviations)
                        != (r.status, r.detail.clone())
                {
                    return Err("finished-part check source, cursor or coverage mismatch".into());
                }
            }
        }
        Ok(record)
    }
}
use sha2::Digest;

/// The run starts from its whole raw stock, so its own moves are all that
/// was ever cut.
fn raw_stock(manifest: &StreamManifest) -> bool {
    manifest.initial_stock.is_none()
        && manifest
            .indexed
            .as_ref()
            .is_none_or(|s| s.stock_before.is_none())
}

/// Every swarf operation whose certificate the run's checks know of: those the
/// run plans, and the ones its configuration names.
fn swarf_walls(manifest: &StreamManifest, config: &Config) -> Vec<SwarfWalls> {
    let mut out: Vec<SwarfWalls> = manifest
        .operations
        .iter()
        .filter_map(|op| {
            let Operation::Swarf(op) = op else {
                return None;
            };
            Some(SwarfWalls {
                operation: SwarfOperation {
                    part: None,
                    ..op.clone()
                },
                tool: manifest.tools.iter().find(|t| t.id == op.tool)?.clone(),
                frame: setup_frame(manifest),
                earlier: false,
            })
        })
        .collect();
    for walls in &config.swarf {
        let planned = out
            .iter()
            .any(|w| !walls.earlier && !w.earlier && w.operation.id == walls.operation.id);
        if !planned {
            out.push(walls.clone());
        }
    }
    out
}
/// Where the run's setup is in the stock's coordinates.
fn setup_frame(manifest: &StreamManifest) -> WorkFrame {
    manifest
        .indexed
        .as_ref()
        .map_or_else(WorkFrame::identity, |s| s.frame.clone())
}

/// A swarf operation known to the checks. Its walls are worked out when a move
/// that is not proven without them, or the finished stock, first asks.
struct Swarfed {
    source: SwarfWalls,
    /// In the stock's coordinates, and in the setup's.
    walls: Option<[CertifiedWalls; 2]>,
    /// The finished part, and each material target, sorted into the walls and
    /// the rest.
    part: Option<WallSplit>,
    targets: Vec<Option<WallSplit>>,
    /// It has cut: in a setup before, or by a move of this run.
    seen: bool,
    /// The moves proven only with the certificate, without the move being made
    /// and with it.
    moves: [u64; 2],
}
impl Swarfed {
    fn new(source: SwarfWalls, targets: usize, completed: u64) -> Self {
        Self {
            // What moved before a run was resumed is unseen.
            seen: source.earlier || completed > 0,
            source,
            walls: None,
            part: None,
            targets: (0..targets).map(|_| None).collect(),
            moves: [0; 2],
        }
    }
    /// Whether `motion` is one of its cuts.
    fn makes(&self, motion: &Motion) -> bool {
        !self.source.earlier && self.source.operation.id == motion.operation && motion.kind.cuts()
    }
    fn certify(&mut self, setup: &WorkFrame, cancel: &impl CancelSignal) -> Result<(), String> {
        if self.walls.is_none() {
            let own = CertifiedWalls::of(&self.source.operation, &self.source.tool, cancel)?;
            let in_stock = own.placed(&self.source.frame);
            let in_setup = in_stock.placed(&crate::indexed::inverse(setup));
            self.walls = Some([in_stock, in_setup]);
        }
        Ok(())
    }
    /// What the checks allow it, once its walls are worked out; none where its
    /// cut does not go into them.
    fn deviation(&self) -> Option<WallDeviation> {
        let certified_mm = self.walls.as_ref()?[0].into_mm;
        (certified_mm > 0.).then(|| WallDeviation {
            operation: self.source.operation.id.clone(),
            earlier: self.source.earlier,
            certified_mm,
            wall_tolerance_mm: self.source.operation.wall_tolerance_mm,
            moves: self.moves[1],
        })
    }
    /// A cut of this operation that is not proven against `surface` as it is,
    /// again with the certified deviation allowed on its own walls. `target`:
    /// the material target `surface` is, in the setup's coordinates; none for
    /// the finished part, in the stock's. None: nothing is certified.
    #[allow(clippy::too_many_arguments)]
    fn check(
        &mut self,
        target: Option<usize>,
        (surface, mesh): (&ObliqueSurface, &crate::surface::SurfaceMesh),
        setup: &WorkFrame,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        (gouge_tolerance_mm, clearance_mm, max_tests): (f64, f64, usize),
        cancel: &impl CancelSignal,
    ) -> Result<Option<PoseClearance>, String> {
        self.certify(setup, cancel)?;
        let Some(walls) = &self.walls else {
            return Ok(None);
        };
        let (walls, split) = match target {
            None => (&walls[0], &mut self.part),
            Some(i) => (&walls[1], &mut self.targets[i]),
        };
        if walls.into_mm <= 0. {
            return Ok(None);
        }
        if split.is_none() {
            *split = Some(walls.split(mesh, cancel)?);
        }
        let Some(split) = split else {
            return Ok(None);
        };
        let (found, _) = split.check_move(
            surface,
            tool,
            pose,
            gouge_tolerance_mm,
            clearance_mm,
            max_tests,
            cancel,
        )?;
        if found == PoseClearance::Clear {
            self.moves[1] = self.moves[0] + 1;
        }
        Ok(Some(found))
    }
}

#[derive(Clone)]
pub struct Tracker {
    pub binding: Arc<Binding>,
    pub progress: Progress,
    pending: Option<(usize, u64)>,
    done: Vec<usize>,
    solid_done: bool,
}
impl Tracker {
    pub fn new(binding: Arc<Binding>, completed: u64) -> Self {
        Self {
            binding,
            progress: Progress {
                from_completed: completed,
                through_completed: completed,
                ..Progress::default()
            },
            pending: None,
            done: Vec::new(),
            solid_done: false,
        }
    }
    /// Transactional metadata receipt; failed records preserve coverage state.
    pub fn accept(
        &mut self,
        bytes: &[u8],
        completed: u64,
        motion: Option<&Motion>,
    ) -> Result<Record, String> {
        let r = self.binding.decode(bytes, completed, motion)?;
        let mut expected = self.progress.clone();
        let mut pending = self.pending;
        let mut solid_done = self.solid_done;
        let mut finished = None;
        match &r.check {
            Check::Motion { .. } => {
                if pending.is_some()
                    || solid_done
                    || completed
                        != expected
                            .through_completed
                            .checked_add(1)
                            .ok_or("verification cursor exhausted")?
                {
                    return Err(
                        "missing/repeated verification or material check still active".into(),
                    );
                }
                expected.motion(completed, r.check.motion_status().unwrap());
            }
            Check::MaterialStarted {
                after_operation,
                target_id,
                ..
            } => {
                let i = self.binding.material_index(after_operation, target_id)?;
                if pending.is_some()
                    || self.done.contains(&i)
                    || self.binding.config.motion_checks()
                        && expected.through_completed != completed
                {
                    return Err("repeated material stage or unchecked motion prefix".into());
                }
                expected.records += 1;
                pending = Some((i, completed));
            }
            Check::Material {
                after_operation,
                report,
                ..
            } => {
                let i = self
                    .binding
                    .material_index(after_operation, &report.target_id)?;
                if pending != Some((i, completed)) {
                    return Err("material report lacks matching started stage/cursor".into());
                }
                expected.records += 1;
                expected.material_reports += 1;
                pending = None;
                finished = Some(i);
            }
            Check::Solid { .. } => {
                if pending.is_some()
                    || solid_done
                    || self.binding.config.motion_checks()
                        && expected.through_completed != completed
                {
                    return Err(
                        "repeated check against the finished part, or unchecked motion prefix"
                            .into(),
                    );
                }
                expected.records += 1;
                solid_done = true;
            }
        }
        if r.progress != expected {
            return Err("missing/repeated/out-of-order verification progress".into());
        }
        self.progress = expected;
        self.pending = pending;
        self.solid_done = solid_done;
        if let Some(i) = finished {
            self.done.push(i);
        }
        Ok(r)
    }
    pub fn finish(&self, completed: u64) -> Result<(), String> {
        if self.pending.is_some()
            || self.done.len() != self.binding.config.material.len()
            || self.solid_done != self.binding.config.solid.is_some()
            || self.binding.config.motion_checks() && self.progress.through_completed != completed
        {
            return Err("verification incomplete at run end".into());
        }
        Ok(())
    }
}

/// A move placed in a shared stock by its setup, or whose tool axis turns:
/// its whole motion where the stock is and in the setup's own coordinates.
pub(crate) struct Placed<'a> {
    pub in_stock: &'a PoseMove,
    pub in_setup: &'a PoseMove,
    /// Shows the assembly parts that may not touch stock clear of it, from
    /// the stock itself. False: not shown.
    pub clear: &'a dyn Fn() -> Result<bool, String>,
}

/// The running proof of a run's moves against the finished part.
struct PartProof {
    surface: ObliqueSurface,
    moves: PartMoves,
    /// The counts before the move being made, to restore should it fail.
    before: Option<PartMoves>,
}
impl PartProof {
    /// `swarfed`: the swarf operation this move is a cut of, and the frame of
    /// the run's setup.
    #[allow(clippy::too_many_arguments)]
    fn motion(
        &mut self,
        check: &SolidCheck,
        tool: &PreparedAssembly,
        motion: &Motion,
        pose: &PoseMove,
        completed: u64,
        swarfed: Option<(&mut Swarfed, &WorkFrame)>,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        self.before = Some(self.moves.clone());
        let mut found = self.surface.check_move(
            tool,
            pose,
            check.gouge_tolerance_mm,
            check.clearance_mm,
            check.max_tests,
            cancel,
        )?;
        let mut allowed = String::new();
        if found != PoseClearance::Clear
            && let Some((swarfed, setup)) = swarfed
            && let Some(again) = swarfed.check(
                None,
                (&self.surface, &check.surface),
                setup,
                tool,
                pose,
                (
                    check.gouge_tolerance_mm,
                    check.clearance_mm,
                    check.max_tests,
                ),
                cancel,
            )?
        {
            found = again;
            if let Some(d) = swarfed.deviation() {
                allowed = format!(
                    " ({:.4} mm more than the tolerance is allowed, on the operation's own certified wall alone)",
                    d.certified_mm
                );
            }
        }
        let (fraction, depth_mm, point_mm, reason) = match found {
            PoseClearance::Clear => {
                self.moves.proven += 1;
                return Ok(());
            }
            PoseClearance::Gouge {
                at,
                depth_mm,
                point,
            } => {
                self.moves.gouges += 1;
                let reason = format!(
                    "it cuts {depth_mm:.4} mm deep at ({:.3}, {:.3}, {:.3}){allowed}",
                    point[0], point[1], point[2]
                );
                (at, Some(depth_mm), Some(point), reason)
            }
            PoseClearance::Unproven { at, reason } => {
                self.moves.unproven += 1;
                (at, None, None, format!("{reason}{allowed}"))
            }
        };
        self.moves.list(PartMove {
            cursor: completed,
            motion: motion.id,
            operation: motion.operation.clone(),
            tool: motion.tool.clone(),
            fraction: fraction.clamp(0., 1.),
            depth_mm,
            point_mm,
            reason,
        });
        Ok(())
    }
}

/// Stock contact of a move whose tool axis turns: `clear` says whether the
/// stock's rays show the checked parts clear of possible material. The
/// height view is no witness here, so what is not shown is uncertain.
fn turning_contact(
    stock: &Stock,
    motion: &Motion,
    digests: &crate::stock_contact::Digests,
    clear: bool,
) -> Result<crate::stock_contact::Report, String> {
    use verification::{Finding, FindingKind, Status};
    let spec = stock.spec();
    let (nx, ny, _) = spec.grid()?;
    let findings = if clear {
        vec![]
    } else {
        vec![crate::stock_contact::ContactFinding {
            finding: Finding {
                status: Status::Uncertain,
                kind: FindingKind::StockContact,
                object_id: "stock".into(),
                part: None,
                holder_section: None,
                fraction_interval: [0., 1.],
                witness: None,
                detail:
                    "No grid of the stock's rays shows the turning tool clear of possible material"
                        .into(),
            },
            cell_range: [0, 0, nx, ny],
            solid_lower_mm: spec.min_mm[2],
            possible_upper_mm: spec.max_mm[2],
            contact_point_mm: None,
            obstruction_top_mm: None,
            lowest_tip_z_mm: None,
            max_clear_radius_mm: None,
        }]
    };
    Ok(crate::stock_contact::Report {
        algorithm: "continuous_stock_contact_v1".into(),
        stock: spec.clone(),
        pre_generation: stock.generation(),
        options_sha256: digests.options.clone(),
        tool_sha256: digests.tool.clone(),
        motion_sha256: digests.motion.clone(),
        motion_id: motion.id,
        operation: motion.operation.clone(),
        tool: motion.tool.clone(),
        scope: crate::stock_contact::scope(motion.kind).into(),
        status: if clear {
            Status::Clear
        } else {
            Status::Uncertain
        },
        fully_examined: true,
        findings,
        stats: Default::default(),
        numerical_policy: "The tool's whole motion against the stock's rays: clear when one grid shows the swept assembly misses possible material, uncertain otherwise".into(),
    })
}

/// The scene, targets, proofs and finished part a run's checks work with, made
/// from their configuration. One place makes them, for a run (`Runtime::prepare`)
/// and for the question whether a run could (`check_preparation`), so both
/// refuse the same configurations in the same words.
struct PreparedChecks {
    scene: Option<verification::PreparedScene>,
    targets: Vec<material::PreparedMaterial>,
    proofs: Vec<Option<material::SweepProof>>,
    part: Option<ObliqueSurface>,
}
impl PreparedChecks {
    fn new(
        config: &Config,
        stock: &crate::stock::StockSpec,
        history_complete: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        // Between the parts that do not look at the signal themselves.
        let go_on = || {
            if cancel.is_cancelled() {
                Err("verification preparation cancelled".to_string())
            } else {
                Ok(())
            }
        };
        let proofs = config
            .material
            .iter()
            .map(|c| {
                go_on()?;
                match &c.target {
                    material::Definition::Surface(t) => {
                        material::SweepProof::new(t, c.options, stock, history_complete, cancel)
                    }
                    material::Definition::Prismatic(t) => {
                        material::SweepProof::new_prismatic(t, c.options, stock, history_complete)
                    }
                }
                .map(Some)
            })
            .collect::<Result<_, String>>()?;
        go_on()?;
        let scene = config
            .scene
            .as_ref()
            .map(|c| c.scene.prepare(c.options))
            .transpose()?;
        let targets = config
            .material
            .iter()
            .map(|c| {
                go_on()?;
                c.target.prepare_cancel(c.options, cancel)
            })
            .collect::<Result<_, String>>()?;
        go_on()?;
        let part = config
            .solid
            .as_ref()
            .map(|c| ObliqueSurface::new(&c.surface, cancel))
            .transpose()?;
        Ok(Self {
            scene,
            targets,
            proofs,
            part,
        })
    }
}

/// Refuse a run whose configured checks cannot be prepared, as the run itself
/// would when it starts. What is prepared is let go: the identities a run's
/// records carry (`Binding`) are not worked out for it.
pub(crate) fn check_preparation(
    manifest: &StreamManifest,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    let Some(config) = &manifest.verification else {
        return Ok(());
    };
    PreparedChecks::new(config, &manifest.view_spec()?, raw_stock(manifest), cancel).map(drop)
}

pub(crate) struct Runtime {
    wear_by_operation: HashMap<String, f64>,
    scene: Option<verification::PreparedScene>,
    targets: Vec<material::PreparedMaterial>,
    /// Per surface target: every motion proven against it (#72).
    proofs: Vec<Option<material::SweepProof>>,
    /// Per surface target: its facets for a turning tool, once one moves.
    turning: Vec<Option<ObliqueSurface>>,
    part: Option<PartProof>,
    swarfed: Vec<Swarfed>,
    /// Places the setup's coordinates in the stock's.
    frame: WorkFrame,
    /// The stream's curve tolerance (validated every motion already).
    sweep_tolerance_mm: f64,
    sweep_options: crate::stock::SweepOptions,
    pub tracker: Tracker,
}
impl Runtime {
    pub fn ready_for_motion(&self) -> Result<(), String> {
        if self.tracker.pending.is_some() {
            return Err("material check still active; stock cannot advance".into());
        }
        Ok(())
    }
    /// `restored`: the stream resumes from a retained checkpoint (never
    /// evidence of raw stock, even at cursor 0). `states`: the per-move
    /// proof states that checkpoint kept (#108), one per material stage.
    /// Without them a resumed stream decides no cell: the motions before it
    /// are unseen.
    pub fn prepare(
        manifest: &StreamManifest,
        completed: u64,
        restored: bool,
        states: Option<&[Vec<u8>]>,
    ) -> Result<Self, String> {
        let binding = Arc::new(Binding::new(manifest)?);
        // A retained snapshot is not proof of raw stock, including one restored
        // at cursor zero with valid bounded cell data.
        let PreparedChecks {
            scene,
            targets,
            proofs,
            part,
        } = PreparedChecks::new(
            &binding.config,
            &binding.stock,
            !restored && completed == 0 && binding.raw_stock,
            &std::sync::atomic::AtomicBool::new(false),
        )?;
        let mut runtime = Self {
            wear_by_operation: stated_wear(&manifest.operations)
                .chain(binding.config.register_wear.iter().cloned())
                .map(|w| (w.operation, crate::motion::wear_corner_reach(w.register_mm)))
                .collect(),
            scene,
            targets,
            turning: binding.config.material.iter().map(|_| None).collect(),
            swarfed: swarf_walls(manifest, &binding.config)
                .into_iter()
                .map(|w| Swarfed::new(w, binding.config.material.len(), completed))
                .collect(),
            frame: setup_frame(manifest),
            part: part.map(|surface| PartProof {
                surface,
                moves: PartMoves {
                    from_completed: completed,
                    ..PartMoves::default()
                },
                before: None,
            }),
            proofs,
            sweep_tolerance_mm: manifest.sweep.tolerance_mm,
            sweep_options: manifest.sweep,
            tracker: Tracker::new(binding, completed),
        };
        runtime.restore_proofs(completed, states, restored)?;
        Ok(runtime)
    }
    /// The per-move proof states at the current cursor, one per material
    /// stage, for a checkpoint (#108). None when no stage has a proof.
    pub fn proof_states(&self) -> Option<Vec<Vec<u8>>> {
        self.proofs.iter().any(Option::is_some).then(|| {
            self.proofs
                .iter()
                .map(|p| {
                    p.as_ref()
                        .map(material::SweepProof::state)
                        .unwrap_or_default()
                })
                .collect()
        })
    }
    /// Set the proofs to a checkpoint at `completed`: its kept states, or
    /// (none kept) a fresh run at 0 and an unseen history after it. All
    /// states are checked before any proof changes.
    pub fn restore_proofs(
        &mut self,
        completed: u64,
        states: Option<&[Vec<u8>]>,
        restored: bool,
    ) -> Result<(), String> {
        let raw = self.tracker.binding.raw_stock;
        let Some(states) = states else {
            let fresh = raw && !restored && completed == 0;
            for proof in self.proofs.iter_mut().flatten() {
                proof.reset(fresh);
            }
            return Ok(());
        };
        if states.len() != self.proofs.len() {
            return Err("checkpoint material proof states do not match the run's stages".into());
        }
        let mut restored = Vec::with_capacity(states.len());
        for (proof, state) in self.proofs.iter().zip(states) {
            restored.push(match proof {
                Some(_) => Some(state.as_slice()),
                None if state.is_empty() => None,
                None => return Err("checkpoint material proof state for an unproven stage".into()),
            });
        }
        // Decode every state first, so a bad one leaves all proofs as they
        // were.
        let mut decoded = Vec::with_capacity(restored.len());
        for (proof, state) in self.proofs.iter().zip(&restored) {
            if let (Some(proof), Some(state)) = (proof, state) {
                decoded.push(proof.decode_state(state)?);
            }
        }
        for (proof, state) in self.proofs.iter_mut().flatten().zip(decoded) {
            proof.apply_state(state, raw);
        }
        Ok(())
    }
    pub fn motion(
        &mut self,
        stock: &Stock,
        tool: &PreparedAssembly,
        motion: &Motion,
        completed: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<u8>>, String> {
        self.motion_with(stock, None, None, tool, motion, completed, cancel)
    }
    /// As `motion`; with `dexel`, a tri-dexel run's stock decides stock
    /// contact the height view leaves uncertain when its rays prove the
    /// whole assembly's sweep clear of possible material
    /// (`DexelStock::proves_clear`). A violation (certain material touched,
    /// read from the height view) is never changed. `placed`: the move's
    /// motion where the stock is, for a setup on a shared stock and for a
    /// turning tool axis.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn motion_with(
        &mut self,
        stock: &Stock,
        dexel: Option<&crate::dexel::DexelStock>,
        placed: Option<Placed<'_>>,
        tool: &PreparedAssembly,
        motion: &Motion,
        completed: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<u8>>, String> {
        let tolerance = self.sweep_tolerance_mm;
        for proof in self.proofs.iter_mut().flatten() {
            proof.begin_motion(completed);
        }
        for swarfed in &mut self.swarfed {
            swarfed.moves[0] = swarfed.moves[1];
            // Only its own cuts ask for the part sorted by its walls, a copy
            // of the whole of it: 14 of a finished wheel's came to 1.5 GB.
            if swarfed.source.operation.id != motion.operation {
                swarfed.part = None;
                swarfed.targets.fill_with(|| None);
            }
        }
        let mut swarfed = self.swarfed.iter_mut().find(|s| s.makes(motion));
        if let Some(swarfed) = &mut swarfed {
            swarfed.seen = true;
        }
        for (i, proof) in self.proofs.iter_mut().enumerate() {
            let Some(proof) = proof else { continue };
            if motion.axis.is_fixed()
                && (swarfed.is_none() || proof.proves(tool, motion, tolerance, cancel)?)
            {
                proof.motion(tool, motion, tolerance, cancel)?;
                continue;
            }
            // The same claim for a tool that turns (`docs/multi-axis.md`
            // 8.4), against the target's facets; and for one that cuts a
            // swarf wall, which may go into that wall by what is certified.
            let own;
            let pose = match &placed {
                Some(p) => p.in_setup,
                None => {
                    own = crate::indexed::setup_pose(None, tool.definition(), motion, tolerance)?;
                    &own
                }
            };
            let c = &self.tracker.binding.config.material[i];
            let gouge = c.options.gouge_tolerance();
            let found = match &c.target {
                material::Definition::Surface(t) if gouge > t.surface.surface_error_mm => {
                    if self.turning[i].is_none() {
                        self.turning[i] = Some(ObliqueSurface::new(&t.surface, cancel)?);
                    }
                    let surface = self.turning[i].as_ref().ok_or(TURNING)?;
                    let found = surface.check_move(tool, pose, gouge, 0., TURNING_TESTS, cancel)?;
                    match swarfed.as_deref_mut() {
                        Some(swarfed) if found != PoseClearance::Clear => swarfed
                            .check(
                                Some(i),
                                (surface, &t.surface),
                                &self.frame,
                                tool,
                                pose,
                                (gouge, 0., TURNING_TESTS),
                                cancel,
                            )?
                            .unwrap_or(found),
                        _ => found,
                    }
                }
                _ => PoseClearance::Unproven {
                    at: 0.,
                    reason: String::new(),
                },
            };
            let at = match found {
                PoseClearance::Clear => None,
                PoseClearance::Gouge { at, .. } | PoseClearance::Unproven { at, .. } => {
                    Some(pose.pose(at.clamp(0., 1.))?.tip)
                }
            };
            if at.is_some() && motion.axis.is_fixed() {
                // It says better which cells an upright tool reaches.
                proof.motion(tool, motion, tolerance, cancel)?;
            } else {
                proof.turning(tool, motion, at);
            }
        }
        if let (Some(part), Some(check)) =
            (&mut self.part, self.tracker.binding.config.solid.as_ref())
        {
            let own;
            let pose = match &placed {
                Some(p) => p.in_stock,
                None => {
                    own = crate::indexed::stock_pose(None, tool.definition(), motion, tolerance)?;
                    &own
                }
            };
            let swarfed = swarfed.map(|s| (s, &self.frame));
            part.motion(check, tool, motion, pose, completed, swarfed, cancel)?;
        }
        if !self.tracker.binding.config.motion_checks() {
            return Ok(None);
        }
        // Run-constant identities come from the binding; the motion identity
        // is computed once and shared by both reports.
        let binding = &self.tracker.binding;
        let tool_sha256 = binding
            .tool_sha256
            .get(&motion.tool)
            .ok_or("motion tool is not declared in the run")?;
        let motion_sha256 = verification::motion_identity(motion);
        let report = self
            .scene
            .as_ref()
            .map(|scene| {
                if !motion.axis.is_fixed() {
                    let pose = placed.as_ref().ok_or(TURNING)?.in_setup;
                    return scene.verify_pose_digested(
                        tool,
                        motion,
                        pose,
                        tool_sha256,
                        &motion_sha256,
                        cancel,
                    );
                }
                scene.verify_motion_digested(
                    tool,
                    motion,
                    tool_sha256,
                    &motion_sha256,
                    self.wear_by_operation
                        .get(&motion.operation)
                        .copied()
                        .unwrap_or(0.),
                    cancel,
                )
            })
            .transpose()?
            .map(Box::new);
        let stock_contact = binding
            .config
            .stock_contact
            .map(|options| {
                let digests = crate::stock_contact::Digests {
                    options: binding.options_sha256.clone().unwrap_or_default(),
                    tool: tool_sha256.clone(),
                    motion: motion_sha256.clone(),
                };
                if !motion.axis.is_fixed() {
                    let clear = (placed.as_ref().ok_or(TURNING)?.clear)()?;
                    return turning_contact(stock, motion, &digests, clear);
                }
                let mut report = crate::stock_contact::check_digested(
                    stock, tool, motion, options, &digests, cancel,
                )?;
                if let Some(p) = &placed {
                    if report.status == verification::Status::Uncertain && (p.clear)()? {
                        report.status = verification::Status::Clear;
                        report.findings.clear();
                        report.fully_examined = true;
                        report.stats.unexamined_parts = 0;
                        report.stats.work_exhausted = false;
                        report.numerical_policy.push_str(
                            "; contact the setup's height view leaves uncertain decided clear by the shared stock (its rays, the sweep's own admission, or the path of the tool's own cut)",
                        );
                    }
                } else if let Some(d) = dexel
                    && report.status == verification::Status::Uncertain
                    && d.proves_clear(tool, motion, self.sweep_options, cancel)?
                {
                    report.status = verification::Status::Clear;
                    report.findings.clear();
                    report.numerical_policy.push_str(
                        "; uncertain height-view contact decided clear by the tri-dexel rays (one grid proves the swept assembly misses possible material)",
                    );
                }
                Ok::<_, String>(report)
            })
            .transpose()?
            .map(Box::new);
        let check = Check::Motion {
            report,
            stock_contact,
        };
        let mut progress = self.tracker.progress.clone();
        progress.motion(completed, check.motion_status().unwrap());
        self.encode(&Record {
            completed,
            progress,
            check,
        })
        .map(Some)
    }
    pub fn finish_motion(&mut self, commit: bool) {
        for proof in self.proofs.iter_mut().flatten() {
            proof.finish_motion(commit);
        }
        if let Some(part) = &mut self.part
            && let Some(before) = part.before.take()
            && !commit
        {
            part.moves = before;
        }
        if !commit {
            for swarfed in &mut self.swarfed {
                swarfed.moves[1] = swarfed.moves[0];
            }
        }
    }
    /// What is certified of the swarf walls cut so far, where a cut goes into
    /// them, in the stock's coordinates or the setup's.
    fn certified(
        &mut self,
        in_setup: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<(CertifiedWalls, WallDeviation)>, String> {
        let mut out = vec![];
        for swarfed in self.swarfed.iter_mut().filter(|s| s.seen) {
            swarfed.certify(&self.frame, cancel)?;
            if let (Some(walls), Some(deviation)) = (&swarfed.walls, swarfed.deviation()) {
                out.push((walls[usize::from(in_setup)].clone(), deviation));
            }
        }
        Ok(out)
    }
    /// The run against the finished part, once every move is made.
    pub fn solid(
        &mut self,
        stock: &RunStock,
        completed: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<u8>>, String> {
        let b = self.tracker.binding.clone();
        let (Some(check), Some(sha256)) = (&b.config.solid, &b.solid_sha256) else {
            return Ok(None);
        };
        let certified = self.certified(false, cancel)?;
        let Some(part) = &self.part else {
            return Ok(None);
        };
        let compared = if check.compare {
            let beyond = |p: Vec3| {
                certified
                    .iter()
                    .map(|(walls, _)| walls.beyond(p))
                    .fold([f64::INFINITY; 2], |a, b| [a[0].min(b[0]), a[1].min(b[1])])
            };
            Some(stock.dexel()?.compare_certified(
                &check.surface.triangles,
                check.surface.surface_error_mm,
                check.tolerance_mm,
                &beyond,
                cancel,
            )?)
        } else {
            None
        };
        let deviations = certified.into_iter().map(|(_, d)| d).collect();
        let report = PartReport::new(check, sha256, part.moves.clone(), compared, deviations);
        let mut progress = self.tracker.progress.clone();
        progress.records += 1;
        let bytes = self.encode(&Record {
            completed,
            progress,
            check: Check::Solid {
                report: Box::new(report),
            },
        })?;
        self.tracker.accept(&bytes, completed, None)?;
        Ok(Some(bytes))
    }
    fn encode(&self, record: &Record) -> Result<Vec<u8>, String> {
        crate::stream::encode_verification(
            &self.tracker.binding.identity,
            record,
            DEFAULT_FRAME_LIMIT,
        )
    }
    pub fn start_material(
        &mut self,
        after_operation: Option<&str>,
        completed: u64,
    ) -> Result<Option<Vec<u8>>, String> {
        let Some(i) = self
            .tracker
            .binding
            .config
            .material
            .iter()
            .enumerate()
            .find_map(|(i, c)| {
                (c.after_operation.as_deref() == after_operation && !self.tracker.done.contains(&i))
                    .then_some(i)
            })
        else {
            return Ok(None);
        };
        let c = &self.tracker.binding.config.material[i];
        let mut progress = self.tracker.progress.clone();
        progress.records += 1;
        let bytes = self.encode(&Record {
            completed,
            progress,
            check: Check::MaterialStarted {
                after_operation: c.after_operation.clone(),
                target_id: c.target.id().to_owned(),
                target_sha256: self.targets[i].digest().into(),
            },
        })?;
        self.tracker.accept(&bytes, completed, None)?;
        Ok(Some(bytes))
    }
    pub fn material(
        &mut self,
        stock: &crate::stock::Stock,
        completed: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<u8>, String> {
        let (i, cursor) = self.tracker.pending.ok_or("no material check active")?;
        if cursor != completed {
            return Err("stock advanced during material check".into());
        }
        if matches!(self.targets[i], material::PreparedMaterial::Surface(_)) {
            let certified = self.certified(true, cancel)?;
            if let Some(proof) = &mut self.proofs[i] {
                proof.certify(certified);
            }
        }
        let b = &self.tracker.binding;
        let context = material::Context {
            stock: b.stock.clone(),
            generation: completed,
            fraction: 0.,
            run: Some(material::RunBinding {
                run: b.run.clone(),
                manifest_sha256: b.manifest_sha256.clone(),
            }),
        };
        let (report, mut sweep_proof) = match (&self.targets[i], &self.proofs[i]) {
            (material::PreparedMaterial::Surface(t), Some(proof)) => {
                let (report, proof) = t.check_proven(stock, &context, proof, cancel)?;
                (report, Some(proof))
            }
            (material::PreparedMaterial::Prismatic(t), Some(proof)) => {
                let (report, proof) = t.check_proven(stock, &context, proof, cancel)?;
                (report, Some(proof))
            }
            (target, _) => (target.check(stock, &context, cancel)?, None),
        };
        if !report.complete
            && let Some(proof) = &mut sweep_proof
        {
            proof.decided_cells = 0;
        }
        let mut progress = self.tracker.progress.clone();
        progress.records += 1;
        progress.material_reports += 1;
        let bytes = self.encode(&Record {
            completed,
            progress,
            check: Check::Material {
                after_operation: b.config.material[i].after_operation.clone(),
                report: Box::new(report),
                sweep_proof: sweep_proof.map(Box::new),
            },
        })?;
        self.tracker.accept(&bytes, completed, None)?;
        Ok(bytes)
    }
}

const TURNING: &str = "a move whose tool axis turns is checked on tri-dexel stock only";

#[cfg(test)]
mod check_decoding_tests {
    use super::Check;

    #[test]
    fn check_records_decode_in_any_key_order_and_refuse_bad_fields() {
        let first = r#"{"kind":"material_started","after_operation":null,"target_id":"t","target_sha256":"ab"}"#;
        let sorted = r#"{"after_operation":null,"kind":"material_started","target_id":"t","target_sha256":"ab"}"#;
        for text in [first, sorted] {
            match serde_json::from_str::<Check>(text).unwrap() {
                Check::MaterialStarted {
                    after_operation,
                    target_id,
                    target_sha256,
                } => {
                    assert_eq!(
                        (after_operation, target_id.as_str(), target_sha256.as_str()),
                        (None, "t", "ab")
                    );
                }
                other => panic!("{other:?}"),
            }
        }
        let motion: Check = serde_json::from_str(r#"{"kind":"motion","report":null}"#).unwrap();
        assert!(matches!(
            motion,
            Check::Motion {
                report: None,
                stock_contact: None
            }
        ));
        for bad in [
            r#"{"kind":"motion","report":null,"report":null}"#,
            r#"{"kind":"motion","report":null,"extra":1}"#,
            r#"{"kind":"material_started","target_id":"t"}"#,
            r#"{"kind":"nonsense"}"#,
            r#"{"report":null}"#,
        ] {
            assert!(serde_json::from_str::<Check>(bad).is_err(), "{bad}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(cursor: u64, depth_mm: Option<f64>) -> PartMove {
        PartMove {
            cursor,
            motion: cursor,
            operation: "finish".into(),
            tool: "ball".into(),
            fraction: 0.5,
            depth_mm,
            point_mm: depth_mm.map(|_| [1., 2., 3.]),
            reason: "it cuts".into(),
        }
    }

    #[test]
    fn a_gouge_is_listed_however_many_moves_are_unproven_before_it() {
        let mut moves = PartMoves::default();
        let most = PART_FINDINGS as u64;
        for cursor in 1..=most + 5 {
            moves.list(found(cursor, None));
        }
        moves.list(found(most + 6, Some(0.1)));
        moves.list(found(most + 7, None));
        moves.list(found(most + 8, Some(0.2)));
        assert_eq!(moves.findings.len(), PART_FINDINGS);
        assert!(moves.findings.is_sorted_by_key(|f| f.cursor));
        let gouges = |moves: &PartMoves| -> Vec<u64> {
            let deep = moves.findings.iter().filter(|f| f.depth_mm.is_some());
            deep.map(|f| f.cursor).collect()
        };
        assert_eq!(gouges(&moves), [most + 6, most + 8]);
        // Nothing but gouges: the first of them stay.
        for cursor in most + 9..3 * most {
            moves.list(found(cursor, Some(0.3)));
        }
        assert_eq!(moves.findings.len(), PART_FINDINGS);
        assert_eq!(gouges(&moves)[..2], [most + 6, most + 8]);
        assert_eq!(gouges(&moves).len(), PART_FINDINGS);
    }

    #[test]
    fn a_clear_part_is_known_by_the_tighter_of_two_proofs() {
        let mut check = SolidCheck {
            id: "wheel".into(),
            revision: "1".into(),
            surface: crate::surface::SurfaceMesh {
                version: 1,
                units: "mm".into(),
                triangles: vec![].into(),
                surface_error_mm: 0.005,
                source: serde_json::Value::Null,
            },
            tolerance_mm: 0.8,
            gouge_tolerance_mm: 0.02,
            clearance_mm: 0.,
            max_tests: 1,
            compare: true,
            history_proven: true,
        };
        let within = crate::dexel::SolidExcess {
            assessment: SolidAssessment::WithinTolerance,
            volume_mm3: [0., 1.],
            possible_cells: 0,
            possible_cell_mm: None,
            witness_mm: None,
            witness_depth_mm: None,
        };
        let solid = SolidReport {
            tolerance_mm: 0.8,
            surface_error_mm: 0.005,
            residual: within.clone(),
            gouge: within,
            undecided_rays: 0,
        };
        let mut moves = PartMoves {
            proven: 9,
            ..PartMoves::default()
        };
        let said = |check: &SolidCheck, moves: &PartMoves| {
            let (status, detail) = part_status(check, moves, Some(&solid), &[]);
            assert_eq!(status, verification::Status::Clear);
            detail
        };
        let (by_moves, by_stock) = ("deeper than 0.02 mm", "by more than 0.8 mm");
        assert!(said(&check, &moves).ends_with(by_moves));
        // The stock is the tighter: a coarse allowance for the moves.
        check.gouge_tolerance_mm = 0.9;
        assert!(said(&check, &moves).ends_with(by_stock));
        // The moves do not show it: one is not proven, or those of the
        // setups before are not.
        check.gouge_tolerance_mm = 0.02;
        moves.unproven = 1;
        assert!(said(&check, &moves).ends_with(by_stock));
        moves.unproven = 0;
        check.history_proven = false;
        assert!(said(&check, &moves).ends_with(by_stock));
    }
}
