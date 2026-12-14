//! Compact geometry QA intended to guide the next authoring command.
use crate::Telemetry;
use forge_core::{Aabb, Scene, Vec3};
use serde::Serialize;
use serde_json::{json, Value};

#[derive(Debug, Serialize)]
pub struct Measure {
    pub min: Vec3,
    pub max: Vec3,
    pub size: Vec3,
}
#[derive(Debug, Serialize)]
pub struct BoxUnits {
    pub meters: Measure,
    pub centimeters: Measure,
}
#[derive(Debug, Serialize)]
pub struct Fix {
    pub reason: &'static str,
    pub parts: Vec<String>,
    pub suggested_fix_commands: Vec<Value>,
}
#[derive(Debug, Serialize)]
pub struct QaDiagnostics {
    pub bounding_box: Option<BoxUnits>,
    pub triangle_count: usize,
    pub quad_count: usize,
    pub watertight: bool,
    pub non_manifold_edges: usize,
    pub floating_warnings: Vec<Fix>,
    pub clipping_warnings: Vec<Fix>,
    pub topology_warnings: Vec<Fix>,
}
fn measure(b: Aabb, factor: f32) -> Measure {
    Measure {
        min: b.min * factor,
        max: b.max * factor,
        size: b.size() * factor,
    }
}

pub(crate) fn summarize(scene: &Scene, t: &Telemetry) -> QaDiagnostics {
    let parts: Vec<(&str, Aabb)> = scene
        .parts
        .iter()
        .filter_map(|p| {
            Some((
                p.id.as_str(),
                scene.part_world_bounds(&p.id).ok().flatten()?,
            ))
        })
        .collect();
    let bound = |id: &str| parts.iter().find(|(p, _)| *p == id).map(|(_, b)| *b);
    let nearest = |id: &str| {
        let p = bound(id)?.center();
        parts
            .iter()
            .filter(|(other, _)| *other != id && !descends(scene, other, id))
            .min_by(|a, b| {
                (a.1.center() - p)
                    .length_squared()
                    .total_cmp(&(b.1.center() - p).length_squared())
                    .then(a.0.cmp(b.0))
            })
            .map(|(id, _)| *id)
    };
    let floating_warnings = t.floating_candidates.iter().take(24).map(|id| {
        let target = nearest(id);
        let mut ids = vec![id.clone()];
        let mut suggested_fix_commands = Vec::new();
        if let Some(target) = target {
            ids.push(target.to_string());
            suggested_fix_commands.push(json!({"tool":"transform_part","arguments":{"id":id,"placement":{"type":"place_on_top_of","target":target}}}));
        }
        Fix { reason:"isolated part has no detected neighboring contact; if intentional, leave it independent", parts:ids, suggested_fix_commands }
    }).collect();
    let clipping_warnings = t.overlap_warnings.iter().take(24).map(|[a,b]| {
        let (mut moving,mut fixed)=(a,b);
        if descends(scene,b,a) { (moving,fixed)=(b,a); }
        let axis=if let (Some(x),Some(y))=(bound(moving),bound(fixed)) {
            let o = x.max.min(y.max)-x.min.max(y.min);
            let k=(0..3).min_by(|&u,&v|o[u].total_cmp(&o[v])).unwrap_or(1);
            let side=if x.center()[k] >= y.center()[k] {"positive"} else {"negative"};
            (["x","y","z"][k],side)
        } else { ("y","positive") };
        Fix {
            reason:"geometry intersection or containment detected; preserve intentional joints, otherwise move one part",
            parts:vec![a.clone(),b.clone()],
            suggested_fix_commands:vec![json!({"tool":"transform_part","arguments":{"id":moving,"placement":{"type":"flush_with","target":fixed,"axis":axis.0,"side":axis.1,"gap":0.001}}})],
        }
    }).collect();
    let topology_warnings = if !t.watertight && t.triangle_count > 0 {
        scene.parts.iter().filter(|p| !p.mesh.faces.is_empty() && !forge_geom::is_watertight(&p.mesh))
           .take(12).map(|p| Fix {
               reason:"mesh is open or non-manifold; inspect boundary before using Solidify (only for open surface sheets)",
               parts:vec![p.id.clone()],
               suggested_fix_commands:vec![json!({"tool":"add_modifier","arguments":{"id":p.id,"modifier":{"type":"solidify","thickness":0.001}}})],
           }).collect()
    } else {
        Vec::new()
    };
    QaDiagnostics {
        bounding_box: t.bounding_box.map(|b| BoxUnits {
            meters: measure(b, 1.0),
            centimeters: measure(b, 100.0),
        }),
        triangle_count: t.triangle_count,
        quad_count: t.quads,
        watertight: t.watertight,
        non_manifold_edges: t.non_manifold_edges,
        floating_warnings,
        clipping_warnings,
        topology_warnings,
    }
}
fn descends(scene: &Scene, child: &str, parent: &str) -> bool {
    let mut p = Some(child);
    while let Some(cur) = p {
        if cur == parent {
            return true;
        }
        p = scene.part(cur).and_then(|p| p.parent.as_deref());
    }
    false
}
