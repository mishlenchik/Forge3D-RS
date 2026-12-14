//! AI writer authority. MCP callers cannot select the trusted channel.
//! Only single-revision, explicit-footprint mutations are allowed in live
//! sessions. Never let a legacy rig, batch, or rollback bypass the locks.
use crate::{err, Session};
use forge_core::*;
use serde_json::{json, Value};
use std::sync::Arc;

pub(crate) struct Authority {
    asset: forge_io::LiveAsset,
    journal: Vec<LiveSceneSyncDelta>,
}
const MAX_EDITS: usize = 65_536;
pub(crate) fn permitted(name: &str) -> bool {
    matches!(
        name,
        "inspect_spatial" | "inspect_scene" | "load_toolset" | "apply_live_delta"
    )
}
pub(crate) fn filter_schemas(schemas: &mut Value) {
    let list = schemas.as_array_mut().expect("tool schema list");
    list.retain(|s| s["name"].as_str().is_some_and(permitted));
    for s in list.iter_mut() {
        if s["name"] == "inspect_spatial" {
            s["inputSchema"]["required"] = json!([]);
            s["description"] = json!(
                "Read human overrides and current revision. Optional query also measures geometry."
            );
        }
    }
    list.push(crate::mcp::tool("apply_live_delta",
        "Apply one scoped edit at the inspected base revision. Only ai_core can be sent over MCP. Paint uses half-open layer-0 pixel bounds; pins and masks are authoritative.",
        crate::mcp::schema(json!({"delta":crate::mcp::schema(json!({
            "scene":{"const":1},"base":{"type":"integer","minimum":0},"revision":{"type":"integer","minimum":1},
            "origin":{"const":"ai_core"},"edit":{"type":"object","required":["type"],"properties":{"type":{"enum":["set_part","set_bone","paint"]}}}
        }),&["scene","base","revision","origin","edit"])}),&["delta"])));
}

impl Session {
    pub fn open_live(path: &std::path::Path) -> Result<Self> {
        let asset = forge_io::LiveAsset::open(path)?;
        let mut session = Self::from_scene(asset.scene().clone())?;
        session.live = Some(Authority {
            asset,
            journal: Vec::new(),
        });
        Ok(session)
    }
    pub fn journal(&self) -> &[LiveSceneSyncDelta] {
        self.live.as_ref().map_or(&[], |l| &l.journal)
    }
    pub fn live_status(&self) -> Value {
        let Some(l) = &self.live else {
            return Value::Null;
        };
        json!({"scene":1,"revision":l.asset.state().revision(),"human_overrides":l.asset.state().locks(),
            "bone_count":l.asset.bone_count(),"atlas_layer_0_pixels":l.asset.atlas_size(),
            "parts":l.asset.scene().parts.iter().enumerate().map(|(index,p)|json!({"index":index,"id":p.id,"transform":p.transform})).collect::<Vec<_>>()})
    }
    /// Invoke only on the private viewport pipe, never on an MCP client frame.
    pub fn apply_viewport(&mut self, delta: &LiveSceneSyncDelta) -> Result<()> {
        self.publish(SyncOrigin::StudioViewport, delta)
    }
    pub(crate) fn apply_mcp_delta(&mut self, args: Value) -> Result<Value> {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Request {
            delta: LiveSceneSyncDelta,
        }
        let req: Request = serde_json::from_value(args).map_err(|e| err(e.to_string()))?;
        self.publish(SyncOrigin::AiCore, &req.delta)?;
        Ok(json!({"published":true,"revision":self.revision}))
    }
    fn publish(&mut self, sender: SyncOrigin, d: &LiveSceneSyncDelta) -> Result<()> {
        let a = self.live.as_mut().ok_or_else(|| err("no live viewport"))?;
        if a.journal.len() >= MAX_EDITS {
            return Err(err(
                "live journal exhausted; preserve session and start a new authoring pass",
            ));
        }
        // First check lock/revision policy, then reject no-op traffic. IO
        // applies the same bound origin checks while staging the actual write.
        a.asset.state().clone().apply_from(sender, d)?;
        match d.edit {
            SyncEdit::SetPart { part, transform }
                if a.asset
                    .scene()
                    .parts
                    .get(part.0 as usize)
                    .is_some_and(|p| p.transform.matrix() == transform.matrix()) =>
            {
                return Err(err("unchanged part"))
            }
            SyncEdit::SetBone { bone, pose }
                if a.asset.local_pose(bone)?.matrix() == pose.matrix() =>
            {
                return Err(err("unchanged bone"))
            }
            SyncEdit::Paint {
                layer,
                rect,
                linear_rgba: [r, g, b, alpha],
            } => {
                let atlas = a.asset.atlas().ok_or_else(|| err("no live paint atlas"))?;
                let w = atlas.width as usize;
                if layer.0 != 0
                    || rect.max[0] as usize > w
                    || u32::from(rect.max[1]) > atlas.height
                    || atlas.base_color.len() != w * atlas.height as usize * 4
                {
                    return Err(err("invalid paint footprint"));
                }
                let srgb = |x: f32| {
                    ((if x <= 0.0031308 {
                        12.92 * x
                    } else {
                        1.055 * x.powf(1. / 2.4) - 0.055
                    }) * 255.)
                        .round() as u8
                };
                let rgba = [srgb(r), srgb(g), srgb(b), (alpha * 255.).round() as u8];
                if (rect.min[1]..rect.max[1]).all(|y| {
                    (rect.min[0]..rect.max[0]).all(|x| {
                        let i = (usize::from(y) * w + usize::from(x)) * 4;
                        atlas.base_color[i..i + 4] == rgba
                    })
                }) {
                    return Err(err("unchanged paint"));
                }
            }
            _ => (),
        }
        a.asset.apply(sender, d)?;
        match d.edit {
            SyncEdit::SetPart { part, transform } => {
                Arc::make_mut(&mut self.scene).parts[part.0 as usize].transform = transform
            }
            SyncEdit::Paint { .. } => (),
            _ => self.scene = Arc::new(a.asset.scene().clone()),
        }
        self.pending_edit = None;
        self.revision = d.revision.0;
        a.journal.push(*d);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Session {
        let mut doc = RigDocument::default();
        let mesh = forge_geom::primitive(&forge_geom::Primitive::Box { size: Vec3::ONE }).unwrap();
        let atlas = forge_geom::uv_unwrap(
            &mesh,
            &UvUnwrapParams {
                width: 128,
                height: 128,
                ..Default::default()
            },
        )
        .unwrap();
        doc.skeleton.bones.push(Bone {
            name: "root".into(),
            parent: None,
            bind: Transform::default(),
            limits: None,
        });
        doc.skins.insert(
            "part".into(),
            vec![VertexSkinWeights::rigid(0); mesh.positions.len()],
        );
        doc.scene.name = "live test".into();
        doc.scene.parts.push(Part {
            id: "part".into(),
            label: "part".into(),
            mesh,
            ..Default::default()
        });
        let maps = BakedPbr {
            width: 128,
            height: 128,
            base_color: vec![255; 128 * 128 * 4],
            normal: [128, 128, 255, 255].repeat(128 * 128),
            metallic_roughness: [0, 128, 0, 255].repeat(128 * 128),
            ao: vec![255; 128 * 128 * 4],
            ..Default::default()
        };
        let path = std::env::temp_dir().join(format!(
            "forge-live-agent-{}-{}.glb",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        forge_io::export_baked_rig_glb(
            &atlas,
            &doc,
            &[Material::default()],
            &vec![0; atlas.mesh.triangle_count()],
            &maps,
            &path,
        )
        .unwrap();
        let s = Session::open_live(&path);
        std::fs::remove_file(&path).unwrap();
        s.unwrap()
    }
    fn delta(base: u64, origin: SyncOrigin, edit: SyncEdit) -> LiveSceneSyncDelta {
        LiveSceneSyncDelta {
            scene: LiveSceneId(1),
            base: LiveRevision(base),
            revision: LiveRevision(base + 1),
            origin,
            edit,
        }
    }
    fn call(session: &mut Session, name: &str, args: Value) -> Value {
        let req = json!({"id":42,"jsonrpc":"2.0","method":"tools/call","params":{"name":name,"arguments":args}});
        let mut response = Vec::new();
        crate::mcp::serve(
            std::io::Cursor::new(req.to_string()),
            &mut response,
            session,
            &std::env::current_dir().unwrap(),
        )
        .unwrap();
        serde_json::from_slice::<Value>(&response).unwrap()["result"]["structuredContent"].clone()
    }
    #[test]
    fn viewport_pin_mask_rpc_forgery_interleaving_and_replay() {
        use SyncEdit::*;
        use SyncOrigin::*;
        let mut s = fixture();
        let initial = s.scene().clone();
        let pose = Transform {
            translation: Vec3::X * 0.05,
            ..Default::default()
        };
        let pin = Protect {
            value: HumanOverride::PinnedBonePose(PinnedBonePose {
                lock: LiveLockId(1),
                bone: LiveBoneId(0),
                pose,
            }),
        };
        let mask = Protect {
            value: HumanOverride::ProtectedPaintMask(ProtectedPaintMask {
                lock: LiveLockId(2),
                layer: LiveLayerId(0),
                rect: PaintRect {
                    min: [0, 0],
                    max: [10, 10],
                },
            }),
        };
        let apply = |s: &mut Session, d| call(s, "apply_live_delta", json!({"delta":d}));
        assert_eq!(apply(&mut s, delta(0, StudioViewport, pin))["ok"], false);
        assert_eq!(
            apply(
                &mut s,
                delta(
                    0,
                    AiCore,
                    SetPart {
                        part: LivePartId(0),
                        transform: initial.parts[0].transform
                    }
                )
            )["ok"],
            false
        );
        s.apply_viewport(&delta(0, StudioViewport, pin)).unwrap();
        assert_ne!(s.scene(), &initial);
        s.apply_viewport(&delta(1, StudioViewport, mask)).unwrap();
        let locked = s.scene().clone();
        let live = call(&mut s, "inspect_spatial", json!({}));
        assert_eq!(
            live["result"]["live"]["human_overrides"]
                .as_array()
                .unwrap()
                .len(),
            2
        );
        let paint = |x| Paint {
            layer: LiveLayerId(0),
            rect: PaintRect {
                min: [x, 9],
                max: [12, 12],
            },
            linear_rgba: [0., 1., 0., 1.],
        };
        for d in [
            delta(
                2,
                StudioViewport,
                Unlock {
                    lock: LiveLockId(1),
                },
            ),
            delta(
                2,
                AiCore,
                Unlock {
                    lock: LiveLockId(1),
                },
            ),
            delta(1, AiCore, paint(10)),
            delta(2, AiCore, paint(9)),
            delta(
                2,
                AiCore,
                SetBone {
                    bone: LiveBoneId(0),
                    pose: Transform::default(),
                },
            ),
            delta(
                2,
                AiCore,
                SetPart {
                    part: LivePartId(0),
                    transform: pose,
                },
            ),
            delta(
                2,
                AiCore,
                SetBone {
                    bone: LiveBoneId(99),
                    pose,
                },
            ),
        ] {
            assert_eq!(apply(&mut s, d)["ok"], false)
        }
        for method in [
            "pose_set",
            "paint_stroke_3d",
            "plan_scene_edit",
            "rollback",
            "transform_part",
            "import_asset",
        ] {
            assert_eq!(call(&mut s, method, json!({}))["ok"], false)
        }
        assert_eq!(s.revision(), 2);
        assert_eq!(s.scene(), &locked);
        assert_eq!(apply(&mut s, delta(2, AiCore, paint(10)))["ok"], true);
        assert_eq!(apply(&mut s, delta(3, AiCore, paint(10)))["ok"], false);
        let atlas = s.live.as_ref().unwrap().asset.atlas().unwrap();
        let offset = (9 * 128 + 9) * 4;
        assert_eq!(
            atlas.base_color[offset..offset + 8],
            [255, 255, 255, 255, 0, 255, 0, 255]
        );
        let mut replay = fixture();
        for d in s.journal() {
            replay.publish(d.origin, d).unwrap()
        }
        assert_eq!(replay.live_status(), s.live_status());
        assert_eq!(replay.scene(), s.scene());
        assert_eq!(replay.live.as_ref().unwrap().asset.atlas().unwrap(), atlas);
        s.apply_viewport(&delta(
            3,
            StudioViewport,
            Unlock {
                lock: LiveLockId(1),
            },
        ))
        .unwrap();
        assert_eq!(s.scene(), &initial);
        assert_eq!(
            apply(
                &mut s,
                delta(
                    4,
                    AiCore,
                    SetBone {
                        bone: LiveBoneId(0),
                        pose
                    }
                )
            )["ok"],
            true
        );
        assert_eq!(s.scene(), &locked);
    }
}
