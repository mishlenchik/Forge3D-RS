#!/usr/bin/env python3
"""Create the lamp through live MCP tools; no runtime dependencies beyond Python stdlib."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("binary", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--width", type=int, default=1800)
    ap.add_argument("--height", type=int, default=1200)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    def part(id_, shape, position=None, **extra):
        params = {"id": id_, "primitive": shape, **extra}
        if position is not None:
            params.setdefault("transform", {})["translation"] = position
        return "create_part", params

    def cylinder(radius, height, segments=32):
        return dict(type="cylinder", radius=radius, height=height, segments=segments)

    commands = [
        part("plinth", dict(type="box", size=[1.55, .18, 1.02]), [0, .09, 0],
             label="Beveled anodized plinth", material="anodized_metal"),
        ("apply_modifier", {"id": "plinth", "modifier": {"type": "bevel", "width": .045}}),
        part("post", cylinder(.115,.56), [-.39,0,0], label="Brushed steel upright",
             material="brushed_steel", placement=dict(type="place_on_top_of", target="plinth", center=False)),
        part("pivot", dict(type="uv_sphere", radius=.15), [-.39,.75,0], label="Lower pivot", material="anodized_metal"),
        part("lower-arm", cylinder(.058,.78,24), [-.235,1.07,0], label="Lower tension arm",
             transform={"rotation":[0,0,-.217,.9762]}, material="brushed_steel"),
        part("elbow", dict(type="uv_sphere", radius=.124), [-.08,1.42,0], label="Upper pivot", material="anodized_metal"),
        part("upper-arm", cylinder(.052,.72,24), [.258,1.52,0], label="Upper tension arm",
             transform={"rotation":[0,0,-.60182,.79864]}, material="brushed_steel"),
        part("shade", dict(type="lathe", profile=[[0,0],[.40,0],[.445,.028],[.452,.055],[.43,.084],
             [.37,.125],[.30,.195],[.235,.27],[.169,.32],[.13,.34],[0,.34]], segments=48),
             [.59,1.30,0], label="Revolved satin ceramic shade",
             material=dict(name="oxide_ceramic", base_color=[.34,.105,.065,1], metallic=.04, roughness=.62)),
        ("checkpoint", {"name": "assembled"}),
        part("shade-cut", cylinder(.371,.107,48), [.59,1.313,0]),
        ("boolean_op", {"left":"shade", "right":"shade-cut", "operation":"difference"}),
        part("neck-collar", cylinder(.105,.122), [.01,.33,0], parent="shade",
             label="Arm mounting collar", material="anodized_metal"),
        part("shade-rim", dict(type="torus",major_radius=.407,minor_radius=.015,segments=48,sides=12),
             [0,.025,0], parent="shade",label="Dark shade rim",material="anodized_metal"),
        part("diffuser", cylinder(.35,.022,40), [0,.047,0],parent="shade",label="Warm diffuser",
             material=dict(name="warm_diffuser",base_color=[.85,.57,.27,1],metallic=0,roughness=.58,emissive=[.75,.31,.09])),
        ("inspect_scene", {}),
        ("export_model", {"path":"studio-lamp.glb"}),
        ("render_preview", {"path":"studio-lamp.png","width":args.width,"height":args.height}),
    ]
    # Dimensions are authored above in a convenient proportion grid. Convert
    # every metric field to metres before transmission; counts are unchanged.
    unit = .36
    for _, cmd in commands:
        shp = cmd.get("primitive", {})
        for k in ("radius", "height", "major_radius", "minor_radius", "top_radius"):
            if k in shp:
                shp[k] *= unit
        if "size" in shp:
            shp["size"] = [x * unit for x in shp["size"]]
        if "profile" in shp:
            shp["profile"] = [[x * unit for x in pair] for pair in shp["profile"]]
        transform = cmd.get("transform", {})
        if "translation" in transform:
            transform["translation"] = [x * unit for x in transform["translation"]]
        modifier = cmd.get("modifier", {})
        if "width" in modifier:
            modifier["width"] *= unit

    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as stderr:
        with subprocess.Popen([str(args.binary.resolve()), "mcp", str(args.output.resolve()), "Pivot 63 | articulated studio lamp"], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, stderr=stderr, text=True, encoding="utf-8") as proc:
            def send(method, params, ident=None):
                req = dict(jsonrpc="2.0",method=method,params=params)
                if ident is not None:
                    req["id"] = ident
                proc.stdin.write(json.dumps(req)+"\n")
                proc.stdin.flush()
                if ident is None:
                    return None
                line = proc.stdout.readline()
                if not line:
                    stderr.seek(0)
                    raise RuntimeError("MCP closed: " + stderr.read())
                reply = json.loads(line)
                if "error" in reply:
                    raise RuntimeError(reply["error"])
                return reply["result"]

            send("initialize", {"protocolVersion":"2025-11-25","capabilities":{},
                               "clientInfo":{"name":"forge3d-smoke","version":"1.0"}}, 1)
            send("notifications/initialized", {})
            listed=send("tools/list", {}, 2)
            assert {name for name,_ in commands} <= {t["name"] for t in listed["tools"]}
            try:
                for ident, (name, data) in enumerate(commands, 3):
                    response=send("tools/call", {"name":name, "arguments":data}, ident)
                    if response.get("isError"):
                        raise RuntimeError(response["structuredContent"])
                    t=response["structuredContent"]["telemetry"]
                    print(f'{name}: {t["triangle_count"]} triangles; watertight={t["watertight"]}', flush=True)
                assert t["watertight"], "output contains a non-watertight mesh"
            finally:
                proc.stdin.close()


if __name__ == "__main__":
    main()
