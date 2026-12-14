#!/usr/bin/env python3
"""Build/inspect a 58 cm industrial desk lamp via live Forge3D MCP; stdlib only."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile


def commands():
    seq = []
    identity = [0,0,0,1]
    world_rot = {"base": identity}
    socket_assert = []
    def emit(tool, **arguments):
        seq.append((tool, arguments))
    def quatmul(a,b):
        x,y,z,w=a
        X,Y,Z,W=b
        return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]
    def conjugate(q):
        return [-q[0],-q[1],-q[2],q[3]]
    def orient_y(d):
        x,y,z=d
        if y < -0.999999:
            return [1,0,0,0]
        q=[z,0,-x,1+y]
        length=math.sqrt(sum(v*v for v in q))
        return [v/length for v in q]
    def create(id, label, primitive, material, orientation=None, parent=None):
        orientation = identity if orientation is None else orientation
        world_rot[id] = orientation
        local = quatmul(conjugate(world_rot[parent]),orientation) if parent else orientation
        data = dict(id=id, label=label, primitive=primitive, material=material,
                    transform={"rotation":local})
        if parent is not None:
            data["parent"] = parent
        emit("create_part", **data)
    def socket(id, name, position, normal):
        emit("set_socket", id=id, name=name, socket=dict(position=position, normal=normal))
    def attach(child, parent, child_socket="bottom", parent_socket="top", exact=False):
        emit("attach_part", child=child, child_socket=child_socket, parent=parent, parent_socket=parent_socket)
        if exact:
            socket_assert.append((child,child_socket,parent,parent_socket))
    def mod(id, **details):
        emit("add_modifier", id=id, modifier=details)
    def cyl(r, h, n=48):
        return dict(type="cylinder",radius=r,height=h,segments=n)
    def sphere(r):
        return dict(type="uv_sphere",radius=r,segments=36,rings=18)
    def direction(elevation, azimuth):
        # Elevation/azimuth are exact 10-degree vertices of the chosen UV spheres.
        e, a = math.radians(elevation), math.radians(azimuth)
        return [math.sin(e)*math.cos(a),math.cos(e),math.sin(e)*math.sin(a)]
    def invert(d):
        return [-v for v in d]
    def mul(d,s):
        return [v*s for v in d]

    def machine_seat(hub, name, sphere_radius, direction, depth):
        # Cut away the spherical nose with a broad box. Its lower face is
        # perpendicular to the spindle at the desired contact plane.
        socket(hub,name,mul(direction,depth),direction)
        cut=f"{hub}-{name}-cutter"
        side=4*sphere_radius
        create(cut,"Temporary machining tool",dict(type="box",size=[side,side,side]),"matte_powdercoat",orient_y(direction),parent=hub)
        socket(cut,"machining-plane",[0,-side/2,0],[0,-1,0])
        attach(cut,hub,"machining-plane",name)
        emit("boolean_op",left=hub,right=cut,operation="difference")

    lower=direction(30,10)
    upper=direction(70,-30)
    shade_mouth=direction(130,50)
    shade_up=orient_y(invert(shade_mouth))
    knob_out=direction(90,110)
    knob_pose=orient_y(knob_out)
    emit("create_part", id="base",label="Cast powdercoat base",primitive=dict(type="box",size=[.34,.043,.23]),
         transform={"translation":[0,.0215,0]},material="matte_powdercoat")
    mod("base",type="bevel_limited",width=.008,angle_degrees=25)
    mod("base",type="weighted_normals",angle_degrees=40)
    socket("base","rear_mount",[-.085,.0215,0],[0,1,0])

    create("plinth-hub","Brass pedestal seat",cyl(.038,.028),"warm_brass",parent="base")
    attach("plinth-hub","base",parent_socket="rear_mount")
    create("upright","Brushed aluminium riser",cyl(.023,.176),"brushed_steel",parent="plinth-hub")
    attach("upright","plinth-hub")
    create("lower-pivot","Lower brass pivot",sphere(.035),"warm_brass",parent="upright")
    machine_seat("lower-pivot","pedestal-seat",.035,[0,-1,0],.0246)
    machine_seat("lower-pivot","arm-seat",.035,lower,.0302)
    attach("lower-pivot","upright","pedestal-seat","top",exact=True)

    create("lower-arm","Lower tension link",cyl(.014,.205),"anodized_aluminum",orient_y(lower),parent="lower-pivot")
    socket("lower-arm","heel",[0,-.1025,0],[0,-1,0])
    socket("lower-arm","tip",[0,.1025,0],[0,1,0])
    attach("lower-arm","lower-pivot","heel","arm-seat",exact=True)
    create("elbow","Articulated brass elbow",dict(type="uv_sphere",radius=.03,segments=24,rings=12),"warm_brass",parent="lower-arm")
    machine_seat("elbow","base-link",.030,invert(lower),.0249)
    machine_seat("elbow","upper-link",.030,upper,.0264)
    machine_seat("elbow","knob-axis",.030,knob_out,.0179)
    attach("elbow","lower-arm","base-link","tip",exact=True)

    create("upper-arm","Upper tension link",cyl(.0112,.155),"anodized_aluminum",orient_y(upper),parent="elbow")
    socket("upper-arm","heel",[0,-.0775,0],[0,-1,0])
    socket("upper-arm","tip",[0,.0775,0],[0,1,0])
    attach("upper-arm","elbow","heel","upper-link",exact=True)
    create("neck","Brass shade swivel",dict(type="uv_sphere",radius=.023,segments=24,rings=12),"warm_brass",parent="upper-arm")
    machine_seat("neck","arm-join",.023,invert(upper),0.0196)
    machine_seat("neck","shade-axis",.023,shade_mouth,0.0136)
    attach("neck","upper-arm","arm-join","tip",exact=True)

    create("knob","Anodized adjustment knob",cyl(.022,.018),"anodized_aluminum",knob_pose,parent="elbow")
    attach("knob","elbow","bottom","knob-axis",exact=True)
    create("grip-inserts","Radial brass knurl",dict(type="box",size=[.0035,.008,.004]),"warm_brass",knob_pose,parent="knob")
    mod("grip-inserts",type="bevel_limited",width=.00055,angle_degrees=22)
    # Axis Y is the knob's spindle direction; local radius is .019 m.
    mod("grip-inserts",type="array",count=14,axis="y",angle_degrees=360,center=[-.019,0,0])
    socket("grip-inserts","array-back-axis",[-.019,-.004,0],[0,-1,0])
    attach("grip-inserts","knob","array-back-axis","top",exact=True)

    create("shade-cap","Machined brass cap",cyl(.018,.013),"warm_brass",shade_up,parent="neck")
    attach("shade-cap","neck","top","shade-axis",exact=True)
    create("shade","Solidified spun shade",dict(type="lathe_open",
        profile=[[.115,-.105],[.118,-.101],[.119,-.097],[.113,-.092],[.098,-.083],[.087,-.075],
                 [.073,-.059],[.059,-.045],[.049,-.03],[.041,-.017],[.031,-.008],[.024,-.004],
                 [.019,0],[.017,0]],segments=64),"matte_powdercoat",shade_up,parent="shade-cap")
    mod("shade",type="solidify",thickness=.0023,fill_rim=True)
    mod("shade",type="weighted_normals",angle_degrees=50)
    socket("shade","cap-line",[0,0,0],[0,1,0])
    attach("shade","shade-cap","cap-line","bottom",exact=True)
    create("led-stem","Steel bulb mount",cyl(.007,.045),"brushed_steel",shade_up,parent="shade-cap")
    attach("led-stem","shade-cap","top","bottom")
    create("led","Warm LED globe",sphere(.029),"emissive_led",shade_up,parent="led-stem")
    attach("led","led-stem","top","bottom")
    return seq, socket_assert


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("binary",type=Path)
    ap.add_argument("output",type=Path)
    ap.add_argument("--width",type=int,default=1800)
    ap.add_argument("--height",type=int,default=1200)
    ap.add_argument("--write-recipe",type=Path,help="Also write the same commands as declarative JSON.")
    ap.add_argument("--no-render",action="store_true")
    args=ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    seq, socket_assert=commands()
    name="Helix 58 | Industrial articulated lamp"
    if args.write_recipe:
        args.write_recipe.write_text(json.dumps({"name":name,"commands":[dict(op=op,**data) for op,data in seq]},indent=2)+"\n")
    seq.extend([("inspect_scene",{}),("export_model",{"path":"lamp_final.glb"})])
    if not args.no_render:
        seq.append(("render_preview",{"path":"lamp_diagnostic_4view.png","width":args.width,"height":args.height}))
    with tempfile.TemporaryFile(mode="w+t",encoding="utf-8") as stderr:
        with subprocess.Popen([str(args.binary.resolve()),"mcp",str(args.output.resolve()),name],
                              stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,
                              text=True,encoding="utf-8") as proc:
            def send(method,params,ident=None):
                req=dict(jsonrpc="2.0",method=method,params=params)
                if ident is not None:
                    req["id"]=ident
                proc.stdin.write(json.dumps(req)+"\n")
                proc.stdin.flush()
                if ident is None:
                    return None
                line=proc.stdout.readline()
                if not line:
                    stderr.seek(0)
                    raise RuntimeError("MCP closed: "+stderr.read())
                reply=json.loads(line)
                if "error" in reply:
                    raise RuntimeError(reply["error"])
                return reply["result"]

            try:
                send("initialize",{"protocolVersion":"2025-11-25","capabilities":{},
                                   "clientInfo":{"name":"forge3d-acceptance","version":"2.0"}},1)
                send("notifications/initialized",{})
                tools=send("tools/list",{},2)["tools"]
                assert {op for op,_ in seq} <= {t["name"] for t in tools}
                for ident,(op,data) in enumerate(seq,3):
                    response=send("tools/call",{"name":op,"arguments":data},ident)["structuredContent"]
                    if not response["ok"]:
                        raise RuntimeError(f'{op} {data.get("id") or data.get("child")}: {response["error"]}')
                    q=response["qa_diagnostics"]
                    if op=="inspect_scene":
                        parts={p["id"]:p for p in response["result"]["parts"]}
                        errors={}
                        for child,cs,parent,ps in socket_assert:
                            a=parts[child]["world_sockets"][cs]["position"]
                            b=parts[parent]["world_sockets"][ps]["position"]
                            errors[f"{child}.{cs} → {parent}.{ps}"]=math.dist(a,b)
                        assert max(errors.values()) < 1e-6, errors
                        (args.output/"lamp_sockets.json").write_text(json.dumps(errors,indent=2)+"\n")
                    print(f'{op}: {q["triangle_count"]} tris, watertight={q["watertight"]}',flush=True)
                telemetry=response["telemetry"]
                assert telemetry["watertight"] and q["non_manifold_edges"]==0, telemetry
                (args.output/"lamp_qa.json").write_text(json.dumps(q,indent=2)+"\n")
                print(json.dumps(telemetry,indent=2))
            finally:
                proc.stdin.close()


if __name__ == "__main__":
    main()
