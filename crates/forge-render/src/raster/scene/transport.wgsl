// Screen-space / voxel transport. See transport.rs for the Rust reference.
// All buffers have 16-byte vector alignment and bounded frame dimensions.
struct Frame {
    size: vec4f,          // width, height, voxel side
    offset: vec4f,        // + perspective
    right: vec4f,         // + scale
    up: vec4f,            // + center.x
    eye: vec4f,           // + center.y
    data: array<vec4f>,   // cells (4 vectors each) then voxel RGBA
}
struct Cell {
    pos: vec4f,           // + projected size of one cell
    normal: vec4f,        // + roughness
    radiance: vec4f,
    key: vec4f,           // + contact weight
}
struct Transport {
    diffuse: vec4f,       // + contact attenuation
    reflection: vec4f,    // + confidence
}
@group(0) @binding(0) var<storage, read> frame: Frame;
@group(0) @binding(1) var<storage, read_write> output: array<Transport>;

fn get_cell(i: u32) -> Cell {
    let k = i*4u;
    return Cell(frame.data[k], frame.data[k+1u], frame.data[k+2u], frame.data[k+3u]);
}
fn screen_bounce(center: Cell, index: u32) -> vec3f {
    var offsets = array<vec2i,12>(
        vec2i(-2,0),vec2i(2,0),vec2i(0,-2),vec2i(0,2),
        vec2i(-4,-4),vec2i(4,-4),vec2i(-4,4),vec2i(4,4),
        vec2i(-9,3),vec2i(3,9),vec2i(9,-3),vec2i(-3,-9));
    let w = u32(frame.size.x);
    let xy = vec2i(vec2u(index % w, index / w));
    var bounce = vec3f(0.);
    for(var k=0; k<12; k++) {
        let offset = offsets[k];
        let p = xy + offset;
        if any(p<vec2i(0)) || any(p>=vec2i(frame.size.xy)) {continue;}
        let neighbor = get_cell(u32(p.y)*w + u32(p.x));
        let delta = neighbor.pos.xyz - center.pos.xyz;
        let d2 = max(dot(delta,delta),1e-10);
        let cosine = max(dot(center.normal.xyz,delta),0.) * max(-dot(neighbor.normal.xyz,delta),0.) / d2;
        let area = center.pos.w * center.pos.w * dot(vec2f(offset),vec2f(offset));
        bounce += neighbor.radiance.xyz * (cosine * area / (d2+area));
    }
    return bounce * (1./12.);
}
fn screen_ray(c: Cell, dir: vec3f, contact: bool) -> vec4f {
    let radius = c.pos.w;
    let origin = c.pos.xyz + c.normal.xyz * (radius * 0.70);
    let steps = select(22,7,contact);
    let limit = select(0.9,0.075,contact);
    for(var j=1; j<=steps; j++) {
        let t=f32(j);
        let dist = radius * (0.85*t + 0.18*t*t);
        if dist>limit {break;}
        let p = origin + dir*dist;
        let v = p - frame.offset.xyz;
        let w = 1. - dot(frame.eye.xyz,v) * frame.offset.w;
        if w<=0.0001 {break;}
        let xy = floor(vec2f(frame.up.w, frame.eye.w)
            + vec2f(dot(frame.right.xyz,v),-dot(frame.up.xyz,v)) * (frame.right.w/w));
        if any(xy<vec2f(0.)) || any(xy>=frame.size.xy) {break;}
        let hit = get_cell(u32(xy.y)*u32(frame.size.x) + u32(xy.x));
        let gap = dot(hit.pos.xyz-p,frame.eye.xyz);
        if gap<0. || gap>radius*(1.45+t*0.36) {continue;}
        if dot(c.normal.xyz,hit.pos.xyz-c.pos.xyz)<radius*0.35 || dot(hit.normal.xyz,dir)>=-0.02 {continue;}
        return vec4f(hit.radiance.xyz,1.-dist/limit);
    }
    return vec4f(0.);
}
fn trace_volume(origin: vec3f, dir: vec3f) -> vec4f {
    let base = u32(frame.size.x*frame.size.y)*4u;
    let side = frame.size.z;
    let dim = u32(side);
    var light = vec3f(0.);
    var transmittance = 1.;
    for(var j=0; j<18; j++) {
        let dist = (f32(j)+1.5)/side;
        let p = (origin + dir*dist + vec3f(0.5))*side;
        if any(p<vec3f(0.)) || any(p>=vec3f(side)) {break;}
        let xyz = vec3u(p);
        let cell = frame.data[base + xyz.x + dim*(xyz.y + dim*xyz.z)];
        let weight = cell.w * transmittance;
        light += cell.xyz * weight;
        transmittance -= weight;
        if transmittance<0.01 {break;}
    }
    return vec4f(light,1.-transmittance);
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let index = id.x;
    if index>=arrayLength(&output) {return;}
    let c = get_cell(index);
    let n = c.normal.xyz;
    if all(n==vec3f(0.)) {
        output[index] = Transport(vec4f(0.),vec4f(0.));
        return;
    }
    let reference = select(vec3f(1.,0.,0.),vec3f(0.,1.,0.),abs(n.y)<0.95);
    let tangent = normalize(cross(n,reference));
    let bitangent = cross(n,tangent);
    let origin = c.pos.xyz + n * (0.35 / frame.size.z);
    var bounce = trace_volume(origin,n).xyz;
    var axes = array<vec3f,4>(tangent,-tangent,bitangent,-bitangent);
    for(var j=0; j<4; j++) {
        bounce += trace_volume(origin,normalize(n+axes[j]*1.2)).xyz;
    }
    let diffuse = screen_bounce(c,index)*0.62 + bounce*0.036;
    var contact = 0.;
    if c.key.w>0. {
        contact = screen_ray(c,c.key.xyz,true).w*c.key.w;
    }
    var specular = vec4f(0.);
    if c.normal.w<0.7 {
        let v = normalize(frame.eye.xyz - (c.pos.xyz-frame.offset.xyz)*frame.offset.w);
        let reflected = reflect(-v,n);
        specular = screen_ray(c,reflected,false);
        if specular.w==0. {
            let fallback = trace_volume(origin,reflected);
            if fallback.w>0.01 {
                specular = vec4f(fallback.xyz/fallback.w,0.44*fallback.w);
            }
        }
        let weight=1.-c.normal.w/0.7;
        specular.w *= weight*weight;
    }
    output[index] = Transport(vec4f(diffuse,contact),specular);
}
