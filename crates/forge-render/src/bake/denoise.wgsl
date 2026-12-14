// Chart-aware bilateral resolve, one pass at native resolution.
// A row halo makes this bit-identical on either side of a readback boundary.
struct Face {
    a:vec4f, b:vec4f, c:vec4f, na:vec4f, nb:vec4f, nc:vec4f,
    ta:vec4f, tb:vec4f, tc:vec4f,
    color:vec4f, material:vec4f,
}
struct Params { color:vec4f, material:vec4f, controls:vec4f, tile:vec4f }
@group(0) @binding(0) var<storage,read> texels:array<vec2u>;
@group(0) @binding(1) var<storage,read> faces:array<Face>;
@group(0) @binding(2) var<storage,read> pixels:array<vec4u>;
@group(0) @binding(3) var<storage,read_write> resolved:array<vec4u>;
@group(0) @binding(4) var<uniform> cfg:Params;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3u){
    if id.x>=arrayLength(&texels){return;}
    var value=pixels[id.x];
    let f=texels[id.x].x;
    if f==0u {resolved[id.x]=value;return;}
    let chart=faces[f-1u].c.w;
    let width=i32(cfg.tile.x);
    let r=i32(cfg.tile.y);
    let x=i32(id.x)%width;
    let center=f32(value.y&255u);
    var sum=0.;
    var weights=0.;
    for(var j=-r;j<=r;j++){
        for(var i=-r;i<=r;i++){
            let d2=i*i+j*j;
            let k=i32(id.x)+i+j*width;
            if x+i<0 || x+i>=width || k<0 || u32(k)>=arrayLength(&texels) || d2>r*r {continue;}
            let face=texels[k].x;
            if face==0u {continue;}
            if faces[face-1u].c.w!=chart {continue;}
            let v=f32(pixels[k].y&255u);
            let delta=(v-center)/36.;
            let weight=exp2(-f32(d2)*0.21-delta*delta);
            sum+=v*weight;
            weights+=weight;
        }
    }
    value.y=(value.y&0xffffff00u)|u32(round(sum/max(weights,1.)));
    resolved[id.x]=value;
}
