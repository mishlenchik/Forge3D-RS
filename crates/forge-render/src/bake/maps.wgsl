// Stage B: interpolate the adaptive surface lattice in UV space and bake
// material detail in stable object coordinates. No per-island noise seeds.
struct Face {
    a:vec4f, b:vec4f, c:vec4f, na:vec4f, nb:vec4f, nc:vec4f,
    ta:vec4f, tb:vec4f, tc:vec4f,
    color:vec4f, material:vec4f,
}
struct Params { color:vec4f, material:vec4f, controls:vec4f }
@group(0) @binding(0) var<storage,read> texels:array<vec2u>;
@group(0) @binding(1) var<storage,read> faces:array<Face>;
@group(0) @binding(2) var<storage,read> lighting:array<vec2f>;
@group(0) @binding(3) var<storage,read_write> pixels:array<vec4u>;
@group(0) @binding(4) var<uniform> cfg:Params;

fn site(base:u32,n:u32,i:u32,j:u32)->u32{
    return base + (j*(2u*n+3u-j))/2u + i;
}
fn visibility(base:u32,n:u32,bary:vec3f)->f32{
    let p=bary.yz*f32(n);
    let row=min(u32(p.y),n-1u);
    let col=min(u32(p.x),n-1u-row);
    let q=p-vec2f(f32(col),f32(row));
    let l=lighting[site(base,n,col+1u,row)].x;
    let r=lighting[site(base,n,col,row+1u)].x;
    if q.x+q.y<=1. || row+col+2u>n {
        return lighting[site(base,n,col,row)].x*(1.-q.x-q.y)+l*q.x+r*q.y;
    }
    return lighting[site(base,n,col+1u,row+1u)].x*(q.x+q.y-1.)+l*(1.-q.y)+r*(1.-q.x);
}
fn noise(cell:vec3f)->f32{
    let p=bitcast<vec3u>(vec3i(cell));
    var v=(p.x*1973u)^(p.y*9277u)^(p.z*26699u);
    v=(v^(v>>16u))*0x7feb352du;
    v=(v^(v>>15u))*0x846ca68bu;
    return f32((v^(v>>16u))&65535u)/65535.0-0.5;
}
// C1 trilinear value noise, returning analytical dH/dxyz and the scalar H.
fn relief(p:vec3f)->vec4f{
    let a=floor(p);
    let x=vec3f(1.,0.,0.);
    let y=vec3f(0.,1.,0.);
    let z=vec3f(0.,0.,1.);
    let f=fract(p);
    let u=f*f*(3.-2.*f);
    let du=6.*f*(1.-f);
    let lo=vec4f(noise(a),noise(a+y),noise(a+z),noise(a+y+z));
    let hi=vec4f(noise(a+x),noise(a+x+y),noise(a+x+z),noise(a+x+y+z));
    let dx=hi-lo;
    let yz=mix(lo,hi,u.x);
    let dz=mix(yz.xy,yz.zw,u.z);
    let gx=mix(mix(dx.x,dx.y,u.y),mix(dx.z,dx.w,u.y),u.z);
    let gy=dz.y-dz.x;
    let gz=mix(yz.z-yz.x,yz.w-yz.y,u.y);
    return vec4f(vec3f(gx,gy,gz)*du,mix(dz.x,dz.y,u.y));
}
fn srgb(rgb:vec3f)->vec3f{
    let v=clamp(rgb,vec3f(0.),vec3f(1.));
    return select(1.055*pow(v,vec3f(1./2.4))-0.055,12.92*v,v<=vec3f(0.0031308));
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3u){
    if id.x>=arrayLength(&texels){return;}
    let uv=texels[id.x];
    if uv.x==0u {
        let neutral=pack4x8unorm(vec4f(1.,cfg.material.x,cfg.material.y,1.));
        pixels[id.x]=vec4u(0xff000000u,neutral,0xffff8080u,0xff808080u);
        return;
    }
    let tri=faces[uv.x-1u];
    let q=unpack2x16unorm(uv.y);
    let w=vec3f(1.-q.x-q.y,q);
    let p=tri.a.xyz*w.x+tri.b.xyz*w.y+tri.c.xyz*w.z;
    let n=normalize(tri.na.xyz*w.x+tri.nb.xyz*w.y+tri.nc.xyz*w.z);
    let tangent=tri.ta*w.x+tri.tb*w.y+tri.tc*w.z;
    let t=normalize(tangent.xyz-n*dot(n,tangent.xyz));
    let b=cross(n,t)*sign(tangent.w);
    let base=u32(tri.a.w);
    let k=u32(tri.b.w);
    let ao=clamp(visibility(base,k,w),0.,1.);
    let bend=dot(w,vec3f(lighting[base].y,lighting[base+k].y,lighting[site(base,k,0u,k)].y));
    let erosion=relief(p*17.+vec3f(3.2,6.1,0.8));
    let grit=relief(p*167.);
    let tool=relief(p*vec3f(42.,394.,52.));
    let brush=0.24+0.76*tri.material.w;
    let grad=0.42*erosion.xyz+0.76*grit.xyz+tool.xyz*vec3f(0.08,0.78,0.09)*brush;
    let slope=-tri.material.z*vec2f(dot(grad,t),dot(grad,b));
    let normal=normalize(vec3f(slope,1.));
    let edge=smoothstep(0.10,0.83,bend)*(0.76+0.48*erosion.w);
    let recess=max(-bend,0.);
    let grain=0.12*erosion.w+0.07*grit.w+0.08*tool.w*brush;
    let wear=max(0.,edge)*(0.085+0.15*tri.material.y);
    let color=tri.color.rgb*(1.+grain-0.16*recess)+vec3f(wear);
    let rough=clamp(tri.material.x+grain+0.12*recess-0.15*edge,0.04,1.);
    let metal=clamp(tri.material.y*(1.-0.12*recess+0.055*grit.w)+edge*0.10,0.,1.);
    // glTF multiplies one packed texture by both scalar factors. An
    // unrequested member retains the source material's constant, not 1.
    let orm=vec4f(ao,select(tri.material.x,rough,cfg.controls.z>0.),select(tri.material.y,metal,cfg.controls.w>0.),1.);
    pixels[id.x]=vec4u(
        pack4x8unorm(vec4f(srgb(color),tri.color.a)),
        pack4x8unorm(orm),
        pack4x8unorm(vec4f(0.5+0.5*normal,1.)),
        pack4x8unorm(vec4f(vec3f(0.5+0.5*bend),1.))
    );
}
