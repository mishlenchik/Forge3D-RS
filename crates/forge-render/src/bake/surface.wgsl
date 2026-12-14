// Stage A: oriented cosine hemisphere tests on a normalized triangle BVH,
// plus signed angle-weighted one-ring bending at each actual mesh vertex.
struct Pair { a:vec4f, b:vec4f }
struct Node { a:vec4f, b:vec4f, c:vec4f }
struct Params { color:vec4f, material:vec4f, controls:vec4f }
@group(0) @binding(0) var<storage,read> sites:array<Node>;
@group(0) @binding(1) var<storage,read> rings:array<Pair>;
@group(0) @binding(2) var<storage,read> tree:array<Node>;
@group(0) @binding(3) var<storage,read_write> lighting:array<vec2f>;
@group(0) @binding(4) var<uniform> cfg:Params;

fn bending(first:u32,count:u32)->f32{
    var normal=vec3f(0.);
    var edges=vec3f(0.);
    var total=0.;
    for(var i=first; i<first+count; i++){
        let ring=rings[i];
        let l=ring.a.xyz;
        let r=ring.b.xyz;
        let z=cross(l,r);
        let s=length(z);
        let angle=atan2(s,dot(l,r));
        normal+=z*(angle/max(s,1e-10));
        edges+=(l+r)*angle;
        total+=2.*angle;
    }
    let k=-dot(normal,edges)/max(length(normal)*total,1e-10);
    return k/(0.115+abs(k));
}

fn ray_access(p:vec3f,d:vec3f,far:f32,source:f32,eps:f32)->f32 {
    let inv=select(vec3f(1e20),1./d,abs(d)>vec3f(1e-12));
    var i=0u;
    var nearest=far;
    var exits=false;
    // Positive link = branch. A leaf stores its stable negative face id,
    // Möller–Trumbore edges and orientation (zero for two-sided sheets).
    while i<arrayLength(&tree) {
        let node=tree[i];
        i++;
        if node.a.w>0. {
            let t0=(node.a.xyz-p)*inv;
            let t1=(node.b.xyz-p)*inv;
            let lo=min(t0,t1);
            let hi=max(t0,t1);
            let enter=max(max(lo.x,lo.y),max(lo.z,0.));
            let leave=min(min(hi.x,hi.y),min(hi.z,nearest+eps));
            if enter>leave {i=u32(node.a.w);}
        } else if node.a.w!=source {
            let s=p-node.a.xyz;
            let h=cross(d,node.c.xyz);
            let det=dot(node.b.xyz,h);
            let q=cross(s,node.b.xyz);
            let invdet=select(0.,1./det,abs(det)>1e-13);
            let u=dot(s,h)*invdet;
            let v=dot(d,q)*invdet;
            let t=dot(node.c.xyz,q)*invdet;
            let back=det*node.b.w<0.;
            if u>=0. && v>=0. && u+v<=1. && t>eps && t<far {
                // Closed shell exits indicate an internal origin (mating
                // caps, intersecting sockets). Prefer an exit on a tie;
                // it must not count as an external shadow.
                if t<nearest-eps || (abs(t-nearest)<=eps && back) {
                    nearest=t;
                    exits=back;
                }
            }
        }
    }
    return select(smoothstep(0.,far,nearest),1.,exits);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3u){
    if id.x>=arrayLength(&sites){return;}
    let sample=sites[id.x];
    let gn=normalize(sample.c.xyz);
    let n=select(-sample.b.xyz,sample.b.xyz,dot(gn,sample.b.xyz)>=0.);
    let p=sample.a.xyz+sample.c.xyz;
    let eps=max(2e-7,0.08*length(sample.c.xyz));
    let count=u32(cfg.controls.x);
    let curvature=bending(u32(sample.a.w),u32(sample.b.w));
    let axis=select(vec3f(0.,1.,0.),vec3f(0.,0.,1.),abs(n.y)>0.94);
    let t=normalize(cross(axis,n));
    let b=cross(n,t);
    // Stable position-keyed azimuth rotation breaks repeated directional
    // bands without introducing random seams between duplicated UV sites.
    let key=bitcast<vec3u>(vec3i(round(sample.a.xyz*65536.)));
    var h=(key.x*1973u)^(key.y*9277u)^(key.z*26699u);
    h=(h^(h>>16u))*0x7feb352du;
    let rotation=6.2831853*f32(h>>8u)/16777216.;
    var access=0.;
    // Cosine disk sequence. Fold the shading hemisphere back above the
    // actual surface at smoothed creases, keeping all requested samples.
    for(var i=0u;i<count;i++){
        let r2=(f32(i)+0.5)/f32(count);
        let phi=(f32(i)+0.5)*2.39996323+rotation;
        let d=n*sqrt(1.-r2)+sqrt(r2)*(t*cos(phi)+b*sin(phi));
        let dir=d-2.*min(dot(d,gn),0.)*gn;
        access+=ray_access(p,dir,cfg.controls.y,sample.c.w,eps);
    }
    lighting[id.x]=vec2f(select(1.,access/max(f32(count),1.),count>0u),curvature);
}
