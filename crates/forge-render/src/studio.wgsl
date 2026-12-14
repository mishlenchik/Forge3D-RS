// Deferred GGX studio lighting. Layout matches studio::Packet.
struct Surface {
    position: vec4<f32>, normal: vec4<f32>, eye: vec4<f32>,
    base: vec4<f32>, emission: vec4<f32>, detail: vec4<f32>,
}
@group(0) @binding(0) var<storage,read> surfaces: array<Surface>;
@group(0) @binding(1) var<storage,read_write> colors: array<u32>;

fn noise(p: vec3<f32>) -> f32 {
    let q=bitcast<vec3<u32>>(vec3<i32>(floor(p)));
    var a=(q.x*1973u)^(q.y*9277u)^(q.z*26699u);
    a=(a^(a>>16u))*0x7feb352du;
    a=(a^(a>>15u))*0x846ca68bu;
    return f32((a^(a>>16u))&65535u)/65535.0-0.5;
}
// The exact same AgX grade as studio.rs; matrices here are given by rows.
fn agx(linear:vec3f)->vec3f {
    let inset=vec3f(
        dot(linear,vec3f(0.54481477,0.37378737,0.08139788)),
        dot(linear,vec3f(0.14041695,0.7541376,0.10544549)),
        dot(linear,vec3f(0.08881039,0.17887175,0.73231786)));
    let ev=clamp(log2(max(inset,vec3f(1e-8))/0.18)*1.12,vec3f(-10.0),vec3f(6.5));
    let d=ev*(2.4/16.5);
    let k=select(vec3f(1.6533328),vec3f(2.350438),d<vec3f(0.0));
    let curve=0.4894371+d/pow(1.0+k*pow(abs(d),vec3f(1.5)),vec3f(2.0/3.0));
    let mapped=pow(max(curve,vec3f(0.0)),vec3f(2.4));
    let out=vec3f(dot(mapped,vec3f(1.9648863,-0.8559882,-0.10889895)),
                  dot(mapped,vec3f(-0.29931286,1.326398,-0.02708461)),
                  dot(mapped,vec3f(-0.16435191,-0.23818421,1.4025371)));
    let gray=dot(out,vec3f(0.2126,0.7152,0.0722));
    return clamp(mix(vec3f(gray),out,1.10),vec3f(0.0),vec3f(1.0));
}
fn plane(p:vec3f,w:vec3f)->f32{
    let x=vec3f(1.,0.,0.);
    let y=vec3f(0.,1.,0.);
    return mix(mix(noise(p),noise(p+x),w.x),mix(noise(p+y),noise(p+y+x),w.x),w.y);
}
fn wear(p:vec3f)->f32{
    let t=fract(p);
    let w=t*t*(3.0-2.0*t);
    return mix(plane(p,w),plane(p+vec3f(0.,0.,1.),w),w.z);
}
fn fifth(v: f32) -> f32 {return v*v*v*v*v;}
fn clay(n:vec3f,c:f32,ao:f32,p:vec3f)->vec3f{
    let key=max(dot(n,vec3f(-0.52,0.73,0.445))+0.18,0.);
    let fill=max(dot(n,vec3f(0.8,0.2,0.56)),0.);
    let spec=pow(clamp(dot(n,vec3f(-0.304,0.426,0.852)),0.,1.),20.);
    let rim=pow(1.-clamp(n.z,0.,1.),3.)*(0.54+0.46*n.y);
    let relief=clamp(1.+0.95*c,0.22,1.75)*ao*sqrt(ao);
    let mineral=1.+0.045*noise(p*1240.)+0.023*wear(p*38.);
    let diffuse=vec3f(0.53,0.132,0.064)*(0.105+key*1.37+fill*0.185);
    let gloss=vec3f(0.18,0.125,0.094)*spec+vec3f(0.83,0.55,0.39)*rim;
    return agx((diffuse*mineral+gloss)*relief);
}
fn heat(n:vec3f,curvature:f32,ao:f32,thin:f32)->vec3f{
    let c=clamp(curvature*3.8-(1.0-ao)*2.3,-1.,1.);
    let mid=vec3f(0.245,0.287,0.338);
    let sign_color=select(vec3f(1.,0.47,0.014),vec3f(0.014,0.155,0.79),c<0.);
    let angle=0.68+0.32*dot(n,vec3f(-0.42,0.61,0.67));
    let ramp=mix(mid,sign_color,sqrt(abs(c)))*angle;
    return mix(ramp,vec3f(1.,0.019,0.041),clamp(thin,0.,1.));
}
fn weight_ramp(weight:f32)->vec3f{
    var ramp=array<vec3f,5>(
        vec3f(0.054,0.129,0.265), vec3f(0.014,0.245,1.000),
        vec3f(0.424,0.068,0.960), vec3f(0.985,0.025,0.139), vec3f(1.000,0.476,0.017));
    let x=clamp(weight,0.,1.)*4.;
    let i=min(u32(x),3u);
    return mix(ramp[i],ramp[i+1u],x-f32(i));
}
// Skin diagnostic reuses the first two vec4s for the two depth layers:
// normal in camera space, and barycentrically interpolated joint weight.
fn skin(f:vec4f,b:vec4f,background:vec3f)->vec3f{
    var film=background;
    if b.w>=0. {film=mix(film,weight_ramp(b.w),0.12+0.23*(1.-abs(b.z)));}
    let rim=pow(max(1.-abs(f.z),0.),3.);
    let k=dot(f.xyz,vec3f(-0.42,0.735,0.53));
    let light=max(0.52+0.56*k,0.13);
    let front=weight_ramp(f.w)*light+vec3f(0.45,0.6,0.9)*(0.47*rim);
    return mix(film,front,0.61+0.23*f.w+0.14*rim);
}
fn encode(film:vec3f)->u32{
    let srgb=select(1.055*pow(film,vec3f(1.0/2.4))-0.055,12.92*film,film<=vec3f(0.0031308));
    return pack4x8unorm(vec4f(srgb,1.0));
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3<u32>){
    if id.x>=arrayLength(&surfaces) {return;}
    let s=surfaces[id.x];
    if s.detail.z==8.0 {
        let metal=s.normal.w;
        let f0=mix(vec3f(0.04),s.base.rgb,metal);
        let f=f0+(vec3f(1.)-f0)*fifth(1.-s.eye.w);
        let lit=(vec3f(1.)-f)*s.base.rgb*s.position.rgb*(1.-metal)*(1.-s.base.w)
              +f*s.normal.rgb+s.eye.rgb*s.base.w*sqrt(s.base.rgb);
        colors[id.x]=encode(agx((lit*s.detail.x+s.emission.rgb)*s.detail.y));
        return;
    }
    let p=s.position.xyz;
    let geometric=s.normal.xyz;
    let v=s.eye.xyz;
    let c=s.eye.w;
    if s.detail.z==1.0 {colors[id.x]=encode(clay(geometric,c,s.detail.x,p)); return;}
    if s.detail.z==2.0 {colors[id.x]=encode(heat(geometric,c,s.detail.x,s.detail.w)); return;}
    if s.detail.z==3.0 {colors[id.x]=encode(skin(s.position,s.normal,s.base.xyz)); return;}
    let base=s.base.rgb;
    let metal=s.normal.w;
    let coarse=wear(p*21.0);
    let flakes=noise(p*258.0);
    let pores=noise(p*830.0);
    let detail=coarse*0.11+flakes*0.059+pores*0.083+s.detail.y*noise(p*vec3f(49.,910.,57.))*0.174;
    let n=normalize(geometric+vec3f(flakes,pores,coarse)*(0.010+0.012*s.position.w));
    let r=clamp(s.position.w+detail-0.085*c,0.105,0.98);
    let nv=max(dot(n,v),0.001);
    let f0=mix(vec3f(0.04),base,metal);
    let k=(r+1.0)*(r+1.0)*0.125;
    let rough4=r*r*r*r;
    var lit=vec3f(0.0);
    var lights=array<vec3f,3>(vec3f(-1.1,1.8,1.35),vec3f(1.92,0.44,1.0),vec3f(0.48,1.26,-1.8));
    var intensity=array<vec3f,3>(vec3f(31.0,26.7,23.2),vec3f(7.4,9.6,13.8),vec3f(28.0,32.0,36.0));
    for(var i=0u;i<3u;i++) {
        let to=lights[i]-p;
        let l=normalize(to);
        let nl=max(dot(n,l),0.0);
        let h=normalize(l+v);
        let nh=max(dot(n,h),0.0);
        let vh=clamp(dot(v,h),0.0,1.0);
        let f=f0+(1.0-f0)*fifth(1.0-vh);
        let denom=nh*nh*(rough4-1.0)+1.0;
        let d=rough4/max(3.14159265*denom*denom,1e-7);
        let g=0.25/((nv*(1.0-k)+k)*(nl*(1.0-k)+k));
        let diffuse=(1.0-f)*(1.0-metal)*base/3.14159265;
        let visibility=select(1.0,1.-0.92*s.detail.w,i==0u);
        lit+=(diffuse+f*d*g)*(nl*visibility)*intensity[i]/dot(to,to);
    }
    let refl=2.0*nv*n-v;
    let fres=f0+(1.0-f0)*fifth(1.0-nv);
    let strip=max(1.0-abs(refl.x+0.47)/(0.115+r*0.59),0.0);
    let top=clamp(0.5+0.5*refl.y,0.0,1.0);
    let env=vec3f(0.81,0.9,1.0)*(0.052+top*top*0.77+strip*strip*(1.0-r)*2.65);
    lit+=base*(1.0-metal)*(0.095+0.08*n.y)+env*fres;
    let transmitted=max(1.0-s.base.w,s.emission.w);
    let haze=base*(0.34+0.36*top)+env*fres+lit*0.18;
    lit=mix(lit,haze,clamp(transmitted,0.0,1.0));
    lit=lit*(1.0+0.53*max(c,0.0)+0.66*min(c,0.0))*s.detail.x+s.emission.rgb;
    let film=agx(max(lit,vec3f(0.0))*1.27);
    colors[id.x]=encode(film);
}
