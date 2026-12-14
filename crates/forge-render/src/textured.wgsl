// Textured GLB presentation. Linear lighting, sRGB albedo texture decoding,
// glTF +V tangent frame. Vertex clip coordinates are CPU-fitted, not pixels.
struct Vertex {
    @location(0) clip:vec4f,
    @location(1) key:vec4f,
    @location(2) world:vec4f,
    @location(3) normal:vec4f,
    @location(4) tangent:vec4f,
    @location(5) uv:vec4f,
    @location(6) base:vec4f,
    @location(7) emission:vec4f,
}
struct Varying {
    @builtin(position) clip:vec4f,
    @location(0) key:vec4f,
    @location(1) world:vec4f,
    @location(2) normal:vec4f,
    @location(3) tangent:vec4f,
    @location(4) uv:vec2f,
    @location(5) base:vec3f,
    @location(6) emission:vec3f,
}
@vertex fn shadow(v:Vertex)->@builtin(position) vec4f {return v.key;}
@vertex fn geometry(v:Vertex)->Varying {
    return Varying(v.clip,v.key,v.world,v.normal,v.tangent,v.uv.xy,v.base.rgb,v.emission.rgb);
}
@group(0) @binding(0) var linear_sampler:sampler;
@group(0) @binding(1) var base_map:texture_2d<f32>;
@group(0) @binding(2) var orm_map:texture_2d<f32>;
@group(0) @binding(3) var bump_map:texture_2d<f32>;
@group(0) @binding(4) var ao_map:texture_2d<f32>;
@group(0) @binding(5) var key_depth:texture_depth_2d;
@group(0) @binding(6) var depth_compare:sampler_comparison;

fn shadow_visibility(clip:vec4f,cos_light:f32)->f32{
    let uv=0.5+0.5*clip.xy*vec2f(1.,-1.)/clip.w;
    let depth=clip.z/clip.w;
    let px=1./f32(textureDimensions(key_depth).x);
    let bias=(0.9+1.4*(1.-cos_light))*px;
    var vis=0.;
    for(var j=-1;j<=1;j++){
        for(var i=-1;i<=1;i++){
            vis+=textureSampleCompareLevel(key_depth,depth_compare,
                uv+vec2f(f32(i),f32(j))*px,depth-bias);
        }
    }
    return 0.075+0.925*vis/9.;
}
fn pow5(x:f32)->f32{return x*x*x*x*x;}
// Same analytic AgX grade as the untextured studio.
fn display(linear:vec3f)->vec3f {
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
    let film=clamp(mix(vec3f(gray),out,1.10),vec3f(0.0),vec3f(1.0));
    return select(1.055*pow(film,vec3f(1.0/2.4))-0.055,12.92*film,film<=vec3f(0.0031308));
}

@fragment fn shade(f:Varying)->@location(0) vec4f {
    let base=textureSample(base_map,linear_sampler,f.uv).rgb*f.base;
    let mr=textureSample(orm_map,linear_sampler,f.uv).gb;
    let ts=2.*textureSample(bump_map,linear_sampler,f.uv).xyz-1.;
    let ao=textureSample(ao_map,linear_sampler,f.uv).r;
    let r=clamp(mr.x*f.world.w,0.095,1.);
    let metal=clamp(mr.y*f.normal.w,0.,1.);
    let gn=normalize(f.normal.xyz);
    let t=normalize(f.tangent.xyz-gn*dot(f.tangent.xyz,gn));
    let b=cross(gn,t)*sign(f.tangent.w);
    let n=normalize(t*ts.x+b*ts.y+gn*ts.z);
    let p=f.world.xyz;
    let v=normalize(normalize(vec3f(-0.26,0.16,1.0))-p*0.16);
    let nv=clamp(dot(n,v),0.001,1.);
    let f0=mix(vec3f(0.04),base,metal);
    let k=(r+1.)*(r+1.)*0.125;
    let rough4=r*r*r*r;
    var lit=vec3f(0.);
    var lights=array<vec3f,3>(vec3f(-1.1,1.8,1.35),vec3f(1.92,0.44,1.0),vec3f(0.48,1.26,-1.8));
    var intensity=array<vec3f,3>(vec3f(31.,26.7,23.2),vec3f(7.4,9.6,13.8),vec3f(28.,32.,36.));
    let key=shadow_visibility(f.key,clamp(dot(gn,normalize(lights[0]-p)),0.,1.));
    for(var i=0u;i<3u;i++){
        let delta=lights[i]-p;
        let l=normalize(delta);
        let nl=max(dot(n,l),0.);
        let h=normalize(l+v);
        let nh=clamp(dot(n,h),0.,1.);
        let vh=clamp(dot(v,h),0.,1.);
        let fresnel=f0+(1.-f0)*pow5(1.-vh);
        let denom=nh*nh*(rough4-1.)+1.;
        let d=rough4/max(3.14159265*denom*denom,1e-7);
        let g=0.25/((nv*(1.-k)+k)*(nl*(1.-k)+k));
        let diffuse=(1.-fresnel)*(1.-metal)*base/3.14159265;
        let visibility=select(1.,key,i==0u);
        lit+=(diffuse+fresnel*d*g)*(nl*visibility)*intensity[i]/dot(delta,delta);
    }
    // Diffuse and specular environment terms use the baked visibility.
    // The direct key is shadowed separately in this pose.
    let refl=2.*nv*n-v;
    let fres=f0+(1.-f0)*pow5(1.-nv);
    let strip=max(1.-abs(refl.x+0.47)/(0.115+r*0.59),0.);
    let top=clamp(0.5+0.5*refl.y,0.,1.);
    let env=vec3f(0.81,0.9,1.)*(0.052+top*top*0.77+strip*strip*(1.-r)*2.65);
    let indirect=base*(1.-metal)*(0.095+0.08*n.y)+env*fres;
    let color=lit+ao*indirect+f.emission;
    return vec4f(display(max(color,vec3f(0.))*1.27),1.);
}
