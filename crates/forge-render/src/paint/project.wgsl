// Projection is evaluated in object/world space, never in UV island coordinates.
// Header: brush params, RGBA, end RGBA, mode params, seed. Then 2 vec4s per
// stroke knot followed by 5 vec4s per covered candidate (sampled UV G-buffer).
@group(0) @binding(0) var<storage,read> data:array<vec4f>;
@group(0) @binding(1) var<storage,read_write> result:array<u32>;
fn hash(p:vec3f,seed:u32)->f32 {
 let v=bitcast<vec3u>(vec3i(floor(p)));
 var h=v.x*1973u^v.y*9277u^v.z*26699u^seed;
 h=(h^(h>>16u))*0x7feb352du;
 h=(h^(h>>15u))*0x846ca68bu;
 return f32(h&65535u)/32767.5-1.;
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3u) {
 if id.x>=arrayLength(&result){return;}
 let params=data[0]; let brush=data[1]; let end=data[2]; let mode=data[3];
 let count=u32(mode.w); let seed=u32(data[4].x);
 let j=5u+2u*count+5u*id.x;
 let point=data[j]; let normal=data[j+1u]; let old=data[j+2u];
 var dist=1.; var fraction=0.; var weight=0.; var fiber=0.;
 for(var k=0u;k<max(count-1u,1u);k++){
  let a=data[5u+2u*k]; let b=data[5u+2u*min(k+1u,count-1u)];
  let ab=b.xyz-a.xyz; let u=clamp(dot(point.xyz-a.xyz,ab)/max(dot(ab,ab),1e-15),0.,1.);
  let n=mix(data[6u+2u*k],data[6u+2u*min(k+1u,count-1u)],u).xyz;
  if dot(n,normal.xyz)< -0.001 { continue; }
  let d=(point.xyz-mix(a.xyz,b.xyz,u))/params.x;
  let pressure=mix(a.w,b.w,u);
  let r=length(d)/max(0.01,sqrt(pressure));
  if r<dist {
   dist=r; weight=pressure; fraction=(f32(k)+u)/f32(max(count-1u,1u));
   let crossdir=cross(ab,normal.xyz);
   fiber=dot(d,crossdir)/max(length(crossdir),1e-8);
  }
 }
 if dist>=1. || weight<=0. {result[id.x]=0u;return;}
 let grain=hash(point.xyz/params.x*35.,seed);
 let coarse=hash(point.xyz/params.x*6.,seed);
 var ink=brush;
 var alpha=(1.-smoothstep(min(params.z,0.999),1.,dist))*weight*params.y;
 if mode.x==0. {
  // Carry filaments along the stroke: signed transverse position in metres.
  // Both sides of a UV seam use the same world-space phase.
  let shift=f32(seed%16381u)*0.036;
  let phase=6.2831853*fiber*params.x/clamp(0.0017+params.x*0.083,0.0017,0.0033)+shift;
  let a=phase+0.43*sin(fraction*6.7+shift);
  let b=phase*0.61-0.53*cos(fraction*5.3+shift);
  let c=phase*1.29+0.24*sin(fraction*9.6+shift);
  let strand=0.58*sin(a)+0.27*sin(b)+0.15*sin(c);
  alpha*=clamp(0.14+mode.y+strand*0.68+grain*0.06,0.03,1.);
  ink=vec4f(ink.xyz*(1.+0.51*strand),ink.w);
 }else if mode.x==1. || mode.x==2. {
  ink=vec4f(mix(data[j+3u].rgb,data[j+4u].rgb,mode.y),ink.w);
 }else if mode.x==3. {
  let edge=clamp(point.w*mode.z,0.,1.);
  let cavity=clamp((max(-point.w,0.)+1.-normal.w)*mode.y,0.,1.);
  alpha*=max(edge,cavity);
  ink=vec4f(mix(ink.rgb*0.07,ink.rgb,edge/max(edge+cavity,0.00001)),ink.w);
 }else{ink=mix(brush,end,fraction);}
 let tooth=select(grain*0.46+coarse*0.55,grain*0.11+coarse*0.27,mode.x==0.);
 let pigment=ink.rgb*(1.+params.w*tooth);
 alpha=clamp(alpha*ink.w*data[j+3u].w,0.,1.);
 let a=alpha+old.w*(1.-alpha);
 let c=(pigment*alpha+old.rgb*old.w*(1.-alpha))/max(a,1e-8);
 let srgb=select(1.055*pow(max(c,vec3f(0.)),vec3f(1./2.4))-0.055,12.92*c,c<=vec3f(0.0031308));
 result[id.x]=pack4x8unorm(vec4f(srgb,a));
}

