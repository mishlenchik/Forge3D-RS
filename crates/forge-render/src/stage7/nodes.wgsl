// Header is a 128 x 64 linear HDR latlong map, followed by visible packets.
fn radiance(d:vec3f)->vec3f{
 // Texel centers, periodic longitude and a clamped polar cap. Never ask
 // atan2 to choose an arbitrary longitude for an exactly vertical ray.
 var longitude=0.;
 if max(abs(d.x),abs(d.z))>1e-7 { longitude=atan2(d.z,d.x); }
 let p=vec2f(0.5+longitude/6.2831853,acos(clamp(d.y,-1.,1.))/3.14159265)
       *vec2f(128.,64.)-vec2f(0.5);
 let ij=vec2i(floor(p));
 let f=fract(p);
 let left=u32(ij.x+128)%128u;
 let right=(left+1u)%128u;
 let top=u32(clamp(ij.y,0,63))*128u;
 let bottom=u32(clamp(ij.y+1,0,63))*128u;
 let a=mix(input7.map[top+left].rgb,input7.map[top+right].rgb,f.x);
 let b=mix(input7.map[bottom+left].rgb,input7.map[bottom+right].rgb,f.x);
 return mix(a,b,f.y);
}
fn fbm(p:vec3f,count:u32)->f32{
 var total=0.; var weight=1.; var norm=0.; var v=p;
 for(var i=0u;i<count;i++){total+=wear(v)*weight;norm+=weight;v=clamp(v*2.,vec3f(-1e8),vec3f(1e8)); weight*=0.5;}
 return clamp(0.5+total/norm,0.,1.);
}
fn brick(p:vec3f,normal:vec3f,size:vec2f,mortar:f32,seed:u32)->f32{
 let n=abs(normal);
 var plane=p.xy;
 if n.z<max(n.x,n.y){plane=select(p.xz,p.zy,n.x>=n.y);}
 var q=clamp(plane/size,vec2f(-1e7),vec2f(1e7));
 let row=u32(i32(floor(q.y)));
 q.x+=0.5*f32(row&1u);
 let col=u32(i32(floor(q.x)));
 var grout=1.;
 if mortar>0.{
  let edge=(vec2f(0.5)-abs(fract(q)-0.5))*size;
  grout=smoothstep(0.25,0.75,min(edge.x,edge.y)/mortar);
 }
 var hash=seed^(col*0x9e3779b1u)^(row*0x85ebca77u);
 hash=(hash^(hash>>16u))*0x7feb352du;
 hash=hash^(hash>>15u);
 return grout*(0.72+0.28*f32(hash&65535u)/65535.);
}
fn cell(p:vec3f,j:f32)->f32{
 var best=1.;
 for(var i=0;i<27;i++){
 let q=floor(p)+vec3f(f32(i%3),f32((i/3)%3),f32(i/9))-1.;
 let delta=q+0.5+j*vec3f(noise(q),noise(q+17.),noise(q+71.))-p;
 best=min(best,dot(delta,delta));
 }
 return sqrt(best);
}
// A local wrapped diffuse/backscatter approximation, not a path-traced volume.
// One refracted environment ray, no tracing of a second object intersection.
fn material(src:Surface,tint:vec3f,r:f32,m:f32,scatter:f32,radii:vec3f,trans:f32,ior:f32,strength:f32)->Surface{
 var o=src;
 let n=o.normal.xyz;let v=o.eye.xyz;
 let base=o.base.rgb*tint;
 let key=normalize(vec3f(-1.1,1.8,1.35)-src.position.xyz);
 let wrap=clamp(0.48-dot(n,key)*0.55,0.,1.);
 let sss=scatter*wrap*radii/(radii+vec3f(0.0015));
 let f=pow((ior-1.)/(ior+1.),2.);
 let fresnel=f+(1.-f)*fifth(1.-clamp(dot(n,v),0.,1.));
 let glass=mix(radiance(refract(-v,n,1./ior))*sqrt(base),radiance(reflect(-v,n)),fresnel);
 o.base=vec4f(base*(1.-trans),1.);
 o.normal.w=m;
 o.position.w=clamp(r*src.position.w,0.10,1.);
 o.emission=vec4f(sss*base+strength*(glass*trans+radiance(n)*base*(1.-trans)*0.23),0.);
 return o;
}
