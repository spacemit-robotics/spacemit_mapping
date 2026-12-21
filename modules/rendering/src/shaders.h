// SPDX-License-Identifier: Apache-2.0
/**
 * @file shaders.h
 * @brief Provide GLSL programs for map rendering, overlays and geometry generation.
 */

#ifndef SHADERS_H
#define SHADERS_H

namespace spacemit_mapping::rendering::detail
{
inline constexpr const char* kGeometryVertex = R"glsl(#version 310 es
precision highp float;
layout(location=0) in vec3 coordinate;
layout(location=1) in vec4 rgba;
uniform mat4 clip;
uniform float diameter;
out lowp vec4 pigment;
void main() { gl_Position=clip*vec4(coordinate,1.0);gl_PointSize=diameter;pigment=rgba; }
)glsl";
inline constexpr const char* kGeometryFragment = R"glsl(#version 310 es
precision mediump float;
in lowp vec4 pigment;
uniform bool round_points;
layout(location=0) out vec4 output_color;
void main() { vec2 d=2.0*gl_PointCoord-1.0;if(round_points && dot(d,d)>1.0) discard;output_color=pigment; }
)glsl";
inline constexpr const char* kCubeVertex = R"glsl(#version 310 es
precision highp float;
layout(location=0) in vec3 corner;
layout(location=1) in vec3 center;
layout(location=2) in vec4 rgba;
uniform mat4 clip;
uniform float voxel;
out highp vec3 world;
out lowp vec4 pigment;
void main() { world=center+voxel*corner;pigment=rgba;gl_Position=clip*vec4(world,1.0); }
)glsl";
inline constexpr const char* kCubeFragment = R"glsl(#version 310 es
precision highp float;
in highp vec3 world;
in lowp vec4 pigment;
uniform vec3 camera;
uniform bool colored;
layout(location=0) out vec4 output_color;
void main() {
    vec3 n=normalize(cross(dFdx(world),dFdy(world)));
    float face=0.42+0.58*abs(dot(n,normalize(vec3(-0.45,0.65,0.60))));
    float falloff=mix(1.0,0.58,smoothstep(0.4,3.0,length(world-camera)));
    output_color=vec4(colored?pigment.rgb:vec3(face*falloff),1.0);
}
)glsl";
inline constexpr const char* kRawVertex = R"glsl(#version 310 es
precision highp float;
precision highp int;
uniform highp sampler2D depth_map;
uniform lowp sampler2D color_map;
uniform ivec2 image_size;
uniform vec4 calibration;
uniform vec2 valid_depth;
uniform mat4 clip;
uniform float diameter;
out lowp vec4 pigment;
void main() {
    ivec2 pixel=ivec2(gl_VertexID%image_size.x,gl_VertexID/image_size.x);
    float z=texelFetch(depth_map,pixel,0).r;
    if(!(z>=valid_depth.x && z<=valid_depth.y)) {gl_Position=vec4(2,2,2,1);gl_PointSize=0.0;pigment=vec4(0);return;}
    vec2 xy=(vec2(pixel)-calibration.zw)*z/calibration.xy;
    gl_Position=clip*vec4(xy,z,1.0);gl_PointSize=diameter;pigment=vec4(texelFetch(color_map,pixel,0).rgb,1.0);
}
)glsl";
inline constexpr const char* kQuadVertex = R"glsl(#version 310 es
precision highp float;
uniform vec4 rectangle;
out highp vec2 uv;
void main() {uv=vec2(float(gl_VertexID&1),float((gl_VertexID>>1)&1));gl_Position=vec4(mix(rectangle.xy,rectangle.zw,uv),0,1);}
)glsl";
inline constexpr const char* kNv12Fragment = R"glsl(#version 310 es
precision highp float;
uniform sampler2D luma;
uniform sampler2D chroma;
in highp vec2 uv;
layout(location=0) out vec4 output_color;
void main() {
    float y=1.16438356*(texture(luma,uv).r-16.0/255.0);vec2 c=texture(chroma,uv).rg-0.5;
    output_color=vec4(clamp(vec3(y+1.59602678*c.y,y-0.39176229*c.x-0.81296764*c.y,y+2.01723214*c.x),0.0,1.0),1.0);
}
)glsl";
inline constexpr const char* kTextureFragment = R"glsl(#version 310 es
precision highp float;
uniform sampler2D image;
in highp vec2 uv;
layout(location=0) out vec4 output_color;
void main() {output_color=texture(image,uv);}
)glsl";
inline constexpr const char* kExternalFragment = R"glsl(#version 310 es
#extension GL_OES_EGL_image_external_essl3 : require
precision highp float;
uniform samplerExternalOES image;
in highp vec2 uv;
layout(location=0) out vec4 output_color;
void main() {output_color=vec4(texture(image,uv).rgb,1.0);}
)glsl";

inline constexpr const char* kGeometryCompute = R"glsl(#version 310 es
precision highp float;
precision highp int;
layout(local_size_x=64) in;
struct Sample {float d;float w;uint rgba;uint pad;};
struct Draw {uint count;uint instances;uint first;uint base_vertex;uint base_instance;};
layout(std430,binding=0) buffer Vertices {vec4 output_vertices[];};
layout(std430,binding=1) buffer Commands {Draw draw[];};
layout(std430,binding=2) readonly buffer Samples {Sample samples[];};
layout(std430,binding=3) readonly buffer Topology {int cases[];};
layout(std430,binding=4) buffer Indices {uint output_indices[];};
uniform uint slot;
uniform uint vertex_base;
uniform uint index_base;
uniform uint draw_vertex_base;
uniform int kind; // 1 crossings, 2 triangles, 3 indexed, 4 band, 5 cubes, 6 slice.
uniform int phase;
uniform vec3 origin;
uniform float voxel;
uniform float minimum_weight;
uniform float surface_band;
uniform vec2 slice_range;
const ivec3 corner[8]=ivec3[8](ivec3(0,0,0),ivec3(1,0,0),ivec3(1,1,0),ivec3(0,1,0),ivec3(0,0,1),ivec3(1,0,1),ivec3(1,1,1),ivec3(0,1,1));
const ivec2 edge[12]=ivec2[12](ivec2(0,1),ivec2(1,2),ivec2(2,3),ivec2(3,0),ivec2(4,5),ivec2(5,6),ivec2(6,7),ivec2(7,4),ivec2(0,4),ivec2(1,5),ivec2(2,6),ivec2(3,7));
uint address(ivec3 p) {return uint(p.x*81+p.y*9+p.z);}
bool valid(Sample s) {return s.w>=minimum_weight && !isnan(s.w) && !isinf(s.w) && !isnan(s.d) && !isinf(s.d);}
bool in_height_range(vec3 position) {return position.z>=slice_range.x && position.z<=slice_range.y;}
uint edge_id(ivec3 a,ivec3 b) {
    ivec3 p=min(a,b);
    return uint(a.x!=b.x?p.x*81+p.y*9+p.z:(a.y!=b.y?648+p.y*81+p.x*9+p.z:1296+p.z*81+p.x*9+p.y));
}
vec4 cross_at(ivec3 a,ivec3 b) {
    Sample x=samples[address(a)],y=samples[address(b)];float delta=x.d-y.d;
    float t=abs(delta)>1e-12?clamp(x.d/delta,0.0,1.0):0.5;
    vec3 p=origin+(mix(vec3(a),vec3(b),t)+0.5)*voxel;
    uvec3 c0=uvec3(x.rgba&255u,(x.rgba>>8)&255u,(x.rgba>>16)&255u);
    uvec3 c1=uvec3(y.rgba&255u,(y.rgba>>8)&255u,(y.rgba>>16)&255u);
    uvec3 c=uvec3(clamp(floor(mix(vec3(c0),vec3(c1),t)+0.5),0.0,255.0));
    return vec4(p,uintBitsToFloat(c.x|(c.y<<8)|(c.z<<16)|0xff000000u));
}
void main() {
    uint n=gl_GlobalInvocationID.x;
    if(kind==3 && phase==0) {
        if(n>=1944u) return;
        uint axis=n/648u,t=n%648u;ivec3 a;
        if(axis==0u) a=ivec3(int(t/81u),int((t/9u)%9u),int(t%9u));
        else if(axis==1u) a=ivec3(int((t/9u)%9u),int(t/81u),int(t%9u));
        else a=ivec3(int((t/9u)%9u),int(t%9u),int(t/81u));
        ivec3 b=a;b[int(axis)]++;
        Sample x=samples[address(a)],y=samples[address(b)];
        if(valid(x)&&valid(y)&&((x.d<0.0)!=(y.d<0.0))) output_vertices[vertex_base+n]=cross_at(a,b);
        return;
    }
    if(n>=512u) return;
    ivec3 p=ivec3(int(n/64u),int((n/8u)%8u),int(n%8u));Sample self=samples[address(p)];
    if(kind>=4) {
        if(!valid(self)) return;
        vec3 position=origin+(vec3(p)+0.5)*voxel;
        bool selected=kind==4?abs(self.d)<=surface_band:(self.d<=0.0 && self.d>=-surface_band);
        if(kind==4 || kind==6) selected=selected && in_height_range(position);
        if(selected) {
            uint destination=atomicAdd(draw[slot].count,1u);
            output_vertices[vertex_base+destination]=vec4(position,uintBitsToFloat(kind==4?self.rgba:0xff28a0ffu));
        }
        return;
    }
    if(kind==1) {
        if(!valid(self)) return;
        vec3 sum=vec3(0);uint count=0u;
        for(int axis=0;axis<3;++axis) {
            ivec3 q=p;q[axis]++;Sample neighbor=samples[address(q)];
            if(valid(neighbor)&&((self.d<0.0)!=(neighbor.d<0.0))) {
    float t=clamp(self.d/(self.d-neighbor.d),0.0,1.0);
    vec3 location=origin+(vec3(p)+0.5)*voxel;location[axis]+=t*voxel;sum+=location;count++;
            }
        }
        if(count==0u) return;
        vec3 position=sum/float(count);
        if(!in_height_range(position)) return;
        uint destination=atomicAdd(draw[slot].count,1u);
        output_vertices[vertex_base+destination]=vec4(position,uintBitsToFloat(self.rgba));
        return;
    }
    uint code=0u;
    for(int c=0;c<8;++c) {Sample s=samples[address(p+corner[c])];if(!valid(s)) return;if(s.d<0.0) code|=1u<<uint(c);}
    uint count=0u;for(int i=0;i<15 && cases[code*16u+uint(i)]>=0;i+=3) count+=3u;
    if(count==0u) return;uint destination=atomicAdd(draw[slot].count,count);
    for(uint i=0u;i<count;i++) {
        uint entry=(i/3u)*3u+(2u-i%3u);int e=cases[code*16u+entry];
        ivec3 a=p+corner[edge[e].x],b=p+corner[edge[e].y];
        if(kind==3) output_indices[index_base+destination+i]=draw_vertex_base+edge_id(a,b);
        else output_vertices[vertex_base+destination+i]=cross_at(a,b);
    }
}
)glsl";
}  // namespace spacemit_mapping::rendering::detail

#endif  // SHADERS_H
