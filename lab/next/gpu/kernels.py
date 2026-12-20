"""生成严格对应的 GLSL ES、Vulkan 与 OpenCL 入口。"""

import shutil
import subprocess
from pathlib import Path

out = Path("build/next/kernels")
out.mkdir(exist_ok=True, parents=True)
compiler = shutil.which("glslangValidator") or "build/net/usr/bin/glslangValidator"


# 输入输出 32 位字。FP16 每字两路，FP32 每字一路。
def code(op, api):
    cl = api == "cl"
    glsl = api != "cl"
    head = ""
    local = ""
    if op == "denoise":
        return (
            "",
            """if(x<4u||x+4u>=W||y<4u||y+4u>=H){b[i]=a[i];return;}
        uint center=a[i],sum=0u,count=0u;
        for(int j=-4;j<=4;j++)for(int k=-4;k<=4;k++){
           uint z=a[int(i)+j*int(W)+k];uint keep=uint(abs(int(z)-int(center))<40);
           sum+=keep*z;count+=keep;
        } b[i]=sum/count;""",
        )
    if op in ("sobel", "tile", "column"):
        # 按真实宽度采样，边界写 0。tile 工作组含一像素外圈。
        if op == "tile":
            local = "shared uint tilemem[18*18];" if glsl else ""
            line = (
                """for(uint j=LOCAL;j<324u;j+=256u){
              uint col=(16u*GX+j%18u+W-1u)%W;
              uint row=(16u*GY+j/18u+H-1u)%H;
              tilemem[j]=a[row*W+col];
            }
            BARRIER;
            int p=int((y%16u+1u)*18u+x%16u+1u),w=18;
            """.replace(
                    "LOCAL",
                    "gl_LocalInvocationIndex"
                    if glsl
                    else "(get_local_id(1)*16+get_local_id(0))",
                )
                .replace("GX", "gl_WorkGroupID.x" if glsl else "get_group_id(0)")
                .replace("GY", "gl_WorkGroupID.y" if glsl else "get_group_id(1)")
                .replace(
                    "BARRIER", "barrier()" if glsl else "barrier(CLK_LOCAL_MEM_FENCE)"
                )
            )
            if cl:
                line = "local uint tilemem[324];" + line
        else:
            line = "int p=int(i),w=int(W);"
        if op == "column":
            head = "uint z=i;i=(z%H)*W+z/H;x=i%W;y=i/W;"
        return (
            local,
            head
            + line
            + """if(x*y==0u||x==W-1u||y==H-1u){b[i]=0u;return;}
          int dx=int(T[p-w+1]+2u*T[p+1]+T[p+w+1])-int(T[p-w-1]+2u*T[p-1]+T[p+w-1]);
          int dy=int(T[p+w-1]+2u*T[p+w]+T[p+w+1])-int(T[p-w-1]+2u*T[p-w]+T[p-w+1]);
          b[i]=uint(abs(dx)+abs(dy));""".replace(
                "T[", "tilemem[" if op == "tile" else "a["
            ),
        )
    if op == "f16":
        if cl:
            return (
                "",
                """
                #ifdef BITS_RTE
                // 仅用于本组数据。每一步的 FMA 结果都是正的 binary16 正规数范围内的 FP32 值。
                float2 z=convert_float2(as_half2(a[i]));
                for(int j=0;j<256;j++){
                    uint2 bits=as_uint2(fma(z,0.998046875f,0.00390625f));
                    z=as_float2((bits+0xfffu+((bits>>13)&1u))&0xffffe000u);
                }
                b[i]=as_uint(convert_ushort2((as_uint2(z)-0x38000000u)>>13));
                #else
                half2 z=as_half2(a[i]);
                for(int j=0;j<256;j++){
                #ifdef EXPLICIT_RTE
                    z=convert_half2_rte(fma(convert_float2(z),0.998046875f,0.00390625f));
                #else
                    z=fma(z,(half2)(0.998046875h),(half2)(0.00390625h));
                #endif
                }
                b[i]=as_uint(z);
                #endif
                """,
            )
        return (
            "",
            "f16vec2 z=unpackFloat2x16(a[i]);for(int j=0;j<256;j++)z=fma(z,f16vec2(.998046875),f16vec2(.00390625)); b[i]=packFloat2x16(z);",
        )
    if op == "mul":
        return "", "uint z=a[i];for(int j=0;j<128;j++)z=z*1664525u+1013904223u;b[i]=z;"
    if op == "copy":
        return "", "b[i]=a[i];"
    if op == "f4":
        if cl:
            return (
                "",
                "float4 z=as_float4(vload4(0,a+4*i));for(int j=0;j<256;j++)z=fma(z,0.998046875f,0.00390625f); vstore4(as_uint4(z),0,b+4*i);",
            )
        return (
            "",
            "vec4 z=uintBitsToFloat(a[i]);for(int j=0;j<256;j++)z=fma(z,vec4(.998046875),vec4(.00390625)); b[i]=floatBitsToUint(z);",
        )
    return (
        "",
        "float z=uintBitsToFloat(a[i]);for(int j=0;j<256;j++)z=fma(z,0.998046875,0.00390625); b[i]=floatBitsToUint(z);".replace(
            "uintBitsToFloat", "as_float" if cl else "uintBitsToFloat"
        )
        .replace("floatBitsToUint", "as_uint" if cl else "floatBitsToUint")
        .replace(
            "0.998046875,0.00390625",
            "0.998046875f,0.00390625f" if cl else "0.998046875,0.00390625",
        ),
    )


for op in ("copy", "f1", "f4", "f16", "mul", "sobel", "tile", "column", "denoise"):
    for api in ("vk", "es", "cl"):
        if op == "f16" and api == "es":
            continue
        for wg in [32, 128, 256] if op == "f4" else [256 if op == "tile" else 128]:
            local, body = code(op, api)
            if api == "cl":
                import re

                body = re.sub(r"\b(int|uint)\(", r"(\1)(", body)
                prog = (
                    (
                        "#pragma OPENCL EXTENSION cl_khr_fp16 : enable\n"
                        if op == "f16"
                        else ""
                    )
                    + """kernel void compute(global const uint *a, global uint *b){
                    uint W=get_global_size(0),H=get_global_size(1),x=get_global_id(0),y=get_global_id(1),i=x+y*W;
                    """
                    + body
                    + "}"
                )
            else:
                ver = (
                    "#version 320 es\nprecision highp float; precision highp int;\n"
                    if api == "es"
                    else "#version 450\n"
                )
                if op == "f16":
                    ver += "#extension GL_EXT_shader_explicit_arithmetic_types_float16: require\n"
                dtype = "uvec4" if op == "f4" else "uint"
                prog = (
                    ver
                    + f"""layout(local_size_x=16,local_size_y={wg // 16}) in;
                layout(std430,binding=0) readonly buffer InputBuf{{{dtype} a[];}};
                layout(std430,binding=1) writeonly buffer OutputBuf{{{dtype} b[];}};
                {local}
                void main(){{uint W=gl_NumWorkGroups.x*16u,H=gl_NumWorkGroups.y*{wg // 16}u;
                uint x=gl_GlobalInvocationID.x,y=gl_GlobalInvocationID.y,i=x+y*W;
                {body}}}"""
                )
            path = out / f"{op}-{wg}.{api}"
            path.write_text(prog + "\n")
            if api == "vk":
                subprocess.run(
                    [compiler, "-V", "-S", "comp", str(path), "-o", str(path) + ".spv"],
                    check=True,
                )
