// 每个线程处理 4×4 个 128 维描述子内积。两个输入均按 4 个特征交错存放。
kernel void similarity(global const float4 *a, global const float4 *b, global float4 *out) {
    int x = get_global_id(0), y = get_global_id(1), stride = get_global_size(0);
    float4 s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    for (int i = 0; i < 128; ++i) {
#ifdef PACKED
        float4 u = a[stride * i + y], v = b[stride * i + x];
#else
        float4 u = a[128 * y + i], v = b[128 * x + i];
#endif
        s0 = fma(v, u.x, s0);
        s1 = fma(v, u.y, s1);
        s2 = fma(v, u.z, s2);
        s3 = fma(v, u.w, s3);
    }
    int addr = 4 * y * stride + x;
    out[addr] = s0;
    out[addr + stride] = s1;
    out[addr + 2 * stride] = s2;
    out[addr + 3 * stride] = s3;
}

kernel void nearest(global const float *scores, global int *indices) {
#ifdef PACKED
    int y = get_group_id(0), n = get_num_groups(0), lane = get_local_id(0);
    local int arg[64];
    local float score[64];
    float best = 0.75f;
    int idx = -1;
    for(int i=lane;i<n;i+=64){
        float v=scores[y*n+i];
        if(v>best){best=v;idx=i;}
    }
    score[lane]=best;
    arg[lane]=idx;
    for(int d=32;d>0;d>>=1){
        barrier(CLK_LOCAL_MEM_FENCE);
        if(lane<d && (score[lane+d]>score[lane] ||
            (score[lane+d]==score[lane] && arg[lane+d]<arg[lane]))){
            score[lane]=score[lane+d];
            arg[lane]=arg[lane+d];
        }
    }
    if(lane==0)indices[y]=arg[0];
#else
    int y = get_global_id(0), n = get_global_size(0);
    int which = -1;
    float best = 0.75f;
    for (int i = 0; i < n; i++) {
        float v = scores[y * n + i];
        if (v > best) {
            best = v;
            which = i;
        }
    }
    indices[y] = which;
#endif
}
