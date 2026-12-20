#pragma once
#include <math.h>
#include <stdlib.h>
// 镜像 YOLOv5 的三个原始检测头，维度为 [3][80/40/20][80/40/20][85]。
struct box {
    float x, y, w, h, score;
    int label;
};
static int rank_box(const void *a, const void *b) {
    float d = ((const struct box *)b)->score - ((const struct box *)a)->score;
    return (d > 0) - (d < 0);
}
static float sigmoid(float x) { return 1.f / (1 + expf(-x)); }
static float iou(struct box a, struct box b) {
    float w = fminf(a.x + a.w, b.x + b.w) - fmaxf(a.x, b.x);
    float h = fminf(a.y + a.h, b.y + b.h) - fmaxf(a.y, b.y);
    if (w <= 0 || h <= 0)
        return 0;
    float both = w * h;
    return both / (a.w * a.h + b.w * b.h - both);
}
static int suppress(struct box *list, int n) {
    qsort(list, n, sizeof(*list), rank_box);
    int kept = 0;
    for (int i = 0; i < n; i++) {
        int j = 0;
        for (; j < kept; j++)
            if (list[j].label == list[i].label && iou(list[j], list[i]) > .45f)
                break;
        if (j == kept)
            list[kept++] = list[i];
    }
    return kept;
}
static int yolo_boxes(float *const *head, struct box *list, int *candidates) {
    static const int anchors[9][2] = {{10, 13},  {16, 30},  {33, 23},   {30, 61},  {62, 45},
                                      {59, 119}, {116, 90}, {156, 198}, {373, 326}};
    int n = 0;
    for (int l = 0; l < 3; l++) {
        int size = 80 >> l, stride = 8 << l;
        for (int k = 0; k < 3; k++)
            for (int i = 0; i < size * size; i++) {
                const float *v = head[l] + 85 * (k * size * size + i);
                if (i + 12 < size * size)
                    __builtin_prefetch(v + 85 * 12 + 4);
                if (v[4] < -1.0986123f)
                    continue;
                int label = 0;
                for (int j = 1; j < 80; j++)
                    if (v[5 + j] > v[5 + label])
                        label = j;
                float score = sigmoid(v[4]) * sigmoid(v[5 + label]);
                if (score < .25f)
                    continue;
                float x = (i % size + 2 * sigmoid(v[0]) - .5f) * stride;
                float y = (i / size + 2 * sigmoid(v[1]) - .5f) * stride;
                float w = 2 * sigmoid(v[2]), h = 2 * sigmoid(v[3]);
                w *= w * anchors[3 * l + k][0];
                h *= h * anchors[3 * l + k][1];
                list[n++] = (struct box){x - w * .5f, y - h * .5f, w, h, score, label};
            }
    }
    *candidates = n;
    return suppress(list, n);
}
