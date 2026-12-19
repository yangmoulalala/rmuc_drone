/* Fast C99 BVH for 3D RMUC2027 arena triangle-mesh raycasting (downward ToF,
 * ceiling return, line-of-sight) and drone ellipsoid-triangle collision.
 *
 * Compiled via `onboard/Makefile` into `onboard/build/native/libarena_geom.so`.
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LEAF_MAX_TRIS 8
#define STACK_CAP 128

typedef struct {
    float v0[3], v1[3], v2[3];
    float cx, cy, cz;
    float bmin[3], bmax[3];
    uint8_t cat;
} Tri;

typedef struct {
    float bmin[3], bmax[3];
    int left;   /* child index if count == 0, else first tri index */
    int right;  /* child index if count == 0, else unused */
    int count;  /* >0 for leaf */
} BvhNode;

typedef struct {
    Tri *tris;
    int *indices;
    BvhNode *nodes;
    int n_tris;
    int n_nodes;
    int cap_nodes;
} ArenaBvh;

static inline float minf(float a, float b) { return a < b ? a : b; }
static inline float maxf(float a, float b) { return a > b ? a : b; }
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static int alloc_node(ArenaBvh *b)
{
    if (b->n_nodes >= b->cap_nodes) {
        int ncap = b->cap_nodes ? b->cap_nodes * 2 : 1024;
        BvhNode *nn = (BvhNode *)realloc(b->nodes, (size_t)ncap * sizeof(BvhNode));
        if (!nn) return -1;
        b->nodes = nn;
        b->cap_nodes = ncap;
    }
    return b->n_nodes++;
}

static int build_recursive(ArenaBvh *b, int start, int count)
{
    int node_idx = alloc_node(b);
    if (node_idx < 0) return -1;

    float bmin[3] = {1e30f, 1e30f, 1e30f};
    float bmax[3] = {-1e30f, -1e30f, -1e30f};
    float cmin[3] = {1e30f, 1e30f, 1e30f};
    float cmax[3] = {-1e30f, -1e30f, -1e30f};

    for (int i = 0; i < count; ++i) {
        const Tri *t = &b->tris[b->indices[start + i]];
        for (int a = 0; a < 3; ++a) {
            bmin[a] = minf(bmin[a], t->bmin[a]);
            bmax[a] = maxf(bmax[a], t->bmax[a]);
        }
        cmin[0] = minf(cmin[0], t->cx); cmax[0] = maxf(cmax[0], t->cx);
        cmin[1] = minf(cmin[1], t->cy); cmax[1] = maxf(cmax[1], t->cy);
        cmin[2] = minf(cmin[2], t->cz); cmax[2] = maxf(cmax[2], t->cz);
    }

    memcpy(b->nodes[node_idx].bmin, bmin, sizeof(bmin));
    memcpy(b->nodes[node_idx].bmax, bmax, sizeof(bmax));

    if (count <= LEAF_MAX_TRIS) {
        b->nodes[node_idx].left = start;
        b->nodes[node_idx].right = 0;
        b->nodes[node_idx].count = count;
        return node_idx;
    }

    float ext[3] = {cmax[0] - cmin[0], cmax[1] - cmin[1], cmax[2] - cmin[2]};
    int axis = 0;
    if (ext[1] > ext[axis]) axis = 1;
    if (ext[2] > ext[axis]) axis = 2;

    if (ext[axis] < 1e-6f) {
        int mid = count / 2;
        int left_idx = build_recursive(b, start, mid);
        int right_idx = build_recursive(b, start + mid, count - mid);
        b->nodes[node_idx].left = left_idx;
        b->nodes[node_idx].right = right_idx;
        b->nodes[node_idx].count = 0;
        return node_idx;
    }

    float pivot = 0.5f * (cmin[axis] + cmax[axis]);
    int i = start;
    int j = start + count - 1;
    while (i <= j) {
        const Tri *t = &b->tris[b->indices[i]];
        float cval = (axis == 0) ? t->cx : ((axis == 1) ? t->cy : t->cz);
        if (cval < pivot) {
            ++i;
        } else {
            int tmp = b->indices[i];
            b->indices[i] = b->indices[j];
            b->indices[j] = tmp;
            --j;
        }
    }
    int left_count = i - start;
    if (left_count == 0 || left_count == count) {
        left_count = count / 2;
    }
    int left_idx = build_recursive(b, start, left_count);
    int right_idx = build_recursive(b, start + left_count, count - left_count);
    b->nodes[node_idx].left = left_idx;
    b->nodes[node_idx].right = right_idx;
    b->nodes[node_idx].count = 0;
    return node_idx;
}

void *arena_bvh_create(const float *verts_xyz, const uint8_t *cats, int n_tris)
{
    if (!verts_xyz || !cats || n_tris <= 0) return NULL;
    ArenaBvh *b = (ArenaBvh *)calloc(1, sizeof(ArenaBvh));
    if (!b) return NULL;
    b->n_tris = n_tris;
    b->tris = (Tri *)malloc((size_t)n_tris * sizeof(Tri));
    b->indices = (int *)malloc((size_t)n_tris * sizeof(int));
    if (!b->tris || !b->indices) {
        free(b->tris);
        free(b->indices);
        free(b);
        return NULL;
    }
    b->cap_nodes = (n_tris / 2) + 64;
    b->nodes = (BvhNode *)malloc((size_t)b->cap_nodes * sizeof(BvhNode));
    if (!b->nodes) {
        free(b->tris);
        free(b->indices);
        free(b);
        return NULL;
    }

    for (int i = 0; i < n_tris; ++i) {
        Tri *t = &b->tris[i];
        const float *p = verts_xyz + (size_t)i * 9;
        t->v0[0] = p[0]; t->v0[1] = p[1]; t->v0[2] = p[2];
        t->v1[0] = p[3]; t->v1[1] = p[4]; t->v1[2] = p[5];
        t->v2[0] = p[6]; t->v2[1] = p[7]; t->v2[2] = p[8];
        t->cx = (p[0] + p[3] + p[6]) * (1.0f / 3.0f);
        t->cy = (p[1] + p[4] + p[7]) * (1.0f / 3.0f);
        t->cz = (p[2] + p[5] + p[8]) * (1.0f / 3.0f);
        for (int a = 0; a < 3; ++a) {
            t->bmin[a] = minf(t->v0[a], minf(t->v1[a], t->v2[a]));
            t->bmax[a] = maxf(t->v0[a], maxf(t->v1[a], t->v2[a]));
        }
        t->cat = cats[i];
        b->indices[i] = i;
    }

    if (build_recursive(b, 0, n_tris) < 0) {
        free(b->nodes);
        free(b->tris);
        free(b->indices);
        free(b);
        return NULL;
    }
    return b;
}

void arena_bvh_destroy(void *ptr)
{
    ArenaBvh *b = (ArenaBvh *)ptr;
    if (!b) return;
    free(b->nodes);
    free(b->tris);
    free(b->indices);
    free(b);
}

int arena_bvh_tri_count(void *ptr)
{
    ArenaBvh *b = (ArenaBvh *)ptr;
    return b ? b->n_tris : 0;
}

static inline int ray_aabb(const float bmin[3], const float bmax[3],
                           const float orig[3], const float inv_dir[3], float tmax, float *tmin_out)
{
    float t0 = 0.0f;
    float t1 = tmax;
    for (int a = 0; a < 3; ++a) {
        float ta = (bmin[a] - orig[a]) * inv_dir[a];
        float tb = (bmax[a] - orig[a]) * inv_dir[a];
        if (ta > tb) { float tmp = ta; ta = tb; tb = tmp; }
        t0 = ta > t0 ? ta : t0;
        t1 = tb < t1 ? tb : t1;
        if (t1 < t0) return 0;
    }
    *tmin_out = t0;
    return 1;
}

int arena_bvh_raycast(void *ptr,
                      float ox, float oy, float oz,
                      float dx, float dy, float dz,
                      float max_dist,
                      float *hit_dist, float *nx, float *ny, float *nz, int *hit_cat)
{
    ArenaBvh *b = (ArenaBvh *)ptr;
    if (!b || b->n_nodes == 0 || max_dist <= 0.0f) return 0;
    float dlen = sqrtf(dx * dx + dy * dy + dz * dz);
    if (dlen < 1e-8f) return 0;
    float dir[3] = {dx / dlen, dy / dlen, dz / dlen};
    float orig[3] = {ox, oy, oz};
    float inv_dir[3] = {
        fabsf(dir[0]) > 1e-9f ? 1.0f / dir[0] : (dir[0] >= 0.0f ? 1e9f : -1e9f),
        fabsf(dir[1]) > 1e-9f ? 1.0f / dir[1] : (dir[1] >= 0.0f ? 1e9f : -1e9f),
        fabsf(dir[2]) > 1e-9f ? 1.0f / dir[2] : (dir[2] >= 0.0f ? 1e9f : -1e9f),
    };

    int stack[STACK_CAP];
    int sp = 0;
    float root_t = 0.0f;
    if (!ray_aabb(b->nodes[0].bmin, b->nodes[0].bmax, orig, inv_dir, max_dist, &root_t))
        return 0;
    stack[sp++] = 0;

    float best_t = max_dist;
    float best_n[3] = {0.0f, 0.0f, 1.0f};
    int best_cat = -1;
    int hit = 0;

    while (sp > 0) {
        int idx = stack[--sp];
        const BvhNode *nd = &b->nodes[idx];
        if (nd->count > 0) {
            for (int k = 0; k < nd->count; ++k) {
                const Tri *t = &b->tris[b->indices[nd->left + k]];
                float e1[3] = {t->v1[0] - t->v0[0], t->v1[1] - t->v0[1], t->v1[2] - t->v0[2]};
                float e2[3] = {t->v2[0] - t->v0[0], t->v2[1] - t->v0[1], t->v2[2] - t->v0[2]};
                float pvec[3] = {
                    dir[1] * e2[2] - dir[2] * e2[1],
                    dir[2] * e2[0] - dir[0] * e2[2],
                    dir[0] * e2[1] - dir[1] * e2[0],
                };
                float det = e1[0] * pvec[0] + e1[1] * pvec[1] + e1[2] * pvec[2];
                if (fabsf(det) < 1e-9f) continue;
                float inv_det = 1.0f / det;
                float tvec[3] = {orig[0] - t->v0[0], orig[1] - t->v0[1], orig[2] - t->v0[2]};
                float u = (tvec[0] * pvec[0] + tvec[1] * pvec[1] + tvec[2] * pvec[2]) * inv_det;
                if (u < 0.0f || u > 1.0f) continue;
                float qvec[3] = {
                    tvec[1] * e1[2] - tvec[2] * e1[1],
                    tvec[2] * e1[0] - tvec[0] * e1[2],
                    tvec[0] * e1[1] - tvec[1] * e1[0],
                };
                float v = (dir[0] * qvec[0] + dir[1] * qvec[1] + dir[2] * qvec[2]) * inv_det;
                if (v < 0.0f || u + v > 1.0f) continue;
                float dist = (e2[0] * qvec[0] + e2[1] * qvec[1] + e2[2] * qvec[2]) * inv_det;
                if (dist > 1e-4f && dist < best_t) {
                    best_t = dist;
                    float n[3] = {
                        e1[1] * e2[2] - e1[2] * e2[1],
                        e1[2] * e2[0] - e1[0] * e2[2],
                        e1[0] * e2[1] - e1[1] * e2[0],
                    };
                    float nl = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                    if (nl > 1e-9f) {
                        n[0] /= nl; n[1] /= nl; n[2] /= nl;
                        if (n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2] > 0.0f) {
                            n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2];
                        }
                        best_n[0] = n[0]; best_n[1] = n[1]; best_n[2] = n[2];
                    }
                    best_cat = (int)t->cat;
                    hit = 1;
                }
            }
        } else {
            float tl = 0.0f, tr = 0.0f;
            int hl = ray_aabb(b->nodes[nd->left].bmin, b->nodes[nd->left].bmax, orig, inv_dir, best_t, &tl);
            int hr = ray_aabb(b->nodes[nd->right].bmin, b->nodes[nd->right].bmax, orig, inv_dir, best_t, &tr);
            if (hl && hr) {
                if (tl < tr) {
                    if (sp < STACK_CAP) stack[sp++] = nd->right;
                    if (sp < STACK_CAP) stack[sp++] = nd->left;
                } else {
                    if (sp < STACK_CAP) stack[sp++] = nd->left;
                    if (sp < STACK_CAP) stack[sp++] = nd->right;
                }
            } else if (hl) {
                if (sp < STACK_CAP) stack[sp++] = nd->left;
            } else if (hr) {
                if (sp < STACK_CAP) stack[sp++] = nd->right;
            }
        }
    }

    if (hit) {
        if (hit_dist) *hit_dist = best_t;
        if (nx) *nx = best_n[0];
        if (ny) *ny = best_n[1];
        if (nz) *nz = best_n[2];
        if (hit_cat) *hit_cat = best_cat;
    }
    return hit;
}

/* Closest point on triangle (a, b, c) to origin (0, 0, 0). Ericson Real-Time Collision Detection. */
static void closest_pt_tri_origin(const float a[3], const float b[3], const float c[3], float out[3])
{
    float ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    float ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    float ap[3] = {-a[0], -a[1], -a[2]};
    float d1 = ab[0]*ap[0] + ab[1]*ap[1] + ab[2]*ap[2];
    float d2 = ac[0]*ap[0] + ac[1]*ap[1] + ac[2]*ap[2];
    if (d1 <= 0.0f && d2 <= 0.0f) { out[0]=a[0]; out[1]=a[1]; out[2]=a[2]; return; }

    float bp[3] = {-b[0], -b[1], -b[2]};
    float d3 = ab[0]*bp[0] + ab[1]*bp[1] + ab[2]*bp[2];
    float d4 = ac[0]*bp[0] + ac[1]*bp[1] + ac[2]*bp[2];
    if (d3 >= 0.0f && d4 <= d3) { out[0]=b[0]; out[1]=b[1]; out[2]=b[2]; return; }

    float vc = d1*d4 - d3*d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        float v = d1 / (d1 - d3);
        out[0] = a[0] + v*ab[0]; out[1] = a[1] + v*ab[1]; out[2] = a[2] + v*ab[2];
        return;
    }

    float cp[3] = {-c[0], -c[1], -c[2]};
    float d5 = ab[0]*cp[0] + ab[1]*cp[1] + ab[2]*cp[2];
    float d6 = ac[0]*cp[0] + ac[1]*cp[1] + ac[2]*cp[2];
    if (d6 >= 0.0f && d5 <= d6) { out[0]=c[0]; out[1]=c[1]; out[2]=c[2]; return; }

    float vb = d5*d2 - d1*d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        float w = d2 / (d2 - d6);
        out[0] = a[0] + w*ac[0]; out[1] = a[1] + w*ac[1]; out[2] = a[2] + w*ac[2];
        return;
    }

    float va = d3*d6 - d5*d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        out[0] = b[0] + w*(c[0] - b[0]);
        out[1] = b[1] + w*(c[1] - b[1]);
        out[2] = b[2] + w*(c[2] - b[2]);
        return;
    }

    float denom = 1.0f / (va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    out[0] = a[0] + ab[0]*v + ac[0]*w;
    out[1] = a[1] + ab[1]*v + ac[1]*w;
    out[2] = a[2] + ab[2]*v + ac[2]*w;
}

static inline int aabb_overlap(const float amin[3], const float amax[3],
                               const float bmin[3], const float bmax[3])
{
    return (amin[0] <= bmax[0] && amax[0] >= bmin[0] &&
            amin[1] <= bmax[1] && amax[1] >= bmin[1] &&
            amin[2] <= bmax[2] && amax[2] >= bmin[2]);
}

int arena_bvh_collide_ellipsoid(void *ptr,
                                float cx, float cy, float cz,
                                float rx, float ry, float rz,
                                float *push_x, float *push_y, float *push_z,
                                float *nx, float *ny, float *nz, int *hit_cat)
{
    ArenaBvh *b = (ArenaBvh *)ptr;
    if (!b || b->n_nodes == 0 || rx <= 1e-5f || ry <= 1e-5f || rz <= 1e-5f) return 0;

    float qmin[3] = {cx - rx, cy - ry, cz - rz};
    float qmax[3] = {cx + rx, cy + ry, cz + rz};
    float inv_r[3] = {1.0f / rx, 1.0f / ry, 1.0f / rz};

    int stack[STACK_CAP];
    int sp = 0;
    if (!aabb_overlap(b->nodes[0].bmin, b->nodes[0].bmax, qmin, qmax))
        return 0;
    stack[sp++] = 0;

    int hits = 0;
    float sum_push[3] = {0.0f, 0.0f, 0.0f};
    float max_pen_u = 0.0f;
    float best_push[3] = {0.0f, 0.0f, 0.0f};
    float best_n[3] = {0.0f, 0.0f, 1.0f};
    int best_cat = -1;
    int any_base_armor = -1;

    while (sp > 0) {
        int idx = stack[--sp];
        const BvhNode *nd = &b->nodes[idx];
        if (nd->count > 0) {
            for (int k = 0; k < nd->count; ++k) {
                const Tri *t = &b->tris[b->indices[nd->left + k]];
                if (!aabb_overlap(t->bmin, t->bmax, qmin, qmax)) continue;
                float a[3] = {(t->v0[0] - cx)*inv_r[0], (t->v0[1] - cy)*inv_r[1], (t->v0[2] - cz)*inv_r[2]};
                float bpt[3] = {(t->v1[0] - cx)*inv_r[0], (t->v1[1] - cy)*inv_r[1], (t->v1[2] - cz)*inv_r[2]};
                float c[3] = {(t->v2[0] - cx)*inv_r[0], (t->v2[1] - cy)*inv_r[1], (t->v2[2] - cz)*inv_r[2]};
                float cp[3];
                closest_pt_tri_origin(a, bpt, c, cp);
                float d2 = cp[0]*cp[0] + cp[1]*cp[1] + cp[2]*cp[2];
                if (d2 >= 1.0f) continue;

                float d = sqrtf(d2);
                float pen_u = 1.0f - d;
                float nu[3];
                if (d > 1e-6f) {
                    nu[0] = -cp[0] / d;
                    nu[1] = -cp[1] / d;
                    nu[2] = -cp[2] / d;
                } else {
                    /* Center lies directly on triangle -> use face normal */
                    float e1[3] = {t->v1[0] - t->v0[0], t->v1[1] - t->v0[1], t->v1[2] - t->v0[2]};
                    float e2[3] = {t->v2[0] - t->v0[0], t->v2[1] - t->v0[1], t->v2[2] - t->v0[2]};
                    nu[0] = e1[1]*e2[2] - e1[2]*e2[1];
                    nu[1] = e1[2]*e2[0] - e1[0]*e2[2];
                    nu[2] = e1[0]*e2[1] - e1[1]*e2[0];
                    float nl = sqrtf(nu[0]*nu[0] + nu[1]*nu[1] + nu[2]*nu[2]);
                    if (nl > 1e-9f) { nu[0] /= nl; nu[1] /= nl; nu[2] /= nl; }
                    else { nu[0] = 0.0f; nu[1] = 0.0f; nu[2] = 1.0f; }
                }
                /* Convert ellipsoid push-out and world normal back to world meters */
                float pw[3] = {nu[0] * pen_u * rx, nu[1] * pen_u * ry, nu[2] * pen_u * rz};
                float nw[3] = {nu[0] * inv_r[0], nu[1] * inv_r[1], nu[2] * inv_r[2]};
                float nwl = sqrtf(nw[0]*nw[0] + nw[1]*nw[1] + nw[2]*nw[2]);
                if (nwl > 1e-9f) { nw[0] /= nwl; nw[1] /= nwl; nw[2] /= nwl; }

                sum_push[0] += pw[0];
                sum_push[1] += pw[1];
                sum_push[2] += pw[2];
                ++hits;

                if (t->cat == 5 || t->cat == 6 || t->cat == 11 || t->cat == 12) any_base_armor = (int)t->cat;

                if (pen_u > max_pen_u) {
                    max_pen_u = pen_u;
                    best_push[0] = pw[0]; best_push[1] = pw[1]; best_push[2] = pw[2];
                    best_n[0] = nw[0]; best_n[1] = nw[1]; best_n[2] = nw[2];
                    best_cat = (int)t->cat;
                }
            }
        } else {
            if (aabb_overlap(b->nodes[nd->left].bmin, b->nodes[nd->left].bmax, qmin, qmax))
                if (sp < STACK_CAP) stack[sp++] = nd->left;
            if (aabb_overlap(b->nodes[nd->right].bmin, b->nodes[nd->right].bmax, qmin, qmax))
                if (sp < STACK_CAP) stack[sp++] = nd->right;
        }
    }

    if (hits > 0) {
        /* Combine weighted direction from all overlapping faces, scaled to deepest penetration */
        float sl = sqrtf(sum_push[0]*sum_push[0] + sum_push[1]*sum_push[1] + sum_push[2]*sum_push[2]);
        float bl = sqrtf(best_push[0]*best_push[0] + best_push[1]*best_push[1] + best_push[2]*best_push[2]);
        float out_p[3] = {best_push[0], best_push[1], best_push[2]};
        float out_n[3] = {best_n[0], best_n[1], best_n[2]};
        if (sl > 1e-7f && bl > 1e-7f) {
            out_n[0] = sum_push[0] / sl;
            out_n[1] = sum_push[1] / sl;
            out_n[2] = sum_push[2] / sl;
            out_p[0] = out_n[0] * bl;
            out_p[1] = out_n[1] * bl;
            out_p[2] = out_n[2] * bl;
        }
        if (push_x) *push_x = clampf(out_p[0], -0.10f, 0.10f);
        if (push_y) *push_y = clampf(out_p[1], -0.10f, 0.10f);
        if (push_z) *push_z = clampf(out_p[2], -0.10f, 0.10f);
        if (nx) *nx = out_n[0];
        if (ny) *ny = out_n[1];
        if (nz) *nz = out_n[2];
        if (hit_cat) *hit_cat = (any_base_armor >= 0) ? any_base_armor : best_cat;
    }
    return hits;
}
