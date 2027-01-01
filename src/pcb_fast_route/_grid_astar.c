/*
 * _grid_astar.c -- Fast 3-layer 45-degree Grid A* + PathFinder mincut router kernel.
 *
 * Compiled on demand by fast_route.py via `cc -O3 -shared -fPIC`.
 * Uses epoch-stamped flat arrays (O(1) reset between searches) and a binary min-heap.
 *
 * Layers: 0..nL-1 (for 4-layer board with solid In2 plane: 0=F.Cu, 1=B.Cu, 2=In1.Cu).
 * Grids (all flattened [L * H * W + y * W + x] or [H * W + y * W + x]):
 *   stat_trk[L*HW] : static track obstacle net_id (0 = free, 0xFFFF = wall/keepout, else net_id+1)
 *   dyn_cnt[L*HW]  : count of dynamic routed tracks occupying cell
 *   dyn_own[L*HW]  : XOR/last owner net_id+1 (when dyn_cnt==1, exact owner; when >1, 0xFFFE)
 *   stat_via[HW]   : static via-center obstacle (0 = free, 0xFFFF = wall/keepout, else net_id+1)
 *   dyn_vcnt[HW]   : count of dynamic routed tracks/vias blocking a via center here
 *   dyn_vown[HW]   : owner net_id+1 when dyn_vcnt==1
 *   hist[L*HW]     : PathFinder negotiated-congestion history penalty
 *   beside[L*HW]   : 1 = right beside a routed line of the same bundle; every other cell costs away_cost more
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define WALL 0xFFFFu
#define MULTI 0xFFFEu

typedef struct {
    int W, H, nL;
    int HW;
    int N; /* nL * H * W */
    uint16_t *stat_trk;
    uint16_t *dyn_cnt;
    uint32_t *dyn_sum;
    uint32_t *dyn_sq;
    uint16_t *stat_via;
    uint16_t *dyn_vcnt;
    uint32_t *dyn_vsum;
    uint32_t *dyn_vsq;
    uint16_t *via_hole_cnt; /* all drilled vias (same-net + foreign) within hole-to-hole keepout */
    uint16_t *via_exact;    /* net_val at exact via center (allows reusing an existing same-net via) */
    uint16_t *hist;
    /* per-search epoch-stamped buffers */
    uint32_t epoch;
    uint32_t *vis_epoch;
    int32_t  *g_score;
    int32_t  *parent;
    uint8_t  *closed;
    uint8_t  *dir_in;
    uint8_t  *is_target;
    uint32_t *tgt_epoch;
    /* binary min-heap */
    int heap_cap;
    int heap_len;
    int32_t *heap_f;
    int32_t *heap_idx;
    uint8_t *beside;
    uint16_t *hist0;        /* hist as it was at router_keep_hist */
    int wx0, wy0, wx1, wy1; /* the search stays inside this window */
    int inside_cost;        /* a step inside foreign copper in a rip probe */
    int away_cost;          /* 0 = no bundle is being routed */
    int layer_step_cost[8];
    int layer_via_cost[8];
} Router;

Router *router_create(int W, int H, int nL) {
    Router *r = (Router *)calloc(1, sizeof(Router));
    if (!r) return NULL;
    r->W = W; r->H = H; r->nL = nL;
    r->HW = W * H;
    r->N = nL * r->HW;
    r->layer_step_cost[2] = 1;
    r->inside_cost = 15;
    r->wx1 = W - 1; r->wy1 = H - 1;
    r->stat_trk  = (uint16_t *)calloc((size_t)r->N, sizeof(uint16_t));
    r->dyn_cnt   = (uint16_t *)calloc((size_t)r->N, sizeof(uint16_t));
    r->dyn_sum   = (uint32_t *)calloc((size_t)r->N, sizeof(uint32_t));
    r->dyn_sq    = (uint32_t *)calloc((size_t)r->N, sizeof(uint32_t));
    r->stat_via  = (uint16_t *)calloc((size_t)r->HW, sizeof(uint16_t));
    r->dyn_vcnt  = (uint16_t *)calloc((size_t)r->HW, sizeof(uint16_t));
    r->dyn_vsum  = (uint32_t *)calloc((size_t)r->HW, sizeof(uint32_t));
    r->dyn_vsq   = (uint32_t *)calloc((size_t)r->HW, sizeof(uint32_t));
    r->via_hole_cnt = (uint16_t *)calloc((size_t)r->HW, sizeof(uint16_t));
    r->via_exact    = (uint16_t *)calloc((size_t)r->HW, sizeof(uint16_t));
    r->hist      = (uint16_t *)calloc((size_t)r->N, sizeof(uint16_t));
    r->beside    = (uint8_t  *)calloc((size_t)r->N, sizeof(uint8_t));
    r->vis_epoch = (uint32_t *)calloc((size_t)r->N, sizeof(uint32_t));
    r->g_score   = (int32_t  *)malloc((size_t)r->N * sizeof(int32_t));
    r->parent    = (int32_t  *)malloc((size_t)r->N * sizeof(int32_t));
    r->closed    = (uint8_t  *)calloc((size_t)r->N, sizeof(uint8_t));
    r->dir_in    = (uint8_t  *)calloc((size_t)r->N, sizeof(uint8_t));
    r->is_target = (uint8_t  *)calloc((size_t)r->N, sizeof(uint8_t));
    r->tgt_epoch = (uint32_t *)calloc((size_t)r->N, sizeof(uint32_t));
    r->heap_cap  = 1 << 19;
    r->heap_f    = (int32_t *)malloc((size_t)r->heap_cap * sizeof(int32_t));
    r->heap_idx  = (int32_t *)malloc((size_t)r->heap_cap * sizeof(int32_t));
    r->epoch     = 1;
    return r;
}

void router_free(Router *r) {
    if (!r) return;
    free(r->stat_trk); free(r->dyn_cnt); free(r->dyn_sum); free(r->dyn_sq);
    free(r->stat_via); free(r->dyn_vcnt); free(r->dyn_vsum); free(r->dyn_vsq);
    free(r->via_hole_cnt); free(r->via_exact);
    free(r->hist); free(r->beside); free(r->hist0); free(r->vis_epoch); free(r->g_score);
    free(r->parent); free(r->closed); free(r->dir_in);
    free(r->is_target); free(r->tgt_epoch);
    free(r->heap_f); free(r->heap_idx);
    free(r);
}

/* Stamp a filled circle or box onto static track or static via grid.
 * val: 0xFFFF for wall/keepout, or net_id+1. If a cell already has a DIFFERENT net, mark WALL (shared obstacle). */
static inline void stamp_stat(uint16_t *arr, int idx, uint16_t val) {
    uint16_t cur = arr[idx];
    if (cur == 0) arr[idx] = val;
    else if (cur != val) arr[idx] = WALL;
}

void router_stamp_stat_box(Router *r, int layer, int x0, int y0, int x1, int y1, uint16_t val, int is_via) {
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    uint16_t *arr = is_via ? r->stat_via : (r->stat_trk + layer * r->HW);
    for (int y = y0; y <= y1; y++) {
        int row = y * r->W;
        for (int x = x0; x <= x1; x++) stamp_stat(arr, row + x, val);
    }
}

void router_force_stat_box(Router *r, int layer, int x0, int y0, int x1, int y1, uint16_t val) {
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    uint16_t *arr = r->stat_trk + layer * r->HW;
    for (int y = y0; y <= y1; y++) {
        int row = y * r->W;
        for (int x = x0; x <= x1; x++) arr[row + x] = val;
    }
}

void router_stamp_stat_disc(Router *r, int layer, int cx, int cy, int rad, uint16_t val, int is_via) {
    int x0 = cx - rad, x1 = cx + rad, y0 = cy - rad, y1 = cy + rad;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    int r2 = rad * rad;
    uint16_t *arr = is_via ? r->stat_via : (r->stat_trk + layer * r->HW);
    for (int y = y0; y <= y1; y++) {
        int dy = y - cy, dy2 = dy * dy, row = y * r->W;
        for (int x = x0; x <= x1; x++) {
            int dx = x - cx;
            if (dx * dx + dy2 <= r2) stamp_stat(arr, row + x, val);
        }
    }
}

void router_stamp_stat_seg(Router *r, int layer, int x0, int y0, int x1, int y1, int rad, uint16_t val, int is_via) {
    int bx0 = (x0 < x1 ? x0 : x1) - rad, bx1 = (x0 > x1 ? x0 : x1) + rad;
    int by0 = (y0 < y1 ? y0 : y1) - rad, by1 = (y0 > y1 ? y0 : y1) + rad;
    if (bx0 < 0) bx0 = 0; if (by0 < 0) by0 = 0;
    if (bx1 >= r->W) bx1 = r->W - 1; if (by1 >= r->H) by1 = r->H - 1;
    double dx = (double)(x1 - x0), dy = (double)(y1 - y0);
    double len2 = dx * dx + dy * dy;
    double r2 = (double)(rad * rad) + 0.01;
    uint16_t *arr = is_via ? r->stat_via : (r->stat_trk + layer * r->HW);
    for (int y = by0; y <= by1; y++) {
        int row = y * r->W;
        for (int x = bx0; x <= bx1; x++) {
            double px = (double)(x - x0), py = (double)(y - y0);
            double t = len2 > 0.0 ? (px * dx + py * dy) / len2 : 0.0;
            if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
            double ex = px - t * dx, ey = py - t * dy;
            if (ex * ex + ey * ey <= r2) stamp_stat(arr, row + x, val);
        }
    }
}

/* Exact O(1) multi-net ref-counting via Cauchy-Schwarz (cnt*sq == sum^2 iff all owners equal). */
static inline void dyn_mod(uint16_t *cnt, uint32_t *sum, uint32_t *sq, int idx, uint16_t net_val, int delta) {
    uint32_t v = (uint32_t)net_val;
    if (delta > 0) {
        cnt[idx]++;
        sum[idx] += v;
        sq[idx]  += v * v;
    } else if (cnt[idx] > 0) {
        cnt[idx]--;
        sum[idx] -= v;
        sq[idx]  -= v * v;
    }
}

static inline int has_foreign(const uint16_t *cnt, const uint32_t *sum, const uint32_t *sq, int idx, uint16_t net_val) {
    uint32_t c = cnt[idx];
    if (c == 0) return 0;
    uint32_t v = (uint32_t)net_val;
    return (sum[idx] != c * v) || (sq[idx] != c * v * v);
}

static inline int is_shared_conflict(const uint16_t *cnt, const uint32_t *sum, const uint32_t *sq, int idx) {
    uint64_t c = cnt[idx];
    if (c <= 1) return 0;
    uint64_t s = sum[idx];
    return c * (uint64_t)sq[idx] != s * s;
}

void router_dyn_seg(Router *r, int layer, int x0, int y0, int x1, int y1, int trk_rad, int via_rad, uint16_t net_val, int delta) {
    int maxr = trk_rad > via_rad ? trk_rad : via_rad;
    int bx0 = (x0 < x1 ? x0 : x1) - maxr, bx1 = (x0 > x1 ? x0 : x1) + maxr;
    int by0 = (y0 < y1 ? y0 : y1) - maxr, by1 = (y0 > y1 ? y0 : y1) + maxr;
    if (bx0 < 0) bx0 = 0; if (by0 < 0) by0 = 0;
    if (bx1 >= r->W) bx1 = r->W - 1; if (by1 >= r->H) by1 = r->H - 1;
    double dx = (double)(x1 - x0), dy = (double)(y1 - y0);
    double len2 = dx * dx + dy * dy;
    double tr2 = (double)(trk_rad * trk_rad) - 0.1;
    double vr2 = (double)(via_rad * via_rad) - 0.1;
    int off = layer * r->HW;
    for (int y = by0; y <= by1; y++) {
        int row = y * r->W;
        for (int x = bx0; x <= bx1; x++) {
            double px = (double)(x - x0), py = (double)(y - y0);
            double t = len2 > 0.0 ? (px * dx + py * dy) / len2 : 0.0;
            if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
            double ex = px - t * dx, ey = py - t * dy;
            double d2 = ex * ex + ey * ey;
            if (d2 <= tr2) dyn_mod(r->dyn_cnt, r->dyn_sum, r->dyn_sq, off + row + x, net_val, delta);
            if (d2 <= vr2) dyn_mod(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, row + x, net_val, delta);
        }
    }
}

void router_stamp_stat_hole(Router *r, int cx, int cy, int rad, uint16_t net_val) {
    int x0 = cx - rad, x1 = cx + rad, y0 = cy - rad, y1 = cy + rad;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    int r2 = rad * rad;
    for (int y = y0; y <= y1; y++) {
        int dy = y - cy, dy2 = dy * dy, row = y * r->W;
        for (int x = x0; x <= x1; x++) {
            int dx = x - cx;
            if (dx * dx + dy2 <= r2) r->via_hole_cnt[row + x]++;
        }
    }
    if (cx >= 0 && cx < r->W && cy >= 0 && cy < r->H && net_val != 0 && net_val != WALL)
        r->via_exact[cy * r->W + cx] = net_val;
}

void router_dyn_via(Router *r, int cx, int cy, int trk_rad, int via_rad, uint16_t net_val, int delta) {
    int maxr = trk_rad > via_rad ? trk_rad : via_rad;
    int x0 = cx - maxr, x1 = cx + maxr, y0 = cy - maxr, y1 = cy + maxr;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    int tr2 = trk_rad * trk_rad, vr2 = via_rad * via_rad;
    for (int y = y0; y <= y1; y++) {
        int dy = y - cy, dy2 = dy * dy, row = y * r->W;
        for (int x = x0; x <= x1; x++) {
            int dx = x - cx, d2 = dx * dx + dy2;
            if (d2 <= tr2) {
                for (int L = 0; L < r->nL; L++)
                    dyn_mod(r->dyn_cnt, r->dyn_sum, r->dyn_sq, L * r->HW + row + x, net_val, delta);
            }
            if (d2 <= vr2) {
                dyn_mod(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, row + x, net_val, delta);
                if (delta > 0) r->via_hole_cnt[row + x]++;
                else if (r->via_hole_cnt[row + x] > 0) r->via_hole_cnt[row + x]--;
            }
        }
    }
    if (cx >= 0 && cx < r->W && cy >= 0 && cy < r->H) {
        if (delta > 0) r->via_exact[cy * r->W + cx] = net_val;
        else if (r->via_exact[cy * r->W + cx] == net_val) r->via_exact[cy * r->W + cx] = 0;
    }
}

void router_set_layer_cost(Router *r, int layer, int step_extra, int via_extra) {
    if (layer >= 0 && layer < 8) {
        r->layer_step_cost[layer] = step_extra;
        r->layer_via_cost[layer] = via_extra;
    }
}

/* Bundles: mark the lane beside a routed line; away = extra cost of a step anywhere else (0 switches it off and clears). */
void router_bundle(Router *r, int away) {
    if (away == 0) memset(r->beside, 0, (size_t)r->N);
    r->away_cost = away;
}

/* keep = 1: remember the costs as they are now; 0: back to them, without what negotiation has added */
void router_keep_hist(Router *r, int keep) {
    if (keep && !r->hist0) r->hist0 = (uint16_t *)malloc((size_t)r->N * sizeof(uint16_t));
    if (!r->hist0) return;
    if (keep) memcpy(r->hist0, r->hist, (size_t)r->N * sizeof(uint16_t));
    else memcpy(r->hist, r->hist0, (size_t)r->N * sizeof(uint16_t));
}

void router_window(Router *r, int x0, int y0, int x1, int y1) {
    r->wx0 = x0 > 0 ? x0 : 0; r->wx1 = x1 < r->W ? x1 : r->W - 1;
    r->wy0 = y0 > 0 ? y0 : 0; r->wy1 = y1 < r->H ? y1 : r->H - 1;
}

void router_inside_cost(Router *r, int cost) { r->inside_cost = cost; }

void router_beside_seg(Router *r, int layer, int x0, int y0, int x1, int y1, int rad) {
    int bx0 = (x0 < x1 ? x0 : x1) - rad, bx1 = (x0 > x1 ? x0 : x1) + rad;
    int by0 = (y0 < y1 ? y0 : y1) - rad, by1 = (y0 > y1 ? y0 : y1) + rad;
    if (bx0 < 0) bx0 = 0; if (by0 < 0) by0 = 0;
    if (bx1 >= r->W) bx1 = r->W - 1; if (by1 >= r->H) by1 = r->H - 1;
    double dx = (double)(x1 - x0), dy = (double)(y1 - y0), len2 = dx * dx + dy * dy;
    double r2 = (double)(rad * rad) + 0.01;
    for (int y = by0; y <= by1; y++) {
        for (int x = bx0; x <= bx1; x++) {
            double px = (double)(x - x0), py = (double)(y - y0);
            double t = len2 > 0.0 ? (px * dx + py * dy) / len2 : 0.0;
            if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
            double ex = px - t * dx, ey = py - t * dy;
            if (ex * ex + ey * ey <= r2) r->beside[layer * r->HW + y * r->W + x] = 1;
        }
    }
}

/* Extra cost of cells x0..x1 of one row, on top of what is there. */
void router_cost_run(Router *r, int layer, int y, int x0, int x1, int amount) {
    if (y < 0 || y >= r->H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= r->W) x1 = r->W - 1;
    for (int x = x0; x <= x1; x++) {
        uint32_t v = (uint32_t)r->hist[layer * r->HW + y * r->W + x] + (uint32_t)amount;
        r->hist[layer * r->HW + y * r->W + x] = v > 60000u ? 60000u : (uint16_t)v;
    }
}

void router_bump_hist(Router *r, int layer, int x, int y, int rad, int amount) {
    int x0 = x - rad, x1 = x + rad, y0 = y - rad, y1 = y + rad;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    if (x1 >= r->W) x1 = r->W - 1; if (y1 >= r->H) y1 = r->H - 1;
    int off = layer * r->HW;
    for (int yy = y0; yy <= y1; yy++) {
        int row = off + yy * r->W;
        for (int xx = x0; xx <= x1; xx++) {
            uint32_t v = (uint32_t)r->hist[row + xx] + (uint32_t)amount;
            r->hist[row + xx] = v > 60000u ? 60000u : (uint16_t)v;
        }
    }
}

/* Check if a NEW via can be legally placed at (x, y) for net_val (enforces same-net & foreign hole-to-hole spacing). */
int router_via_free(Router *r, int x, int y, uint16_t net_val) {
    if (x < 0 || x >= r->W || y < 0 || y >= r->H) return 0;
    int cell = y * r->W + x;
    uint16_t sv = r->stat_via[cell];
    if (sv != 0 && sv != net_val) return 0;
    if (r->via_hole_cnt[cell] != 0) return 0;
    if (has_foreign(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, cell, net_val)) return 0;
    return 1;
}

/* PathFinder: increment hist on every cell where 2+ distinct dynamic nets currently overlap.
 * Returns count of overlapping cells. */
int router_update_hist(Router *r, int inc) {
    int over = 0;
    for (int i = 0; i < r->N; i++) {
        if (is_shared_conflict(r->dyn_cnt, r->dyn_sum, r->dyn_sq, i)) {
            uint32_t v = (uint32_t)r->hist[i] + (uint32_t)inc;
            r->hist[i] = v > 60000u ? 60000u : (uint16_t)v;
            over++;
        }
    }
    for (int i = 0; i < r->HW; i++) {
        if (is_shared_conflict(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, i)) {
            for (int L = 0; L < r->nL; L++) {
                int idx = L * r->HW + i;
                uint32_t v = (uint32_t)r->hist[idx] + (uint32_t)inc;
                r->hist[idx] = v > 60000u ? 60000u : (uint16_t)v;
            }
            over++;
        }
    }
    return over;
}

/* Check whether a routed segment centerline for net_val overlaps any foreign dynamic net. */
int router_check_seg_conflict(Router *r, int layer, int x0, int y0, int x1, int y1, uint16_t net_val) {
    int dx = abs(x1 - x0), dy = abs(y1 - y0);
    int steps = dx > dy ? dx : dy;
    if (steps < 1) steps = 1;
    int off = layer * r->HW;
    for (int s = 0; s <= steps; s++) {
        int x = x0 + (x1 - x0) * s / steps;
        int y = y0 + (y1 - y0) * s / steps;
        if (x < 0 || x >= r->W || y < 0 || y >= r->H) continue;
        if (has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, off + y * r->W + x, net_val)) return 1;
    }
    return 0;
}

/* Negotiation: every centre cell of a segment that lies too near to another net gets dearer (it and its neighbours).
 * Returns how many cells do; inc = 0 only counts. */
int router_dearer_seg(Router *r, int layer, int x0, int y0, int x1, int y1, uint16_t net_val, int inc) {
    int dx = abs(x1 - x0), dy = abs(y1 - y0), steps = dx > dy ? dx : dy, n = 0;
    if (steps < 1) steps = 1;
    for (int s = 0; s <= steps; s++) {
        int x = x0 + (x1 - x0) * s / steps, y = y0 + (y1 - y0) * s / steps;
        if (x < 0 || x >= r->W || y < 0 || y >= r->H) continue;
        if (!has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, layer * r->HW + y * r->W + x, net_val)) continue;
        n++;
        if (inc) router_bump_hist(r, layer, x, y, 1, inc);
    }
    return n;
}

/* Check whether a routed via at (cx, cy) for net_val overlaps any foreign dynamic net. */
int router_check_via_conflict(Router *r, int cx, int cy, uint16_t net_val) {
    if (cx < 0 || cx >= r->W || cy < 0 || cy >= r->H) return 0;
    int cell = cy * r->W + cx;
    if (has_foreign(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, cell, net_val)) return 1;
    for (int L = 0; L < r->nL; L++) {
        if (has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, L * r->HW + cell, net_val)) return 1;
    }
    return 0;
}

static inline void heap_push(Router *r, int32_t f, int32_t idx) {
    if (r->heap_len >= r->heap_cap) {
        r->heap_cap *= 2;
        r->heap_f = (int32_t *)realloc(r->heap_f, (size_t)r->heap_cap * sizeof(int32_t));
        r->heap_idx = (int32_t *)realloc(r->heap_idx, (size_t)r->heap_cap * sizeof(int32_t));
    }
    int i = r->heap_len++;
    while (i > 0) {
        int p = (i - 1) >> 1;
        if (r->heap_f[p] <= f) break;
        r->heap_f[i] = r->heap_f[p];
        r->heap_idx[i] = r->heap_idx[p];
        i = p;
    }
    r->heap_f[i] = f;
    r->heap_idx[i] = idx;
}

static inline int32_t heap_pop(Router *r) {
    int32_t top = r->heap_idx[0];
    int n = --r->heap_len;
    if (n > 0) {
        int32_t f = r->heap_f[n], idx = r->heap_idx[n];
        int i = 0;
        for (;;) {
            int l = (i << 1) + 1, ri = l + 1;
            if (l >= n) break;
            int sm = (ri < n && r->heap_f[ri] < r->heap_f[l]) ? ri : l;
            if (r->heap_f[sm] >= f) break;
            r->heap_f[i] = r->heap_f[sm];
            r->heap_idx[i] = r->heap_idx[sm];
            i = sm;
        }
        r->heap_f[i] = f;
        r->heap_idx[i] = idx;
    }
    return top;
}

static inline int octile_h(int x, int y, int tx, int ty) {
    int dx = abs(x - tx), dy = abs(y - ty);
    int mn = dx < dy ? dx : dy;
    int mx = dx > dy ? dx : dy;
    return mx * 10 + mn * 4;
}

/*
 * Multi-source -> multi-target 45-degree Grid A*.
 * srcs: [L0, x0, y0, L1, x1, y1, ...] (n_src entries)
 * tgts: [L0, x0, y0, ...] (n_tgt entries)
 * strict: 1 = hard-blocked on foreign dynamic copper; 0 = soft-cost rip probe (rip_cost per step)
 * Returns path length (number of (L, x, y) triples written into out_path), or 0 if not found.
 */
int router_astar(Router *r, uint16_t net_val,
                 const int32_t *srcs, int n_src,
                 const int32_t *tgts, int n_tgt,
                 int strict, int rip_cost, int via_cost, int turn_cost,
                 int max_iter, int extra_rad,
                 int32_t *out_path, int max_out) {
    r->epoch++;
    if (r->epoch == 0) {
        memset(r->vis_epoch, 0, (size_t)r->N * sizeof(uint32_t));
        memset(r->tgt_epoch, 0, (size_t)r->N * sizeof(uint32_t));
        r->epoch = 1;
    }
    uint32_t ep = r->epoch;
    r->heap_len = 0;

    /* Compute target bounding box center for admissible heuristic */
    int tx_sum = 0, ty_sum = 0;
    int tx0 = r->W, tx1 = 0, ty0 = r->H, ty1 = 0;
    for (int i = 0; i < n_tgt; i++) {
        int L = tgts[3*i], x = tgts[3*i+1], y = tgts[3*i+2];
        if (L < 0 || L >= r->nL || x < 0 || x >= r->W || y < 0 || y >= r->H) continue;
        int idx = L * r->HW + y * r->W + x;
        r->tgt_epoch[idx] = ep;
        if (x < tx0) tx0 = x; if (x > tx1) tx1 = x;
        if (y < ty0) ty0 = y; if (y > ty1) ty1 = y;
        tx_sum += x; ty_sum += y;
    }
    if (tx0 > tx1) return 0;

    /* Seed sources */
    for (int i = 0; i < n_src; i++) {
        int L = srcs[3*i], x = srcs[3*i+1], y = srcs[3*i+2];
        if (L < 0 || L >= r->nL || x < 0 || x >= r->W || y < 0 || y >= r->H) continue;
        int idx = L * r->HW + y * r->W + x;
        if (r->tgt_epoch[idx] == ep) {
            out_path[0] = L; out_path[1] = x; out_path[2] = y;
            return 1;
        }
        r->vis_epoch[idx] = ep;
        r->g_score[idx] = 0;
        r->parent[idx] = -1;
        r->closed[idx] = 0;
        r->dir_in[idx] = 8;
        int hx = (x < tx0 ? tx0 - x : (x > tx1 ? x - tx1 : 0));
        int hy = (y < ty0 ? ty0 - y : (y > ty1 ? y - ty1 : 0));
        int h = (hx > hy ? hx * 10 + hy * 4 : hy * 10 + hx * 4);
        heap_push(r, (h * 13) / 10, idx);
    }

    static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static const int DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    static const int DC[8] = {10, 14, 10, 14, 10, 14, 10, 14};
    /* Slight pad-layer preference: keep vias frugal (~700 instead of ~900) while gently favoring F.Cu/In1.Cu */
    static const int LCOST[4] = {0, 2, 0, 0};

    int goal = -1;
    int iter = 0;
    while (r->heap_len > 0 && iter < max_iter) {
        int32_t cur = heap_pop(r);
        if (r->closed[cur]) continue;
        r->closed[cur] = 1;
        iter++;

        if (r->tgt_epoch[cur] == ep) { goal = cur; break; }

        int L = cur / r->HW;
        int rem = cur - L * r->HW;
        int y = rem / r->W;
        int x = rem - y * r->W;
        int32_t cg = r->g_score[cur];
        uint8_t pdir = r->dir_in[cur];
        int cur_foreign = (!strict && has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, cur, net_val));

        /* 8 planar neighbors */
        for (int d = 0; d < 8; d++) {
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < r->wx0 || nx > r->wx1 || ny < r->wy0 || ny > r->wy1) continue;
            int nidx = L * r->HW + ny * r->W + nx;
            if (r->vis_epoch[nidx] == ep && r->closed[nidx]) continue;

            int is_t = (r->tgt_epoch[nidx] == ep);
            int extra_cost = 0;
            if (!is_t) {
                uint16_t st = r->stat_trk[nidx];
                if (st != 0 && st != net_val) continue;
                /* Extra track width check (for power nets wider than default TRACK_W) */
                if (extra_rad > 0) {
                    int bad = 0;
                    for (int ey = -extra_rad; ey <= extra_rad && !bad; ey++) {
                        int yy = ny + ey;
                        if (yy < 0 || yy >= r->H) { bad = 1; break; }
                        int row = L * r->HW + yy * r->W;
                        for (int ex = -extra_rad; ex <= extra_rad; ex++) {
                            int xx = nx + ex;
                            if (xx < 0 || xx >= r->W) { bad = 1; break; }
                            uint16_t s2 = r->stat_trk[row + xx];
                            if (s2 != 0 && s2 != net_val) { bad = 1; break; }
                            if (strict && has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, row + xx, net_val)) { bad = 1; break; }
                        }
                    }
                    if (bad) continue;
                }
                if (has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, nidx, net_val)) {
                    if (strict) continue;
                    /* Entry-edge mincut cost: pay full rip_cost once upon entering a foreign track halo,
                     * and a small per-cell cost (15) while inside, so A* finds true minimum-blocker cuts! */
                    extra_cost += cur_foreign ? r->inside_cost : rip_cost;
                }
                extra_cost += r->hist[nidx];
            }
            if (r->away_cost && (!r->beside[nidx] || has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, nidx, net_val))) extra_cost += r->away_cost;

            int step = DC[d] + (L < 8 ? r->layer_step_cost[L] : LCOST[L]) + extra_cost;
            /* Gentle Manhattan HV bias: F.Cu (L0) prefers Y (vertical), In1.Cu (L2) prefers X (horizontal) */
            if (L == 0 && (d == 0 || d == 4)) step += 2;
            else if (L == 2 && (d == 2 || d == 6)) step += 2;
            if (pdir < 8 && pdir != d) step += turn_cost;
            int32_t ng = cg + step;
            if (r->vis_epoch[nidx] != ep || ng < r->g_score[nidx]) {
                r->vis_epoch[nidx] = ep;
                r->g_score[nidx] = ng;
                r->parent[nidx] = cur;
                r->closed[nidx] = 0;
                r->dir_in[nidx] = (uint8_t)d;
                int hx = (nx < tx0 ? tx0 - nx : (nx > tx1 ? nx - tx1 : 0));
                int hy = (ny < ty0 ? ty0 - ny : (ny > ty1 ? ny - ty1 : 0));
                int h = (hx > hy ? hx * 10 + hy * 4 : hy * 10 + hx * 4);
                heap_push(r, ng + (h * 13) / 10, nidx);
            }
        }

        /* Layer transitions (via) */
        int cell = y * r->W + x;
        uint16_t sv = r->stat_via[cell];
        int via_ok = (sv == 0 || sv == net_val);
        int via_soft = 0;
        if (via_ok && has_foreign(r->dyn_vcnt, r->dyn_vsum, r->dyn_vsq, cell, net_val)) {
            if (strict) via_ok = 0;
            else via_soft = rip_cost * 2;
        }
        if (via_ok && r->via_hole_cnt[cell] != 0 && r->via_exact[cell] != net_val) {
            if (strict) via_ok = 0;
            else via_soft = rip_cost * 2;
        }
        if (via_ok) {
            for (int nL = 0; nL < r->nL; nL++) {
                if (nL == L) continue;
                int nidx = nL * r->HW + cell;
                if (r->vis_epoch[nidx] == ep && r->closed[nidx]) continue;
                if (r->tgt_epoch[nidx] != ep) {
                    uint16_t st = r->stat_trk[nidx];
                    if (st != 0 && st != net_val) continue;
                    if (strict && has_foreign(r->dyn_cnt, r->dyn_sum, r->dyn_sq, nidx, net_val)) continue;
                }
                int32_t ng = cg + via_cost + via_soft + (nL < 8 ? r->layer_via_cost[nL] : 0) + r->hist[nidx];
                if (r->vis_epoch[nidx] != ep || ng < r->g_score[nidx]) {
                    r->vis_epoch[nidx] = ep;
                    r->g_score[nidx] = ng;
                    r->parent[nidx] = cur;
                    r->closed[nidx] = 0;
                    r->dir_in[nidx] = 8;
                    int hx = (x < tx0 ? tx0 - x : (x > tx1 ? x - tx1 : 0));
                    int hy = (y < ty0 ? ty0 - y : (y > ty1 ? y - ty1 : 0));
                    int h = (hx > hy ? hx * 10 + hy * 4 : hy * 10 + hx * 4);
                    heap_push(r, ng + (h * 13) / 10, nidx);
                }
            }
        }
    }

    if (goal < 0) return 0;

    /* Reconstruct path in reverse, then flip */
    int len = 0;
    int32_t p = goal;
    while (p >= 0 && len < max_out) {
        int L = p / r->HW;
        int rem = p - L * r->HW;
        int y = rem / r->W;
        int x = rem - y * r->W;
        out_path[3*len] = L;
        out_path[3*len+1] = x;
        out_path[3*len+2] = y;
        len++;
        p = r->parent[p];
    }
    for (int i = 0; i < len / 2; i++) {
        int j = len - 1 - i;
        for (int k = 0; k < 3; k++) {
            int32_t tmp = out_path[3*i+k];
            out_path[3*i+k] = out_path[3*j+k];
            out_path[3*j+k] = tmp;
        }
    }
    return len;
}
