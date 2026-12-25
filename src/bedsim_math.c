#include "bedsim.h"
#include <math.h>
#include <stddef.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float g_mc_sin_table[65536];
static bool  g_mc_sin_init = false;

void bedsim_init_sin_table(void) {
    if (g_mc_sin_init) {
        return;
    }
    for (int i = 0; i < 65536; ++i) {
        g_mc_sin_table[i] = (float)sin((double)i * M_PI * 2.0 / 65536.0);
    }
    g_mc_sin_init = true;
}

float bedsim_mc_sin(float val) {
    if (!g_mc_sin_init) {
        bedsim_init_sin_table();
    }
    int32_t idx = (int32_t)(val * 10430.378f);
    return g_mc_sin_table[(uint16_t)idx];
}

float bedsim_mc_cos(float val) {
    if (!g_mc_sin_init) {
        bedsim_init_sin_table();
    }
    int32_t idx = (int32_t)(val * 10430.378f + 16384.0f);
    return g_mc_sin_table[(uint16_t)idx];
}

float bedsim_clamp_float(float num, float min_val, float max_val) {
    if (num < min_val) {
        return min_val;
    }
    return (num > max_val) ? max_val : num;
}

bedsim_block_semantics_t bedsim_default_block_semantics(uint32_t block_id) {
    bedsim_block_semantics_t s;
    s.ground_friction            = BEDSIM_DEFAULT_BLOCK_FRICTION;
    s.ground_accel_friction_mult = 1.0f;
    s.is_air                     = false;
    s.is_water                   = false;
    s.is_lava                    = false;
    s.is_climbable               = false;
    s.is_scaffolding             = false;
    s.is_slime                   = false;
    s.is_bed                     = false;
    s.is_honey                   = false;
    s.is_cobweb                  = false;
    s.is_powder_snow             = false;
    s.is_soul_sand               = false;
    s.soul_speed_neutralizes     = false;

    switch (block_id) {
        case BEDSIM_BLOCK_AIR:
            s.is_air = true;
            break;
        case BEDSIM_BLOCK_WATER:
            s.is_water = true;
            break;
        case BEDSIM_BLOCK_LAVA:
            s.is_lava = true;
            break;
        case BEDSIM_BLOCK_LADDER:
        case BEDSIM_BLOCK_VINE:
            s.is_climbable = true;
            break;
        case BEDSIM_BLOCK_SCAFFOLDING:
            s.is_scaffolding = true;
            s.is_climbable = true;
            break;
        case BEDSIM_BLOCK_ICE:
        case BEDSIM_BLOCK_PACKED_ICE:
            s.ground_friction = BEDSIM_ICE_BLOCK_FRICTION;
            break;
        case BEDSIM_BLOCK_BLUE_ICE:
            s.ground_friction = BEDSIM_BLUE_ICE_BLOCK_FRICTION;
            break;
        case BEDSIM_BLOCK_SLIME:
            s.ground_friction = BEDSIM_SLIME_BLOCK_FRICTION;
            s.is_slime = true;
            break;
        case BEDSIM_BLOCK_BED:
            s.is_bed = true;
            break;
        case BEDSIM_BLOCK_HONEY:
            s.is_honey = true;
            break;
        case BEDSIM_BLOCK_COBWEB:
            s.is_cobweb = true;
            break;
        case BEDSIM_BLOCK_POWDER_SNOW:
            s.is_powder_snow = true;
            break;
        case BEDSIM_BLOCK_SOUL_SAND:
            s.is_soul_sand = true;
            /* Cubed and inverted by the ground speed formula: 1 / 1.225^3 = 0.544 of normal speed. */
            s.ground_accel_friction_mult = 1.225f;
            s.soul_speed_neutralizes = true;
            break;
        default:
            break;
    }
    return s;
}
