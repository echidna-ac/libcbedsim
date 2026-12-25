#include "bedsim.h"
#include <float.h>
#include <math.h>

static bool is_finite_f(float v) {
    return isfinite(v) != 0;
}

static bool bb_has_zero_volume(bedsim_bbox_t bb) {
    float min_arr[3] = { bb.min.x, bb.min.y, bb.min.z };
    float max_arr[3] = { bb.max.x, bb.max.y, bb.max.z };
    for (int i = 0; i < 3; ++i) {
        if (!is_finite_f(min_arr[i]) || !is_finite_f(max_arr[i]) || min_arr[i] >= max_arr[i]) {
            return true;
        }
    }
    return false;
}

bedsim_vec3_t bedsim_bb_clip_collide(bedsim_bbox_t stationary, bedsim_bbox_t moving,
                                      bedsim_vec3_t vel, bool one_way,
                                      bedsim_vec3_t *out_penetration) {
    if (bb_has_zero_volume(stationary)) {
        return vel;
    }

    float s_min[3] = { stationary.min.x, stationary.min.y, stationary.min.z };
    float s_max[3] = { stationary.max.x, stationary.max.y, stationary.max.z };
    float m_min[3] = { moving.min.x, moving.min.y, moving.min.z };
    float m_max[3] = { moving.max.x, moving.max.y, moving.max.z };
    float v_arr[3] = { vel.x, vel.y, vel.z };

    float axis_pen[3]        = { 0.0f, 0.0f, 0.0f };
    float axis_pen_signed[3] = { 0.0f, 0.0f, 0.0f };
    float normal_dirs[3]     = { 0.0f, 0.0f, 0.0f };
    int   separating_axes    = 0;
    int   separating_axis    = 0;
    float result_penetration = FLT_MAX;

    for (int i = 0; i < 3; ++i) {
        float min_pen = m_max[i] - s_min[i];
        float max_pen = s_max[i] - m_min[i];

        if (fabsf(min_pen) <= BEDSIM_COLLISION_EPSILON) {
            min_pen = 0.0f;
        }
        if (fabsf(max_pen) <= BEDSIM_COLLISION_EPSILON) {
            max_pen = 0.0f;
        }

        float min_pos = (min_pen > 0.0f) ? min_pen : 0.0f;
        float max_pos = (max_pen > 0.0f) ? max_pen : 0.0f;

        if (min_pos == 0.0f) {
            axis_pen[i]        = 0.0f;
            axis_pen_signed[i] = min_pen;
            normal_dirs[i]     = -1.0f;
            separating_axes++;
            separating_axis    = i;
        } else if (max_pos == 0.0f) {
            axis_pen[i]        = 0.0f;
            axis_pen_signed[i] = max_pen;
            normal_dirs[i]     = 1.0f;
            separating_axes++;
            separating_axis    = i;
        } else if (min_pos < max_pos) {
            axis_pen[i]        = min_pos;
            axis_pen_signed[i] = min_pos;
            normal_dirs[i]     = -1.0f;
        } else {
            axis_pen[i]        = max_pos;
            axis_pen_signed[i] = max_pos;
            normal_dirs[i]     = 1.0f;
        }

        if (separating_axes > 1) {
            return vel;
        }
        if (axis_pen[i] < result_penetration) {
            result_penetration = axis_pen[i];
        }
    }

    float clipped[3]     = { v_arr[0], v_arr[1], v_arr[2] };
    float depenetrate[3] = { v_arr[0], v_arr[1], v_arr[2] };

    if (separating_axes == 0) {
        int best_axis = 0;
        for (int i = 1; i < 3; ++i) {
            if (axis_pen[i] < axis_pen[best_axis]) {
                best_axis = i;
            }
        }
        if (out_penetration != NULL) {
            float *p_arr = &out_penetration->x;
            if (p_arr[best_axis] < result_penetration) {
                p_arr[best_axis] = result_penetration;
            }
        }
        float desired = axis_pen[best_axis] * normal_dirs[best_axis];
        if (desired > 0.0f) {
            depenetrate[best_axis] = (desired > v_arr[best_axis]) ? desired : v_arr[best_axis];
        } else {
            depenetrate[best_axis] = (desired < v_arr[best_axis]) ? desired : v_arr[best_axis];
        }
        if (one_way) {
            return (bedsim_vec3_t){ clipped[0], clipped[1], clipped[2] };
        }
        return (bedsim_vec3_t){ depenetrate[0], depenetrate[1], depenetrate[2] };
    }

    float swept_pen = axis_pen_signed[separating_axis] - (normal_dirs[separating_axis] * v_arr[separating_axis]);
    if (swept_pen <= 0.0f) {
        return vel;
    }

    float resolved = axis_pen_signed[separating_axis] * normal_dirs[separating_axis];
    clipped[separating_axis]     = resolved;
    depenetrate[separating_axis] = resolved;

    if (one_way) {
        return (bedsim_vec3_t){ clipped[0], clipped[1], clipped[2] };
    }
    return (bedsim_vec3_t){ depenetrate[0], depenetrate[1], depenetrate[2] };
}

static bool state_swim_pose(const bedsim_movement_state_t *s) {
    return s->swimming && (s->swim_water_contact || s->swim_water_grace_ticks > 0);
}

bedsim_bbox_t bedsim_state_bounding_box(const bedsim_movement_state_t *s, bool use_slide_offset) {
    float scale  = (s->size.z > 0.0f) ? s->size.z : 1.0f;
    float width  = (s->size.x > 0.0f) ? s->size.x : BEDSIM_DEFAULT_PLAYER_WIDTH;
    float height = (s->size.y > 0.0f) ? s->size.y : BEDSIM_DEFAULT_PLAYER_HEIGHT;

    if (state_swim_pose(s) || s->gliding || s->riptide_ticks > 0) {
        height = width;
    }
    float half_w = (width * 0.5f) * scale;
    float h      = height * scale;
    float y_off  = use_slide_offset ? s->slide_offset.y : 0.0f;
    /* Like Oomph: a player who touches a wall may be a rounding error inside it and must still be stopped by it. */
    half_w -= BEDSIM_WALL_CONTACT_SLACK;

    bedsim_bbox_t bb;
    bb.min = (bedsim_vec3_t){ s->pos.x - half_w, s->pos.y + y_off, s->pos.z - half_w };
    bb.max = (bedsim_vec3_t){ s->pos.x + half_w, s->pos.y + h + y_off, s->pos.z + half_w };
    return bb;
}

bedsim_vec3_t bedsim_state_eye_position(const bedsim_movement_state_t *s) {
    if (!s) {
        return (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
    }
    float offset = BEDSIM_DEFAULT_EYE_OFFSET;
    if (state_swim_pose(s) || s->crawling || s->gliding || s->riptide_ticks > 0) {
        offset = BEDSIM_COMPACT_EYE_OFFSET;
    } else if (s->sneaking) {
        offset = BEDSIM_SNEAKING_EYE_OFFSET;
    }
    float scale = (s->size.z > 0.0f) ? s->size.z : 1.0f;
    return (bedsim_vec3_t){ s->pos.x, s->pos.y + offset * scale, s->pos.z };
}

bedsim_vec3_t bedsim_jump_impulse(bedsim_vec3_t vel, float jump_height, float yaw_deg, bool sprinting) {
    if (jump_height > vel.y) {
        vel.y = jump_height;
    }
    if (sprinting) {
        float force = yaw_deg * 0.017453292f;
        vel.x -= bedsim_mc_sin(force) * 0.2f;
        vel.z += bedsim_mc_cos(force) * 0.2f;
    }
    return vel;
}
