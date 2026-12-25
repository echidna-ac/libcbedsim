#include "bedsim.h"
#include <math.h>
#include <string.h>

static bool f32_finite(float v) {
    return isfinite(v) != 0;
}

static bool vec3_finite(bedsim_vec3_t v) {
    return f32_finite(v.x) && f32_finite(v.y) && f32_finite(v.z);
}

static float vec3_len(bedsim_vec3_t v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static float vec3_hz_dist_sqr(bedsim_vec3_t v) {
    return v.x * v.x + v.z * v.z;
}

static bedsim_vec3_t vec3_sub(bedsim_vec3_t a, bedsim_vec3_t b) {
    return (bedsim_vec3_t){ a.x - b.x, a.y - b.y, a.z - b.z };
}

static bedsim_bbox_t bbox_extend(bedsim_bbox_t bb, bedsim_vec3_t v) {
    if (v.x < 0.0f) bb.min.x += v.x; else bb.max.x += v.x;
    if (v.y < 0.0f) bb.min.y += v.y; else bb.max.y += v.y;
    if (v.z < 0.0f) bb.min.z += v.z; else bb.max.z += v.z;
    return bb;
}

static bedsim_bbox_t bbox_translate(bedsim_bbox_t bb, bedsim_vec3_t v) {
    return (bedsim_bbox_t){
        { bb.min.x + v.x, bb.min.y + v.y, bb.min.z + v.z },
        { bb.max.x + v.x, bb.max.y + v.y, bb.max.z + v.z }
    };
}

static bedsim_bbox_t bbox_grow(bedsim_bbox_t bb, float x, float y, float z) {
    return (bedsim_bbox_t){
        { bb.min.x - x, bb.min.y - y, bb.min.z - z },
        { bb.max.x + x, bb.max.y + y, bb.max.z + z }
    };
}

static bool bbox_intersects(bedsim_bbox_t a, bedsim_bbox_t b) {
    return a.max.x > b.min.x && a.min.x < b.max.x &&
           a.max.y > b.min.y && a.min.y < b.max.y &&
           a.max.z > b.min.z && a.min.z < b.max.z;
}

static bedsim_block_semantics_t query_semantics(const bedsim_simulator_t *sim, uint32_t block_id) {
    if (sim->world.get_block_semantics != NULL) {
        bedsim_block_semantics_t s = sim->world.get_block_semantics(sim->world.user_data, block_id);
        if (s.ground_friction <= 0.0f || !f32_finite(s.ground_friction)) {
            s.ground_friction = BEDSIM_DEFAULT_BLOCK_FRICTION;
        }
        if (s.ground_accel_friction_mult <= 0.0f || !f32_finite(s.ground_accel_friction_mult)) {
            s.ground_accel_friction_mult = 1.0f;
        }
        return s;
    }
    return bedsim_default_block_semantics(block_id);
}

static bool movement_area_loaded(const bedsim_simulator_t *sim, bedsim_bbox_t area) {
    if (sim->world.is_chunk_loaded == NULL) {
        return true;
    }
    int32_t min_cx = (int32_t)floorf(area.min.x) >> 4;
    int32_t max_cx = (int32_t)floorf(area.max.x) >> 4;
    int32_t min_cz = (int32_t)floorf(area.min.z) >> 4;
    int32_t max_cz = (int32_t)floorf(area.max.z) >> 4;
    for (int32_t cx = min_cx; cx <= max_cx; ++cx) {
        for (int32_t cz = min_cz; cz <= max_cz; ++cz) {
            if (!sim->world.is_chunk_loaded(sim->world.user_data, cx, cz)) {
                return false;
            }
        }
    }
    return true;
}

static size_t collect_nearby_boxes(const bedsim_simulator_t *sim, bedsim_bbox_t area,
                                   bedsim_bbox_t *out_boxes, size_t max_boxes) {
    if (sim->world.get_block_collisions == NULL) {
        return 0;
    }
    bedsim_bbox_t grown = bbox_grow(area, 1.0f, 1.0f, 1.0f);
    int32_t x0 = (int32_t)floorf(grown.min.x);
    int32_t y0 = (int32_t)floorf(grown.min.y);
    int32_t z0 = (int32_t)floorf(grown.min.z);
    int32_t x1 = (int32_t)floorf(grown.max.x);
    int32_t y1 = (int32_t)floorf(grown.max.y);
    int32_t z1 = (int32_t)floorf(grown.max.z);

    size_t count = 0;
    bedsim_bbox_t local_boxes[BEDSIM_MAX_COLLISION_BOXES_PER_BLOCK];

    for (int32_t x = x0; x <= x1 && count < max_boxes; ++x) {
        for (int32_t y = y0; y <= y1 && count < max_boxes; ++y) {
            for (int32_t z = z0; z <= z1 && count < max_boxes; ++z) {
                size_t n = sim->world.get_block_collisions(
                    sim->world.user_data, x, y, z, local_boxes, BEDSIM_MAX_COLLISION_BOXES_PER_BLOCK);
                for (size_t i = 0; i < n && count < max_boxes; ++i) {
                    bedsim_bbox_t world_box = bbox_translate(
                        local_boxes[i], (bedsim_vec3_t){ (float)x, (float)y, (float)z });
                    out_boxes[count++] = world_box;
                }
            }
        }
    }
    return count;
}

static bool has_any_intersection(bedsim_bbox_t bb, const bedsim_bbox_t *boxes, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (bbox_intersects(bb, boxes[i])) {
            return true;
        }
    }
    return false;
}

void bedsim_state_init_default(bedsim_movement_state_t *s) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->size                      = (bedsim_vec3_t){ BEDSIM_DEFAULT_PLAYER_WIDTH, BEDSIM_DEFAULT_PLAYER_HEIGHT, 1.0f };
    s->standing_height           = BEDSIM_DEFAULT_PLAYER_HEIGHT;
    s->sneaking_height           = BEDSIM_SNEAKING_PLAYER_HEIGHT;
    s->crawling_height           = BEDSIM_CRAWLING_PLAYER_HEIGHT;
    s->gravity                   = BEDSIM_NORMAL_GRAVITY;
    s->jump_strength             = BEDSIM_DEFAULT_JUMP_HEIGHT;
    s->jump_height               = BEDSIM_DEFAULT_JUMP_HEIGHT;
    s->movement_speed            = 0.1f;
    s->default_movement_speed    = 0.1f;
    s->air_speed                 = BEDSIM_WALK_AIR_SPEED;
    s->underwater_movement_speed = BEDSIM_DEFAULT_UNDERWATER_SPEED;
    s->lava_movement_speed       = BEDSIM_DEFAULT_LAVA_SPEED;
    s->swim_speed_multiplier     = BEDSIM_DEFAULT_SWIM_SPEED_MULT;
    s->has_gravity               = true;
    s->ready                     = true;
    s->alive                     = true;
    s->game_mode                 = BEDSIM_GAMEMODE_SURVIVAL;
}

void bedsim_options_init_default(bedsim_sim_options_t *opts) {
    if (!opts) return;
    opts->mode                         = BEDSIM_MODE_AUTHORITATIVE;
    opts->position_correction_threshold = 0.3f;
    opts->velocity_correction_threshold = 0.1f;
    opts->use_slide_offset             = false;
    opts->limit_all_velocity           = false;
    opts->limit_all_velocity_threshold = 10.0f;
    opts->swim_water_grace_ticks       = BEDSIM_SWIM_WATER_GRACE_TICKS;
}

static void ensure_pose_heights(bedsim_movement_state_t *s) {
    if (s->standing_height <= 0.0f) {
        s->standing_height = (!s->sneaking && !s->crawling && s->size.y > 0.0f)
                             ? s->size.y : BEDSIM_DEFAULT_PLAYER_HEIGHT;
    }
    if (s->sneaking_height <= 0.0f) {
        s->sneaking_height = BEDSIM_SNEAKING_PLAYER_HEIGHT;
    }
    if (s->crawling_height <= 0.0f) {
        s->crawling_height = BEDSIM_CRAWLING_PLAYER_HEIGHT;
    }
}

static void reset_to_client(const bedsim_simulator_t *sim, bedsim_movement_state_t *s) {
    s->swim_water_grace_ticks = 0;
    s->swim_water_contact     = false;
    s->stuck_speed_multiplier = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
    s->last_pos = s->client.last_pos;
    s->pos      = s->client.pos;
    s->last_vel = s->client.last_vel;
    s->vel      = s->client.vel;
    s->last_mov = s->client.last_mov;
    s->mov      = s->client.mov;
    if (s->flying || s->no_clip) {
        s->on_ground = false;
    }
    if (sim->options.limit_all_velocity) {
        float lim = fabsf(sim->options.limit_all_velocity_threshold);
        s->vel.x = bedsim_clamp_float(s->vel.x, -lim, lim);
        s->vel.y = bedsim_clamp_float(s->vel.y, -lim, lim);
        s->vel.z = bedsim_clamp_float(s->vel.z, -lim, lim);
    }
}

static void move_relative(bedsim_movement_state_t *s, float speed) {
    float forward = s->impulse.y;
    float strafe  = s->impulse.x;
    float mag_sq  = strafe * strafe + forward * forward;
    if (mag_sq < 1e-4f) {
        return;
    }
    float mag = sqrtf(mag_sq);
    if (mag < 1.0f) {
        mag = 1.0f;
    }
    float scale = speed / mag;
    strafe  *= scale;
    forward *= scale;

    float yaw_rad = s->rotation.z * 0.017453292f;
    float sin_y   = bedsim_mc_sin(yaw_rad);
    float cos_y   = bedsim_mc_cos(yaw_rad);

    s->vel.x += strafe * cos_y - forward * sin_y;
    s->vel.z += forward * cos_y + strafe * sin_y;
}

static void try_collisions(const bedsim_simulator_t *sim, bedsim_movement_state_t *s,
                           const bedsim_bbox_t *boxes, size_t box_count) {
    bedsim_bbox_t bb = bedsim_state_bounding_box(s, sim->options.use_slide_offset);
    bedsim_vec3_t vel = s->vel;
    bedsim_vec3_t init_vel = vel;

    bedsim_vec3_t y_vel = { 0.0f, vel.y, 0.0f };
    for (size_t i = 0; i < box_count; ++i) {
        y_vel = bedsim_bb_clip_collide(boxes[i], bb, y_vel, true, NULL);
    }
    bb = bbox_translate(bb, (bedsim_vec3_t){ 0.0f, y_vel.y, 0.0f });

    bedsim_vec3_t x_vel = { vel.x, 0.0f, 0.0f };
    for (size_t i = 0; i < box_count; ++i) {
        x_vel = bedsim_bb_clip_collide(boxes[i], bb, x_vel, true, NULL);
    }
    bb = bbox_translate(bb, (bedsim_vec3_t){ x_vel.x, 0.0f, 0.0f });

    bedsim_vec3_t z_vel = { 0.0f, 0.0f, vel.z };
    for (size_t i = 0; i < box_count; ++i) {
        z_vel = bedsim_bb_clip_collide(boxes[i], bb, z_vel, true, NULL);
    }
    bb = bbox_translate(bb, (bedsim_vec3_t){ 0.0f, 0.0f, z_vel.z });

    bedsim_vec3_t normal_vel = { x_vel.x, y_vel.y, z_vel.z };
    bool y_col = fabsf(init_vel.y - normal_vel.y) > 1e-6f;
    bool x_col = fabsf(init_vel.x - normal_vel.x) > 1e-6f;
    bool z_col = fabsf(init_vel.z - normal_vel.z) > 1e-6f;

    bool did_step = false;
    if ((x_col || z_col) && (s->on_ground || (y_col && init_vel.y < 0.0f))) {
        bedsim_bbox_t step_bb = bedsim_state_bounding_box(s, sim->options.use_slide_offset);
        const float   step_top = step_bb.max.y;
        bedsim_vec3_t up_vel  = { 0.0f, BEDSIM_STEP_HEIGHT, 0.0f };
        for (size_t i = 0; i < box_count; ++i) {
            if (boxes[i].min.y >= step_top) continue;
            up_vel = bedsim_bb_clip_collide(boxes[i], step_bb, up_vel, true, NULL);
        }
        step_bb = bbox_translate(step_bb, (bedsim_vec3_t){ 0.0f, up_vel.y, 0.0f });

        bedsim_vec3_t sx_vel = { init_vel.x, 0.0f, 0.0f };
        for (size_t i = 0; i < box_count; ++i) {
            if (boxes[i].min.y >= step_top) continue;
            sx_vel = bedsim_bb_clip_collide(boxes[i], step_bb, sx_vel, true, NULL);
        }
        step_bb = bbox_translate(step_bb, (bedsim_vec3_t){ sx_vel.x, 0.0f, 0.0f });

        bedsim_vec3_t sz_vel = { 0.0f, 0.0f, init_vel.z };
        for (size_t i = 0; i < box_count; ++i) {
            if (boxes[i].min.y >= step_top) continue;
            sz_vel = bedsim_bb_clip_collide(boxes[i], step_bb, sz_vel, true, NULL);
        }
        step_bb = bbox_translate(step_bb, (bedsim_vec3_t){ 0.0f, 0.0f, sz_vel.z });

        bedsim_vec3_t down_vel = { 0.0f, -up_vel.y, 0.0f };
        for (size_t i = 0; i < box_count; ++i) {
            if (boxes[i].min.y >= step_top) continue;
            down_vel = bedsim_bb_clip_collide(boxes[i], step_bb, down_vel, true, NULL);
        }

        step_bb = bbox_translate(step_bb, (bedsim_vec3_t){ 0.0f, down_vel.y, 0.0f });

        bedsim_vec3_t step_total = { sx_vel.x, up_vel.y + down_vel.y, sz_vel.z };
        if (vec3_hz_dist_sqr(step_total) > vec3_hz_dist_sqr(normal_vel) &&
            !has_any_intersection(bbox_grow(step_bb, -1e-4f, -1e-4f, -1e-4f), boxes, box_count)) {
            normal_vel = step_total;
            did_step = true;
            x_col = fabsf(init_vel.x - normal_vel.x) > 1e-6f;
            y_col = fabsf(init_vel.y - normal_vel.y) > 1e-6f;
            z_col = fabsf(init_vel.z - normal_vel.z) > 1e-6f;
        }
    }

    s->last_pos  = s->pos;
    s->pos       = (bedsim_vec3_t){ s->pos.x + normal_vel.x, s->pos.y + normal_vel.y, s->pos.z + normal_vel.z };
    float out_vy = (y_col && init_vel.y > 0.0f) ? 0.0f : (did_step ? y_vel.y : normal_vel.y);
    s->vel       = (bedsim_vec3_t){ normal_vel.x, out_vy, normal_vel.z };
    s->collide_x = x_col;
    s->collide_y = y_col;
    s->collide_z = z_col;
    s->on_ground = (did_step && init_vel.y <= 0.0f) ||
                   (y_col && init_vel.y < 0.0f) ||
                   (s->on_ground && !y_col && fabsf(init_vel.y) <= 1e-5f);
}

static float shrink_edge_move(float v) {
    const float step = 0.05f;
    if (v < step && v >= -step) return 0.0f;
    return (v > 0.0f) ? v - step : v + step;
}

static bool has_support(bedsim_bbox_t bb, float dx, float dz, const bedsim_bbox_t *boxes, size_t count) {
    return has_any_intersection(
        bbox_translate(bb, (bedsim_vec3_t){ dx, -BEDSIM_STEP_HEIGHT * 1.01f, dz }), boxes, count);
}

/* A sneaking player on the ground cannot walk off an edge deeper than the step height. */
static void avoid_edge(const bedsim_simulator_t *sim, bedsim_movement_state_t *s,
                       const bedsim_bbox_t *boxes, size_t box_count) {
    if (sim->world.get_block_collisions == NULL || !s->sneaking || !s->on_ground || s->vel.y > 0.0f) {
        return;
    }
    bedsim_bbox_t bb = bbox_grow(bedsim_state_bounding_box(s, sim->options.use_slide_offset),
                                 -0.025f, 0.0f, -0.025f);
    float mx = s->vel.x;
    float mz = s->vel.z;
    int   budget = 1000;
    while (mx != 0.0f && budget-- > 0 && !has_support(bb, mx, 0.0f, boxes, box_count)) {
        mx = shrink_edge_move(mx);
    }
    while (mz != 0.0f && budget-- > 0 && !has_support(bb, 0.0f, mz, boxes, box_count)) {
        mz = shrink_edge_move(mz);
    }
    while (mx != 0.0f && mz != 0.0f && budget-- > 0 && !has_support(bb, mx, mz, boxes, box_count)) {
        mx = shrink_edge_move(mx);
        mz = shrink_edge_move(mz);
    }
    s->vel.x = mx;
    s->vel.z = mz;
}

static bedsim_block_semantics_t semantics_below(const bedsim_simulator_t *sim, const bedsim_movement_state_t *s,
                                                float depth) {
    if (sim->world.get_block_id == NULL) {
        return bedsim_default_block_semantics(BEDSIM_BLOCK_AIR);
    }
    return query_semantics(sim, sim->world.get_block_id(sim->world.user_data, (int32_t)floorf(s->pos.x),
                                                        (int32_t)floorf(s->pos.y - depth),
                                                        (int32_t)floorf(s->pos.z)));
}

static bool touch_liquid(const bedsim_simulator_t *sim, bedsim_bbox_t bb, bool check_water, bool check_lava) {
    if (sim->world.get_block_id == NULL) return false;
    bedsim_bbox_t shrunk = bbox_grow(bb, -0.001f, -0.001f, -0.001f);
    int32_t x0 = (int32_t)floorf(shrunk.min.x), x1 = (int32_t)floorf(shrunk.max.x);
    int32_t y0 = (int32_t)floorf(shrunk.min.y), y1 = (int32_t)floorf(shrunk.max.y);
    int32_t z0 = (int32_t)floorf(shrunk.min.z), z1 = (int32_t)floorf(shrunk.max.z);

    for (int32_t x = x0; x <= x1; ++x) {
        for (int32_t y = y0; y <= y1; ++y) {
            for (int32_t z = z0; z <= z1; ++z) {
                if (sim->world.get_liquid != NULL) {
                    bedsim_liquid_t liq;
                    if (sim->world.get_liquid(sim->world.user_data, x, y, z, &liq)) {
                        if ((check_water && liq.is_water) || (check_lava && liq.is_lava)) {
                            return true;
                        }
                    }
                }
                uint32_t bid = sim->world.get_block_id(sim->world.user_data, x, y, z);
                bedsim_block_semantics_t sem = query_semantics(sim, bid);
                if ((check_water && sem.is_water) || (check_lava && sem.is_lava)) {
                    return true;
                }
            }
        }
    }
    return false;
}

static void apply_inside_block_effects(const bedsim_simulator_t *sim, bedsim_movement_state_t *s) {
    if (sim->world.get_block_id == NULL) return;
    bedsim_bbox_t bb = bedsim_state_bounding_box(s, sim->options.use_slide_offset);
    bedsim_bbox_t shrunk = bbox_grow(bb, -0.001f, -0.001f, -0.001f);
    int32_t x0 = (int32_t)floorf(shrunk.min.x), x1 = (int32_t)floorf(shrunk.max.x);
    int32_t y0 = (int32_t)floorf(shrunk.min.y), y1 = (int32_t)floorf(shrunk.max.y);
    int32_t z0 = (int32_t)floorf(shrunk.min.z), z1 = (int32_t)floorf(shrunk.max.z);

    for (int32_t x = x0; x <= x1; ++x) {
        for (int32_t y = y0; y <= y1; ++y) {
            for (int32_t z = z0; z <= z1; ++z) {
                uint32_t bid = sim->world.get_block_id(sim->world.user_data, x, y, z);
                bedsim_block_semantics_t sem = query_semantics(sim, bid);
                if (sem.is_cobweb) {
                    s->stuck_speed_multiplier = (bedsim_vec3_t){ 0.25f, 0.05f, 0.25f };
                    s->fall_distance = 0.0f;
                } else if (sem.is_powder_snow) {
                    s->stuck_speed_multiplier = (bedsim_vec3_t){ 0.9f, 1.5f, 0.9f };
                } else if (sem.is_honey) {
                    if (s->vel.y < -0.13f) {
                        s->vel.y = -0.05f;
                    }
                    s->fall_distance = 0.0f;
                }
            }
        }
    }
}

bedsim_sim_result_t bedsim_simulate(const bedsim_simulator_t *sim,
                                    bedsim_movement_state_t *s,
                                    const bedsim_input_state_t *input) {
    bedsim_sim_result_t res = {0};

    if (!sim || !s || !input || !vec3_finite(s->pos) || !vec3_finite(s->vel) ||
        !vec3_finite(input->client_pos) || !vec3_finite(input->client_vel)) {
        res.outcome = BEDSIM_OUTCOME_INVALID_INPUT;
        res.needs_correction = (!sim || sim->options.mode != BEDSIM_MODE_PASSIVE);
        return res;
    }

    ensure_pose_heights(s);

    s->client.horizontal_collision = input->horizontal_collision;
    s->client.vertical_collision   = input->vertical_collision;
    s->client.last_pos = s->client.pos;
    s->client.pos      = input->client_pos;
    s->client.last_vel = s->client.vel;
    s->client.vel      = input->client_vel;
    s->client.last_mov = s->client.mov;
    s->client.mov      = vec3_sub(s->client.pos, s->client.last_pos);

    s->last_rotation = s->rotation;
    s->rotation      = (bedsim_vec3_t){ input->pitch, input->head_yaw, input->yaw };

    if (input->start_sprinting && !input->stop_sprinting) {
        s->sprinting = true;
    } else if (input->stop_sprinting) {
        s->sprinting = false;
    }
    s->movement_speed = s->default_movement_speed;
    if (s->sprinting) {
        s->movement_speed *= BEDSIM_SPRINT_SPEED_MULTIPLIER;
    }
    s->air_speed = s->sprinting ? BEDSIM_SPRINT_AIR_SPEED : BEDSIM_WALK_AIR_SPEED;

    if (input->start_sneaking) s->sneaking = true;
    if (input->stop_sneaking)  s->sneaking = false;
    s->pressing_sneak   = input->sneak_down || input->sneaking;
    s->pressing_jump    = input->jumping;
    s->pressing_ascend  = input->ascend_block || input->jumping;
    s->pressing_descend = input->descend_block || input->sneaking;
    if (!s->pressing_jump) {
        s->jump_delay = 0;
    }

    if (input->start_flying && s->trust_fly_status) {
        s->flying = true;
    } else if (input->stop_flying) {
        if (s->flying) s->just_disabled_flight = true;
        s->flying = false;
    }

    if (input->start_gliding) s->gliding = true;
    if (input->stop_gliding)  s->gliding = false;
    if (input->start_swimming) s->swimming = true;
    if (input->stop_swimming) {
        if (s->swimming) s->stopped_swimming_this_tick = true;
        s->swimming = false;
    }

    if (s->crawling) {
        s->size.y = s->crawling_height;
    } else if (s->sneaking) {
        s->size.y = s->sneaking_height;
    } else {
        s->size.y = s->standing_height;
    }

    float mx = bedsim_clamp_float(input->move_vector.x, -1.0f, 1.0f);
    float my = bedsim_clamp_float(input->move_vector.y, -1.0f, 1.0f);
    if (input->move_vector_is_raw) {
        float mult = 1.0f;
        if (input->using_consumable) {
            mult *= BEDSIM_MAX_CONSUMING_IMPULSE;
        } else if (input->using_item) {
            mult *= 0.35f;
        }
        if (s->sneaking) {
            mult *= BEDSIM_MAX_SNEAK_IMPULSE;
        }
        mx *= mult;
        my *= mult;
    }
    s->impulse = (bedsim_vec2_t){ mx * 0.98f, my * 0.98f };
    res.input_move_vector = (bedsim_vec2_t){ mx, my };

    if (s->teleport_pending || s->pending_teleports > 0) {
        s->last_pos = s->pos;
        s->pos      = s->teleport_pending ? s->teleport_pos : s->pending_teleport_pos;
        s->vel      = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
        s->teleport_pending = false;
        if (s->pending_teleports > 0) s->pending_teleports--;
        s->ticks_since_teleport = 1;
        res.outcome = BEDSIM_OUTCOME_TELEPORT;
        goto finish;
    }

    if (s->in_vehicle) {
        reset_to_client(sim, s);
        s->on_ground = false;
        res.outcome = BEDSIM_OUTCOME_MOUNTED;
        goto finish;
    }

    if ((s->game_mode != BEDSIM_GAMEMODE_SURVIVAL && s->game_mode != BEDSIM_GAMEMODE_ADVENTURE) ||
        s->flying || s->just_disabled_flight || s->no_clip || !s->alive) {
        reset_to_client(sim, s);
        res.outcome = BEDSIM_OUTCOME_UNRELIABLE;
        goto finish;
    }

    if (s->immobile || !s->ready) {
        s->vel = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
        res.outcome = BEDSIM_OUTCOME_IMMOBILE_OR_NOT_READY;
        goto finish;
    }

    bedsim_bbox_t cur_bb = bedsim_state_bounding_box(s, sim->options.use_slide_offset);
    if (!movement_area_loaded(sim, bbox_extend(cur_bb, s->vel))) {
        s->vel = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
        res.outcome = BEDSIM_OUTCOME_UNLOADED_CHUNK;
        goto finish;
    }

    if (s->knockback_pending) {
        s->vel = s->knockback;
        s->knockback_pending = false;
        s->ticks_since_knockback = 0;
    }

    if (fabsf(s->vel.x) < 1e-8f) s->vel.x = 0.0f;
    if (fabsf(s->vel.y) < 1e-8f) s->vel.y = 0.0f;
    if (fabsf(s->vel.z) < 1e-8f) s->vel.z = 0.0f;

    bool in_water = touch_liquid(sim, cur_bb, true, false);
    bool in_lava  = touch_liquid(sim, cur_bb, false, true);
    s->swim_water_contact = in_water;

    bedsim_bbox_t boxes[BEDSIM_MAX_NEARBY_BOXES];
    size_t box_count = collect_nearby_boxes(sim, bbox_extend(cur_bb, s->vel), boxes, BEDSIM_MAX_NEARBY_BOXES);

    if (in_water || in_lava) {
        float speed = in_water ? s->underwater_movement_speed : s->lava_movement_speed;
        float drag  = in_water ? (s->sprinting ? BEDSIM_WATER_SPRINT_DRAG : BEDSIM_WATER_DRAG) : BEDSIM_LAVA_DRAG;
        if (in_water && sim->world.get_enchantment_level != NULL) {
            int32_t ds = sim->world.get_enchantment_level(sim->world.user_data, BEDSIM_ENCH_DEPTH_STRIDER);
            if (ds > 0) {
                float ds_f = (ds > 3) ? 3.0f : (float)ds;
                drag += (0.546f - drag) * ds_f / 3.0f;
                speed += (s->movement_speed - speed) * ds_f / 3.0f;
            }
        }
        move_relative(s, speed);
        if (s->swimming) {
            float pitch_rad = s->rotation.x * 0.017453292f;
            float look_y = -bedsim_mc_sin(pitch_rad);
            if (s->impulse.y > 0.0f) {
                s->vel.y += look_y * 0.02f;
            } else if (s->pressing_jump) {
                s->vel.y += 0.04f;
            }
        } else if (s->pressing_jump) {
            s->vel.y += 0.04f;
        }
        try_collisions(sim, s, boxes, box_count);
        s->vel.x *= drag;
        s->vel.y *= in_water ? (s->swimming ? drag : 0.8f) : 0.5f;
        s->vel.z *= drag;
        if (s->has_gravity && !s->swimming) {
            s->vel.y -= 0.02f;
        }
    } else if (s->riptide_ticks > 0) {
        s->vel.x *= 0.99f;
        s->vel.y *= 0.99f;
        s->vel.z *= 0.99f;
        try_collisions(sim, s, boxes, box_count);
        s->mov = s->vel;
        s->riptide_ticks--;
        apply_inside_block_effects(sim, s);
    } else if (s->gliding && !s->on_ground) {
        float yaw_rad   = s->rotation.z * 0.017453292f;
        float pitch_rad = s->rotation.x * 0.017453292f;
        float cos_p     = bedsim_mc_cos(pitch_rad);
        float sin_p     = bedsim_mc_sin(pitch_rad);
        float sin_y     = bedsim_mc_sin(yaw_rad);
        float cos_y     = bedsim_mc_cos(yaw_rad);
        float lx        = -sin_y * cos_p;
        float lz        = cos_y * cos_p;
        float h_look    = sqrtf(lx * lx + lz * lz);
        float h_vel     = sqrtf(s->vel.x * s->vel.x + s->vel.z * s->vel.z);
        float cos_p_sq  = cos_p * cos_p;

        s->vel.y += -0.08f + cos_p_sq * 0.06f;
        if (s->vel.y < 0.0f && h_look > 1e-6f) {
            float d = s->vel.y * -0.1f * cos_p_sq;
            s->vel.y += d;
            s->vel.x += lx * d / h_look;
            s->vel.z += lz * d / h_look;
        }
        if (pitch_rad < 0.0f && h_look > 1e-6f) {
            float d = h_vel * (-sin_p) * 0.04f;
            s->vel.y += d * 3.2f;
            s->vel.x -= lx * d / h_look;
            s->vel.z -= lz * d / h_look;
        }
        if (h_look > 1e-6f) {
            s->vel.x += (lx / h_look * h_vel - s->vel.x) * 0.1f;
            s->vel.z += (lz / h_look * h_vel - s->vel.z) * 0.1f;
        }
        if (s->glide_boost_ticks > 0) {
            float ly = -sin_p;
            s->vel.x += lx * 0.1f + (lx * 1.5f - s->vel.x) * 0.5f;
            s->vel.y += ly * 0.1f + (ly * 1.5f - s->vel.y) * 0.5f;
            s->vel.z += lz * 0.1f + (lz * 1.5f - s->vel.z) * 0.5f;
            s->glide_boost_ticks--;
        }
        s->vel.x *= 0.99f;
        s->vel.y *= 0.98f;
        s->vel.z *= 0.99f;
        try_collisions(sim, s, boxes, box_count);
        s->mov = s->vel;
        apply_inside_block_effects(sim, s);
    } else {
        s->gliding = false;

        float block_friction = BEDSIM_DEFAULT_BLOCK_FRICTION;
        float accel_mult     = 1.0f;

        if (s->on_ground && sim->world.get_block_id != NULL) {
            bedsim_block_semantics_t ground_sem = semantics_below(sim, s, 0.5f);
            block_friction = ground_sem.ground_friction;
            accel_mult     = ground_sem.ground_accel_friction_mult;
        }

        float air_or_ground_friction = BEDSIM_DEFAULT_AIR_FRICTION;
        float move_rel_speed         = s->air_speed;
        if (s->on_ground) {
            air_or_ground_friction *= block_friction;
            float accel_fric = (block_friction * accel_mult) * BEDSIM_DEFAULT_AIR_FRICTION;
            float base_fric  = BEDSIM_DEFAULT_AIR_FRICTION * BEDSIM_DEFAULT_BLOCK_FRICTION;
            float ratio      = base_fric / accel_fric;
            move_rel_speed   = ((s->movement_speed * ratio) * ratio) * ratio;
        }

        move_relative(s, move_rel_speed);

        float jump_h = (s->jump_strength > 0.0f) ? s->jump_strength : BEDSIM_DEFAULT_JUMP_HEIGHT;
        if (sim->world.get_effect != NULL) {
            int32_t jb_amp = 0;
            if (sim->world.get_effect(sim->world.user_data, BEDSIM_EFFECT_JUMP_BOOST, &jb_amp)) {
                jump_h += 0.1f * (float)(jb_amp + 1);
            }
        }
        s->jump_height = jump_h;

        if (s->pressing_jump && s->on_ground && s->jump_delay == 0) {
            s->vel = bedsim_jump_impulse(s->vel, jump_h, s->rotation.z, s->sprinting);
            s->jump_delay = BEDSIM_JUMP_DELAY_TICKS;
        }

        bool had_stuck = (s->stuck_speed_multiplier.x > 0.0f ||
                          s->stuck_speed_multiplier.y > 0.0f ||
                          s->stuck_speed_multiplier.z > 0.0f);
        if (had_stuck) {
            s->vel.x *= s->stuck_speed_multiplier.x;
            s->vel.y *= s->stuck_speed_multiplier.y;
            s->vel.z *= s->stuck_speed_multiplier.z;
            s->stuck_speed_multiplier = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
        }

        float pre_col_vy = s->vel.y;
        /* Only the block at the feet counts; collide_x and collide_z are still those of the previous tick here. */
        const uint32_t feet_block = (sim->world.get_block_id != NULL)
            ? sim->world.get_block_id(sim->world.user_data, (int32_t)floorf(s->pos.x), (int32_t)floorf(s->pos.y),
                                      (int32_t)floorf(s->pos.z))
            : BEDSIM_BLOCK_AIR;
        if (query_semantics(sim, feet_block).is_climbable) {
            const bool  scaffolding = feet_block == BEDSIM_BLOCK_SCAFFOLDING;
            if (s->vel.y < -BEDSIM_CLIMB_SPEED) s->vel.y = -BEDSIM_CLIMB_SPEED;
            if (s->pressing_jump || s->pressing_ascend || (!scaffolding && (s->collide_x || s->collide_z))) {
                s->vel.y = scaffolding ? BEDSIM_SCAFFOLDING_SPEED : BEDSIM_CLIMB_SPEED;
            }
            if (s->sneaking && !scaffolding && s->vel.y < 0.0f) s->vel.y = 0.0f;
        }

        avoid_edge(sim, s, boxes, box_count);

        const bool  was_on_ground = s->on_ground;
        const float pre_col_y     = s->pos.y;
        try_collisions(sim, s, boxes, box_count);

        const bedsim_block_semantics_t under = semantics_below(sim, s, 0.2f);
        if (under.is_slime && s->on_ground && !s->sneaking && !s->pressing_sneak &&
            s->pos.y == pre_col_y && fabsf(s->vel.y) < 0.1f) {
            const float slow = 0.4f + fabsf(s->vel.y) * 0.2f;
            s->vel.x *= slow;
            s->vel.z *= slow;
        }
        s->mov = s->vel;

        /* Motion into a surface is lost; the clipped remainder does not carry into the next tick. */
        if (s->collide_x) s->vel.x = 0.0f;
        if (s->collide_y) s->vel.y = 0.0f;
        if (s->collide_z) s->vel.z = 0.0f;

        if (had_stuck) {
            s->vel = (bedsim_vec3_t){ 0.0f, 0.0f, 0.0f };
        } else if (s->collide_y && !was_on_ground && pre_col_vy < 0.0f) {
            if (under.is_slime && !s->pressing_sneak) {
                s->vel.y = pre_col_vy * BEDSIM_SLIME_BOUNCE_MULTIPLIER;
            } else if (under.is_bed && !s->pressing_sneak) {
                s->vel.y = pre_col_vy * BEDSIM_BED_BOUNCE_MULTIPLIER;
            }
        }

        if (s->has_gravity) {
            int32_t lev_amp = 0;
            if (sim->world.get_effect != NULL &&
                sim->world.get_effect(sim->world.user_data, BEDSIM_EFFECT_LEVITATION, &lev_amp)) {
                s->vel.y += (BEDSIM_LEVITATION_GRAVITY_MULTIPLIER * (float)(lev_amp + 1) - s->vel.y) * 0.2f;
            } else {
                float grav = s->gravity;
                if (sim->world.get_effect != NULL) {
                    int32_t amp = 0;
                    if (sim->world.get_effect(sim->world.user_data, BEDSIM_EFFECT_SLOW_FALLING, &amp) && s->vel.y <= 0.0f) {
                        grav = BEDSIM_SLOW_FALLING_GRAVITY;
                    }
                }
                s->vel.y -= grav;
                s->vel.y *= BEDSIM_NORMAL_GRAVITY_MULTIPLIER;
            }
        }
        s->vel.x *= air_or_ground_friction;
        s->vel.z *= air_or_ground_friction;
        apply_inside_block_effects(sim, s);
    }

    if (s->jump_delay > 0) s->jump_delay--;
    s->ticks_since_knockback++;
    s->ticks_since_teleport++;
    s->just_disabled_flight      = false;
    s->stopped_swimming_this_tick = false;
    res.outcome = BEDSIM_OUTCOME_NORMAL;

finish:
    res.position                = s->pos;
    res.velocity                = s->vel;
    res.movement                = s->mov;
    res.on_ground               = s->on_ground;
    res.collide_x               = s->collide_x;
    res.collide_y               = s->collide_y;
    res.collide_z               = s->collide_z;
    res.position_delta          = vec3_sub(s->pos, s->client.pos);
    res.velocity_delta          = vec3_sub(s->vel, s->client.vel);

    bool needs_pos = (sim->options.position_correction_threshold > 0.0f) &&
                     (vec3_len(res.position_delta) > sim->options.position_correction_threshold);
    bool needs_vel = (sim->options.velocity_correction_threshold > 0.0f) &&
                     (vec3_len(res.velocity_delta) > sim->options.velocity_correction_threshold);

    if (sim->options.mode == BEDSIM_MODE_PASSIVE) {
        res.needs_correction = false;
    } else if (sim->options.mode == BEDSIM_MODE_PERMISSIVE) {
        res.needs_correction = needs_pos;
    } else {
        res.needs_correction = needs_pos || needs_vel;
    }
    return res;
}
