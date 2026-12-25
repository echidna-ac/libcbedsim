/* Release builds define NDEBUG, which would turn every assert below into a no-op. */
#undef NDEBUG
#include "bedsim.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct mock_world {
    bool has_step_block;
    bool has_wall_x;
    bool has_water_pool;
    bool has_ladder;
    int32_t levitation_amp;
    uint32_t floor_block;
    float ledge_x; /* > 0: no floor at or beyond this x */
} mock_world_t;

static uint32_t mock_get_block_id(void *ud, int32_t x, int32_t y, int32_t z) {
    mock_world_t *w = (mock_world_t *)ud;
    if (w->has_ladder && x == 0 && z == 0 && y >= 0 && y <= 5) {
        return BEDSIM_BLOCK_LADDER;
    }
    if (w->has_water_pool && y == 0 && x >= 0 && x <= 4 && z >= 0 && z <= 4) {
        return BEDSIM_BLOCK_WATER;
    }
    if (y < 0) {
        if (w->ledge_x > 0.0f && (float)x >= w->ledge_x) return BEDSIM_BLOCK_AIR;
        return w->floor_block ? w->floor_block : BEDSIM_BLOCK_SOLID;
    }
    if (w->has_step_block && x == 1 && y == 0 && z == 0) {
        return BEDSIM_BLOCK_SOLID;
    }
    if (w->has_wall_x && x == 2 && y >= 0 && y <= 2) {
        return BEDSIM_BLOCK_SOLID;
    }
    return BEDSIM_BLOCK_AIR;
}

static size_t mock_get_block_collisions(void *ud, int32_t x, int32_t y, int32_t z,
                                        bedsim_bbox_t *out_boxes, size_t max_boxes) {
    mock_world_t *w = (mock_world_t *)ud;
    if (max_boxes == 0) return 0;
    if (y < 0 && w->ledge_x > 0.0f && (float)x >= w->ledge_x) return 0;
    if (y < 0) {
        out_boxes[0] = (bedsim_bbox_t){ { 0.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 1.0f } };
        return 1;
    }
    if (w->has_step_block && x == 1 && y == 0 && z == 0) {
        out_boxes[0] = (bedsim_bbox_t){ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.5f, 1.0f } };
        return 1;
    }
    if (w->has_wall_x && x == 2 && y >= 0 && y <= 2) {
        out_boxes[0] = (bedsim_bbox_t){ { 0.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 1.0f } };
        return 1;
    }
    return 0;
}

static bool mock_is_chunk_loaded(void *ud, int32_t cx, int32_t cz) {
    (void)ud;
    (void)cx;
    (void)cz;
    return true;
}

static bool mock_get_effect(void *ud, int32_t effect_id, int32_t *out_amp) {
    mock_world_t *w = (mock_world_t *)ud;
    if (effect_id == BEDSIM_EFFECT_LEVITATION && w->levitation_amp > 0) {
        *out_amp = w->levitation_amp - 1;
        return true;
    }
    return false;
}

static bedsim_simulator_t make_sim(mock_world_t *w) {
    bedsim_simulator_t sim;
    memset(&sim, 0, sizeof(sim));
    sim.world.user_data            = w;
    sim.world.get_block_id         = mock_get_block_id;
    sim.world.get_block_collisions = mock_get_block_collisions;
    sim.world.is_chunk_loaded      = mock_is_chunk_loaded;
    sim.world.get_effect           = mock_get_effect;
    bedsim_options_init_default(&sim.options);
    return sim;
}

static void test_sin_cos_table(void) {
    bedsim_init_sin_table();
    assert(fabsf(bedsim_mc_sin(0.0f)) < 1e-4f);
    assert(fabsf(bedsim_mc_cos(0.0f) - 1.0f) < 1e-4f);
    assert(fabsf(bedsim_mc_sin(1.5707963f) - 1.0f) < 1e-3f);
}

static void test_gravity_and_landing(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 1.0f, 0.5f };
    st.on_ground = false;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));

    for (int t = 0; t < 20; ++t) {
        in.client_pos = st.pos;
        in.client_vel = st.vel;
        bedsim_simulate(&sim, &st, &in);
    }
    assert(st.on_ground == true);
    assert(fabsf(st.pos.y - 0.0f) < 1e-4f);
}

static void test_jump_and_sprint(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 0.0f, 0.5f };
    st.on_ground = true;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.jumping         = true;
    in.start_sprinting = true;
    in.move_vector     = (bedsim_vec2_t){ 0.0f, 1.0f };
    in.client_pos      = st.pos;
    in.client_vel      = st.vel;

    bedsim_sim_result_t r = bedsim_simulate(&sim, &st, &in);
    assert(r.outcome == BEDSIM_OUTCOME_NORMAL);
    assert(r.position.y > 0.35f);
    assert(r.position.z > 0.0f);
    assert(r.on_ground == false);
}

static void test_step_up_half_slab(void) {
    mock_world_t w = { 0 };
    w.has_step_block = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.65f, 0.0f, 0.5f };
    st.on_ground = true;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.yaw         = -90.0f;
    in.move_vector = (bedsim_vec2_t){ 0.0f, 1.0f };

    for (int t = 0; t < 6; ++t) {
        in.client_pos = st.pos;
        in.client_vel = st.vel;
        bedsim_simulate(&sim, &st, &in);
    }
    assert(st.pos.x > 1.0f);
    assert(st.pos.y >= 0.49f);
}

static void test_wall_collision(void) {
    mock_world_t w = { 0 };
    w.has_wall_x = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 1.5f, 0.0f, 0.5f };
    st.on_ground = true;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.yaw         = -90.0f;
    in.move_vector = (bedsim_vec2_t){ 0.0f, 1.0f };

    for (int t = 0; t < 10; ++t) {
        in.client_pos = st.pos;
        in.client_vel = st.vel;
        bedsim_simulate(&sim, &st, &in);
    }
    assert(st.pos.x <= 1.701f);
}

static void test_elytra_and_variants(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 30.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.0f, 0.0f, 0.8f };
    st.gliding = true;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.pitch = -10.0f;
    in.client_pos = st.pos;
    in.client_vel = st.vel;
    bedsim_sim_result_t res = bedsim_simulate(&sim, &st, &in);
    assert(res.outcome == BEDSIM_OUTCOME_NORMAL);
    assert(st.vel.y > -0.05f);

    w.has_ladder = true;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 1.0f, 0.5f };
    memset(&in, 0, sizeof(in));
    in.jumping = true;
    in.client_pos = st.pos;
    in.client_vel = st.vel;
    res = bedsim_simulate(&sim, &st, &in);
    assert(fabsf(res.movement.y - BEDSIM_CLIMB_SPEED) < 1e-4f);
    assert(fabsf(st.vel.y - 0.1176f) < 1e-4f); /* gravity still applies after the climb */

    in.jumping  = false;
    in.sneaking = in.start_sneaking = true;
    st.vel = (bedsim_vec3_t){ 0.0f, -0.0784f, 0.0f };
    res = bedsim_simulate(&sim, &st, &in);
    assert(res.movement.y == 0.0f);

    in.sneaking = in.start_sneaking = false;
    in.stop_sneaking = true;
    st.pos.y = 4.5f;
    st.vel = (bedsim_vec3_t){ 0.0f, -1.0f, 0.0f };
    res = bedsim_simulate(&sim, &st, &in);
    assert(fabsf(res.movement.y + BEDSIM_CLIMB_SPEED) < 1e-4f);

    w.has_ladder = false;
    w.levitation_amp = 1;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 10.0f, 0.5f };
    memset(&in, 0, sizeof(in));
    in.client_pos = st.pos;
    in.client_vel = st.vel;
    bedsim_simulate(&sim, &st, &in);
    assert(st.vel.y > 0.0f);
}

static bedsim_input_state_t still_input(const bedsim_movement_state_t *st) {
    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.client_pos = st->pos;
    in.client_vel = st->vel;
    return in;
}

static void test_landing_drops_residual_velocity(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 0.3f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.0f, -0.5f, 0.0f };
    bedsim_input_state_t in = still_input(&st);
    bedsim_simulate(&sim, &st, &in);
    assert(st.on_ground);
    assert(fabsf(st.pos.y) < 1e-5f);
    assert(fabsf(st.vel.y + 0.0784f) < 1e-5f);
}

static void test_wall_drops_residual_velocity(void) {
    mock_world_t w = { 0 };
    w.has_wall_x = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 1.6f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.25f, -0.0784f, 0.0f };
    st.on_ground = true;
    bedsim_input_state_t in = still_input(&st);
    bedsim_sim_result_t r = bedsim_simulate(&sim, &st, &in);
    assert(r.collide_x);
    assert(fabsf(st.pos.x - 1.7f) < 1e-4f);
    assert(st.vel.x == 0.0f);
}

/* Rounding can leave the client a hair inside the wall it leans on. It is still stopped by that wall. */
static void test_wall_contact_slack(void) {
    mock_world_t w = { 0 };
    w.has_wall_x = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 1.70005f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.25f, -0.0784f, 0.0f };
    st.on_ground = true;
    bedsim_input_state_t in = still_input(&st);
    bedsim_sim_result_t r = bedsim_simulate(&sim, &st, &in);
    assert(r.collide_x);
    assert(fabsf(st.pos.x - 1.7f) < 2e-4f);
    assert(st.vel.x == 0.0f);
}

static float walk_to_ledge(bool sneaking, bool *out_on_ground) {
    mock_world_t w = { 0 };
    w.ledge_x = 2.0f;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 1.5f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.0f, -0.0784f, 0.0f };
    st.on_ground = true;
    for (int t = 0; t < 60; ++t) {
        bedsim_input_state_t in = still_input(&st);
        in.yaw                = -90.0f;
        in.move_vector        = (bedsim_vec2_t){ 0.0f, 1.0f };
        in.move_vector_is_raw = true;
        in.start_sneaking     = sneaking && t == 0;
        in.sneaking           = sneaking;
        bedsim_simulate(&sim, &st, &in);
    }
    *out_on_ground = st.on_ground;
    return st.pos.x;
}

static void test_sneak_stops_at_edge(void) {
    bool on_ground = false;
    float x = walk_to_ledge(true, &on_ground);
    assert(on_ground);
    assert(x > 2.0f && x < 2.3f);
    x = walk_to_ledge(false, &on_ground);
    assert(!on_ground);
    assert(x > 2.3f);
}

static void test_jump_delay_resets_on_release(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.on_ground  = true;
    st.jump_delay = 5;
    bedsim_input_state_t in = still_input(&st);
    in.jumping = true;
    bedsim_simulate(&sim, &st, &in);
    assert(st.pos.y < 0.01f);

    in = still_input(&st);
    bedsim_simulate(&sim, &st, &in);
    assert(st.jump_delay == 0);
    in = still_input(&st);
    in.jumping = true;
    bedsim_simulate(&sim, &st, &in);
    assert(fabsf(st.pos.y - 0.42f) < 1e-4f);
}

static void test_jump_step_stays_airborne(void) {
    mock_world_t w = { 0 };
    w.has_step_block = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.69f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.2f, -0.0784f, 0.0f };
    st.on_ground = true;
    bedsim_input_state_t in = still_input(&st);
    in.jumping = true;
    bedsim_simulate(&sim, &st, &in);
    assert(!st.on_ground);
}

static void test_slime(void) {
    mock_world_t w = { 0 };
    w.floor_block = BEDSIM_BLOCK_SLIME;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 0.3f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.0f, -0.5f, 0.0f };
    bedsim_input_state_t in = still_input(&st);
    bedsim_simulate(&sim, &st, &in);
    assert(fabsf(st.vel.y - (0.5f - 0.08f) * 0.98f) < 1e-5f);

    /* Standing on slime does not bounce, and walking on it is slowed. */
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.1f, -0.0784f, 0.0f };
    st.on_ground = true;
    in = still_input(&st);
    bedsim_simulate(&sim, &st, &in);
    assert(fabsf(st.vel.y + 0.0784f) < 1e-5f);
    assert(fabsf(st.vel.x - 0.1f * 0.4f * 0.91f * BEDSIM_SLIME_BLOCK_FRICTION) < 1e-5f);
}

static float first_ground_tick_speed(uint32_t floor_block, bool consuming) {
    mock_world_t w = { 0 };
    w.floor_block = floor_block;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 0.0f, 0.5f };
    st.vel = (bedsim_vec3_t){ 0.0f, -0.0784f, 0.0f };
    st.on_ground = true;
    bedsim_input_state_t in = still_input(&st);
    in.move_vector        = (bedsim_vec2_t){ 0.0f, 1.0f };
    in.move_vector_is_raw = true;
    in.using_consumable   = consuming;
    bedsim_simulate(&sim, &st, &in);
    return st.vel.z;
}

static void test_ground_speed_factors(void) {
    const float base = first_ground_tick_speed(BEDSIM_BLOCK_SOLID, false);
    assert(fabsf(base - 0.0535080f) < 1e-5f);
    assert(fabsf(first_ground_tick_speed(BEDSIM_BLOCK_SOUL_SAND, false) - 0.0291079f) < 1e-5f);
    assert(fabsf(first_ground_tick_speed(BEDSIM_BLOCK_SOLID, true) / base - 0.1225f) < 1e-3f);
}

static void test_glide_boost(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 60.0f, 0.5f };
    st.gliding           = true;
    st.glide_boost_ticks = 20;
    for (int t = 0; t < 20; ++t) {
        bedsim_input_state_t in = still_input(&st);
        bedsim_simulate(&sim, &st, &in);
    }
    assert(st.glide_boost_ticks == 0);
    assert(st.vel.z > 1.4f && st.vel.z < 1.8f);
}

/* Same inputs as the BEDSIM_ORACLE probe (no world). Servers compare this result, so it must not drift. */
static void test_oracle_is_stable(void) {
    bedsim_simulator_t sim;
    memset(&sim, 0, sizeof(sim));
    bedsim_options_init_default(&sim.options);
    sim.options.mode = BEDSIM_MODE_PASSIVE;
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 10.5f, 70.0f, -3.25f };
    st.vel = (bedsim_vec3_t){ 0.1f, 0.2f, -0.3f };
    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.yaw             = 37.5f;
    in.pitch           = 12.0f;
    in.move_vector     = (bedsim_vec2_t){ 0.5f, 1.0f };
    in.jumping         = true;
    in.start_sprinting = true;
    for (int t = 0; t < 16; ++t) {
        in.client_pos = st.pos;
        in.client_vel = st.vel;
        bedsim_simulate(&sim, &st, &in);
    }
    assert(fabsf(st.pos.x - 10.9203053f) < 1e-4f);
    assert(fabsf(st.pos.y - 64.1776657f) < 1e-4f);
    assert(fabsf(st.pos.z + 3.54162335f) < 1e-4f);
    assert(fabsf(st.vel.x + 0.0167141426f) < 1e-5f);
    assert(fabsf(st.vel.y + 0.937953353f) < 1e-5f);
    assert(fabsf(st.vel.z - 0.134697884f) < 1e-5f);
}

int main(void) {
    test_sin_cos_table();
    test_gravity_and_landing();
    test_jump_and_sprint();
    test_step_up_half_slab();
    test_wall_collision();
    test_elytra_and_variants();
    test_landing_drops_residual_velocity();
    test_wall_drops_residual_velocity();
    test_wall_contact_slack();
    test_sneak_stops_at_edge();
    test_jump_delay_resets_on_release();
    test_jump_step_stays_airborne();
    test_slime();
    test_ground_speed_factors();
    test_glide_boost();
    test_oracle_is_stable();
    printf("All clib-bedsim C11 unit tests passed!\n");
    return 0;
}
