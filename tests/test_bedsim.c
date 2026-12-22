#include "bedsim.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct mock_world {
    bool has_step_block;
    bool has_wall_x;
    bool has_water_pool;
    bool has_ladder;
    bool has_unloaded_chunks;
    int32_t levitation_amp;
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
        return BEDSIM_BLOCK_SOLID;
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
    mock_world_t *w = (mock_world_t *)ud;
    (void)cx;
    (void)cz;
    return !w->has_unloaded_chunks;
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

    float max_y = st.pos.y;
    for (int t = 0; t < 10; ++t) {
        in.client_pos = st.pos;
        in.client_vel = st.vel;
        bedsim_simulate(&sim, &st, &in);
        if (st.pos.y > max_y) max_y = st.pos.y;
    }
    assert(st.pos.x > 1.0f);
    assert(max_y >= 0.49f);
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
    bedsim_simulate(&sim, &st, &in);
    assert(fabsf(st.vel.y - BEDSIM_CLIMB_SPEED) < 1e-4f);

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

static void test_invalid_input(void) {
    mock_world_t w = { 0 };
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos.x = NAN;

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.client_pos = st.pos;
    in.client_vel = st.vel;

    bedsim_sim_result_t res = bedsim_simulate(&sim, &st, &in);
    assert(res.outcome == BEDSIM_OUTCOME_INVALID_INPUT);
}

static void test_unloaded_chunk(void) {
    mock_world_t w = { 0 };
    w.has_unloaded_chunks = true;
    bedsim_simulator_t sim = make_sim(&w);
    bedsim_movement_state_t st;
    bedsim_state_init_default(&st);
    st.pos = (bedsim_vec3_t){ 0.5f, 1.0f, 0.5f };

    bedsim_input_state_t in;
    memset(&in, 0, sizeof(in));
    in.client_pos = st.pos;
    in.client_vel = st.vel;

    bedsim_sim_result_t res = bedsim_simulate(&sim, &st, &in);
    assert(res.outcome == BEDSIM_OUTCOME_UNLOADED_CHUNK);
}

int main(void) {
    test_sin_cos_table();
    test_gravity_and_landing();
    test_jump_and_sprint();
    test_step_up_half_slab();
    test_wall_collision();
    test_elytra_and_variants();
    test_invalid_input();
    test_unloaded_chunk();
    printf("All clib-bedsim C11 unit tests passed!\n");
    return 0;
}
