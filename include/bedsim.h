#ifndef CLIB_BEDSIM_H
#define CLIB_BEDSIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Physics Constants (ported from oomph-ac/bedsim constants.go)
 * ============================================================================ */
#define BEDSIM_SPRINT_SPEED_MULTIPLIER          1.3f
#define BEDSIM_DEFAULT_JUMP_HEIGHT              0.42f
#define BEDSIM_DEFAULT_AIR_FRICTION             0.91f
#define BEDSIM_DEFAULT_BLOCK_FRICTION           0.6f
#define BEDSIM_ICE_BLOCK_FRICTION               0.98f
#define BEDSIM_BLUE_ICE_BLOCK_FRICTION          0.989f
#define BEDSIM_SLIME_BLOCK_FRICTION             0.8f
#define BEDSIM_NORMAL_GRAVITY_MULTIPLIER        0.98f
#define BEDSIM_LEVITATION_GRAVITY_MULTIPLIER    0.05f
#define BEDSIM_NORMAL_GRAVITY                   0.08f
#define BEDSIM_SLOW_FALLING_GRAVITY             0.01f
#define BEDSIM_STEP_HEIGHT                      0.5625f
#define BEDSIM_SLIDE_OFFSET_MULTIPLIER          0.4f
#define BEDSIM_SLIME_BOUNCE_MULTIPLIER          (-1.0f)
#define BEDSIM_BED_BOUNCE_MULTIPLIER            (-0.75f)
#define BEDSIM_CLIMB_SPEED                      0.2f
#define BEDSIM_SCAFFOLDING_SPEED                0.15f
#define BEDSIM_MAX_SNEAK_IMPULSE                0.3f
#define BEDSIM_DEFAULT_UNDERWATER_SPEED         0.02f
#define BEDSIM_DEFAULT_LAVA_SPEED               0.02f
#define BEDSIM_DEFAULT_SWIM_SPEED_MULT          1.0f
#define BEDSIM_WALK_AIR_SPEED                   0.02f
#define BEDSIM_SPRINT_AIR_SPEED                 0.026f
#define BEDSIM_WATER_DRAG                       0.8f
#define BEDSIM_WATER_SPRINT_DRAG                0.9f
#define BEDSIM_LAVA_DRAG                        0.5f
#define BEDSIM_DEFAULT_PLAYER_WIDTH             0.6f
#define BEDSIM_DEFAULT_PLAYER_HEIGHT            1.8f
#define BEDSIM_SNEAKING_PLAYER_HEIGHT           1.49f
#define BEDSIM_CRAWLING_PLAYER_HEIGHT           0.6f
#define BEDSIM_DEFAULT_EYE_OFFSET               1.62f
#define BEDSIM_SNEAKING_EYE_OFFSET              1.27f
#define BEDSIM_COMPACT_EYE_OFFSET               0.4f
#define BEDSIM_COLLISION_EPSILON                1e-6f
#define BEDSIM_JUMP_DELAY_TICKS                 10u
#define BEDSIM_SWIM_WATER_GRACE_TICKS           10
#define BEDSIM_MAX_COLLISION_BOXES_PER_BLOCK    16u
#define BEDSIM_MAX_NEARBY_BOXES                 256u

/* Bedrock Effect IDs */
#define BEDSIM_EFFECT_SPEED                     1
#define BEDSIM_EFFECT_SLOWNESS                  2
#define BEDSIM_EFFECT_JUMP_BOOST                8
#define BEDSIM_EFFECT_LEVITATION                24
#define BEDSIM_EFFECT_SLOW_FALLING              27
#define BEDSIM_EFFECT_WEAVING                   33

/* Bedrock GameMode IDs */
#define BEDSIM_GAMEMODE_SURVIVAL                0
#define BEDSIM_GAMEMODE_CREATIVE                1
#define BEDSIM_GAMEMODE_ADVENTURE               2
#define BEDSIM_GAMEMODE_SPECTATOR               6

/* Built-in canonical block IDs for default semantics */
#define BEDSIM_BLOCK_AIR                        0u
#define BEDSIM_BLOCK_SOLID                      1u
#define BEDSIM_BLOCK_WATER                      8u
#define BEDSIM_BLOCK_LAVA                       10u
#define BEDSIM_BLOCK_COBWEB                     30u
#define BEDSIM_BLOCK_BED                        26u
#define BEDSIM_BLOCK_LADDER                     65u
#define BEDSIM_BLOCK_ICE                        79u
#define BEDSIM_BLOCK_SOUL_SAND                  88u
#define BEDSIM_BLOCK_VINE                       106u
#define BEDSIM_BLOCK_SLIME                      165u
#define BEDSIM_BLOCK_PACKED_ICE                 174u
#define BEDSIM_BLOCK_BLUE_ICE                   266u
#define BEDSIM_BLOCK_SCAFFOLDING                420u
#define BEDSIM_BLOCK_HONEY                      478u
#define BEDSIM_BLOCK_POWDER_SNOW                561u

typedef enum bedsim_enchantment {
    BEDSIM_ENCH_DEPTH_STRIDER = 0,
    BEDSIM_ENCH_SOUL_SPEED    = 1,
    BEDSIM_ENCH_SWIFT_SNEAK   = 2,
    BEDSIM_ENCH_RIPTIDE       = 3
} bedsim_enchantment_t;

typedef enum bedsim_sim_mode {
    BEDSIM_MODE_AUTHORITATIVE = 0,
    BEDSIM_MODE_PERMISSIVE    = 1,
    BEDSIM_MODE_PASSIVE       = 2
} bedsim_sim_mode_t;

typedef enum bedsim_sim_outcome {
    BEDSIM_OUTCOME_NORMAL               = 0,
    BEDSIM_OUTCOME_TELEPORT             = 1,
    BEDSIM_OUTCOME_UNRELIABLE           = 2,
    BEDSIM_OUTCOME_UNLOADED_CHUNK       = 3,
    BEDSIM_OUTCOME_IMMOBILE_OR_NOT_READY = 4,
    BEDSIM_OUTCOME_MOUNTED              = 5,
    BEDSIM_OUTCOME_INVALID_INPUT        = 6
} bedsim_sim_outcome_t;

/* ============================================================================
 * Math & Geometry Types
 * ============================================================================ */
typedef struct bedsim_vec2 {
    float x;
    float y;
} bedsim_vec2_t;

typedef struct bedsim_vec3 {
    float x;
    float y;
    float z;
} bedsim_vec3_t;

typedef struct bedsim_ivec3 {
    int32_t x;
    int32_t y;
    int32_t z;
} bedsim_ivec3_t;

typedef struct bedsim_bbox {
    bedsim_vec3_t min;
    bedsim_vec3_t max;
} bedsim_bbox_t;

/* ============================================================================
 * World / Provider Callbacks (Zero Go / C++ Dependency)
 * ============================================================================ */
typedef struct bedsim_block_semantics {
    float ground_friction;
    float ground_accel_friction_mult;
    bool  is_air;
    bool  is_water;
    bool  is_lava;
    bool  is_climbable;
    bool  is_scaffolding;
    bool  is_slime;
    bool  is_bed;
    bool  is_honey;
    bool  is_cobweb;
    bool  is_powder_snow;
    bool  is_soul_sand;
    bool  soul_speed_neutralizes;
} bedsim_block_semantics_t;

typedef struct bedsim_liquid {
    bool    is_water;
    bool    is_lava;
    uint8_t depth; /* 0 = source, 1..7 = flowing */
    bool    falling;
} bedsim_liquid_t;

typedef struct bedsim_world_provider {
    void *user_data;

    /* Required: returns numeric/canonical block ID at world (x, y, z) */
    uint32_t (*get_block_id)(void *user_data, int32_t x, int32_t y, int32_t z);

    /* Required: fills out_boxes with world-space or block-local AABBs at (x, y, z).
     * NOTE: boxes must be in block-local [0..1] space or world-space?
     * Block-local [0..1] space (added to (x,y,z) internally), matching bedsim's BlockCollisions. */
    size_t (*get_block_collisions)(void *user_data, int32_t x, int32_t y, int32_t z,
                                   bedsim_bbox_t *out_boxes, size_t max_boxes);

    /* Required: returns whether chunk (chunk_x, chunk_z) is loaded */
    bool (*is_chunk_loaded)(void *user_data, int32_t chunk_x, int32_t chunk_z);

    /* Optional: resolves custom block movement semantics (NULL uses bedsim_default_block_semantics) */
    bedsim_block_semantics_t (*get_block_semantics)(void *user_data, uint32_t block_id);

    /* Optional: second-layer liquid lookup (NULL falls back to block_id water/lava check) */
    bool (*get_liquid)(void *user_data, int32_t x, int32_t y, int32_t z, bedsim_liquid_t *out_liquid);

    /* Optional: active potion/status effect amplifier */
    bool (*get_effect)(void *user_data, int32_t effect_id, int32_t *out_amplifier);

    /* Optional: inventory / equipment queries */
    bool (*has_elytra)(void *user_data);
    int32_t (*get_enchantment_level)(void *user_data, bedsim_enchantment_t ench);
    bool (*wearing_leather_boots)(void *user_data);
} bedsim_world_provider_t;

/* ============================================================================
 * Input, State, Options & Result
 * ============================================================================ */
typedef struct bedsim_input_state {
    bedsim_vec2_t move_vector;
    bool move_vector_is_raw;

    float pitch;
    float yaw;
    float head_yaw;

    bedsim_vec3_t client_pos;
    bedsim_vec3_t client_vel;

    bool horizontal_collision;
    bool vertical_collision;

    bool start_flying;
    bool stop_flying;

    bool start_sprinting;
    bool stop_sprinting;
    bool sprint_down;

    bool start_sneaking;
    bool stop_sneaking;
    bool sneak_down;
    bool sneaking;

    bool start_jumping;
    bool jumping;
    bool auto_jumping_in_water;
    bool ascend_block;

    bool start_swimming;
    bool stop_swimming;
    bool want_down;
    bool want_down_slow;
    bool start_crawling;
    bool stop_crawling;
    bool descend_block;

    bool start_gliding;
    bool stop_gliding;

    bool  has_item_use_modifier;
    float item_use_movement_modifier;
    bool  using_consumable;
    bool  using_item;
    bool  using_spear;
    bool  inventory_action;

    bool start_spin_attack;
    bool stop_spin_attack;
} bedsim_input_state_t;

typedef struct bedsim_client_state {
    bedsim_vec3_t pos, last_pos;
    bedsim_vec3_t vel, last_vel;
    bedsim_vec3_t mov, last_mov;
    bool horizontal_collision;
    bool vertical_collision;
    bool toggled_fly;
} bedsim_client_state_t;

typedef struct bedsim_movement_state {
    bedsim_client_state_t client;

    bedsim_vec3_t pos, last_pos;
    bedsim_vec3_t vel, last_vel;
    bedsim_vec3_t mov, last_mov;
    bedsim_vec3_t rotation, last_rotation;

    bedsim_vec2_t slide_offset;
    bedsim_vec2_t impulse;
    bedsim_vec3_t size; /* width, height, scale */
    bedsim_vec3_t stuck_speed_multiplier;

    float standing_height;
    float sneaking_height;
    float crawling_height;

    float gravity;
    float jump_height;
    float jump_strength;
    float fall_distance;

    float movement_speed;
    float default_movement_speed;
    float air_speed;
    float underwater_movement_speed;
    float lava_movement_speed;
    float swim_speed_multiplier;
    int64_t dolphin_boost_ticks;
    bool server_updated_speed;

    bedsim_vec3_t knockback;
    uint64_t ticks_since_knockback;
    bool knockback_pending;

    bedsim_vec3_t pending_teleport_pos;
    int32_t pending_teleports;
    bedsim_vec3_t teleport_pos;
    uint64_t ticks_since_teleport;
    uint64_t teleport_completion_ticks;
    bool teleport_is_smoothed;
    bool teleport_pending;

    bool sprinting, pressing_sprint;
    bool server_sprint, server_sprint_applied;

    bool sneaking, pressing_sneak;
    bool pressing_ascend, pressing_descend;
    bool descend_through_block;

    bool jumping, pressing_jump, effective_jumping;
    uint64_t jump_delay;

    bool swimming;
    float swim_amount;
    bool stopped_swimming_this_tick;
    bool swim_water_contact;
    int64_t swim_water_grace_ticks;
    bool auto_jumping_in_water;
    bool want_down, want_down_slow;

    bool collide_x, collide_y, collide_z;
    bool on_ground;
    bool stuck_in_collider;

    bool immobile;
    bool no_clip;
    bool gliding;
    int64_t glide_boost_ticks;

    bool has_gravity;
    bool slow_falling;
    bool crawling;
    int32_t riptide_ticks;
    bool in_vehicle;

    bool flying, may_fly, trust_fly_status, just_disabled_flight;
    bool ready, alive;
    int32_t game_mode;

    bool sprint_movement_blocked;
} bedsim_movement_state_t;

typedef struct bedsim_sim_options {
    bedsim_sim_mode_t mode;
    float position_correction_threshold;
    float velocity_correction_threshold;
    bool  use_slide_offset;
    bool  limit_all_velocity;
    float limit_all_velocity_threshold;
    int64_t swim_water_grace_ticks;
} bedsim_sim_options_t;

typedef struct bedsim_simulator {
    bedsim_world_provider_t world;
    bedsim_sim_options_t    options;
} bedsim_simulator_t;

typedef struct bedsim_sim_result {
    bedsim_vec3_t position;
    bedsim_vec3_t velocity;
    bedsim_vec3_t movement;
    bedsim_vec2_t input_move_vector;

    bool sprint_movement_blocked;
    bool on_ground;
    bool collide_x;
    bool collide_y;
    bool collide_z;

    bedsim_vec3_t position_delta;
    bedsim_vec3_t velocity_delta;
    bool needs_correction;
    bedsim_sim_outcome_t outcome;
} bedsim_sim_result_t;

/* ============================================================================
 * Public API
 * ============================================================================ */
void bedsim_init_sin_table(void);
float bedsim_mc_sin(float val);
float bedsim_mc_cos(float val);
float bedsim_clamp_float(float num, float min_val, float max_val);

void bedsim_state_init_default(bedsim_movement_state_t *state);
void bedsim_options_init_default(bedsim_sim_options_t *opts);

bedsim_block_semantics_t bedsim_default_block_semantics(uint32_t block_id);
bedsim_bbox_t bedsim_state_bounding_box(const bedsim_movement_state_t *state, bool use_slide_offset);
bedsim_vec3_t bedsim_state_eye_position(const bedsim_movement_state_t *state);

bedsim_vec3_t bedsim_bb_clip_collide(bedsim_bbox_t stationary, bedsim_bbox_t moving,
                                      bedsim_vec3_t vel, bool one_way,
                                      bedsim_vec3_t *out_penetration);

bedsim_vec3_t bedsim_jump_impulse(bedsim_vec3_t vel, float jump_height, float yaw_deg, bool sprinting);

bedsim_sim_result_t bedsim_simulate(const bedsim_simulator_t *sim,
                                    bedsim_movement_state_t *state,
                                    const bedsim_input_state_t *input);

#ifdef __cplusplus
}
#endif

#endif /* CLIB_BEDSIM_H */
