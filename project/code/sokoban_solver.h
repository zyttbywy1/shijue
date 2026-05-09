#ifndef SOKOBAN_SOLVER_REWRITTEN_H
#define SOKOBAN_SOLVER_REWRITTEN_H

#include <stdint.h>

#define SOKOBAN_MAP_W      16u
#define SOKOBAN_MAP_H      12u
#define SOKOBAN_MAP_SIZE   (SOKOBAN_MAP_W * SOKOBAN_MAP_H)
#define SOKOBAN_MAX_BOXES  8u

/* Level cell encoding for sokoban_init(level_data). */
#define SOKOBAN_LD_EMPTY    0x00u
#define SOKOBAN_LD_WALL     0x01u
#define SOKOBAN_LD_TARGET   0x02u
#define SOKOBAN_LD_BOX      0x03u
#define SOKOBAN_LD_PLAYER   0x04u
#define SOKOBAN_LD_BOX_TGT  0x05u
#define SOKOBAN_LD_BOMB     0x06u

/* 8-direction output encoding: 0..7 = N,NE,E,SE,S,SW,W,NW. */
typedef enum {
    SOKOBAN_DIR_N  = 0,
    SOKOBAN_DIR_NE = 1,
    SOKOBAN_DIR_E  = 2,
    SOKOBAN_DIR_SE = 3,
    SOKOBAN_DIR_S  = 4,
    SOKOBAN_DIR_SW = 5,
    SOKOBAN_DIR_W  = 6,
    SOKOBAN_DIR_NW = 7
} sokoban_dir_t;

/* Common return codes for prepare/plan APIs. */
typedef enum {
    SOKOBAN_OK                    = 0,
    SOKOBAN_ERR_INVALID_ARG       = -1,
    SOKOBAN_ERR_PLAN_FAILED       = -2,
    SOKOBAN_ERR_ASSIGN_NOT_READY  = -3,
    SOKOBAN_ERR_STATIC_DEADLOCK   = -4
} sokoban_status_t;

void sokoban_init(const uint8_t *level_data);
int8_t sokoban_solver_prepare(void);
void sokoban_solver_update_state_ex(const uint8_t *box_pos, uint8_t box_count,
                                    uint8_t player_pos, uint8_t tgt_alive_mask);
void sokoban_solver_update_state(const uint8_t *box_pos, uint8_t box_count, uint8_t player_pos);
int8_t sokoban_solver_plan_next(uint8_t *next_dir);
int8_t sokoban_solver_solve_once(void);
int8_t sokoban_solve(void);
uint16_t sokoban_get_move_count(void);
uint8_t sokoban_get_move(uint16_t index);
uint8_t sokoban_get_bomb_phase_called(void);
uint8_t sokoban_get_bomb_phase_progressed(void);
uint8_t sokoban_get_last_bomb_detonate_pos(void);
uint8_t sokoban_get_solution_uses_bomb(void);
uint8_t sokoban_get_bomb_pos(uint8_t bi);
uint8_t sokoban_get_player_pos(void);
uint16_t sokoban_solve_bombs_only(void);
int8_t sokoban_plan_player_path(uint8_t start_pos, uint8_t end_pos);
uint8_t sokoban_get_bomb_det_count(void);
uint8_t sokoban_get_bomb_det_pos(uint8_t idx);
uint8_t sokoban_map_is_wall(uint8_t pos);
uint8_t sokoban_get_nb(void);
uint8_t sokoban_get_nt(void);
uint8_t sokoban_get_box_pos(uint8_t bi);
uint8_t sokoban_get_tgt_pos(uint8_t ti);
uint8_t sokoban_get_n_bombs(void);
void sokoban_force_assignment(const uint8_t *assign, uint8_t nb);

/* Backward-compatible wrappers. */
int8_t sokoban_prepare_global_assignment(void);
void sokoban_set_runtime_state(const uint8_t *box_pos, uint8_t box_count, uint8_t player_pos);
int8_t sokoban_plan_next_move(uint8_t *next_dir);

#endif