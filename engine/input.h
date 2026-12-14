// SPDX-License-Identifier: MIT
#ifndef INPUT_H
#define INPUT_H
typedef struct {
    float throttle;
    float steer;
    float vertical;
    float look_yaw;
    float look_pitch;
    int boost;
    int brake;
    int toggle_mode;
    int toggle_cam;
    int mood_req;       /* -1 = none, 0/1/2 = select mood */
    int reset_req;
    int screenshot_req;
    int toggle_fpga_tiles;
    int cycle_fpga_preset;
    int toggle_hud;
    int toggle_presentation;
    int any_move_key;
    int quit;

    /* Ocean Drive E presenter & dashboard controls (DEM-01, DEM-02, DEM-05, VIS-14/16/19) */
    int ode_next_act;       /* PageDown / N */
    int ode_prev_act;       /* PageUp / B */
    int ode_restart_act;    /* Backspace */
    int ode_mode_req;       /* -1 = none, 0..4 = Modes A..E (F1..F5) */
    int ode_toggle_freeze;  /* Z */
    int ode_toggle_menu;    /* M */
    int ode_toggle_lang;    /* U / F6 */
    int ode_toggle_auto;    /* F7 */
    int ode_toggle_formula; /* F8 */
    int ode_menu_up;        /* discrete Up press */
    int ode_menu_down;      /* discrete Down press */
    int ode_menu_left;      /* discrete Left / '-' press */
    int ode_menu_right;     /* discrete Right / '+' / Enter press */
} InputState;

int input_init(int enable_tty);
void input_poll(InputState *st, float dt);
void input_cleanup(void);
#endif
