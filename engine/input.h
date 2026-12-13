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
} InputState;

int input_init(int enable_tty);
void input_poll(InputState *st, float dt);
void input_cleanup(void);
#endif
