// SPDX-License-Identifier: MIT
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "input.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#define MAX_EVDEV_FDS 32
#define TTY_HOLD_SEC  0.22f
#define LOOK_KEY_RATE 1.50f
#define MOUSE_SENS    0.0025f

#define INPUT_BITS_PER_LONG (sizeof(unsigned long) * 8u)
#define INPUT_NBITS(x) ((((unsigned)(x) - 1u) / INPUT_BITS_PER_LONG) + 1u)

static int test_bit(unsigned int bit, const unsigned long *arr, size_t max_bits) {
    if ((size_t)bit >= max_bits) {
        return 0;
    }
    return (int)((arr[bit / INPUT_BITS_PER_LONG] >> (bit % INPUT_BITS_PER_LONG)) & 1UL);
}

static volatile sig_atomic_t g_sig_quit = 0;

static void on_quit_signal(int sig) {
    (void)sig;
    g_sig_quit = 1;
}

typedef struct {
    int fds[MAX_EVDEV_FDS];
    int num_fds;
    uint8_t key_down[KEY_MAX + 1];

    int tty_active;
    struct termios orig_termios;
    int orig_stdin_flags;
    int sig_installed;

    /* Decay timers (seconds) for continuous actions over TTY */
    float t_fwd;
    float t_back;
    float t_left;
    float t_right;
    float t_up;
    float t_down;
    float t_brake;
    float t_look_up;
    float t_look_down;
    float t_look_left;
    float t_look_right;
} InputCtx;

static InputCtx g_in;
static int g_initialized = 0;

static void decay_timer(float *t, float dt) {
    if (*t > 0.0f) {
        *t -= dt;
        if (*t < 0.0f) {
            *t = 0.0f;
        }
    }
}

static void handle_csi_or_ss3(char prefix, const char *seq, int len,
                              int *toggle_mode, int *ode_next_act, int *ode_prev_act,
                              int *ode_mode_req, int *ode_menu_up, int *ode_menu_down,
                              int *ode_menu_left, int *ode_menu_right) {
    if (len <= 0) {
        return;
    }
    if (prefix == 'O') {
        switch (seq[0]) {
            case 'A': g_in.t_fwd   = TTY_HOLD_SEC; *ode_menu_up = 1; break;
            case 'B': g_in.t_back  = TTY_HOLD_SEC; *ode_menu_down = 1; break;
            case 'C': g_in.t_right = TTY_HOLD_SEC; *ode_menu_right = 1; break;
            case 'D': g_in.t_left  = TTY_HOLD_SEC; *ode_menu_left = 1; break;
            case 'P': *ode_mode_req = 0; break; /* F1 */
            case 'Q': *ode_mode_req = 1; break; /* F2 */
            case 'R': *ode_mode_req = 2; break; /* F3 */
            case 'S': *ode_mode_req = 3; break; /* F4 */
            default: break;
        }
        return;
    }
    if (prefix == '[') {
        if (len == 1) {
            switch (seq[0]) {
                case 'A': g_in.t_fwd   = TTY_HOLD_SEC; *ode_menu_up = 1; break;
                case 'B': g_in.t_back  = TTY_HOLD_SEC; *ode_menu_down = 1; break;
                case 'C': g_in.t_right = TTY_HOLD_SEC; *ode_menu_right = 1; break;
                case 'D': g_in.t_left  = TTY_HOLD_SEC; *ode_menu_left = 1; break;
                case 'Z': *toggle_mode = 1; break; /* Shift+Tab */
                default: break;
            }
        } else if (len >= 2 && seq[len - 1] == '~') {
            if (seq[0] == '5' && len == 2) {
                *ode_prev_act = 1; /* PageUp */
            } else if (seq[0] == '6' && len == 2) {
                *ode_next_act = 1; /* PageDown */
            } else if (len == 3 && seq[0] == '1' && seq[1] == '5') {
                *ode_mode_req = 4; /* F5 */
            }
        }
    }
}

int input_init(int enable_tty) {
    int i;
    struct sigaction sa;

    if (g_initialized) {
        input_cleanup();
    }

    memset(&g_in, 0, sizeof(g_in));
    for (i = 0; i < MAX_EVDEV_FDS; ++i) {
        g_in.fds[i] = -1;
    }
    g_sig_quit = 0;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_quit_signal;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGINT, &sa, NULL) == 0 && sigaction(SIGTERM, &sa, NULL) == 0) {
        g_in.sig_installed = 1;
    }

    for (i = 0; i < 32 && g_in.num_fds < MAX_EVDEV_FDS; ++i) {
        char path[32];
        int fd;
        unsigned long ev_bits[INPUT_NBITS(EV_MAX + 1)];
        int is_kbd = 0;
        int is_mouse = 0;

        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            /* Skip silently on EACCES/ENOENT or unavailable devices */
            continue;
        }

        memset(ev_bits, 0, sizeof(ev_bits));
        if (ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits) < 0) {
            close(fd);
            continue;
        }

        if (test_bit(EV_KEY, ev_bits, EV_MAX + 1)) {
            unsigned long key_bits[INPUT_NBITS(KEY_MAX + 1)];
            memset(key_bits, 0, sizeof(key_bits));
            if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(key_bits)), key_bits) >= 0) {
                if (test_bit(KEY_W, key_bits, KEY_MAX + 1) ||
                    test_bit(KEY_UP, key_bits, KEY_MAX + 1) ||
                    test_bit(KEY_PAGEDOWN, key_bits, KEY_MAX + 1)) {
                    is_kbd = 1;
                }
            }
        }

        if (test_bit(EV_REL, ev_bits, EV_MAX + 1)) {
            unsigned long rel_bits[INPUT_NBITS(REL_MAX + 1)];
            memset(rel_bits, 0, sizeof(rel_bits));
            if (ioctl(fd, EVIOCGBIT(EV_REL, sizeof(rel_bits)), rel_bits) >= 0) {
                if (test_bit(REL_X, rel_bits, REL_MAX + 1)) {
                    is_mouse = 1;
                }
            }
        }

        if (is_kbd || is_mouse) {
            g_in.fds[g_in.num_fds++] = fd;
        } else {
            close(fd);
        }
    }

    if (enable_tty && isatty(STDIN_FILENO)) {
        if (tcgetattr(STDIN_FILENO, &g_in.orig_termios) == 0) {
            struct termios raw = g_in.orig_termios;
            int flags = fcntl(STDIN_FILENO, F_GETFL, 0);

            raw.c_iflag &= ~(unsigned)(ICRNL | IXON);
            raw.c_lflag &= ~(unsigned)(ICANON | ECHO | IEXTEN);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;

            if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
                g_in.tty_active = 1;
                g_in.orig_stdin_flags = (flags >= 0) ? flags : 0;
                if (flags >= 0) {
                    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
                }
            }
        }
    }

    g_initialized = 1;
    return 0;
}

void input_poll(InputState *st, float dt) {
    int i;
    float decay_dt;
    float mouse_dx = 0.0f;
    float mouse_dy = 0.0f;
    int toggle_mode = 0;
    int toggle_cam = 0;
    int mood_req = -1;
    int reset_req = 0;
    int screenshot_req = 0;
    int toggle_fpga_tiles = 0;
    int cycle_fpga_preset = 0;
    int toggle_hud = 0;
    int toggle_presentation = 0;
    int quit = 0;
    int ode_next_act = 0;
    int ode_prev_act = 0;
    int ode_restart_act = 0;
    int ode_mode_req = -1;
    int ode_toggle_freeze = 0;
    int ode_toggle_menu = 0;
    int ode_toggle_lang = 0;
    int ode_toggle_auto = 0;
    int ode_toggle_formula = 0;
    int ode_menu_up = 0;
    int ode_menu_down = 0;
    int ode_menu_left = 0;
    int ode_menu_right = 0;

    if (!st) {
        return;
    }

    memset(st, 0, sizeof(*st));
    st->mood_req = -1;
    st->ode_mode_req = -1;

    if (!g_initialized) {
        return;
    }

    if (g_sig_quit) {
        quit = 1;
    }

    decay_dt = dt;
    if (decay_dt < 0.0f) {
        decay_dt = 0.0f;
    } else if (decay_dt > 0.25f) {
        decay_dt = 0.25f;
    }

    decay_timer(&g_in.t_fwd, decay_dt);
    decay_timer(&g_in.t_back, decay_dt);
    decay_timer(&g_in.t_left, decay_dt);
    decay_timer(&g_in.t_right, decay_dt);
    decay_timer(&g_in.t_up, decay_dt);
    decay_timer(&g_in.t_down, decay_dt);
    decay_timer(&g_in.t_brake, decay_dt);
    decay_timer(&g_in.t_look_up, decay_dt);
    decay_timer(&g_in.t_look_down, decay_dt);
    decay_timer(&g_in.t_look_left, decay_dt);
    decay_timer(&g_in.t_look_right, decay_dt);

    /* Poll Linux evdev devices */
    for (i = 0; i < g_in.num_fds; ++i) {
        int fd = g_in.fds[i];
        if (fd < 0) {
            continue;
        }
        for (;;) {
            struct input_event ev;
            ssize_t n = read(fd, &ev, sizeof(ev));
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                }
                close(fd);
                g_in.fds[i] = -1;
                break;
            }
            if (n == 0) {
                close(fd);
                g_in.fds[i] = -1;
                break;
            }
            if (n != (ssize_t)sizeof(ev)) {
                break;
            }

            if (ev.type == EV_KEY) {
                if (ev.code <= KEY_MAX) {
                    g_in.key_down[ev.code] = (ev.value != 0) ? 1u : 0u;
                }
                if (ev.value == 1) {
                    int ctrl = g_in.key_down[KEY_LEFTCTRL] || g_in.key_down[KEY_RIGHTCTRL];
                    switch (ev.code) {
                        case KEY_C:
                            if (ctrl) {
                                quit = 1;
                            } else {
                                toggle_mode = 1;
                            }
                            break;
                        case KEY_TAB: toggle_mode = 1; break;
                        case KEY_V:   toggle_cam = 1; break;
                        case KEY_1:   mood_req = 0; break;
                        case KEY_2:   mood_req = 1; break;
                        case KEY_3:   mood_req = 2; break;
                        case KEY_R:   reset_req = 1; break;
                        case KEY_P:   screenshot_req = 1; break;
                        case KEY_F:   toggle_fpga_tiles = 1; break;
                        case KEY_G:   cycle_fpga_preset = 1; break;
                        case KEY_H:   toggle_hud = 1; break;
                        case KEY_T:   toggle_presentation = 1; break;
                        case KEY_PAGEDOWN:
                        case KEY_N:   ode_next_act = 1; break;
                        case KEY_PAGEUP:
                        case KEY_B:   ode_prev_act = 1; break;
                        case KEY_BACKSPACE: ode_restart_act = 1; break;
                        case KEY_F1:  ode_mode_req = 0; break;
                        case KEY_F2:  ode_mode_req = 1; break;
                        case KEY_F3:  ode_mode_req = 2; break;
                        case KEY_F4:  ode_mode_req = 3; break;
                        case KEY_F5:  ode_mode_req = 4; break;
                        case KEY_Z:   ode_toggle_freeze = 1; break;
                        case KEY_M:   ode_toggle_menu = 1; break;
                        case KEY_U:
                        case KEY_F6:  ode_toggle_lang = 1; break;
                        case KEY_F7:  ode_toggle_auto = 1; break;
                        case KEY_F8:  ode_toggle_formula = 1; break;
                        case KEY_UP:    ode_menu_up = 1; break;
                        case KEY_DOWN:  ode_menu_down = 1; break;
                        case KEY_LEFT:
                        case KEY_MINUS: ode_menu_left = 1; break;
                        case KEY_RIGHT:
                        case KEY_EQUAL:
                        case KEY_ENTER: ode_menu_right = 1; break;
                        case KEY_X:
                        case KEY_ESC: quit = 1; break;
                        default: break;
                    }
                }
            } else if (ev.type == EV_REL) {
                if (ev.code == REL_X) {
                    mouse_dx += (float)ev.value;
                } else if (ev.code == REL_Y) {
                    mouse_dy += (float)ev.value;
                }
            }
        }
    }

    /* Poll raw TTY stdin if enabled */
    if (g_in.tty_active) {
        char buf[64];
        for (;;) {
            ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
            ssize_t idx;
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (n == 0) {
                break;
            }

            for (idx = 0; idx < n; ++idx) {
                unsigned char ch = (unsigned char)buf[idx];
                if (ch == 0x1b) {
                    char next_buf[16];
                    ssize_t avail = n - (idx + 1);
                    const char *tail = buf + idx + 1;
                    ssize_t extra = 0;

                    if (avail == 0) {
                        struct pollfd pfd;
                        pfd.fd = STDIN_FILENO;
                        pfd.events = POLLIN;
                        pfd.revents = 0;
                        if (poll(&pfd, 1, 15) > 0 && (pfd.revents & POLLIN)) {
                            extra = read(STDIN_FILENO, next_buf, sizeof(next_buf));
                            if (extra > 0) {
                                tail = next_buf;
                                avail = extra;
                            }
                        }
                    }

                    if (avail <= 0) {
                        quit = 1;
                    } else if (tail[0] == '[' || tail[0] == 'O') {
                        char prefix = tail[0];
                        ssize_t consumed = 1;
                        if (avail == 1) {
                            struct pollfd pfd;
                            pfd.fd = STDIN_FILENO;
                            pfd.events = POLLIN;
                            pfd.revents = 0;
                            if (poll(&pfd, 1, 15) > 0 && (pfd.revents & POLLIN)) {
                                char one[8];
                                ssize_t r2 = read(STDIN_FILENO, one, sizeof(one));
                                if (r2 > 0) {
                                    handle_csi_or_ss3(prefix, one, (int)r2, &toggle_mode,
                                                      &ode_next_act, &ode_prev_act, &ode_mode_req,
                                                      &ode_menu_up, &ode_menu_down,
                                                      &ode_menu_left, &ode_menu_right);
                                }
                            }
                        } else if (prefix == '[' && avail >= 2) {
                            ssize_t k = 1;
                            while (k < avail &&
                                   ((unsigned char)tail[k] < 0x40 ||
                                    (unsigned char)tail[k] > 0x7E)) {
                                ++k;
                            }
                            if (k < avail) {
                                handle_csi_or_ss3(prefix, tail + 1, (int)k, &toggle_mode,
                                                  &ode_next_act, &ode_prev_act, &ode_mode_req,
                                                  &ode_menu_up, &ode_menu_down,
                                                  &ode_menu_left, &ode_menu_right);
                                consumed = k + 1;
                            } else {
                                consumed = avail;
                            }
                        } else if (prefix == 'O' && avail >= 2) {
                            handle_csi_or_ss3(prefix, tail + 1, 1, &toggle_mode,
                                              &ode_next_act, &ode_prev_act, &ode_mode_req,
                                              &ode_menu_up, &ode_menu_down,
                                              &ode_menu_left, &ode_menu_right);
                            consumed = 2;
                        }
                        if (extra == 0) {
                            idx += consumed;
                        }
                    } else {
                        if (extra == 0) {
                            idx += 1;
                        }
                    }
                    continue;
                }

                switch (ch) {
                    case 0x03: /* Ctrl+C */
                        quit = 1;
                        break;
                    case 'w': case 'W': g_in.t_fwd        = TTY_HOLD_SEC; break;
                    case 's': case 'S': g_in.t_back       = TTY_HOLD_SEC; break;
                    case 'a': case 'A': g_in.t_left       = TTY_HOLD_SEC; break;
                    case 'd': case 'D': g_in.t_right      = TTY_HOLD_SEC; break;
                    case 'q': case 'Q': g_in.t_down       = TTY_HOLD_SEC; break;
                    case 'e': case 'E': g_in.t_up         = TTY_HOLD_SEC; break;
                    case ' ':           g_in.t_brake      = TTY_HOLD_SEC; break;
                    case 'i': case 'I': g_in.t_look_up    = TTY_HOLD_SEC; break;
                    case 'k': case 'K': g_in.t_look_down  = TTY_HOLD_SEC; break;
                    case 'j': case 'J': g_in.t_look_left  = TTY_HOLD_SEC; break;
                    case 'l': case 'L': g_in.t_look_right = TTY_HOLD_SEC; break;
                    case 'c': case 'C': case '\t': toggle_mode = 1; break;
                    case 'v': case 'V': toggle_cam = 1; break;
                    case '1':           mood_req = 0; break;
                    case '2':           mood_req = 1; break;
                    case '3':           mood_req = 2; break;
                    case 'r': case 'R': reset_req = 1; break;
                    case 'p': case 'P': screenshot_req = 1; break;
                    case 'f': case 'F': toggle_fpga_tiles = 1; break;
                    case 'g': case 'G': cycle_fpga_preset = 1; break;
                    case 'h': case 'H': toggle_hud = 1; break;
                    case 't': case 'T': toggle_presentation = 1; break;
                    case 'n': case 'N': ode_next_act = 1; break;
                    case 'b': case 'B': ode_prev_act = 1; break;
                    case 0x7f: case 0x08: ode_restart_act = 1; break;
                    case 'z': case 'Z': ode_toggle_freeze = 1; break;
                    case 'm': case 'M': ode_toggle_menu = 1; break;
                    case 'u': case 'U': ode_toggle_lang = 1; break;
                    case '-':           ode_menu_left = 1; break;
                    case '+': case '=': case '\r': case '\n': ode_menu_right = 1; break;
                    case 'x': case 'X': quit = 1; break;
                    default: break;
                }
            }
        }
    }

    {
        int fwd   = g_in.key_down[KEY_W] || g_in.key_down[KEY_UP]    || (g_in.t_fwd > 0.0f);
        int back  = g_in.key_down[KEY_S] || g_in.key_down[KEY_DOWN]  || (g_in.t_back > 0.0f);
        int left  = g_in.key_down[KEY_A] || g_in.key_down[KEY_LEFT]  || (g_in.t_left > 0.0f);
        int right = g_in.key_down[KEY_D] || g_in.key_down[KEY_RIGHT] || (g_in.t_right > 0.0f);
        int up    = g_in.key_down[KEY_E] || (g_in.t_up > 0.0f);
        int down  = g_in.key_down[KEY_Q] || (g_in.t_down > 0.0f);
        int l_up  = g_in.key_down[KEY_I] || (g_in.t_look_up > 0.0f);
        int l_dn  = g_in.key_down[KEY_K] || (g_in.t_look_down > 0.0f);
        int l_lt  = g_in.key_down[KEY_J] || (g_in.t_look_left > 0.0f);
        int l_rt  = g_in.key_down[KEY_L] || (g_in.t_look_right > 0.0f);

        st->throttle = (fwd ? 1.0f : 0.0f) - (back ? 1.0f : 0.0f);
        st->steer    = (right ? 1.0f : 0.0f) - (left ? 1.0f : 0.0f);
        st->vertical = (up ? 1.0f : 0.0f) - (down ? 1.0f : 0.0f);

        st->boost = (g_in.key_down[KEY_LEFTSHIFT] || g_in.key_down[KEY_RIGHTSHIFT]) ? 1 : 0;
        st->brake = (g_in.key_down[KEY_SPACE] || (g_in.t_brake > 0.0f)) ? 1 : 0;

        {
            float key_dt = (dt > 0.0f && dt < 0.25f) ? dt : 0.016f;
            float key_yaw   = ((l_rt ? 1.0f : 0.0f) - (l_lt ? 1.0f : 0.0f)) * LOOK_KEY_RATE * key_dt;
            float key_pitch = ((l_up ? 1.0f : 0.0f) - (l_dn ? 1.0f : 0.0f)) * LOOK_KEY_RATE * key_dt;
            st->look_yaw   = key_yaw + mouse_dx * MOUSE_SENS;
            st->look_pitch = key_pitch - mouse_dy * MOUSE_SENS;
        }

        st->toggle_mode    = toggle_mode;
        st->toggle_cam     = toggle_cam;
        st->mood_req       = mood_req;
        st->reset_req         = reset_req;
        st->screenshot_req    = screenshot_req;
        st->toggle_fpga_tiles = toggle_fpga_tiles;
        st->cycle_fpga_preset = cycle_fpga_preset;
        st->toggle_hud          = toggle_hud;
        st->toggle_presentation = toggle_presentation;
        st->quit              = quit;
        st->ode_next_act       = ode_next_act;
        st->ode_prev_act       = ode_prev_act;
        st->ode_restart_act    = ode_restart_act;
        st->ode_mode_req       = ode_mode_req;
        st->ode_toggle_freeze  = ode_toggle_freeze;
        st->ode_toggle_menu    = ode_toggle_menu;
        st->ode_toggle_lang    = ode_toggle_lang;
        st->ode_toggle_auto    = ode_toggle_auto;
        st->ode_toggle_formula = ode_toggle_formula;
        st->ode_menu_up        = ode_menu_up;
        st->ode_menu_down      = ode_menu_down;
        st->ode_menu_left      = ode_menu_left;
        st->ode_menu_right     = ode_menu_right;

        st->any_move_key = (st->throttle != 0.0f || st->steer != 0.0f ||
                            st->vertical != 0.0f || st->boost != 0 || st->brake != 0 ||
                            fabsf(st->look_yaw) > 1e-6f ||
                            fabsf(st->look_pitch) > 1e-6f) ? 1 : 0;
    }
}

void input_cleanup(void) {
    int i;

    if (!g_initialized) {
        return;
    }

    if (g_in.tty_active) {
        fcntl(STDIN_FILENO, F_SETFL, g_in.orig_stdin_flags);
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &g_in.orig_termios);
        g_in.tty_active = 0;
    }

    for (i = 0; i < g_in.num_fds; ++i) {
        if (g_in.fds[i] >= 0) {
            close(g_in.fds[i]);
            g_in.fds[i] = -1;
        }
    }
    g_in.num_fds = 0;

    if (g_in.sig_installed) {
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = SIG_DFL;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGINT, &sa, NULL);
        sigaction(SIGTERM, &sa, NULL);
        g_in.sig_installed = 0;
    }

    g_initialized = 0;
}
