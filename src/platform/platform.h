/* platform.h - duenne SDL2-Huelle: Fenster, Eingabe, Zeit */
#ifndef TS_PLATFORM_H
#define TS_PLATFORM_H
#include <SDL.h>
#include <stdint.h>

typedef struct {
  SDL_Window *win;
  int width, height;
  int quit;
  int resized;                       /* im letzten Poll geaendert */
  uint8_t down[SDL_NUM_SCANCODES];   /* gehalten */
  uint8_t pressed[SDL_NUM_SCANCODES];/* in diesem Frame neu gedrueckt */
  int mouse_x, mouse_y;
  int mouse_dx, mouse_dy;
  int wheel;
  uint32_t mouse_down;               /* SDL_BUTTON_MASK */
  uint32_t mouse_pressed;
  int relative_mouse;
} ts_platform;

int  platform_init(ts_platform *p, const char *title, int w, int h, uint32_t extra_window_flags);
void platform_shutdown(ts_platform *p);
void platform_poll(ts_platform *p);
double platform_time(void);                 /* Sekunden seit Start */
void platform_set_relative_mouse(ts_platform *p, int on);

#define KEY_DOWN(p, sc)    ((p)->down[sc])
#define KEY_PRESSED(p, sc) ((p)->pressed[sc])

#endif
