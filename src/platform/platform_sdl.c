#include <stdio.h>
#include <string.h>
#include "platform/platform.h"

int platform_init(ts_platform *p, const char *title, int w, int h, uint32_t extra_flags) {
  memset(p, 0, sizeof *p);
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS) != 0) {
    fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
    return 0;
  }
  p->win = SDL_CreateWindow(title, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, w, h,
                            SDL_WINDOW_RESIZABLE | extra_flags);
  if (!p->win) {
    fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError());
    SDL_Quit();
    return 0;
  }
  SDL_GetWindowSize(p->win, &p->width, &p->height);
  return 1;
}

void platform_shutdown(ts_platform *p) {
  if (p->win) SDL_DestroyWindow(p->win);
  p->win = NULL;
  SDL_Quit();
}

void platform_poll(ts_platform *p) {
  memset(p->pressed, 0, sizeof p->pressed);
  p->mouse_dx = p->mouse_dy = 0;
  p->wheel = 0;
  p->mouse_pressed = 0;
  p->resized = 0;
  SDL_Event e;
  while (SDL_PollEvent(&e)) {
    switch (e.type) {
      case SDL_QUIT: p->quit = 1; break;
      case SDL_KEYDOWN:
        if (!e.key.repeat) { p->down[e.key.keysym.scancode] = 1; p->pressed[e.key.keysym.scancode] = 1; }
        break;
      case SDL_KEYUP: p->down[e.key.keysym.scancode] = 0; break;
      case SDL_MOUSEMOTION: p->mouse_dx += e.motion.xrel; p->mouse_dy += e.motion.yrel; break;
      case SDL_MOUSEWHEEL: p->wheel += e.wheel.y; break;
      case SDL_MOUSEBUTTONDOWN: p->mouse_pressed |= SDL_BUTTON(e.button.button); break;
      case SDL_WINDOWEVENT:
        if (e.window.event == SDL_WINDOWEVENT_SIZE_CHANGED || e.window.event == SDL_WINDOWEVENT_RESIZED) {
          SDL_GetWindowSize(p->win, &p->width, &p->height);
          p->resized = 1;
        }
        if (e.window.event == SDL_WINDOWEVENT_FOCUS_LOST) memset(p->down, 0, sizeof p->down);
        break;
    }
  }
  p->mouse_down = SDL_GetMouseState(&p->mouse_x, &p->mouse_y);
}

double platform_time(void) { return (double)SDL_GetPerformanceCounter() / (double)SDL_GetPerformanceFrequency(); }

void platform_set_relative_mouse(ts_platform *p, int on) {
  p->relative_mouse = on;
  SDL_SetRelativeMouseMode(on ? SDL_TRUE : SDL_FALSE);
}
