/* gl_renderer.c - OpenGL-3.3-Core-Backend (optional, drop-in fuer den Software-Renderer)
 *
 * Gleiche Pipeline wie der Software-Renderer:
 *   Mesh-Tabelle -> Szene/Pfad-Animation -> Vertex-Shader -> Clipping/Viewport/Culling (GPU)
 *   -> Fragment-Shader (HDR float RGBA32F) -> Auto-Exposure -> Tonemap/sRGB/Quantisierung
 *   -> UI-Overlay -> Present.
 * Abweichung: Dithering ist hier geordnet (Bayer 8x8) statt Floyd-Steinberg (Fehlerdiffusion
 * ist seriell und auf der GPU nicht sinnvoll). Bit-Tiefe, Tonemap, Debug-Modi identisch.
 * Keine Zusatzbibliothek noetig: GL-Funktionen werden per SDL_GL_GetProcAddress geladen. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stddef.h>
#include <SDL.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include "render/render.h"
#include "render/font.h"
#include "core/util.h"

/* ---------------- GL-Funktionen laden ---------------- */
#define GL_FUNCS(X) \
  X(PFNGLCREATESHADERPROC, glCreateShader) X(PFNGLSHADERSOURCEPROC, glShaderSource) \
  X(PFNGLCOMPILESHADERPROC, glCompileShader) X(PFNGLGETSHADERIVPROC, glGetShaderiv) \
  X(PFNGLGETSHADERINFOLOGPROC, glGetShaderInfoLog) X(PFNGLCREATEPROGRAMPROC, glCreateProgram) \
  X(PFNGLATTACHSHADERPROC, glAttachShader) X(PFNGLLINKPROGRAMPROC, glLinkProgram) \
  X(PFNGLGETPROGRAMIVPROC, glGetProgramiv) X(PFNGLGETPROGRAMINFOLOGPROC, glGetProgramInfoLog) \
  X(PFNGLDELETESHADERPROC, glDeleteShader) X(PFNGLDELETEPROGRAMPROC, glDeleteProgram) \
  X(PFNGLUSEPROGRAMPROC, glUseProgram) X(PFNGLGETUNIFORMLOCATIONPROC, glGetUniformLocation) \
  X(PFNGLUNIFORM1IPROC, glUniform1i) X(PFNGLUNIFORM1FPROC, glUniform1f) \
  X(PFNGLUNIFORM2FPROC, glUniform2f) X(PFNGLUNIFORM3FPROC, glUniform3f) \
  X(PFNGLUNIFORMMATRIX4FVPROC, glUniformMatrix4fv) \
  X(PFNGLGENVERTEXARRAYSPROC, glGenVertexArrays) X(PFNGLBINDVERTEXARRAYPROC, glBindVertexArray) \
  X(PFNGLDELETEVERTEXARRAYSPROC, glDeleteVertexArrays) \
  X(PFNGLGENBUFFERSPROC, glGenBuffers) X(PFNGLBINDBUFFERPROC, glBindBuffer) \
  X(PFNGLBUFFERDATAPROC, glBufferData) X(PFNGLDELETEBUFFERSPROC, glDeleteBuffers) \
  X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray) \
  X(PFNGLVERTEXATTRIBPOINTERPROC, glVertexAttribPointer) \
  X(PFNGLGENFRAMEBUFFERSPROC, glGenFramebuffers) X(PFNGLBINDFRAMEBUFFERPROC, glBindFramebuffer) \
  X(PFNGLFRAMEBUFFERTEXTURE2DPROC, glFramebufferTexture2D) \
  X(PFNGLCHECKFRAMEBUFFERSTATUSPROC, glCheckFramebufferStatus) \
  X(PFNGLDELETEFRAMEBUFFERSPROC, glDeleteFramebuffers) \
  X(PFNGLGENRENDERBUFFERSPROC, glGenRenderbuffers) X(PFNGLBINDRENDERBUFFERPROC, glBindRenderbuffer) \
  X(PFNGLRENDERBUFFERSTORAGEPROC, glRenderbufferStorage) \
  X(PFNGLFRAMEBUFFERRENDERBUFFERPROC, glFramebufferRenderbuffer) \
  X(PFNGLDELETERENDERBUFFERSPROC, glDeleteRenderbuffers) \
  X(PFNGLBLITFRAMEBUFFERPROC, glBlitFramebuffer) X(PFNGLGENERATEMIPMAPPROC, glGenerateMipmap) \
  X(PFNGLACTIVETEXTUREPROC, glActiveTexture)

#define glCreateShader glCreateShader_p
#define glShaderSource glShaderSource_p
#define glCompileShader glCompileShader_p
#define glGetShaderiv glGetShaderiv_p
#define glGetShaderInfoLog glGetShaderInfoLog_p
#define glCreateProgram glCreateProgram_p
#define glAttachShader glAttachShader_p
#define glLinkProgram glLinkProgram_p
#define glGetProgramiv glGetProgramiv_p
#define glGetProgramInfoLog glGetProgramInfoLog_p
#define glDeleteShader glDeleteShader_p
#define glDeleteProgram glDeleteProgram_p
#define glUseProgram glUseProgram_p
#define glGetUniformLocation glGetUniformLocation_p
#define glUniform1i glUniform1i_p
#define glUniform1f glUniform1f_p
#define glUniform2f glUniform2f_p
#define glUniform3f glUniform3f_p
#define glUniformMatrix4fv glUniformMatrix4fv_p
#define glGenVertexArrays glGenVertexArrays_p
#define glBindVertexArray glBindVertexArray_p
#define glDeleteVertexArrays glDeleteVertexArrays_p
#define glGenBuffers glGenBuffers_p
#define glBindBuffer glBindBuffer_p
#define glBufferData glBufferData_p
#define glDeleteBuffers glDeleteBuffers_p
#define glEnableVertexAttribArray glEnableVertexAttribArray_p
#define glVertexAttribPointer glVertexAttribPointer_p
#define glGenFramebuffers glGenFramebuffers_p
#define glBindFramebuffer glBindFramebuffer_p
#define glFramebufferTexture2D glFramebufferTexture2D_p
#define glCheckFramebufferStatus glCheckFramebufferStatus_p
#define glDeleteFramebuffers glDeleteFramebuffers_p
#define glGenRenderbuffers glGenRenderbuffers_p
#define glBindRenderbuffer glBindRenderbuffer_p
#define glRenderbufferStorage glRenderbufferStorage_p
#define glFramebufferRenderbuffer glFramebufferRenderbuffer_p
#define glDeleteRenderbuffers glDeleteRenderbuffers_p
#define glBlitFramebuffer glBlitFramebuffer_p
#define glGenerateMipmap glGenerateMipmap_p
#define glActiveTexture glActiveTexture_p
#define X(T, N) static T N##_p;
GL_FUNCS(X)
#undef X

static int load_gl(void) {
  int ok = 1;
#define X(T, N) N##_p = (T)SDL_GL_GetProcAddress(#N); if (!N##_p) { fprintf(stderr, "GL: Funktion %s fehlt\n", #N); ok = 0; }
  GL_FUNCS(X)
#undef X
  return ok;
}

/* ---------------- Shader ---------------- */
static const char *VS_SCENE =
"#version 330 core\n"
"layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm; layout(location=2) in vec2 aUV; layout(location=3) in vec3 aCol;\n"
"uniform mat4 uMVP, uMV, uModel, uNmW, uNmV;\n"
"out vec3 vWN, vVN, vWP, vCol; out vec2 vUV; out float vDist;\n"
"void main(){\n"
"  vec4 vp = uMV * vec4(aPos,1.0);\n"
"  gl_Position = uMVP * vec4(aPos,1.0);\n"
"  vWN = mat3(uNmW) * aNrm; vVN = mat3(uNmV) * aNrm;\n"
"  vWP = (uModel * vec4(aPos,1.0)).xyz; vCol = aCol; vUV = aUV; vDist = -vp.z;\n"
"}\n";

static const char *FS_SCENE =
"#version 330 core\n"
"in vec3 vWN, vVN, vWP, vCol; in vec2 vUV; in float vDist;\n"
"uniform int uMode, uUnlit, uHasTex, uZHeight;\n"
"uniform vec3 uTint, uLdir, uLcol, uLamb;\n"
"uniform vec2 uZNF; uniform vec2 uZH;\n"
"uniform float uFogD, uAlpha; uniform vec3 uFogC; uniform int uBlend;\n"
"uniform int uShadowOn; uniform mat4 uLightVP; uniform sampler2DShadow uShadow;\n"
"uniform sampler2D uTex;\n"
"out vec4 oCol;\n"
"void main(){\n"
"  float bs = gl_FrontFacing ? 1.0 : -1.0;\n"
"  vec3 c;\n"
"  if (uMode == 0) {\n"
"    vec3 alb = vCol * uTint;\n"
"    if (uHasTex != 0) alb *= texture(uTex, vUV).rgb;\n"
"    if (uUnlit != 0) c = alb;\n"
"    else {\n"
"      vec3 n = normalize(vWN) * bs; float d = max(dot(n, uLdir), 0.0);\n"
"      if (uShadowOn != 0 && d > 0.0) {\n"
"        vec4 sp = uLightVP * vec4(vWP + n * (0.06 + 0.12 * (1.0 - d)), 1.0);\n"
"        vec3 sc = sp.xyz * 0.5 + 0.5;\n"
"        float m = max(abs(sp.x), abs(sp.y));\n"
"        if (m < 1.0) {\n"
"          float sh = texture(uShadow, vec3(sc.xy, sc.z - 0.0002));\n"
"          d *= mix(sh, 1.0, clamp((m - 0.8) / 0.2, 0.0, 1.0));\n"
"        }\n"
"      }\n"
"      c = alb * (uLamb + uLcol * d);\n"
"    }\n"
"  } else if (uMode == 1) {\n"
"    float v;\n"
"    if (uZHeight != 0) v = (vWP.y - uZH.x) / (uZH.y - uZH.x);\n"
"    else v = 1.0 - (vDist - uZNF.x) / (uZNF.y - uZNF.x);\n"
"    c = vec3(clamp(v, 0.0, 1.0));\n"
"  } else if (uMode == 2) {\n"
"    float br = 0.25 + 0.75 / (1.0 + vDist * 0.03);\n"
"    c = vec3(0.55, 1.0, 0.65) * br;\n"
"  } else if (uMode == 3) { c = normalize(vVN) * bs * 0.5 + 0.5; }\n"
"  else { c = normalize(vWN) * bs * 0.5 + 0.5; }\n"
"  float oa = 1.0;\n"
"  if (uMode == 0) {\n"
"    if (uFogD > 0.0) c = mix(c, uFogC, 1.0 - exp(-uFogD * vDist));\n"
"    if (uBlend != 0) { oa = uAlpha; if (uHasTex != 0) oa *= texture(uTex, vUV).r; }\n"
"  }\n"
"  oCol = vec4(c, oa);\n"
"}\n";

static const char *VS_SHADOW =
"#version 330 core\n"
"layout(location=0) in vec3 aPos; uniform mat4 uMVP;\n"
"void main(){ gl_Position = uMVP * vec4(aPos, 1.0); }\n";
static const char *FS_SHADOW =
"#version 330 core\nvoid main(){}\n";

static const char *VS_QUAD =
"#version 330 core\n"
"out vec2 vUV;\n"
"void main(){ vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); vUV = p; gl_Position = vec4(p*2.0-1.0, 0.0, 1.0); }\n";

static const char *FS_LUM =
"#version 330 core\n"
"in vec2 vUV; uniform sampler2D uHdr; out float oLog;\n"
"void main(){ vec3 c = textureLod(uHdr, vUV, 2.0).rgb; float l = dot(c, vec3(0.2126,0.7152,0.0722)); oLog = log(l + 1e-4); }\n";

static const char *FS_POST =
"#version 330 core\n"
"in vec2 vUV; uniform sampler2D uHdr; uniform int uHdrMode, uTonemap, uDither; uniform float uExposure, uLevels;\n"
"out vec4 oCol;\n"
"float bayer8(ivec2 p){ int x=p.x&7, y=p.y&7; int a=x^y;\n"
"  int v=((a&1)<<5)|((y&1)<<4)|((a&2)<<2)|((y&2)<<1)|((a&4)>>1)|((y&4)>>2); return (float(v)+0.5)/64.0; }\n"
"vec3 srgb(vec3 x){ x=clamp(x,0.0,1.0); return mix(12.92*x, 1.055*pow(x, vec3(1.0/2.4))-0.055, step(0.0031308, x)); }\n"
"vec3 tonemap(vec3 x){ x=max(x,0.0);\n"
"  if (uTonemap==0) return min(x,1.0);\n"
"  if (uTonemap==1) return x/(1.0+x);\n"
"  return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14),0.0,1.0); }\n"
"void main(){\n"
"  vec3 c = texelFetch(uHdr, ivec2(gl_FragCoord.xy), 0).rgb;\n"
"  vec3 v = (uHdrMode != 0) ? srgb(tonemap(c * uExposure)) : clamp(c, 0.0, 1.0);\n"
"  float t = (uDither != 0) ? bayer8(ivec2(gl_FragCoord.xy)) - 0.5 : 0.0;\n"
"  vec3 q = floor(v * uLevels + t + 0.5); q = clamp(q, 0.0, uLevels) / uLevels;\n"
"  oCol = vec4(q, 1.0);\n"
"}\n";

static const char *VS_UI =
"#version 330 core\n"
"layout(location=0) in vec2 aPos; layout(location=1) in vec2 aUV; layout(location=2) in vec4 aCol;\n"
"uniform vec2 uScreen; out vec2 vUV; out vec4 vCol;\n"
"void main(){ gl_Position = vec4(aPos.x/uScreen.x*2.0-1.0, 1.0-aPos.y/uScreen.y*2.0, 0.0, 1.0); vUV=aUV; vCol=aCol; }\n";

static const char *FS_UI =
"#version 330 core\n"
"in vec2 vUV; in vec4 vCol; uniform sampler2D uFont; out vec4 oCol;\n"
"void main(){ float a = texture(uFont, vUV).r; oCol = vec4(vCol.rgb, vCol.a * a); }\n";

/* ---------------- Datentypen ---------------- */
typedef struct { int valid; GLuint vao, vbo, ebo; GLsizei nidx; vec3 bmin, bmax; } gl_mesh;
typedef struct { int valid; GLuint id; } gl_tex;
typedef struct { float x, y, u, v, r, g, b, a; } ui_vert;

struct ts_renderer {
  SDL_Window *win; SDL_GLContext ctx;
  int W, H;
  GLuint prog_scene, prog_lum, prog_post, prog_ui, prog_shadow;
  GLuint sm_tex, sm_fbo; GLint sh_mvp, s_shon, s_lvp, s_shadow;
  GLuint vao_empty;
  GLuint hdr_tex, depth_rb, hdr_fbo;
  GLuint lum_tex, lum_fbo;
  GLuint fin_tex, fin_fbo;
  GLuint font_tex, ui_vao, ui_vbo;
  gl_mesh *meshes; int nmeshes, capmeshes;
  gl_tex *texs; int ntexs, captexs;
  ui_vert *uiv; size_t nuiv, capuiv;
  float exposure; int exposure_init;
  int st_in, st_drawn;
  /* Uniform-Orte */
  GLint s_mvp, s_mv, s_model, s_nmw, s_nmv, s_mode, s_unlit, s_hastex, s_zheight, s_tint, s_ldir, s_lcol, s_lamb, s_znf, s_zh, s_tex, s_fogd, s_fogc, s_alpha, s_blend;
};

#define LUM_SZ 64
#define SM_SZ 2048

static GLuint compile(GLenum type, const char *src) {
  GLuint s = glCreateShader(type);
  glShaderSource(s, 1, &src, NULL); glCompileShader(s);
  GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) { char log[2048]; glGetShaderInfoLog(s, sizeof log, NULL, log); fprintf(stderr, "GLSL-Fehler: %s\n", log); glDeleteShader(s); return 0; }
  return s;
}
static GLuint make_prog(const char *vs, const char *fs) {
  GLuint v = compile(GL_VERTEX_SHADER, vs), f = compile(GL_FRAGMENT_SHADER, fs);
  if (!v || !f) return 0;
  GLuint p = glCreateProgram();
  glAttachShader(p, v); glAttachShader(p, f); glLinkProgram(p);
  glDeleteShader(v); glDeleteShader(f);
  GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (!ok) { char log[2048]; glGetProgramInfoLog(p, sizeof log, NULL, log); fprintf(stderr, "GL-Link-Fehler: %s\n", log); return 0; }
  return p;
}

static void make_targets(ts_renderer *r, int w, int h) {
  r->W = w; r->H = h;
  if (r->hdr_tex) { glDeleteTextures(1, &r->hdr_tex); glDeleteRenderbuffers(1, &r->depth_rb); glDeleteFramebuffers(1, &r->hdr_fbo); glDeleteTextures(1, &r->fin_tex); glDeleteFramebuffers(1, &r->fin_fbo); }
  glGenTextures(1, &r->hdr_tex); glBindTexture(GL_TEXTURE_2D, r->hdr_tex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, w, h, 0, GL_RGBA, GL_FLOAT, NULL);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glGenRenderbuffers(1, &r->depth_rb); glBindRenderbuffer(GL_RENDERBUFFER, r->depth_rb);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
  glGenFramebuffers(1, &r->hdr_fbo); glBindFramebuffer(GL_FRAMEBUFFER, r->hdr_fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->hdr_tex, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, r->depth_rb);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) fprintf(stderr, "GL: HDR-Framebuffer unvollstaendig\n");

  glGenTextures(1, &r->fin_tex); glBindTexture(GL_TEXTURE_2D, r->fin_tex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenFramebuffers(1, &r->fin_fbo); glBindFramebuffer(GL_FRAMEBUFFER, r->fin_fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->fin_tex, 0);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

static void make_font_atlas(ts_renderer *r) {
  /* 96 Zellen (95 Glyphen + 1 voll gefuellte Zelle fuer Rechtecke), je 7x12, R8 */
  int aw = 96 * TS_FONT_W, ah = TS_FONT_H;
  unsigned char *px = ts_xcalloc((size_t)aw * ah, 1);
  for (int g = 0; g < 95; g++)
    for (int row = 0; row < TS_FONT_H; row++)
      for (int col = 0; col < TS_FONT_W; col++)
        if (ts_font[g][row] & (1 << (TS_FONT_W - 1 - col))) px[(size_t)row * aw + g * TS_FONT_W + col] = 255;
  for (int row = 0; row < TS_FONT_H; row++) for (int col = 0; col < TS_FONT_W; col++) px[(size_t)row * aw + 95 * TS_FONT_W + col] = 255;
  glGenTextures(1, &r->font_tex); glBindTexture(GL_TEXTURE_2D, r->font_tex);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, aw, ah, 0, GL_RED, GL_UNSIGNED_BYTE, px);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  free(px);
}

/* ---------------- Backend ---------------- */
static ts_renderer *gl_create(void *win, int w, int h) {
  ts_renderer *r = ts_xcalloc(1, sizeof *r);
  r->win = (SDL_Window *)win;
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
  r->ctx = SDL_GL_CreateContext(r->win);
  if (!r->ctx) { fprintf(stderr, "SDL_GL_CreateContext: %s\n", SDL_GetError()); free(r); return NULL; }
  SDL_GL_SetSwapInterval(1);
  if (!load_gl()) { SDL_GL_DeleteContext(r->ctx); free(r); return NULL; }
  fprintf(stderr, "OpenGL: %s | %s\n", (const char *)glGetString(GL_RENDERER), (const char *)glGetString(GL_VERSION));
  r->prog_scene = make_prog(VS_SCENE, FS_SCENE);
  r->prog_lum = make_prog(VS_QUAD, FS_LUM);
  r->prog_post = make_prog(VS_QUAD, FS_POST);
  r->prog_ui = make_prog(VS_UI, FS_UI);
  r->prog_shadow = make_prog(VS_SHADOW, FS_SHADOW);
  if (!r->prog_scene || !r->prog_lum || !r->prog_post || !r->prog_ui || !r->prog_shadow) { SDL_GL_DeleteContext(r->ctx); free(r); return NULL; }
  GLuint p = r->prog_scene;
#define U(f, n) r->f = glGetUniformLocation(p, n)
  U(s_mvp, "uMVP"); U(s_mv, "uMV"); U(s_model, "uModel"); U(s_nmw, "uNmW"); U(s_nmv, "uNmV");
  U(s_mode, "uMode"); U(s_unlit, "uUnlit"); U(s_hastex, "uHasTex"); U(s_zheight, "uZHeight");
  U(s_tint, "uTint"); U(s_ldir, "uLdir"); U(s_lcol, "uLcol"); U(s_lamb, "uLamb"); U(s_znf, "uZNF"); U(s_zh, "uZH"); U(s_tex, "uTex"); U(s_fogd, "uFogD"); U(s_fogc, "uFogC"); U(s_alpha, "uAlpha"); U(s_blend, "uBlend"); U(s_shon, "uShadowOn"); U(s_lvp, "uLightVP"); U(s_shadow, "uShadow");
  r->sh_mvp = glGetUniformLocation(r->prog_shadow, "uMVP");
#undef U
  glGenVertexArrays(1, &r->vao_empty);
  /* Schattenkarte: Tiefentextur mit Hardware-PCF */
  glGenTextures(1, &r->sm_tex); glBindTexture(GL_TEXTURE_2D, r->sm_tex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, SM_SZ, SM_SZ, 0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
  { float one[4] = {1, 1, 1, 1}; glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, one); }
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
  glGenFramebuffers(1, &r->sm_fbo); glBindFramebuffer(GL_FRAMEBUFFER, r->sm_fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, r->sm_tex, 0);
  glDrawBuffer(GL_NONE); glReadBuffer(GL_NONE);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) fprintf(stderr, "GL: Schatten-Framebuffer unvollstaendig\n");
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  make_targets(r, w, h);
  /* Luminanz-Ziel */
  glGenTextures(1, &r->lum_tex); glBindTexture(GL_TEXTURE_2D, r->lum_tex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, LUM_SZ, LUM_SZ, 0, GL_RED, GL_FLOAT, NULL);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenFramebuffers(1, &r->lum_fbo); glBindFramebuffer(GL_FRAMEBUFFER, r->lum_fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->lum_tex, 0);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  make_font_atlas(r);
  glGenVertexArrays(1, &r->ui_vao); glGenBuffers(1, &r->ui_vbo);
  glBindVertexArray(r->ui_vao); glBindBuffer(GL_ARRAY_BUFFER, r->ui_vbo);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(ui_vert), (void *)0);
  glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(ui_vert), (void *)8);
  glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(ui_vert), (void *)16);
  glBindVertexArray(0);
  return r;
}

static void gl_destroy(ts_renderer *r) {
  if (!r) return;
  for (int i = 0; i < r->nmeshes; i++) if (r->meshes[i].valid) { glDeleteVertexArrays(1, &r->meshes[i].vao); glDeleteBuffers(1, &r->meshes[i].vbo); glDeleteBuffers(1, &r->meshes[i].ebo); }
  for (int i = 0; i < r->ntexs; i++) if (r->texs[i].valid) glDeleteTextures(1, &r->texs[i].id);
  glDeleteProgram(r->prog_scene); glDeleteProgram(r->prog_lum); glDeleteProgram(r->prog_post); glDeleteProgram(r->prog_ui); glDeleteProgram(r->prog_shadow); glDeleteTextures(1, &r->sm_tex); glDeleteFramebuffers(1, &r->sm_fbo);
  SDL_GL_DeleteContext(r->ctx);
  free(r->meshes); free(r->texs); free(r->uiv); free(r);
}

static void gl_resize(ts_renderer *r, int w, int h) { if (w > 0 && h > 0 && (w != r->W || h != r->H)) make_targets(r, w, h); }

static ts_mesh_id gl_mesh_create(ts_renderer *r, const ts_mesh_desc *d) {
  int id = -1;
  for (int i = 0; i < r->nmeshes; i++) if (!r->meshes[i].valid) { id = i; break; }
  if (id < 0) {
    if (r->nmeshes >= r->capmeshes) { r->capmeshes = r->capmeshes ? r->capmeshes * 2 : 64; r->meshes = ts_xrealloc(r->meshes, (size_t)r->capmeshes * sizeof(gl_mesh)); }
    id = r->nmeshes++;
  }
  gl_mesh *m = &r->meshes[id]; memset(m, 0, sizeof *m);
  m->valid = 1; m->nidx = (GLsizei)d->nindices;
  m->bmin = v3(1e30f, 1e30f, 1e30f); m->bmax = v3(-1e30f, -1e30f, -1e30f);
  for (uint32_t i = 0; i < d->nverts; i++) {
    vec3 p = d->verts[i].pos;
    m->bmin = v3(fminf(m->bmin.x, p.x), fminf(m->bmin.y, p.y), fminf(m->bmin.z, p.z));
    m->bmax = v3(fmaxf(m->bmax.x, p.x), fmaxf(m->bmax.y, p.y), fmaxf(m->bmax.z, p.z));
  }
  glGenVertexArrays(1, &m->vao); glGenBuffers(1, &m->vbo); glGenBuffers(1, &m->ebo);
  glBindVertexArray(m->vao);
  glBindBuffer(GL_ARRAY_BUFFER, m->vbo);
  glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(d->nverts * sizeof(ts_vertex)), d->verts, GL_STATIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m->ebo);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(d->nindices * sizeof(uint32_t)), d->indices, GL_STATIC_DRAW);
  glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(ts_vertex), (void *)offsetof(ts_vertex, pos));
  glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(ts_vertex), (void *)offsetof(ts_vertex, normal));
  glEnableVertexAttribArray(2); glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(ts_vertex), (void *)offsetof(ts_vertex, uv));
  glEnableVertexAttribArray(3); glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, sizeof(ts_vertex), (void *)offsetof(ts_vertex, color));
  glBindVertexArray(0);
  return id;
}

static void gl_mesh_destroy(ts_renderer *r, ts_mesh_id id) {
  if (id < 0 || id >= r->nmeshes || !r->meshes[id].valid) return;
  gl_mesh *m = &r->meshes[id];
  glDeleteVertexArrays(1, &m->vao); glDeleteBuffers(1, &m->vbo); glDeleteBuffers(1, &m->ebo);
  m->valid = 0;
}

static ts_tex_id gl_texture_create(ts_renderer *r, const ts_texture_desc *d) {
  int id = -1;
  for (int i = 0; i < r->ntexs; i++) if (!r->texs[i].valid) { id = i; break; }
  if (id < 0) {
    if (r->ntexs >= r->captexs) { r->captexs = r->captexs ? r->captexs * 2 : 32; r->texs = ts_xrealloc(r->texs, (size_t)r->captexs * sizeof(gl_tex)); }
    id = r->ntexs++;
  }
  gl_tex *t = &r->texs[id]; t->valid = 1;
  glGenTextures(1, &t->id); glBindTexture(GL_TEXTURE_2D, t->id);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB32F, d->w, d->h, 0, GL_RGB, GL_FLOAT, d->rgb);
  glGenerateMipmap(GL_TEXTURE_2D);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
  return id;
}

static void gl_texture_destroy(ts_renderer *r, ts_tex_id id) {
  if (id < 0 || id >= r->ntexs || !r->texs[id].valid) return;
  glDeleteTextures(1, &r->texs[id].id); r->texs[id].valid = 0;
}

static void gl_stats(ts_renderer *r, int *tin, int *tdrawn, float *ex) {
  if (tin) *tin = r->st_in;
  if (tdrawn) *tdrawn = r->st_drawn;
  if (ex) *ex = r->exposure;
}

static int outcode(vec4 c) {
  int o = 0;
  o |= (c.x < -c.w) ? 1 : 0; o |= (c.x > c.w) ? 2 : 0;
  o |= (c.y < -c.w) ? 4 : 0; o |= (c.y > c.w) ? 8 : 0;
  o |= (c.z < -c.w) ? 16 : 0; o |= (c.z > c.w) ? 32 : 0;
  return o;
}

static void ui_push_quad(ts_renderer *r, float x, float y, float w, float h, float u0, float v0, float u1, float v1, float cr, float cg, float cb, float ca) {
  if (r->nuiv + 6 > r->capuiv) { r->capuiv = r->capuiv ? r->capuiv * 2 : 8192; r->uiv = ts_xrealloc(r->uiv, r->capuiv * sizeof(ui_vert)); }
  ui_vert *q = &r->uiv[r->nuiv]; r->nuiv += 6;
  ui_vert a = {x, y, u0, v0, cr, cg, cb, ca}, b = {x + w, y, u1, v0, cr, cg, cb, ca};
  ui_vert c = {x + w, y + h, u1, v1, cr, cg, cb, ca}, d = {x, y + h, u0, v1, cr, cg, cb, ca};
  q[0] = a; q[1] = b; q[2] = c; q[3] = a; q[4] = c; q[5] = d;
}

static void ui_text(ts_renderer *r, const ts_ui_cmd *c, int ox, int oy, float cr, float cg, float cb, float a) {
  int sc = c->scale > 0 ? c->scale : 1;
  int x = (int)c->x + ox, y = (int)c->y + oy, cx = x;
  const float aw = 96.0f * TS_FONT_W, e = 0.02f;
  for (const char *s = c->text; s && *s; s++) {
    if (*s == '\n') { cx = x; y += TS_FONT_H * sc; continue; }
    int ch = (unsigned char)*s;
    if (ch < 32 || ch > 126) ch = '?';
    int g = ch - 32;
    if (ch != ' ')
      ui_push_quad(r, (float)cx, (float)y, (float)(TS_FONT_W * sc), (float)(TS_FONT_H * sc),
                   (g * TS_FONT_W + e) / aw, 0.0f, ((g + 1) * TS_FONT_W - e) / aw, 1.0f, cr, cg, cb, a);
    cx += TS_FONT_W * sc;
  }
}

static void gl_render(ts_renderer *r, const ts_scene *scene, const ts_render_settings *s) {
  int W = r->W, H = r->H;
  int hdr = (s->view_mode == TS_VIEW_TEXTURED);
  r->st_in = r->st_drawn = 0;

  /* ---- Schattenkarte ---- */
  int shadow_on = s->shadows && hdr && scene->shadow_radius > 1.0f && M4(scene->camera.proj, 3, 3) == 0.0f;
  mat4 lvp = m4_identity();
  if (shadow_on) {
    float R = scene->shadow_radius, k = SM_SZ / (2.0f * R), texel = 1.0f / k;
    vec3 L = v3_norm(scene->light.dir);
    vec3 up = fabsf(L.y) > 0.95f ? v3(1, 0, 0) : v3(0, 1, 0);
    vec3 Lr = v3_norm(v3_cross(up, L)), Lu = v3_cross(L, Lr);
    vec3 cen = scene->shadow_center;
    float cx = floorf(v3_dot(cen, Lr) / texel) * texel, cy = floorf(v3_dot(cen, Lu) / texel) * texel, cz = v3_dot(cen, L);
    cen = v3_add(v3_add(v3_scale(Lr, cx), v3_scale(Lu, cy)), v3_scale(L, cz));
    memset(&lvp, 0, sizeof lvp);
    M4(lvp, 0, 0) = Lr.x / R; M4(lvp, 0, 1) = Lr.y / R; M4(lvp, 0, 2) = Lr.z / R; M4(lvp, 0, 3) = -v3_dot(cen, Lr) / R;
    M4(lvp, 1, 0) = Lu.x / R; M4(lvp, 1, 1) = Lu.y / R; M4(lvp, 1, 2) = Lu.z / R; M4(lvp, 1, 3) = -v3_dot(cen, Lu) / R;
    M4(lvp, 2, 0) = -L.x / (4 * R); M4(lvp, 2, 1) = -L.y / (4 * R); M4(lvp, 2, 2) = -L.z / (4 * R); M4(lvp, 2, 3) = v3_dot(cen, L) / (4 * R);
    M4(lvp, 3, 3) = 1.0f;
    glBindFramebuffer(GL_FRAMEBUFFER, r->sm_fbo);
    glViewport(0, 0, SM_SZ, SM_SZ);
    glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LESS);
    glClearDepth(1.0); glClear(GL_DEPTH_BUFFER_BIT);
    glDisable(GL_CULL_FACE); glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.0f, 4.0f);
    glUseProgram(r->prog_shadow);
    for (int ii = 0; ii < scene->ninstances; ii++) {
      const ts_instance *in = &scene->instances[ii];
      if (!(in->flags & TS_INST_VISIBLE) || (in->flags & (TS_INST_UNLIT | TS_INST_BLEND | TS_INST_NO_SHADOW))) continue;
      if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
      const gl_mesh *m = &r->meshes[in->mesh];
      mat4 model = in->transform;
      if (in->path) model = m4_mul(ts_path_eval(in->path, scene->time + in->time_offset), model);
      mat4 mvp = m4_mul(lvp, model);
      int all = 0x3F;
      for (int q = 0; q < 8 && all; q++) {
        vec3 corner = v3((q & 1) ? m->bmax.x : m->bmin.x, (q & 2) ? m->bmax.y : m->bmin.y, (q & 4) ? m->bmax.z : m->bmin.z);
        all &= outcode(m4_mul_v4(mvp, v4_from3(corner, 1.0f)));
      }
      if (all) continue;
      glUniformMatrix4fv(r->sh_mvp, 1, GL_FALSE, mvp.m);
      glBindVertexArray(m->vao);
      glDrawElements(GL_TRIANGLES, m->nidx, GL_UNSIGNED_INT, 0);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
  }

  /* ---- Szene -> HDR-Target ---- */
  glBindFramebuffer(GL_FRAMEBUFFER, r->hdr_fbo);
  glViewport(0, 0, W, H);
  float bg[3];
  switch (s->view_mode) {
    case TS_VIEW_TEXTURED: bg[0] = scene->light.sky_color.x; bg[1] = scene->light.sky_color.y; bg[2] = scene->light.sky_color.z; break;
    case TS_VIEW_WIREFRAME: bg[0] = 0.01f; bg[1] = 0.01f; bg[2] = 0.02f; break;
    case TS_VIEW_ZBUFFER: bg[0] = bg[1] = bg[2] = 0.0f; break;
    default: bg[0] = bg[1] = bg[2] = 0.08f;
  }
  glDisable(GL_BLEND);
  glClearColor(bg[0], bg[1], bg[2], 1.0f);
  glClearDepth(1.0);
  glDepthMask(GL_TRUE);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LESS);
  glEnable(GL_CULL_FACE); glCullFace(GL_BACK); glFrontFace(GL_CCW);
  glPolygonMode(GL_FRONT_AND_BACK, s->view_mode == TS_VIEW_WIREFRAME ? GL_LINE : GL_FILL);

  glUseProgram(r->prog_scene);
  glUniform1i(r->s_mode, (int)s->view_mode);
  glUniform1i(r->s_zheight, s->zbuf_height_mode);
  glUniform2f(r->s_znf, s->zbuf_near_far[0], s->zbuf_near_far[1]);
  glUniform2f(r->s_zh, s->zbuf_min_h, s->zbuf_max_h);
  vec3 ld = v3_norm(scene->light.dir);
  glUniform3f(r->s_ldir, ld.x, ld.y, ld.z);
  glUniform3f(r->s_lcol, scene->light.color.x, scene->light.color.y, scene->light.color.z);
  glUniform3f(r->s_lamb, scene->light.ambient.x, scene->light.ambient.y, scene->light.ambient.z);
  glUniform1i(r->s_tex, 0);
  glUniform1i(r->s_shadow, 1);
  glUniform1i(r->s_shon, shadow_on);
  glUniformMatrix4fv(r->s_lvp, 1, GL_FALSE, lvp.m);
  glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, r->sm_tex);
  glActiveTexture(GL_TEXTURE0);
  int ortho = (M4(scene->camera.proj, 3, 3) != 0.0f);
  glUniform1f(r->s_fogd, (hdr && !ortho) ? scene->fog_density : 0.0f);
  glUniform3f(r->s_fogc, scene->fog_color.x, scene->fog_color.y, scene->fog_color.z);

  for (int pass = 0; pass < 2; pass++) {
  if (pass == 1) { glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA); glDepthMask(GL_FALSE); }
  for (int ii = 0; ii < scene->ninstances; ii++) {
    const ts_instance *in = &scene->instances[ii];
    if (!(in->flags & TS_INST_VISIBLE)) continue;
    if (((in->flags & TS_INST_BLEND) != 0) != (pass == 1)) continue;
    glUniform1i(r->s_blend, pass == 1 && hdr); glUniform1f(r->s_alpha, in->alpha);
    if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
    const gl_mesh *m = &r->meshes[in->mesh];
    mat4 model = in->transform;
    if (in->path) model = m4_mul(ts_path_eval(in->path, scene->time + in->time_offset), model);
    mat4 mv = m4_mul(scene->camera.view, model);
    mat4 mvp = m4_mul(scene->camera.proj, mv);
    /* Instanz-Culling (wie im Software-Renderer) */
    int all = 0x3F;
    for (int k = 0; k < 8 && all; k++) {
      vec3 corner = v3((k & 1) ? m->bmax.x : m->bmin.x, (k & 2) ? m->bmax.y : m->bmin.y, (k & 4) ? m->bmax.z : m->bmin.z);
      all &= outcode(m4_mul_v4(mvp, v4_from3(corner, 1.0f)));
    }
    r->st_in += m->nidx / 3;
    if (all) continue;
    r->st_drawn += m->nidx / 3;
    mat4 nw = m4_normal_matrix(model), nv = m4_normal_matrix(mv);
    glUniformMatrix4fv(r->s_mvp, 1, GL_FALSE, mvp.m);
    glUniformMatrix4fv(r->s_mv, 1, GL_FALSE, mv.m);
    glUniformMatrix4fv(r->s_model, 1, GL_FALSE, model.m);
    glUniformMatrix4fv(r->s_nmw, 1, GL_FALSE, nw.m);
    glUniformMatrix4fv(r->s_nmv, 1, GL_FALSE, nv.m);
    glUniform3f(r->s_tint, in->tint.x, in->tint.y, in->tint.z);
    glUniform1i(r->s_unlit, (in->flags & TS_INST_UNLIT) != 0);
    int has = (in->texture >= 0 && in->texture < r->ntexs && r->texs[in->texture].valid);
    glUniform1i(r->s_hastex, has);
    if (has) glBindTexture(GL_TEXTURE_2D, r->texs[in->texture].id);
    if (in->flags & TS_INST_DOUBLE_SIDED) glDisable(GL_CULL_FACE); else glEnable(GL_CULL_FACE);
    glBindVertexArray(m->vao);
    glDrawElements(GL_TRIANGLES, m->nidx, GL_UNSIGNED_INT, 0);
  }
  }
  glDisable(GL_BLEND); glDepthMask(GL_TRUE);
  glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
  glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);

  /* ---- Auto-Exposure ---- */
  glBindVertexArray(r->vao_empty);
  if (hdr) {
    if (s->auto_exposure) {
      glBindTexture(GL_TEXTURE_2D, r->hdr_tex);
      glGenerateMipmap(GL_TEXTURE_2D);
      glBindFramebuffer(GL_FRAMEBUFFER, r->lum_fbo);
      glViewport(0, 0, LUM_SZ, LUM_SZ);
      glUseProgram(r->prog_lum);
      glUniform1i(glGetUniformLocation(r->prog_lum, "uHdr"), 0);
      glDrawArrays(GL_TRIANGLES, 0, 3);
      static float buf[LUM_SZ * LUM_SZ];
      glBindTexture(GL_TEXTURE_2D, r->lum_tex);
      glGetTexImage(GL_TEXTURE_2D, 0, GL_RED, GL_FLOAT, buf);
      double sum = 0; for (int i = 0; i < LUM_SZ * LUM_SZ; i++) sum += buf[i];
      float avg = expf((float)(sum / (LUM_SZ * LUM_SZ)));
      float wanted = ts_clampf(s->exposure_target / ts_maxf(avg, 1e-4f), 0.03f, 30.0f);
      if (!r->exposure_init) { r->exposure = wanted; r->exposure_init = 1; }
      else r->exposure += (wanted - r->exposure) * (1.0f - expf(-s->exposure_speed * scene->dt));
    } else { r->exposure = s->exposure; r->exposure_init = 1; }
  }

  /* ---- Post: Exposure, Tonemap, sRGB, Quantisierung -> RGBA8 ---- */
  /* ohne Mip-Kette waere die Textur 'unvollstaendig' (texelFetch liefert Schwarz) */
  glBindTexture(GL_TEXTURE_2D, r->hdr_tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, (hdr && s->auto_exposure) ? GL_LINEAR_MIPMAP_NEAREST : GL_NEAREST);
  glBindFramebuffer(GL_FRAMEBUFFER, r->fin_fbo);
  glViewport(0, 0, W, H);
  glUseProgram(r->prog_post);
  glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, r->hdr_tex);
  glUniform1i(glGetUniformLocation(r->prog_post, "uHdr"), 0);
  glUniform1i(glGetUniformLocation(r->prog_post, "uHdrMode"), hdr);
  glUniform1i(glGetUniformLocation(r->prog_post, "uTonemap"), s->tonemap);
  glUniform1i(glGetUniformLocation(r->prog_post, "uDither"), s->dither);
  glUniform1f(glGetUniformLocation(r->prog_post, "uExposure"), hdr ? r->exposure : 1.0f);
  int bits = s->color_bits < 1 ? 1 : (s->color_bits > 8 ? 8 : s->color_bits);
  glUniform1f(glGetUniformLocation(r->prog_post, "uLevels"), (float)((1 << bits) - 1));
  glDrawArrays(GL_TRIANGLES, 0, 3);

  /* ---- UI ---- */
  if (scene->ui && scene->nui > 0) {
    r->nuiv = 0;
    const float solid_u = (95.0f * TS_FONT_W + 3.0f) / (96.0f * TS_FONT_W);
    for (int i = 0; i < scene->nui; i++) {
      const ts_ui_cmd *c = &scene->ui[i];
      if (c->type == TS_UI_RECT) {
        int x0 = (int)c->x, y0 = (int)c->y, x1 = (int)(c->x + c->w), y1 = (int)(c->y + c->h);
        if (x1 > x0 && y1 > y0) ui_push_quad(r, (float)x0, (float)y0, (float)(x1 - x0), (float)(y1 - y0), solid_u, 0.5f, solid_u, 0.5f, c->r, c->g, c->b, c->a);
      } else {
        int sc = c->scale > 0 ? c->scale : 1;
        ui_text(r, c, sc, sc, 0, 0, 0, c->a * 0.8f);
        ui_text(r, c, 0, 0, c->r, c->g, c->b, c->a);
      }
    }
    if (r->nuiv) {
      glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glUseProgram(r->prog_ui);
      glUniform2f(glGetUniformLocation(r->prog_ui, "uScreen"), (float)W, (float)H);
      glUniform1i(glGetUniformLocation(r->prog_ui, "uFont"), 0);
      glBindTexture(GL_TEXTURE_2D, r->font_tex);
      glBindVertexArray(r->ui_vao); glBindBuffer(GL_ARRAY_BUFFER, r->ui_vbo);
      glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(r->nuiv * sizeof(ui_vert)), r->uiv, GL_STREAM_DRAW);
      glDrawArrays(GL_TRIANGLES, 0, (GLsizei)r->nuiv);
      glDisable(GL_BLEND);
    }
  }

  /* ---- Present ---- */
  glBindFramebuffer(GL_READ_FRAMEBUFFER, r->fin_fbo);
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
  glBlitFramebuffer(0, 0, W, H, 0, 0, W, H, GL_COLOR_BUFFER_BIT, GL_NEAREST);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  SDL_GL_SwapWindow(r->win);
}

static int gl_screenshot(ts_renderer *r, const char *path) {
  size_t n = (size_t)r->W * r->H;
  unsigned char *px = ts_xmalloc(n * 4);
  glBindFramebuffer(GL_FRAMEBUFFER, r->fin_fbo);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, r->W, r->H, GL_RGBA, GL_UNSIGNED_BYTE, px);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  FILE *f = fopen(path, "wb");
  if (!f) { free(px); return 0; }
  fprintf(f, "P6\n%d %d\n255\n", r->W, r->H);
  for (int y = r->H - 1; y >= 0; y--)
    for (int x = 0; x < r->W; x++) fwrite(&px[((size_t)y * r->W + x) * 4], 1, 3, f);
  fclose(f); free(px);
  return 1;
}

const ts_backend ts_backend_opengl = {
  "opengl", SDL_WINDOW_OPENGL,
  gl_create, gl_destroy, gl_resize,
  gl_mesh_create, gl_mesh_destroy,
  gl_texture_create, gl_texture_destroy,
  gl_render, gl_stats, gl_screenshot
};
