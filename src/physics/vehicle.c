/* vehicle.c - Fahrphysik (siehe PROGRESS.md "Physik-Design") */
#include <string.h>
#include <stdio.h>
#include "physics/vehicle.h"

#define GRAV 9.81f

/* ====================================================================== */
/* Konfiguration                                                          */
/* ====================================================================== */

void ts_truck_config_default(ts_truck_config *c) {
  memset(c, 0, sizeof *c);
  strcpy(c->name, "Standard 4x2 + 3-Achs-Auflieger");
  c->chassis_mass = 7500; c->chassis_size = v3(2.5f, 2.4f, 7.0f);
  c->cog_height = 1.1f;
  c->front_axle_z = 2.3f; c->rear_axle_z = -1.6f; c->axle_spacing = 1.4f;
  c->track_width = 2.0f; c->axles = 2; c->driven_axles = 1;
  c->max_steer_deg = 38; c->steer_speed_ref = 12;
  c->power_kw = 330; c->max_rpm = 2100; c->idle_rpm = 600;
  c->engine_inertia = 3.0f; c->engine_friction = 0.22f;
  c->ngears = 12;
  float g[12] = {14.9f, 11.7f, 9.1f, 7.1f, 5.5f, 4.3f, 3.45f, 2.7f, 2.1f, 1.6f, 1.25f, 1.0f};
  memcpy(c->gear_ratio, g, sizeof g);
  c->reverse_ratio = 13.0f; c->final_drive = 3.4f; c->driveline_eff = 0.92f;
  c->automatic = 1; c->clutch_torque_factor = 1.6f;
  c->wheel_radius = 0.52f; c->wheel_inertia = 20.0f;
  c->tire_mu = 0.9f; c->tire_kappa_peak = 0.12f; c->tire_alpha_peak = 0.18f; c->rolling_res = 1.0f;
  c->susp_free_len = 0.36f; c->susp_min_len = 0.16f; c->susp_max_len = 0.50f;
  c->susp_static_compress = 0.09f; c->susp_stiffness = 1.0f; c->susp_damping_ratio = 0.35f;
  c->arb_stiffness = 1.5e5f;
  c->brake_torque = 9000; c->handbrake_torque = 12000;
  c->cd_area = 6.0f;
  c->has_trailer = 1;
  c->trailer_mass = 7000; c->payload_mass = 18000; c->trailer_size = v3(2.55f, 2.8f, 13.6f);
  c->trailer_cog_height = 1.9f; c->trailer_axles = 3; c->trailer_axle_spacing = 1.31f;
  c->trailer_rear_overhang = 1.8f; c->kingpin_setback = 1.6f;
  c->fifth_wheel_height = 1.25f; c->fifth_wheel_offset = 0.3f;
  c->fifth_roll_stiffness = 6.0e5f; c->trailer_brake_scale = 0.9f;
}

/* ====================================================================== */
/* Motor                                                                  */
/* ====================================================================== */

static const float k_shape_f[7] = {0.0f, 0.3f, 0.45f, 0.6f, 0.75f, 0.9f, 1.0f};
static const float k_shape_s[7] = {0.30f, 0.80f, 1.0f, 1.0f, 0.92f, 0.75f, 0.55f};

static float shape_at(float f) {
  if (f <= 0) return k_shape_s[0];
  for (int i = 0; i < 6; i++)
    if (f <= k_shape_f[i + 1]) {
      float t = (f - k_shape_f[i]) / (k_shape_f[i + 1] - k_shape_f[i]);
      return k_shape_s[i] + (k_shape_s[i + 1] - k_shape_s[i]) * t;
    }
  return k_shape_s[6];
}

float ts_engine_torque_curve(const ts_vehicle *v, float rpm) {
  return v->engine_peak_torque * shape_at(rpm / v->cfg.max_rpm);
}

static void engine_setup(ts_vehicle *v) {
  float best = 0;
  for (int i = 0; i <= 100; i++) {
    float f = i / 100.0f;
    float p = shape_at(f) * f * v->cfg.max_rpm * (TS_PI / 30.0f);
    if (p > best) best = p;
  }
  v->engine_peak_torque = v->cfg.power_kw * 1000.0f / best;
}

/* ====================================================================== */
/* Reifenmodell                                                           */
/* ====================================================================== */

static void tire_force(const ts_truck_config *c, float mu, float Fz, float vx, float vy, float omega,
                       float *Fx, float *Fy, float *kappa_out, float *alpha_out) {
  const float v0 = 1.2f;
  float denom = fmaxf(fabsf(vx), v0);
  float kappa = (omega * c->wheel_radius - vx) / denom;
  float tana = vy / denom;
  float sx = kappa / c->tire_kappa_peak, sy = tana / c->tire_alpha_peak;
  float s = sqrtf(sx * sx + sy * sy);
  if (kappa_out) *kappa_out = kappa;
  if (alpha_out) *alpha_out = tana;
  if (s < 1e-6f || Fz <= 0) { *Fx = 0; *Fy = 0; return; }
  float F = mu * Fz * sinf(1.4f * atanf(2.07f * s));
  *Fx = F * sx / s;
  *Fy = -F * sy / s;
}

/* ====================================================================== */
/* Aufbau                                                                 */
/* ====================================================================== */

static void add_wheel(ts_vehicle *v, int body, vec3 attach, int axle, int right, int steered, int driven, int hb) {
  if (v->nwheels >= TS_MAX_WHEELS) return;
  ts_wheel *w = &v->wheels[v->nwheels++];
  memset(w, 0, sizeof *w);
  w->body = body; w->local_attach = attach; w->axle = axle; w->right = right;
  w->steered = steered; w->driven = driven; w->handbrake = hb;
}

float ts_vehicle_total_mass(const ts_vehicle *v) {
  float m = v->body[0].mass;
  if (v->has_trailer) m += v->body[1].mass;
  return m;
}

void ts_vehicle_init(ts_vehicle *v, const ts_truck_config *cfg, ts_map *map, float x, float z, float yaw) {
  memset(v, 0, sizeof *v);
  v->cfg = *cfg;
  const ts_truck_config *c = &v->cfg;
  engine_setup(v);
  v->has_trailer = c->has_trailer;

  ts_ground g; ts_map_query(map, x, z, &g);
  float gy = g.y;
  float R = c->wheel_radius;
  float e_static = c->susp_free_len - c->susp_static_compress / c->susp_stiffness;

  /* --- Zugmaschine --- */
  ts_body_init_box(&v->body[0], c->chassis_mass, c->chassis_size, v3(x, gy + c->cog_height, z), yaw);
  float attach_y = (R + e_static) - c->cog_height;
  float half_t = c->track_width * 0.5f;
  int first_driven = c->axles - c->driven_axles;

  /* Achspositionen: Achse 0 vorn, danach Antriebsgruppe hinten */
  float axle_z[4];
  axle_z[0] = c->front_axle_z;
  for (int a = 1; a < c->axles; a++) axle_z[a] = c->rear_axle_z - (c->axles - 1 - a) * c->axle_spacing * -1.0f;
  /* erste Hinterachse bei rear_axle_z, weitere dahinter */
  for (int a = 1; a < c->axles; a++) axle_z[a] = c->rear_axle_z - (a - 1) * c->axle_spacing;
  for (int a = 0; a < c->axles; a++) {
    int steered = (a == 0);
    int driven = (a >= first_driven && a > 0) || (c->axles == 1);
    int hb = (a > 0);
    add_wheel(v, 0, v3(-half_t, attach_y, axle_z[a]), a, 0, steered, driven, hb);   /* links  = +X */
    v->wheels[v->nwheels - 1].local_attach.x = +half_t;
    add_wheel(v, 0, v3(-half_t, attach_y, axle_z[a]), a, 1, steered, driven, hb);   /* rechts = -X */
  }
  float rear_mean = 0; int nr = c->axles - 1;
  for (int a = 1; a < c->axles; a++) rear_mean += axle_z[a] / nr;
  v->wheelbase_L = c->front_axle_z - rear_mean;

  float z_hitch = c->rear_axle_z + c->fifth_wheel_offset;
  float hitch_y = c->fifth_wheel_height - c->cog_height;
  v->hitch_local_tractor = v3(0, hitch_y, z_hitch);

  /* statische Achslasten (Zugmaschine) */
  float Wt = c->chassis_mass * GRAV, F_kp = 0;
  float tr_mass = c->trailer_mass + c->payload_mass, zk = 0, zax = 0;
  if (v->has_trailer) {
    float len = c->trailer_size.z;
    zk = len * 0.5f - c->kingpin_setback;
    float z_last = -(len * 0.5f - c->trailer_rear_overhang);
    zax = z_last + (c->trailer_axles - 1) * c->trailer_axle_spacing * 0.5f;
    float Wtr = tr_mass * GRAV;
    float F_ax = Wtr * zk / (zk - zax);
    F_kp = Wtr - F_ax;
  }
  float F_front = (Wt * (0 - rear_mean) + F_kp * (z_hitch - rear_mean)) / (c->front_axle_z - rear_mean);
  float F_rear = Wt + F_kp - F_front;
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    float Fax = (w->axle == 0) ? F_front : F_rear / nr;
    float Fw = Fax * 0.5f;
    w->k = Fw / c->susp_static_compress * c->susp_stiffness;
    w->c = c->susp_damping_ratio * 2.0f * sqrtf(w->k * (Fw / GRAV));
    w->ext = w->ext_prev = e_static;
  }

  /* --- Auflieger --- */
  if (v->has_trailer) {
    float len = c->trailer_size.z;
    float ty = gy + c->trailer_cog_height;
    ts_body_init_box(&v->body[1], tr_mass, c->trailer_size, v3(x, ty, z - 6), yaw);
    float t_attach_y = (R + e_static) - c->trailer_cog_height;
    float z_last = -(len * 0.5f - c->trailer_rear_overhang);
    float Wtr = tr_mass * GRAV;
    float F_ax = Wtr * zk / (zk - zax);
    int first = v->nwheels;
    for (int a = 0; a < c->trailer_axles; a++) {
      float zz = z_last + a * c->trailer_axle_spacing;
      add_wheel(v, 1, v3(+half_t, t_attach_y, zz), 10 + a, 0, 0, 0, 1);
      add_wheel(v, 1, v3(-half_t, t_attach_y, zz), 10 + a, 1, 0, 0, 1);
    }
    for (int i = first; i < v->nwheels; i++) {
      ts_wheel *w = &v->wheels[i];
      float Fw = F_ax / (c->trailer_axles * 2);
      w->k = Fw / c->susp_static_compress * c->susp_stiffness;
      w->c = c->susp_damping_ratio * 2.0f * sqrtf(w->k * (Fw / GRAV));
      w->ext = w->ext_prev = e_static;
    }
    v->hitch_local_trailer = v3(0, c->fifth_wheel_height - c->trailer_cog_height, zk);
    /* Trailer-Position so, dass Gelenk zusammenfaellt */
    vec3 hw = ts_body_local_to_world(&v->body[0], v->hitch_local_tractor);
    ts_body *tb = &v->body[1];
    tb->pos = v3_sub(hw, m3_mulv(tb->R, v->hitch_local_trailer));
    v->hitch.a = &v->body[0]; v->hitch.b = &v->body[1];
    v->hitch.la = v->hitch_local_tractor; v->hitch.lb = v->hitch_local_trailer;
    v->hitch.beta = 0.2f;
  }

  v->engine_omega = c->idle_rpm * (TS_PI / 30.0f);
  v->drive_mode = 0; v->gear = 0;
  v->clutch_ramp = 1.0f;
}

/* ====================================================================== */
/* Schritt                                                                */
/* ====================================================================== */

static float total_ratio(const ts_vehicle *v, int gear) {
  if (gear > 0) return v->cfg.gear_ratio[gear - 1] * v->cfg.final_drive;
  if (gear < 0) return -v->cfg.reverse_ratio * v->cfg.final_drive;
  return 0;
}

static void gearbox_update(ts_vehicle *v, const ts_vehicle_input *in, float dt) {
  const ts_truck_config *c = &v->cfg;
  float rpm = v->engine_omega * (30.0f / TS_PI);
  if (v->shift_timer > 0) v->shift_timer -= dt;
  if (v->shift_cooldown > 0) v->shift_cooldown -= dt;
  if (c->automatic) {
    int old_mode = v->drive_mode;
    if (in->shift_up) v->drive_mode = v->drive_mode < 1 ? v->drive_mode + 1 : 1;
    if (in->shift_down) v->drive_mode = v->drive_mode > -1 ? v->drive_mode - 1 : -1;
    if (v->drive_mode != old_mode) {
      v->gear = v->drive_mode == 1 ? 1 : (v->drive_mode == -1 ? -1 : 0);
      v->shift_timer = 0.5f; v->clutch_ramp = 0;
    }
    if (v->drive_mode == 1 && v->shift_timer <= 0 && v->shift_cooldown <= 0) {
      /* Schaltpunkte nach Raddrehzahl (auf aktuellen Gang umgerechnet), nicht nach Motor im Schlupf */
      float wsum = 0; int wn = 0;
      for (int i = 0; i < v->nwheels; i++) if (v->wheels[i].driven) { wsum += v->wheels[i].omega; wn++; }
      float wrpm = wn ? wsum / wn * total_ratio(v, v->gear) * (30.0f / TS_PI) : rpm;
      rpm = wrpm;
      float up = (0.5f + 0.35f * v->throttle_f) * c->max_rpm;
      float dn = 0.33f * c->max_rpm;
      if (rpm > up && v->gear < c->ngears) { v->gear++; v->shift_timer = 0.35f; v->shift_cooldown = 0.8f; v->clutch_ramp = 0; }
      else if (rpm < dn && v->gear > 1) { v->gear--; v->shift_timer = 0.35f; v->shift_cooldown = 0.8f; v->clutch_ramp = 0; }
    }
  } else {
    int g = v->gear;
    if (in->shift_up && g < c->ngears) g++;
    if (in->shift_down && g > -1) g--;
    if (g != v->gear) { v->gear = g; v->shift_timer = 0.45f; v->clutch_ramp = 0; }
    v->drive_mode = v->gear > 0 ? 1 : (v->gear < 0 ? -1 : 0);
  }
  if (v->shift_timer > 0) v->clutch_ramp = 0;
  else v->clutch_ramp = fminf(1.0f, v->clutch_ramp + dt / 0.25f);
  float eng = ts_clampf((rpm - (c->idle_rpm + 80.0f)) / 450.0f, 0, 1);
  v->clutch_engage = (v->gear == 0) ? 0 : eng * v->clutch_ramp;
}

static float engine_net_torque(ts_vehicle *v, float thr_in, float rpm) {
  const ts_truck_config *c = &v->cfg;
  float thr = thr_in;
  if (v->shift_timer > 0) thr *= 0.15f;
  float idle_thr = ts_clampf((c->idle_rpm - rpm) / 120.0f, 0, 1) * 0.6f + (rpm < c->idle_rpm + 40 ? 0.04f : 0);
  thr = fmaxf(thr, idle_thr);
  if (rpm > c->max_rpm) thr = 0;
  float Tc = ts_engine_torque_curve(v, rpm);
  float fric = c->engine_friction * v->engine_peak_torque * (0.3f + 0.7f * rpm / c->max_rpm);
  return Tc * thr - fric * (1.0f - thr) - (rpm > c->max_rpm ? 3.0f * fric : 0);
}

static void apply_wheel_contacts(ts_vehicle *v, ts_map *map, float dt) {
  const ts_truck_config *c = &v->cfg;
  float R = c->wheel_radius;

  /* Pass 1: Geometrie + Federung */
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    ts_body *b = &v->body[w->body];
    vec3 attach = ts_body_local_to_world(b, w->local_attach);
    vec3 up = ts_body_up(b);
    vec3 hub0 = v3_madd(attach, up, -w->ext);
    ts_ground g; ts_map_query(map, hub0.x, hub0.z, &g);
    w->surf = g.surface; w->normal = g.normal;
    float cu = up.y;
    w->contact = 0; w->fs_raw = 0; w->compress = 0;
    float e_touch = (attach.y - R - g.y) / fmaxf(cu, 0.2f);
    float e_max = c->susp_max_len, e_min = c->susp_min_len;
    float e;
    float bump = 0;
    if (cu > 0.15f && e_touch <= e_max) {
      w->contact = 1;
      e = e_touch;
      if (e < e_min) { bump = (e_min - e) * w->k * 12.0f; e = e_min; }
    } else e = e_max;
    w->ext_prev = w->ext; w->ext = e;
    w->compress = c->susp_free_len - e;
    if (w->contact) {
      float xdot = (w->ext_prev - e) / dt;
      float f = w->k * w->compress + w->c * xdot + bump;
      w->fs_raw = fmaxf(0.0f, f);
    }
    w->hub = v3_madd(attach, up, -e);
  }
  /* Stabilisator */
  float arb[TS_MAX_WHEELS] = {0};
  for (int i = 0; i + 1 < v->nwheels; i += 2) {
    ts_wheel *l = &v->wheels[i], *r = &v->wheels[i + 1];
    if (l->contact && r->contact && l->body == r->body) {
      float f = c->arb_stiffness * (l->compress - r->compress);
      arb[i] = f; arb[i + 1] = -f;
    }
  }
  /* Pass 2: Kraefte */
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    ts_body *b = &v->body[w->body];
    w->Fx = w->Fy = w->Fz = w->kx = 0; w->slip_ratio = w->slip_angle = 0;
    if (!w->contact) continue;
    vec3 up = ts_body_up(b);
    float fs = fmaxf(0.0f, w->fs_raw + arb[i]);
    vec3 attach = ts_body_local_to_world(b, w->local_attach);
    ts_body_apply_force(b, v3_scale(up, fs), attach);
    vec3 n = w->normal;
    float Fz = fs * fmaxf(0.0f, v3_dot(up, n));
    w->Fz = Fz;
    vec3 cp = v3_madd(w->hub, n, -R);
    w->contact_pos = cp;
    vec3 f0 = ts_body_forward(b);
    vec3 fp = v3_norm(v3_sub(f0, v3_scale(n, v3_dot(f0, n))));
    float sd = sinf(w->steer), cd = cosf(w->steer);
    vec3 fw = v3_add(v3_scale(fp, cd), v3_scale(v3_cross(n, fp), sd));
    vec3 rw = v3_cross(fw, n);
    w->fwd_w = fw; w->right_w = rw;
    vec3 vc = ts_body_point_vel(b, cp);
    float vx = v3_dot(vc, fw), vy = v3_dot(vc, rw);
    float mu = c->tire_mu * ts_surface_grip(w->surf);
    float Fx, Fy;
    tire_force(c, mu, Fz, vx, vy, w->omega, &Fx, &Fy, &w->slip_ratio, &w->slip_angle);
    float Fx2, Fy2;
    tire_force(c, mu, Fz, vx, vy, w->omega + 0.02f, &Fx2, &Fy2, NULL, NULL);
    w->kx = fmaxf(0.0f, (Fx2 - Fx) / 0.02f);
    float rr = c->rolling_res * ts_surface_rolling_resistance(w->surf) * Fz;
    float Fxr = rr * ts_clampf(vx / 0.5f, -1.0f, 1.0f);
    w->Fx = Fx; w->Fy = Fy;     /* Fx = Reifenkraft (treibt das Rad), Rollwiderstand nur am Koerper */
    ts_body_apply_force(b, v3_add(v3_scale(fw, Fx - Fxr), v3_scale(rw, Fy)), cp);
  }
}

static void driveline_step(ts_vehicle *v, const ts_vehicle_input *in, float dt) {
  const ts_truck_config *c = &v->cfg;
  float R = c->wheel_radius;
  float rpm = v->engine_omega * (30.0f / TS_PI);
  float T_eng = engine_net_torque(v, v->throttle_f, rpm);
  v->engine_torque = T_eng;
  float ratio = total_ratio(v, v->gear);
  float eff = c->driveline_eff;
  float Ie = c->engine_inertia;
  float Tmax_cl = c->clutch_torque_factor * v->engine_peak_torque * v->clutch_engage;

  int nd = 0; int drv[TS_MAX_WHEELS];
  float Ieff[TS_MAX_WHEELS], brake[TS_MAX_WHEELS];
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    Ieff[i] = c->wheel_inertia + dt * R * w->kx;
    float bt = in->brake * c->brake_torque;
    if (w->body == 1) bt *= c->trailer_brake_scale;
    if (w->handbrake) bt += in->handbrake * c->handbrake_torque;
    brake[i] = bt;
    if (w->driven) drv[nd++] = i;
  }

  /* Antriebsmoment je angetriebenem Rad (implizite Kupplung) */
  float t_each = 0;
  int locked_mode = 0;
  float T_cl = 0;
  float w_c = 0;
  for (int k = 0; k < nd; k++) w_c += v->wheels[drv[k]].omega / nd;
  if (nd > 0 && ratio != 0 && Tmax_cl > 0) {
    float A = 0, B = 0;
    for (int k = 0; k < nd; k++) {
      int i = drv[k]; ts_wheel *w = &v->wheels[i];
      A += 1.0f / Ieff[i] / nd;
      B += (R * w->Fx + brake[i] * tanhf(w->omega / 0.3f)) / Ieff[i] / nd;
    }
    float slip0 = v->engine_omega - ratio * w_c;
    /* Moment, das den Schlupf im naechsten Schritt auf 0 bringt */
    float T = (slip0 / dt + T_eng / Ie + ratio * B) / (1.0f / Ie + ratio * ratio * eff * A / nd);
    if (fabsf(T) <= Tmax_cl) { locked_mode = 1; T_cl = T; }
    else T_cl = T > 0 ? Tmax_cl : -Tmax_cl;
    t_each = ratio * eff * T_cl / nd;
  }
  if (!locked_mode) {
    v->engine_omega += dt * (T_eng - T_cl) / Ie;
    if (v->engine_omega < 0) v->engine_omega = 0;
  }
  v->locked = locked_mode;
  v->clutch_torque = T_cl;

  /* Rad-Spin */
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    float t = w->driven ? t_each : 0.0f;
    float om = w->omega;
    float onb = om + dt * (t - R * w->Fx) / Ieff[i];
    float db = dt * brake[i] / Ieff[i];
    float on = (fabsf(onb) <= db) ? 0.0f : onb - (onb > 0 ? db : -db);
    if (w->contact) w->Fx += w->kx * (on - om);   /* linearisierte Rueckwirkung */
    w->omega = on;
  }
  /* Differenzialsperre: Winkelimpuls der Gruppe mitteln */
  if (in->diff_lock && nd > 1) {
    float s = 0, I = 0;
    for (int k = 0; k < nd; k++) { s += v->wheels[drv[k]].omega * Ieff[drv[k]]; I += Ieff[drv[k]]; }
    float om = s / I;
    for (int k = 0; k < nd; k++) v->wheels[drv[k]].omega = om;
  }
  if (locked_mode) {
    float wc = 0;
    for (int k = 0; k < nd; k++) wc += v->wheels[drv[k]].omega / nd;
    v->engine_omega = fmaxf(0.0f, ratio * wc);
  }
  for (int i = 0; i < v->nwheels; i++) v->wheels[i].spin_angle += v->wheels[i].omega * dt;
}

static void steering_update(ts_vehicle *v, const ts_vehicle_input *in, float dt) {
  const ts_truck_config *c = &v->cfg;
  float sp = fabsf(v->speed);
  float fac = 1.0f / (1.0f + (sp / c->steer_speed_ref) * (sp / c->steer_speed_ref));
  float target = -in->steer * c->max_steer_deg * TS_DEG2RAD * fac;
  float rate = 1.2f * dt;
  float d = target - v->steer_angle;
  v->steer_angle += ts_clampf(d, -rate, rate);
  float L = v->wheelbase_L, half = c->track_width * 0.5f;
  float dl = v->steer_angle, dr = v->steer_angle;
  if (fabsf(v->steer_angle) > 1e-4f) {
    float Rt = L / tanf(v->steer_angle);
    dl = atanf(L / (Rt - half));    /* links liegt auf der +Kurvenmitte-Seite */
    dr = atanf(L / (Rt + half));
  }
  for (int i = 0; i < v->nwheels; i++) {
    ts_wheel *w = &v->wheels[i];
    if (!w->steered) { w->steer = 0; continue; }
    w->steer = w->right ? dr : dl;
  }
}

static void substep(ts_vehicle *v, const ts_vehicle_input *in, ts_map *map, float dt) {
  ts_body *t = &v->body[0];
  v->speed = v3_dot(t->vel, ts_body_forward(t));
  v->rpm = v->engine_omega * (30.0f / TS_PI);

  /* Gasfilter */
  float tgt = in->throttle;
  float rate = 5.0f * dt;
  v->throttle_f += ts_clampf(tgt - v->throttle_f, -rate * 2.0f, rate);

  vec3 shift_none = v3_zero(); (void)shift_none;
  gearbox_update(v, in, dt);
  steering_update(v, in, dt);

  /* Luftwiderstand */
  for (int b = 0; b < 1 + v->has_trailer; b++) {
    ts_body *bd = &v->body[b];
    float sp = v3_len(bd->vel);
    float share = (b == 0) ? 0.6f : 0.4f;
    ts_body_apply_force(bd, v3_scale(bd->vel, -0.5f * 1.2f * v->cfg.cd_area * share * sp), bd->pos);
  }

  apply_wheel_contacts(v, map, dt);

  /* Sattelkupplung: Roll-Feder */
  if (v->has_trailer) {
    ts_body *tr = &v->body[1];
    vec3 f = ts_body_forward(t);
    float ang = v3_dot(v3_cross(ts_body_up(t), ts_body_up(tr)), f);
    float wrel = v3_dot(v3_sub(tr->omega, t->omega), f);
    float tq = -v->cfg.fifth_roll_stiffness * ang - 0.1f * v->cfg.fifth_roll_stiffness * wrel;
    tr->torque = v3_madd(tr->torque, f, tq);
    t->torque = v3_madd(t->torque, f, -tq);
  }

  driveline_step(v, in, dt);

  vec3 g = v3(0, -GRAV, 0);
  for (int b = 0; b < 1 + v->has_trailer; b++) ts_body_integrate_velocity(&v->body[b], dt, g);
  if (v->has_trailer) for (int it = 0; it < 4; it++) ts_ball_joint_solve(&v->hitch, dt);
  if (v->collide_cb) v->collide_cb(v->collide_user, dt);
  for (int b = 0; b < 1 + v->has_trailer; b++) ts_body_integrate_position(&v->body[b], dt);
}

void ts_vehicle_update(ts_vehicle *v, const ts_vehicle_input *in, ts_map *map, float dt) {
  v->accum += dt;
  ts_vehicle_input inp = *in;
  int n = 0;
  while (v->accum >= TS_PHYS_DT && n < 20) {
    substep(v, &inp, map, TS_PHYS_DT);
    inp.shift_up = inp.shift_down = 0;   /* Impulse nur im ersten Substep */
    v->accum -= TS_PHYS_DT; n++;
  }
  if (n == 20) v->accum = 0;
}

/* ====================================================================== */
/* Darstellung                                                            */
/* ====================================================================== */

mat4 ts_body_matrix(const ts_body *b) {
  mat4 m = m4_identity();
  for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) M4(m, r, c) = b->R.m[r * 3 + c];
  M4(m, 0, 3) = b->pos.x; M4(m, 1, 3) = b->pos.y; M4(m, 2, 3) = b->pos.z;
  return m;
}

mat4 ts_vehicle_wheel_matrix(const ts_vehicle *v, int i) {
  const ts_wheel *w = &v->wheels[i];
  mat4 bm = ts_body_matrix(&v->body[w->body]);
  /* Position relativ zum Koerper */
  vec3 loc = v3_madd(w->local_attach, v3(0, 1, 0), -w->ext);
  mat4 local = m4_mul(m4_translate(loc), m4_mul(m4_rot_y(w->steer), m4_rot_x(-w->spin_angle)));
  return m4_mul(bm, local);
}
