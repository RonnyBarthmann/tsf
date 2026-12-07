/* vehicle.h - LKW-Physik: Zugmaschine + Auflieger, Federbeine, Reifen, Antriebsstrang */
#ifndef TS_VEHICLE_H
#define TS_VEHICLE_H
#include "core/tsmath.h"
#include "physics/body.h"
#include "game/map.h"

#define TS_MAX_WHEELS 16
#define TS_MAX_GEARS 16
#define TS_PHYS_DT (1.0f / 240.0f)

typedef struct {
  char name[32];
  /* --- Zugmaschine --- */
  float chassis_mass;          /* kg (leer) */
  vec3  chassis_size;          /* Breite, Hoehe, Laenge (Kollision/Traegheit) */
  float cog_height;            /* Schwerpunkthoehe ueber Boden (m) */
  float front_axle_z;          /* Vorderachse relativ zum Schwerpunkt (+ = vorn) */
  float rear_axle_z;           /* erste Antriebsachse relativ zum Schwerpunkt (negativ) */
  float axle_spacing;          /* Abstand weiterer Hinterachsen (Tandem) */
  float track_width;           /* Spurweite (m) */
  int   axles;                 /* Achsen der Zugmaschine: 2..3 */
  int   driven_axles;          /* angetriebene Achsen (von hinten gezaehlt) */
  float max_steer_deg;         /* max. Lenkeinschlag */
  float steer_speed_ref;       /* Geschwindigkeit (m/s), ab der Lenkwinkel reduziert wird */
  /* --- Motor --- */
  float power_kw;              /* Spitzenleistung */
  float max_rpm, idle_rpm;
  float engine_inertia;        /* kg m^2 */
  float engine_friction;       /* Schleppmoment als Anteil des Spitzenmoments */
  /* --- Getriebe --- */
  int   ngears;
  float gear_ratio[TS_MAX_GEARS];
  float reverse_ratio;
  float final_drive;
  float driveline_eff;
  int   automatic;
  float clutch_torque_factor;  /* max. Kupplungsmoment / Spitzenmoment */
  /* --- Raeder / Reifen --- */
  float wheel_radius;
  float wheel_inertia;         /* kg m^2 je Rad (inkl. Zwillingsbereifung) */
  float tire_mu;               /* Haftbeiwert trocken */
  float tire_kappa_peak;       /* Laengsschlupf bei max. Kraft */
  float tire_alpha_peak;       /* tan(Schraeglaufwinkel) bei max. Kraft */
  float rolling_res;           /* Faktor auf Untergrund-Rollwiderstand */
  /* --- Federung --- */
  float susp_free_len;         /* freie Laenge der Feder (m) */
  float susp_min_len;          /* Anschlag oben (kleinste Laenge) */
  float susp_max_len;          /* Anschlag unten */
  float susp_static_compress;  /* gewuenschte statische Einfederung bei Stiffness 1 */
  float susp_stiffness;        /* Faktor auf Federrate (Fahrwerk haerter/weicher) */
  float susp_damping_ratio;    /* Daempfungsgrad (0.3 typisch) */
  float arb_stiffness;         /* Stabilisator N/m */
  /* --- Bremsen --- */
  float brake_torque;          /* Nm je Rad */
  float handbrake_torque;
  /* --- Aerodynamik --- */
  float cd_area;               /* cw*A in m^2 */
  /* --- Auflieger --- */
  int   has_trailer;
  float trailer_mass;          /* leer */
  float payload_mass;          /* Ladung */
  vec3  trailer_size;
  float trailer_cog_height;
  int   trailer_axles;
  float trailer_axle_spacing;
  float trailer_rear_overhang; /* Abstand letzte Achse -> Heck */
  float kingpin_setback;       /* Abstand Koenigszapfen -> Front */
  float fifth_wheel_height;    /* Hoehe Sattelplatte ueber Boden */
  float fifth_wheel_offset;    /* Sattelplatte vor der (ersten) Antriebsachse */
  float fifth_roll_stiffness;  /* Nm/rad */
  float trailer_brake_scale;
} ts_truck_config;

typedef struct {
  float throttle;      /* 0..1 */
  float brake;         /* 0..1 */
  float steer;         /* -1 (links) .. +1 (rechts) */
  float handbrake;     /* 0..1 */
  int   diff_lock;     /* Differenzialsperre */
  int   shift_up;      /* Impuls */
  int   shift_down;    /* Impuls */
} ts_vehicle_input;

typedef struct {
  int body;                /* 0 Zugmaschine, 1 Auflieger */
  vec3 local_attach;       /* Federbein-Oberkante (Koerperraum) */
  int axle;                /* Achsindex im Fahrzeug */
  int right;               /* 1 = rechte Seite */
  int steered, driven, handbrake;
  float k, c;              /* Federrate, Daempfung */
  float omega, spin_angle; /* Raddrehung */
  float steer;             /* aktueller Lenkwinkel (rad, + = links) */
  float ext, ext_prev;     /* Federlaenge */
  /* pro Schritt */
  int contact;
  float Fz, Fx, Fy, kx;
  float slip_ratio, slip_angle;
  float compress, fs_raw;
  vec3 hub, contact_pos, fwd_w, right_w, normal;
  ts_surface surf;
} ts_wheel;

typedef struct {
  ts_truck_config cfg;
  ts_body body[2];         /* 0 Zugmaschine, 1 Auflieger */
  int has_trailer;
  ts_ball_joint hitch;
  vec3 hitch_local_tractor, hitch_local_trailer;
  int nwheels;
  ts_wheel wheels[TS_MAX_WHEELS];
  int rear_axle_first;     /* Index der ersten Antriebsachse (fuer Lenkgeometrie) */
  float wheelbase_L;       /* effektiver Radstand fuer Ackermann */
  /* Motor/Antrieb */
  float engine_omega;
  float engine_peak_torque;
  float throttle_f;
  int gear;                /* -1 R, 0 N, 1..n */
  int drive_mode;          /* -1 R, 0 N, 1 D (Automatik) */
  float shift_timer, shift_cooldown, clutch_ramp;
  float clutch_engage, clutch_torque;
  int locked;              /* Kupplung im Haftmodus */
  float engine_torque;     /* Telemetrie */
  float steer_angle;
  int diff_lock;
  /* Telemetrie */
  float speed;             /* m/s Zugmaschine vorwaerts */
  float rpm;
  float accum;
  /* optionaler Kollisions-Callback nach Geschwindigkeitsintegration */
  void (*collide_cb)(void *user, float dt);
  void *collide_user;
} ts_vehicle;

void ts_truck_config_default(ts_truck_config *c);
/* Position = Boden-XZ der Zugmaschinenmitte, y wird aus der Karte ermittelt */
void ts_vehicle_init(ts_vehicle *v, const ts_truck_config *cfg, ts_map *map, float x, float z, float yaw);
/* dt: Frame-Zeit; intern feste Substeps */
void ts_vehicle_update(ts_vehicle *v, const ts_vehicle_input *in, ts_map *map, float dt);
mat4 ts_body_matrix(const ts_body *b);
mat4 ts_vehicle_wheel_matrix(const ts_vehicle *v, int wheel);
float ts_engine_torque_curve(const ts_vehicle *v, float rpm);   /* Volllast-Moment (Nm) */
float ts_vehicle_total_mass(const ts_vehicle *v);

#endif
