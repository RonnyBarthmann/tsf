/* collide.h - OBB-Kollision (SAT) + Impulsaufloesung */
#ifndef TS_COLLIDE_H
#define TS_COLLIDE_H
#include "physics/body.h"

typedef struct { vec3 c; mat3 R; vec3 half; } ts_obb;

typedef struct {
  vec3 normal;   /* zeigt von A nach B */
  float depth;
  vec3 point;    /* Kontaktpunkt (Welt) */
} ts_contact;

/* Box im Koerperraum: Mittelpunkt um 'offset' vom Schwerpunkt versetzt */
ts_obb ts_obb_from_body(const ts_body *b, vec3 half, vec3 offset);
int ts_obb_test(const ts_obb *a, const ts_obb *b, ts_contact *out);
/* Impuls + Positionskorrektur. b darf NULL sein (statisch). */
void ts_resolve_contact(ts_body *a, ts_body *b, const ts_contact *c, float restitution, float friction);
/* Kreis (Baum, XZ) gegen OBB; liefert Kontakt mit Normale vom Kreis zur Box */
int ts_circle_obb_test(vec3 center, float radius, const ts_obb *box, ts_contact *out);

#endif
