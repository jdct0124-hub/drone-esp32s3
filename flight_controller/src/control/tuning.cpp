#include "tuning.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *const kTuneAxisName[3] = {"roll", "pitch", "yaw"};

static bool parse_float(const char *s, float *out) {
  if (!s) return false;
  char *end = nullptr;
  const float v = strtof(s, &end);
  if (end == s || *end != '\0' || !isfinite(v)) return false;
  *out = v;
  return true;
}

static bool in_range(float v, float max) { return v >= 0.0f && v <= max; }

bool tune_parse(const char *args, TuneCmd *out, char *err, size_t err_len) {
  *out = {};
  err[0] = '\0';
  char buf[96];
  snprintf(buf, sizeof(buf), "%s", args ? args : "");

  char *tok[6] = {};
  int n = 0;
  for (char *t = strtok(buf, " \t"); t && n < 6; t = strtok(nullptr, " \t")) tok[n++] = t;

  if (n == 0) {
    out->kind = TuneKind::SHOW;
    return true;
  }
  if (!strcmp(tok[0], "alt")) {
    float v[3];
    if (n != 4 || !parse_float(tok[1], &v[0]) || !parse_float(tok[2], &v[1]) || !parse_float(tok[3], &v[2]) ||
        !in_range(v[0], TUNE_MAX_ALT_KP) || !in_range(v[1], TUNE_MAX_ALT_V) || !in_range(v[2], TUNE_MAX_ALT_V)) {
      snprintf(err, err_len, "uso: pid alt <kp 0..%g> <vel_kp 0..%g> <vel_ki 0..%g>", TUNE_MAX_ALT_KP,
               TUNE_MAX_ALT_V, TUNE_MAX_ALT_V);
      return false;
    }
    out->kind = TuneKind::SET_ALT;
    out->kp = v[0];
    out->ki = v[1];
    out->kd = v[2];
    return true;
  }
  if (!strcmp(tok[0], "angle")) {
    float kp;
    if (n != 2 || !parse_float(tok[1], &kp) || !in_range(kp, TUNE_MAX_ANGLE)) {
      snprintf(err, err_len, "uso: pid angle <kp>  (0..%g)", TUNE_MAX_ANGLE);
      return false;
    }
    out->kind = TuneKind::SET_ANGLE;
    out->kp = kp;
    return true;
  }
  int axis = -1;
  for (int i = 0; i < 3; i++) {
    if (!strcmp(tok[0], kTuneAxisName[i])) axis = i;
  }
  if (axis < 0 || n < 4 || n > 5) {
    snprintf(err, err_len, "uso: pid <roll|pitch|yaw> <kp> <ki> <kd> [kff] | pid angle <kp> | pid alt <kp> <vkp> <vki>");
    return false;
  }
  float v[4] = {0, 0, 0, 0};
  for (int i = 0; i < n - 1; i++) {
    if (!parse_float(tok[i + 1], &v[i])) {
      snprintf(err, err_len, "valor no numerico: %s", tok[i + 1]);
      return false;
    }
  }
  if (!in_range(v[0], TUNE_MAX_KP) || !in_range(v[1], TUNE_MAX_KI) ||
      !in_range(v[2], TUNE_MAX_KD) || !in_range(v[3], TUNE_MAX_KFF)) {
    snprintf(err, err_len, "fuera de rango (topes kp %g ki %g kd %g kff %g)", TUNE_MAX_KP,
             TUNE_MAX_KI, TUNE_MAX_KD, TUNE_MAX_KFF);
    return false;
  }
  out->kind = TuneKind::SET_AXIS;
  out->axis = axis;
  out->kp = v[0];
  out->ki = v[1];
  out->kd = v[2];
  out->kff = v[3];
  out->has_kff = (n == 5);
  return true;
}

void tune_apply(const TuneCmd &cmd, TuneState *s) {
  if (cmd.kind == TuneKind::SET_ANGLE) {
    s->angle_kp = cmd.kp;
  } else if (cmd.kind == TuneKind::SET_ALT) {
    s->alt = {cmd.kp, cmd.ki, cmd.kd};
  } else if (cmd.kind == TuneKind::SET_AXIS) {
    PidGains &g = s->axis[cmd.axis];
    g.kp = cmd.kp;
    g.ki = cmd.ki;
    g.kd = cmd.kd;
    if (cmd.has_kff) g.kff = cmd.kff;
  }
}

size_t tune_format(const TuneState &s, char *buf, size_t len) {
  size_t used = 0;
  for (int i = 0; i < 3 && used < len; i++) {
    const PidGains &g = s.axis[i];
    used += (size_t)snprintf(buf + used, len - used, "pid %s %.6g %.6g %.6g %.6g\n",
                             kTuneAxisName[i], g.kp, g.ki, g.kd, g.kff);
  }
  if (used < len) used += (size_t)snprintf(buf + used, len - used, "pid angle %.6g\n", s.angle_kp);
  if (used < len) {
    used += (size_t)snprintf(buf + used, len - used, "pid alt %.6g %.6g %.6g\n", s.alt.kp, s.alt.vel_kp,
                             s.alt.vel_ki);
  }
  return used < len ? used : len - 1;
}
