#ifndef AR9311_VALIDATION_H
#define AR9311_VALIDATION_H

#include "venc_config.h"

/* The one mode the AR9311 camera chain delivers today: 2-lane
 * 1920x1080p60 from the NT99235 or the SC231AI, the only mode the open
 * CVISP output is validated for (MissingLynk ml-kernel
 * docs/camera-stack.md). */
#define AR9311_WIDTH 1920
#define AR9311_HEIGHT 1080
#define AR9311_FPS 60

/** NULL when @p cfg is something this backend runs exactly as written,
 *  otherwise the reason it is not. */
const char *ar9311_validate_config(const VencConfig *cfg);

/** 1 for a video0.resilience preset worth offering here.  sprint and patrol
 *  are racing and endurance with another GOP, and with intra refresh on
 *  wave5 sends no periodic IDR, so here they are the same streams; sweep is
 *  racing everywhere but CV610.  Still accepted (a saved one must start),
 *  not offered. */
int ar9311_resilience_offered(const char *name);

/** The wave5 refresh style (AR9311_ENCODER_REFRESH_*) video0.refresh_style
 *  @p name runs with a refresh preset, @p fast its 150 ms heal window
 *  (racing, sprint): "auto" is scattered with it and classic otherwise.
 *  Flight 12-02 (P1, 60 fps): a refreshed block lost 0.5-1.5 % of its fine
 *  detail with scattered, spread out, against 1.4-2.6 % in a band with rows
 *  and 5-9.5 % with classic.  -1 for an unknown name. */
int ar9311_refresh_style(const char *name, int fast);

/** 1 for a field the backend reads only at start (a set needs a restart),
 *  0 for a field it applies live. */
int ar9311_field_is_restart_only(const char *field_key);

#endif /* AR9311_VALIDATION_H */
