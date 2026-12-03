#ifndef AR9311_FOCUS_H
#define AR9311_FOCUS_H

#include "ar9311_encoder.h"
#include "venc_config.h"

#include <stdint.h>

/* Focus mode (fpv.roi*) on the AR9311: the regions CV610 programs, as QP
 * offsets per 32-pixel column in the builder's wave5 refresh map (kernel
 * patch 0014-media-wave5-focus-qp-offsets, V4L2_CID_WAVE5_FOCUS_QP).  It
 * works only with a refresh map (video0.refreshStyle rows or scattered;
 * auto runs scattered with racing). */
#define AR9311_FOCUS_COL_PX 32

/* Clamped like CV610's cv610_apply_roi_qp(). */
#define AR9311_FOCUS_QP_MAX 20

/** The focus offsets for @p cfg's fpv.roi*: @p cols (AR9311_ENCODER_FOCUS_
 *  COLUMNS of them) get CV610's regions (pipeline_common_roi_columns()), all
 *  shifted so that 2^(-offset/6), the bits a column costs against no offset,
 *  averages 1 over the picture's width.  wave5's rate control does not make
 *  up for the map: on a P1 bench (12-02, scattered, 2 strips) CV610's own
 *  values for roiQp -20 (edges +20, ring +10, centre 0) delivered 36-75 % of
 *  the target and left the centre with less detail, while the shifted ones
 *  (+14, +4, -6) delivered 95-149 % and gave the centre 20-63 % more
 *  detail.  Returns 1 when focus is on (roiEnabled and roiQp not 0), else 0
 *  with all offsets 0. */
int ar9311_focus_columns(const VencConfig *cfg, int32_t *cols);

/** The factor on the encoders' rate while focus is on, so that @p kbps is
 *  what comes out: wave5's rate control does not make up for the map.  From
 *  the P1 bench (12-02, scattered, two strips), where the shifted regions
 *  delivered 1.49 / 1.11 / 0.95 times the target at 1 / 2 / 3 Mbit/s (at
 *  1 Mbit/s the picture QP is ~46, the edges' +14 stops at 51 and the
 *  centre's -6 still costs): 1/ratio, linear between, the 1 Mbit/s value
 *  below.  Never above 1: focus must not ask the encoders for more than the
 *  link was given.  Fixed on purpose: a trim that learnt from what was
 *  delivered (0.103.0) read the encoders trailing a climbing rate as focus
 *  under-delivering, sat at 1.5, and sent the next drop of the link 1.3-1.9x
 *  the new rate (flights 12-03, 126-885 ms of latency).  Above ~3 Mbit/s the
 *  map delivers less than asked (57 % at 15.5 Mbit/s); ar8030-transport's tx
 *  switches focus off there. */
double ar9311_focus_rate_factor(uint32_t kbps);

#endif /* AR9311_FOCUS_H */
