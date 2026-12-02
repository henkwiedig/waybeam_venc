#include "ar9311_focus.h"

#include "ar9311_validation.h"
#include "pipeline_common.h"

#include <math.h>
#include <string.h>

int ar9311_focus_columns(const VencConfig *cfg, int32_t *cols)
{
	const int n = AR9311_WIDTH / AR9311_FOCUS_COL_PX;
	int qp = cfg->fpv.roi_qp, steps = (int)cfg->fpv.roi_steps, i, shift;
	float center = (float)cfg->fpv.roi_center;
	double bits = 0.0;

	memset(cols, 0, AR9311_ENCODER_FOCUS_COLUMNS * sizeof(*cols));
	if (!cfg->fpv.roi_enabled || qp == 0)
		return 0;
	if (qp < -AR9311_FOCUS_QP_MAX)
		qp = -AR9311_FOCUS_QP_MAX;
	if (qp > AR9311_FOCUS_QP_MAX)
		qp = AR9311_FOCUS_QP_MAX;
	if (steps < 1)
		steps = 1;
	if (steps > PIPELINE_ROI_MAX_STEPS)
		steps = PIPELINE_ROI_MAX_STEPS;
	if (center < 0.1f)
		center = 0.1f;
	if (center > 0.9f)
		center = 0.9f;
	pipeline_common_roi_columns(AR9311_WIDTH, AR9311_HEIGHT, center, qp,
		steps, AR9311_FOCUS_COL_PX, cols, n);
	for (i = 0; i < n; i++)
		bits += pow(2.0, -cols[i] / 6.0);
	shift = (int)lround(6.0 * log2(bits / n));
	for (i = 0; i < n; i++)
		cols[i] += shift;
	return 1;
}

double ar9311_focus_trim_step(double trim, double ratio)
{
	double f;

	if (!(ratio > 0.0) || (ratio > 0.97 && ratio < 1.03))
		return trim;
	f = pow(ratio, -0.75);
	if (f < 0.75)
		f = 0.75;
	if (f > 4.0 / 3.0)
		f = 4.0 / 3.0;
	trim *= f;
	if (trim < AR9311_FOCUS_TRIM_MIN)
		trim = AR9311_FOCUS_TRIM_MIN;
	if (trim > AR9311_FOCUS_TRIM_MAX)
		trim = AR9311_FOCUS_TRIM_MAX;
	return trim;
}
