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

double ar9311_focus_rate_factor(uint32_t kbps)
{
	/* delivered / target with the shifted regions, P1 bench 12-02 */
	static const struct {
		double kbps, ratio;
	} bench[] = { { 1000.0, 1.49 }, { 2000.0, 1.11 }, { 3000.0, 0.95 } };
	const int n = (int)(sizeof(bench) / sizeof(bench[0]));
	double k = (double)kbps, ratio = bench[n - 1].ratio, factor;
	int i;

	if (k <= bench[0].kbps)
		ratio = bench[0].ratio;
	for (i = 1; i < n; i++)
		if (k > bench[i - 1].kbps && k <= bench[i].kbps) {
			ratio = bench[i - 1].ratio + (bench[i].ratio -
				bench[i - 1].ratio) * (k - bench[i - 1].kbps) /
				(bench[i].kbps - bench[i - 1].kbps);
			break;
		}
	factor = 1.0 / ratio;
	return factor > 1.0 ? 1.0 : factor;
}
