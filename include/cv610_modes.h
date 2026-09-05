#ifndef CV610_MODES_H
#define CV610_MODES_H

#include <stddef.h>
#include <stdint.h>

/* One sensor mode of the CV610 graph.
 *
 * Mirrors the mode table each sensor plugin keeps to itself — nothing in the
 * MPP API reports a mode's bit depth or its expected input clock, and both are
 * needed before the sensor is even probed.  Config validation, pipeline setup,
 * and /api/v1/modes all read these tables so the facts cannot drift apart.
 *
 * width/height here are what the SENSOR captures.  The encoded size is
 * video0.size and is reached by scaling in VPSS, so the two are independent
 * — see cv610_mode_check_output(). */
typedef struct {
	uint32_t width;
	uint32_t height;
	uint32_t fps;
	uint32_t raw_bit;          /* MIPI RAW bit depth carried by this mode */
	uint32_t sensor_clock_hz;  /* MCLK the mode's line timing assumes */
	const char *desc;          /* /api/v1/modes label */
	/* ot_isp_pub_attr.sns_mode: 0 lets the plugin match the mode by capture
	 * size and rate; nonzero names one it never picks that way. */
	uint8_t sns_mode;
} Cv610SensorMode;

#define CV610_SENSOR_LANES_MAX 4

/* How a board wires and drives the capture graph, beyond the lane map.  A
 * sensor row without one (board NULL) runs the IMX662 bring-up board's
 * graph: MIPI combo 0 as one 4-lane link, VI dev 0, VENC channel 0.
 *
 * The values for the Caddx Ascent (OS02K10) are the stock firmware's, read
 * from its /proc/umap/{mipi_rx,vi,vpss,venc} and its do_init_vi_vpss() (see
 * documentation/os02k10/OS02K10_ASCENT_REGISTER_RE.md); each field says
 * what went wrong on the Ascent without it. */
typedef struct {
	/* MIPI combo device, and whether the PHY is split into two 2-lane
	 * ports ("2+2", lane_divide_mode_t 1) instead of one 4-lane link.  The
	 * Ascent's OS02K10 sits on combo 1 of the 2+2 split, which only takes
	 * the odd PHY lanes (its row's lane_id is { 1, 3 }). */
	int mipi_dev;
	int lane_divide_2_2;
	/* VI device the combo lands on, its component mask and its data
	 * sequence (YVYU instead of YUYV: a board choice, data_type stays
	 * raw). */
	int vi_dev;
	uint32_t vi_comp_mask0;
	int vi_data_seq_yvyu;
	/* Name the pipe as a single-pipe, non-WDR fusion group and turn the
	 * pipe's 3DNR on.  Without the group VPSS took every online frame
	 * ("start_suc") and faulted it ("frame_err") one for one. */
	int online_fusion_grp;
	/* The VPSS group runs at the capture rate instead of -1/-1; with -1/-1
	 * frame_err tracked start_suc too. */
	int vpss_grp_rate_match;
	/* VI pipe and VPSS group interrupt at EARLY_END, height - 100, and the
	 * VPSS channel hands rows on after 128 lines, as stock does. */
	int vi_vpss_early_end;
	/* VENC channel the stream is encoded on (stock Ascent: 1), and whether
	 * the channel may be created by-frame: stock runs by_frame=n, and a
	 * by_frame channel never showed a nonzero cur_packs on the Ascent while
	 * VEDU_0 kept encoding. */
	int venc_chn;
	int venc_by_slice;
	/* Request an IDR right after the VENC bind instead of waiting for the
	 * first GOP boundary. */
	int venc_idr_at_start;
} Cv610Board;

/* One sensor the CV610 backend drives: the userspace plugin it dlopens, what
 * the ISP binds it as, how the board routes its lanes, and its modes.  Adding
 * a sensor is one row in cv610_modes.c plus its mode table. */
typedef struct {
	const char *name;          /* the system's name for the part ($SENSOR) */
	const char *plugin_path;   /* dlopen'd userspace sensor driver */
	const char *obj_symbol;    /* its exported ot_isp_sns_obj */
	int sns_id;                /* ot_sensor_id the ISP binds; must match
	                            * the plugin's own *_ID */
	const Cv610SensorMode *modes;
	size_t mode_count;
	/* The MIPI-RX PHY lane carrying each of the sensor's data lanes, in the
	 * sensor's lane order; -1 past the last.  This is the board's wiring, not
	 * the part's: the same sensor on a board that routes fewer lanes is its
	 * own row, with the modes that many lanes can carry. */
	int8_t lane_id[CV610_SENSOR_LANES_MAX];
	/* The rest of the board's wiring; NULL = cv610_board_default(). */
	const Cv610Board *board;
	/* ot_isp_bayer_format of the RAW the part delivers (0 RGGB, 1 GRBG,
	 * 2 GBRG, 3 BGGR).  The ISP debayers by it; a wrong phase swaps red and
	 * blue.  A tuning .bin cannot correct it: cv610_pq_bin keeps the
	 * pipeline's ISP mode over the .bin's. */
	int bayer;
} Cv610Sensor;

/* sensor->board, or the IMX662 bring-up board's graph when the row has none
 * (or sensor is NULL).  Never NULL. */
const Cv610Board *cv610_sensor_board(const Cv610Sensor *sensor);

/* The sensor with this name, ignoring case, or NULL. */
const Cv610Sensor *cv610_sensor_find(const char *name);

/* The sensor this process drives: the one $SENSOR names, else IMX662, the
 * part this backend served before it had a table.  Never NULL.
 *
 * $SENSOR is the u-boot `sensor` name: OpenIPC's rcS exports it, its module
 * loader brings the sensor up by it, and S95waybeam asks fw_printenv/ipcinfo
 * when started without it.  A row the u-boot name cannot reach -- a wiring
 * variant such as imx335_2l, which sys_config would not know as a sensor --
 * is named by SENSOR= in /etc/waybeam-cv610.conf, which S95waybeam reads
 * first.  It picks the plugin and the mode table; waybeam's
 * own load-cv610-online loads the modules by CV610_SENSOR_PROFILE instead, a
 * boot clock the daemon then overrides per mode.  The daemon never changes its
 * environment, so every call answers the same. */
const Cv610Sensor *cv610_sensor_current(void);

/* Resolve sensor.mode + video0.fps to one mode, the way SigmaStar's
 * sensor_select() resolves sensor.mode + video0.fps against MI_SNR_GetRes():
 * an explicit index wins and must exist, otherwise the frame rate is a TARGET
 * rather than a command and the closest usable mode is chosen.  The auto
 * choice first keeps the modes whose capture is at least the requested encode
 * size (width x height; 0x0 fits every mode), and falls back to all modes only
 * when none is, so cv610_mode_check_output() can name the size problem against
 * the mode the rate picked.
 *
 *   forced_mode >= 0   that index, or NULL when the table has no such index
 *   forced_mode <  0   exact rate if a mode has it (the first row wins); else
 *                      the slowest mode still faster than the target; else
 *                      the fastest mode
 *   target_fps == 0    NULL — nothing to select against
 *
 * Three deliberate divergences from SigmaStar's scoring (sensor_select.c):
 *  - a target above every mode clamps to the fastest.  SigmaStar scores
 *    fps_excess at 0 for every mode BELOW the target, so it falls back to
 *    table order -- the slowest mode.  That rarely fires there because its
 *    modes carry min-max fps ranges; on this point-fps table it would fire
 *    constantly, and answering "100" to a request for "120" is what the
 *    operator meant.
 *  - a mode that fits but is slower beats one that keeps up but is too small:
 *    SigmaStar ranks those the other way round, then fails the size check.
 *    So 2592x1944@60 on IMX335 runs at 40 fps instead of being refused.
 *  - modes at the same rate are told apart by table order, not resolution
 *    distance: tables list the preferred mode first (IMX335 lists the full
 *    5 MP RAW12 capture, which keeps vertical flip, ahead of its crop).
 *
 * *out_index (optional) receives the table index, or -1 when NULL is returned.
 * A caller that acts on the result must report a substituted rate: the sensor
 * runs at the MODE's rate, not the requested one. */
const Cv610SensorMode *cv610_mode_select(const Cv610Sensor *sensor,
	int forced_mode, uint32_t target_fps, uint32_t width, uint32_t height,
	int *out_index);

/* Whether an encoded geometry can be produced from this mode.  Returns NULL
 * when it can, or a static reason string.  A zero width AND height mean
 * "the mode's own size" and always pass. */
const char *cv610_mode_check_output(const Cv610SensorMode *mode,
	uint32_t width, uint32_t height);

/* The encoded geometry to use, resolving 0x0 to the mode's own size rounded
 * down to the multiple of 8 an explicit size must be. */
void cv610_mode_resolve_output(const Cv610SensorMode *mode,
	uint32_t req_width, uint32_t req_height,
	uint32_t *out_width, uint32_t *out_height);

#endif /* CV610_MODES_H */
