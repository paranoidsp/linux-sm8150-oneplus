// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	u32 tx_topo;
	bool cal_pending;
	bool no_tx_processing;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	struct q6voice_port_format tx_fmt, rx_fmt;
	u32 tx_topo, rx_topo;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
	struct delayed_work cal_work;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_3;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

static inline struct q6voice_session *session_create(enum q6voice_path_type type,
						     int tx_port, int rx_port,
						     u32 tx_topo, u32 rx_topo)
{
	return q6cvp_session_create(type, tx_port, rx_port, tx_topo, rx_topo);
}

/*
 * Echo cancellation test knobs, read at call setup, all off by default.
 *
 * The echo canceller topologies (SM_ECNS) keep the microphone silent until
 * their module is calibrated. tx_cal names a firmware file with that
 * calibration; it is made on the phone from the vendor's own ACDB files.
 */
static char *tx_cal = "";
module_param(tx_cal, charp, 0644);
MODULE_PARM_DESC(tx_cal, "voice TX calibration firmware file (empty = none)");

static bool ec_ref;
module_param(ec_ref, bool, 0644);
MODULE_PARM_DESC(ec_ref, "describe the echo reference to the vocproc");

static bool ec_ref_ext;
module_param(ec_ref_ext, bool, 0644);
MODULE_PARM_DESC(ec_ref_ext, "take the echo reference from the RX AFE port (needs ec_ref)");

static unsigned int tx_cal_delay_ms;
module_param(tx_cal_delay_ms, uint, 0644);
MODULE_PARM_DESC(tx_cal_delay_ms, "send tx_cal this long after the voice path started (0 = before)");

/*
 * A test knob for a quiet far end: digital gain on the voice RX path, Q13
 * (8192 = unity), read when a voice session starts, 0 = send nothing. The
 * phone's own calibration leaves these gain modules at unity and switched
 * off. Held to +6 dB: it comes on top of the amplifier's level at the ear.
 */
#define Q6VOICE_RX_GAIN_MODULE	0x00010EF9
#define Q6VOICE_RX_GAIN_MODULE2	0x00010EFA
#define Q6VOICE_RX_VOL_MODULE	0x00010F20	/* always on: has no enable parameter */
#define Q6VOICE_PARAM_ENABLE	0x00010E00
#define Q6VOICE_PARAM_GAIN	0x00010E13
#define Q6VOICE_RX_GAIN_UNITY	0x2000
#define Q6VOICE_RX_GAIN_MAX	0x4000
static unsigned int rx_gain;
module_param(rx_gain, uint, 0644);
MODULE_PARM_DESC(rx_gain, "voice RX digital gain, Q13, 8192..16384 (0 = leave alone)");

/* Which of these the default RX topology holds is not documented: ask it. Only ever one of them gets the gain. */
static unsigned int rx_gain_module = Q6VOICE_RX_GAIN_MODULE;
module_param(rx_gain_module, uint, 0644);
MODULE_PARM_DESC(rx_gain_module, "module that rx_gain goes to: 0x10ef9 (default), 0x10efa or 0x10f20");

#define Q6VOICE_CAL_MAGIC	0x43563651	/* "Q6VC" */
#define Q6VOICE_CAL_VERSION	1

struct q6voice_cal_hdr {
	__le32 magic;
	__le32 version;
	__le32 topology;
	__le32 size;
} __packed;

/* Copy the calibration's name, which can change at any time; false if none is set */
static bool q6voice_tx_cal_name(char *name, size_t len)
{
	char *stripped;

	kernel_param_lock(THIS_MODULE);
	strscpy(name, tx_cal, len);
	kernel_param_unlock(THIS_MODULE);

	/* sysfs keeps the newline of "echo name > tx_cal" */
	stripped = strim(name);
	if (stripped != name)
		memmove(name, stripped, strlen(stripped) + 1);

	return name[0];
}

static struct q6voice_session *session_setup_v3(const struct q6voice_path *p,
						int tx_port, int rx_port,
						u32 tx_topo, u32 rx_topo)
{
	bool ref = READ_ONCE(ec_ref) && tx_topo != VSS_IVOCPROC_TOPOLOGY_ID_NONE;
	int ec_port = ref && READ_ONCE(ec_ref_ext) ? rx_port : -1;
	struct q6voice_session *cvp;

	cvp = q6cvp_session_create_v3(p->type, tx_port, rx_port, tx_topo, rx_topo,
				      ec_port);
	if (IS_ERR(cvp))
		return cvp;

	q6cvp_send_channel_info(cvp, false, &p->rx_fmt);
	q6cvp_send_channel_info(cvp, true, &p->tx_fmt);

	q6cvp_send_media_format(cvp, rx_port, false, &p->rx_fmt);
	q6cvp_send_media_format(cvp, tx_port, true, &p->tx_fmt);

	if (ref)
		q6cvp_send_ec_ref_info(cvp, ec_port, &p->rx_fmt);

	q6cvp_topology_commit(cvp);

	return cvp;
}

static int q6voice_send_tx_cal(struct device *dev, struct q6voice_session *cvp,
			       u32 tx_topo, const char *name)
{
	const struct q6voice_cal_hdr *hdr;
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;

	hdr = (const void *)fw->data;
	if (fw->size < sizeof(*hdr) ||
	    le32_to_cpu(hdr->magic) != Q6VOICE_CAL_MAGIC ||
	    le32_to_cpu(hdr->version) != Q6VOICE_CAL_VERSION ||
	    le32_to_cpu(hdr->topology) != tx_topo ||
	    le32_to_cpu(hdr->size) != fw->size - sizeof(*hdr)) {
		dev_err(dev, "%s is not a calibration for topology %#x\n",
			name, tx_topo);
		ret = -EINVAL;
	} else {
		ret = q6cvp_set_params(cvp, fw->data + sizeof(*hdr),
				       fw->size - sizeof(*hdr));
	}

	release_firmware(fw);
	return ret;
}

static struct q6voice_session *session_create_v3(struct device *dev,
						 const struct q6voice_path *p,
						 int tx_port, int rx_port,
						 u32 tx_topo, u32 rx_topo)
{
	struct q6voice_session *cvp;
	char name[64];
	int ret;

	cvp = session_setup_v3(p, tx_port, rx_port, tx_topo, rx_topo);
	if (IS_ERR(cvp) || tx_topo == VSS_IVOCPROC_TOPOLOGY_ID_NONE ||
	    READ_ONCE(tx_cal_delay_ms) || !q6voice_tx_cal_name(name, sizeof(name)))
		return cvp;

	ret = q6voice_send_tx_cal(dev, cvp, tx_topo, name);
	if (!ret) {
		dev_info(dev, "voice TX topology %#x calibrated\n", tx_topo);
		return cvp;
	}

	/* Uncalibrated, the caller would hear nothing: echo is the lesser evil. */
	dev_err(dev, "voice TX calibration failed (%d), using no TX processing\n",
		ret);
	q6voice_session_release(cvp);
	return session_setup_v3(p, tx_port, rx_port,
				VSS_IVOCPROC_TOPOLOGY_ID_NONE, rx_topo);
}

/* Returns 0 if there was nothing to send or the DSP took it */
static int q6voice_send_rx_gain(struct device *dev, struct q6voice_session *cvp)
{
	unsigned int gain = READ_ONCE(rx_gain);
	unsigned int module = READ_ONCE(rx_gain_module);
	struct {
		__le32 module, param;
		__le16 size, reserved;
		__le32 value;
	} __packed block[2];
	int i, n, ret;

	if (!gain)
		return 0;
	gain = clamp_t(unsigned int, gain, Q6VOICE_RX_GAIN_UNITY, Q6VOICE_RX_GAIN_MAX);

	switch (module) {
	case Q6VOICE_RX_GAIN_MODULE:
	case Q6VOICE_RX_GAIN_MODULE2:
		n = 2;
		break;
	case Q6VOICE_RX_VOL_MODULE:
		n = 1;
		break;
	default:
		dev_warn(dev, "voice RX gain: %#x is not a gain module\n", module);
		return 0;
	}

	for (i = 0; i < n; i++) {
		block[i].module = cpu_to_le32(module);
		block[i].size = cpu_to_le16(sizeof(block[i].value));
		block[i].reserved = 0;
	}
	/* the gain first, so that switching the module on is never louder than asked */
	block[0].param = cpu_to_le32(Q6VOICE_PARAM_GAIN);
	block[0].value = cpu_to_le32(gain);
	block[1].param = cpu_to_le32(Q6VOICE_PARAM_ENABLE);
	block[1].value = cpu_to_le32(1);

	ret = q6cvp_set_params(cvp, (const u8 *)block, n * sizeof(block[0]));
	if (ret)
		dev_warn(dev, "voice RX gain %#x to module %#x refused: %d\n",
			 gain, module, ret);
	else
		dev_info(dev, "voice RX gain %#x set in module %#x\n", gain, module);

	return ret;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvs, *cvp;
	bool retry_rx_gain = false;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	if (!cvs) {
		/*
		 * Older CVD versions pass audio without a CVS session,
		 * so carry on if the modem stream cannot be joined.
		 */
		cvs = q6cvs_session_create(p->type);
		if (IS_ERR(cvs)) {
			dev_warn(dev, "failed to join voice stream: %ld\n",
				 PTR_ERR(cvs));
			cvs = NULL;
		}
		p->runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		p->runtime->tx_topo = p->runtime->no_tx_processing ?
				      VSS_IVOCPROC_TOPOLOGY_ID_NONE : p->tx_topo;
		if (p->v->cvd_v2_3)
			cvp = session_create_v3(dev, p,
						q6afe_get_port_id(p->tx_port),
						q6afe_get_port_id(p->rx_port),
						p->runtime->tx_topo, p->rx_topo);
		else
			cvp = session_create(p->type,
					     q6afe_get_port_id(p->tx_port),
					     q6afe_get_port_id(p->rx_port),
					     p->runtime->tx_topo, p->rx_topo);

		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
		if (p->v->cvd_v2_3)
			retry_rx_gain = q6voice_send_rx_gain(dev, cvp);
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	if (cvs) {
		ret = q6cvs_set_mute(cvs, true, false);
		if (ret)
			dev_warn(dev, "failed to unmute voice tx: %d\n", ret);
		ret = q6cvs_set_mute(cvs, false, false);
		if (ret)
			dev_warn(dev, "failed to unmute voice rx: %d\n", ret);
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	/* Some modules take parameters only once the path runs */
	if (retry_rx_gain)
		q6voice_send_rx_gain(dev, cvp);

	if (p->v->cvd_v2_3 && READ_ONCE(tx_cal_delay_ms) &&
	    p->runtime->tx_topo != VSS_IVOCPROC_TOPOLOGY_ID_NONE) {
		p->runtime->cal_pending = true;
		mod_delayed_work(system_wq, &p->cal_work,
				 msecs_to_jiffies(READ_ONCE(tx_cal_delay_ms)));
	}

	return ret;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc_obj(*p->runtime, GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);
}

/*
 * Some calibration is refused until sound flows. Send it into the running
 * path; if it is refused even then, start again with no TX processing, since
 * an uncalibrated canceller keeps the microphone silent.
 */
static void q6voice_cal_work(struct work_struct *work)
{
	struct q6voice_path *p = container_of(to_delayed_work(work),
					      struct q6voice_path, cal_work);
	struct device *dev = p->v->dev;
	struct q6voice_path_runtime *runtime;
	char name[64];
	int ret;

	mutex_lock(&p->lock);
	runtime = p->runtime;
	if (!runtime || runtime->started != 3 || !runtime->cal_pending)
		goto out;
	runtime->cal_pending = false;

	if (!q6voice_tx_cal_name(name, sizeof(name)))
		goto out;

	ret = q6voice_send_tx_cal(dev, runtime->sessions[Q6VOICE_SERVICE_CVP],
				  runtime->tx_topo, name);
	if (!ret) {
		dev_info(dev, "voice TX topology %#x calibrated while running\n",
			 runtime->tx_topo);
		goto out;
	}

	dev_err(dev, "voice TX calibration failed while running (%d), using no TX processing\n",
		ret);
	q6voice_path_stop(p);
	q6voice_session_release(runtime->sessions[Q6VOICE_SERVICE_CVP]);
	runtime->sessions[Q6VOICE_SERVICE_CVP] = NULL;
	runtime->no_tx_processing = true;
	ret = q6voice_path_start(p);
	if (ret) {
		/* As after a failed start: there is nothing left to stop */
		runtime->started &= ~BIT(true);
		dev_err(dev, "failed to restart path %d: %d\n", p->type, ret);
	}
out:
	mutex_unlock(&p->lock);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3) {
		p->runtime->cal_pending = false;
		cancel_delayed_work(&p->cal_work);
		q6voice_path_stop(p);
	}

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		cancel_delayed_work_sync(&p->cal_work);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->cvd_v2_3 = cvd_v2_3;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
		mutex_init(&p->lock);
		INIT_DELAYED_WORK(&p->cal_work, q6voice_cal_work);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

/* Takes effect with the next voice session, as the port itself does */
void q6voice_set_port_format(struct q6voice *v, enum q6voice_path_type path,
			     bool capture,
			     const struct q6voice_port_format *fmt)
{
	struct q6voice_path *p = &v->paths[path];

	guard(mutex)(&p->lock);
	if (capture)
		p->tx_fmt = *fmt;
	else
		p->rx_fmt = *fmt;
}
EXPORT_SYMBOL_GPL(q6voice_set_port_format);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_topo;
	else
		return p->rx_topo;
}
EXPORT_SYMBOL_GPL(q6voice_get_topology);

void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, u32 topo)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_topo = topo;
	else
		p->rx_topo = topo;
}
EXPORT_SYMBOL_GPL(q6voice_set_topology);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL");
