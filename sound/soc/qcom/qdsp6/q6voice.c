// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	u32 tx_topo, rx_topo;
	u32 rx_vol_step;
	bool tx_mute;
	bool rx_mute;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_3;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

static struct q6voice_session *session_create_v3(struct device *dev,
						 enum q6voice_path_type type,
						 int tx_port, int rx_port,
						 u32 tx_topo, u32 rx_topo)
{
	struct q6voice_session *cvp;
	int ret;

	cvp = q6cvp_session_create_v3(type, tx_port, rx_port, tx_topo, rx_topo);
	if (IS_ERR(cvp)) {
		dev_err(dev, "cvp create v3 failed (tx_topo=%#x rx_topo=%#x): %ld\n",
			tx_topo, rx_topo, PTR_ERR(cvp));
		if (tx_topo != VSS_IVOCPROC_TOPOLOGY_ID_NONE ||
		    rx_topo != VSS_IVOCPROC_TOPOLOGY_ID_NONE) {
			dev_info(dev, "retrying cvp create v3 with NONE topology\n");
			cvp = q6cvp_session_create_v3(type, tx_port, rx_port,
						      VSS_IVOCPROC_TOPOLOGY_ID_NONE,
						      VSS_IVOCPROC_TOPOLOGY_ID_NONE);
		}
		if (IS_ERR(cvp))
			return cvp;
	}

	ret = q6cvp_send_channel_info(cvp, false);
	if (ret)
		dev_warn(dev, "cvp rx channel_info failed: %d\n", ret);

	ret = q6cvp_send_channel_info(cvp, true);
	if (ret)
		dev_warn(dev, "cvp tx channel_info failed: %d\n", ret);

	ret = q6cvp_send_media_format(cvp, rx_port, false);
	if (ret)
		dev_warn(dev, "cvp rx media_format failed: %d\n", ret);

	ret = q6cvp_send_media_format(cvp, tx_port, true);
	if (ret)
		dev_warn(dev, "cvp tx media_format failed: %d\n", ret);

	ret = q6cvp_topology_commit(cvp);
	if (ret) {
		dev_err(dev, "cvp topology_commit failed: %d\n", ret);
		q6voice_session_release(cvp);
		return ERR_PTR(ret);
	}

	return cvp;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp;
	int tx_port = p->tx_port ? p->tx_port : SLIMBUS_0_TX;
	int rx_port = p->rx_port ? p->rx_port : QUATERNARY_MI2S_RX;
	int tx_afe = q6afe_get_port_id(tx_port);
	int rx_afe = q6afe_get_port_id(rx_port);
	int ret;

	if (tx_afe < 0 || rx_afe < 0) {
		dev_err(dev, "invalid AFE ports tx=%d(%d) rx=%d(%d)\n",
			tx_port, tx_afe, rx_port, rx_afe);
		return -EINVAL;
	}

	dev_info(dev, "start voice path=%d cvd23=%d tx=%d(%#x) rx=%d(%#x) topo=(%#x,%#x)\n",
		 p->type, p->v->cvd_v2_3, tx_port, tx_afe, rx_port, rx_afe,
		 p->tx_topo, p->rx_topo);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm)) {
			dev_err(dev, "failed to create mvm: %ld\n", PTR_ERR(mvm));
			return PTR_ERR(mvm);
		}
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		if (p->v->cvd_v2_3)
			cvp = session_create_v3(dev, p->type, tx_afe, rx_afe,
						p->tx_topo, p->rx_topo);
		else
			cvp = q6cvp_session_create(p->type, tx_afe, rx_afe,
						   p->tx_topo, p->rx_topo);
		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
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

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	if (p->tx_mute)
		q6cvp_set_mute(cvp, true, true, 20);
	if (p->rx_mute)
		q6cvp_set_mute(cvp, false, true, 20);

	dev_info(dev, "voice path=%d STARTED cleanly!\n", p->type);
	return 0;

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
		p->runtime = kzalloc(sizeof(*p->runtime), GFP_KERNEL);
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

	/* Start MVM/CVP once both RX (0) and TX (1) are active */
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

	dev_info(dev, "stop voice path=%d\n", p->type);

	if (mvm) {
		ret = q6mvm_start(mvm, false);
		if (ret)
			dev_err(dev, "failed to stop voice: %d\n", ret);
		if (cvp) {
			ret = q6mvm_attach(mvm, cvp, false);
			if (ret)
				dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);
		}
	}

	if (cvp) {
		ret = q6cvp_enable(cvp, false);
		if (ret)
			dev_err(dev, "failed to disable cvp: %d\n", ret);
	}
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

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	return capture ? p->tx_port : p->rx_port;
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

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	return capture ? p->tx_topo : p->rx_topo;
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

int q6voice_set_rx_volume(struct q6voice *v, enum q6voice_path_type path,
			  u32 step, u16 ramp_ms)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	p->rx_vol_step = step;
	if (p->runtime && p->runtime->started == 3 &&
	    p->runtime->sessions[Q6VOICE_SERVICE_CVP]) {
		ret = q6cvp_set_rx_volume(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
					  step, ramp_ms);
	}
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_rx_volume);

int q6voice_set_mute(struct q6voice *v, enum q6voice_path_type path,
		     bool is_tx, bool mute, u16 ramp_ms)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (is_tx)
		p->tx_mute = mute;
	else
		p->rx_mute = mute;
	if (p->runtime && p->runtime->started == 3 &&
	    p->runtime->sessions[Q6VOICE_SERVICE_CVP]) {
		ret = q6cvp_set_mute(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
				     is_tx, mute, ramp_ms);
	}
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_mute);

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
		p->rx_port = QUATERNARY_MI2S_RX;
		p->tx_port = SLIMBUS_0_TX;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_NONE;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL");
