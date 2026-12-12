// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;

	/* A variable-sized stream name. */
	char name[20];
} __packed;

#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B

#define VSS_IVOLUME_DIRECTION_TX			0
#define VSS_IVOLUME_DIRECTION_RX			1

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;

	/* VSS_IVOLUME_DIRECTION_TX or VSS_IVOLUME_DIRECTION_RX */
	u16 direction;
	/* 1 = mute, 0 = unmute */
	u16 mute_flag;
	/* Mute/unmute ramp duration in milliseconds */
	u16 ramp_duration_ms;
} __packed;

/*
 * Join the stream the modem created for this voice path. The stream starts
 * muted on newer CVD versions, so it has to be unmuted before the call audio
 * passes in either direction.
 */
struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd = {};
	const char *session_name;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6voice_session_name(path);
	if (session_name)
		strscpy(cmd.name, session_name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_set_mute(struct q6voice_session *cvs, bool capture, bool mute)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;

	cmd.direction = capture ? VSS_IVOLUME_DIRECTION_TX : VSS_IVOLUME_DIRECTION_RX;
	cmd.mute_flag = mute;
	cmd.ramp_duration_ms = 0;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_mute);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL");
