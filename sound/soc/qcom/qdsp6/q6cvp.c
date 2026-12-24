// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvp.h"
#include "q6dsp-common.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169

#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198

#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D

#define VSS_MODULE_CVD_GENERIC				0x0001316E

#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO		0x0001328F
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO		0x0001328E
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO		0x00013290
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO		0x00013254
#define VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO	0x00013255
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO		0x00013253

#define VOC_SET_MEDIA_FORMAT_PARAM_TOKEN		2

#define VSS_NUM_CHANNELS_MAX 8

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

struct vss_param_endpoint_media_format_info {
	u32 port_id;
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_param_vocproc_dev_channel_info {
	u32 num_channels;
	u32 bits_per_sample;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_icommon_param_data {
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;

	union {
		struct vss_param_endpoint_media_format_info media_format_info;
		struct vss_param_vocproc_dev_channel_info channel_info;
	};
} __packed;

struct vss_icommon_cmd_set_param_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Pointer to the unique identifier for an address. What type of
	 * address? DMA? Device-specific memory? Please direct inquiries of
	 * this type to the SoC manufacturer.
	 *
	 * Anyway, the most important information for this parameter is that
	 * this field is set to zero if the data is in-band, i.e. in the same
	 * packet.
	 */
	u32 mem_handle;

	/*
	 * This field is ignored if you are only paying attention to this
	 * documentation of the fields. Otherwise, refer to your own
	 * documentation. I did not ask for this, and will not fully document
	 * it if its accuracy cannot be measured.
	 */
	u64 mem_address;

	/*
	 * Just set this to the size of the parameter data.
	 */
	u32 mem_size;

	struct vss_icommon_param_data param_data;
} __packed;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo)
{
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;

	cmd.tx_topology_id = tx_topo;
	cmd.rx_topology_id = rx_topo;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port,
						u32 tx_topo, u32 rx_topo,
						int ec_ref_port)
{
	/*
	 * According to downstream, the v3 parameters are the exact same, with
	 * the only difference being the opcode.
	 */
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3;

	cmd.tx_topology_id = tx_topo;
	cmd.rx_topology_id = rx_topo;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	if (ec_ref_port >= 0) {
		cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING;
		cmd.ec_ref_port_id = ec_ref_port;
	} else {
		cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
		cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;
	}

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create_v3);

/*
 * Voice RX (downlink) channel layout. The CVD vocproc renders the far end as
 * FL+FR by default, which on boards whose second speaker sits next to the
 * handset microphone (OnePlus 7T: earpiece amp on FL, bottom loudspeaker on
 * FR) feeds the far end's audio back into the uplink as echo. Setting this to
 * 1 makes the vocproc mono on FL only. Read at call setup, so it applies to
 * the next call.
 */
static unsigned int rx_channels = 2;
module_param(rx_channels, uint, 0644);
MODULE_PARM_DESC(rx_channels, "voice RX vocproc channels: 2 = FL+FR (default), 1 = FL only");

static bool q6cvp_mono(bool is_tx, const struct q6voice_port_format *fmt)
{
	if (fmt->channels)
		return fmt->channels == 1;

	return is_tx || READ_ONCE(rx_channels) == 1;
}

static int __q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx,
				     const struct q6voice_port_format *fmt,
				     u32 param_id)
{
	bool mono = q6cvp_mono(is_tx, fmt);
	struct vss_icommon_cmd_set_param_v2_cmd cmd;

	cmd.hdr.pkt_size = offsetof(struct vss_icommon_cmd_set_param_v2_cmd,
				    param_data.channel_info)
			 + sizeof(struct vss_param_vocproc_dev_channel_info);
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;

	cmd.mem_handle = 0;
	cmd.mem_size = offsetof(struct vss_icommon_param_data, channel_info)
		     + sizeof(struct vss_param_vocproc_dev_channel_info);

	cmd.param_data.module_id = VSS_MODULE_CVD_GENERIC;
	cmd.param_data.param_id = param_id;
	cmd.param_data.param_size = sizeof(struct vss_param_vocproc_dev_channel_info);
	cmd.param_data.reserved = 0;

	if (mono)
		cmd.param_data.channel_info.num_channels = 1;
	else
		cmd.param_data.channel_info.num_channels = 2;

	cmd.param_data.channel_info.bits_per_sample = 16;
	cmd.param_data.channel_info.channel_mapping[0] = PCM_CHANNEL_FL;

	if (mono)
		cmd.param_data.channel_info.channel_mapping[1] = 0;
	else
		cmd.param_data.channel_info.channel_mapping[1] = PCM_CHANNEL_FR;

	cmd.param_data.channel_info.channel_mapping[2] = 0;
	cmd.param_data.channel_info.channel_mapping[3] = 0;
	cmd.param_data.channel_info.channel_mapping[4] = 0;
	cmd.param_data.channel_info.channel_mapping[5] = 0;
	cmd.param_data.channel_info.channel_mapping[6] = 0;
	cmd.param_data.channel_info.channel_mapping[7] = 0;

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx,
			    const struct q6voice_port_format *fmt)
{
	return __q6cvp_send_channel_info(cvp, is_tx, fmt,
					 is_tx ? VSS_PARAM_VOCPROC_TX_CHANNEL_INFO
					       : VSS_PARAM_VOCPROC_RX_CHANNEL_INFO);
}
EXPORT_SYMBOL_GPL(q6cvp_send_channel_info);

static int __q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx,
				     const struct q6voice_port_format *fmt,
				     u32 param_id)
{
	bool mono = q6cvp_mono(is_tx, fmt);
	struct vss_icommon_cmd_set_param_v2_cmd cmd;

	cmd.hdr.pkt_size = offsetof(struct vss_icommon_cmd_set_param_v2_cmd,
				    param_data.media_format_info)
			 + sizeof(struct vss_param_endpoint_media_format_info);
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;

	cmd.mem_handle = 0;
	cmd.mem_size = offsetof(struct vss_icommon_param_data, media_format_info)
		     + sizeof(struct vss_param_endpoint_media_format_info);

	cmd.param_data.module_id = VSS_MODULE_CVD_GENERIC;
	cmd.param_data.param_id = param_id;
	cmd.param_data.param_size = sizeof(struct vss_param_endpoint_media_format_info);
	cmd.param_data.reserved = 0;

	cmd.param_data.media_format_info.port_id = port_id;

	if (mono)
		cmd.param_data.media_format_info.num_channels = 1;
	else
		cmd.param_data.media_format_info.num_channels = 2;

	cmd.param_data.media_format_info.bits_per_sample = 16;
	cmd.param_data.media_format_info.sample_rate = fmt->rate ?: 48000;
	cmd.param_data.media_format_info.channel_mapping[0] = PCM_CHANNEL_FL;

	if (mono)
		cmd.param_data.media_format_info.channel_mapping[1] = 0;
	else
		cmd.param_data.media_format_info.channel_mapping[1] = PCM_CHANNEL_FR;

	cmd.param_data.media_format_info.channel_mapping[2] = 0;
	cmd.param_data.media_format_info.channel_mapping[3] = 0;
	cmd.param_data.media_format_info.channel_mapping[4] = 0;
	cmd.param_data.media_format_info.channel_mapping[5] = 0;
	cmd.param_data.media_format_info.channel_mapping[6] = 0;
	cmd.param_data.media_format_info.channel_mapping[7] = 0;

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx,
			    const struct q6voice_port_format *fmt)
{
	return __q6cvp_send_media_format(cvp, port_id, is_tx, fmt,
					 is_tx ? VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO
					       : VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO);
}
EXPORT_SYMBOL_GPL(q6cvp_send_media_format);

/*
 * Describe the echo reference, which is the RX (downlink) signal. Downstream
 * sends the channel layout for every call and the port format only when the
 * reference is taken from an AFE port (EC_EXT_MIXING).
 */
int q6cvp_send_ec_ref_info(struct q6voice_session *cvp, int ec_ref_port,
			   const struct q6voice_port_format *rx_fmt)
{
	int ret;

	ret = __q6cvp_send_channel_info(cvp, false, rx_fmt,
					VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO);
	if (ret || ec_ref_port < 0)
		return ret;

	return __q6cvp_send_media_format(cvp, ec_ref_port, false, rx_fmt,
					 VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO);
}
EXPORT_SYMBOL_GPL(q6cvp_send_ec_ref_info);

struct vss_icommon_param_hdr {
	__le32 module_id;
	__le32 param_id;
	__le16 param_size;
	__le16 reserved;
} __packed;

struct vss_icommon_cmd_set_param_v2_raw {
	struct apr_hdr hdr;
	u32 mem_handle;
	u64 mem_address;
	u32 mem_size;
	u8 data[];
} __packed;

#define Q6CVP_MAX_PARAM_SIZE	1024

/**
 * q6cvp_set_params() - send module calibration to a vocproc, in band
 * @cvp: session, topology committed and not enabled yet
 * @data: packed {module, param, u16 size, u16 0, payload padded to 4} blocks
 * @len: length of @data
 *
 * One command per block, so that a refused block can be named.
 */
int q6cvp_set_params(struct q6voice_session *cvp, const u8 *data, size_t len)
{
	struct vss_icommon_cmd_set_param_v2_raw *cmd;
	int ret = 0;

	cmd = kzalloc(sizeof(*cmd) + sizeof(struct vss_icommon_param_hdr) +
		      Q6CVP_MAX_PARAM_SIZE, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	while (len) {
		const struct vss_icommon_param_hdr *ph = (const void *)data;
		size_t size, block;

		if (len < sizeof(*ph)) {
			ret = -EINVAL;
			break;
		}

		size = le16_to_cpu(ph->param_size);
		block = sizeof(*ph) + ALIGN(size, 4);
		if (!size || size > Q6CVP_MAX_PARAM_SIZE || block > len) {
			ret = -EINVAL;
			break;
		}

		memset(&cmd->hdr, 0, sizeof(cmd->hdr));
		cmd->hdr.pkt_size = sizeof(*cmd) + block;
		cmd->hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
		cmd->mem_size = block;
		memcpy(cmd->data, data, block);

		ret = q6voice_common_send(cvp, &cmd->hdr);
		if (ret) {
			dev_err(cvp->dev, "module %#x param %#x (%zu bytes) refused: %d\n",
				le32_to_cpu(ph->module_id),
				le32_to_cpu(ph->param_id), size, ret);
			break;
		}

		data += block;
		len -= block;
	}

	kfree(cmd);
	return ret;
}
EXPORT_SYMBOL_GPL(q6cvp_set_params);

int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_topology_commit);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL");
