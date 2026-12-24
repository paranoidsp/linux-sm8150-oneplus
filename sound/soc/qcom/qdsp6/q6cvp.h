/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port,
						u32 tx_topo, u32 rx_topo,
						int ec_ref_port);
int q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx,
			    const struct q6voice_port_format *fmt);
int q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx,
			    const struct q6voice_port_format *fmt);
int q6cvp_send_ec_ref_info(struct q6voice_session *cvp, int ec_ref_port,
			   const struct q6voice_port_format *rx_fmt);
int q6cvp_set_params(struct q6voice_session *cvp, const u8 *data, size_t len);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /* _Q6_CVP_H */
