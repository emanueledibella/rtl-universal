/* TETRA lower MAC layer main routine, between TP-SAP and TMV-SAP */

/* (C) 2011 by Harald Welte <laforge@gnumonks.org>
 * All Rights Reserved
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
// #include <unistd.h>
#include <errno.h>
// #include <linux/limits.h>

// #include <osmocom/core/utils.h>
// #include <osmocom/core/msgb.h>
// #include <osmocom/core/talloc.h>

#include <tetra_common.h>
#include <tetra_tdma.h>
#include <phy/tetra_burst.h>
#include <phy/tetra_burst_sync.h>
#include <lower_mac/crc_simple.h>
#include <lower_mac/tetra_scramb.h>
#include <lower_mac/tetra_interleave.h>
#include <lower_mac/tetra_conv_enc.h>
#include <tetra_prim.h>
#include "tetra_upper_mac.h"
#include <lower_mac/viterbi.h>
#include <crypto/tetra_crypto.h>

#include "c-code/channel.h"
#include "c-code/source.h"

struct tetra_blk_param {
	const char *name;
	uint16_t type345_bits;
	uint16_t type2_bits;
	uint16_t type1_bits;
	uint16_t interleave_a;
	uint8_t have_crc16;
};

/* try to aggregate all of the magic numbers somewhere central */
static const struct tetra_blk_param tetra_blk_param[] = {
	[TPSAP_T_SB1] = {
		.name		= "SB1",
		.type345_bits	= 120,
		.type2_bits	= 80,
		.type1_bits	= 60,
		.interleave_a	= 11,
		.have_crc16	= 1,
	},
	[TPSAP_T_SB2] = {
		.name		= "SB2",
		.type345_bits	= 216,
		.type2_bits	= 144,
		.type1_bits	= 124,
		.interleave_a	= 101,
		.have_crc16	= 1,
	},
	[TPSAP_T_NDB] = {
		.name		= "NDB",
		.type345_bits	= 216,
		.type2_bits	= 144,
		.type1_bits	= 124,
		.interleave_a	= 101,
		.have_crc16	= 1,
	},
	[TPSAP_T_SCH_HU] = {
		.name		= "SCH/HU",
		.type345_bits	= 168,
		.type2_bits	= 112,
		.type1_bits	= 92,
		.interleave_a	= 13,
		.have_crc16	= 1,
	},
	[TPSAP_T_SCH_F] = {
		.name		= "SCH/F",
		.type345_bits	= 432,
		.type2_bits	= 288,
		.type1_bits	= 268,
		.interleave_a	= 103,
		.have_crc16	= 1,
	},
	[TPSAP_T_BBK] = {
		.name		= "BBK",
		.type345_bits	= 30,
		.type2_bits	= 30,
		.type1_bits	= 14,
	},
};

struct tetra_cell_data {
	uint16_t mcc;
	uint16_t mnc;
	uint8_t colour_code;
	struct tetra_tdma_time time;

	uint32_t scramb_init;
};

/* cell/phy time live on tetra_mac_state so multiple VFOs do not share a clock */

int is_bsch(struct tetra_tdma_time *tm)
{
	if (tm->fn == 18 && tm->tn == 4 - ((tm->mn+1)%4))
		return 1;
	return 0;
}

int is_bnch(struct tetra_tdma_time *tm)
{
	if (tm->fn == 18 && tm->tn == 4 - ((tm->mn+3)%4))
		return 1;
	return 0;
}

struct tetra_tmvsap_prim *tmvsap_prim_alloc(uint16_t prim, uint8_t op)
{
	struct tetra_tmvsap_prim *ttp;

	// ttp = talloc_zero(NULL, struct tetra_tmvsap_prim);
	ttp = malloc(sizeof(struct tetra_tmvsap_prim));
	memset(ttp, 0, sizeof(struct tetra_tmvsap_prim));
	ttp->oph.msg = msgb_alloc(412, "tmvsap_prim");
	ttp->oph.sap = TETRA_SAP_TMV;
	ttp->oph.primitive = prim;
	ttp->oph.operation = op;

	return ttp;
}

/* incoming TP-SAP UNITDATA.ind  from PHY into lower MAC */
void tp_sap_udata_ind(enum tp_sap_data_type type, int blk_num, const uint8_t *bits, unsigned int len, void *priv)
{
	/* various intermediary buffers */
	uint8_t type4[512];
	uint8_t type3dp[512*4];
	uint8_t type3[512];
	uint8_t type2[512];

	const struct tetra_blk_param *tbp = &tetra_blk_param[type];
	struct tetra_mac_state *tms = priv;
	struct tetra_crypto_state *tcs = tms->tcs;
	const char *time_str;

	/* TMV-SAP.UNITDATA.ind primitive which we will send to the upper MAC */
	struct tetra_tmvsap_prim *ttp;
	struct tmv_unitdata_param *tup;

	struct msgb *msg;

	ttp = tmvsap_prim_alloc(PRIM_TMV_UNITDATA, PRIM_OP_INDICATION);
	tup = &ttp->u.unitdata;
	msg = ttp->oph.msg;

	/* update the cell time */
	time_str = tetra_tdma_time_dump(&tms->phy_time);

	if (type == TPSAP_T_SB2 && is_bnch(&tms->phy_time)) {
		tup->lchan = TETRA_LC_BNCH;
		// printf("BNCH FOLLOWS\n");
	}

	DEBUGP("%s %s type5: %s\n", tbp->name, tetra_tdma_time_dump(&tms->phy_time),
		osmo_ubit_dump(bits, tbp->type345_bits));

	/* De-scramble, pay special attention to SB1 pre-defined scrambling */
	memcpy(type4, bits, tbp->type345_bits);
	if (type == TPSAP_T_SB1) {
		tetra_scramb_bits(SCRAMB_INIT, type4, tbp->type345_bits);
		tup->scrambling_code = SCRAMB_INIT;
	} else {
		tetra_scramb_bits(tms->scramb_init, type4, tbp->type345_bits);
		tup->scrambling_code = tms->scramb_init;
	}

	DEBUGP("%s %s type4: %s\n", tbp->name, time_str,
		osmo_ubit_dump(type4, tbp->type345_bits));

	/* Handle block 1 slot stealing, see clause 19.4.4 */
	/* Block 1 is stolen if AACH says slot is traffic and burst used training sequence 1 */
	/* Block 2 is stolen if indicated in stolen block 1 resource len (-2) */
	if (tms->cur_burst.is_traffic && type == TPSAP_T_NDB && blk_num == BLK_1)
		tms->cur_burst.blk1_stolen = true;

	if (tbp->interleave_a) {
		/* Run block deinterleaving: type-3 bits */
		block_deinterleave(tbp->type345_bits, tbp->interleave_a, type4, type3);
		DEBUGP("%s %s type3: %s\n", tbp->name, time_str,
			osmo_ubit_dump(type3, tbp->type345_bits));
		/* De-puncture */
		memset(type3dp, 0xff, sizeof(type3dp));
		tetra_rcpc_depunct(TETRA_RCPC_PUNCT_2_3, type3, tbp->type345_bits, type3dp);
		DEBUGP("%s %s type3dp: %s\n", tbp->name, time_str,
			osmo_ubit_dump(type3dp, tbp->type2_bits*4));
		viterbi_dec_sb1_wrapper(type3dp, type2, tbp->type2_bits);
		DEBUGP("%s %s type2: %s\n", tbp->name, time_str,
			osmo_ubit_dump(type2, tbp->type2_bits));
	}

	if (tbp->have_crc16) {
		uint16_t crc = crc16_ccitt_bits(type2, tbp->type1_bits+16);
		// printf("CRC COMP: 0x%04x ", crc);
		if (crc == TETRA_CRC_OK) {
			// printf("OK\n");
			tup->crc_ok = 1;
			// printf("%s %s type1: %s\n", tbp->name, time_str,
				// osmo_ubit_dump(type2, tbp->type1_bits));
			tms->t_display_st->last_crc_fail = false;
		} else if(type != TPSAP_T_SCH_F) {
			// printf("WRONG\n");
			tms->t_display_st->last_crc_fail = true;
		}
	} else if (type == TPSAP_T_BBK) {
		/* FIXME: RM3014-decode */
		tup->crc_ok = 1;
		tms->t_display_st->last_crc_fail = false;
		memcpy(type2, type4, tbp->type2_bits);
		DEBUGP("%s %s type1: %s\n", tbp->name, time_str,
			osmo_ubit_dump(type2, tbp->type1_bits));
	}

	/* Set whether BLK1 or BLK2 in downlink burst (or 0 if not applicable) */
	tup->blk_num = blk_num;

	msg->l1h = msgb_put(msg, tbp->type1_bits);
	memcpy(msg->l1h, type2, tbp->type1_bits);

	switch (type) {
	case TPSAP_T_SB1:
		// printf("TMB-SAP SYNC CC %s(0x%02x) ", osmo_ubit_dump(type2+4, 6), bits_to_uint(type2+4, 6));
		// printf("TN %s(%u) ", osmo_ubit_dump(type2+10, 2), bits_to_uint(type2+10, 2) + 1);
		// printf("FN %s(%2u) ", osmo_ubit_dump(type2+12, 5), bits_to_uint(type2+12, 5));
		// printf("MN %s(%2u) ", osmo_ubit_dump(type2+17, 6), bits_to_uint(type2+17, 6));
		// printf("MCC %s(%u) ", osmo_ubit_dump(type2+31, 10), bits_to_uint(type2+31, 10));
		// printf("MNC %s(%u)\n", osmo_ubit_dump(type2+41, 14), bits_to_uint(type2+41, 14));
		tms->t_display_st->mcc = bits_to_uint(type2+31, 10);
		tms->t_display_st->mnc = bits_to_uint(type2+41, 14);
		tms->t_display_st->cc = bits_to_uint(type2+4, 6);
		/* obtain information from SYNC PDU */
		if (tup->crc_ok) {
			tms->cell_cc = bits_to_uint(type2+4, 6);
			tms->phy_time.tn = bits_to_uint(type2+10, 2) + 1;
			tms->phy_time.fn = bits_to_uint(type2+12, 5);
			tms->phy_time.mn = bits_to_uint(type2+17, 6);
			tms->cell_mcc = bits_to_uint(type2+31, 10);
			tms->cell_mnc = bits_to_uint(type2+41, 14);
			tms->scramb_init = tetra_scramb_get_init(tms->cell_mcc, tms->cell_mnc, tms->cell_cc);
			if (tms->event_cb) {
				struct tetra_mac_event ev = { .kind = TETRA_EV_SYNC };
				tms->event_cb(tms->event_ctx, &ev);
			}
		}
		tup->lchan = TETRA_LC_BSCH;

		/* Update colour code and network info for crypto IV generation */
		tcs->cc = tms->cell_cc;
		if (tcs->mcc != tms->cell_mcc || tcs->mnc != tms->cell_mnc)
			update_current_network(tcs, tms->cell_mcc, tms->cell_mnc);

		break;
	case TPSAP_T_SB2:
	case TPSAP_T_NDB:
		/* FIXME: do something */
		break;
	case TPSAP_T_BBK:
		tup->lchan = TETRA_LC_AACH;
		break;
	case TPSAP_T_SCH_F:
		tup->lchan = TETRA_LC_SCH_F;
		//Process voice frame
		if (tms->cur_burst.is_traffic) {
			unsigned tn = tms->phy_time.tn;
			int8_t encr = (tn >= 1 && tn <= 4) ? tms->t_display_st->slot_encr[tn - 1] : -1;
			bool play = (tn >= 1 && tn <= 4);
			if (tms->listen_timeslot && tms->listen_timeslot != (int)tn)
				play = false;
			if (tms->clear_only && encr != 0) {
				uint32_t ssi = 0, issi = 0, control_hz = 0;
				if (encr == -1 && tms->clear_slot_cb &&
				    tms->clear_slot_cb(tms->clear_slot_ctx, (uint8_t)tn, encr,
						       &ssi, &issi, &control_hz)) {
					encr = 0;
					tms->t_display_st->slot_encr[tn - 1] = 0;
					tms->t_display_st->slot_speech[tn - 1] = 1;
					tms->t_display_st->slot_e2ee[tn - 1] = 0;
					tms->t_display_st->slot_control_hz[tn - 1] = control_hz;
					tms->t_display_st->slot_ssi[tn - 1] = ssi;
					tms->t_display_st->slot_issi[tn - 1] = issi;
				} else {
					play = false;
				}
			}
			if (play && tms->clear_only &&
			    (tms->t_display_st->slot_speech[tn - 1] != 1 ||
			     tms->t_display_st->slot_e2ee[tn - 1] != 0))
				play = false;
			if (play && tms->filter_ssi && tms->t_display_st->slot_ssi[tn - 1] != tms->filter_ssi)
				play = false;
			if (play && tms->listen_timeslot == 0) {
				if (tms->t_display_st->curr_frame != tms->last_frame) {
					tms->curr_active_timeslot = (int)tn;
					tms->last_frame = tms->t_display_st->curr_frame;
				}
				play = (tms->curr_active_timeslot == (int)tn);
			}
			if (!play)
				break;

			int16_t block[690];
			/* Generate a block */
			memset(block, 0x00, sizeof(int16_t) * 690);
			for (int i = 0; i < 6; i++)
				block[115*i] = 0x6b21 + i;
   
			for (int i = 0; i < 114; i++)
				block[1+i] = type4[i] ? -127 : 127;
   
			for (int i = 0; i < 114; i++)
				block[116+i] = type4[114+i] ? -127 : 127;
   
			for (int i = 0; i < 114; i++)
				block[231+i] = type4[228+i] ? -127 : 127;
   
			for (int i = 0; i < 90; i++)
				block[346+i] = type4[342+i] ? -127 : 127;

			uint32_t frame = tetra_tdma_time2fn(&tms->phy_time);
			if (tms->put_voice_bits)
				tms->put_voice_bits(tms->put_voice_bits_ctx, frame,
					tms->own_carrier_hz,
					tms->t_display_st->slot_ssi[tn - 1],
					tms->t_display_st->slot_issi[tn - 1],
					tms->t_display_st->slot_control_hz[tn - 1],
					(uint8_t)tn, (uint8_t)tms->cur_burst.is_traffic,
					encr, type4);
			/* The stitch process decodes these bits. Do not decode them twice. */
			if (tms->skip_voice_decode)
				break;
			tetra_codec_begin(tms, (int)tn, tms->cur_burst.is_traffic);
			tms->codec_frame = frame;

			int16_t interleaved_coded_array[432]; /*time-slot length at 7.2 kb/s*/
			int16_t  Coded_array[432];
			int16_t  Reordered_array[286];   /* 2 frames vocoder + 8 + 4 */
			//block1
			for(int i = 0; i < 114; i++) {
				interleaved_coded_array[0+i] = block[1+i];
			}
			//block2
			for(int i = 0; i < 114; i++) {
				interleaved_coded_array[114+i] = block[(161-45)+i];
			}
			//block3
			for(int i = 0; i < 114; i++) {
				interleaved_coded_array[(114*2)+i] = block[(321-45-45)+i];
			}
			//block4
			for(int i = 0; i < 90; i++) {
				interleaved_coded_array[(114*3)+i] = block[(481-45-45-45)+i];
			}
			
			for(int i = 0; i < 432; i++) {
				if((interleaved_coded_array[i] & 0x0080) == 0x0080) {
					interleaved_coded_array[i] = interleaved_coded_array[i] | 0xFF00;
				}
			}
			Desinterleaving_Speech(interleaved_coded_array, Coded_array);
			bool corrupted = Channel_Decoding(tms->codec_first_pass, 0, Coded_array, Reordered_array);
			tms->codec_first_pass = false;
			int16_t cdecoder_output[276];
			cdecoder_output[0] = corrupted;
			for(int i = 0; i < 137; i++) {
				cdecoder_output[1+i] = Reordered_array[i];
			}
			cdecoder_output[138] = corrupted;
			for(int i = 0; i < 137; i++) {
				cdecoder_output[139+i] = Reordered_array[137+i];
			}
			
			int16_t parm[24];
			int16_t synth[480];
			int16_t* synth_p2 = &(synth[240]);
			int16_t serial[138];
			for(int i = 0; i < 138; i++) {
				serial[i] = cdecoder_output[i];
			}
			Bits2prm_Tetra(serial, parm);	/* serial to parameters */
			Decod_Tetra(parm, synth);		/* decoder */
			Post_Process(synth, (int16_t)240);	/* Post processing of synthesis  */
			for(int i = 0; i < 138; i++) {
				serial[i] = cdecoder_output[i+138];
			}
			Bits2prm_Tetra(serial, parm);	/* serial to parameters */
			Decod_Tetra(parm, synth_p2);		/* decoder */
			Post_Process(synth_p2, (int16_t)240);	/* Post processing of synthesis  */
			tetra_codec_unlock_fn();
			if (!corrupted && tms->event_cb) {
				struct tetra_mac_event ev = { TETRA_EV_VOICE, (uint8_t)tn, -1,
					tms->t_display_st->slot_ssi[tn - 1], -1, encr, -1, 0, 0, 0,
					tms->t_display_st->slot_issi[tn - 1] };
				tms->event_cb(tms->event_ctx, &ev);
			}
			tms->put_voice_data(tms->put_voice_data_ctx, 480, synth);
			if (!corrupted && !tms->event_cb)
			tetra_event("%s VOICE TN%u PLAY Encr=%d\n",
				    tetra_tdma_time_dump(&tms->phy_time), tn, encr);
		}
		break;
	default:
		/* FIXME: do something */
		break;
	}

	int pdu_bits = 0;
	uint32_t offset = 0;
	uint8_t *orig_head = msg->head; /* The true start of the timeslot */
	uint8_t *orig_tail = msg->tail; /* The true end of the timeslot */
	int skip_mac = (type == TPSAP_T_SCH_F && tms->cur_burst.is_traffic);
	while (!skip_mac && offset < (uint32_t) (tbp->type1_bits - 16)) {
		/* send Rx time along with the TMV-UNITDATA.ind primitive */
		memcpy(&tup->tdma_time, &tms->phy_time, sizeof(tup->tdma_time));

		/* Parse MAC element in timeslot (just one, possibly more later in the loop) */
		pdu_bits = upper_mac_prim_recv(&ttp->oph, tms);

		/* 0-length PDUs spin this loop forever (app freeze) */
		if (pdu_bits <= 0)
			break;

		/* Not done */
		/* Increment head and l1h ptrs */
		/* Reset tail to end of msg (may be altered by removing FCS) */
		offset += pdu_bits;
		msg->head = orig_head + offset;		/* New head is old head plus parsed len from prev msg */
		msg->tail = orig_tail;			/* Restore original tail */
		msg->len = (uint16_t)(msg->tail - msg->head);	/* Fixup len */
		msg->l1h = msg->head;
		msg->l2h = 0;
		msg->l3h = 0;
		msg->l4h = 0;
	}

// out:
	// talloc_free(msg);
	free(msg);
	// talloc_free(ttp);
	free(ttp);
}
