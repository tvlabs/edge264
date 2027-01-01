#include "edge264_internal.h"



/**
 * Default scaling matrices (tables 7-3 and 7-4).
 */
static const u8x16 Default_4x4_Intra =
	{6, 13, 20, 28, 13, 20, 28, 32, 20, 28, 32, 37, 28, 32, 37, 42};
static const u8x16 Default_4x4_Inter =
	{10, 14, 20, 24, 14, 20, 24, 27, 20, 24, 27, 30, 24, 27, 30, 34};
static const u8x16 Default_8x8_Intra[4] = {
	{ 6, 10, 13, 16, 18, 23, 25, 27, 10, 11, 16, 18, 23, 25, 27, 29},
	{13, 16, 18, 23, 25, 27, 29, 31, 16, 18, 23, 25, 27, 29, 31, 33},
	{18, 23, 25, 27, 29, 31, 33, 36, 23, 25, 27, 29, 31, 33, 36, 38},
	{25, 27, 29, 31, 33, 36, 38, 40, 27, 29, 31, 33, 36, 38, 40, 42},
};
static const u8x16 Default_8x8_Inter[4] = {
	{ 9, 13, 15, 17, 19, 21, 22, 24, 13, 13, 17, 19, 21, 22, 24, 25},
	{15, 17, 19, 21, 22, 24, 25, 27, 17, 19, 21, 22, 24, 25, 27, 28},
	{19, 21, 22, 24, 25, 27, 28, 30, 21, 22, 24, 25, 27, 28, 30, 32},
	{22, 24, 25, 27, 28, 30, 32, 33, 24, 25, 27, 28, 30, 32, 33, 35},
};



// bump repeatedly to meet max_dec_frame_buffering, and max_num_reorder_frames (C.4.5.3)
static void bump_extra_frames(Edge264Decoder *dec, int view_id, int extra) {
	Edge264SeqParameterSet *sps = &dec->sps[view_id];
	uint64_t side = dec->base_views ^ -view_id;
	uint64_t unbumped = dec->to_get_frames & ~dec->output_frames & side;
	while (unbumped != 0 &&
		(extra + __builtin_popcountll(dpb_frames(dec, view_id)) > sps->max_dec_frame_buffering || __builtin_popcountll(unbumped) > sps->max_num_reorder_frames)) {
		int pic = __builtin_ctzll(unbumped);
		for (uint64_t o = unbumped & (unbumped - 1); o; o &= o - 1) {
			int i = __builtin_ctzll(o);
			// lowest POC first, then oldest frame among equal POCs
			if (dec->FieldOrderCnt[i][0] < dec->FieldOrderCnt[pic][0] || (dec->FieldOrderCnt[i][0] == dec->FieldOrderCnt[pic][0] &&
				(int32_t)(dec->FrameIds[i] - dec->FrameIds[pic]) < 0))
				pic = i;
		}
		dec->output_frames |= 1ull << pic;
		unbumped &= ~(1ull << pic);
	}
}



static void bump_prior_frames(Edge264Decoder *dec) {
	for (uint64_t o = dec->to_get_frames & ~dec->output_frames; o; o &= o - 1) {
		int pic = __builtin_ctzll(o);
		if (dec->FieldOrderCnt[pic][0] != dec->frame_top_poc)
			dec->output_frames |= 1ull << pic;
	}
}



/**
 * Allocates the buffers of an unused slot. Macroblocks are kept with the slot,
 * as are samples from the internal pool, while alloc_cb gives new samples each
 * time. Beyond min_frame_buffers its failure returns EDGE264_FULL, since taking
 * frames will free some. P/B macroblocks read one before the first.
 */
static int alloc_frame(Edge264Decoder *dec, int id) {
	if (dec->mb_buffers[id] == NULL) {
		int mbs = (dec->sps[0].pic_width_in_mbs + 1) * dec->sps[0].pic_height_in_mbs;
		Edge264Macroblock *m = aligned_alloc(16, sizeof(*m) * mbs);
		if (m == NULL)
			return EDGE264_NOMEM;
		for (int j = 0; j < mbs; j++)
			m[j] = unavail_mb;
		dec->mb_buffers[id] = m + 1;
	}
	if (dec->set.alloc_cb != edge264_internal_alloc && dec->samples_buffers[id] != NULL) { // only possible if we waited for a worker during this call
		dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[id], dec->alloc_refs[id]);
		dec->samples_buffers[id] = NULL;
	}
	if (dec->samples_buffers[id] == NULL) {
		dec->alloc_refs[id] = NULL;
		dec->samples_buffers[id] = dec->set.alloc_cb(dec->set.alloc_ctx, dec->format.alloc_size, 16, &dec->alloc_refs[id]);
	}
	if (dec->samples_buffers[id] != NULL)
		return 0;
	int buffers = 0;
	for (int i = 0; i < 64; i++)
		buffers += dec->samples_buffers[i] != NULL;
	return dec->set.alloc_cb != edge264_internal_alloc && buffers >= dec->format.min_frame_buffers ? EDGE264_FULL : EDGE264_NOMEM;
}



#if VARIANT == LOGS
	static void log_dpb(Edge264Decoder *dec) {
		uint64_t short_term_frames = dec->au.next_short_term_frames;
		uint64_t long_term_frames = dec->au.next_long_term_frames;
		uint64_t outputable_frames = dec->to_get_frames & ~dec->output_frames;
		int has_mvc = dpb_frames(dec, 1) != 0;
		log_dec(dec, "  DecodedPictureBuffer:\n");
		for (int v = 0; v < 2; v++) {
			for (uint64_t o = dpb_frames(dec, v); o; o &= o - 1) {
				int i = __builtin_ctzll(o);
				uint64_t bit = 1ull << i;
				log_dec(dec, "  - {id: %u", dec->FrameIds[i]);
				if ((short_term_frames | long_term_frames) & bit)
					log_dec(dec, ~long_term_frames & bit ? ", sref: %u" : ~short_term_frames & bit ? ", lref: %u" : ", nref: %u", short_term_frames & bit ? dec->FrameNums[i] : dec->au.next_LongTermFrameIdx[i]);
				if (outputable_frames & bit)
					log_dec(dec, ", poc: %d", mins(dec->FieldOrderCnt[i][0], dec->FieldOrderCnt[i][1]));
				if (has_mvc)
					log_dec(dec, ", view: %u", v);
				log_dec(dec, "}\n");
			}
		}
	}
#else
	#define log_dpb(dec)
#endif



/**
 * This function sets the context pointers to the frame about to be decoded,
 * and fills the context caches with useful values.
 */
static void initialize_context(Edge264Context *ctx, int currPic)
{
	static const int8_t QP_Y2C[88] = {
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 29, 30, 31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38, 39, 39, 39, 39,
		39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39, 39};
	
	union { int8_t q[64]; i8x16 v[4]; } tb, td;
	ctx->CurrMbAddr = ctx->t.first_mb_in_slice;
	ctx->mby = (unsigned)ctx->t.first_mb_in_slice / (unsigned)ctx->t.pic_width_in_mbs;
	ctx->mbx = (unsigned)ctx->t.first_mb_in_slice % (unsigned)ctx->t.pic_width_in_mbs;
	ctx->samples_mb[0] = ctx->t.samples_buffers[currPic] + (ctx->mbx + ctx->mby * ctx->t.stride[0]) * 16;
	ctx->samples_mb[1] = ctx->t.samples_buffers[currPic] + (ctx->mbx + ctx->mby * ctx->t.stride[1]) * 8 + ctx->t.plane_size_Y;
	ctx->samples_mb[2] = ctx->samples_mb[1] + (ctx->t.stride[1] >> 1);
	int mb_offset = ctx->mbx + ctx->mby * (ctx->t.pic_width_in_mbs + 1);
	ctx->mbCol = ctx->_mb = ctx->t.mb_buffer + mb_offset;
	ctx->_mbA = ctx->_mbB = ctx->_mbC = ctx->_mbD = &unavail_mb;
	ctx->inc.v = (i8x16){};
	ctx->unavail4x4_v[0] = ctx->unavail4x4_v[1] = ctx->unavail4x4_v[2] = (i8x16){};
	ctx->Intra4x4PredMode_inter = 2 - ctx->t.pps.constrained_intra_pred_flag * 4;
	ctx->A4x4_int8_v = (i16x16){0, 0, 2, 2, 1, 4, 3, 6, 8, 8, 10, 10, 9, 12, 11, 14};
	ctx->B4x4_int8_v = (i32x16){0, 1, 0, 1, 4, 5, 4, 5, 2, 3, 8, 9, 6, 7, 12, 13};
	ctx->ACbCr_int8_v[0] = (i16x8){0, 0, 2, 2, 4, 4, 6, 6};
	ctx->ACbCr_int8_v[1] = (i16x8){};
	ctx->BCbCr_int8_v[0] = (i32x8){0, 1, 0, 1, 4, 5, 4, 5};
	ctx->BCbCr_int8_v[1] = (i32x8){};
	
	ctx->QP_C_v[0] = loadu128(QP_Y2C + 12 + ctx->t.pps.chroma_qp_index_offset);
	ctx->QP_C_v[1] = loadu128(QP_Y2C + 28 + ctx->t.pps.chroma_qp_index_offset);
	ctx->QP_C_v[2] = loadu128(QP_Y2C + 44 + ctx->t.pps.chroma_qp_index_offset);
	ctx->QP_C_v[3] = loadu128(QP_Y2C + 60 + ctx->t.pps.chroma_qp_index_offset);
	ctx->QP_C_v[4] = loadu128(QP_Y2C + 12 + ctx->t.pps.second_chroma_qp_index_offset);
	ctx->QP_C_v[5] = loadu128(QP_Y2C + 28 + ctx->t.pps.second_chroma_qp_index_offset);
	ctx->QP_C_v[6] = loadu128(QP_Y2C + 44 + ctx->t.pps.second_chroma_qp_index_offset);
	ctx->QP_C_v[7] = loadu128(QP_Y2C + 60 + ctx->t.pps.second_chroma_qp_index_offset);
	ctx->t.QP[1] = ctx->QP_C[0][ctx->t.QP[0]];
	ctx->t.QP[2] = ctx->QP_C[1][ctx->t.QP[0]];
	for (int i = 0; i < 4; i++) {
		ctx->sig_inc_v[i] = sig_inc_8x8[0][i];
		ctx->last_inc_v[i] = last_inc_8x8[i];
		ctx->scan_v[i] = scan_8x8_cabac[0][i];
	}
	for (int i = 0; i < 16; i++)
		ctx->c_v[i] = (i8x16){};
	ctx->alpha_v = ctx->beta_v = (i8x16){};
	ctx->tC0_v[0] = ctx->tC0_v[1] = ctx->tC0_v[2] = ctx->tC0_v[3] = set8(-1);
	
	// inter context, initialized for all slice types to keep all fields valid
	ctx->refIdx4x4_C_v = (i8x16){2, 3, 12, -1, 3, 6, 13, -1, 12, 13, 14, -1, 13, -1, 15, -1};
	ctx->absMvd_A_v = (i16x16){0, 0, 4, 4, 2, 8, 6, 12, 16, 16, 20, 20, 18, 24, 22, 28};
	ctx->absMvd_B_v = (i32x16){0, 2, 0, 2, 8, 10, 8, 10, 4, 6, 16, 18, 12, 14, 24, 26};
	ctx->mvs_A_v = (i16x16){0, 0, 2, 2, 1, 4, 3, 6, 8, 8, 10, 10, 9, 12, 11, 14};
	ctx->mvs_B_v = (i32x16){0, 1, 0, 1, 4, 5, 4, 5, 2, 3, 8, 9, 6, 7, 12, 13};
	ctx->mvs_C_v = (i32x16){0, 1, 1, -1, 4, 5, 5, -1, 3, 6, 9, -1, 7, -1, 13, -1};
	ctx->mvs_D_v = (i32x16){0, 1, 2, 0, 4, 5, 1, 4, 8, 2, 10, 8, 3, 6, 9, 12};
	ctx->num_ref_idx_mask = (ctx->t.pps.num_ref_idx_active[0] > 1) * 0x0f + (ctx->t.pps.num_ref_idx_active[1] > 1) * 0xf0;
	ctx->transform_8x8_mode_flag = ctx->t.pps.transform_8x8_mode_flag; // for P slices this value is constant
	int max0 = ctx->t.pps.num_ref_idx_active[0] - 1;
	int max1 = ctx->t.slice_type == 0 ? -1 : ctx->t.pps.num_ref_idx_active[1] - 1;
	ctx->clip_ref_idx_v = (i8x8){max0, max0, max0, max0, max1, max1, max1, max1};
	for (int i = 0; i < 32; i++)
		ctx->DistScaleFactor[i] = 256;
	ctx->MapPicToList0_v[0] = ctx->MapPicToList0_v[1] = ctx->MapPicToList0_v[2] = ctx->MapPicToList0_v[3] = (i8x16){}; // FIXME pictures not found in RefPicList0 should point to self
	for (int i = 0; i < 32; i++)
		ctx->implicit_weights_v[i][0] = ctx->implicit_weights_v[i][1] = set8(32 + 64);
	
	// B slices
	if (ctx->t.slice_type == 1) {
		ctx->mbCol = ctx->t.mbCol_buffer + mb_offset;
		
		// initializations for temporal prediction and implicit weights
		int rangeL1 = ctx->t.pps.num_ref_idx_active[1];
		if (ctx->t.pps.weighted_bipred_idc == 2 || (rangeL1 = 1, !ctx->t.direct_spatial_mv_pred_flag)) {
			tb.v[0] = packs16(ctx->t.diff_poc_v[0], ctx->t.diff_poc_v[1]);
			tb.v[1] = packs16(ctx->t.diff_poc_v[2], ctx->t.diff_poc_v[3]);
			tb.v[2] = packs16(ctx->t.diff_poc_v[4], ctx->t.diff_poc_v[5]);
			tb.v[3] = packs16(ctx->t.diff_poc_v[6], ctx->t.diff_poc_v[7]);
			for (int refIdxL0 = ctx->t.pps.num_ref_idx_active[0], DistScaleFactor = 0; refIdxL0-- > 0; ) {
				int pic0 = ctx->t.RefPicList[0][refIdxL0];
				ctx->MapPicToList0[pic0] = refIdxL0;
				i16x8 diff0 = set16(ctx->t.diff_poc[pic0]);
				td.v[0] = packs16(diff0 - ctx->t.diff_poc_v[0], diff0 - ctx->t.diff_poc_v[1]);
				td.v[1] = packs16(diff0 - ctx->t.diff_poc_v[2], diff0 - ctx->t.diff_poc_v[3]);
				td.v[2] = packs16(diff0 - ctx->t.diff_poc_v[4], diff0 - ctx->t.diff_poc_v[5]);
				td.v[3] = packs16(diff0 - ctx->t.diff_poc_v[6], diff0 - ctx->t.diff_poc_v[7]);
				for (int refIdxL1 = rangeL1, implicit_weight; refIdxL1-- > 0; ) {
					int pic1 = ctx->t.RefPicList[1][refIdxL1];
					if (td.q[pic1] != 0 && (ctx->t.prev_long_term_frames & 1ull << pic0) == 0) {
						int tx = (16384 + abs(td.q[pic1] / 2)) / td.q[pic1];
						DistScaleFactor = mins(maxs((tb.q[pic0] * tx + 32) >> 6, -1024), 1023);
						implicit_weight = ((ctx->t.prev_long_term_frames & 1ull << pic1) == 0 && DistScaleFactor >= -256 && DistScaleFactor <= 515) ? DistScaleFactor >> 2 : 32;
					} else {
						DistScaleFactor = 256;
						implicit_weight = 32;
					}
					ctx->implicit_weights[refIdxL0][refIdxL1] = implicit_weight + 64;
				}
				ctx->DistScaleFactor[refIdxL0] = DistScaleFactor;
			}
		}
	}
}



/**
 * Helper function to raise a probability sampled to 0..65535 to a power k.
 */
static unsigned ppow(unsigned p65536, unsigned k) {
	unsigned r = 65536;
	while (k) {
		if (k & 1)
			r = (r * p65536) >> 16;
		p65536 = (p65536 * p65536) >> 16;
		k >>= 1;
	}
	return r;
}



/**
 * If the slice ends on error, invalidate all its mbs and recover them.
 * 
 * For CAVLC the error is equiprobable in all of the slice mbs.
 * For CABAC every erroneous mb had a random probability p=2/383 to exit
 * early at end_of_slice_flag, so for each mb we only count a proportion
 * that reached CurrMbAddr without early exit: (1-p)^d, d being the
 * distance to the last decoded mb. We sum these proportions to normalize
 * the probabilities: (1-(1-p)^n)/p. Then we compute each probability as
 * the normalized sum of its proportion and all proportions before it:
 * 1-(1-(1-p)^d)/(1-(1-p)^n). Note that p is sampled to 16-bits int to
 * avoid dependency on float and to fit all multiplications on 32 bits
 * with max precision.
*/
static void recover_slice(Edge264Context *ctx) {
	// mark all previous mbs as erroneous and assign them a concealment weight
	ctx->mby = (unsigned)ctx->t.first_mb_in_slice / (unsigned)ctx->t.pic_width_in_mbs;
	ctx->mbx = (unsigned)ctx->t.first_mb_in_slice % (unsigned)ctx->t.pic_width_in_mbs;
	int mb_offset = ctx->mbx + ctx->mby * (ctx->t.pic_width_in_mbs + 1);
	ctx->_mb = ctx->t.mb_buffer + mb_offset;
	unsigned num = ctx->CurrMbAddr - ctx->t.first_mb_in_slice;
	unsigned div = 65536 - ppow(65194, num);
	for (unsigned i = 0; i < num; i++) {
		unsigned w = (!ctx->t.pps.entropy_coding_mode_flag) ?
			((i + 1) * 64 + num / 2) / num : // division with rounding
			((div - (65536 - ppow(65194, num - 1 - i))) * 64 + div / 2) / div;
		__atomic_store_n(&ctx->_mb->recovery_bits, ctx->t.frame_flip_bit + (w + 1) * 2, __ATOMIC_RELEASE);
		
		// point to the next macroblock
		ctx->_mb++;
		ctx->mbx++;
		if (ctx->mbx >= ctx->t.pic_width_in_mbs) {
			ctx->_mb++;
			ctx->mbx = 0;
		}
	}
}



/**
 * Deblocks the macroblocks from ctx->t.next_deblock_addr until end (excluded).
 */
static void deblock_until(Edge264Context *ctx, int currPic, int end) {
	ctx->CurrMbAddr = ctx->t.next_deblock_addr;
	ctx->mby = (unsigned)ctx->CurrMbAddr / (unsigned)ctx->t.pic_width_in_mbs;
	ctx->mbx = (unsigned)ctx->CurrMbAddr % (unsigned)ctx->t.pic_width_in_mbs;
	ctx->samples_mb[0] = ctx->t.samples_buffers[currPic] + (ctx->mbx + ctx->mby * ctx->t.stride[0]) * 16;
	ctx->samples_mb[1] = ctx->t.samples_buffers[currPic] + (ctx->mbx + ctx->mby * ctx->t.stride[1]) * 8 + ctx->t.plane_size_Y;
	ctx->samples_mb[2] = ctx->samples_mb[1] + (ctx->t.stride[1] >> 1);
	ctx->_mb = ctx->t.mb_buffer + ctx->mbx + ctx->mby * (ctx->t.pic_width_in_mbs + 1);
	ctx->_mbA = ctx->_mbB = ctx->_mbC = ctx->_mbD = ctx->mbCol = &unavail_mb; // deblock_mb sets mbA/mbB itself
	while (ctx->CurrMbAddr < end) {
		deblock_mb(ctx);
		ctx->CurrMbAddr++;
		ctx->t.next_deblock_addr++;
		ctx->_mb++;
		ctx->samples_mb[0] += 16;
		ctx->samples_mb[1] += 8;
		ctx->samples_mb[2] += 8;
		if (++ctx->mbx >= ctx->t.pic_width_in_mbs) {
			ctx->_mb++;
			ctx->mbx = 0;
			ctx->mby++;
			ctx->samples_mb[0] += ctx->t.stride[0] * 16 - ctx->t.pic_width_in_mbs * 16;
			ctx->samples_mb[1] += ctx->t.stride[1] * 8 - ctx->t.pic_width_in_mbs * 8;
			ctx->samples_mb[2] += ctx->t.stride[1] * 8 - ctx->t.pic_width_in_mbs * 8;
			if (__atomic_load_n(&ctx->d->reset_tasks, __ATOMIC_RELAXED))
				break;
		}
	}
	ctx->samples_mb[0] = ctx->samples_mb[1] = ctx->samples_mb[2] = NULL;
	ctx->_mb = NULL, ctx->_mbA = ctx->_mbB = ctx->_mbC = ctx->_mbD = ctx->mbCol = NULL;
}



/**
 * Conceals the missing or erroneous macroblocks of a frame, then deblocks its
 * remaining macroblocks and marks it complete. It copies RefPicList[0][0], or
 * predicts intra DC if negative.
 */
static void conceal_frame(Edge264Context *ctx, int currPic) {
	ctx->t.first_mb_in_slice = 0;
	ctx->t.slice_type = 0;
	memset(&ctx->t.pps, 0, sizeof(ctx->t.pps));
	initialize_context(ctx, currPic);
	
	// get QP of first correct macroblock
	int width = ctx->t.pic_width_in_mbs;
	int total = width * ctx->t.pic_height_in_mbs;
	int flip = ctx->t.frame_flip_bit;
	int i = 0;
	Edge264Macroblock *m = ctx->t.mb_buffer;
	for (int x = 0; i < total && m->recovery_bits != flip; i++, m++) {
		if (++x == width)
			x = 0, m++;
	}
	i8x4 QP = i < total ? m->QP_s : (i8x4){26, 26, 26};
	
	// loop over macroblocks to conceal each one
	while (ctx->CurrMbAddr < total) {
		if (mb->recovery_bits == flip) {
			QP = mb->QP_s;
		} else {
			int w = ((mb->recovery_bits & 1) != flip) ? 64 : (mb->recovery_bits >> 1) - 1;
			int unavail16x16 = (ctx->mbx == 0 ? 9 : 0) | (ctx->mbx == width - 1) << 2 | (ctx->mby == 0 ? 14 : 0);
			
			// save the existing samples (with Cb and Cr rows interleaved)
			uint8_t *pY = ctx->samples_mb[0], *pC = ctx->samples_mb[1];
			size_t stride_Y = ctx->t.stride[0], stride_C = ctx->t.stride[1] >> 1;
			u8x16 saved_Y[16];
			int64_t saved_C[16];
			for (int y = 0; y < 16; y++) {
				saved_Y[y] = loada128(pY + y * stride_Y);
				saved_C[y] = *(int64_t *)(pC + y * stride_C);
			}
			
			// predict over them
			if (ctx->t.RefPicList[0][0] >= 0) {
				mbA = (unavail16x16 & 1) ? &unavail_mb : mb - 1;
				mbB = (unavail16x16 & 2) ? &unavail_mb : mb - (width + 1);
				mbC = (unavail16x16 & 4) ? &unavail_mb : mb - width;
				mbD = (unavail16x16 & 8) ? &unavail_mb : mb - (width + 2);
				ctx->unavail4x4[0] = unavail16x16 & 3; // the only values read by decode_P_skip
				ctx->unavail4x4[5] = unavail16x16 & 4;
				mb->refIdx_s[0] = 0;
				mb->refIdx_s[1] = -1;
				decode_P_skip(ctx);
			} else {
				decode_intra16x16(pY, stride_Y, I16x16_DC_8 + (unavail16x16 & 3), set16(ctx->t.max_sample));
				decode_intraChroma(pC, stride_C, IC8x8_DC_8 + (unavail16x16 & 3), set16(ctx->t.max_sample));
				mb->refIdx_l = mb->refPic_l = -1;
				for (int k = 0; k < 8; k++)
					mb->mvs_v[k] = (i16x8){};
			}
			
			// blend them back
			i16x8 w0 = set16(64 - w), w1 = set16(w), round = set16(32);
			for (int y = 0; y < 16; y++) {
				uint8_t *qY = pY + y * stride_Y, *qC = pC + y * stride_C;
				u8x16 sY = saved_Y[y], vY = loada128(qY);
				i16x8 lo = (cvtlo8u16(sY) * w0 + cvtlo8u16(vY) * w1 + round) >> 6;
				i16x8 hi = (cvthi8u16(sY) * w0 + cvthi8u16(vY) * w1 + round) >> 6;
				*(u8x16 *)qY = packus16(lo, hi);
				i16x8 vC = (cvtlo8u16(loadu64(saved_C + y)) * w0 + cvtlo8u16(loadu64(qC)) * w1 + round) >> 6;
				*(int64_t *)qC = ((i64x2)packus16(vC, vC))[0];
			}
			mb->f.v = (i8x16){};
			mb->f.transform_size_8x8_flag = 1;
			mb->bits_l = 0;
			mb->nC_v[0] = mb->nC_v[1] = mb->nC_v[2] = (i8x16){};
			mb->QP_s = QP;
			mb->deblock_flags = 2 | (~unavail16x16 & 3) << 2;
			mb->FilterOffsetA = mb->FilterOffsetB = 0;
			mb->recovery_bits = flip | 2;
		}
		
		// move to the next macroblock
		ctx->CurrMbAddr++;
		ctx->_mb++;
		ctx->samples_mb[0] += 16;
		ctx->samples_mb[1] += 8;
		ctx->samples_mb[2] += 8;
		if (++ctx->mbx >= width) {
			ctx->_mb++;
			ctx->mbx = 0;
			ctx->mby++;
			ctx->samples_mb[0] += ctx->t.stride[0] * 16 - width * 16;
			ctx->samples_mb[1] += ctx->t.stride[1] * 8 - width * 8;
			ctx->samples_mb[2] += ctx->t.stride[1] * 8 - width * 8;
		}
	}
	
	// deblock the rest of the frame and mark it complete
	ctx->t.next_deblock_addr = ctx->d->next_deblock_addr[currPic];
	if ((unsigned)ctx->t.next_deblock_addr < total)
		deblock_until(ctx, currPic, total);
	ctx->d->remaining_mbs[currPic] = 0;
	__atomic_store_n(&ctx->d->next_deblock_addr[currPic], INT_MAX, __ATOMIC_RELEASE);
	ctx->d->erroneous_frames |= 1ull << currPic;
}



/**
 * Conceals a frame when its view ends without tasks left, from the closest
 * reference.
 */
static void recover_frame(Edge264Decoder *dec, int currPic) {
	int view = ~dec->base_views >> currPic & 1;
	Edge264SeqParameterSet *sps = &dec->sps[view];
	Edge264Context c = {.d = dec, .thread_id = -1};
	
	// frame-level fields (duplicated from initialize_task)
	c.t.ChromaArrayType = sps->ChromaArrayType;
	c.t.pic_width_in_mbs = sps->pic_width_in_mbs;
	c.t.pic_height_in_mbs = sps->pic_height_in_mbs;
	c.t.frame_flip_bit = dec->frame_flip_bits >> currPic & 1;
	c.t.stride[0] = dec->format.stride_luma;
	c.t.stride[1] = c.t.stride[2] = dec->format.stride_chroma;
	c.t.FrameId = dec->FrameIds[currPic];
	c.t.plane_size_Y = dec->plane_size_Y;
	c.t.plane_size_C = dec->plane_size_C;
	c.t.mb_buffer = (Edge264Macroblock *)dec->mb_buffers[currPic];
	memcpy(c.t.samples_buffers, dec->samples_buffers, sizeof(c.t.samples_buffers));
	c.t.max_sample = (1 << sps->fmt.bit_depth) - 1;
	
	// find reference with closest POC for inter concealment
	int ref = -1;
	int64_t best = INT64_MAX;
	for (uint64_t r = (dec->prev_short_term_frames ^ dec->prev_long_term_frames) & (dec->base_views ^ -view); r; r &= r - 1) {
		int pic = __builtin_ctzll(r);
		int64_t diff = llabs(dec->FieldOrderCnt[pic][0] - dec->FieldOrderCnt[currPic][0]);
		if (pic != currPic && __atomic_load_n(&dec->next_deblock_addr[pic], __ATOMIC_RELAXED) == INT_MAX && diff < best)
			best = diff, ref = pic;
	}
	c.t.RefPicList[0][0] = ref;
	conceal_frame(&c, currPic);
}



/**
 * This function is the entry point for worker threads, where they consume
 * tasks continuously until stopped by the parent process.
 */
void *ADD_VARIANT(edge264_worker_loop)(void *arg) {
	Edge264Context c;
	c.d = (void *)((uintptr_t)arg & -16);
	c.thread_id = c.d->set.n_threads > 1 ? (uintptr_t)arg & 15 : -1;
	c.log_base_us = c.d->log_base_us;
	c.log_cb = c.d->set.log_cb;
	c.log_ctx = c.d->set.log_ctx;
	c.log_indent = c.d->set.n_threads > 1 ? "  " : "    ";
	c.samples_mb[0] = c.samples_mb[1] = c.samples_mb[2] = NULL;
	c._mb = NULL, c._mbA = c._mbB = c._mbC = c._mbD = c.mbCol = NULL;
	if (c.thread_id >= 0)
		pthread_mutex_lock(&c.d->lock);
	while (1) {
		// take the oldest task, so that the frames it may wait for are being decoded (prevents deadlocks), with the slices of a frame one at a time to publish all its rows
		int task_id = -1;
		while (1) {
			uint64_t started_frames = 0;
			for (unsigned b = c.d->busy_tasks & ~c.d->pending_tasks; b; b &= b - 1)
				started_frames |= 1ull << c.d->taskPics[__builtin_ctz(b)];
			for (unsigned p = c.d->pending_tasks; p; p &= p - 1) {
				int i = __builtin_ctz(p);
				if (started_frames & 1ull << c.d->taskPics[i])
					continue;
				int diff = task_id < 0 ? -1 : c.d->tasks[i].FrameId - c.d->tasks[task_id].FrameId;
				if (diff < 0 || (diff == 0 && c.d->tasks[i].first_mb_in_slice < c.d->tasks[task_id].first_mb_in_slice))
					task_id = i;
			}
			if (task_id >= 0 || c.d->shutdown)
				break;
			pthread_cond_wait(&c.d->task_ready, &c.d->lock);
		}
		if (c.d->shutdown)
			break;
		int currPic = c.d->taskPics[task_id];
		c.d->pending_tasks &= ~(1u << task_id);
		if (c.thread_id >= 0)
			pthread_mutex_unlock(&c.d->lock);
		unsigned long long clock_start = get_relative_time_us() - c.log_base_us;
		c.t = c.d->tasks[task_id];
		unsigned approx_byte_size = (-(int)c.t.gb.cpb_off * 8 + SIZE_BIT * 2 + 6 - ctz(c.t.gb.lsb_cache)) >> 3;
		initialize_context(&c, currPic);
		
		// deblock and signal progress along decoding if all previous mbs are already deblocked
		int start_deblock_addr = __atomic_load_n(&c.d->next_deblock_addr[currPic], __ATOMIC_ACQUIRE);
		c.t.next_deblock_idc = (start_deblock_addr == c.t.first_mb_in_slice) ? currPic : -1;
		c.t.next_deblock_addr = (start_deblock_addr == c.t.first_mb_in_slice ||
			c.t.disable_deblocking_filter_idc == 2) ? c.t.first_mb_in_slice : INT_MIN;
		
		// call the function containing the macroblock decoding loop
		size_t ret;
		if (!c.t.pps.entropy_coding_mode_flag) {
			c.mb_skip_run = -1;
			ret = parse_slice_data_cavlc(&c);
		} else {
			cabac_start(&c);
			cabac_init(&c);
			c.mb_qp_delta_nz = 0;
			c.nC_inc_v[0] = c.nC_inc_v[1] = c.nC_inc_v[2] = (i8x16){};
			c.ctxIdxOffsets_l = (i16x4){};
			c.coeff_abs_inc_l = (i8x8){};
			ret = parse_slice_data_cabac(&c);
		}
		
		// no current macroblock past this point
		c.samples_mb[0] = c.samples_mb[1] = c.samples_mb[2] = NULL;
		c._mb = NULL, c._mbA = c._mbB = c._mbC = c._mbD = c.mbCol = NULL;
		
		if (c.d->set.nal_cb != NULL)
			c.d->set.nal_cb(c.d->set.nal_ctx, c.t.gb.nal_ref, (int)ret);
		
		// deblock the rest of mbs in this slice
		if (c.t.next_deblock_addr >= 0) {
			c.t.next_deblock_addr = maxs(c.t.next_deblock_addr, c.t.first_mb_in_slice);
			deblock_until(&c, currPic, c.CurrMbAddr);
		}
		
		// on error, recover mbs and signal them as erroneous (allows overwrite by redundant slices)
		if (__builtin_expect(ret != 0, 0))
			recover_slice(&c);
		
		// update c.d->next_deblock_addr, considering it might have reached first_mb_in_slice since start, or a next slice might have increased it
		int next_deblock_addr = __atomic_load_n(&c.d->next_deblock_addr[currPic], __ATOMIC_ACQUIRE);
		if (next_deblock_addr >= c.t.first_mb_in_slice && next_deblock_addr < c.CurrMbAddr &&
		    (c.t.disable_deblocking_filter_idc != 0 || c.t.next_deblock_addr >= 0)) {
			__atomic_store_n(&c.d->next_deblock_addr[currPic], c.CurrMbAddr, __ATOMIC_RELEASE);
			pthread_cond_broadcast(&c.d->task_progress[currPic]);
		}
		
		// deblock the rest of the frame if all mbs have been decoded correctly
		int remaining_mbs = ret ?: __atomic_sub_fetch(&c.d->remaining_mbs[currPic], c.CurrMbAddr - c.t.first_mb_in_slice, __ATOMIC_ACQ_REL);
		if (remaining_mbs == 0) {
			c.t.next_deblock_addr = c.d->next_deblock_addr[currPic];
			int end = c.t.pic_width_in_mbs * c.t.pic_height_in_mbs;
			if ((unsigned)c.t.next_deblock_addr < end)
				deblock_until(&c, currPic, end);
		}
		
		// print benchmarking information
		if (c.d->set.flags & EDGE264_SET_LOGTIMINGS) {
			unsigned long long clock_end = get_relative_time_us() - c.log_base_us;
			snprintf(c.log_buf, sizeof(c.log_buf),
				"\n- thread_id: %d\n"
				"  FrameId: %u\n"
				"  first_mb_in_slice: %u\n"
				"  approx_byte_size: %u\n"
				"  decoding_start_us: %llu\n"
				"  decoding_end_us: %llu\n"
				"  slice_result: %s\n",
				c.thread_id, c.t.FrameId, c.t.first_mb_in_slice, approx_byte_size, clock_start, clock_end, ret_to_str(ret));
			c.log_cb(c.log_ctx, c.log_buf);
		}
		
		// the last task on the frame signals it if complete, or conceals it if its view has ended
		if (c.thread_id >= 0)
			pthread_mutex_lock(&c.d->lock);
		c.d->busy_tasks &= ~(1u << task_id);
		int is_last = (w_frames(c.d) & 1ull << currPic) == 0;
		if (is_last && c.d->remaining_mbs[currPic] == 0) {
			__atomic_store_n(&c.d->next_deblock_addr[currPic], INT_MAX, __ATOMIC_RELEASE);
		} else if (is_last && c.d->reset_tasks == 0 &&
			(c.d->au.currPic[c.t.view_id] != currPic || c.d->au.view_id != c.t.view_id)) {
			int ref = -1;
			for (int i = 0; i < 32; i++) {
				if (c.t.RefPicList[0][i] >= c.t.view_id * 32) { // skips inter-view references
					ref = c.t.RefPicList[0][i];
					break;
				}
			}
			c.t.RefPicList[0][0] = ref;
			c.d->busy_tasks |= 1u << task_id; // keeps both frames while waiting for the reference
			while (ref >= 0 && __atomic_load_n(&c.d->next_deblock_addr[ref], __ATOMIC_RELAXED) != INT_MAX && c.d->reset_tasks == 0)
				pthread_cond_wait(&c.d->task_progress[ref], &c.d->lock);
			if (c.d->reset_tasks == 0)
				conceal_frame(&c, currPic);
			c.d->busy_tasks &= ~(1u << task_id);
		}
		if (c.thread_id < 0)
			return (void *)ret;
		if (__atomic_load_n(&c.d->next_deblock_addr[currPic], __ATOMIC_RELAXED) == INT_MAX)
			pthread_cond_broadcast(&c.d->task_progress[currPic]);
		pthread_cond_signal(&c.d->task_complete);
	}
	pthread_mutex_unlock(&c.d->lock);
	return NULL;
}



static void insert_missing_view(Edge264Decoder *dec, int view_id) {
	uint64_t side = dec->base_views ^ -view_id;
	int pic = dec->au.spare_frame;
	dec->au.spare_frame = -1;
	memset(dec->samples_buffers[pic], 128, dec->plane_size_Y + dec->plane_size_C); // macroblocks are never read
	dec->erroneous_frames |= 1ull << pic;
	dec->missing_ref_frames &= ~(1ull << pic);
	for (int i = 0; i < 3; i++)
		dec->slice_type_frames[i] &= ~(1ull << pic);
	dec->to_get_frames |= 1ull << pic;
	dec->frame_refs[pic] = dec->frame_refs[dec->au.currPic[view_id ^ 1]];
	dec->FrameIds[pic] = ++dec->prevFrameId;
	dec->FrameNums[pic] = dec->PrevRefFrameNum[view_id];
	dec->remaining_mbs[pic] = 0;
	dec->next_deblock_addr[pic] = INT_MAX;
	dec->FieldOrderCnt[pic][0] = dec->frame_top_poc;
	dec->FieldOrderCnt[pic][1] = dec->frame_bottom_poc;
	if (dec->au.is_curr_ref[view_id ^ 1])
		dec->prevPicOrderCnt[view_id] = (int32_t)dec->frame_top_poc;
	dec->au.currPic[view_id] = pic;
	dec->au.is_curr_ref[view_id] = 0;
	dec->au.next_short_term_frames = (dec->au.next_short_term_frames & ~side) | (dec->prev_short_term_frames & side);
	dec->au.next_long_term_frames = (dec->au.next_long_term_frames & ~side) | (dec->prev_long_term_frames & side);
	for (uint64_t r = dec->prev_long_term_frames & side; r; r &= r - 1) {
		int i = __builtin_ctzll(r);
		dec->au.next_LongTermFrameIdx[i] = dec->prev_LongTermFrameIdx[i];
	}
	bump_extra_frames(dec, view_id, 0);
}



/**
 * On a frame_num gap (8.2.5.2), dereference past frames for non-existing
 * frames, and fill free slots with scratch FrameNums, FieldOrderCnt and
 * FrameIds for reference lists and logs. Returns 1 on lack of free slots, or if
 * they would exceed min_frame_buffers.
 */
static int reserve_gap_frames(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264AccessUnit *au, int gap) {
	uint64_t side = dec->base_views ^ -au->view_id;
	int sref_slots = maxs(maxs(sps->max_num_ref_frames, 1) - __builtin_popcountll(au->next_long_term_frames & ~au->next_short_term_frames & side), 0);
	int non_existing = mins(gap, sref_slots);
	for (int num_srefs = non_existing + __builtin_popcountll(au->next_short_term_frames & side); num_srefs > sref_slots; num_srefs--) {
		int unref = 0, lowest = INT_MAX;
		for (uint64_t r = au->next_short_term_frames & side; r; r &= r - 1) {
			int i = __builtin_ctzll(r);
			if (dec->FrameNums[i] < lowest)
				lowest = dec->FrameNums[unref = i];
		}
		au->local_gap_unrefs |= 1ull << unref;
		au->next_short_term_frames &= ~au->local_gap_unrefs;
		au->next_long_term_frames &= ~au->local_gap_unrefs;
	}
	uint64_t avail = side & ~unavail_frames(dec) & ~(1ull << au->currPic[au->view_id]);
	unsigned FrameId = dec->prevFrameId + (dec->base_views != UINT64_MAX && au->currPic[au->view_id ^ 1] < 0 && (dec->au.currPic[0] < 0) != (dec->au.currPic[1] < 0));
	for (unsigned UnusedShortTermFrameNum = au->local_FrameNum - non_existing; UnusedShortTermFrameNum < au->local_FrameNum && avail; UnusedShortTermFrameNum++, avail &= avail - 1) {
		int i = __builtin_ctzll(avail);
		au->local_gap_pics |= 1ull << i;
		dec->FrameNums[i] = UnusedShortTermFrameNum;
		dec->FrameIds[i] = ++FrameId;
		int PicOrderCnt = 0;
		if (sps->pic_order_cnt_type == 2) {
			PicOrderCnt = UnusedShortTermFrameNum * 2;
		} else if (sps->num_ref_frames_in_pic_order_cnt_cycle > 0 && UnusedShortTermFrameNum > 0) {
			PicOrderCnt = ((UnusedShortTermFrameNum - 1) / sps->num_ref_frames_in_pic_order_cnt_cycle) *
				sps->PicOrderCntDeltas[sps->num_ref_frames_in_pic_order_cnt_cycle - 1] +
				sps->PicOrderCntDeltas[(UnusedShortTermFrameNum - 1) % sps->num_ref_frames_in_pic_order_cnt_cycle];
		}
		dec->FieldOrderCnt[i][0] = au->local_TopFieldOrderCnt - (int32_t)au->local_TopFieldOrderCnt + PicOrderCnt; // in the GOP of the current picture
		dec->FieldOrderCnt[i][1] = dec->FieldOrderCnt[i][0] + sps->offset_for_top_to_bottom_field;
	}
	while (r_frames(dec) & au->local_gap_pics)
		pthread_cond_wait(&dec->task_complete, &dec->lock);
	au->next_short_term_frames |= au->local_gap_pics;
	au->next_long_term_frames |= au->local_gap_pics;
	uint64_t used = unavail_frames(dec) | au->local_gap_pics | 1ull << au->currPic[au->view_id];
	return __builtin_popcountll(au->local_gap_pics) < non_existing || __builtin_popcountll(used & side) > __builtin_popcountll(dec->min_frame_slots & side);
}



/**
 * Inserts the non-existing frames reserved by reserve_gap_frames, after the end
 * of the access unit, as gray frames (8.2.5.2).
 */
static void insert_gap_frames(Edge264Decoder *dec, Edge264SeqParameterSet *sps, const Edge264AccessUnit *au) {
	dec->prev_short_term_frames &= ~au->local_gap_unrefs;
	dec->prev_long_term_frames &= ~au->local_gap_unrefs;
	dec->au.next_short_term_frames &= ~au->local_gap_unrefs;
	dec->au.next_long_term_frames &= ~au->local_gap_unrefs;
	bump_extra_frames(dec, au->view_id, __builtin_popcountll(au->local_gap_pics));
	assert(__builtin_popcountll(au->local_gap_pics | dpb_frames(dec, au->view_id)) <= sps->max_dec_frame_buffering);
	int mbs = (sps->pic_width_in_mbs + 1) * sps->pic_height_in_mbs - 1;
	for (uint64_t o = au->local_gap_pics; o; o &= o - 1) {
		int i = __builtin_ctzll(o);
		memset(dec->samples_buffers[i], 128, dec->plane_size_Y + dec->plane_size_C);
		for (int j = 0; j < mbs; j++)
			dec->mb_buffers[i][j] = unavail_mb;
		dec->frame_flip_bits &= ~(1ull << i);
		dec->erroneous_frames |= 1ull << i;
		dec->FrameIds[i] = ++dec->prevFrameId;
		dec->remaining_mbs[i] = 0;
		dec->next_deblock_addr[i] = INT_MAX;
	}
	dec->prev_short_term_frames |= au->local_gap_pics;
	dec->prev_long_term_frames |= au->local_gap_pics;
	dec->PrevRefFrameNum[au->view_id] = au->local_FrameNum - 1; // even if no frame was inserted
}



/**
 * An access unit ends when a slice of the next one is detected as per 7.4.1.2.4:
 * _ frame_num differs (FrameNums holds the value unaffected by mmco5)
 * _ pic_parameter_set_id differs
 * _ nal_ref_idc differs
 * _ pic_order_cnt_type=0 and pic_order_cnt_lsb or delta_pic_order_cnt_bottom differs
 * _ pic_order_cnt_type=1 and delta_pic_order_cnt[0] or [1] differs
 * _ idr_pic_id differs (useful on streams of IDRs), with -1 when IdrPicFlag=0
 * _ view_id differs
 * Views may come in any order inside an access unit, but each view must finish
 * before starting the other.
 */
static void end_access_unit(Edge264Decoder *dec) {
	if (dec->frame_top_poc == INT64_MIN)
		return;
	
	if (dec->base_views != UINT64_MAX && (dec->au.currPic[0] < 0 || dec->au.currPic[1] < 0))
		insert_missing_view(dec, dec->au.currPic[0] >= 0);
	
	// complete both views, leaving the concealment of those with tasks left to the last one
	for (int view_id = 0; view_id < 2; view_id++) {
		int pic = dec->au.currPic[view_id];
		if (dec->au.is_curr_ref[view_id]) {
			dec->PrevRefFrameNum[view_id] = dec->FrameNums[pic];
			dec->prevPicOrderCnt[view_id] = (int32_t)dec->FieldOrderCnt[pic][0];
		}
		if (__atomic_load_n(&dec->next_deblock_addr[pic], __ATOMIC_RELAXED) != INT_MAX && (w_frames(dec) & 1ull << pic) == 0)
			recover_frame(dec, pic);
		if (dec->base_views == UINT64_MAX) break;
	}
	
	// mmco5 in any view applies to all views, since G.8.1 requires them to keep equal POCs
	if (dec->au.is_mmco5_frame) {
		dec->poc_msb++;
		for (int view_id = 0; view_id < 2; view_id++) {
			int pic = dec->au.currPic[view_id];
			int TopFieldOrderCnt = dec->FieldOrderCnt[pic][0];
			int BottomFieldOrderCnt = dec->FieldOrderCnt[pic][1];
			int tempPicOrderCnt = mins(TopFieldOrderCnt, BottomFieldOrderCnt);
			dec->FieldOrderCnt[pic][0] = ((int64_t)dec->poc_msb << 32) + TopFieldOrderCnt - tempPicOrderCnt;
			dec->FieldOrderCnt[pic][1] = ((int64_t)dec->poc_msb << 32) + BottomFieldOrderCnt - tempPicOrderCnt;
			dec->FrameNums[pic] = 0;
			if ((dec->au.next_short_term_frames | dec->au.next_long_term_frames) & 1ull << pic)
				dec->PrevRefFrameNum[view_id] = 0;
			dec->prevPicOrderCnt[view_id] = (unsigned)TopFieldOrderCnt - tempPicOrderCnt;
			if (dec->base_views == UINT64_MAX) break;
		}
		uint64_t keep = 1ull << dec->au.currPic[0] | (dec->au.currPic[1] >= 0 ? 1ull << dec->au.currPic[1] : 0); // both sides cover all slots
		dec->au.next_short_term_frames &= keep;
		dec->au.next_long_term_frames &= keep;
	}
	dec->prev_short_term_frames = dec->au.next_short_term_frames;
	dec->prev_long_term_frames = dec->au.next_long_term_frames;
	memcpy(dec->prev_LongTermFrameIdx, dec->au.next_LongTermFrameIdx, sizeof(dec->prev_LongTermFrameIdx));
	dec->au.currPic[0] = dec->au.currPic[1] = -1;
	dec->au.is_idr_frame = dec->au.is_mmco5_frame = 0;
	dec->au.inter_view_ref = 1;
	dec->frame_top_poc = dec->frame_bottom_poc = INT64_MIN;
}



static void end_sequence(Edge264Decoder *dec) {
	end_access_unit(dec);
	dec->output_frames |= dec->to_get_frames;
	memset((void *)dec + offsetof(Edge264Decoder, hH), 0, sizeof(*dec) - offsetof(Edge264Decoder, hH));
	dec->poc_msb++;
	dec->au.currPic[0] = dec->au.currPic[1] = dec->au.spare_frame = -1;
	dec->PrevRefFrameNum[0] = dec->PrevRefFrameNum[1] = -1;
	dec->au.inter_view_ref = 1;
	dec->frame_top_poc = dec->frame_bottom_poc = INT64_MIN;
}



/**
 * In rare cases with missing views, AUDs are the only way to tell two
 * consecutive IDRs apart.
 */
int ADD_VARIANT(edge264_parse_access_unit_delimiter)(Edge264Decoder *dec) {
	if (dec->gb.oob) {
		dec->nal_text = "out-of-bounds value";
		return print_header(dec, EDGE264_BADSTREAM);
	}
	end_access_unit(dec);
	#if VARIANT == LOGS
		static const char * const primary_pic_type_names[8] =
			{"I", "I,P", "I,P,B", "SI", "SI,SP", "I,SI", "I,SI,P,SP", "I,SI,P,SP,B"};
		int primary_pic_type = get_uv(&dec->gb, 3);
		log_dec(dec, "  primary_pic_type: %u # %s\n",
			primary_pic_type, primary_pic_type_names[primary_pic_type]);
	#endif
	return print_header(dec, 0);
}



int ADD_VARIANT(edge264_parse_end_of_sequence)(Edge264Decoder *dec) {
	if ((dec->gb.oob && (dec->nal_text = "out-of-bounds value")) ||
		(bytes_to_end(&dec->gb) != 0 && (dec->nal_text = "unexpected payload"))) {
		return print_header(dec, EDGE264_BADSTREAM);
	}
	end_sequence(dec);
	if (dec->nal_unit_type == 11) {
		memset(dec->sps, 0, sizeof(dec->sps)); // reverts to 2D
		memset(dec->PPS, 0, (dec->max_pps_id + 1) * sizeof(*dec->PPS));
	}
	return print_header(dec, 0);
}



/**
 * Compute TopFieldOrderCnt/BottomFieldOrderCnt of the current picture (8.2.1).
 * Don't change the outer 3-branch structure.
 */
static void compute_poc(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264Task *t, Edge264AccessUnit *au, int prevPicOrderCnt) {
	int TopFieldOrderCnt, BottomFieldOrderCnt;
	if (sps->pic_order_cnt_type == 0) {
		int shift = WORD_BIT - sps->log2_max_pic_order_cnt_lsb;
		prevPicOrderCnt = dec->IdrPicFlag ? 0 : prevPicOrderCnt;
		int inc = ((int)(((unsigned)au->pic_order_cnt_lsb - prevPicOrderCnt - 1) << shift) >> shift) + 1;
		TopFieldOrderCnt = (unsigned)prevPicOrderCnt + inc;
		BottomFieldOrderCnt = (unsigned)TopFieldOrderCnt + au->delta_pic_order_cnt_bottom;
		log_dec(dec, "  pic_order_cnt: {type: 0, bits: %u, absolute: %d",
			sps->log2_max_pic_order_cnt_lsb, TopFieldOrderCnt);
		if (t->pps.bottom_field_pic_order_in_frame_present_flag && !t->field_pic_flag)
			log_dec(dec, ", bottom: %d", BottomFieldOrderCnt);
		log_dec(dec, "}\n");
	} else if (sps->pic_order_cnt_type == 1) {
		log_dec(dec, "  pic_order_cnt: {type: 1");
		if (!sps->delta_pic_order_always_zero_flag) {
			log_dec(dec, ", delta0: %d", au->delta_pic_order_cnt0);
			if (t->pps.bottom_field_pic_order_in_frame_present_flag && !t->field_pic_flag)
				log_dec(dec, ", delta1: %d", au->delta_pic_order_cnt1);
		}
		int absFrameNum = (sps->num_ref_frames_in_pic_order_cnt_cycle > 0) ? au->local_FrameNum : 0;
		absFrameNum -= (dec->nal_ref_idc == 0 && absFrameNum > 0);
		TopFieldOrderCnt = (unsigned)au->delta_pic_order_cnt0 + (dec->nal_ref_idc ? 0 : sps->offset_for_non_ref_pic);
		if (absFrameNum > 0) {
			TopFieldOrderCnt += (unsigned)((absFrameNum - 1) / sps->num_ref_frames_in_pic_order_cnt_cycle) *
				sps->PicOrderCntDeltas[sps->num_ref_frames_in_pic_order_cnt_cycle - 1] +
				sps->PicOrderCntDeltas[(absFrameNum - 1) % sps->num_ref_frames_in_pic_order_cnt_cycle];
		}
		BottomFieldOrderCnt = (unsigned)TopFieldOrderCnt + sps->offset_for_top_to_bottom_field + au->delta_pic_order_cnt1;
		log_dec(dec, (TopFieldOrderCnt == BottomFieldOrderCnt) ?
			", absolute: %d}\n" : ", absolute: %d, bottom: %d}\n",
			TopFieldOrderCnt, BottomFieldOrderCnt);
	} else {
		TopFieldOrderCnt = BottomFieldOrderCnt = (unsigned)au->local_FrameNum * 2 + (dec->nal_ref_idc != 0) - 1;
		log_dec(dec, "  pic_order_cnt: {type: 2, absolute: %d}\n", TopFieldOrderCnt);
	}
	au->local_TopFieldOrderCnt = ((int64_t)dec->poc_msb << 32) + TopFieldOrderCnt;
	au->local_BottomFieldOrderCnt = ((int64_t)dec->poc_msb << 32) + BottomFieldOrderCnt;
}



/**
 * Initialises and updates the reference picture lists (8.2.4).
 *
 * Both initialisation and parsing of ref_pic_list_modification are fit into a
 * single function to foster compactness and maintenance. Performance is not
 * crucial here. Returns 0 if there is no frame to fill the lists with.
 */
static int parse_ref_pic_list_modification(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264Task *t, Edge264AccessUnit *au)
{
	// initial sort on FrameNum for P, on PicOrderCnt for B
	int view_id = au->view_id;
	uint64_t side = dec->base_views ^ -view_id;
	int count[3] = {0, 0, 0}; // number of refs before/after/long
	int size = 0;
	if (!dec->IdrPicFlag) {
		uint64_t refs = (t->slice_type != 0 && sps->pic_order_cnt_type == 0) ?
			(au->next_short_term_frames ^ au->next_long_term_frames) & side :
			(au->next_short_term_frames | au->next_long_term_frames) & side;
		for (unsigned next = 0; refs; refs ^= 1ull << next) {
			int best = INT_MAX;
			for (uint64_t r = refs; r; r &= r - 1) {
				int i = __builtin_ctzll(r);
				int64_t diff;
				if (i == au->local_mmco5Pic) { // rebased by end_access_unit at commit
					int TopFieldOrderCnt = dec->FieldOrderCnt[i][0];
					int BottomFieldOrderCnt = dec->FieldOrderCnt[i][1];
					diff = (t->slice_type == 0) ? -au->local_FrameNum :
						((int64_t)(dec->poc_msb + 1) << 32) + TopFieldOrderCnt - mins(TopFieldOrderCnt, BottomFieldOrderCnt) - au->local_TopFieldOrderCnt;
				} else {
					diff = (t->slice_type == 0)
						? dec->FrameNums[i] - au->local_FrameNum
						: dec->FieldOrderCnt[i][0] - au->local_TopFieldOrderCnt;
				}
				diff = minll(maxll(diff, -65535), 32767);
				int ShortTermNum = (diff <= 0) ? -diff : 0x10000 + diff;
				int LongTermNum = au->next_LongTermFrameIdx[i] + 0x20000;
				int v = (au->next_short_term_frames & 1ull << i) ? ShortTermNum : LongTermNum;
				if (v < best || (v == best && (int32_t)(dec->FrameIds[i] - dec->FrameIds[next]) < 0))
					best = v, next = i;
			}
			t->RefPicList[0][size++] = next;
			count[best >> 16]++;
		}
	}
	
	// fill RefPicListL1 by swapping before/after references
	for (int src = 0; src < size; src++) {
		int dst = (src < count[0]) ? src + count[1] :
			(src < count[0] + count[1]) ? src - count[0] : src;
		t->RefPicList[1][dst] = t->RefPicList[0][src];
	}
	
	// When decoding a field, extract a list of fields from each list of frames.
	/*union { int8_t q[32]; i8x16 v[2]; } RefFrameList;
	for (int l = 0; t->field_pic_flag && l <= t->slice_type; l++) {
		i8x16 v = t->RefPicList_v[l * 2];
		RefFrameList.v[0] = v;
		RefFrameList.v[1] = v + (i8x16){16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16};
		size = 0;
		int i = t->bottom_field_flag << 4; // first parity to check
		int j = i ^ 16; // other parity to alternate
		int lim_i = i + count[0] + count[1]; // set a first limit to short term frames
		int lim_j = j + count[0] + count[1]; // don't init with XOR as there can be 16 refs!
		int tot = count[0] + count[1] + count[2]; // ... then long term
		
		// probably not the most readable portion, yet otherwise needs a lot of code
		for (int k;;) {
			if (i >= lim_i) {
				if (j < lim_j) { // i reached limit but not j, swap them
					k = i, i = j, j = k;
					k = lim_i, lim_i = lim_j, lim_j = k;
				} else if (min(lim_i, lim_j) < tot) { // end of short term refs, go for long
					int parity = t->bottom_field_flag << 4;
					i = (t->bottom_field_flag << 4) + count[0] + count[1];
					j = i ^ 16;
					lim_i = i + count[2];
					lim_j = j + count[2];
				} else break; // end of long term refs, break
			}
			int pic = RefFrameList.q[i++];
			if (dec->prev_short_term_frames_l & 1ull << pic) {
				t->RefPicList[l][size++] = pic;
				if (j < lim_j) { // swap parity if we have not emptied other parity yet
					k = i, i = j, j = k;
					k = lim_i, lim_i = lim_j, lim_j = k;
				}
			}
		}
	}*/
	
	// Swap the two first slots of RefPicListL1 if the same as RefPicListL0.
	if (t->RefPicList[0][1] >= 0 && t->RefPicList[0][0] == t->RefPicList[1][0]) {
		t->RefPicList[1][0] = t->RefPicList[0][1];
		t->RefPicList[1][1] = t->RefPicList[0][0];
	}
	
	// append the inter-view ref after the temporal lists are complete (G.8.2)
	if (dec->nal_unit_type == 20 && au->inter_view_ref && au->currPic[0] >= 0) {
		t->RefPicList[0][size] = t->RefPicList[1][size] = au->currPic[0];
		size++;
	}
	
	// without references, use any non-existing frame (excluded above) or reference preceding an IDR
	uint64_t stored = (au->next_short_term_frames | au->next_long_term_frames) & side;
	if (size == 0 && stored != 0) {
		t->RefPicList[0][0] = t->RefPicList[1][0] = __builtin_ctzll(stored);
		au->local_missing_refs = size = 1;
	}
	
	i8x16 fallback = set8(t->RefPicList[0][0]); // closest reference
	// parse the ref_pic_list_modification() header
	for (int l = 0; l <= t->slice_type; l++) {
		unsigned picNumLX = (t->field_pic_flag) ? au->local_FrameNum * 2 + 1 : au->local_FrameNum;
		if (get_u1(&dec->gb)) { // ref_pic_list_modification_flag
			log_dec(dec, "  ref_pic_list_modification_l%u: [", l);
			for (int refIdx = 0;; refIdx++) {
				int modification_of_pic_nums_idc = get_ue16(&dec->gb, dec->nal_unit_type == 20 ? 5 : 3);
				if (modification_of_pic_nums_idc == 3 || refIdx == 32)
					break;
				int num = get_ue32(&dec->gb, (1 << (sps->log2_max_frame_num + t->field_pic_flag)) - 1);
				log_dec(dec, "[\"%s\",%+d],",
					modification_of_pic_nums_idc < 2 ? "sref" : modification_of_pic_nums_idc == 2 ? "lref" : "view",
					modification_of_pic_nums_idc % 4 == 0 ? -num - 1 : num + (modification_of_pic_nums_idc != 2));
				int pic = modification_of_pic_nums_idc >= 4 ? au->currPic[0] : -1; // inter-view ref for idc 4 and 5, -1 (fallback) if missing
				if (modification_of_pic_nums_idc < 2) {
					picNumLX = (modification_of_pic_nums_idc == 0) ? picNumLX - (num + 1) : picNumLX + (num + 1);
					unsigned MaskFrameNum = (1 << sps->log2_max_frame_num) - 1;
					// iterate on short-term and non-existing frames
					for (uint64_t r = au->next_short_term_frames & side; r; r &= r - 1) {
						int i = __builtin_ctzll(r);
						if ((((i == au->local_mmco5Pic ? 0 : dec->FrameNums[i]) ^ picNumLX) & MaskFrameNum) == 0) {
							pic = i;
							break;
						}
					}
				} else if (modification_of_pic_nums_idc == 2) {
					// iterate on long-term frames only
					for (uint64_t r = au->next_long_term_frames & ~au->next_short_term_frames & side; r; r &= r - 1) {
						int i = __builtin_ctzll(r);
						if (au->next_LongTermFrameIdx[i] == num) {
							pic = i;
							break;
						}
					}
				}
				au->local_missing_refs |= pic < 0;
				int buf = pic;
				int cIdx = refIdx;
				do {
					int swap = t->RefPicList[l][cIdx];
					t->RefPicList[l][cIdx] = buf;
					buf = swap;
				} while (++cIdx < t->pps.num_ref_idx_active[l] && buf != pic);
			}
			log_dec(dec, "]\n");
		}
	}
	
	// conceal missing references so that inter prediction never reads from slot -1, then remove inactive ones
	int num0 = t->pps.num_ref_idx_active[0];
	int num1 = t->slice_type == 1 ? t->pps.num_ref_idx_active[1] : 0;
	au->local_missing_refs |= t->RefPicList[0][num0 - 1] < 0 || (num1 > 0 && t->RefPicList[1][num1 - 1] < 0);
	t->RefPicList_v[0] = ifelse_msb(t->RefPicList_v[0], fallback, t->RefPicList_v[0]) | shlv128(set8(-1), mins(num0, 16));
	t->RefPicList_v[1] = ifelse_msb(t->RefPicList_v[1], fallback, t->RefPicList_v[1]) | shlv128(set8(-1), maxs(num0 - 16, 0));
	t->RefPicList_v[2] = ifelse_msb(t->RefPicList_v[2], fallback, t->RefPicList_v[2]) | shlv128(set8(-1), mins(num1, 16));
	t->RefPicList_v[3] = ifelse_msb(t->RefPicList_v[3], fallback, t->RefPicList_v[3]) | shlv128(set8(-1), maxs(num1 - 16, 0));
	
	#if VARIANT == LOGS
		for (int lx = 0; lx <= t->slice_type; lx++) {
			log_dec(dec, lx == 0 ? "  RefPicLists: [[" : "], [");
			for (int i = 0; size > 0 && i < t->pps.num_ref_idx_active[lx]; i++) {
				int pic = t->RefPicList[lx][i];
				log_dec(dec, i == 0 ? "%u" : ",%u", dec->FrameIds[pic]);
			}
		}
		log_dec(dec, "]]\n");
	#endif
	return size;
}



/**
 * Parses coefficients for weighted sample prediction (7.4.3.2 and 8.4.2.3).
 */
static void parse_pred_weight_table(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264Task *t)
{
	// further tests will depend only on weighted_bipred_idc
	if (t->slice_type == 0)
		t->pps.weighted_bipred_idc = t->pps.weighted_pred_flag;
	
	// parse explicit weights/offsets
	if (t->pps.weighted_bipred_idc == 1) {
		t->luma_log2_weight_denom = get_ue16(&dec->gb, 7);
		if (sps->ChromaArrayType != 0)
			t->chroma_log2_weight_denom = get_ue16(&dec->gb, 7);
		for (int l = 0; l <= t->slice_type; l++) {
			log_dec(dec, "  explicit_weights_l%u:\n", l);
			for (int i = l * 32; i < l * 32 + t->pps.num_ref_idx_active[l]; i++) {
				if (get_u1(&dec->gb)) {
					t->explicit_weights[0][i] = get_se16(&dec->gb, -128, 127);
					t->explicit_offsets[0][i] = get_se16(&dec->gb, -128, 127);
				} else {
					t->explicit_weights[0][i] = 1 << t->luma_log2_weight_denom;
					t->explicit_offsets[0][i] = 0;
				}
				if (sps->ChromaArrayType != 0 && get_u1(&dec->gb)) {
					t->explicit_weights[1][i] = get_se16(&dec->gb, -128, 127);
					t->explicit_offsets[1][i] = get_se16(&dec->gb, -128, 127);
					t->explicit_weights[2][i] = get_se16(&dec->gb, -128, 127);
					t->explicit_offsets[2][i] = get_se16(&dec->gb, -128, 127);
				} else {
					t->explicit_weights[1][i] = 1 << t->chroma_log2_weight_denom;
					t->explicit_offsets[1][i] = 0;
					t->explicit_weights[2][i] = 1 << t->chroma_log2_weight_denom;
					t->explicit_offsets[2][i] = 0;
				}
				log_dec(dec, sps->ChromaArrayType ? "  - {Y: \"* %d >> %u + %d\", Cb: \"* %d >> %u + %d\", Cr: \"* %d >> %u + %d\"}\n" : "  - {Y: \"* %d >> %u + %d\"}\n",
					t->explicit_weights[0][i], t->luma_log2_weight_denom, t->explicit_offsets[0][i],
					t->explicit_weights[1][i], t->chroma_log2_weight_denom, t->explicit_offsets[1][i],
					t->explicit_weights[2][i], t->chroma_log2_weight_denom, t->explicit_offsets[2][i]);
			}
		}
	}
}



/**
 * Updates the reference flags by adaptive memory control or sliding window
 * marking process (8.2.5).
 */
static void parse_dec_ref_pic_marking(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264AccessUnit *au)
{
	static const char * const mmco_names[6] = {
		"  - {mmco: 1, sref: %d} # dereference\n",
		"  - {mmco: 2, lref: %u} # dereference\n",
		"  - {mmco: 3, sref: %d, lref: %u} # convert\n",
		"  - {mmco: 4, lref: %d} # dereference on and above\n",
		"  - {mmco: 5} # dereference all\n",
		"  - {mmco: 6, lref: %u} # convert current\n"};
	
	// ignoring no_output_of_prior_pics_flag permits tricks to improve latency
	int view_id = au->view_id;
	int currPic = au->currPic[view_id];
	uint64_t side = dec->base_views ^ -view_id;
	if (dec->IdrPicFlag) {
		int no_output_of_prior_pics_flag = get_u1(&dec->gb);
		int long_term_flag = get_u1(&dec->gb);
		au->next_short_term_frames = (au->next_short_term_frames & ~side) | (uint64_t)(long_term_flag ^ 1) << currPic;
		au->next_long_term_frames = (au->next_long_term_frames & ~side) | (uint64_t)long_term_flag << currPic;
		au->next_LongTermFrameIdx[currPic] = 0;
		log_dec(dec, "  no_output_of_prior_pics_flag: %d\n"
			"  long_term_reference_flag: %d\n",
			no_output_of_prior_pics_flag, long_term_flag);
		return;
	}
	
	// 8.2.5.4 - Adaptive memory control marking process.
	uint64_t short_term_frames = au->next_short_term_frames & side;
	uint64_t long_term_frames = au->next_long_term_frames & side;
	int long_term_frame = 0;
	if (get_u1(&dec->gb)) {
		for (int i = 0;; i++) {
			int memory_management_control_operation = get_ue16(&dec->gb, 6);
			if (i == 0)
				log_dec(dec, "  memory_management_control_operations:%s\n", memory_management_control_operation ? "" : " []");
			if (memory_management_control_operation == 0 || i == 32)
				break;
			int target = currPic, FrameNum = 0, long_term_frame_idx = 0;
			if (10 & 1 << memory_management_control_operation) { // 1 or 3
				// target and dereference a given short-term or non-existing frame
				FrameNum = au->local_FrameNum - 1 - get_ue32(&dec->gb, (1 << sps->log2_max_frame_num) - 1);
				for (uint64_t r = short_term_frames; r; r &= r - 1) {
					int j = __builtin_ctzll(r);
					if ((j == au->local_mmco5Pic ? 0 : dec->FrameNums[j]) == FrameNum) {
						target = j;
						short_term_frames ^= 1ull << j;
						long_term_frames &= ~(1ull << j);
					}
				}
			}
			if (92 & 1 << memory_management_control_operation) { // 2 or 3 or 4 or 6
				long_term_frame_idx = get_ue16(&dec->gb, maxs(sps->max_num_ref_frames - (memory_management_control_operation != 4), 0));
				int up = (memory_management_control_operation == 4) ? INT_MAX : long_term_frame_idx;
				// dereference one or many long-term frames
				for (uint64_t r = long_term_frames & ~short_term_frames; r; r &= r - 1) {
					int j = __builtin_ctzll(r);
					if (au->next_LongTermFrameIdx[j] >= long_term_frame_idx && au->next_LongTermFrameIdx[j] <= up)
						long_term_frames ^= 1ull << j;
				}
				if (72 & 1 << memory_management_control_operation) { // 3 or 6
					au->next_LongTermFrameIdx[target] = long_term_frame_idx;
					if (memory_management_control_operation == 6)
						long_term_frame = 1;
					else if (target != currPic)
						long_term_frames |= 1ull << target;
				}
			}
			if (memory_management_control_operation == 5) { // dereference all frames
				short_term_frames = long_term_frames = 0;
				au->next_LongTermFrameIdx[currPic] = 0;
				au->is_mmco5_frame = 1; // will reset FrameNum and POC after decoding
			}
			log_dec(dec, mmco_names[memory_management_control_operation - 1],
				10 & 1 << memory_management_control_operation ? FrameNum : long_term_frame_idx, long_term_frame_idx);
		}
	}
	
	// 8.2.5.3 - Sliding window marking process and fallback on non-conforming streams
	short_term_frames |= (uint64_t)(long_term_frame ^ 1) << currPic;
	long_term_frames |= (uint64_t)long_term_frame << currPic;
	if (__builtin_popcountll(short_term_frames | long_term_frames) > maxs(sps->max_num_ref_frames, 1)) {
		// discard oldest short-term/non-existing, or curr if short-term (may have same FrameNum as other), or lowest LongTermFrameIdx including curr
		int unref = currPic, lowest = INT_MAX;
		for (uint64_t r = short_term_frames & ~(1ull << currPic); r != 0; r &= r - 1) {
			int i = __builtin_ctzll(r);
			int FrameNum = i == au->local_mmco5Pic ? 0 : dec->FrameNums[i];
			if (lowest > FrameNum)
				lowest = FrameNum, unref = i;
		}
		if (long_term_frame && lowest == INT_MAX) {
			for (uint64_t r = long_term_frames; r != 0; r &= r - 1) {
				int i = __builtin_ctzll(r);
				if (lowest > au->next_LongTermFrameIdx[i])
					lowest = au->next_LongTermFrameIdx[unref = i];
			}
		}
		short_term_frames &= ~(1ull << unref);
		long_term_frames &= ~(1ull << unref);
	}
	au->next_short_term_frames = (au->next_short_term_frames & ~side) | short_term_frames;
	au->next_long_term_frames = (au->next_long_term_frames & ~side) | long_term_frames;
}



/**
 * This fonction copies the last set of fields to finish initializing the task.
 */
static void initialize_task(Edge264Decoder *dec, Edge264SeqParameterSet *sps, Edge264Task *t, int currPic)
{
	// frame-level fields
	t->ChromaArrayType = sps->ChromaArrayType;
	t->pic_width_in_mbs = sps->pic_width_in_mbs;
	t->pic_height_in_mbs = sps->pic_height_in_mbs;
	t->view_id = dec->au.view_id;
	t->frame_flip_bit = dec->frame_flip_bits >> currPic & 1;
	t->stride[0] = dec->format.stride_luma;
	t->stride[1] = t->stride[2] = dec->format.stride_chroma;
	t->FrameId = dec->FrameIds[currPic];
	t->plane_size_Y = dec->plane_size_Y;
	t->plane_size_C = dec->plane_size_C;
	t->mb_buffer = (Edge264Macroblock *)dec->mb_buffers[currPic];
	memcpy(t->samples_buffers, dec->samples_buffers, sizeof(t->samples_buffers));
	t->max_sample = (1 << sps->fmt.bit_depth) - 1;

	// slice-level fields
	memcpy(&t->gb, &dec->gb, sizeof(dec->gb)); // GCC-14 may crash on struct assignment
	t->direct_8x8_inference_flag = sps->direct_8x8_inference_flag;
	if (t->pps.pic_scaling_matrix_present_flag) {
		u8x16 fb4x4_intra = sps->seq_scaling_matrix_present_flag ? sps->weightScale4x4_v[0] : Default_4x4_Intra;
		u8x16 fb4x4_inter = sps->seq_scaling_matrix_present_flag ? sps->weightScale4x4_v[3] : Default_4x4_Inter;
		t->pps.weightScale4x4_v[0] = ifelse_mask(t->pps.weightScale4x4_v[0] == 0, fb4x4_intra, t->pps.weightScale4x4_v[0]);
		t->pps.weightScale4x4_v[1] = ifelse_mask(t->pps.weightScale4x4_v[1] == 0, fb4x4_intra, t->pps.weightScale4x4_v[1]);
		t->pps.weightScale4x4_v[2] = ifelse_mask(t->pps.weightScale4x4_v[2] == 0, fb4x4_intra, t->pps.weightScale4x4_v[2]);
		t->pps.weightScale4x4_v[3] = ifelse_mask(t->pps.weightScale4x4_v[3] == 0, fb4x4_inter, t->pps.weightScale4x4_v[3]);
		t->pps.weightScale4x4_v[4] = ifelse_mask(t->pps.weightScale4x4_v[4] == 0, fb4x4_inter, t->pps.weightScale4x4_v[4]);
		t->pps.weightScale4x4_v[5] = ifelse_mask(t->pps.weightScale4x4_v[5] == 0, fb4x4_inter, t->pps.weightScale4x4_v[5]);
		for (unsigned i = 0; i < 24; i++) {
			u8x16 fb8x8 = sps->seq_scaling_matrix_present_flag ? sps->weightScale8x8_v[i & 7] : (i & 4 ? Default_8x8_Inter : Default_8x8_Intra)[i & 3];
			t->pps.weightScale8x8_v[i] = ifelse_mask(t->pps.weightScale8x8_v[i] == 0, fb8x8, t->pps.weightScale8x8_v[i]);
		}
	} else {
		memcpy(t->pps.weightScale4x4_v, sps->weightScale4x4_v, 96);
		memcpy(t->pps.weightScale8x8_v, sps->weightScale8x8_v, 384);
	}
	t->prev_long_term_frames = dec->prev_long_term_frames & ~dec->prev_short_term_frames; // mask of only long-term frames
	if (t->slice_type == 1) { // B slices
		t->mbCol_buffer = (Edge264Macroblock *)dec->mb_buffers[t->RefPicList[1][0]];
		uint64_t side = dec->base_views ^ -(~dec->base_views >> currPic & 1);
		t->col_short_term = (side & ~t->prev_long_term_frames) >> t->RefPicList[1][0] & 1;
		if (t->pps.weighted_bipred_idc == 2 || !t->direct_spatial_mv_pred_flag) {
			int64_t PicOrderCnt = minll(dec->FieldOrderCnt[currPic][0], dec->FieldOrderCnt[currPic][1]);
			// FIXME init only what is actually needed
			for (int i = 0; i < 64; i++) // spec limits differences to 16 bits (8.2.1)
				t->diff_poc[i] = PicOrderCnt - minll(dec->FieldOrderCnt[i][0], dec->FieldOrderCnt[i][1]);
		}
	}
}



/**
 * This function matches slice_header() in 7.3.3, computing the header effects
 * into a local struct, committing it once the header is valid, then filling
 * a task for a worker to decode the slide data.
 */
int ADD_VARIANT(edge264_parse_slice_layer_without_partitioning)(Edge264Decoder *dec)
{
	static const char * const slice_type_names[5] = {"P", "B", "I", "SP", "SI"};
	static const char * const disable_deblocking_filter_idc_names[3] = {"enabled", "disabled", "sliced"};
	int ret;
	
	if (dec->nal_unit_type != 20)
		dec->IdrPicFlag = dec->nal_unit_type == 5;
	Edge264AccessUnit au;
	memcpy(&au, &dec->au, sizeof(au));
	au.view_id = dec->nal_unit_type == 20;
	au.is_curr_ref[au.view_id] = dec->nal_ref_idc != 0;
	au.local_mmco5Pic = -1;
	au.local_missing_refs = 0;
	au.idr_pic_id = -1;
	au.pic_order_cnt_lsb = au.delta_pic_order_cnt_bottom = au.delta_pic_order_cnt0 = au.delta_pic_order_cnt1 = 0;
	au.local_gap_pics = au.local_gap_unrefs = 0;
	Edge264SeqParameterSet *sps = &dec->sps[au.view_id];
	
	// after a discard, wait for the interrupted tasks then set the same flip bit in all macroblocks of incomplete frames, as expected when their slots are reused
	if (dec->reset_tasks) {
		while (dec->busy_tasks)
			pthread_cond_wait(&dec->task_complete, &dec->lock);
		dec->reset_tasks = 0;
		int mbs = (dec->sps[0].pic_width_in_mbs + 1) * dec->sps[0].pic_height_in_mbs - 1;
		for (int i = 0; i < 64; i++) {
			if (dec->mb_buffers[i] != NULL && __atomic_load_n(&dec->next_deblock_addr[i], __ATOMIC_RELAXED) != INT_MAX) {
				for (int j = 0; j < mbs; j++)
					dec->mb_buffers[i][j].recovery_bits = dec->frame_flip_bits >> i & 1;
				dec->next_deblock_addr[i] = INT_MAX;
			}
		}
	}
	
	// find and reserve an empty task to fill
	while (dec->busy_tasks == UINT32_MAX)
		pthread_cond_wait(&dec->task_complete, &dec->lock);
	Edge264Task *t = dec->tasks + __builtin_ctz(~dec->busy_tasks);
	t->RefPicList_v[0] = t->RefPicList_v[1] = t->RefPicList_v[2] = t->RefPicList_v[3] =
		(i8x16){-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
	
	// first important fields and checks before decoding the slice header
	t->first_mb_in_slice = get_ue32(&dec->gb, sps->pic_width_in_mbs * sps->pic_height_in_mbs - 1);
	int slice_type = get_ue16(&dec->gb, 9);
	t->slice_type = (dec->nal_unit_type == 5 || sps->max_num_ref_frames == 0) ? 2 : slice_type % 5; // enforce condition in 7.4.3
	au.pic_parameter_set_id = get_ue16(&dec->gb, dec->max_pps_id);
	log_dec(dec, "  first_mb_in_slice: %u\n"
		"  slice_type: %u # %s%s\n"
		"  pic_parameter_set_id: %u\n",
		t->first_mb_in_slice,
		slice_type, slice_type_names[slice_type % 5], unsup_if(t->slice_type > 2),
		au.pic_parameter_set_id);
	if ((dec->gb.oob && (dec->nal_text = "out-of-bounds value")) ||
		(!sps->log2_max_frame_num && (dec->nal_text = au.view_id ? "missing subset SPS" : "missing SPS")) ||
		(!dec->PPS[au.pic_parameter_set_id].num_ref_idx_active[0] && (dec->nal_text = "missing PPS")))
		return print_header(dec, EDGE264_BADSTREAM); // exit now if SPS/PPS wasn't initialized or starting mb is wrong
	if (t->slice_type > 2) {
		dec->nal_text = "SP/SI slice";
		return print_header(dec, EDGE264_NOTSUP); // exit now if the rest of the slice can't be correctly parsed
	}
	t->pps = dec->PPS[au.pic_parameter_set_id];
	
	// keep frame_num on stack until we can compute FrameNum
	int frame_num = get_uv(&dec->gb, sps->log2_max_frame_num);
	frame_num = dec->IdrPicFlag ? 0 : frame_num; // enforce condition in 7.4.3
	
	// As long as PAFF/MBAFF are unsupported, this code won't execute (but is still kept).
	t->field_pic_flag = 0;
	t->bottom_field_flag = 0;
	if (!sps->frame_mbs_only_flag) {
		t->field_pic_flag = get_u1(&dec->gb);
		log_dec(dec, "  field_pic_flag: %u\n", t->field_pic_flag);
		if (t->field_pic_flag) {
			t->bottom_field_flag = get_u1(&dec->gb);
			log_dec(dec, "  bottom_field_flag: %u\n",
				t->bottom_field_flag);
		}
	}
	t->MbaffFrameFlag = sps->mb_adaptive_frame_field_flag & ~t->field_pic_flag;
	
	// idr_pic_id is used to detect new frames in streams of IDRs
	if (dec->IdrPicFlag) {
		au.idr_pic_id = get_ue32(&dec->gb, 65535);
		log_dec(dec, "  idr_pic_id: %u\n", au.idr_pic_id);
	}
	
	// parse the raw POC fields first, since they also detect new access units
	if (sps->pic_order_cnt_type == 0) {
		au.pic_order_cnt_lsb = get_uv(&dec->gb, sps->log2_max_pic_order_cnt_lsb);
		if (t->pps.bottom_field_pic_order_in_frame_present_flag && !t->field_pic_flag)
			au.delta_pic_order_cnt_bottom = get_se32(&dec->gb, (-1u << 31) + 1, (1u << 31) - 1);
	} else if (sps->pic_order_cnt_type == 1 && !sps->delta_pic_order_always_zero_flag) {
		au.delta_pic_order_cnt0 = get_se32(&dec->gb, (-1u << 31) + 1, (1u << 31) - 1);
		if (t->pps.bottom_field_pic_order_in_frame_present_flag && !t->field_pic_flag)
			au.delta_pic_order_cnt1 = get_se32(&dec->gb, (-1u << 31) + 1, (1u << 31) - 1);
	}
	
	// detect the start of a new access unit (7.4.1.2.4 and G.7.4.1.2.4)
	int FrameNumMask = (1 << sps->log2_max_frame_num) - 1;
	int pic = dec->au.currPic[au.view_id];
	int PrevRefFrameNum = dec->PrevRefFrameNum[au.view_id];
	int prevPicOrderCnt = dec->prevPicOrderCnt[au.view_id];
	if (pic >= 0 && (au.view_id != dec->au.view_id || frame_num != (dec->FrameNums[pic] & FrameNumMask) ||
		au.pic_parameter_set_id != dec->au.pic_parameter_set_id ||
		au.is_curr_ref[au.view_id] != dec->au.is_curr_ref[au.view_id] ||
		au.idr_pic_id != dec->au.idr_pic_id ||
		au.pic_order_cnt_lsb != dec->au.pic_order_cnt_lsb ||
		au.delta_pic_order_cnt_bottom != dec->au.delta_pic_order_cnt_bottom ||
		au.delta_pic_order_cnt0 != dec->au.delta_pic_order_cnt0 ||
		au.delta_pic_order_cnt1 != dec->au.delta_pic_order_cnt1)) {
		if (dec->au.is_curr_ref[au.view_id]) {
			PrevRefFrameNum = dec->FrameNums[pic];
			prevPicOrderCnt = dec->FieldOrderCnt[pic][0];
		}
		if (dec->au.is_mmco5_frame) {
			if ((dec->au.next_short_term_frames | dec->au.next_long_term_frames) & 1ull << pic)
				PrevRefFrameNum = 0;
			prevPicOrderCnt = (unsigned)dec->FieldOrderCnt[pic][0] - mins(dec->FieldOrderCnt[pic][0], dec->FieldOrderCnt[pic][1]);
		}
		pic = -1;
	} else if (pic < 0 && dec->au.currPic[au.view_id ^ 1] >= 0 && dec->au.is_curr_ref[au.view_id ^ 1]) {
		prevPicOrderCnt = dec->FieldOrderCnt[dec->au.currPic[au.view_id ^ 1]][0]; // equal in both views (G.8.1)
	}
	
	au.local_FrameNum = dec->IdrPicFlag ? 0 : PrevRefFrameNum + 1 + ((frame_num - PrevRefFrameNum - 1) & FrameNumMask);
	int gap = pic < 0 && !dec->IdrPicFlag ? au.local_FrameNum - PrevRefFrameNum - 1 : 0;
	log_dec(dec, "  frame_num: {bits: %u, absolute: %u}\n",
		sps->log2_max_frame_num, au.local_FrameNum);
	compute_poc(dec, sps, t, &au, prevPicOrderCnt);
	
	// find a new picture slot now (or 2 for MVC), so we can compute next ref flags at parse time
	uint64_t side = dec->base_views ^ -au.view_id;
	if (pic < 0 && dec->au.currPic[au.view_id] < 0 && dec->au.currPic[au.view_id ^ 1] >= 0 &&
		au.local_TopFieldOrderCnt == dec->FieldOrderCnt[dec->au.currPic[au.view_id ^ 1]][0]) {
		pic = au.spare_frame;
		au.spare_frame = -1;
	} else if (pic < 0) {
		// a frame starts only with one free slot per view, so that ending it never fails
		int slots[2] = {-1, -1};
		for (int v = 0; v < 2; v++) {
			uint64_t avail = ~unavail_frames(dec) & (dec->base_views ^ -v);
			if (avail == 0)
				return EDGE264_FULL; // exit here if we must wait for get_frame to consume and return a frame slot
			if (avail & dec->min_frame_slots) // allocate more buffers only if these are all in use
				avail &= dec->min_frame_slots;
			while ((avail & ~r_frames(dec)) == 0)
				pthread_cond_wait(&dec->task_complete, &dec->lock);
			slots[v] = __builtin_ctzll(avail & ~r_frames(dec));
			if (dec->base_views == UINT64_MAX)
				break;
		}
		pic = slots[au.view_id];
		au.spare_frame = slots[au.view_id ^ 1];
	}
	au.currPic[au.view_id] = pic;
	
	// infer end of access unit
	if (dec->au.currPic[au.view_id] >= 0 ? pic != dec->au.currPic[au.view_id] : dec->au.currPic[au.view_id ^ 1] >= 0 && au.local_TopFieldOrderCnt != dec->FieldOrderCnt[dec->au.currPic[au.view_id ^ 1]][0]) {
		if (dec->au.is_mmco5_frame) { // keeps only the references of its own frame (both sides cover all slots)
			au.local_TopFieldOrderCnt += 1ll << 32;
			au.local_BottomFieldOrderCnt += 1ll << 32;
			au.local_mmco5Pic = dec->au.currPic[au.view_id];
			uint64_t keep = (dec->au.currPic[0] >= 0 ? 1ull << dec->au.currPic[0] : 0) | (dec->au.currPic[1] >= 0 ? 1ull << dec->au.currPic[1] : 0);
			au.next_short_term_frames &= keep;
			au.next_long_term_frames &= keep;
		}
		au.currPic[au.view_id ^ 1] = -1;
		au.is_idr_frame = au.is_mmco5_frame = 0;
		au.inter_view_ref = 1;
	} else {
		// each slice has the initial references state of the previous frame
		au.next_short_term_frames = (au.next_short_term_frames & ~side) | (dec->prev_short_term_frames & side);
		au.next_long_term_frames = (au.next_long_term_frames & ~side) | (dec->prev_long_term_frames & side);
		for (uint64_t r = dec->prev_long_term_frames & side; r; r &= r - 1) {
			int i = __builtin_ctzll(r);
			au.next_LongTermFrameIdx[i] = dec->prev_LongTermFrameIdx[i];
		}
	}
	if (dec->IdrPicFlag > au.is_idr_frame) { // the first IDR of a frame starts a new GOP
		au.local_TopFieldOrderCnt += 1ll << 32;
		au.local_BottomFieldOrderCnt += 1ll << 32;
	}
	au.is_idr_frame |= dec->IdrPicFlag;
	if (!au.view_id)
		au.inter_view_ref &= dec->inter_view_flag;
	
	// on a frame_num gap, reserve non-existing frames
	int not_enough_slots = __builtin_expect(gap > 0, 0) && reserve_gap_frames(dec, sps, &au, gap);
	
	// P/B slices
	int no_refs = 0;
	if (t->slice_type < 2) {
		if (t->slice_type == 1) {
			t->direct_spatial_mv_pred_flag = get_u1(&dec->gb);
			log_dec(dec, "  direct_spatial_mv_pred_flag: %u\n",
				t->direct_spatial_mv_pred_flag);
		}
		int lim = 16 << t->field_pic_flag; // MVC limit is not enforced since MVC detection is too cumbersome
		if (get_u1(&dec->gb)) { // num_ref_idx_active_override_flag
			t->pps.num_ref_idx_active[0] = get_ue16(&dec->gb, lim - 1) + 1;
			if (t->slice_type)
				t->pps.num_ref_idx_active[1] = get_ue16(&dec->gb, lim - 1) + 1;
			log_dec(dec, "  num_ref_idx_active: {override_flag: 1");
		} else {
			t->pps.num_ref_idx_active[0] = mins(t->pps.num_ref_idx_active[0], lim);
			t->pps.num_ref_idx_active[1] = mins(t->pps.num_ref_idx_active[1], lim);
			log_dec(dec, "  num_ref_idx_active: {override_flag: 0");
		}
		log_dec(dec, t->slice_type ? ", l0: %u, l1: %u}\n" : ", l0: %u}\n",
			t->pps.num_ref_idx_active[0], t->pps.num_ref_idx_active[1]);
		
		no_refs = !parse_ref_pic_list_modification(dec, sps, t, &au);
		parse_pred_weight_table(dec, sps, t);
	}
	
	if (dec->nal_ref_idc)
		parse_dec_ref_pic_marking(dec, sps, &au);
	
	t->cabac_init_idc = 0;
	if (t->pps.entropy_coding_mode_flag && t->slice_type != 2) {
		t->cabac_init_idc = 1 + get_ue16(&dec->gb, 2);
		log_dec(dec, "  cabac_init_idc: %u\n", t->cabac_init_idc - 1);
	}
	t->QP[0] = t->pps.QPprime_Y + get_se16(&dec->gb, -t->pps.QPprime_Y, 51 - t->pps.QPprime_Y); // FIXME QpBdOffset
	log_dec(dec, "  slice_qp_delta: %d\n", t->QP[0] - t->pps.QPprime_Y);
	
	if (t->pps.deblocking_filter_control_present_flag) {
		t->disable_deblocking_filter_idc = get_ue16(&dec->gb, 2);
		log_dec(dec, "  disable_deblocking_filter_idc: %u # %s\n",
			t->disable_deblocking_filter_idc, disable_deblocking_filter_idc_names[t->disable_deblocking_filter_idc]);
		if (t->disable_deblocking_filter_idc != 1) {
			t->FilterOffsetA = get_se16(&dec->gb, -6, 6) * 2;
			t->FilterOffsetB = get_se16(&dec->gb, -6, 6) * 2;
			log_dec(dec, "  slice_alpha_c0_offset: %d\n"
				"  slice_beta_offset: %d\n", t->FilterOffsetA, t->FilterOffsetB);
		}
	} else {
		t->disable_deblocking_filter_idc = 0;
		t->FilterOffsetA = 0;
		t->FilterOffsetB = 0;
	}
	
	// last checks before committing
	if (dec->gb.oob) {
		dec->nal_text = "out-of-bounds value";
		return print_header(dec, EDGE264_BADSTREAM);
	}
	if (not_enough_slots) { // drop references now, then wait for get_frame to consume and return frame slots
		if (dec->au.currPic[au.view_id] >= 0 ? pic != dec->au.currPic[au.view_id] : au.currPic[au.view_id ^ 1] != dec->au.currPic[au.view_id ^ 1])
			end_access_unit(dec);
		dec->prev_short_term_frames &= ~au.local_gap_unrefs;
		dec->prev_long_term_frames &= ~au.local_gap_unrefs;
		dec->au.next_short_term_frames &= ~au.local_gap_unrefs;
		dec->au.next_long_term_frames &= ~au.local_gap_unrefs;
		return EDGE264_FULL;
	}
	uint64_t new_pics = (1ull << pic | au.local_gap_pics | (uint64_t)(au.spare_frame >= 0) << (au.spare_frame & 63)) & ~unavail_frames(dec);
	for (uint64_t o = new_pics; o; o &= o - 1) {
		if ((ret = alloc_frame(dec, __builtin_ctzll(o))))
			return print_header(dec, ret);
	}
	if (no_refs) { // predict from a gray frame, in a free slot only used by this slice
		uint64_t avail = side & ~unavail_frames(dec) & ~new_pics;
		if (avail == 0)
			return EDGE264_FULL;
		int gray = __builtin_ctzll(avail);
		while (r_frames(dec) & 1ull << gray)
			pthread_cond_wait(&dec->task_complete, &dec->lock);
		if ((ret = alloc_frame(dec, gray)))
			return print_header(dec, ret);
		memset(dec->samples_buffers[gray], 128, dec->plane_size_Y + dec->plane_size_C);
		int mbs = (sps->pic_width_in_mbs + 1) * sps->pic_height_in_mbs - 1;
		for (int j = 0; j < mbs; j++)
			dec->mb_buffers[gray][j] = unavail_mb;
		dec->frame_flip_bits &= ~(1ull << gray);
		dec->next_deblock_addr[gray] = INT_MAX;
		dec->FieldOrderCnt[gray][0] = au.local_TopFieldOrderCnt;
		dec->FieldOrderCnt[gray][1] = au.local_BottomFieldOrderCnt;
		t->RefPicList_v[0] = t->RefPicList_v[1] = t->RefPicList_v[2] = t->RefPicList_v[3] = set8(gray);
		au.local_missing_refs = 1;
	}
	if (dec->set.n_threads > 1 && dec->set.nal_cb == NULL && (dec->set.flags & EDGE264_SET_NONALCOPY) == 0) {
		size_t size = dec->gb.end - dec->nal_buf;
		if (size > t->nal_capacity) {
			aligned_free(t->nal_copy);
			t->nal_capacity = 0;
			t->nal_copy = aligned_alloc(16, size + 15 & -16);
			if (t->nal_copy == NULL)
				return print_header(dec, EDGE264_NOMEM);
			t->nal_capacity = size + 15 & -16; // fine since 1st frame is usually heaviest
		}
		memcpy(t->nal_copy, dec->nal_buf, size);
		dec->gb.end = t->nal_copy + size; // passed on to the task
	}
	
	// commit the slice updates to the decoder state
	if (dec->au.currPic[au.view_id] >= 0 ? pic != dec->au.currPic[au.view_id] : au.currPic[au.view_id ^ 1] != dec->au.currPic[au.view_id ^ 1])
		end_access_unit(dec);
	if (gap > 0)
		insert_gap_frames(dec, sps, &au);
	
	// the first IDR or mmco5 of a frame bumps all prior frames (C.4.4), and an IDR in any view starts a new GOP
	if (au.is_idr_frame > dec->au.is_idr_frame || au.is_mmco5_frame > dec->au.is_mmco5_frame)
		bump_prior_frames(dec);
	dec->poc_msb += au.is_idr_frame > dec->au.is_idr_frame;
	
	// insert the new picture into the DPB, starting a new frame if none is open
	if (pic != dec->au.currPic[au.view_id]) { // also after end_access_unit reset currPic
		uint64_t bit = 1ull << pic;
		dec->FieldOrderCnt[pic][0] = au.local_TopFieldOrderCnt;
		dec->FieldOrderCnt[pic][1] = au.local_BottomFieldOrderCnt;
		if (dec->frame_top_poc == INT64_MIN) {
			dec->frame_top_poc = dec->FieldOrderCnt[pic][0];
			dec->frame_bottom_poc = dec->FieldOrderCnt[pic][1];
			dec->is_avail_signaled = 0;
		}
		dec->FrameNums[pic] = au.local_FrameNum;
		dec->erroneous_frames &= ~bit;
		dec->missing_ref_frames &= ~bit;
		for (int i = 0; i < 3; i++)
			dec->slice_type_frames[i] &= ~bit;
		dec->frame_flip_bits ^= bit;
		int other = dec->au.currPic[au.view_id ^ 1];
		dec->frame_refs[pic] = other >= 0 ? dec->frame_refs[other] : dec->frame_ref;
		dec->FrameIds[pic] = ++dec->prevFrameId;
		dec->remaining_mbs[pic] = sps->pic_width_in_mbs * sps->pic_height_in_mbs;
		dec->next_deblock_addr[pic] = 0;
		log_dec(dec, "  FrameId: %u\n", dec->FrameIds[pic]);
		dec->to_get_frames |= bit;
	}
	dec->slice_type_frames[t->slice_type] |= 1ull << pic;
	memcpy(&dec->au, &au, sizeof(au));
	dec->inter_view_flag = 1;
	
	// bump even on not-first-slices, since they may have different ref frames
	bump_extra_frames(dec, au.view_id, 0);
	log_dpb(dec);
	
	// conceal the other view if it is incomplete without tasks left, since it ends here
	// FIXME poor solution, MVC concealment needs refactoring
	int other_pic = dec->au.currPic[au.view_id ^ 1];
	if (other_pic >= 0 && __atomic_load_n(&dec->next_deblock_addr[other_pic], __ATOMIC_RELAXED) != INT_MAX && (w_frames(dec) & 1ull << other_pic) == 0)
		recover_frame(dec, other_pic);
	
	uint64_t dependencies = refs_to_mask(t);
	uint64_t non_existing = dependencies & dec->prev_short_term_frames & dec->prev_long_term_frames;
	if (au.local_missing_refs || (non_existing && !sps->gaps_in_frame_num_value_allowed_flag))
		dec->missing_ref_frames |= 1ull << pic;
	
	// a slice has nothing left to decode in a complete frame, still return 0 since this depends on the progress of workers
	if (__atomic_load_n(&dec->next_deblock_addr[pic], __ATOMIC_RELAXED) == INT_MAX) {
		if (dec->set.nal_cb != NULL)
			dec->set.nal_cb(dec->set.nal_ctx, dec->gb.nal_ref, EDGE264_BADSTREAM);
		dec->gb.end = NULL;
		return print_header(dec, 0);
	}
	
	// prepare the task and signal it
	initialize_task(dec, sps, t, pic);
	dec->gb.end = NULL; // task takes charge of calling nal_cb
	int task_id = t - dec->tasks;
	dec->busy_tasks |= 1u << task_id;
	dec->pending_tasks |= 1u << task_id;
	dec->task_dependencies[task_id] = dependencies;
	dec->taskPics[task_id] = pic;
	print_header(dec, 0);
	if (dec->set.n_threads > 1) {
		pthread_cond_signal(&dec->task_ready);
	} else {
		if (dec->set.flags & EDGE264_SET_LOGMBS)
			dec->set.log_cb(dec->set.log_ctx, t->pps.entropy_coding_mode_flag ? "  macroblocks_cabac:\n" : "  macroblocks_cavlc:\n");
		dec->worker_loop(dec);
	}
	return 0;
}



int ADD_VARIANT(edge264_parse_nal_unit_header_extension)(Edge264Decoder *dec) {
	unsigned u = get_uv(&dec->gb, 24);
	log_dec(dec, "  svc_extension_flag: %u%s\n", u >> 23, unsup_if(u >> 23));
	int ret = 0;
	if (dec->gb.oob) {
		ret = EDGE264_BADSTREAM, dec->nal_text = "out-of-bounds value";
	} else if (u >> 23) {
		ret = EDGE264_NOTSUP, dec->nal_text = "SVC";
	} else {
		dec->IdrPicFlag = u >> 22 & 1 ^ 1;
		log_dec(dec, "  non_idr_flag: %u\n"
			"  priority_id: %d\n"
			"  view_id: %d\n"
			"  temporal_id: %d\n"
			"  anchor_pic_flag: %u\n"
			"  inter_view_flag: %u\n",
			u >> 22 & 1,
			u >> 16 & 0x3f,
			u >> 6 & 0x3ff,
			u >> 3 & 7,
			u >> 2 & 1,
			u >> 1 & 1);
		if (dec->nal_unit_type == 20)
			return ADD_VARIANT(edge264_parse_slice_layer_without_partitioning)(dec);
		dec->inter_view_flag = u >> 1 & 1;
	}
	return print_header(dec, ret);
}



/**
 * Parses the scaling lists into w4x4 and w8x8 (7.3.2.1 and Table 7-2).
 *
 * Fall-back rules for indices 0, 3, 6 and 7 are applied by keeping the
 * existing list, so they must be initialised with Default scaling lists at
 * the very first call.
 */
static void parse_scaling_lists(Edge264Decoder *dec, u8x16 *w4x4, u8x16 *w8x8, int transform_8x8_mode_flag, int chroma_format_idc)
{
	i8x16 fb4x4 = *w4x4; // fall-back
	i8x16 d4x4 = Default_4x4_Intra; // for useDefaultScalingMatrixFlag
	for (int i = 0; i < 6; i++, w4x4++) {
		log_dec(dec, "  - [");
		if (i == 3) {
			fb4x4 = *w4x4;
			d4x4 = Default_4x4_Inter;
		}
		if (!get_u1(&dec->gb)) { // scaling_list_present_flag
			*w4x4 = fb4x4;
		} else {
			unsigned nextScale = (8 + get_se16(&dec->gb, -128, 127)) & 255;
			log_dec(dec, "%u", nextScale);
			if (nextScale == 0) {
				*w4x4 = fb4x4 = d4x4;
			} else {
				for (unsigned j = 0, lastScale;;) {
					((uint8_t *)w4x4)[((int8_t *)scan_4x4)[j]] = nextScale ?: lastScale;
					if (++j >= 16)
						break;
					if (nextScale != 0) {
						lastScale = nextScale;
						nextScale = (nextScale + get_se16(&dec->gb, -128, 127)) & 255;
						log_dec(dec, ",%u", nextScale);
					}
				}
				fb4x4 = *w4x4;
			}
		}
		log_dec(dec, "]\n");
	}
	
	// For 8x8 scaling lists, we really have no better choice than pointers.
	if (!transform_8x8_mode_flag)
		return;
	for (int i = 0; i < (chroma_format_idc == 3 ? 6 : 2); i++, w8x8 += 4) {
		log_dec(dec, "  - [");
		if (!get_u1(&dec->gb)) {
			if (i >= 2) {
				w8x8[0] = w8x8[-8];
				w8x8[1] = w8x8[-7];
				w8x8[2] = w8x8[-6];
				w8x8[3] = w8x8[-5];
			}
		} else {
			unsigned nextScale = (8 + get_se16(&dec->gb, -128, 127)) & 255;
			log_dec(dec, "%u", nextScale);
			if (nextScale == 0) {
				const u8x16 *d8x8 = (i % 2 == 0) ? Default_8x8_Intra : Default_8x8_Inter;
				w8x8[0] = d8x8[0];
				w8x8[1] = d8x8[1];
				w8x8[2] = d8x8[2];
				w8x8[3] = d8x8[3];
			} else {
				for (unsigned j = 0, lastScale = 0;;) {
					((uint8_t *)w8x8)[((int8_t *)scan_8x8_cabac)[j]] = nextScale ?: lastScale;
					if (++j >= 64)
						break;
					if (nextScale != 0) {
						lastScale = nextScale;
						nextScale = (nextScale + get_se16(&dec->gb, -128, 127)) & 255;
						log_dec(dec, ",%u", nextScale);
					}
				}
			}
		}
		log_dec(dec, "]\n");
	}
}



/**
 * Parses the PPS into a zeroed struct, then saves it in dec->PPS if fully
 * valid, growing to the next power of 2 above pic_parameter_set_id if needed.
 */
int ADD_VARIANT(edge264_parse_pic_parameter_set)(Edge264Decoder *dec)
{
	static const char * const weighted_pred_names[4] = {"average", "explicit", "implicit", "reserved"};
	
	// temp storage, committed if entire NAL is correct
	Edge264PicParameterSet pps = {
		.transform_8x8_mode_flag = 0,
		.weightScale4x4_v = {},
		.weightScale8x8_v = {},
	};
	int ret = 0;
	
	int pic_parameter_set_id = get_ue16(&dec->gb, 255);
	int seq_parameter_set_id = get_ue16(&dec->gb, 31);
	pps.entropy_coding_mode_flag = get_u1(&dec->gb);
	pps.bottom_field_pic_order_in_frame_present_flag = get_u1(&dec->gb);
	int num_slice_groups = get_ue16(&dec->gb, 7) + 1;
	log_dec(dec, "  pic_parameter_set_id: %u\n"
		"  seq_parameter_set_id: %u\n"
		"  entropy_coding_mode_flag: %u # %s\n"
		"  bottom_field_pic_order_in_frame_present_flag: %u\n"
		"  num_slice_groups: %u%s\n",
		pic_parameter_set_id,
		seq_parameter_set_id,
		pps.entropy_coding_mode_flag, pps.entropy_coding_mode_flag ? "CABAC" : "CAVLC",
		pps.bottom_field_pic_order_in_frame_present_flag,
		num_slice_groups, unsup_if(num_slice_groups > 1));
	if (num_slice_groups > 1) {
		ret = EDGE264_NOTSUP, dec->nal_text = "slice groups (FMO)";
		if (dec->gb.oob)
			ret = EDGE264_BADSTREAM, dec->nal_text = "out-of-bounds value";
		return print_header(dec, ret); // exit now since the rest of the PPS can't be correctly parsed
	}
	
	// (num_ref_idx_active[0] != 0) is used as indicator that the PPS is initialised.
	pps.num_ref_idx_active[0] = get_ue16(&dec->gb, 31) + 1;
	pps.num_ref_idx_active[1] = get_ue16(&dec->gb, 31) + 1;
	pps.weighted_pred_flag = get_u1(&dec->gb);
	pps.weighted_bipred_idc = get_uv(&dec->gb, 2);
	dec->gb.oob |= pps.weighted_bipred_idc == 3;
	pps.QPprime_Y = get_se16(&dec->gb, -26, 25) + 26; // FIXME QpBdOffset
	int pic_init_qs = get_se16(&dec->gb, -26, 25) + 26;
	pps.second_chroma_qp_index_offset = pps.chroma_qp_index_offset = get_se16(&dec->gb, -12, 12);
	pps.deblocking_filter_control_present_flag = get_u1(&dec->gb);
	pps.constrained_intra_pred_flag = get_u1(&dec->gb);
	int redundant_pic_cnt_present_flag = get_u1(&dec->gb);
	if (redundant_pic_cnt_present_flag)
		ret = EDGE264_NOTSUP, dec->nal_text = "redundant pictures";
	log_dec(dec, "  num_ref_idx_default_active: {l0: %u, l1: %u}\n"
		"  weighted_pred_flag: %u # %s\n"
		"  weighted_bipred_idc: %u # %s\n"
		"  pic_init_qp: %u\n"
		"  pic_init_qs: %u\n"
		"  chroma_qp_index_offset: %d\n"
		"  deblocking_filter_control_present_flag: %u\n"
		"  constrained_intra_pred_flag: %u\n"
		"  redundant_pic_cnt_present_flag: %u%s\n",
		pps.num_ref_idx_active[0], pps.num_ref_idx_active[1],
		pps.weighted_pred_flag, weighted_pred_names[pps.weighted_pred_flag],
		pps.weighted_bipred_idc, weighted_pred_names[pps.weighted_bipred_idc],
		pps.QPprime_Y,
		pic_init_qs,
		pps.chroma_qp_index_offset,
		pps.deblocking_filter_control_present_flag,
		pps.constrained_intra_pred_flag,
		redundant_pic_cnt_present_flag, unsup_if(redundant_pic_cnt_present_flag));
	
	if (dec->gb.msb_cache != (size_t)1 << (SIZE_BIT - 1)) {
		pps.transform_8x8_mode_flag = get_u1(&dec->gb);
		log_dec(dec, "  transform_8x8_mode_flag: %u\n",
			pps.transform_8x8_mode_flag);
		pps.pic_scaling_matrix_present_flag = get_u1(&dec->gb);
		if (pps.pic_scaling_matrix_present_flag) {
			if (!dec->sps[0].log2_max_frame_num) // fail if we need an SPS
				ret = EDGE264_BADSTREAM, dec->nal_text = "missing SPS";
			log_dec(dec, "  pic_scaling_matrix:\n");
			parse_scaling_lists(dec, pps.weightScale4x4_v, pps.weightScale8x8_v, pps.transform_8x8_mode_flag, dec->sps[0].fmt.chroma_format_idc);
		}
		pps.second_chroma_qp_index_offset = get_se16(&dec->gb, -12, 12);
		log_dec(dec, "  second_chroma_qp_index_offset: %d\n",
			pps.second_chroma_qp_index_offset);
	}
	
	// decoding errors have more precedence over unsupported features (in case errors enabled them)
	if ((dec->gb.oob && (dec->nal_text = "out-of-bounds value")) ||
		((unsigned)(bytes_to_end(&dec->gb) + 2) > 2 && (dec->nal_text = "wrong NAL size")))
		ret = EDGE264_BADSTREAM;
	if (ret == 0 && pic_parameter_set_id > dec->max_pps_id) {
		int count = 2 << (31 - __builtin_clz(pic_parameter_set_id));
		Edge264PicParameterSet *PPS = aligned_alloc(16, count * sizeof(*PPS));
		if (PPS == NULL) {
			ret = EDGE264_NOMEM;
		} else {
			memcpy(PPS, dec->PPS, (dec->max_pps_id + 1) * sizeof(*PPS));
			memset(PPS + dec->max_pps_id + 1, 0, (count - 1 - dec->max_pps_id) * sizeof(*PPS));
			aligned_free(dec->PPS);
			dec->PPS = PPS;
			dec->max_pps_id = count - 1;
		}
	}
	if (ret == 0)
		dec->PPS[pic_parameter_set_id] = pps;
	return print_header(dec, ret);
}



/**
 * For the sake of implementation simplicity, the responsibility for timing
 * management is left to demuxing libraries, hence any HRD data is ignored.
 */
static void parse_hrd_parameters(Edge264Decoder *dec, Edge264SeqParameterSet *sps, uint8_t *cpb_cnt, const char *indent) {
	*cpb_cnt = get_ue16(&dec->gb, 31) + 1;
	int bit_rate_scale = get_uv(&dec->gb, 4);
	int cpb_size_scale = get_uv(&dec->gb, 4);
	log_dec(dec, "%sbit_rate_scale: %u\n"
		"%scpb_size_scale: %u\n"
		"%scpbs:\n",
		indent, bit_rate_scale,
		indent, cpb_size_scale,
		indent);
	for (int i = 0; i < *cpb_cnt; i++) {
		unsigned long long bit_rate_value = get_ue32(&dec->gb, 4294967294) + 1;
		unsigned long long cpb_size_value = get_ue32(&dec->gb, 4294967294) + 1;
		int cbr_flag = get_u1(&dec->gb);
		log_dec(dec, "%s- {BitRate: %llu, CpbSize: %llu, cbr_flag: %u}\n",
			indent, bit_rate_value << (6 + bit_rate_scale), cpb_size_value << (4 + cpb_size_scale), cbr_flag);
	}
	unsigned delays = get_uv(&dec->gb, 20);
	sps->initial_cpb_removal_delay_length = (delays >> 15) + 1;
	sps->cpb_removal_delay_length = ((delays >> 10) & 0x1f) + 1;
	sps->dpb_output_delay_length = ((delays >> 5) & 0x1f) + 1;
	sps->time_offset_length = delays & 0x1f;
	log_dec(dec, "%sinitial_cpb_removal_delay_length: %u\n"
		"%scpb_removal_delay_length: %u\n"
		"%sdpb_output_delay_length: %u\n"
		"%stime_offset_length: %u\n",
		indent, sps->initial_cpb_removal_delay_length,
		indent, sps->cpb_removal_delay_length,
		indent, sps->dpb_output_delay_length,
		indent, sps->time_offset_length);
}



/**
 * To avoid cluttering the memory layout with unused data, VUI parameters are
 * mostly ignored until explicitly asked in the future.
 */
static void parse_vui_parameters(Edge264Decoder *dec, Edge264SeqParameterSet *sps, int BitDepth_C)
{
	static const unsigned ratio2sar[32] = {0, 0x00010001, 0x000c000b,
		0x000a000b, 0x0010000b, 0x00280021, 0x0018000b, 0x0014000b, 0x0020000b,
		0x00500021, 0x0012000b, 0x000f000b, 0x00400021, 0x00a00063, 0x00040003,
		0x00030002, 0x00020001};
	static const char * const video_format_names[8] = {"Component", "PAL",
		"NTSC", "SECAM", "MAC", "Unspecified", [6 ... 7] = "Reserved"};
	static const char * const colour_primaries_names[] = {
		[0 ... 23] = "Reserved",
		[1] = "ITU-R BT.709-5",
		[2] = "Unspecified",
		[4] = "ITU-R BT.470-6 System M",
		[5] = "ITU-R BT.470-6 System B, G",
		[6 ... 7] = "ITU-R BT.601-6 525",
		[8] = "Generic film",
		[9] = "ITU-R BT.2020-2",
		[10] = "CIE 1931 XYZ",
		[11] = "Society of Motion Picture and Television Engineers RP 431-2",
		[12] = "Society of Motion Picture and Television Engineers EG 432-1",
		[22] = "EBU Tech. 3213-E",
	};
	static const char * const transfer_characteristics_names[] = {
		[0 ... 19] = "Reserved",
		[1] = "ITU-R BT.709-5",
		[2] = "Unspecified",
		[4] = "ITU-R BT.470-6 System M",
		[5] = "ITU-R BT.470-6 System B, G",
		[6] = "ITU-R BT.601-6 525 or 625",
		[7] = "Society of Motion Picture and Television Engineers 240M",
		[8] = "Linear transfer characteristics",
		[9] = "Logarithmic transfer characteristic (100:1 range)",
		[10] = "Logarithmic transfer characteristic (100 * Sqrt( 10 ) : 1 range)",
		[11] = "IEC 61966-2-4",
		[12] = "ITU-R BT.1361-0",
		[13] = "IEC 61966-2-1 sRGB or sYCC",
		[14] = "ITU-R BT.2020-2 (10 bit system)",
		[15] = "ITU-R BT.2020-2 (12 bit system)",
		[16] = "Society of Motion Picture and Television Engineers ST 2084 (PQ)",
		[17] = "Society of Motion Picture and Television Engineers ST 428-1",
		[18] = "ARIB STD-B67 (HLG)",
	};
	static const char * const matrix_coefficients_names[] = {
		[0 ... 18] = "Reserved",
		[0] = "GBR",
		[1] = "Kr = 0.2126; Kb = 0.0722",
		[2] = "Unspecified",
		[4] = "Kr = 0.30; Kb = 0.11",
		[5 ... 6] = "Kr = 0.299; Kb = 0.114",
		[7] = "Kr = 0.212; Kb = 0.087",
		[8] = "YCgCo",
		[9] = "Kr = 0.2627; Kb = 0.0593 (non-constant luminance)",
		[10] = "Kr = 0.2627; Kb = 0.0593 (constant luminance)",
		[11] = "Y'D'zD'x",
		[12] = "Chromaticity-derived (non-constant luminance)",
		[13] = "Chromaticity-derived (constant luminance)",
		[14] = "ICtCp",
		[15] = "IPT-C2",
		[16] = "YCgCo-Re",
		[17] = "YCgCo-Ro",
	};
	
	if (get_u1(&dec->gb)) {
		int aspect_ratio_idc = get_uv(&dec->gb, 8);
		unsigned sar = (aspect_ratio_idc == 255) ? get_uv(&dec->gb, 32) : ratio2sar[mins(aspect_ratio_idc, 31)];
		log_dec(dec, "    aspect_ratio_idc: %u\n",
			aspect_ratio_idc);
		if (sar || aspect_ratio_idc == 255)
			log_dec(dec, "    sar_width: %u%s\n"
				"    sar_height: %u%s\n",
				sar >> 16, aspect_ratio_idc < 255 ? " # inferred" : "",
				sar & 0xffff, aspect_ratio_idc < 255 ? " # inferred" : "");
	}
	if (get_u1(&dec->gb)) {
		int overscan_appropriate_flag = get_u1(&dec->gb);
		log_dec(dec, "    overscan_appropriate_flag: %u\n",
			overscan_appropriate_flag);
	}
	if (get_u1(&dec->gb)) {
		int video_format = get_uv(&dec->gb, 3);
		int video_full_range_flag = get_u1(&dec->gb);
		log_dec(dec, "    video_format: %u # %s\n"
			"    video_full_range_flag: %u\n",
			video_format, video_format_names[video_format],
			video_full_range_flag);
		if (get_u1(&dec->gb)) {
			unsigned desc = get_uv(&dec->gb, 24);
			int colour_primaries = desc >> 16;
			int transfer_characteristics = (desc >> 8) & 0xff;
			int matrix_coefficients = desc & 0xff;
			log_dec(dec, "    colour_primaries: %u # %s\n"
				"    transfer_characteristics: %u # %s\n"
				"    matrix_coefficients: %u # %s\n",
				colour_primaries, colour_primaries_names[mins(colour_primaries, 23)],
				transfer_characteristics, transfer_characteristics_names[mins(transfer_characteristics, 19)],
				matrix_coefficients, matrix_coefficients_names[mins(matrix_coefficients, 18)]);
		}
	}
	if (get_u1(&dec->gb)) {
		int chroma_sample_loc_type_top_field = get_ue16(&dec->gb, 5);
		int chroma_sample_loc_type_bottom_field = get_ue16(&dec->gb, 5);
		log_dec(dec, "    chroma_sample_loc_type: {top_field: %u, bottom_field: %u}\n",
			chroma_sample_loc_type_top_field, chroma_sample_loc_type_bottom_field);
	}
	if (get_u1(&dec->gb)) {
		sps->num_units_in_tick = get_uv(&dec->gb, 32);
		sps->time_scale = get_uv(&dec->gb, 32);
		int fixed_frame_rate_flag = get_u1(&dec->gb);
		log_dec(dec, "    num_units_in_tick: %u\n"
			"    time_scale: %u\n"
			"    fixed_frame_rate_flag: %u\n",
			sps->num_units_in_tick,
			sps->time_scale,
			fixed_frame_rate_flag);
	}
	int nal_hrd_parameters_present_flag = get_u1(&dec->gb);
	if (nal_hrd_parameters_present_flag) {
		log_dec(dec, "    nal_hrd_parameters:\n");
		parse_hrd_parameters(dec, sps, &sps->nal_hrd_cpb_cnt, "      ");
	}
	int vcl_hrd_parameters_present_flag = get_u1(&dec->gb);
	if (vcl_hrd_parameters_present_flag) {
		log_dec(dec, "    vcl_hrd_parameters:\n");
		parse_hrd_parameters(dec, sps, &sps->vcl_hrd_cpb_cnt, "      ");
	}
	if (nal_hrd_parameters_present_flag | vcl_hrd_parameters_present_flag) {
		int low_delay_hrd_flag = get_u1(&dec->gb);
		log_dec(dec, "    low_delay_hrd_flag: %u\n",
			low_delay_hrd_flag);
	}
	sps->pic_struct_present_flag = get_u1(&dec->gb);
	log_dec(dec, "    pic_struct_present_flag: %u\n",
		sps->pic_struct_present_flag);
	if (get_u1(&dec->gb)) {
		int motion_vectors_over_pic_boundaries_flag = get_u1(&dec->gb);
		log_dec(dec, "    motion_vectors_over_pic_boundaries_flag: %u\n",
			motion_vectors_over_pic_boundaries_flag);
		int RawMbBits = 256 * sps->fmt.bit_depth + (64 << sps->fmt.chroma_format_idc & ~64) * BitDepth_C;
		int max_bytes_per_pic_denom = get_ue16(&dec->gb, 16);
		if (max_bytes_per_pic_denom)
			log_dec(dec, "    MaxBytesPerPic: %u\n", (sps->pic_width_in_mbs * sps->pic_height_in_mbs * RawMbBits) / (8 * max_bytes_per_pic_denom));
		int max_bits_per_mb_denom = get_ue16(&dec->gb, 16);
		if (max_bits_per_mb_denom)
			log_dec(dec, "    MaxBitsPerMb: %u\n", (128 + RawMbBits) / max_bits_per_mb_denom);
		int log2_max_mv_length_horizontal = get_ue16(&dec->gb, 16);
		int log2_max_mv_length_vertical = get_ue16(&dec->gb, 16);
		// we don't enforce MaxDpbFrames here since violating the level is harmless
		int max_num_reorder_frames = get_ue16(&dec->gb, 16);
		int max_dec_frame_buffering = get_ue16(&dec->gb, 16);
		sps->max_dec_frame_buffering = maxs(maxs(max_dec_frame_buffering, 1), sps->max_num_ref_frames);
		sps->max_num_reorder_frames = mins(max_num_reorder_frames, sps->max_dec_frame_buffering);
		log_dec(dec, "    log2_max_mv_length_horizontal: %u\n"
			"    log2_max_mv_length_vertical: %u\n"
			"    max_num_reorder_frames: %u\n"
			"    max_dec_frame_buffering: %u\n",
			log2_max_mv_length_horizontal,
			log2_max_mv_length_vertical,
			max_num_reorder_frames,
			max_dec_frame_buffering);
	} else {
		log_dec(dec, "    max_num_reorder_frames: %u # inferred\n"
			"    max_dec_frame_buffering: %u # inferred\n",
			sps->max_num_reorder_frames,
			sps->max_dec_frame_buffering);
	}
}



/**
 * Parses the MVC VUI parameters extension, only advancing the stream pointer
 * for error detection, and ignoring it until requested in the future.
 */
static void parse_mvc_vui_parameters_extension(Edge264Decoder *dec, Edge264SeqParameterSet *sps)
{
	log_dec(dec, "  mvc_vui_parameters:\n");
	for (int i = get_ue16(&dec->gb, 1023); i-- >= 0;) {
		int temporal_id = get_uv(&dec->gb, 3);
		log_dec(dec, "  - temporal_id: %u\n"
			"    view_id: [", temporal_id);
		for (int j = get_ue16(&dec->gb, 1023); j >= 0; j--) {
			int view_id = get_ue16(&dec->gb, 1023);
			log_dec(dec, j ? "%u," : "%u]\n", view_id);
		}
		if (get_u1(&dec->gb)) {
			unsigned num_units_in_tick = get_uv(&dec->gb, 32);
			unsigned time_scale = get_uv(&dec->gb, 32);
			int fixed_frame_rate_flag = get_u1(&dec->gb);
			log_dec(dec, "    num_units_in_tick: %u\n"
				"    time_scale: %u\n"
				"    fixed_frame_rate_flag: %u\n",
				num_units_in_tick, time_scale, fixed_frame_rate_flag);
		}
		int vui_mvc_nal_hrd_parameters_present_flag = get_u1(&dec->gb);
		if (vui_mvc_nal_hrd_parameters_present_flag) {
			log_dec(dec, "    nal_hrd_parameters:\n");
			parse_hrd_parameters(dec, sps, &sps->nal_hrd_cpb_cnt, "      ");
		}
		int vui_mvc_vcl_hrd_parameters_present_flag = get_u1(&dec->gb);
		if (vui_mvc_vcl_hrd_parameters_present_flag) {
			log_dec(dec, "    vcl_hrd_parameters:\n");
			parse_hrd_parameters(dec, sps, &sps->vcl_hrd_cpb_cnt, "      ");
		}
		if (vui_mvc_nal_hrd_parameters_present_flag | vui_mvc_vcl_hrd_parameters_present_flag) {
			int low_delay_hrd_flag = get_u1(&dec->gb);
			log_dec(dec, "    low_delay_hrd_flag: %u\n", low_delay_hrd_flag);
		}
		int pic_struct_present_flag = get_u1(&dec->gb);
		log_dec(dec, "    pic_struct_present_flag: %u\n", pic_struct_present_flag);
	}
}



/**
 * Parses (and mostly ignores) the SPS extension for MVC.
 */
static int parse_seq_parameter_set_mvc_extension(Edge264Decoder *dec, int profile_idc)
{
	// returning unsupported asap is more efficient than keeping tedious code afterwards
	int num_views = get_ue16(&dec->gb, 1023) + 1;
	for (int i = 0; i < num_views; i++) {
		int view_id = get_ue16(&dec->gb, 1023);
		log_dec(dec, i ? ",%u" : "  view_id: [%u", view_id);
	}
	log_dec(dec, "]%s\n", unsup_if(num_views != 2));
	if (num_views != 2) {
		dec->nal_text = "MVC with other than two views";
		return EDGE264_NOTSUP;
	}
	
	// inter-view refs are ignored since we always add them anyway
	for (int i = 0; i < 4; i++) { // anchor l0/l1 then non-anchor l0/l1
		log_dec(dec, i == 0 ? "  anchor_ref: {l0: [" : i == 2 ? "  non_anchor_ref: {l0: [" : ", l1: [");
		if (get_ue16(&dec->gb, 1)) { // num_anchor_refs_lX or num_non_anchor_refs_lX
			int ref_view_id = get_ue16(&dec->gb, 1023);
			log_dec(dec, "%u", ref_view_id);
		}
		log_dec(dec, i % 2 ? "]}\n" : "]");
	}
	log_dec(dec, "  level_values_signalled:\n");
	
	// level values and operation points are similarly ignored
	for (int i = get_ue16(&dec->gb, 63); i >= 0; i--) {
		int level_idc = get_uv(&dec->gb, 8);
		log_dec(dec, "  - level_idc: %u # %.1f\n"
			"    applicable_ops: [", level_idc, (float)level_idc / 10);
		for (int j = get_ue16(&dec->gb, 1023); j >= 0; j--) {
			int applicable_op_temporal_id = get_uv(&dec->gb, 3);
			log_dec(dec, "{temporal_id: %u, target_view_id: [", applicable_op_temporal_id);
			for (int k = get_ue16(&dec->gb, 1023); k >= 0; k--) {
				int applicable_op_target_view_id = get_ue16(&dec->gb, 1023);
				log_dec(dec, k ? "%u," : "%u], num_views: ", applicable_op_target_view_id);
			}
			int applicable_op_num_views = get_ue16(&dec->gb, 1023) + 1;
			log_dec(dec, j ? "%u}," : "%u}]\n", applicable_op_num_views);
		}
	}
	if (profile_idc == 134) { // unsupported until streams actually use it
		dec->nal_text = "MFC";
		return EDGE264_NOTSUP;
	}
	return 0;
}



/**
 * Parses and logs a SPS or SSPS into a structure, checking its values and that
 * a rbsp_trailing_bits pattern follows.
 */
static int parse_seq_parameter_set_data(Edge264Decoder *dec, Edge264SeqParameterSet *sps)
{
	static const char * const profile_idc_names[256] = {
		[0 ... 255] = "Unknown",
		[44] = "CAVLC 4:4:4 Intra",
		[66] = "Baseline",
		[77] = "Main",
		[83] = "Scalable Baseline",
		[86] = "Scalable High",
		[88] = "Extended",
		[100] = "High",
		[110] = "High 10",
		[118] = "Multiview High",
		[122] = "High 4:2:2",
		[128] = "Stereo High",
		[134] = "MFC High",
		[135] = "MFC Depth High",
		[138] = "Multiview Depth High",
		[139] = "Enhanced Multiview Depth High",
		[244] = "High 4:4:4 Predictive",
	};
	static const char * const chroma_format_idc_names[4] = {"4:0:0", "4:2:0", "4:2:2", "4:4:4"};
	static const int32_t MaxDpbMbs[64] = {
		396, 396, 396, 396, 396, 396, 396, 396, 396, 396, 396, // levels 1 and 1b
		900, // level 1.1
		2376, 2376, 2376, 2376, 2376, 2376, 2376, 2376, 2376, // levels 1.2, 1.3 and 2
		4752, // level 2.1
		8100, 8100, 8100, 8100, 8100, 8100, 8100, 8100, 8100, // levels 2.2 and 3
		18000, // level 3.1
		20480, // level 3.2
		32768, 32768, 32768, 32768, 32768, 32768, 32768, 32768, 32768, // levels 4 and 4.1
		34816, // level 4.2
		110400, 110400, 110400, 110400, 110400, 110400, 110400, 110400, // level 5
		184320, 184320, // levels 5.1 and 5.2
		696320, 696320, 696320, 696320, 696320, 696320, 696320, 696320, 696320, 696320, // levels 6, 6.1 and 6.2
		INT_MAX // no limit needed beyond
	};
	static const int32_t MaxFS[64] = {
		99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, // levels 1 and 1b
		396, // level 1.1
		396, 396, 396, 396, 396, 396, 396, 396, 396, // levels 1.2, 1.3 and 2
		792, // level 2.1
		1620, 1620, 1620, 1620, 1620, 1620, 1620, 1620, 1620, // levels 2.2 and 3
		3600, // level 3.1
		5120, // level 3.2
		8192, 8192, 8192, 8192, 8192, 8192, 8192, 8192, 8192, // levels 4 and 4.1
		8704, // level 4.2
		22080, 22080, 22080, 22080, 22080, 22080, 22080, 22080, // level 5
		36864, 36864, // levels 5.1 and 5.2
		139264, 139264, 139264, 139264, 139264, 139264, 139264, 139264, 139264, 139264, // levels 6, 6.1 and 6.2
		139264 // hard limit needed beyond
	};
	
	*sps = (Edge264SeqParameterSet){
		.fmt.chroma_format_idc = 1,
		.fmt.bit_depth = 8,
		.ChromaArrayType = 1,
		.log2_max_pic_order_cnt_lsb = 16,
		.initial_cpb_removal_delay_length = 24,
		.cpb_removal_delay_length = 24,
		.dpb_output_delay_length = 24,
		.time_offset_length = 24,
		.weightScale4x4_v = {[0 ... 5] = {16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16}},
		.weightScale8x8_v = {[0 ... 23] = {16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16}},
	};
	int ret = 0;
	int BitDepth_C = 8;
	
	// Profiles are only useful to initialize max_num_reorder_frames/max_dec_frame_buffering.
	int profile_idc = get_uv(&dec->gb, 8);
	unsigned constraint_set_flags = get_uv(&dec->gb, 8);
	int level_idc = get_uv(&dec->gb, 8);
	int seq_parameter_set_id = get_ue16(&dec->gb, 31); // ignored until useful cases arise
	log_dec(dec, "  profile_idc: %u # %s%s\n"
		"  constraint_set_flags: [%u,%u,%u,%u,%u,%u]\n"
		"  level_idc: %u # %.1f\n"
		"  seq_parameter_set_id: %u\n",
		profile_idc, profile_idc_names[profile_idc], unsup_if(dec->nal_unit_type == 15 && (profile_idc != 118 && profile_idc != 128)),
		constraint_set_flags >> 7, (constraint_set_flags >> 6) & 1, (constraint_set_flags >> 5) & 1, (constraint_set_flags >> 4) & 1, (constraint_set_flags >> 3) & 1, (constraint_set_flags >> 2) & 1,
		level_idc, (float)level_idc / 10,
		seq_parameter_set_id);
	
	if (profile_idc != 66 && profile_idc != 77 && profile_idc != 88) {
		sps->ChromaArrayType = sps->fmt.chroma_format_idc = get_ue16(&dec->gb, 3);
		log_dec(dec, "  chroma_format_idc: %u # %s%s\n",
			sps->fmt.chroma_format_idc, chroma_format_idc_names[sps->fmt.chroma_format_idc], unsup_if(sps->fmt.chroma_format_idc != 1));
		if (sps->fmt.chroma_format_idc != 1) {
			ret = EDGE264_NOTSUP, dec->nal_text = "chroma format other than 4:2:0";
			if (sps->fmt.chroma_format_idc == 3) {
				int separate_colour_plane_flag = get_u1(&dec->gb);
				sps->ChromaArrayType = separate_colour_plane_flag ? 0 : 3;
				log_dec(dec, "  separate_colour_plane_flag: %u\n",
					separate_colour_plane_flag);
			}
		}
		sps->fmt.bit_depth = 8 + get_ue16(&dec->gb, 6);
		if (sps->fmt.bit_depth > 8)
			ret = EDGE264_NOTSUP, dec->nal_text = "bit depth above 8";
		BitDepth_C = 8 + get_ue16(&dec->gb, 6);
		if (BitDepth_C != sps->fmt.bit_depth)
			ret = EDGE264_NOTSUP, dec->nal_text = "different luma and chroma bit depths";
		sps->qpprime_y_zero_transform_bypass_flag = get_u1(&dec->gb);
		if (sps->qpprime_y_zero_transform_bypass_flag)
			ret = EDGE264_NOTSUP, dec->nal_text = "lossless transform bypass";
		log_dec(dec, "  bit_depth: {luma: %u, chroma: %u}%s\n"
			"  qpprime_y_zero_transform_bypass_flag: %u%s\n",
			sps->fmt.bit_depth, BitDepth_C, unsup_if(sps->fmt.bit_depth + BitDepth_C != 16),
			sps->qpprime_y_zero_transform_bypass_flag, unsup_if(sps->qpprime_y_zero_transform_bypass_flag));
		sps->seq_scaling_matrix_present_flag = get_u1(&dec->gb);
		if (sps->seq_scaling_matrix_present_flag) {
			sps->weightScale4x4_v[0] = Default_4x4_Intra;
			sps->weightScale4x4_v[3] = Default_4x4_Inter;
			for (int i = 0; i < 4; i++) {
				sps->weightScale8x8_v[i] = Default_8x8_Intra[i]; // scaling list 6
				sps->weightScale8x8_v[4 + i] = Default_8x8_Inter[i]; // scaling list 7
			}
			log_dec(dec, "  seq_scaling_matrix:\n");
			parse_scaling_lists(dec, sps->weightScale4x4_v, sps->weightScale8x8_v, 1, sps->fmt.chroma_format_idc);
		}
	} else {
		log_dec(dec, "  chroma_format_idc: 1 # 4:2:0 # inferred\n"
			"  bit_depth: {luma: 8, chroma: 8} # inferred\n");
	}
	
	sps->log2_max_frame_num = get_ue16(&dec->gb, 12) + 4;
	sps->pic_order_cnt_type = get_ue16(&dec->gb, 2);
	log_dec(dec, "  log2_max_frame_num: %u\n"
		"  pic_order_cnt_type: %u\n",
		sps->log2_max_frame_num,
		sps->pic_order_cnt_type);
	
	if (sps->pic_order_cnt_type == 0) {
		sps->log2_max_pic_order_cnt_lsb = get_ue16(&dec->gb, 12) + 4;
		log_dec(dec, "  log2_max_pic_order_cnt_lsb: %u\n",
			sps->log2_max_pic_order_cnt_lsb);
	
	// clearly one of the spec's useless bits (and a waste of time to implement)
	} else if (sps->pic_order_cnt_type == 1) {
		sps->delta_pic_order_always_zero_flag = get_u1(&dec->gb);
		sps->offset_for_non_ref_pic = get_se32(&dec->gb, -32768, 32767); // tighter than spec thanks to condition on DiffPicOrderCnt
		sps->offset_for_top_to_bottom_field = get_se32(&dec->gb, -32768, 32767);
		sps->num_ref_frames_in_pic_order_cnt_cycle = get_ue16(&dec->gb, 255);
		log_dec(dec, "  delta_pic_order_always_zero_flag: %u\n"
			"  offset_for_non_ref_pic: %d\n"
			"  offset_for_top_to_bottom_field: %d\n"
			"  offset_for_ref_frame: [",
			sps->delta_pic_order_always_zero_flag,
			sps->offset_for_non_ref_pic,
			sps->offset_for_top_to_bottom_field);
		for (int i = 0, delta = 0; i < sps->num_ref_frames_in_pic_order_cnt_cycle; i++) {
			int offset_for_ref_frame = get_se32(&dec->gb, -65535, 65535);
			log_dec(dec, (i < sps->num_ref_frames_in_pic_order_cnt_cycle - 1) ? "%d," : "%d", offset_for_ref_frame);
			sps->PicOrderCntDeltas[i] = delta += offset_for_ref_frame;
		}
		log_dec(dec, "]\n");
	}
	
	// sizes beyond level 6.2 and widths above 1023 are not supported
	sps->max_num_ref_frames = get_ue16(&dec->gb, 16);
	sps->gaps_in_frame_num_value_allowed_flag = get_u1(&dec->gb);
	sps->pic_width_in_mbs = get_ue16(&dec->gb, 1054) + 1;
	int pic_height_in_map_units = get_ue16(&dec->gb, 1054) + 1;
	sps->frame_mbs_only_flag = get_u1(&dec->gb);
	if (!sps->frame_mbs_only_flag)
		ret = EDGE264_NOTSUP, dec->nal_text = "interlaced coding";
	if (sps->pic_width_in_mbs > 1023)
		ret = EDGE264_NOTSUP, dec->nal_text = "width above 16368";
	int max_height_in_map_units = (139264 / sps->pic_width_in_mbs) << sps->frame_mbs_only_flag >> 1;
	sps->pic_height_in_mbs = mins(pic_height_in_map_units, max_height_in_map_units) << 1 >> sps->frame_mbs_only_flag;
	int PicSizeInMbs = sps->pic_width_in_mbs * sps->pic_height_in_mbs;
	sps->fmt.width = sps->pic_width_in_mbs << 4;
	sps->fmt.height = sps->pic_height_in_mbs << 4;
	sps->fmt.stride_luma = sps->fmt.width << (sps->fmt.bit_depth > 8);
	if ((sps->fmt.stride_luma & 2047) == 0) // add an offset to stride if it is a multiple of 2048
		sps->fmt.stride_luma += 16 << (sps->fmt.bit_depth > 8);
	if (sps->fmt.chroma_format_idc > 0) {
		sps->fmt.stride_chroma = sps->fmt.width << (sps->fmt.chroma_format_idc == 3) << (sps->fmt.bit_depth > 8);
		if ((sps->fmt.stride_chroma & 4095) == 0) // add an offset to stride if it is a multiple of 4096
			sps->fmt.stride_chroma += 8 << (sps->fmt.chroma_format_idc == 3) << (sps->fmt.bit_depth > 8);
	}
	
	if (sps->pic_order_cnt_type == 2 || // output order is the decoding order (8.2.1.3)
		(movemask(set8(profile_idc) == ((u8x16){44, 86, 100, 110, 122, 244})) &&
		(constraint_set_flags & 1 << 4))) {
		sps->max_num_reorder_frames = 0;
		sps->max_dec_frame_buffering = maxs(sps->max_num_ref_frames, 1);
	} else {
		int level = (level_idc == 11 && (constraint_set_flags & 1 << 4) &&
			(profile_idc == 66 || profile_idc == 77 || profile_idc == 88)) ? 9 : mins(level_idc, 63);
		int MaxDpbFrames = mins((unsigned)MaxDpbMbs[level] / PicSizeInMbs, 16);
		// use fallback value if signalled level is wrong
		if (PicSizeInMbs > MaxFS[level] || sps->max_num_ref_frames > MaxDpbFrames)
			MaxDpbFrames = 16;
		sps->max_num_reorder_frames = MaxDpbFrames;
		sps->max_dec_frame_buffering = MaxDpbFrames;
	}
	log_dec(dec, "  max_num_ref_frames: %u\n"
		"  gaps_in_frame_num_value_allowed_flag: %u\n"
		"  pic_width_in_mbs: %u\n"
		"  pic_height_in_map_units: %u\n"
		"  frame_mbs_only_flag: %u%s\n",
		sps->max_num_ref_frames,
		sps->gaps_in_frame_num_value_allowed_flag,
		sps->pic_width_in_mbs,
		pic_height_in_map_units,
		sps->frame_mbs_only_flag, unsup_if(!sps->frame_mbs_only_flag));
	if (sps->frame_mbs_only_flag == 0) {
		sps->mb_adaptive_frame_field_flag = get_u1(&dec->gb);
		log_dec(dec, "  mb_adaptive_frame_field_flag: %u\n",
			sps->mb_adaptive_frame_field_flag);
	}
	sps->direct_8x8_inference_flag = get_u1(&dec->gb);
	log_dec(dec, "  direct_8x8_inference_flag: %u\n",
		sps->direct_8x8_inference_flag);
	
	// frame_cropping_flag
	if (get_u1(&dec->gb)) {
		unsigned shiftX = ((sps->ChromaArrayType == 1) | (sps->ChromaArrayType == 2));
		unsigned shiftY = (sps->ChromaArrayType == 1) + 1 - sps->frame_mbs_only_flag;
		int limX = (sps->fmt.width >> shiftX) - 1;
		int limY = (sps->fmt.height >> shiftY) - 1;
		int left = get_ue16(&dec->gb, limX);
		int right = get_ue16(&dec->gb, limX - left);
		int top = get_ue16(&dec->gb, limY);
		int bottom = get_ue16(&dec->gb, limY - top);
		sps->fmt.width -= (left + right) << shiftX;
		sps->fmt.height -= (top + bottom) << shiftY;
		sps->fmt.crop_offsets[0] = top << shiftY;
		sps->fmt.crop_offsets[1] = right << shiftX;
		sps->fmt.crop_offsets[2] = bottom << shiftY;
		sps->fmt.crop_offsets[3] = left << shiftX;
		log_dec(dec, "  frame_crop_offsets: {left: %u, right: %u, top: %u, bottom: %u}\n",
			left << shiftX, right << shiftX, top << shiftY, bottom << shiftY);
	}
	
	if (get_u1(&dec->gb)) {
		log_dec(dec, "  vui_parameters:\n");
		parse_vui_parameters(dec, sps, BitDepth_C);
	} else {
		log_dec(dec, "  max_num_reorder_frames: %u # inferred\n"
			"  max_dec_frame_buffering: %u # inferred\n",
			sps->max_num_reorder_frames,
			sps->max_dec_frame_buffering);
	}
	
	// additional stuff for subset_seq_parameter_set
	if (dec->nal_unit_type == 15) {
		if ((profile_idc != 118 && profile_idc != 128 && profile_idc != 134 && (dec->nal_text = "subset SPS of a non-MVC profile")) ||
			(get_u1(&dec->gb), parse_seq_parameter_set_mvc_extension(dec, profile_idc))) { // we shouldn't parse any further thus exit now
			ret = EDGE264_NOTSUP;
			if (dec->gb.oob)
				ret = EDGE264_BADSTREAM, dec->nal_text = "out-of-bounds value";
			return ret;
		}
		if (get_u1(&dec->gb))
			parse_mvc_vui_parameters_extension(dec, sps);
		get_u1(&dec->gb);
	}
	
	// compare the lowest level for this frame size and DPB with max_level (per view, as MVC doubles MaxDpbMbs)
	if (ret == 0 && dec->set.max_level > 0) {
		int level = 0;
		while (PicSizeInMbs > MaxFS[level] || PicSizeInMbs * sps->max_dec_frame_buffering > MaxDpbMbs[level])
			level++;
		if (level > dec->set.max_level)
			ret = EDGE264_NOTSUP, dec->nal_text = "frame size or DPB above max_level";
	}
	
	// raise the reordering depth to min_reorder_depth, within the DPB size of max_level
	int min_reorder_depth = dec->set.min_reorder_depth;
	if (dec->set.max_level > 0)
		min_reorder_depth = mins(min_reorder_depth, MaxDpbMbs[mins(dec->set.max_level, 63)] / PicSizeInMbs);
	sps->max_num_reorder_frames = maxs(sps->max_num_reorder_frames, min_reorder_depth);
	sps->max_dec_frame_buffering = maxs(sps->max_dec_frame_buffering, min_reorder_depth);
	
	// check if the SPS can be committed
	if ((dec->gb.oob && (dec->nal_text = "out-of-bounds value")) ||
		((unsigned)(bytes_to_end(&dec->gb) + 2) > 2 && (dec->nal_text = "wrong NAL size")))
		ret = EDGE264_BADSTREAM;
	return ret;
}



/**
 * Parses the SPS into a temporary structure, then saves it if it is correct.
 */
int ADD_VARIANT(edge264_parse_seq_parameter_set)(Edge264Decoder *dec)
{
	Edge264SeqParameterSet sps;
	Edge264GetBits gb;
	memcpy(&gb, &dec->gb, sizeof(gb)); // GCC-14 may crash on struct assignment
	int log_pos = dec->log_pos;
	int ret = parse_seq_parameter_set_data(dec, &sps);
	
	// ffmpeg reports unescaped SPSs, so try reescaping on missing rbsp_trailing_bits
	if (ret == EDGE264_BADSTREAM || dec->gb.msb_cache != (size_t)1 << (SIZE_BIT - 1)) {
		uint8_t escaped[512] __attribute__((aligned(16))); // the spec sets no maximum, but actual SPSs are below 256 bytes
		int size = 0;
		for (const uint8_t *p = dec->nal_buf; p < dec->gb.end && size < sizeof(escaped) - 1; p++) {
			if (p[0] == 3 && p[-1] == 0 && p[-2] == 0)
				escaped[size++] = 3;
			escaped[size++] = *p;
		}
		if (size > dec->gb.end - dec->nal_buf) {
			dec->gb.cpb_off = 2 - size;
			dec->gb.end = escaped + size;
			dec->gb.oob = escaped[0] >> 7;
			dec->gb.msb_cache = (size_t)(escaped[1] << 1 | 1) << (SIZE_BIT - 9);
			refill(&dec->gb, 0);
			dec->nal_text = NULL;
			dec->log_pos = log_pos;
			ret = parse_seq_parameter_set_data(dec, &sps);
			
			// if this does not help, go back to the original NAL
			if (ret == EDGE264_BADSTREAM || dec->gb.msb_cache != (size_t)1 << (SIZE_BIT - 1)) {
				memcpy(&dec->gb, &gb, sizeof(gb));
				dec->nal_text = NULL;
				dec->log_pos = log_pos;
				ret = parse_seq_parameter_set_data(dec, &sps);
			}
		}
	}
	
	// FIXME accumulation of AI fixes, needs reviewing
	if (ret == 0) {
		int view = dec->nal_unit_type != 7;
		int new_format = memcmp(&dec->sps[view].fmt, &sps.fmt, sizeof(sps.fmt)) != 0;
		int cap = view || (dec->base_views != UINT64_MAX && !new_format) ? 8 : 16; // each view must fit in 32 slots with MVC
		sps.max_num_ref_frames = mins(sps.max_num_ref_frames, cap);
		int to_3d = view && dec->base_views == UINT64_MAX;
		// start a new sequence on new format or 3D upgrade from incompatible 2D stream
		int ends_sequence = new_format || sps.max_num_ref_frames < dec->sps[view].max_num_ref_frames ||
			(to_3d && (dec->sps[0].max_num_ref_frames > cap || unavail_frames(dec) >> 32 != 0));
		uint64_t waiting = dec->to_get_frames | dec->output_frames;
		
		// return early if all frames must be taken before changing their format
		if (ends_sequence && (new_format || to_3d) && waiting != 0) {
			end_access_unit(dec);
			dec->output_frames |= dec->to_get_frames;
			return EDGE264_FULL;
		}
		
		// compute the format given to the application, from the limits of both views
		Edge264SeqParameterSet *other = &dec->sps[view ^ 1];
		Edge264Format format = sps.fmt;
		format.flags = cap == 8 ? EDGE264_FMT_MVC : 0;
		format.reorder_depth = sps.max_num_reorder_frames;
		if (format.flags & EDGE264_FMT_MVC && !new_format)
			format.reorder_depth = maxs(format.reorder_depth, other->max_num_reorder_frames);
		int slots = maxs(sps.max_num_ref_frames, 1) + format.reorder_depth + 2;
		int other_slots = 0;
		if (format.flags & EDGE264_FMT_MVC)
			other_slots = (new_format ? 1 : clip3(1, cap, other->max_num_ref_frames)) + format.reorder_depth + 2;
		format.min_frame_buffers = slots + other_slots;
		if (ends_sequence) {
			while (dec->busy_tasks)
				pthread_cond_wait(&dec->task_complete, &dec->lock);
			end_sequence(dec);
		}
		if (new_format) {
			memset(other, 0, sizeof(*other));
			memcpy(other, &sps, offsetof(Edge264SeqParameterSet, qpprime_y_zero_transform_bypass_flag)); // fmt and the fields derived along
			other->max_num_reorder_frames = sps.max_num_reorder_frames;
			other->max_dec_frame_buffering = sps.max_dec_frame_buffering;
			dec->base_views = UINT64_MAX;
			dec->plane_size_Y = format.stride_luma * sps.pic_height_in_mbs * 16;
			dec->plane_size_C = format.stride_chroma * sps.pic_height_in_mbs * (format.chroma_format_idc == 1 ? 8 : 16);
			dec->frame_flip_bits = 0;
			for (int i = 0; i < 64; i++) {
				if (dec->samples_buffers[i] != NULL)
					dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[i], dec->alloc_refs[i]);
				if (dec->mb_buffers[i] != NULL)
					aligned_free(dec->mb_buffers[i] - 1);
				dec->samples_buffers[i] = NULL;
				dec->mb_buffers[i] = NULL;
			}
		}
		if (to_3d || format.min_frame_buffers < dec->format.min_frame_buffers) { // the limit of a view may have decreased
			for (uint64_t o = ~(unavail_frames(dec) | r_frames(dec) | w_frames(dec)); o; o &= o - 1) {
				int i = __builtin_ctzll(o);
				if (dec->samples_buffers[i] != NULL) {
					dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[i], dec->alloc_refs[i]);
					dec->samples_buffers[i] = NULL;
				}
			}
		}
		dec->min_frame_slots = ((1ull << slots) - 1) << view * 32 | ((1ull << other_slots) - 1) << (view ^ 1) * 32;
		format.alloc_size = dec->plane_size_Y + dec->plane_size_C + (format.stride_chroma + 16 & -16); // inter prediction may read (and ignore) a row of Cb and Cr plus 8 bytes after the samples
		if (memcmp(&dec->format, &format, sizeof(format)) != 0) {
			dec->format = format;
			if (dec->set.format_cb != NULL)
				dec->set.format_cb(dec->set.format_ctx, &format);
		}
		if (to_3d && !ends_sequence && dec->au.currPic[0] >= 0) { // open AU with 1 frame already
			if ((ret = alloc_frame(dec, 32)))
				return print_header(dec, ret); // only the format was changed
			dec->au.spare_frame = 32;
		}
		
		// nothing can fail below
		if (view && dec->base_views == UINT64_MAX) {
			dec->base_views = UINT32_MAX; // until a SPS changes the format
			dec->sps[0].max_num_ref_frames = mins(dec->sps[0].max_num_ref_frames, cap);
			dec->PrevRefFrameNum[1] = dec->PrevRefFrameNum[0]; // the non-base view starts from the state of the base view
			dec->prevPicOrderCnt[1] = dec->prevPicOrderCnt[0];
		}
		dec->sps[view] = sps;
		bump_extra_frames(dec, view, 0); // the DPB and reordering limits may have decreased
	}
	return print_header(dec, ret);
}
