static int parse_buffering_period(Edge264Decoder *dec) {
	int seq_parameter_set_id = get_ue16(&dec->gb, 31);
	log_dec(dec, "%sseq_parameter_set_id: %u\n", dec->sei_indent, seq_parameter_set_id);
	if (!dec->sps[0].log2_max_frame_num) // if SPS wasn't initialized
		return EDGE264_BADSTREAM;
	log_dec(dec, "%sinitial_cpb_removal_delay_length: %u\n", dec->sei_indent, dec->sps[0].initial_cpb_removal_delay_length);
	if (dec->sps[0].nal_hrd_cpb_cnt)
		log_dec(dec, "%snal_hrd_cpbs:\n", dec->sei_indent);
	for (int i = dec->sps[0].nal_hrd_cpb_cnt; i--; ) {
		int initial_cpb_removal_delay = get_uv(&dec->gb, dec->sps[0].initial_cpb_removal_delay_length);
		int initial_cpb_removal_delay_offset = get_uv(&dec->gb, dec->sps[0].initial_cpb_removal_delay_length);
		log_dec(dec, "%s- initial_cpb_removal_delay: %u\n"
			"%s  initial_cpb_removal_delay_offset: %u\n",
			dec->sei_indent, initial_cpb_removal_delay,
			dec->sei_indent, initial_cpb_removal_delay_offset);
	}
	if (dec->sps[0].vcl_hrd_cpb_cnt)
		log_dec(dec, "%svcl_hrd_cpbs:\n", dec->sei_indent);
	for (int i = dec->sps[0].vcl_hrd_cpb_cnt; i--; ) {
		int initial_cpb_removal_delay = get_uv(&dec->gb, dec->sps[0].initial_cpb_removal_delay_length);
		int initial_cpb_removal_delay_offset = get_uv(&dec->gb, dec->sps[0].initial_cpb_removal_delay_length);
		log_dec(dec, "%s- initial_cpb_removal_delay: %u\n"
			"%s  initial_cpb_removal_delay_offset: %u\n",
			dec->sei_indent, initial_cpb_removal_delay,
			dec->sei_indent, initial_cpb_removal_delay_offset);
	}
	return 0;
}



static int parse_pic_timing(Edge264Decoder *dec) {
	static const char * const pic_struct_names[16] = {
		"progressive frame", "top field", "bottom field", "top then bottom",
		"bottom then top", "top then bottom then top",
		"bottom then top then bottom", "frame doubling", "frame tripling",
		[9 ... 15] = "Unknown"};
	static const char * const ct_type_names[4] = {
		"progressive", "interlaced", [2 ... 3] = "unknown"};
	
	if (dec->sps[0].nal_hrd_cpb_cnt | dec->sps[0].vcl_hrd_cpb_cnt) {
		int cpb_removal_delay = get_uv(&dec->gb, dec->sps[0].cpb_removal_delay_length);
		int dpb_output_delay = get_uv(&dec->gb, dec->sps[0].dpb_output_delay_length);
		log_dec(dec, "%scpb_removal_delay: %u\n"
			"%sdpb_output_delay: %u\n",
			dec->sei_indent, cpb_removal_delay,
			dec->sei_indent, dpb_output_delay);
	}
	if (dec->sps[0].pic_struct_present_flag) {
		int pic_struct = get_uv(&dec->gb, 4);
		int NumClockTS = 0x3be95 >> (pic_struct * 2) & 3;
		log_dec(dec, "%spic_struct: %u # %s\n"
			"%sclock_timestamps:\n",
			dec->sei_indent, pic_struct, pic_struct_names[pic_struct],
			dec->sei_indent);
		while (NumClockTS--) {
			if (!get_u1(&dec->gb)) // clock_timestamp_flag
				continue;
			unsigned u = get_uv(&dec->gb, 19);
			if (u & 1 << 10) {
				unsigned v = get_uv(&dec->gb, 17);
				dec->sS = v >> 11;
				dec->mM = v >> 5 & 0x3f;
				dec->hH = v & 0x1f;
			} else if (get_u1(&dec->gb)) { // seconds_flag
				unsigned w = get_uv(&dec->gb, 7);
				dec->sS = w >> 1;
				if (w & 1) {
					unsigned x = get_uv(&dec->gb, 7);
					dec->mM = x >> 1;
					if (x & 1)
						dec->hH = get_uv(&dec->gb, 5);
				}
			}
			int tOffset = 0;
			int time_offset_length = dec->sps[0].time_offset_length;
			if (time_offset_length)
				tOffset = (int)(get_uv(&dec->gb, time_offset_length) << (WORD_BIT - time_offset_length)) >> (WORD_BIT - time_offset_length);
			log_dec(dec, "%s- ct_type: %u # %s\n"
				"%s  discontinuity_flag: %u\n"
				"%s  clockTimestamp: \"%02u:%02u:%02u%+lld/%u\"\n",
				dec->sei_indent, u >> 17, ct_type_names[u >> 17],
				dec->sei_indent, u >> 9 & 1,
				dec->sei_indent, dec->hH, dec->mM, dec->sS, (long long)(u & 0xff) * dec->sps[0].num_units_in_tick * (1 + (u >> 16 & 1)) + tOffset, dec->sps[0].time_scale);
		}
	}
	return 0;
}



static int parse_pan_scan_rect(Edge264Decoder *dec) {
	int pan_scan_rect_id = get_ue32(&dec->gb, 4294967294);
	int pan_scan_rect_cancel_flag = get_u1(&dec->gb);
	log_dec(dec, "%span_scan_rect_id: %u\n"
		"%span_scan_rect_cancel_flag: %u\n",
		dec->sei_indent, pan_scan_rect_id,
		dec->sei_indent, pan_scan_rect_cancel_flag);
	if (!pan_scan_rect_cancel_flag) {
		log_dec(dec, "%span_scan_rect_offsets:\n", dec->sei_indent);
		for (int i = get_ue16(&dec->gb, 2) + 1; i--; ) {
			int pan_scan_rect_left_offset = get_se32(&dec->gb, -2147483647, 2147483647);
			int pan_scan_rect_right_offset = get_se32(&dec->gb, -2147483647, 2147483647);
			int pan_scan_rect_top_offset = get_se32(&dec->gb, -2147483647, 2147483647);
			int pan_scan_rect_bottom_offset = get_se32(&dec->gb, -2147483647, 2147483647);
			log_dec(dec, "%s- {left: %d, right: %d, top: %d, bottom: %d}\n", dec->sei_indent,
				pan_scan_rect_left_offset, pan_scan_rect_right_offset, pan_scan_rect_top_offset, pan_scan_rect_bottom_offset);
		}
		int pan_scan_rect_repetition_period = get_ue16(&dec->gb, 16384);
		log_dec(dec, "%span_scan_rect_repetition_period: %u\n",
			dec->sei_indent, pan_scan_rect_repetition_period);
	}
	return 0;
}



static int parse_recovery_point(Edge264Decoder *dec) {
	int recovery_frame_cnt = get_ue32(&dec->gb, 65535);
	int exact_match_flag = get_u1(&dec->gb);
	int broken_link_flag = get_u1(&dec->gb);
	int changing_slice_group_idc = get_uv(&dec->gb, 2);
	log_dec(dec, "%srecovery_frame_cnt: %u\n"
		"%sexact_match_flag: %u\n"
		"%sbroken_link_flag: %u\n"
		"%schanging_slice_group_idc: %u\n",
		dec->sei_indent, recovery_frame_cnt,
		dec->sei_indent, exact_match_flag,
		dec->sei_indent, broken_link_flag,
		dec->sei_indent, changing_slice_group_idc);
	return 0;
}



/**
 * The result of the NAL does not depend on its messages, so it is printed
 * first. The result of each message is only logged, along with the bytes of
 * payloads not parsed if they fit in log_buf.
 */
typedef int (*SEI_Parser)(Edge264Decoder *dec);
int ADD_VARIANT(edge264_parse_sei)(Edge264Decoder *dec)
{
	static const char * const sei_type_names[214] = {
		[0 ... 213] = "reserved_sei_message",
		[0] = "buffering_period",
		[1] = "pic_timing",
		[2] = "pan_scan_rect",
		[3] = "filler_payload",
		[4] = "user_data_registered_itu_t_t35",
		[5] = "user_data_unregistered",
		[6] = "recovery_point",
		[7] = "dec_ref_pic_marking_repetition",
		[8] = "spare_pic",
		[9] = "scene_info",
		[10] = "sub_seq_info",
		[11] = "sub_seq_layer_characteristics",
		[12] = "sub_seq_characteristics",
		[13] = "full_frame_freeze",
		[14] = "full_frame_freeze_release",
		[15] = "full_frame_snapshot",
		[16] = "progressive_refinement_segment_start",
		[17] = "progressive_refinement_segment_end",
		[18] = "motion_constrained_slice_group_set",
		[19] = "film_grain_characteristics",
		[20] = "deblocking_filter_display_preference",
		[21] = "stereo_video_info",
		[22] = "post_filter_hint",
		[23] = "tone_mapping_info",
		[24] = "scalability_info",
		[25] = "sub_pic_scalable_layer",
		[26] = "non_required_layer_rep",
		[27] = "priority_layer_info",
		[28] = "layers_not_present",
		[29] = "layer_dependency_change",
		[30] = "scalable_nesting",
		[31] = "base_layer_temporal_hrd",
		[32] = "quality_layer_integrity_check",
		[33] = "redundant_pic_property",
		[34] = "tl0_dep_rep_index",
		[35] = "tl_switching_point",
		[36] = "parallel_decoding_info",
		[37] = "mvc_scalable_nesting",
		[38] = "view_scalability_info",
		[39] = "multiview_scene_info",
		[40] = "multiview_acquisition_info",
		[41] = "non_required_view_component",
		[42] = "view_dependency_change",
		[43] = "operation_points_not_present",
		[44] = "base_view_temporal_hrd",
		[45] = "frame_packing_arrangement",
		[46] = "multiview_view_position",
		[47] = "display_orientation",
		[48] = "mvcd_scalable_nesting",
		[49] = "mvcd_view_scalability_info",
		[50] = "depth_representation_info",
		[51] = "three_dimensional_reference_displays_info",
		[52] = "depth_timing",
		[53] = "depth_sampling_info",
		[54] = "constrained_depth_parameter_set_identifier",
		[56] = "green_metadata",
		[137] = "mastering_display_colour_volume",
		[142] = "colour_remapping_info",
		[144] = "content_light_level_info",
		[147] = "alternative_transfer_characteristics",
		[148] = "ambient_viewing_environment",
		[149] = "content_colour_volume",
		[150] = "equirectangular_projection",
		[151] = "cubemap_projection",
		[154] = "sphere_rotation",
		[155] = "regionwise_packing",
		[156] = "omni_viewport",
		[181] = "alternative_depth_info",
		[200] = "sei_manifest",
		[201] = "sei_prefix_indication",
		[202] = "annotated_regions",
		[205] = "shutter_interval_info",
		[210] = "nn_post_filter_characteristics",
		[211] = "nn_post_filter_activation",
		[212] = "phase_indication",
	};
	static const SEI_Parser parse_sei_message[7] = {
		[0] = parse_buffering_period,
		[1] = parse_pic_timing,
		[2] = parse_pan_scan_rect,
		[6] = parse_recovery_point,
	};
	
	print_header(dec, 0);
	if (dec->set.flags & EDGE264_SET_LOGHEADERS)
		dec->set.log_cb(dec->set.log_ctx, "  sei_messages:\n");
	while (bytes_to_end(&dec->gb) < -1) {
		unsigned byte, payloadType = 0, payloadSize = 0;
		do {
			byte = get_uv(&dec->gb, 8);
			payloadType += byte;
		} while (byte == 255);
		do {
			byte = get_uv(&dec->gb, 8);
			payloadSize += byte;
		} while (byte == 255);
		dec->log_pos = 0;
		log_dec(dec, "%s- seiType: %u # %s\n"
			"%spayloadSize: %u\n",
			dec->sei_indent + 2, payloadType, sei_type_names[minu(payloadType, 213)],
			dec->sei_indent, payloadSize);
		Edge264GetBits start = dec->gb;
		SEI_Parser parser = payloadType < 7 ? parse_sei_message[payloadType] : NULL;
		int ret = parser ? parser(dec) : EDGE264_NOTSUP;
		int log_payload = parser == NULL && payloadSize < (sizeof(dec->log_buf) - dec->log_pos - 64) / 2; // 64 bytes for the text around
		if (log_payload)
			log_dec(dec, "%spayload: \"", dec->sei_indent);
		if (dec->gb.oob)
			ret = EDGE264_BADSTREAM;
		dec->gb = start;
		while (bytes_to_end(&dec->gb) < 0 && payloadSize-- > 0) {
			byte = get_uv(&dec->gb, 8);
			if (log_payload)
				log_dec(dec, "%02x", byte);
		}
		if (log_payload)
			log_dec(dec, "\"\n");
		if (bytes_to_end(&dec->gb) >= 0) // payload overrunning rbsp_trailing_bits
			ret = EDGE264_BADSTREAM;
		print_sei(dec, ret);
	}
	return 0;
}
