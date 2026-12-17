static int parse_buffering_period(Edge264Decoder *dec) {
	get_ue16(&dec->gb, 31);
	if (!dec->sps[0].log2_max_frame_num) // if SPS wasn't initialized
		return EDGE264_BADSTREAM;
	log_dec(dec, "%sdelay_bits: %u\n", dec->sei_indent, dec->sps[0].initial_cpb_removal_delay_length);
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
		log_dec(dec, "%spic_struct: %s (%u)\n"
			"%sclock_timestamps:\n",
			dec->sei_indent, pic_struct_names[pic_struct], pic_struct,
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
			if (dec->sps[0].time_offset_length)
				tOffset = get_uv(&dec->gb, dec->sps[0].time_offset_length);
			log_dec(dec, "%s- scan_type: %s (%u)\n"
				"%s  discontinuity_flag: %u\n"
				"%s  clockTimestamp: \"%02u:%02u:%02u+%u/%u\"\n",
				dec->sei_indent, ct_type_names[u >> 17], u >> 17,
				dec->sei_indent, u >> 9 & 1,
				dec->sei_indent, dec->hH, dec->mM, dec->sS, (u & 0xff) * (dec->sps[0].num_units_in_tick * (1 + (u >> 16 & 1))) + tOffset, dec->sps[0].time_scale);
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
		log_dec(dec, "%sfields:\n", dec->sei_indent);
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



/**
 * The result of the NAL does not depend on its messages, so it is printed
 * first. The result of each message is only logged.
 */
typedef int (*SEI_Parser)(Edge264Decoder *dec);
int ADD_VARIANT(edge264_parse_sei)(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg)
{
	static const char * const sei_type_names[4] = {
		[0] = "Buffering period",
		[1] = "Picture timing",
		[2] = "Pan-scan rectangle",
		[3] = "Unknown",
	};
	static const SEI_Parser parse_sei_message[3] = {
		[0] = parse_buffering_period,
		[1] = parse_pic_timing,
		[2] = parse_pan_scan_rect,
	};
	
	print_header(dec, 0);
	if (dec->set.log_verbosity >= 3)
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
		log_dec(dec, "%s- sei_type: %s (%u)\n", dec->sei_indent + 2,
			sei_type_names[minu(payloadType, 3)], payloadType);
		Edge264GetBits start = dec->gb;
		int ret = payloadType < 3 ? parse_sei_message[payloadType](dec) : EDGE264_NOTSUP;
		if (dec->gb.oob)
			ret = EDGE264_BADSTREAM;
		dec->gb = start;
		while (bytes_to_end(&dec->gb) < 0 && payloadSize-- > 0)
			get_uv(&dec->gb, 8);
		if (bytes_to_end(&dec->gb) >= 0) // payload overrunning rbsp_trailing_bits
			ret = EDGE264_BADSTREAM;
		print_sei(dec, ret);
	}
	return 0;
}
