#include "edge264_api.c"

// cbmc: --unwind 31 --unwinding-assertions
void harness_edge264_find_start_code(void) {
	uint8_t backing[32] __attribute__((aligned(16)));
	size_t buf_off, end_off;
	__CPROVER_assume(buf_off < sizeof(backing));
	__CPROVER_assume(end_off <= sizeof(backing));
	__CPROVER_assume(buf_off <= end_off);
	const uint8_t *buf = backing + buf_off;
	size_t size = end_off - buf_off;
	int four_byte;
	size_t res = edge264_find_start_code(buf, size, four_byte);
	assert(res <= size);
}
