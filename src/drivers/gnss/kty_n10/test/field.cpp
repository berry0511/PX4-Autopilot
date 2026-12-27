#include "../KtyN10.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	uint8_t packet[15] = {0xac, 0x62, 1, 0x50, 7, 0, 16, 0xd8, 255, 89, 0, 129, 0};
	kty::N10Pvt p{};
	kty::N10Field field{};

	for (unsigned n = 0; n < 3; ++n) {
		packet[6] = n == 1 ? 0 : 16;

		if (n == 2) { memset(packet + 7, 0, 6); }

		packet[13] = packet[14] = 0;

		for (unsigned i = 2; i < 13; ++i) {
			packet[13] += packet[i];
			packet[14] += packet[13];
		}

		for (int bit = -1; bit < 120; ++bit) {
			kty::N10Parser parser;
			parser.beginBatch(1);

			for (int i = 0; i < 15; ++i) {
				const uint8_t mask = bit >= 0 && i == bit / 8 ? 1u << (bit % 8) : 0;
				assert(!parser.push(packet[i] ^ mask, p, &field));
				assert(field.valid == (n == 0 && bit < 0 && i == 14));
			}

			assert(!parser.timedOut(2000001) && parser.timedOut(2000002));

			if (field.valid) {
				assert(fabsf(field.gauss(0) - .12f) < 1.e-6f && field.xyz[1] == 89 && field.xyz[2] == 129);
				kty::N10Freshness gate;
				field.delayed = true;
				assert(!gate.accept(field, 100));
				field.delayed = false;
				assert(gate.accept(field, 100));
				assert(!gate.accept(field, 100) && !gate.accept(field, 99));
				assert(gate.accept(field, 1000100) && gate.accept(field, 1000101));
				++field.xyz[1];
				assert(gate.accept(field, 1000200));
			}
		}
	}

	puts("PASS magnetic framing, checksum, zero vector, polarity, constant vectors, one per read");
}
