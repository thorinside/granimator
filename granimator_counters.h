#ifndef GRANIMATOR_COUNTERS_H
#define GRANIMATOR_COUNTERS_H

#include <distingnt/api.h>
#include <stdint.h>

#ifdef GRANIMATOR_TEST_COUNTERS

struct GranimatorTestCounters {
	uint64_t offered;
	uint64_t accepted;
	uint64_t dropped;
	uint64_t stolen;
	uint32_t sounding;
	uint32_t peakSounding;
	uint32_t occupancy;
	uint32_t lastBlockAdmissions;
	uint32_t maxBlockAdmissions;
	uint32_t voiceCap;
	uint32_t transitionReserve;
	// Band analysis & gesture motion snapshot (updated at end of each step())
	float envTotal;
	float envLow;
	float envMid;
	float envHigh;
	uint8_t inputActive;
	uint8_t lowGate;
	uint8_t midGate;
	uint8_t highGate;
	uint32_t inputGateTransitions;
	uint32_t lowGateTransitions;
	uint32_t midGateTransitions;
	uint32_t highGateTransitions;
	float gestureRadius;
	float maxGrainAbsPan;
	float orbitPhase;
	float orbitRateHz;
	float bassPull;
	uint32_t fireworksScatterCount;
	uint32_t fireworksReleaseCount;
	uint32_t blackHoleEscapeCount;
	uint32_t anchorCount;
	uint32_t fadingOutCount;
	uint32_t anchorsStolen;
	uint32_t attacksStolen;
	uint32_t transitionAdmissions;
	uint32_t gestureCrossfades;
};

struct GranimatorTestOfferStress {
	uint32_t enabled;
	uint32_t targetOccupancy;
	uint32_t allowTransitionFill;
	uint32_t burstOffersPerBlock;
	uint32_t burstPeriodBlocks;
	uint32_t burstRemainingBlocks;
	uint32_t grainLengthFrames;
	uint32_t anchorCount;
	float amp;
};

extern "C" {
bool granimator_get_test_counters(const _NT_algorithm* self, GranimatorTestCounters* out);
void granimator_reset_test_counters(_NT_algorithm* self);
void granimator_set_test_offer_stress(_NT_algorithm* self, const GranimatorTestOfferStress* cfg);
}

#endif // GRANIMATOR_TEST_COUNTERS

#endif // GRANIMATOR_COUNTERS_H
