#include <stdint.h>
#include <stddef.h>

/*
 * Mutable host-side backing for NT_globals used exclusively by the desktop
 * host-independent test harness. Matches struct _NT_globals in distingnt/api.h.
 */
struct HarnessNtGlobals {
	uint32_t sampleRate;
	uint32_t maxFramesPerStep;
	float* workBuffer;
	uint32_t workBufferSizeBytes;
	uint32_t streamSizeBytes;
	uint32_t streamBufferSizeBytes;
};

static float g_defaultWorkBuffer[4096];

struct HarnessNtGlobals NT_globals = {
	48000u,
	128u,
	g_defaultWorkBuffer,
	(uint32_t)sizeof(g_defaultWorkBuffer),
	0u,
	0u
};

void harness_set_nt_globals(uint32_t sampleRate, uint32_t maxFramesPerStep, int enableWorkBuffer) {
	NT_globals.sampleRate = sampleRate;
	NT_globals.maxFramesPerStep = maxFramesPerStep;
	if (enableWorkBuffer) {
		NT_globals.workBuffer = g_defaultWorkBuffer;
		NT_globals.workBufferSizeBytes = (uint32_t)sizeof(g_defaultWorkBuffer);
	} else {
		NT_globals.workBuffer = NULL;
		NT_globals.workBufferSizeBytes = 0u;
	}
}
