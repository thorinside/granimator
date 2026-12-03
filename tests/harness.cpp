/*
 * Host-independent C++ test harness for Granimator.
 * Drives the plug-in exclusively through its public disting NT entry points:
 * pluginEntry, factory, calculateRequirements, construct, parameterChanged, step.
 * Reads only the sanctioned test-only instrumentation counters.
 */

#include <distingnt/api.h>
#include "granimator_counters.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <limits>
#include <new>
#include <pthread.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>
#ifdef __APPLE__
#include <malloc/malloc.h>
#endif

extern "C" void harness_set_nt_globals(uint32_t sampleRate, uint32_t maxFramesPerStep, int enableWorkBuffer);

// --- Real-time step() discipline interposition guard ---
// Active strictly while inside factory->step() (or during the RT guard self-test).
static std::atomic<int> gRtGuardDepth{0};
static std::atomic<uint64_t> gRtStepNewCalls{0};
static std::atomic<uint64_t> gRtStepDeleteCalls{0};
static std::atomic<uint64_t> gRtStepMallocEvents{0};
static std::atomic<uint64_t> gRtStepMutexLocks{0};
static std::atomic<uint64_t> gRtStepIoCalls{0};
static std::atomic<uint64_t> gRtTotalGuardedSteps{0};

#ifdef __APPLE__
typedef void (harness_malloc_logger_t)(uint32_t type, uintptr_t arg1, uintptr_t arg2, uintptr_t arg3, uintptr_t result, uint32_t num_hot_frames_to_skip);
extern "C" harness_malloc_logger_t* malloc_logger;

static void harnessMallocLogger(uint32_t type, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uint32_t) {
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		// MALLOC_LOG_TYPE_ALLOCATE (2) | MALLOC_LOG_TYPE_DEALLOCATE (4)
		if (type & 6u) {
			gRtStepMallocEvents.fetch_add(1u, std::memory_order_relaxed);
		}
	}
}
#endif

void* operator new(std::size_t sz) {
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepNewCalls.fetch_add(1u, std::memory_order_relaxed);
	}
	return std::malloc(sz ? sz : 1u);
}

void* operator new[](std::size_t sz) {
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepNewCalls.fetch_add(1u, std::memory_order_relaxed);
	}
	return std::malloc(sz ? sz : 1u);
}

void operator delete(void* p) noexcept {
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepDeleteCalls.fetch_add(1u, std::memory_order_relaxed);
	}
	std::free(p);
}

void operator delete[](void* p) noexcept {
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepDeleteCalls.fetch_add(1u, std::memory_order_relaxed);
	}
	std::free(p);
}

extern "C" int pthread_mutex_lock(pthread_mutex_t* m) {
	typedef int (*fn_t)(pthread_mutex_t*);
	static fn_t real_fn = reinterpret_cast<fn_t>(dlsym(RTLD_NEXT, "pthread_mutex_lock"));
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepMutexLocks.fetch_add(1u, std::memory_order_relaxed);
	}
	return real_fn(m);
}

extern "C" int pthread_mutex_trylock(pthread_mutex_t* m) {
	typedef int (*fn_t)(pthread_mutex_t*);
	static fn_t real_fn = reinterpret_cast<fn_t>(dlsym(RTLD_NEXT, "pthread_mutex_trylock"));
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepMutexLocks.fetch_add(1u, std::memory_order_relaxed);
	}
	return real_fn(m);
}

extern "C" ssize_t write(int fd, const void* buf, size_t count) {
	typedef ssize_t (*fn_t)(int, const void*, size_t);
	static fn_t real_fn = reinterpret_cast<fn_t>(dlsym(RTLD_NEXT, "write"));
	if (gRtGuardDepth.load(std::memory_order_relaxed) > 0) {
		gRtStepIoCalls.fetch_add(1u, std::memory_order_relaxed);
	}
	return real_fn(fd, buf, count);
}

struct RtStepGuard {
	RtStepGuard() { gRtGuardDepth.fetch_add(1, std::memory_order_relaxed); }
	~RtStepGuard() { gRtGuardDepth.fetch_sub(1, std::memory_order_relaxed); }
};

namespace {

static int gFailures = 0;

#define CHECK(cond, msg)                                                                 \
	do {                                                                                 \
		if (!(cond)) {                                                                   \
			std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));      \
			++gFailures;                                                                 \
		}                                                                                \
	} while (0)

#define CHECK_EQ_INT(actual, expected, label)                                            \
	do {                                                                                 \
		long long _a = static_cast<long long>(actual);                                   \
		long long _e = static_cast<long long>(expected);                                 \
		if (_a != _e) {                                                                  \
			std::fprintf(stderr, "FAIL [%s:%d]: %s (got %lld, expected %lld)\n",         \
				__FILE__, __LINE__, (label), _a, _e);                                    \
			++gFailures;                                                                 \
		}                                                                                \
	} while (0)

#define CHECK_STR_EQ(actual, expected, label)                                            \
	do {                                                                                 \
		const char* _a = (actual);                                                       \
		const char* _e = (expected);                                                     \
		if (!_a || !_e || std::strcmp(_a, _e) != 0) {                                    \
			std::fprintf(stderr, "FAIL [%s:%d]: %s (got '%s', expected '%s')\n",         \
				__FILE__, __LINE__, (label), _a ? _a : "<null>", _e ? _e : "<null>");    \
			++gFailures;                                                                 \
		}                                                                                \
	} while (0)

struct PluginInstance {
	const _NT_factory* factory;
	_NT_algorithmRequirements req;
	std::vector<uint8_t> sram;
	std::vector<uint8_t> dram;
	std::vector<uint8_t> dtc;
	std::vector<uint8_t> itc;
	std::vector<int16_t> values;
	_NT_algorithm* alg;

	PluginInstance() : factory(nullptr), req{}, alg(nullptr) {}

	bool init(const _NT_factory* f) {
		factory = f;
		if (!factory || !factory->calculateRequirements || !factory->construct) {
			return false;
		}
		std::memset(&req, 0, sizeof(req));
		factory->calculateRequirements(req, nullptr);

		sram.assign(req.sram > 0 ? req.sram : 1u, 0xA5u);
		dram.assign(req.dram > 0 ? req.dram : 1u, 0x5Au);
		dtc.assign(req.dtc > 0 ? req.dtc : 1u, 0xCCu);
		itc.assign(req.itc > 0 ? req.itc : 1u, 0u);

		_NT_algorithmMemoryPtrs ptrs{};
		ptrs.sram = req.sram > 0 ? sram.data() : nullptr;
		ptrs.dram = req.dram > 0 ? dram.data() : nullptr;
		ptrs.dtc = req.dtc > 0 ? dtc.data() : nullptr;
		ptrs.itc = req.itc > 0 ? itc.data() : nullptr;

		alg = factory->construct(ptrs, req, nullptr);
		if (!alg || !alg->parameters || !alg->parameterPages) {
			return false;
		}

		values.resize(req.numParameters, 0);
		for (uint32_t i = 0; i < req.numParameters; ++i) {
			values[i] = alg->parameters[i].def;
		}
		alg->v = values.data();
		alg->vIncludingCommon = values.data();

		if (factory->parameterChanged) {
			for (uint32_t i = 0; i < req.numParameters; ++i) {
				factory->parameterChanged(alg, static_cast<int>(i));
			}
		}
		return true;
	}

	void setParam(int index, int16_t value, bool notify = true) {
		if (index < 0 || static_cast<uint32_t>(index) >= values.size()) return;
		values[static_cast<size_t>(index)] = value;
		if (notify && factory && factory->parameterChanged) {
			factory->parameterChanged(alg, index);
		}
	}

	void stepBlock(std::vector<float>& buses, int numFrames) {
		{
			RtStepGuard guard;
			factory->step(alg, buses.data(), numFrames / 4);
		}
		gRtTotalGuardedSteps.fetch_add(1u, std::memory_order_relaxed);
	}
};

static const _NT_factory* getPrimaryFactory() {
	uintptr_t ver = pluginEntry(kNT_selector_version, 0);
	CHECK_EQ_INT(ver, kNT_apiVersionCurrent, "API version matches pinned API v13");
	CHECK_EQ_INT(ver, kNT_apiVersion13, "API version is explicitly kNT_apiVersion13");

	uintptr_t count = pluginEntry(kNT_selector_numFactories, 0);
	CHECK_EQ_INT(count, 1, "numFactories == 1");

	uintptr_t outOfRange = pluginEntry(kNT_selector_factoryInfo, 1);
	CHECK_EQ_INT(outOfRange, 0, "factoryInfo(1) == 0");

	return reinterpret_cast<const _NT_factory*>(pluginEntry(kNT_selector_factoryInfo, 0));
}

static void testFactoryAndMemoryRequirements(const _NT_factory* f) {
	CHECK(f != nullptr, "Primary factory pointer is non-null");
	if (!f) return;

	const uint32_t expectedGuid = NT_MULTICHAR('T', 'h', 'G', '8');
	CHECK_EQ_INT(f->guid, expectedGuid, "Community GUID is ThG8");

	// Verify official API rule: GUID has at least one capital letter.
	bool hasUpper = false;
	for (int i = 0; i < 4; ++i) {
		char ch = static_cast<char>((f->guid >> (8 * i)) & 0xFFu);
		if (ch >= 'A' && ch <= 'Z') hasUpper = true;
	}
	CHECK(hasUpper, "GUID contains at least one uppercase letter");
	CHECK_STR_EQ(f->name, "Granimator", "Factory name");
	CHECK(f->description != nullptr && std::strlen(f->description) > 0, "Factory description present");
	CHECK((f->tags & kNT_tagEffect) != 0, "Factory tagged as effect");
	CHECK(f->calculateRequirements != nullptr, "calculateRequirements present");
	CHECK(f->construct != nullptr, "construct present");
	CHECK(f->parameterChanged != nullptr, "parameterChanged present");
	CHECK(f->step != nullptr, "step present");
	CHECK(f->serialise == nullptr && f->deserialise == nullptr,
		"Preset recall relies on host-stored parameters (no redundant custom serialiser)");

	_NT_algorithmRequirements req{};
	f->calculateRequirements(req, nullptr);
	CHECK_EQ_INT(req.numParameters, 11, "Total parameters == 11 (6 routing + Gesture + 4 controls)");
	CHECK(req.sram > 0 && req.sram <= 2048, "Per-instance SRAM requirement is compact");
	CHECK(req.dtc > 0 && req.dtc <= 8192, "Per-instance DTC requirement is bounded for hot DSP state");
	CHECK_EQ_INT(req.dram, 131072u * 2u * sizeof(float), "Shared stereo history in DRAM is 131072 stereo float frames (1 MiB)");
	CHECK_EQ_INT(req.itc, 0, "Per-instance ITC requirement == 0");

	std::printf("  [Memory] sram=%u B, dtc=%u B, dram=%u B, itc=%u B\n",
		req.sram, req.dtc, req.dram, req.itc);
}

static void testParameterSurfaceAndPages(const _NT_factory* f) {
	PluginInstance inst;
	CHECK(inst.init(f), "Construct instance for parameter inspection");
	if (!inst.alg) return;

	struct ExpectedParam {
		const char* name;
		int16_t min;
		int16_t max;
		int16_t def;
		uint8_t unit;
		uint8_t scaling;
		bool hasEnumStrings;
	};

	const ExpectedParam expected[11] = {
		{ "Input L",       1, kNT_lastBus, 1,   kNT_unitAudioInput,  0,               false },
		{ "Input R",       1, kNT_lastBus, 2,   kNT_unitAudioInput,  0,               false },
		{ "Output L",      1, kNT_lastBus, 13,  kNT_unitAudioOutput, 0,               false },
		{ "Output L mode", 0, 1,           0,   kNT_unitOutputMode,  0,               false },
		{ "Output R",      1, kNT_lastBus, 14,  kNT_unitAudioOutput, 0,               false },
		{ "Output R mode", 0, 1,           0,   kNT_unitOutputMode,  0,               false },
		{ "Gesture",       0, 2,           0,   kNT_unitEnum,        kNT_scalingNone, true  },
		{ "Speed",         0, 1000,        500, kNT_unitPercent,     kNT_scaling10,   false },
		{ "Spread",        0, 1000,        750, kNT_unitPercent,     kNT_scaling10,   false },
		{ "Size",          0, 1000,        500, kNT_unitPercent,     kNT_scaling10,   false },
		{ "Decay",         0, 1000,        500, kNT_unitPercent,     kNT_scaling10,   false },
	};

	CHECK_EQ_INT(inst.req.numParameters, 11, "Enumerated parameter count == 11");
	int routingCount = 0;
	int enumCount = 0;
	int continuousControlCount = 0;

	for (uint32_t i = 0; i < inst.req.numParameters; ++i) {
		const _NT_parameter& p = inst.alg->parameters[i];
		const ExpectedParam& e = expected[i];
		CHECK_STR_EQ(p.name, e.name, "Parameter label");
		CHECK_EQ_INT(p.min, e.min, "Parameter min");
		CHECK_EQ_INT(p.max, e.max, "Parameter max");
		CHECK_EQ_INT(p.def, e.def, "Parameter default");
		CHECK(p.def >= p.min && p.def <= p.max, "Parameter default within [min, max]");
		CHECK_EQ_INT(p.unit, e.unit, "Parameter unit");
		CHECK_EQ_INT(p.scaling, e.scaling, "Parameter scaling");

		if (e.hasEnumStrings) {
			CHECK(p.enumStrings != nullptr, "Enum parameter provides enumStrings");
			if (p.enumStrings) {
				CHECK_STR_EQ(p.enumStrings[0], "Fireworks", "Gesture[0] == Fireworks");
				CHECK_STR_EQ(p.enumStrings[1], "Vortex", "Gesture[1] == Vortex");
				CHECK_STR_EQ(p.enumStrings[2], "Black Hole", "Gesture[2] == Black Hole");
				CHECK(p.enumStrings[3] == nullptr, "Gesture enumStrings is NULL-terminated");
			}
		} else {
			CHECK(p.enumStrings == nullptr, "Non-enum parameter has NULL enumStrings");
		}

		if (p.unit == kNT_unitAudioInput || p.unit == kNT_unitAudioOutput || p.unit == kNT_unitOutputMode) {
			++routingCount;
		} else if (p.unit == kNT_unitEnum) {
			++enumCount;
		} else {
			++continuousControlCount;
		}
	}

	CHECK_EQ_INT(routingCount, 6, "Exactly 6 standard stereo routing parameters");
	CHECK_EQ_INT(enumCount, 1, "Exactly 1 discrete enum parameter (Gesture)");
	CHECK_EQ_INT(continuousControlCount, 4, "Exactly 4 continuous musical controls (Speed, Spread, Size, Decay)");

	// Verify parameter pages: every parameter appears on exactly one page.
	const _NT_parameterPages* pp = inst.alg->parameterPages;
	CHECK(pp != nullptr, "parameterPages is non-null");
	if (!pp) return;

	CHECK_EQ_INT(pp->numPages, 2, "Exactly 2 parameter pages (Motion, Routing)");
	CHECK_STR_EQ(pp->pages[0].name, "Motion", "Page 0 name is Motion");
	CHECK_STR_EQ(pp->pages[1].name, "Routing", "Page 1 name is Routing");

	const uint8_t expectedMotion[5] = { 6, 7, 8, 9, 10 };
	const uint8_t expectedRouting[6] = { 0, 1, 2, 3, 4, 5 };

	CHECK_EQ_INT(pp->pages[0].numParams, 5, "Motion page has 5 parameters");
	for (int i = 0; i < 5; ++i) {
		CHECK_EQ_INT(pp->pages[0].params[i], expectedMotion[i], "Motion page param index");
	}
	CHECK_EQ_INT(pp->pages[1].numParams, 6, "Routing page has 6 parameters");
	for (int i = 0; i < 6; ++i) {
		CHECK_EQ_INT(pp->pages[1].params[i], expectedRouting[i], "Routing page param index");
	}

	std::vector<int> seen(inst.req.numParameters, 0);
	for (uint32_t pg = 0; pg < pp->numPages; ++pg) {
		for (uint8_t k = 0; k < pp->pages[pg].numParams; ++k) {
			uint8_t idx = pp->pages[pg].params[k];
			CHECK(idx < inst.req.numParameters, "Page param index within bounds");
			if (idx < inst.req.numParameters) {
				seen[idx] += 1;
			}
		}
	}
	for (uint32_t i = 0; i < inst.req.numParameters; ++i) {
		CHECK_EQ_INT(seen[i], 1, "Every parameter placed on exactly one page");
	}
}

static void testPresetRecallRoundTrip(const _NT_factory* f) {
	constexpr int kBlock = 64;
	constexpr int kBlocks = 40;
	constexpr float kSr = 48000.0f;

	// Build a deterministic stereo test input.
	std::vector<float> srcL(kBlock * kBlocks);
	std::vector<float> srcR(kBlock * kBlocks);
	for (int n = 0; n < kBlock * kBlocks; ++n) {
		srcL[static_cast<size_t>(n)] = 0.7f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
		srcR[static_cast<size_t>(n)] = 0.5f * std::sin(2.0f * 3.1415926535f * 660.0f * n / kSr);
	}

	// Non-default preset values (custom buses, Replace mode, Black Hole, custom controls).
	const int16_t presetValues[11] = {
		3,    // Input L -> bus 3
		4,    // Input R -> bus 4
		17,   // Output L -> bus 17
		1,    // Output L mode -> Replace
		18,   // Output R -> bus 18
		1,    // Output R mode -> Replace
		2,    // Gesture -> Black Hole
		825,  // Speed -> 82.5%
		300,  // Spread -> 30.0%
		700,  // Size -> 70.0%
		350,  // Decay -> 35.0%
	};

	auto runWithPreset = [&](bool notifyViaCallback, std::vector<float>& capL, std::vector<float>& capR, std::vector<int16_t>& saved) {
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for preset round trip");
		for (int p = 0; p < 11; ++p) {
			inst.setParam(p, presetValues[p], notifyViaCallback);
		}
		// Host saves parameter array into preset storage.
		saved.assign(inst.alg->v, inst.alg->v + inst.req.numParameters);

		capL.assign(kBlock * kBlocks, 0.0f);
		capR.assign(kBlock * kBlocks, 0.0f);
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

		for (int b = 0; b < kBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			std::memcpy(&buses[(3 - 1) * kBlock], &srcL[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
			std::memcpy(&buses[(4 - 1) * kBlock], &srcR[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
			inst.stepBlock(buses, kBlock);
			std::memcpy(&capL[static_cast<size_t>(b * kBlock)], &buses[(17 - 1) * kBlock], kBlock * sizeof(float));
			std::memcpy(&capR[static_cast<size_t>(b * kBlock)], &buses[(18 - 1) * kBlock], kBlock * sizeof(float));
		}
	};

	std::vector<float> outAL, outAR, outBL, outBR, outCL, outCR;
	std::vector<int16_t> savedA, savedB, savedC;

	// Instance A: set via parameterChanged callbacks.
	runWithPreset(true, outAL, outAR, savedA);

	// Instance B: fresh instance loaded from savedA with parameterChanged callbacks.
	{
		PluginInstance instB;
		CHECK(instB.init(f), "Construct recalled instance B");
		CHECK_EQ_INT(savedA.size(), 11, "Saved preset stores all 11 parameters");
		for (int p = 0; p < 11; ++p) {
			instB.setParam(p, savedA[static_cast<size_t>(p)], true);
		}
		outBL.assign(kBlock * kBlocks, 0.0f);
		outBR.assign(kBlock * kBlocks, 0.0f);
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		for (int b = 0; b < kBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			std::memcpy(&buses[(3 - 1) * kBlock], &srcL[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
			std::memcpy(&buses[(4 - 1) * kBlock], &srcR[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
			instB.stepBlock(buses, kBlock);
			std::memcpy(&outBL[static_cast<size_t>(b * kBlock)], &buses[(17 - 1) * kBlock], kBlock * sizeof(float));
			std::memcpy(&outBR[static_cast<size_t>(b * kBlock)], &buses[(18 - 1) * kBlock], kBlock * sizeof(float));
		}
	}

	// Instance C: fresh instance with preset values restored directly in v[] before first step().
	runWithPreset(false, outCL, outCR, savedC);

	float peak = 0.0f;
	float maxDiffAB = 0.0f;
	float maxDiffAC = 0.0f;
	for (size_t i = 0; i < outAL.size(); ++i) {
		float a = std::fabs(outAL[i]) + std::fabs(outAR[i]);
		if (a > peak) peak = a;
		float dAB = std::fmax(std::fabs(outAL[i] - outBL[i]), std::fabs(outAR[i] - outBR[i]));
		float dAC = std::fmax(std::fabs(outAL[i] - outCL[i]), std::fabs(outAR[i] - outCR[i]));
		if (dAB > maxDiffAB) maxDiffAB = dAB;
		if (dAC > maxDiffAC) maxDiffAC = dAC;
	}

	CHECK(peak > 0.1f, "Preset round-trip signal produced non-silent output");
	CHECK(maxDiffAB == 0.0f, "Recalled instance B matches instance A bit-for-bit");
	CHECK(maxDiffAC == 0.0f, "Direct v[] preset recall C matches instance A bit-for-bit");
}

static void testStereoBusRoutingAndAddReplace(const _NT_factory* f) {
	constexpr int kBlock = 64;
	constexpr int kBlocks = 20;
	constexpr float kSr = 48000.0f;

	// 1. Custom non-default stereo bus routing across input/aux/output buses (1-based).
	// Use Input L=5, Input R=9, Output L=27 (aux), Output R=48 (aux), Spread=100% (1000), Replace mode.
	{
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for stereo routing test");
		inst.setParam(0, 5);    // Input L
		inst.setParam(1, 9);    // Input R
		inst.setParam(2, 27);   // Output L
		inst.setParam(3, 1);    // Output L mode = Replace
		inst.setParam(4, 48);   // Output R
		inst.setParam(5, 1);    // Output R mode = Replace
		inst.setParam(8, 1000); // Spread = 100% (full stereo separation)

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float peakOutL = 0.0f;
		float peakOutR = 0.0f;
		float maxCrosstalk = 0.0f;
		bool otherBusTouched = false;

		// Feed L-only on bus 5, silence on bus 9, sentinel 0.125f on all other buses.
		for (int b = 0; b < kBlocks; ++b) {
			for (int bus = 1; bus <= kNT_lastBus; ++bus) {
				float fill = (bus == 5 || bus == 9) ? 0.0f : 0.125f;
				float* ptr = &buses[static_cast<size_t>(bus - 1) * kBlock];
				for (int i = 0; i < kBlock; ++i) ptr[i] = fill;
			}
			float* inL = &buses[static_cast<size_t>(5 - 1) * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				int n = b * kBlock + i;
				inL[i] = 0.8f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
			}

			inst.stepBlock(buses, kBlock);

			const float* outL = &buses[static_cast<size_t>(27 - 1) * kBlock];
			const float* outR = &buses[static_cast<size_t>(48 - 1) * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				peakOutL = std::fmax(peakOutL, std::fabs(outL[i]));
				maxCrosstalk = std::fmax(maxCrosstalk, std::fabs(outR[i]));
			}
			for (int bus = 1; bus <= kNT_lastBus; ++bus) {
				if (bus == 5 || bus == 9 || bus == 27 || bus == 48) continue;
				const float* ptr = &buses[static_cast<size_t>(bus - 1) * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					if (ptr[i] != 0.125f) otherBusTouched = true;
				}
			}
		}

		CHECK(peakOutL > 0.5f, "Stereo routing: L input routes to custom Output L bus (27)");
		CHECK(maxCrosstalk < 1e-6f, "Stereo routing: L-only input at Spread=100% has zero bleed to Output R (48)");
		CHECK(!otherBusTouched, "Stereo routing: all unselected buses remain completely untouched");

		// Now verify R-only on bus 9 routes exclusively to bus 48 (fresh instance).
		PluginInstance instR;
		CHECK(instR.init(f), "Construct instance for R-only routing test");
		instR.setParam(0, 5);
		instR.setParam(1, 9);
		instR.setParam(2, 27);
		instR.setParam(3, 1);
		instR.setParam(4, 48);
		instR.setParam(5, 1);
		instR.setParam(8, 1000);

		float maxCrosstalkL = 0.0f;
		for (int b = 0; b < kBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			float* inR = &buses[static_cast<size_t>(9 - 1) * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				int n = b * kBlock + i;
				inR[i] = 0.8f * std::sin(2.0f * 3.1415926535f * 660.0f * n / kSr);
			}
			instR.stepBlock(buses, kBlock);
			const float* outL = &buses[static_cast<size_t>(27 - 1) * kBlock];
			const float* outR = &buses[static_cast<size_t>(48 - 1) * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				maxCrosstalkL = std::fmax(maxCrosstalkL, std::fabs(outL[i]));
				peakOutR = std::fmax(peakOutR, std::fabs(outR[i]));
			}
		}
		CHECK(peakOutR > 0.5f, "Stereo routing: R input routes to custom Output R bus (48)");
		CHECK(maxCrosstalkL < 1e-6f, "Stereo routing: R-only input at Spread=100% has zero bleed to Output L (27)");
	}

	// 2. Spread=0 collapses stereo image to centre.
	{
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for Spread=0 centre collapse");
		inst.setParam(3, 1); // Replace L
		inst.setParam(5, 1); // Replace R
		inst.setParam(8, 0); // Spread = 0%

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float maxLRDiff = 0.0f;
		float peak = 0.0f;
		for (int b = 0; b < kBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			float* inL = &buses[0 * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				int n = b * kBlock + i;
				inL[i] = 0.9f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
			}
			inst.stepBlock(buses, kBlock);
			const float* outL = &buses[(13 - 1) * kBlock];
			const float* outR = &buses[(14 - 1) * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				peak = std::fmax(peak, std::fabs(outL[i]));
				maxLRDiff = std::fmax(maxLRDiff, std::fabs(outL[i] - outR[i]));
			}
		}
		CHECK(peak > 0.2f, "Spread=0 produces non-silent centre output");
		CHECK(maxLRDiff < 1e-6f, "Spread=0 collapses stereo image identically to centre (L == R)");
	}

	// 3. Add versus Replace output mode (including mixed L=Replace, R=Add).
	{
		constexpr float kBgL = 0.75f;
		constexpr float kBgR = -0.50f;

		auto runMode = [&](int16_t modeL, int16_t modeR, std::vector<float>& outLAll, std::vector<float>& outRAll) {
			PluginInstance inst;
			CHECK(inst.init(f), "Construct instance for Add/Replace test");
			inst.setParam(3, modeL);
			inst.setParam(5, modeR);
			inst.setParam(8, 1000);

			outLAll.resize(kBlock * kBlocks);
			outRAll.resize(kBlock * kBlocks);
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

			for (int b = 0; b < kBlocks; ++b) {
				std::fill(buses.begin(), buses.end(), 0.0f);
				float* inL = &buses[0 * kBlock];
				float* inR = &buses[1 * kBlock];
				float* outL = &buses[(13 - 1) * kBlock];
				float* outR = &buses[(14 - 1) * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					int n = b * kBlock + i;
					inL[i] = 0.6f * std::sin(2.0f * 3.1415926535f * 330.0f * n / kSr);
					inR[i] = 0.5f * std::sin(2.0f * 3.1415926535f * 550.0f * n / kSr);
					outL[i] = kBgL;
					outR[i] = kBgR;
				}
				inst.stepBlock(buses, kBlock);
				std::memcpy(&outLAll[static_cast<size_t>(b * kBlock)], outL, kBlock * sizeof(float));
				std::memcpy(&outRAll[static_cast<size_t>(b * kBlock)], outR, kBlock * sizeof(float));
			}
		};

		std::vector<float> repL, repR, addL, addR, mixL, mixR;
		runMode(1, 1, repL, repR); // Both Replace
		runMode(0, 0, addL, addR); // Both Add
		runMode(1, 0, mixL, mixR); // L Replace, R Add

		float maxAddErrL = 0.0f, maxAddErrR = 0.0f;
		float maxMixErrL = 0.0f, maxMixErrR = 0.0f;
		float peakWet = 0.0f;
		for (size_t i = 0; i < repL.size(); ++i) {
			peakWet = std::fmax(peakWet, std::fabs(repL[i]));
			maxAddErrL = std::fmax(maxAddErrL, std::fabs(addL[i] - (kBgL + repL[i])));
			maxAddErrR = std::fmax(maxAddErrR, std::fabs(addR[i] - (kBgR + repR[i])));
			maxMixErrL = std::fmax(maxMixErrL, std::fabs(mixL[i] - repL[i]));
			maxMixErrR = std::fmax(maxMixErrR, std::fabs(mixR[i] - (kBgR + repR[i])));
		}
		CHECK(peakWet > 0.3f, "Add/Replace test has non-silent wet output");
		CHECK(maxAddErrL < 1e-5f, "Add mode L == background + wet");
		CHECK(maxAddErrR < 1e-5f, "Add mode R == background + wet");
		CHECK(maxMixErrL < 1e-5f, "Mixed mode L (Replace) overwrites background");
		CHECK(maxMixErrR < 1e-5f, "Mixed mode R (Add) sums with background");
	}

	// 4. In-place routing (Input L == Output L == 21, Input R == Output R == 22) produces same output as separate buses.
	{
		PluginInstance sep, inp;
		CHECK(sep.init(f) && inp.init(f), "Construct instances for in-place routing test");
		sep.setParam(0, 21); sep.setParam(1, 22); sep.setParam(2, 23); sep.setParam(3, 1); sep.setParam(4, 24); sep.setParam(5, 1);
		inp.setParam(0, 21); inp.setParam(1, 22); inp.setParam(2, 21); inp.setParam(3, 1); inp.setParam(4, 22); inp.setParam(5, 1);

		std::vector<float> busSep(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		std::vector<float> busInp(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float maxInPlaceDiff = 0.0f;
		for (int b = 0; b < kBlocks; ++b) {
			std::fill(busSep.begin(), busSep.end(), 0.0f);
			std::fill(busInp.begin(), busInp.end(), 0.0f);
			for (int i = 0; i < kBlock; ++i) {
				int n = b * kBlock + i;
				float l = 0.6f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
				float r = 0.4f * std::sin(2.0f * 3.1415926535f * 587.33f * n / kSr);
				busSep[(21 - 1) * kBlock + i] = l;
				busSep[(22 - 1) * kBlock + i] = r;
				busInp[(21 - 1) * kBlock + i] = l;
				busInp[(22 - 1) * kBlock + i] = r;
			}
			sep.stepBlock(busSep, kBlock);
			inp.stepBlock(busInp, kBlock);
			for (int i = 0; i < kBlock; ++i) {
				maxInPlaceDiff = std::fmax(maxInPlaceDiff, std::fabs(busSep[(23 - 1) * kBlock + i] - busInp[(21 - 1) * kBlock + i]));
				maxInPlaceDiff = std::fmax(maxInPlaceDiff, std::fabs(busSep[(24 - 1) * kBlock + i] - busInp[(22 - 1) * kBlock + i]));
			}
		}
		CHECK(maxInPlaceDiff < 1e-6f, "In-place routing (Input == Output) matches separate-bus routing");
	}
}

static void testHannUntransposedGrainRenderer(const _NT_factory* f) {
	constexpr int kBlock = 64;
	constexpr float kSr = 48000.0f;
	constexpr int kGrainLen = 1920; // 40 ms at 48 kHz (Size = 500)
	constexpr int kHop = 960;       // 20 ms
	constexpr int kDelay = 64;      // 64-sample history lag

	// 1. Silence in -> silence out, zero voices offered.
	{
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for silence test");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float peak = 0.0f;
		for (int b = 0; b < 32; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			inst.stepBlock(buses, kBlock);
			for (int i = 0; i < kBlock; ++i) {
				peak = std::fmax(peak, std::fabs(buses[(13 - 1) * kBlock + i]));
				peak = std::fmax(peak, std::fabs(buses[(14 - 1) * kBlock + i]));
			}
		}
		GranimatorTestCounters c{};
		CHECK(granimator_get_test_counters(inst.alg, &c), "Read test counters on silence");
		CHECK(peak == 0.0f, "Silence in produces exact silence out");
		CHECK_EQ_INT(c.offered, 0, "Silence in offers zero grains");
		CHECK_EQ_INT(c.sounding, 0, "Silence in leaves zero sounding voices");
		CHECK_EQ_INT(c.voiceCap, 32, "Compile-time voice cap reported as 32");
		CHECK_EQ_INT(c.transitionReserve, 2, "Transition reserve reported as 2");
	}

	// 2. Isolated Hann-windowed, untransposed copy of stereo history + COLA overlap + workBuffer fallback parity.
	auto runGrainCapture = [&](bool enableWorkBuffer, std::vector<float>& outL, std::vector<float>& outR, GranimatorTestCounters& finalCounters) {
		harness_set_nt_globals(48000u, 128u, enableWorkBuffer ? 1 : 0);
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for Hann grain test");
		inst.setParam(3, 1);    // Replace L
		inst.setParam(5, 1);    // Replace R
		inst.setParam(6, 0);    // Fireworks (central anchor ring)
		inst.setParam(8, 1000); // Spread = 100% (pure L/R separation)
		inst.setParam(9, 500);  // Size = 50% (40 ms = 1920 samples)

		// 3840 frames (80 ms, < 150 ms Fireworks release qualification) of mid-band stereo sine,
		// followed by 36000 frames (750 ms) of silence so holdoff closes cleanly.
		constexpr int kInputActiveFrames = 3840;
		constexpr int kTotalBlocks = 640; // 40960 frames = 853.3 ms
		constexpr int kTotalFrames = kTotalBlocks * kBlock;

		outL.assign(kTotalFrames, 0.0f);
		outR.assign(kTotalFrames, 0.0f);
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

		for (int b = 0; b < kTotalBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			float* inL = &buses[0 * kBlock];
			float* inR = &buses[1 * kBlock];
			for (int i = 0; i < kBlock; ++i) {
				int n = b * kBlock + i;
				if (n < kInputActiveFrames) {
					inL[i] = 1.0f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
					inR[i] = 0.8f * std::sin(2.0f * 3.1415926535f * 660.0f * n / kSr);
				}
			}
			inst.stepBlock(buses, kBlock);
			std::memcpy(&outL[static_cast<size_t>(b * kBlock)], &buses[(13 - 1) * kBlock], kBlock * sizeof(float));
			std::memcpy(&outR[static_cast<size_t>(b * kBlock)], &buses[(14 - 1) * kBlock], kBlock * sizeof(float));
		}
		CHECK(granimator_get_test_counters(inst.alg, &finalCounters), "Read test counters after grain run");
	};

	std::vector<float> outL, outR, fbL, fbR;
	GranimatorTestCounters cMain{}, cFallback{};
	runGrainCapture(true, outL, outR, cMain);
	runGrainCapture(false, fbL, fbR, cFallback);
	harness_set_nt_globals(48000u, 128u, 1);

	auto refInL = [&](int n) -> float {
		if (n < 0 || n >= 3840) return 0.0f;
		return 1.0f * std::sin(2.0f * 3.1415926535f * 440.0f * n / kSr);
	};
	auto refInR = [&](int n) -> float {
		if (n < 0 || n >= 3840) return 0.0f;
		return 0.8f * std::sin(2.0f * 3.1415926535f * 660.0f * n / kSr);
	};
	auto exactHann = [](int age, int len) -> float {
		if (age <= 0 || age >= len) return 0.0f;
		return 0.5f * (1.0f - std::cos(2.0f * 3.1415926535f * static_cast<float>(age) / static_cast<float>(len)));
	};

	// Determine observable Grain 0 onset t0 (after holdoff opens) from rising-half output fit.
	int bestT0 = 0;
	float bestFitErr = 1e30f;
	for (int cand = 0; cand < 256; ++cand) {
		float err = 0.0f;
		int startT = cand > kDelay ? cand : kDelay;
		for (int t = startT; t < cand + kHop && t < 3840; ++t) {
			float w = exactHann(t - cand, kGrainLen);
			err = std::fmax(err, std::fabs(outL[static_cast<size_t>(t)] - w * refInL(t - kDelay)));
		}
		if (err < bestFitErr) {
			bestFitErr = err;
			bestT0 = cand;
		}
	}

	// (a) Rising half of isolated Grain 0: t in [max(bestT0, kDelay), bestT0 + kHop) -> ONLY Grain 0 is active.
	float maxRisingErrL = 0.0f, maxRisingErrR = 0.0f;
	for (int t = (bestT0 > kDelay ? bestT0 : kDelay); t < bestT0 + kHop; ++t) {
		float w = exactHann(t - bestT0, kGrainLen);
		float expL = w * refInL(t - kDelay);
		float expR = w * refInR(t - kDelay);
		maxRisingErrL = std::fmax(maxRisingErrL, std::fabs(outL[static_cast<size_t>(t)] - expL));
		maxRisingErrR = std::fmax(maxRisingErrR, std::fabs(outR[static_cast<size_t>(t)] - expR));
	}
	CHECK(maxRisingErrL < 2e-4f, "Grain 0 rising half L matches exact untransposed Hann-windowed history");
	CHECK(maxRisingErrR < 2e-4f, "Grain 0 rising half R matches exact untransposed Hann-windowed history");

	// (b) 50% COLA overlap region: t in [bestT0 + kHop, 3840) -> overlapping anchor grains sum to exact 1.0 * history[t - kDelay].
	float maxColaErrL = 0.0f, maxColaErrR = 0.0f;
	for (int t = bestT0 + kHop; t < 3840; ++t) {
		float expL = refInL(t - kDelay);
		float expR = refInR(t - kDelay);
		maxColaErrL = std::fmax(maxColaErrL, std::fabs(outL[static_cast<size_t>(t)] - expL));
		maxColaErrR = std::fmax(maxColaErrR, std::fabs(outR[static_cast<size_t>(t)] - expR));
	}
	CHECK(maxColaErrL < 2e-4f, "50% Hann COLA overlap L matches exact untransposed history");
	CHECK(maxColaErrR < 2e-4f, "50% Hann COLA overlap R matches exact untransposed history");

	// (c) After input stops and holdoff closes, output settles to exact 0.0f and sounding == 0.
	float tailPeak = 0.0f;
	for (size_t t = 38400u; t < outL.size(); ++t) {
		tailPeak = std::fmax(tailPeak, std::fabs(outL[t]));
		tailPeak = std::fmax(tailPeak, std::fabs(outR[t]));
	}
	CHECK(tailPeak == 0.0f, "Output settles to exact silence after input stops and holdoff engages");
	CHECK_EQ_INT(cMain.sounding, 0, "All voices released cleanly at end of capture");
	CHECK_EQ_INT(cMain.inputActive, 0, "Quiet-input holdoff re-engaged on trailing silence");
	CHECK_EQ_INT(cMain.fireworksReleaseCount, 0, "Short 80 ms input (< 150 ms) did not trigger qualified release");
	CHECK_EQ_INT(cMain.dropped, 0, "Zero grains dropped under light load");
	CHECK(cMain.peakSounding <= cMain.voiceCap, "Peak sounding voices within compile-time voice cap");
	CHECK(cMain.maxBlockAdmissions <= 8, "Per-block admissions within scaled 8/64 limit");

	// (d) workBuffer fallback matches workBuffer path bit-for-bit.
	float maxFbDiff = 0.0f;
	for (size_t t = 0; t < outL.size(); ++t) {
		maxFbDiff = std::fmax(maxFbDiff, std::fabs(outL[t] - fbL[t]));
		maxFbDiff = std::fmax(maxFbDiff, std::fabs(outR[t] - fbR[t]));
	}
	CHECK(maxFbDiff == 0.0f, "Fallback scratch path without NT_globals.workBuffer matches bit-for-bit");

	// (e) Numeric safety sanity: NaN/Inf/extreme input stays finite and within +/-5.0 V.
	{
		PluginInstance inst;
		CHECK(inst.init(f), "Construct instance for numeric safety sanity check");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		bool allFiniteAndBounded = true;
		for (int b = 0; b < 16; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			for (int i = 0; i < kBlock; ++i) {
				buses[0 * kBlock + i] = (i % 4 == 0) ? NAN : ((i % 4 == 1) ? INFINITY : 25.0f);
				buses[1 * kBlock + i] = (i % 4 == 2) ? -INFINITY : -25.0f;
			}
			inst.stepBlock(buses, kBlock);
			for (int i = 0; i < kBlock; ++i) {
				float l = buses[(13 - 1) * kBlock + i];
				float r = buses[(14 - 1) * kBlock + i];
				if (!std::isfinite(l) || !std::isfinite(r) || std::fabs(l) > 5.0f || std::fabs(r) > 5.0f) {
					allFiniteAndBounded = false;
				}
			}
		}
		CHECK(allFiniteAndBounded, "Output remains finite and within +/-5.0 V under NaN/Inf/extreme inputs");
	}

	std::printf("  [Grain] onset=%d, risingErr=(%.2e, %.2e), colaErr=(%.2e, %.2e), offered=%llu accepted=%llu peak=%u/%u\n",
		bestT0, maxRisingErrL, maxRisingErrR, maxColaErrL, maxColaErrR,
		static_cast<unsigned long long>(cMain.offered),
		static_cast<unsigned long long>(cMain.accepted),
		cMain.peakSounding, cMain.voiceCap);
}

// --- Deterministic fixture, trace, and WAV render helpers ---
static constexpr float kTwoPiF = 6.28318530717958647692f;
static constexpr const char* kRenderOutDir = "out/band_gestures";

static void ensureOutputDir() {
	mkdir("out", 0755);
	mkdir(kRenderOutDir, 0755);
}

static uint32_t fixtureRngNext(uint32_t& s) {
	s ^= s << 13u;
	s ^= s >> 17u;
	s ^= s << 5u;
	return s;
}

static float fixtureRngSigned(uint32_t& s) {
	return (static_cast<float>(fixtureRngNext(s) & 0x00FFFFFFu) * (2.0f / 16777216.0f)) - 1.0f;
}

static float smoothStep01(float x) {
	if (x <= 0.0f) return 0.0f;
	if (x >= 1.0f) return 1.0f;
	return x * x * (3.0f - 2.0f * x);
}

static float goertzelPower(const std::vector<float>& x, int start, int len, float freqHz, float sr) {
	if (len <= 0 || start < 0 || static_cast<size_t>(start + len) > x.size()) return 0.0f;
	double omega = 2.0 * 3.14159265358979323846 * static_cast<double>(freqHz) / static_cast<double>(sr);
	double coeff = 2.0 * std::cos(omega);
	double s0 = 0.0, s1 = 0.0, s2 = 0.0;
	for (int i = 0; i < len; ++i) {
		double w = 0.5 * (1.0 - std::cos(2.0 * 3.14159265358979323846 * static_cast<double>(i) / static_cast<double>(len)));
		s0 = static_cast<double>(x[static_cast<size_t>(start + i)]) * w + coeff * s1 - s2;
		s2 = s1;
		s1 = s0;
	}
	double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
	double norm = static_cast<double>(len) * 0.5;
	return static_cast<float>(power / (norm * norm));
}

static float welchGoertzelPower(const std::vector<float>& x, int start, int totalLen, float freqHz, float sr, int winLen = 1024) {
	if (totalLen < winLen || start < 0 || static_cast<size_t>(start + totalLen) > x.size()) return 0.0f;
	int hop = winLen / 2;
	double acc = 0.0;
	int count = 0;
	for (int pos = start; pos + winLen <= start + totalLen; pos += hop) {
		acc += static_cast<double>(goertzelPower(x, pos, winLen, freqHz, sr));
		++count;
	}
	return count > 0 ? static_cast<float>(acc / static_cast<double>(count)) : 0.0f;
}

struct TraceRow {
	int block;
	double timeMs;
	float envTotal;
	float envLow;
	float envMid;
	float envHigh;
	int inputActive;
	int lowGate;
	int midGate;
	int highGate;
	float radius;
	float maxGrainAbsPan;
	float orbitPhase;
	float orbitRateHz;
	float bassPull;
	float outLRms;
	float outRRms;
	float midRms;
	float sideRms;
	float sideMidRatio;
	float lrBalance;
	float outPeak;
	uint32_t sounding;
	uint32_t anchors;
};

struct FixtureResult {
	std::vector<float> outL;
	std::vector<float> outR;
	std::vector<TraceRow> trace;
	GranimatorTestCounters finalCounters;
};

static bool writeStereoWav16(
	const std::string& path,
	const std::vector<float>& L,
	const std::vector<float>& R,
	uint32_t sampleRate,
	float fullScaleVolts = 2.5f)
{
	if (L.size() != R.size() || L.empty()) return false;
	FILE* fp = std::fopen(path.c_str(), "wb");
	if (!fp) return false;

	const uint32_t numFrames = static_cast<uint32_t>(L.size());
	const uint16_t numChannels = 2u;
	const uint16_t bitsPerSample = 16u;
	const uint32_t byteRate = sampleRate * numChannels * (bitsPerSample / 8u);
	const uint16_t blockAlign = numChannels * (bitsPerSample / 8u);
	const uint32_t dataBytes = numFrames * blockAlign;
	const uint32_t riffSize = 36u + dataBytes;

	auto writeU16 = [&](uint16_t v) {
		uint8_t b[2] = { static_cast<uint8_t>(v & 0xFFu), static_cast<uint8_t>((v >> 8u) & 0xFFu) };
		std::fwrite(b, 1, 2, fp);
	};
	auto writeU32 = [&](uint32_t v) {
		uint8_t b[4] = {
			static_cast<uint8_t>(v & 0xFFu),
			static_cast<uint8_t>((v >> 8u) & 0xFFu),
			static_cast<uint8_t>((v >> 16u) & 0xFFu),
			static_cast<uint8_t>((v >> 24u) & 0xFFu)
		};
		std::fwrite(b, 1, 4, fp);
	};

	std::fwrite("RIFF", 1, 4, fp);
	writeU32(riffSize);
	std::fwrite("WAVE", 1, 4, fp);
	std::fwrite("fmt ", 1, 4, fp);
	writeU32(16u);
	writeU16(1u); // PCM
	writeU16(numChannels);
	writeU32(sampleRate);
	writeU32(byteRate);
	writeU16(blockAlign);
	writeU16(bitsPerSample);
	std::fwrite("data", 1, 4, fp);
	writeU32(dataBytes);

	const float invScale = 1.0f / fullScaleVolts;
	for (size_t i = 0; i < L.size(); ++i) {
		float fl = L[i] * invScale;
		float fr = R[i] * invScale;
		if (fl > 1.0f) fl = 1.0f;
		if (fl < -1.0f) fl = -1.0f;
		if (fr > 1.0f) fr = 1.0f;
		if (fr < -1.0f) fr = -1.0f;
		int16_t sl = static_cast<int16_t>(std::lrint(fl * 32767.0f));
		int16_t sr = static_cast<int16_t>(std::lrint(fr * 32767.0f));
		writeU16(static_cast<uint16_t>(sl));
		writeU16(static_cast<uint16_t>(sr));
	}

	std::fclose(fp);
	return true;
}

static bool writeTraceCsv(const std::string& path, const std::vector<TraceRow>& rows) {
	FILE* fp = std::fopen(path.c_str(), "w");
	if (!fp) return false;
	std::fprintf(fp,
		"block,time_ms,env_total,env_low,env_mid,env_high,input_active,low_gate,mid_gate,high_gate,"
		"radius,max_grain_abs_pan,orbit_phase,orbit_rate_hz,bass_pull,"
		"out_l_rms,out_r_rms,mid_rms,side_rms,side_mid_ratio,lr_balance,out_peak,sounding,anchors\n");
	for (size_t i = 0; i < rows.size(); ++i) {
		const TraceRow& r = rows[i];
		std::fprintf(fp,
			"%d,%.3f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.4f,%.5f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.6f,%u,%u\n",
			r.block, r.timeMs,
			r.envTotal, r.envLow, r.envMid, r.envHigh,
			r.inputActive, r.lowGate, r.midGate, r.highGate,
			r.radius, r.maxGrainAbsPan, r.orbitPhase, r.orbitRateHz, r.bassPull,
			r.outLRms, r.outRRms, r.midRms, r.sideRms, r.sideMidRatio, r.lrBalance, r.outPeak,
			r.sounding, r.anchors);
	}
	std::fclose(fp);
	return true;
}

static FixtureResult runStereoFixture(
	const _NT_factory* f,
	int16_t gesture,
	int16_t speed,
	int16_t spread,
	int16_t size,
	int16_t decay,
	const std::vector<float>& inL,
	const std::vector<float>& inR,
	int blockSize = 64,
	float sr = 48000.0f)
{
	FixtureResult res{};
	PluginInstance inst;
	CHECK(inst.init(f), "Construct instance for stereo fixture");
	inst.setParam(3, 1); // Replace L
	inst.setParam(5, 1); // Replace R
	inst.setParam(6, gesture);
	inst.setParam(7, speed);
	inst.setParam(8, spread);
	inst.setParam(9, size);
	inst.setParam(10, decay);

	const int totalFrames = static_cast<int>(inL.size());
	const int numBlocks = totalFrames / blockSize;
	res.outL.assign(static_cast<size_t>(numBlocks * blockSize), 0.0f);
	res.outR.assign(static_cast<size_t>(numBlocks * blockSize), 0.0f);
	res.trace.reserve(static_cast<size_t>(numBlocks));

	std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * static_cast<size_t>(blockSize), 0.0f);
	for (int b = 0; b < numBlocks; ++b) {
		std::fill(buses.begin(), buses.end(), 0.0f);
		std::memcpy(&buses[0 * blockSize], &inL[static_cast<size_t>(b * blockSize)], static_cast<size_t>(blockSize) * sizeof(float));
		std::memcpy(&buses[1 * blockSize], &inR[static_cast<size_t>(b * blockSize)], static_cast<size_t>(blockSize) * sizeof(float));

		inst.stepBlock(buses, blockSize);

		const float* oL = &buses[(13 - 1) * blockSize];
		const float* oR = &buses[(14 - 1) * blockSize];
		std::memcpy(&res.outL[static_cast<size_t>(b * blockSize)], oL, static_cast<size_t>(blockSize) * sizeof(float));
		std::memcpy(&res.outR[static_cast<size_t>(b * blockSize)], oR, static_cast<size_t>(blockSize) * sizeof(float));

		double sumL2 = 0.0, sumR2 = 0.0, sumM2 = 0.0, sumS2 = 0.0;
		float peak = 0.0f;
		for (int i = 0; i < blockSize; ++i) {
			float l = oL[i];
			float r = oR[i];
			float m = 0.5f * (l + r);
			float s = 0.5f * (l - r);
			sumL2 += static_cast<double>(l) * l;
			sumR2 += static_cast<double>(r) * r;
			sumM2 += static_cast<double>(m) * m;
			sumS2 += static_cast<double>(s) * s;
			peak = std::fmax(peak, std::fmax(std::fabs(l), std::fabs(r)));
		}
		float lRms = static_cast<float>(std::sqrt(sumL2 / blockSize));
		float rRms = static_cast<float>(std::sqrt(sumR2 / blockSize));
		float mRms = static_cast<float>(std::sqrt(sumM2 / blockSize));
		float sRms = static_cast<float>(std::sqrt(sumS2 / blockSize));

		GranimatorTestCounters c{};
		granimator_get_test_counters(inst.alg, &c);

		TraceRow row{};
		row.block = b;
		row.timeMs = (static_cast<double>(b * blockSize) * 1000.0) / static_cast<double>(sr);
		row.envTotal = c.envTotal;
		row.envLow = c.envLow;
		row.envMid = c.envMid;
		row.envHigh = c.envHigh;
		row.inputActive = c.inputActive;
		row.lowGate = c.lowGate;
		row.midGate = c.midGate;
		row.highGate = c.highGate;
		row.radius = c.gestureRadius;
		row.maxGrainAbsPan = c.maxGrainAbsPan;
		row.orbitPhase = c.orbitPhase;
		row.orbitRateHz = c.orbitRateHz;
		row.bassPull = c.bassPull;
		row.outLRms = lRms;
		row.outRRms = rRms;
		row.midRms = mRms;
		row.sideRms = sRms;
		row.sideMidRatio = (mRms > 1e-5f) ? (sRms / mRms) : 0.0f;
		row.lrBalance = (lRms + rRms > 1e-5f) ? ((rRms - lRms) / (lRms + rRms)) : 0.0f;
		row.outPeak = peak;
		row.sounding = c.sounding;
		row.anchors = c.anchorCount;
		res.trace.push_back(row);
	}
	granimator_get_test_counters(inst.alg, &res.finalCounters);
	return res;
}

static void testBandAnalysisHysteresisHoldoffAndNoFabrication(const _NT_factory* f) {
	ensureOutputDir();
	constexpr int kBlock = 64;
	constexpr float kSr = 48000.0f;

	// 1. Silence in -> exact silence out on all three gestures.
	for (int16_t g = 0; g < 3; ++g) {
		std::vector<float> z(48000, 0.0f);
		FixtureResult res = runStereoFixture(f, g, 500, 750, 500, 500, z, z);
		float peak = 0.0f;
		for (size_t i = 0; i < res.trace.size(); ++i) {
			peak = std::fmax(peak, res.trace[i].outPeak);
		}
		CHECK(peak == 0.0f, "Silence in gives exact 0.0f silence out across every gesture");
		CHECK_EQ_INT(res.finalCounters.offered, 0, "Silence in offers zero grains");
		CHECK_EQ_INT(res.finalCounters.inputGateTransitions, 0, "Silence in produces zero holdoff transitions");
		CHECK_EQ_INT(res.finalCounters.lowGateTransitions + res.finalCounters.midGateTransitions + res.finalCounters.highGateTransitions,
			0, "Silence in produces zero band gate transitions");
	}

	// 2. Quiet-input holdoff on near-silence (seeded noise floor +/-0.008 V & quiet 0.020 V sine) across all gestures.
	{
		uint32_t seed = 0x13579BDFu;
		std::vector<float> quietNoiseL(48000), quietNoiseR(48000);
		std::vector<float> quietSineL(48000), quietSineR(48000);
		for (int n = 0; n < 48000; ++n) {
			quietNoiseL[static_cast<size_t>(n)] = 0.008f * fixtureRngSigned(seed);
			quietNoiseR[static_cast<size_t>(n)] = 0.008f * fixtureRngSigned(seed);
			float s = 0.018f * std::sin(kTwoPiF * 440.0f * static_cast<float>(n) / kSr);
			quietSineL[static_cast<size_t>(n)] = s;
			quietSineR[static_cast<size_t>(n)] = s;
		}
		for (int16_t g = 0; g < 3; ++g) {
			FixtureResult rn = runStereoFixture(f, g, 500, 750, 500, 500, quietNoiseL, quietNoiseR);
			FixtureResult rs = runStereoFixture(f, g, 500, 750, 500, 500, quietSineL, quietSineR);
			float peakN = 0.0f, peakS = 0.0f;
			for (size_t i = 0; i < rn.trace.size(); ++i) peakN = std::fmax(peakN, rn.trace[i].outPeak);
			for (size_t i = 0; i < rs.trace.size(); ++i) peakS = std::fmax(peakS, rs.trace[i].outPeak);
			CHECK(peakN == 0.0f, "Near-silence noise floor stays held off (silence out)");
			CHECK(peakS == 0.0f, "Near-silence quiet tone stays held off (silence out)");
			CHECK_EQ_INT(rn.finalCounters.inputGateTransitions, 0, "Near-silence noise causes zero holdoff openings");
			CHECK_EQ_INT(rs.finalCounters.inputGateTransitions, 0, "Near-silence quiet tone causes zero holdoff openings");
			CHECK_EQ_INT(rn.finalCounters.offered + rs.finalCounters.offered, 0, "Quiet-input holdoff admits zero grains");
		}
	}

	// 3. Hysteresis without chatter around thresholds for Holdoff, Low (90 Hz), Mid (700 Hz), and High (4500 Hz).
	// Envelope profile (3.6 s):
	//   [0.0, 0.3): silence
	//   [0.3, 0.9): ramp up above open threshold and hold
	//   [0.9, 1.8): 6 Hz sinusoidal wobble strictly inside the hysteresis deadband while OPEN (must NOT close or chatter!)
	//   [1.8, 2.5): ramp down cleanly below close threshold and hold
	//   [2.5, 3.3): 6 Hz sinusoidal wobble strictly inside the hysteresis deadband while CLOSED (must NOT open or chatter!)
	//   [3.3, 3.6): silence
	auto runBandHysteresisFixture = [&](float freqHz, float highAmp, float midAmp, float wobbleAmp, float lowAmp, int16_t gesture) {
		const int totalFrames = static_cast<int>(3.6f * kSr);
		std::vector<float> inL(static_cast<size_t>(totalFrames), 0.0f);
		std::vector<float> inR(static_cast<size_t>(totalFrames), 0.0f);
		for (int n = 0; n < totalFrames; ++n) {
			float t = static_cast<float>(n) / kSr;
			float amp = 0.0f;
			if (t >= 0.3f && t < 0.5f) {
				amp = highAmp * smoothStep01((t - 0.3f) / 0.2f);
			} else if (t >= 0.5f && t < 0.9f) {
				amp = highAmp;
			} else if (t >= 0.9f && t < 1.8f) {
				float blend = smoothStep01((t - 0.9f) / 0.1f);
				float target = midAmp + wobbleAmp * std::sin(kTwoPiF * 6.0f * (t - 0.9f));
				amp = highAmp * (1.0f - blend) + target * blend;
			} else if (t >= 1.8f && t < 2.0f) {
				float u = smoothStep01((t - 1.8f) / 0.2f);
				amp = midAmp * (1.0f - u) + lowAmp * u;
			} else if (t >= 2.0f && t < 2.5f) {
				amp = lowAmp;
			} else if (t >= 2.5f && t < 3.3f) {
				float blend = smoothStep01((t - 2.5f) / 0.1f);
				float target = midAmp + wobbleAmp * std::sin(kTwoPiF * 6.0f * (t - 2.5f));
				amp = lowAmp * (1.0f - blend) + target * blend;
			} else {
				amp = 0.0f;
			}
			float s = amp * std::sin(kTwoPiF * freqHz * t);
			inL[static_cast<size_t>(n)] = s;
			inR[static_cast<size_t>(n)] = s;
		}
		return runStereoFixture(f, gesture, 500, 750, 500, 500, inL, inR, kBlock, kSr);
	};

	// Holdoff deadband: power in [0.0004, 0.0010] -> stereo equal-sine amplitude in [0.020, 0.0316].
	// Use highAmp=0.055 (power 0.0030), midAmp=0.0255 (power 0.00065), wobble=0.0025 (power in [0.00053, 0.00078]), lowAmp=0.008 (power 0.000064).
	FixtureResult hHoldoff = runBandHysteresisFixture(600.0f, 0.055f, 0.0255f, 0.0025f, 0.008f, 0);
	CHECK_EQ_INT(hHoldoff.finalCounters.inputGateTransitions, 2, "Holdoff hysteresis: exactly 1 open + 1 close with zero chatter");

	// Low band (90 Hz) deadband: power in [0.008, 0.020] -> amplitude in [0.089, 0.141].
	// Use highAmp=0.22 (power 0.048), midAmp=0.114 (power 0.013), wobble=0.012 (power in [0.0104, 0.0159]), lowAmp=0.050 (power 0.0025).
	FixtureResult hLow = runBandHysteresisFixture(90.0f, 0.22f, 0.114f, 0.012f, 0.050f, 2);
	CHECK_EQ_INT(hLow.finalCounters.lowGateTransitions, 2, "Low-band hysteresis: exactly 1 open + 1 close with zero chatter");
	CHECK_EQ_INT(hLow.finalCounters.midGateTransitions, 0, "90 Hz low-band tone causes zero mid-gate transitions");
	CHECK_EQ_INT(hLow.finalCounters.highGateTransitions, 0, "90 Hz low-band tone causes zero high-gate transitions");

	// Mid band (700 Hz) deadband: power in [0.008, 0.020] -> amplitude in [0.089, 0.141].
	FixtureResult hMid = runBandHysteresisFixture(700.0f, 0.22f, 0.114f, 0.012f, 0.050f, 1);
	CHECK_EQ_INT(hMid.finalCounters.midGateTransitions, 2, "Mid-band hysteresis: exactly 1 open + 1 close with zero chatter");
	CHECK_EQ_INT(hMid.finalCounters.lowGateTransitions, 0, "700 Hz mid-band tone causes zero low-gate transitions");
	CHECK_EQ_INT(hMid.finalCounters.highGateTransitions, 0, "700 Hz mid-band tone causes zero high-gate transitions");

	// High band (4500 Hz) deadband: power in [0.006, 0.015] -> amplitude in [0.077, 0.122].
	// Use highAmp=0.20 (power 0.040), midAmp=0.098 (power 0.0096), wobble=0.010 (power in [0.0077, 0.0117]), lowAmp=0.045 (power 0.0020).
	FixtureResult hHigh = runBandHysteresisFixture(4500.0f, 0.20f, 0.098f, 0.010f, 0.045f, 0);
	CHECK_EQ_INT(hHigh.finalCounters.highGateTransitions, 2, "High-band hysteresis: exactly 1 open + 1 close with zero chatter");
	CHECK_EQ_INT(hHigh.finalCounters.lowGateTransitions, 0, "4500 Hz high-band tone causes zero low-gate transitions");
	CHECK_EQ_INT(hHigh.finalCounters.midGateTransitions, 0, "4500 Hz high-band tone causes zero mid-gate transitions");

	// Save combined hysteresis trace (Low band trace shows open, deadband wobble, close, deadband wobble).
	CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/band_hysteresis_holdoff_trace.csv", hLow.trace),
		"Write band hysteresis trace CSV");

	// 4. Input without bass produces ZERO bass-driven pull in Black Hole & no fabricated spectral content.
	{
		const int totalFrames = static_cast<int>(1.6f * kSr);
		std::vector<float> inL(static_cast<size_t>(totalFrames), 0.0f);
		std::vector<float> inR(static_cast<size_t>(totalFrames), 0.0f);
		for (int n = 0; n < totalFrames; ++n) {
			float t = static_cast<float>(n) / kSr;
			float env = smoothStep01(t / 0.02f);
			// Bass-free rich upper chord (440, 660, 1320, 3500 Hz). Zero content below 440 Hz.
			inL[static_cast<size_t>(n)] = env * (0.45f * std::sin(kTwoPiF * 440.0f * t)
				+ 0.35f * std::sin(kTwoPiF * 1320.0f * t)
				+ 0.25f * std::sin(kTwoPiF * 3500.0f * t));
			inR[static_cast<size_t>(n)] = env * (0.45f * std::sin(kTwoPiF * 660.0f * t)
				+ 0.35f * std::sin(kTwoPiF * 1320.0f * t + 1.1f)
				+ 0.25f * std::sin(kTwoPiF * 3500.0f * t + 0.7f));
		}
		FixtureResult bf = runStereoFixture(f, 2, 500, 1000, 500, 500, inL, inR, kBlock, kSr);
		float maxPull = 0.0f;
		float minSteadyRadius = 10.0f;
		for (size_t i = 0; i < bf.trace.size(); ++i) {
			maxPull = std::fmax(maxPull, bf.trace[i].bassPull);
			if (bf.trace[i].timeMs >= 100.0) {
				minSteadyRadius = std::fmin(minSteadyRadius, bf.trace[i].radius);
			}
		}
		CHECK_EQ_INT(bf.finalCounters.lowGateTransitions, 0, "Bass-free input never triggers low gate");
		CHECK(maxPull == 0.0f, "Bass-free input produces strictly 0.0 bass-driven pull in Black Hole");
		CHECK(minSteadyRadius >= 0.999f, "Bass-free Black Hole keeps full Spread radius without inward pull");

		// Spectral check: output contains real 440 Hz energy and no fabricated 85 Hz bass.
		float p440 = goertzelPower(bf.outL, 24000, 16384, 440.0f, kSr);
		float p85 = goertzelPower(bf.outL, 24000, 16384, 85.0f, kSr);
		CHECK(p440 > 1e-2f, "Bass-free Black Hole preserves real input spectrum (440 Hz)");
		CHECK(p85 < p440 * 1e-5f, "Bass-free Black Hole fabricates zero bass energy (85 Hz < -50 dB below 440 Hz)");
		CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/black_hole_bass_free.wav", bf.outL, bf.outR, 48000u),
			"Write black_hole_bass_free.wav");

		// Single-tone purity check across all three gestures (pure 500 Hz -> no synthesized noise at 5000 Hz).
		// Welch short-time PSD avoids random inter-grain phase cancellation while preserving spectral selectivity.
		std::vector<float> pure500(static_cast<size_t>(1.0f * kSr), 0.0f);
		for (size_t n = 0; n < pure500.size(); ++n) {
			pure500[n] = 0.7f * std::sin(kTwoPiF * 500.0f * static_cast<float>(n) / kSr);
		}
		for (int16_t g = 0; g < 3; ++g) {
			FixtureResult pr = runStereoFixture(f, g, 500, 750, 500, 500, pure500, pure500, kBlock, kSr);
			float pSig = welchGoertzelPower(pr.outL, 16000, 16384, 500.0f, kSr)
				+ welchGoertzelPower(pr.outR, 16000, 16384, 500.0f, kSr);
			float pOutOfBand = welchGoertzelPower(pr.outL, 16000, 16384, 5000.0f, kSr)
				+ welchGoertzelPower(pr.outR, 16000, 16384, 5000.0f, kSr);
			CHECK(pSig > 1e-2f, "Pure 500 Hz input produces real 500 Hz output");
			CHECK(pOutOfBand < pSig * 1e-5f, "No synthesized noise floor at 5000 Hz (< -50 dB below 500 Hz)");
		}
	}

	std::printf("  [Bands] holdoffTrans=%u lowTrans=%u midTrans=%u highTrans=%u (all exact 2, zero chatter)\n",
		hHoldoff.finalCounters.inputGateTransitions,
		hLow.finalCounters.lowGateTransitions,
		hMid.finalCounters.midGateTransitions,
		hHigh.finalCounters.highGateTransitions);
}

static void testGestureSwellReleaseTracesAndRenders(const _NT_factory* f) {
	ensureOutputDir();
	constexpr int kBlock = 64;
	constexpr float kSr = 48000.0f;

	// --- Fixture A: Fireworks — Central Ring -> Treble Swell Scatter -> Return to Ring ---
	std::vector<float> fwSwellInL(static_cast<size_t>(2.4f * kSr), 0.0f);
	std::vector<float> fwSwellInR(static_cast<size_t>(2.4f * kSr), 0.0f);
	for (size_t n = 0; n < fwSwellInL.size(); ++n) {
		float t = static_cast<float>(n) / kSr;
		float chordEnv = smoothStep01(t / 0.02f);
		float chord = chordEnv * (0.45f * std::sin(kTwoPiF * 330.0f * t) + 0.40f * std::sin(kTwoPiF * 495.0f * t));
		float trebleEnv = 0.0f;
		if (t >= 0.8f && t < 1.6f) {
			float up = smoothStep01((t - 0.8f) / 0.08f);
			float dn = smoothStep01((1.6f - t) / 0.08f);
			trebleEnv = (up < dn) ? up : dn;
		}
		float treble = trebleEnv * (0.38f * std::sin(kTwoPiF * 3600.0f * t) + 0.30f * std::sin(kTwoPiF * 5400.0f * t));
		fwSwellInL[n] = chord + treble;
		fwSwellInR[n] = chord + treble;
	}
	FixtureResult fwSwell = runStereoFixture(f, 0, 500, 750, 500, 500, fwSwellInL, fwSwellInR, kBlock, kSr);
	{
		float p1SideMax = 0.0f, p1RadMax = 0.0f;
		uint32_t p1MinAnchors = 999u, p2MinAnchors = 999u;
		float p2SideMean = 0.0f, p2RadPeak = 0.0f, p3SideMean = 0.0f;
		int p2Cnt = 0, p3Cnt = 0;
		float maxAbsPan = 0.0f;
		bool p2HighGateSeen = false;
		for (size_t i = 0; i < fwSwell.trace.size(); ++i) {
			const TraceRow& r = fwSwell.trace[i];
			maxAbsPan = std::fmax(maxAbsPan, r.maxGrainAbsPan);
			if (r.timeMs >= 150.0 && r.timeMs <= 750.0) {
				p1SideMax = std::fmax(p1SideMax, r.sideRms);
				p1RadMax = std::fmax(p1RadMax, r.radius);
				if (r.anchors < p1MinAnchors) p1MinAnchors = r.anchors;
			} else if (r.timeMs >= 950.0 && r.timeMs <= 1550.0) {
				p2SideMean += r.sideRms;
				p2RadPeak = std::fmax(p2RadPeak, r.radius);
				if (r.anchors < p2MinAnchors) p2MinAnchors = r.anchors;
				if (r.highGate) p2HighGateSeen = true;
				++p2Cnt;
			} else if (r.timeMs >= 2000.0 && r.timeMs <= 2350.0) {
				p3SideMean += r.sideRms;
				++p3Cnt;
			}
		}
		p2SideMean /= static_cast<float>(p2Cnt > 0 ? p2Cnt : 1);
		p3SideMean /= static_cast<float>(p3Cnt > 0 ? p3Cnt : 1);

		CHECK(p1MinAnchors >= 1u, "Fireworks Phase 1 holds protected central ring anchors");
		CHECK(p1SideMax < 1e-4f, "Fireworks Phase 1 central ring stays centered (side RMS ~ 0)");
		CHECK(p1RadMax == 0.0f, "Fireworks Phase 1 scatter radius is 0 before treble swell");
		CHECK(p2HighGateSeen, "Fireworks Phase 2 treble swell opens high-band gate");
		CHECK(p2MinAnchors >= 1u, "Fireworks Phase 2 preserves protected central ring anchors during scatter");
		CHECK(fwSwell.finalCounters.fireworksScatterCount >= 20u, "Fireworks treble swell emits outward spark grains");
		CHECK(p2SideMean > 0.06f, "Fireworks treble swell scatters measurable stereo side energy outward");
		CHECK(p2RadPeak > 0.45f && p2RadPeak <= 0.75f + 1e-5f, "Fireworks treble swell radius expands within Spread bound");
		CHECK(p3SideMean < 0.005f, "Fireworks returns cleanly to central ring after treble swell subsides");
		CHECK(maxAbsPan <= 0.75f + 1e-5f, "Fireworks max grain |pan| never exceeds Spread");

		CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/fireworks_treble_swell_trace.csv", fwSwell.trace),
			"Write fireworks_treble_swell_trace.csv");
		CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/fireworks_treble_swell.wav", fwSwell.outL, fwSwell.outR, 48000u),
			"Write fireworks_treble_swell.wav");
		std::printf("  [Fireworks Swell] p1Side=%.2e p2Side=%.4f p3Side=%.2e radPeak=%.3f sparks=%u anchors>=%u\n",
			p1SideMax, p2SideMean, p3SideMean, p2RadPeak, fwSwell.finalCounters.fireworksScatterCount, p2MinAnchors);
	}

	// --- Fixture B: Fireworks — Held Ring -> Documented Qualified Release Scatter (ZERO treble) ---
	std::vector<float> fwRelInL(static_cast<size_t>(3.0f * kSr), 0.0f);
	std::vector<float> fwRelInR(static_cast<size_t>(3.0f * kSr), 0.0f);
	for (size_t n = 0; n < fwRelInL.size(); ++n) {
		float t = static_cast<float>(n) / kSr;
		float env = 0.0f;
		if (t < 0.90f) {
			env = smoothStep01(t / 0.02f);
		} else if (t < 0.905f) {
			env = 1.0f - smoothStep01((t - 0.90f) / 0.005f);
		}
		// Pure mid-band pitched chord (293.66 Hz + 440 Hz), zero treble energy.
		float s = env * (0.48f * std::sin(kTwoPiF * 293.66f * t) + 0.48f * std::sin(kTwoPiF * 440.0f * t));
		fwRelInL[n] = s;
		fwRelInR[n] = s;
	}
	FixtureResult fwRel = runStereoFixture(f, 0, 500, 750, 500, 500, fwRelInL, fwRelInR, kBlock, kSr);
	{
		float p1SideMax = 0.0f, p2SidePeak = 0.0f, p2RadPeak = 0.0f, p3Peak = 0.0f, maxAbsPan = 0.0f;
		int highGateHits = 0;
		for (size_t i = 0; i < fwRel.trace.size(); ++i) {
			const TraceRow& r = fwRel.trace[i];
			maxAbsPan = std::fmax(maxAbsPan, r.maxGrainAbsPan);
			if (r.highGate) ++highGateHits;
			if (r.timeMs >= 150.0 && r.timeMs <= 850.0) {
				p1SideMax = std::fmax(p1SideMax, r.sideRms);
			} else if (r.timeMs >= 910.0 && r.timeMs <= 1600.0) {
				p2SidePeak = std::fmax(p2SidePeak, r.sideRms);
				p2RadPeak = std::fmax(p2RadPeak, r.radius);
			} else if (r.timeMs >= 2400.0) {
				p3Peak = std::fmax(p3Peak, r.outPeak);
			}
		}
		// Verify release sparks contain the real 440 Hz ring chord pitch (not fabricated noise).
		float relP440 = welchGoertzelPower(fwRel.outL, static_cast<int>(0.93f * kSr), 8192, 440.0f, kSr)
			+ welchGoertzelPower(fwRel.outR, static_cast<int>(0.93f * kSr), 8192, 440.0f, kSr);
		float relP4000 = welchGoertzelPower(fwRel.outL, static_cast<int>(0.93f * kSr), 8192, 4000.0f, kSr)
			+ welchGoertzelPower(fwRel.outR, static_cast<int>(0.93f * kSr), 8192, 4000.0f, kSr);

		CHECK_EQ_INT(highGateHits, 0, "Fireworks qualified release fixture has zero high-band gate hits");
		CHECK(p1SideMax < 1e-4f, "Fireworks held ring stays centered before release");
		CHECK_EQ_INT(fwRel.finalCounters.fireworksReleaseCount, 1, "Held ring triggers exactly 1 qualified release");
		CHECK(fwRel.finalCounters.fireworksScatterCount >= 10u, "Qualified release emits outward spark burst");
		CHECK(p2SidePeak > 0.08f, "Qualified release sparks produce strong outward stereo side energy");
		CHECK(p2RadPeak > 0.50f && p2RadPeak <= 0.75f + 1e-5f, "Qualified release scatter radius stays within Spread");
		CHECK(relP440 > 1e-3f && relP4000 < relP440 * 1e-3f, "Qualified release sparks carry real held-ring pitch (440 Hz), not synthesized noise");
		CHECK(p3Peak == 0.0f && fwRel.finalCounters.sounding == 0u, "Qualified release settles to exact silence");
		CHECK(maxAbsPan <= 0.75f + 1e-5f, "Qualified release grain |pan| bounded by Spread");

		CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/fireworks_qualified_release_trace.csv", fwRel.trace),
			"Write fireworks_qualified_release_trace.csv");
		CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/fireworks_qualified_release.wav", fwRel.outL, fwRel.outR, 48000u),
			"Write fireworks_qualified_release.wav");
		std::printf("  [Fireworks Release] p1Side=%.2e p2SidePeak=%.4f radPeak=%.3f relCount=%u sparks=%u\n",
			p1SideMax, p2SidePeak, p2RadPeak, fwRel.finalCounters.fireworksReleaseCount, fwRel.finalCounters.fireworksScatterCount);
	}

	// --- Fixture C: Vortex — Continuous Orbit -> Mid-Band Acceleration -> Smooth Coasting Release ---
	std::vector<float> vxInL(static_cast<size_t>(3.6f * kSr), 0.0f);
	std::vector<float> vxInR(static_cast<size_t>(3.6f * kSr), 0.0f);
	for (size_t n = 0; n < vxInL.size(); ++n) {
		float t = static_cast<float>(n) / kSr;
		float carrierEnv = (t < 3.2f) ? smoothStep01(t / 0.02f) : (1.0f - smoothStep01((t - 3.2f) / 0.02f));
		// Low + high carrier keeps inputActive == 1 while midGate == 0.
		float carrier = carrierEnv * (0.40f * std::sin(kTwoPiF * 130.0f * t) + 0.36f * std::sin(kTwoPiF * 3400.0f * t));
		float midEnv = 0.0f;
		if (t >= 1.0f && t < 2.0f) {
			float up = smoothStep01((t - 1.0f) / 0.08f);
			float dn = smoothStep01((2.0f - t) / 0.08f);
			midEnv = (up < dn) ? up : dn;
		}
		float midSwell = midEnv * (0.65f * std::sin(kTwoPiF * 650.0f * t) + 0.55f * std::sin(kTwoPiF * 980.0f * t));
		vxInL[n] = carrier + midSwell;
		vxInR[n] = carrier + midSwell;
	}
	FixtureResult vx = runStereoFixture(f, 1, 500, 750, 500, 500, vxInL, vxInR, kBlock, kSr);
	{
		float p1RateSum = 0.0f; int p1Cnt = 0;
		float p1MinBal = 1.0f, p1MaxBal = -1.0f;
		float p2RatePeak = 0.0f;
		double midCloseTimeMs = -1.0;
		float coastEarlyRate = 0.0f, coastLateRate = 0.0f;
		float maxAbsPan = 0.0f, maxRad = 0.0f;
		bool midGateOpened = false;
		bool coastMonotonic = true;
		float prevCoastRate = 1e9f;
		for (size_t i = 0; i < vx.trace.size(); ++i) {
			const TraceRow& r = vx.trace[i];
			maxAbsPan = std::fmax(maxAbsPan, r.maxGrainAbsPan);
			maxRad = std::fmax(maxRad, r.radius);
			if (r.timeMs >= 150.0 && r.timeMs <= 950.0) {
				p1RateSum += r.orbitRateHz;
				++p1Cnt;
				p1MinBal = std::fmin(p1MinBal, r.lrBalance);
				p1MaxBal = std::fmax(p1MaxBal, r.lrBalance);
			} else if (r.timeMs >= 1100.0 && r.timeMs <= 1950.0) {
				if (r.midGate) midGateOpened = true;
				p2RatePeak = std::fmax(p2RatePeak, r.orbitRateHz);
			} else if (r.timeMs >= 1950.0 && r.timeMs <= 3150.0) {
				if (midGateOpened && midCloseTimeMs < 0.0 && !r.midGate) {
					midCloseTimeMs = r.timeMs;
				}
				if (midCloseTimeMs >= 0.0 && !r.midGate) {
					if (r.orbitRateHz > prevCoastRate + 1e-3f) {
						coastMonotonic = false;
					}
					prevCoastRate = r.orbitRateHz;
					double dtCoast = r.timeMs - midCloseTimeMs;
					if (dtCoast >= 150.0 && coastEarlyRate == 0.0f) coastEarlyRate = r.orbitRateHz;
					if (dtCoast >= 950.0 && coastLateRate == 0.0f) coastLateRate = r.orbitRateHz;
				}
			}
		}
		float p1RateMean = p1RateSum / static_cast<float>(p1Cnt > 0 ? p1Cnt : 1);

		CHECK(p1MinBal < -0.25f && p1MaxBal > 0.25f, "Vortex Phase 1 runs continuous stereo L/R orbit");
		CHECK(midGateOpened && midCloseTimeMs > 0.0, "Vortex Phase 2 mid-band swell opens and later releases mid gate");
		CHECK(p2RatePeak > p1RateMean * 2.5f, "Vortex orbit accelerates strongly (>2.5x) on mid-band swell");
		CHECK(coastEarlyRate > p1RateMean * 1.6f, "Vortex coasts smoothly after release (still elevated 150 ms post-close)");
		CHECK(coastLateRate < coastEarlyRate * 0.70f && coastLateRate >= p1RateMean * 0.90f,
			"Vortex coasts gradually back toward base cruising rate");
		CHECK(coastMonotonic, "Vortex coasting deceleration is smooth and monotonic");
		CHECK(maxRad <= 0.75f + 1e-5f && maxAbsPan <= 0.75f + 1e-5f, "Vortex orbit radius and grain |pan| bounded by Spread");

		CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/vortex_mid_orbit_trace.csv", vx.trace),
			"Write vortex_mid_orbit_trace.csv");
		CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/vortex_mid_orbit.wav", vx.outL, vx.outR, 48000u),
			"Write vortex_mid_orbit.wav");
		std::printf("  [Vortex Orbit] baseRate=%.2f Hz peakRate=%.2f Hz coastEarly=%.2f Hz coastLate=%.2f Hz bal=[%.2f, %.2f]\n",
			p1RateMean, p2RatePeak, coastEarlyRate, coastLateRate, p1MinBal, p1MaxBal);
	}

	// --- Fixture D: Black Hole — Wide Field -> Bass Swell Inward Pull -> Falling Bass Release Fragments ---
	std::vector<float> bhInL(static_cast<size_t>(3.4f * kSr), 0.0f);
	std::vector<float> bhInR(static_cast<size_t>(3.4f * kSr), 0.0f);
	for (size_t n = 0; n < bhInL.size(); ++n) {
		float t = static_cast<float>(n) / kSr;
		float upperEnv = 0.0f;
		if (t < 1.80f) {
			upperEnv = smoothStep01(t / 0.02f);
		} else if (t < 1.82f) {
			upperEnv = 1.0f - smoothStep01((t - 1.80f) / 0.02f);
		}
		float bassEnv = 0.0f;
		if (t >= 0.80f && t < 1.80f) {
			float up = smoothStep01((t - 0.80f) / 0.06f);
			float dn = smoothStep01((1.80f - t) / 0.06f);
			bassEnv = (up < dn) ? up : dn;
		}
		float bass = bassEnv * 1.15f * std::sin(kTwoPiF * 85.0f * t);
		bhInL[n] = upperEnv * 0.55f * std::sin(kTwoPiF * 660.0f * t) + bass;
		bhInR[n] = upperEnv * 0.55f * std::sin(kTwoPiF * 880.0f * t) + bass;
	}
	FixtureResult bh = runStereoFixture(f, 2, 500, 750, 500, 500, bhInL, bhInR, kBlock, kSr);
	{
		float p1RadMin = 10.0f, p1PullMax = 0.0f, p1RatioSum = 0.0f; int p1Cnt = 0;
		float p2RadMin = 10.0f, p2PullPeak = 0.0f, p2RatioSum = 0.0f; int p2Cnt = 0;
		float p3RadPeak = 0.0f, p3SidePeak = 0.0f, p4Peak = 0.0f, maxAbsPan = 0.0f;
		for (size_t i = 0; i < bh.trace.size(); ++i) {
			const TraceRow& r = bh.trace[i];
			maxAbsPan = std::fmax(maxAbsPan, r.maxGrainAbsPan);
			if (r.timeMs >= 150.0 && r.timeMs <= 750.0) {
				p1RadMin = std::fmin(p1RadMin, r.radius);
				p1PullMax = std::fmax(p1PullMax, r.bassPull);
				p1RatioSum += r.sideMidRatio;
				++p1Cnt;
			} else if (r.timeMs >= 1000.0 && r.timeMs <= 1650.0) {
				p2RadMin = std::fmin(p2RadMin, r.radius);
				p2PullPeak = std::fmax(p2PullPeak, r.bassPull);
				p2RatioSum += r.sideMidRatio;
				++p2Cnt;
			} else if (r.timeMs >= 1820.0 && r.timeMs <= 2450.0) {
				p3RadPeak = std::fmax(p3RadPeak, r.radius);
				p3SidePeak = std::fmax(p3SidePeak, r.sideRms);
			} else if (r.timeMs >= 2900.0) {
				p4Peak = std::fmax(p4Peak, r.outPeak);
			}
		}
		float p1RatioMean = p1RatioSum / static_cast<float>(p1Cnt > 0 ? p1Cnt : 1);
		float p2RatioMean = p2RatioSum / static_cast<float>(p2Cnt > 0 ? p2Cnt : 1);

		CHECK(p1PullMax == 0.0f, "Black Hole Phase 1 (bass-free) has 0.0 bass pull");
		CHECK(p1RadMin >= 0.749f, "Black Hole Phase 1 holds full Spread radius");
		CHECK(p2PullPeak > 0.70f, "Black Hole Phase 2 bass swell drives strong gravitational pull");
		CHECK(p2RadMin < 0.25f, "Black Hole Phase 2 shrinks stereo radius sharply inward");
		CHECK(p2RatioMean < p1RatioMean * 0.45f, "Black Hole Phase 2 narrows stereo field (side/mid ratio drops >55%)");
		CHECK_EQ_INT(bh.finalCounters.blackHoleEscapeCount, 5, "Black Hole releases 5 escaping fragments as bass falls");
		CHECK(p3RadPeak > 0.55f && p3RadPeak <= 0.75f + 1e-5f, "Black Hole escape fragments rebound radius within Spread");
		CHECK(p3SidePeak > 0.04f, "Black Hole escape fragments produce measurable stereo side energy");
		CHECK(p4Peak == 0.0f && bh.finalCounters.sounding == 0u, "Black Hole settles to exact silence after escape");
		CHECK(maxAbsPan <= 0.75f + 1e-5f, "Black Hole grain |pan| bounded by Spread throughout");

		CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/black_hole_bass_pull_trace.csv", bh.trace),
			"Write black_hole_bass_pull_trace.csv");
		CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/black_hole_bass_pull.wav", bh.outL, bh.outR, 48000u),
			"Write black_hole_bass_pull.wav");
		std::printf("  [Black Hole] p1Rad=%.3f p1S/M=%.3f -> p2Rad=%.3f p2S/M=%.3f pull=%.3f -> escape=%u p3Rad=%.3f p3Side=%.4f\n",
			p1RadMin, p1RatioMean, p2RadMin, p2RatioMean, p2PullPeak, bh.finalCounters.blackHoleEscapeCount, p3RadPeak, p3SidePeak);
	}

	// --- Fixture E: Spread bounds stereo radius across ALL THREE gestures (0%, 35%, 100%) ---
	{
		const int16_t spreadValues[3] = { 0, 350, 1000 };
		const std::vector<float>* inputsL[3] = { &fwSwellInL, &vxInL, &bhInL };
		const std::vector<float>* inputsR[3] = { &fwSwellInR, &vxInR, &bhInR };
		const char* wav35Names[3] = { "fireworks_spread35.wav", "vortex_spread35.wav", "black_hole_spread35.wav" };
		std::vector<TraceRow> spread35SampleTrace;

		for (int16_t g = 0; g < 3; ++g) {
			float peakRad[3] = { 0.0f, 0.0f, 0.0f };
			float peakSide[3] = { 0.0f, 0.0f, 0.0f };
			for (int sIdx = 0; sIdx < 3; ++sIdx) {
				const float spreadF = static_cast<float>(spreadValues[sIdx]) * 0.001f;
				FixtureResult r = runStereoFixture(f, g, 500, spreadValues[sIdx], 500, 500, *inputsL[g], *inputsR[g], kBlock, kSr);
				float maxRad = 0.0f, maxPan = 0.0f, maxSide = 0.0f, maxLRDiff = 0.0f;
				for (size_t i = 0; i < r.trace.size(); ++i) {
					maxRad = std::fmax(maxRad, r.trace[i].radius);
					maxPan = std::fmax(maxPan, r.trace[i].maxGrainAbsPan);
					maxSide = std::fmax(maxSide, r.trace[i].sideRms);
				}
				for (size_t i = 0; i < r.outL.size(); ++i) {
					maxLRDiff = std::fmax(maxLRDiff, std::fabs(r.outL[i] - r.outR[i]));
				}
				CHECK(maxRad <= spreadF + 1e-5f, "Spread bounds gestureRadius at every block");
				CHECK(maxPan <= spreadF + 1e-5f, "Spread bounds maxGrainAbsPan at every block");
				if (spreadValues[sIdx] == 0) {
					CHECK(maxLRDiff < 1e-6f, "Spread=0 collapses stereo output identically to centre in every gesture");
				}
				if (spreadValues[sIdx] == 350) {
					CHECK(writeStereoWav16(std::string(kRenderOutDir) + "/" + wav35Names[g], r.outL, r.outR, 48000u),
						"Write Spread=35% comparison WAV render");
					if (g == 1) spread35SampleTrace = r.trace;
				}
				peakRad[sIdx] = maxRad;
				peakSide[sIdx] = maxSide;
			}
			CHECK(peakRad[0] == 0.0f && peakRad[1] > 0.20f && peakRad[1] <= 0.35f + 1e-5f && peakRad[2] > 0.70f,
				"Peak gestureRadius scales strictly monotonically with Spread (0% < 35% < 100%)");
			CHECK(peakSide[0] < 1e-6f && peakSide[1] > 0.02f && peakSide[2] > peakSide[1] * 1.5f,
				"Peak stereo side RMS scales strictly monotonically with Spread (0% < 35% < 100%)");
			std::printf("  [Spread Bound g=%d] rad=(%.3f, %.3f, %.3f) side=(%.2e, %.4f, %.4f)\n",
				g, peakRad[0], peakRad[1], peakRad[2], peakSide[0], peakSide[1], peakSide[2]);
		}
		CHECK(writeTraceCsv(std::string(kRenderOutDir) + "/spread_bounds_trace.csv", spread35SampleTrace),
			"Write spread_bounds_trace.csv");
	}
}

// --- Shared K-weighted loudness & static brightness-only tilt foil helpers ---
struct Biquad2 {
	double b0, b1, b2, a1, a2;
	double z1, z2;
	Biquad2() : b0(1.0), b1(0.0), b2(0.0), a1(0.0), a2(0.0), z1(0.0), z2(0.0) {}
	float process(float x) {
		double dx = static_cast<double>(x);
		double y = b0 * dx + z1;
		z1 = b1 * dx - a1 * y + z2;
		z2 = b2 * dx - a2 * y;
		return static_cast<float>(y);
	}
};

// ITU-R BS.1770-4 K-weighting filter at 48 kHz (pre-filter high-shelf + RLB high-pass).
struct KWeightFilter {
	Biquad2 shelf;
	Biquad2 rlb;
	KWeightFilter() {
		// Exact BS.1770-4 48 kHz coefficients
		shelf.b0 = 1.53512485958697;
		shelf.b1 = -2.69169618940638;
		shelf.b2 = 1.19839281085285;
		shelf.a1 = -1.69065929318241;
		shelf.a2 = 0.73248077421585;

		rlb.b0 = 1.0;
		rlb.b1 = -2.0;
		rlb.b2 = 1.0;
		rlb.a1 = -1.99004745483398;
		rlb.a2 = 0.99007225036621;
	}
	float process(float x) {
		return rlb.process(shelf.process(x));
	}
};

static float computeKWeightedActiveRms(const std::vector<float>& L, const std::vector<float>& R) {
	if (L.empty() || L.size() != R.size()) return 0.0f;
	KWeightFilter kwL, kwR;
	std::vector<float> p(L.size(), 0.0f);
	float peakP = 0.0f;
	for (size_t i = 0; i < L.size(); ++i) {
		float kl = kwL.process(L[i]);
		float kr = kwR.process(R[i]);
		float pw = 0.5f * (kl * kl + kr * kr);
		p[i] = pw;
		if (pw > peakP) peakP = pw;
	}
	if (peakP <= 1e-12f) return 0.0f;
	// Active gate: frames with short-window power above -35 dB relative to peak.
	const float gateP = peakP * 3.1622776e-4f;
	double sum = 0.0;
	size_t count = 0;
	for (size_t i = 0; i < p.size(); ++i) {
		if (p[i] >= gateP) {
			sum += static_cast<double>(p[i]);
			++count;
		}
	}
	return count > 0 ? static_cast<float>(std::sqrt(sum / static_cast<double>(count))) : 0.0f;
}

static void applyStaticBrightnessFoil(
	const std::vector<float>& inL,
	const std::vector<float>& inR,
	float tiltGainHigh,
	float tiltGainLow,
	float sr,
	std::vector<float>& outL,
	std::vector<float>& outR)
{
	// Static 1st-order complementary tilt filter at 900 Hz (time-invariant EQ foil).
	const float alpha = 1.0f - std::exp(-kTwoPiF * 900.0f / sr);
	outL.resize(inL.size(), 0.0f);
	outR.resize(inR.size(), 0.0f);
	float lpL = 0.0f, lpR = 0.0f;
	for (size_t i = 0; i < inL.size(); ++i) {
		lpL += alpha * (inL[i] - lpL);
		lpR += alpha * (inR[i] - lpR);
		float hpL = inL[i] - lpL;
		float hpR = inR[i] - lpR;
		outL[i] = lpL * tiltGainLow + hpL * tiltGainHigh;
		outR[i] = lpR * tiltGainLow + hpR * tiltGainHigh;
	}
}

static float computeBandEnergyRatio(const std::vector<float>& L, const std::vector<float>& R, size_t start, size_t end, float sr) {
	if (end > L.size()) end = L.size();
	if (start >= end) return 0.0f;
	const float alpha = 1.0f - std::exp(-kTwoPiF * 900.0f / sr);
	float lpL = 0.0f, lpR = 0.0f;
	double eLow = 0.0, eHigh = 0.0;
	for (size_t i = 0; i < end; ++i) {
		lpL += alpha * (L[i] - lpL);
		lpR += alpha * (R[i] - lpR);
		if (i >= start) {
			float hpL = L[i] - lpL;
			float hpR = R[i] - lpR;
			eLow += static_cast<double>(lpL * lpL + lpR * lpR);
			eHigh += static_cast<double>(hpL * hpL + hpR * hpR);
		}
	}
	return static_cast<float>(eHigh / (eLow + 1e-12));
}

static void matchFoilToTarget(
	const std::vector<float>& baseL,
	const std::vector<float>& baseR,
	const std::vector<float>& targetL,
	const std::vector<float>& targetR,
	float sr,
	std::vector<float>& foilL,
	std::vector<float>& foilR)
{
	const float targetHiLo = computeBandEnergyRatio(targetL, targetR, 0, targetL.size(), sr);
	const float baseHiLo = computeBandEnergyRatio(baseL, baseR, 0, baseL.size(), sr);
	float ratio = std::sqrt((targetHiLo + 1e-9f) / (baseHiLo + 1e-9f));
	if (ratio < 0.15f) ratio = 0.15f;
	if (ratio > 6.0f) ratio = 6.0f;
	applyStaticBrightnessFoil(baseL, baseR, ratio, 1.0f / ratio, sr, foilL, foilR);
	// Match K-weighted active loudness to target.
	const float targetKw = computeKWeightedActiveRms(targetL, targetR);
	const float foilKw = computeKWeightedActiveRms(foilL, foilR);
	const float gain = (foilKw > 1e-9f) ? (targetKw / foilKw) : 1.0f;
	for (size_t i = 0; i < foilL.size(); ++i) {
		foilL[i] *= gain;
		foilR[i] *= gain;
	}
}

static void testControlsAndClickFreeTransitions(const _NT_factory* f) {
	constexpr int kBlock = 64;
	constexpr float kSr = 48000.0f;

	// --- 1. Spread minimum collapses live wide stereo image to centre (dynamic sweep 100% -> 0%) ---
	{
		for (int16_t g = 0; g < 3; ++g) {
			PluginInstance inst;
			CHECK(inst.init(f), "Construct instance for Spread collapse sweep");
			inst.setParam(3, 1);    // Replace L
			inst.setParam(5, 1);    // Replace R
			inst.setParam(6, g);    // Gesture
			inst.setParam(7, 500);  // Speed
			inst.setParam(8, 1000); // Spread = 100%
			inst.setParam(9, 500);  // Size
			inst.setParam(10, 500); // Decay

			const int totalBlocks = static_cast<int>(1.0f * kSr) / kBlock; // 1.0 s
			const int collapseBlock = totalBlocks / 3;                     // Drop Spread to 0 at 333 ms
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			float preSideRms = 0.0f, postSidePeak = 0.0f, postMidRms = 0.0f;
			int preCnt = 0, postCnt = 0;

			for (int b = 0; b < totalBlocks; ++b) {
				if (b == collapseBlock) {
					inst.setParam(8, 0); // Instantaneous Spread -> 0%
				}
				std::fill(buses.begin(), buses.end(), 0.0f);
				float* inL = &buses[0 * kBlock];
				float* inR = &buses[1 * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					float t = static_cast<float>(b * kBlock + i) / kSr;
					// Wide stereo signal (decorrelated L/R + treble shimmer)
					inL[i] = 0.55f * std::sin(kTwoPiF * 440.0f * t) + 0.30f * std::sin(kTwoPiF * 3400.0f * t);
					inR[i] = 0.55f * std::sin(kTwoPiF * 660.0f * t) + 0.30f * std::sin(kTwoPiF * 4100.0f * t);
				}
				inst.stepBlock(buses, kBlock);
				const float* outL = &buses[(13 - 1) * kBlock];
				const float* outR = &buses[(14 - 1) * kBlock];
				double s2 = 0.0, m2 = 0.0;
				for (int i = 0; i < kBlock; ++i) {
					float m = 0.5f * (outL[i] + outR[i]);
					float s = 0.5f * (outL[i] - outR[i]);
					m2 += static_cast<double>(m * m);
					s2 += static_cast<double>(s * s);
				}
				float blockSide = static_cast<float>(std::sqrt(s2 / kBlock));
				float blockMid = static_cast<float>(std::sqrt(m2 / kBlock));
				if (b >= collapseBlock - 180 && b < collapseBlock) {
					preSideRms += blockSide;
					++preCnt;
				} else if (b >= collapseBlock + 120) {
					// >160 ms after setting Spread=0: smoother has settled to exact 0.0f
					if (blockSide > postSidePeak) postSidePeak = blockSide;
					postMidRms += blockMid;
					++postCnt;
				}
			}
			preSideRms /= static_cast<float>(preCnt > 0 ? preCnt : 1);
			postMidRms /= static_cast<float>(postCnt > 0 ? postCnt : 1);
			CHECK(preSideRms > 0.08f, "Spread=100% produces strong stereo side image before collapse");
			CHECK(postMidRms > 0.15f, "Spread=0% keeps non-silent centered mid signal");
			CHECK(postSidePeak < 1e-6f, "Spread=0% collapses stereo side channel to near zero");
		}
	}

	// --- 2. Speed changes motion rate WITHOUT transposing grain pitch ---
	{
		// (a) Pure 440 Hz sine pitch-invariance across Speed = 10%, 50%, 90% in ALL 3 gestures.
		const size_t sineLen = static_cast<size_t>(1.6f * kSr);
		std::vector<float> sine440(sineLen, 0.0f);
		for (size_t n = 0; n < sineLen; ++n) {
			float t = static_cast<float>(n) / kSr;
			sine440[n] = smoothStep01(t / 0.02f) * 0.75f * std::sin(kTwoPiF * 440.0f * t);
		}
		const int16_t speeds[3] = { 100, 500, 900 };
		float worstPeakDriftHz = 0.0f;
		float worstSpuriousDb = -120.0f;

		for (int16_t g = 0; g < 3; ++g) {
			for (int si = 0; si < 3; ++si) {
				FixtureResult r = runStereoFixture(f, g, speeds[si], 750, 500, 500, sine440, sine440, kBlock, kSr);
				// Use mono sum M = 0.5*(L+R) to cancel stereo pan AM sidebands and inspect true grain carrier pitch.
				std::vector<float> mono(r.outL.size(), 0.0f);
				for (size_t i = 0; i < mono.size(); ++i) {
					mono[i] = 0.5f * (r.outL[i] + r.outR[i]);
				}
				float bestFreq = 0.0f;
				float bestPow = -1.0f;
				for (int fHz = 360; fHz <= 520; fHz += 2) {
					float pw = welchGoertzelPower(mono, 16384, 32768, static_cast<float>(fHz), kSr, 4096);
					if (pw > bestPow) {
						bestPow = pw;
						bestFreq = static_cast<float>(fHz);
					}
				}
				float drift = std::fabs(bestFreq - 440.0f);
				if (drift > worstPeakDriftHz) worstPeakDriftHz = drift;
				CHECK(drift <= 2.0f, "Speed does not transpose grain pitch (440 Hz spectral peak stays put)");
				CHECK(bestPow > 1e-2f, "440 Hz sine output has strong fundamental power");

				const float offFreqs[5] = { 220.0f, 330.0f, 550.0f, 660.0f, 880.0f };
				for (int fi = 0; fi < 5; ++fi) {
					float pOff = welchGoertzelPower(mono, 16384, 32768, offFreqs[fi], kSr, 4096);
					float db = 10.0f * std::log10((pOff + 1e-18f) / (bestPow + 1e-18f));
					if (db > worstSpuriousDb) worstSpuriousDb = db;
					CHECK(db < -35.0f, "No transposed pitch sidebands at other frequencies (< -35 dB)");
				}
			}
		}

		// (b) Vortex orbit rate scales strongly with Speed (10% < 50% < 90%).
		// Use a 3.2 s 3200 Hz carrier (above mid band so midGate == 0, >4 cycles/64-frame block for clean L/R balance).
		const size_t vxLen = static_cast<size_t>(3.2f * kSr);
		std::vector<float> hiCarrier(vxLen, 0.0f);
		for (size_t n = 0; n < vxLen; ++n) {
			float t = static_cast<float>(n) / kSr;
			hiCarrier[n] = smoothStep01(t / 0.02f) * 0.65f * std::sin(kTwoPiF * 3200.0f * t);
		}
		float vxRates[3] = { 0.0f, 0.0f, 0.0f };
		int vxCrossings[3] = { 0, 0, 0 };
		for (int si = 0; si < 3; ++si) {
			FixtureResult r = runStereoFixture(f, 1, speeds[si], 850, 500, 500, hiCarrier, hiCarrier, kBlock, kSr);
			float rateSum = 0.0f;
			int cnt = 0;
			int prevSign = 0;
			for (size_t i = 0; i < r.trace.size(); ++i) {
				if (r.trace[i].timeMs >= 200.0 && r.trace[i].timeMs <= 3100.0) {
					rateSum += r.trace[i].orbitRateHz;
					++cnt;
					int sgn = (r.trace[i].lrBalance > 0.05f) ? 1 : ((r.trace[i].lrBalance < -0.05f) ? -1 : prevSign);
					if (prevSign != 0 && sgn != prevSign) {
						++vxCrossings[si];
					}
					if (sgn != 0) prevSign = sgn;
				}
			}
			vxRates[si] = rateSum / static_cast<float>(cnt > 0 ? cnt : 1);
		}
		CHECK(vxRates[0] < vxRates[1] && vxRates[1] < vxRates[2] && vxRates[2] > vxRates[0] * 2.2f,
			"Vortex orbit rate increases monotonically (>2.2x) with Speed");
		CHECK(vxCrossings[0] < vxCrossings[1] && vxCrossings[1] < vxCrossings[2] && vxCrossings[2] >= vxCrossings[0] * 2,
			"Vortex observable L/R pan zero-crossings increase monotonically (>=2x) with Speed");

		// (c) Fireworks scatter motion rate scales strongly with Speed (10% < 50% < 90%).
		std::vector<float> fwHi(static_cast<size_t>(1.4f * kSr), 0.0f);
		for (size_t n = 0; n < fwHi.size(); ++n) {
			float t = static_cast<float>(n) / kSr;
			fwHi[n] = smoothStep01(t / 0.02f) * (0.40f * std::sin(kTwoPiF * 440.0f * t) + 0.45f * std::sin(kTwoPiF * 3800.0f * t));
		}
		uint32_t fwSparks[3] = { 0u, 0u, 0u };
		for (int si = 0; si < 3; ++si) {
			FixtureResult r = runStereoFixture(f, 0, speeds[si], 750, 500, 500, fwHi, fwHi, kBlock, kSr);
			fwSparks[si] = r.finalCounters.fireworksScatterCount;
		}
		CHECK(fwSparks[0] < fwSparks[1] && fwSparks[1] < fwSparks[2] && fwSparks[2] >= fwSparks[0] * 2u,
			"Fireworks spark scatter rate increases monotonically (>=2x) with Speed");

		std::printf("  [Speed] pitchDrift<=%.1f Hz spurious<=%.1f dB | Vortex=(%.2f, %.2f, %.2f Hz; xings=%d,%d,%d) | FW sparks=(%u,%u,%u)\n",
			worstPeakDriftHz, worstSpuriousDb,
			vxRates[0], vxRates[1], vxRates[2], vxCrossings[0], vxCrossings[1], vxCrossings[2],
			fwSparks[0], fwSparks[1], fwSparks[2]);
	}

	// --- 3. Size couples attack/body weighting with fragment timing, differing from matched-loudness brightness-only foil ---
	{
		// Struck metallic chime fixture: 4 strikes (0.05s, 0.70s, 1.35s, 2.00s) with crisp high contact transient + warm lower body.
		const size_t chimeLen = static_cast<size_t>(2.8f * kSr);
		std::vector<float> chimeL(chimeLen, 0.0f), chimeR(chimeLen, 0.0f);
		const float strikeTimes[4] = { 0.05f, 0.70f, 1.35f, 2.00f };
		for (size_t n = 0; n < chimeLen; ++n) {
			float t = static_cast<float>(n) / kSr;
			float l = 0.0f, r = 0.0f;
			for (int k = 0; k < 4; ++k) {
				float dt = t - strikeTimes[k];
				if (dt >= 0.0f && dt < 0.45f) {
					float envAtk = smoothStep01(dt / 0.002f) * std::exp(-dt / 0.022f);
					float envBod = smoothStep01(dt / 0.008f) * std::exp(-dt / 0.160f);
					float contact = envAtk * (0.55f * std::sin(kTwoPiF * 3400.0f * dt) + 0.40f * std::sin(kTwoPiF * 4850.0f * dt));
					float bodyL = envBod * (0.48f * std::sin(kTwoPiF * 220.0f * dt) + 0.36f * std::sin(kTwoPiF * 440.0f * dt));
					float bodyR = envBod * (0.48f * std::sin(kTwoPiF * 221.5f * dt) + 0.36f * std::sin(kTwoPiF * 442.0f * dt));
					l += contact + bodyL;
					r += contact * 0.95f + bodyR;
				}
			}
			chimeL[n] = l;
			chimeR[n] = r;
		}

		FixtureResult szSmall = runStereoFixture(f, 0, 500, 750, 100, 500, chimeL, chimeR, kBlock, kSr);
		FixtureResult szMid   = runStereoFixture(f, 0, 500, 750, 500, 500, chimeL, chimeR, kBlock, kSr);
		FixtureResult szLarge = runStereoFixture(f, 0, 500, 750, 900, 500, chimeL, chimeR, kBlock, kSr);

		// Construct matched-loudness brightness-only foils from Size=50% matched to Size=10% and Size=90%.
		std::vector<float> foilBrightL, foilBrightR, foilDarkL, foilDarkR;
		matchFoilToTarget(szMid.outL, szMid.outR, szSmall.outL, szSmall.outR, kSr, foilBrightL, foilBrightR);
		matchFoilToTarget(szMid.outL, szMid.outR, szLarge.outL, szLarge.outR, kSr, foilDarkL, foilDarkR);

		// Measure early-attack (0..35 ms) vs sustained-body (45..200 ms) energy ratio across strikes,
		// AND early-vs-late high/low spectral contrast (dynamic vs static tilt!).
		auto measureAttackBodyRatio = [&](const std::vector<float>& L, const std::vector<float>& R) -> float {
			double eEarly = 0.0, eBody = 0.0;
			for (int k = 0; k < 4; ++k) {
				size_t s0 = static_cast<size_t>((strikeTimes[k] + 0.002f) * kSr);
				size_t s1 = static_cast<size_t>((strikeTimes[k] + 0.038f) * kSr);
				size_t b0 = static_cast<size_t>((strikeTimes[k] + 0.055f) * kSr);
				size_t b1 = static_cast<size_t>((strikeTimes[k] + 0.220f) * kSr);
				for (size_t i = s0; i < s1 && i < L.size(); ++i) eEarly += static_cast<double>(L[i] * L[i] + R[i] * R[i]);
				for (size_t i = b0; i < b1 && i < L.size(); ++i) eBody += static_cast<double>(L[i] * L[i] + R[i] * R[i]);
			}
			return static_cast<float>(eEarly / (eBody + 1e-12));
		};

		float abSmall = measureAttackBodyRatio(szSmall.outL, szSmall.outR);
		float abMid   = measureAttackBodyRatio(szMid.outL, szMid.outR);
		float abLarge = measureAttackBodyRatio(szLarge.outL, szLarge.outR);
		float abFoilBright = measureAttackBodyRatio(foilBrightL, foilBrightR);
		float abFoilDark   = measureAttackBodyRatio(foilDarkL, foilDarkR);

		CHECK(abSmall > abMid && abMid > abLarge,
			"Size shifts attack-to-body energy weighting monotonically (Small > Mid > Large)");
		CHECK(abSmall > abLarge * 1.6f,
			"Size Small vs Large creates strong (>1.6x) attack-vs-body energy ratio change");
		CHECK(abSmall > abFoilBright * 1.15f && abLarge < abFoilDark * 0.65f,
			"Real Size shifts attack-vs-body energy ratio beyond matched-loudness brightness-only foils");
		// Also measure fragment arrival timing on a Fireworks qualified release burst!
		std::vector<float> relL(static_cast<size_t>(2.4f * kSr), 0.0f);
		std::vector<float> relR(static_cast<size_t>(2.4f * kSr), 0.0f);
		for (size_t n = 0; n < relL.size(); ++n) {
			float t = static_cast<float>(n) / kSr;
			float env = (t < 0.60f) ? smoothStep01(t / 0.02f) : (t < 0.605f ? 1.0f - smoothStep01((t - 0.60f) / 0.005f) : 0.0f);
			float s = env * (0.45f * std::sin(kTwoPiF * 260.0f * t) + 0.35f * std::sin(kTwoPiF * 520.0f * t) + 0.15f * std::sin(kTwoPiF * 1800.0f * t));
			relL[n] = s;
			relR[n] = s;
		}
		FixtureResult relSmall = runStereoFixture(f, 0, 500, 750, 100, 500, relL, relR, kBlock, kSr);
		FixtureResult relMid   = runStereoFixture(f, 0, 500, 750, 500, 500, relL, relR, kBlock, kSr);
		FixtureResult relLarge = runStereoFixture(f, 0, 500, 750, 900, 500, relL, relR, kBlock, kSr);
		std::vector<float> relFoilBrightL, relFoilBrightR, relFoilDarkL, relFoilDarkR;
		matchFoilToTarget(relMid.outL, relMid.outR, relSmall.outL, relSmall.outR, kSr, relFoilBrightL, relFoilBrightR);
		matchFoilToTarget(relMid.outL, relMid.outR, relLarge.outL, relLarge.outR, kSr, relFoilDarkL, relFoilDarkR);

		auto sideCentroidAfterReleaseMs = [&](const std::vector<float>& L, const std::vector<float>& R) -> float {
			size_t start = static_cast<size_t>(0.605f * kSr);
			size_t end = static_cast<size_t>(1.50f * kSr);
			double num = 0.0, den = 0.0;
			for (size_t i = start; i < end && i < L.size(); ++i) {
				double s = 0.5 * (static_cast<double>(L[i]) - static_cast<double>(R[i]));
				double e = s * s;
				double dtMs = (static_cast<double>(i - start) * 1000.0) / static_cast<double>(kSr);
				num += dtMs * e;
				den += e;
			}
			return den > 1e-12 ? static_cast<float>(num / den) : 0.0f;
		};

		float cenSmall = sideCentroidAfterReleaseMs(relSmall.outL, relSmall.outR);
		float cenMid   = sideCentroidAfterReleaseMs(relMid.outL, relMid.outR);
		float cenLarge = sideCentroidAfterReleaseMs(relLarge.outL, relLarge.outR);
		float cenFoilBright = sideCentroidAfterReleaseMs(relFoilBrightL, relFoilBrightR);
		float cenFoilDark   = sideCentroidAfterReleaseMs(relFoilDarkL, relFoilDarkR);

		CHECK(cenSmall < cenMid && cenMid < cenLarge && cenLarge > cenSmall * 1.45f,
			"Size staggers fragment arrival timing monotonically (Large centroid > 1.45x Small)");
		CHECK(std::fabs(cenFoilBright - cenMid) < 8.0f && std::fabs(cenFoilDark - cenMid) < 8.0f,
			"Brightness-only foils leave fragment timing essentially unchanged from Size=50%");
		CHECK(std::fabs(cenLarge - cenFoilDark) > 20.0f && std::fabs(cenFoilBright - cenSmall) > 15.0f,
			"Real Size differs substantially in fragment timing from matched-loudness brightness-only foils");

		// Verify Size=100% never fabricates bass on a bass-free upper chime (> 500 Hz only).
		std::vector<float> noBass(static_cast<size_t>(1.0f * kSr), 0.0f);
		for (size_t n = 0; n < noBass.size(); ++n) {
			float t = static_cast<float>(n) / kSr;
			noBass[n] = smoothStep01(t / 0.02f) * (0.5f * std::sin(kTwoPiF * 660.0f * t) + 0.3f * std::sin(kTwoPiF * 2800.0f * t));
		}
		FixtureResult szNoBass = runStereoFixture(f, 0, 500, 750, 1000, 500, noBass, noBass, kBlock, kSr);
		float p660 = welchGoertzelPower(szNoBass.outL, 12000, 24000, 660.0f, kSr);
		float p85  = welchGoertzelPower(szNoBass.outL, 12000, 24000, 85.0f, kSr);
		CHECK(p660 > 1e-2f && p85 < p660 * 3.16e-5f, "Size=100% fabricates zero bass (< -45 dB at 85 Hz) on bass-free input");

		std::printf("  [Size] atk/body=(S=%.2f M=%.2f L=%.2f | foilB=%.2f foilD=%.2f) fragCentroidMs=(S=%.1f M=%.1f L=%.1f | foilB=%.1f foilD=%.1f)\n",
			abSmall, abMid, abLarge, abFoilBright, abFoilDark,
			cenSmall, cenMid, cenLarge, cenFoilBright, cenFoilDark);
	}

	// --- 4. Decay sets bounded trail persistence across all 3 gestures ---
	{
		const size_t burstTotal = static_cast<size_t>(2.3f * kSr);
		const size_t burstEnd = static_cast<size_t>(0.35f * kSr);
		std::vector<float> burstL(burstTotal, 0.0f), burstR(burstTotal, 0.0f);
		for (size_t n = 0; n < burstEnd; ++n) {
			float t = static_cast<float>(n) / kSr;
			float env = smoothStep01(t / 0.015f) * smoothStep01((0.35f - t) / 0.015f);
			burstL[n] = env * (0.45f * std::sin(kTwoPiF * 110.0f * t) + 0.40f * std::sin(kTwoPiF * 440.0f * t) + 0.25f * std::sin(kTwoPiF * 3200.0f * t));
			burstR[n] = env * (0.45f * std::sin(kTwoPiF * 110.0f * t) + 0.40f * std::sin(kTwoPiF * 554.37f * t) + 0.25f * std::sin(kTwoPiF * 3500.0f * t));
		}

		auto measureTrailMs = [&](const FixtureResult& r) -> float {
			// Active reference RMS in [100ms, 300ms]
			double refSum = 0.0;
			size_t r0 = static_cast<size_t>(0.10f * kSr);
			size_t r1 = static_cast<size_t>(0.30f * kSr);
			for (size_t i = r0; i < r1; ++i) refSum += static_cast<double>(r.outL[i] * r.outL[i] + r.outR[i] * r.outR[i]);
			float refRms = static_cast<float>(std::sqrt(refSum / static_cast<double>(2u * (r1 - r0))));
			float thresh = refRms * 0.015f; // ~ -36 dB below active RMS
			size_t lastActive = burstEnd;
			const size_t win = 480u; // 10 ms
			for (size_t pos = burstEnd; pos + win <= r.outL.size(); pos += 120u) {
				double s2 = 0.0;
				for (size_t i = pos; i < pos + win; ++i) {
					s2 += static_cast<double>(r.outL[i] * r.outL[i] + r.outR[i] * r.outR[i]);
				}
				float wRms = static_cast<float>(std::sqrt(s2 / static_cast<double>(2u * win)));
				if (wRms >= thresh) lastActive = pos + win;
			}
			return static_cast<float>(lastActive - burstEnd) * 1000.0f / kSr;
		};

		const int16_t decays[3] = { 0, 500, 1000 };
		for (int16_t g = 0; g < 3; ++g) {
			float trailMs[3] = { 0.0f, 0.0f, 0.0f };
			for (int di = 0; di < 3; ++di) {
				FixtureResult r = runStereoFixture(f, g, 500, 750, 500, decays[di], burstL, burstR, kBlock, kSr);
				trailMs[di] = measureTrailMs(r);
				// Verify strict upper bound: exact 0.0f silence by 1.90 s (1.55 s after burst end).
				float endPeak = 0.0f;
				for (size_t i = static_cast<size_t>(1.90f * kSr); i < r.outL.size(); ++i) {
					endPeak = std::fmax(endPeak, std::fabs(r.outL[i]));
					endPeak = std::fmax(endPeak, std::fabs(r.outR[i]));
				}
				CHECK(endPeak == 0.0f && r.finalCounters.sounding == 0u,
					"Decay trail stays strictly bounded and settles to exact silence");
			}
			CHECK(trailMs[0] < trailMs[1] && trailMs[1] < trailMs[2],
				"Decay lengthens trail persistence strictly monotonically (0% < 50% < 100%)");
			CHECK(trailMs[2] > trailMs[0] * 2.2f && trailMs[2] <= 1350.0f,
				"Decay 100% extends trail clearly (>2.2x of 0%) while remaining bounded (<=1350 ms)");
			std::printf("  [Decay g=%d] trailMs=(0%%=%.1f, 50%%=%.1f, 100%%=%.1f)\n",
				g, trailMs[0], trailMs[1], trailMs[2]);
		}
	}

	// --- 5. Rapid parameter moves and gesture switches with live tails: NO clicks, gaps, or clips ---
	{
		// Helper to measure discontinuity (max 1st diff & max 2nd diff) and peak on a stereo stream.
		auto analyzeSmoothness = [](const std::vector<float>& L, const std::vector<float>& R,
			float& maxAbs, float& maxDiff1, float& maxDiff2, bool& allFinite) {
			maxAbs = 0.0f;
			maxDiff1 = 0.0f;
			maxDiff2 = 0.0f;
			allFinite = true;
			for (size_t i = 0; i < L.size(); ++i) {
				if (!std::isfinite(L[i]) || !std::isfinite(R[i])) {
					allFinite = false;
					continue;
				}
				maxAbs = std::fmax(maxAbs, std::fmax(std::fabs(L[i]), std::fabs(R[i])));
				if (i >= 1u) {
					maxDiff1 = std::fmax(maxDiff1, std::fabs(L[i] - L[i - 1u]));
					maxDiff1 = std::fmax(maxDiff1, std::fabs(R[i] - R[i - 1u]));
				}
				if (i >= 2u) {
					float d2L = std::fabs(L[i] - 2.0f * L[i - 1u] + L[i - 2u]);
					float d2R = std::fabs(R[i] - 2.0f * R[i - 1u] + R[i - 2u]);
					maxDiff2 = std::fmax(maxDiff2, std::fmax(d2L, d2R));
				}
			}
		};

		// (a) Rapid continuous control jumps (0 <-> 1000) across live chord + live decay tails.
		{
			PluginInstance inst;
			CHECK(inst.init(f), "Construct instance for rapid parameter-move fixture");
			inst.setParam(3, 1);   // Replace L
			inst.setParam(5, 1);   // Replace R
			inst.setParam(6, 0);   // Fireworks
			inst.setParam(10, 900); // Long live tails

			const int totalBlocks = static_cast<int>(2.4f * kSr) / kBlock;
			std::vector<float> outL(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> outR(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

			for (int b = 0; b < totalBlocks; ++b) {
				// Rapid extreme control moves every 24 blocks (~32 ms), alternating callback & direct v[] updates.
				if (b > 0 && (b % 24) == 0) {
					bool hi = ((b / 24) % 2) == 0;
					bool notify = ((b / 24) % 3) != 0;
					inst.setParam(7, hi ? 1000 : 0, notify);    // Speed 100% <-> 0%
					inst.setParam(8, hi ? 0 : 1000, notify);    // Spread 0% <-> 100%
					inst.setParam(9, hi ? 1000 : 0, notify);    // Size 100% <-> 0%
					inst.setParam(10, hi ? 950 : 150, notify);  // Decay 95% <-> 15%
				}
				std::fill(buses.begin(), buses.end(), 0.0f);
				float* inL = &buses[0 * kBlock];
				float* inR = &buses[1 * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					int n = b * kBlock + i;
					float t = static_cast<float>(n) / kSr;
					// Alternating active phrases and rests (so parameter moves hit BOTH live audio and live tails!)
					float cycle = std::fmod(t, 0.60f);
					float env = (cycle < 0.32f) ? (smoothStep01(cycle / 0.015f) * smoothStep01((0.32f - cycle) / 0.015f)) : 0.0f;
					inL[i] = env * (0.45f * std::sin(kTwoPiF * 330.0f * t) + 0.30f * std::sin(kTwoPiF * 660.0f * t));
					inR[i] = env * (0.45f * std::sin(kTwoPiF * 440.0f * t) + 0.30f * std::sin(kTwoPiF * 550.0f * t));
				}
				inst.stepBlock(buses, kBlock);
				std::memcpy(&outL[static_cast<size_t>(b * kBlock)], &buses[(13 - 1) * kBlock], kBlock * sizeof(float));
				std::memcpy(&outR[static_cast<size_t>(b * kBlock)], &buses[(14 - 1) * kBlock], kBlock * sizeof(float));
			}

			float maxAbs = 0.0f, maxD1 = 0.0f, maxD2 = 0.0f;
			bool allFin = false;
			analyzeSmoothness(outL, outR, maxAbs, maxD1, maxD2, allFin);
			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Read counters for rapid parameter fixture");
			CHECK(allFin, "Rapid parameter changes with live tails produce zero non-finite samples");
			CHECK(maxAbs < 4.5f && maxAbs > 0.25f, "Rapid parameter changes with live tails do not clip (<4.5 V) and remain audible");
			CHECK(maxD1 < 0.18f, "Rapid parameter changes with live tails produce no sample-to-sample clicks (max |dy| < 0.18 V)");
			CHECK(maxD2 < 0.08f, "Rapid parameter changes with live tails produce no impulse spikes (max |d2y| < 0.08 V)");
			CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u, "Voice cap and admission bound respected during rapid parameter moves");
			std::printf("  [Rapid Params] peak=%.3f V max|dy|=%.4f V max|d2y|=%.4f V peakVoices=%u/%u\n",
				maxAbs, maxD1, maxD2, c.peakSounding, c.voiceCap);
		}

		// (b) Rapid Gesture switches with live tails AND full-pool transition-reserve coverage: NO clicks, gaps, or clips.
		{
			PluginInstance inst;
			CHECK(inst.init(f), "Construct instance for rapid gesture-switch fixture");
			inst.setParam(3, 1);    // Replace L
			inst.setParam(5, 1);    // Replace R
			inst.setParam(6, 0);    // Start Fireworks
			inst.setParam(7, 900);  // High Speed to fill voice pool heavily
			inst.setParam(8, 850);  // Wide Spread
			inst.setParam(9, 500);  // Mid Size
			inst.setParam(10, 950); // High Decay for dense overlapping tails

			const int totalBlocks = static_cast<int>(2.4f * kSr) / kBlock; // 1800 blocks
			std::vector<float> outL(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> outR(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

			// Switch gestures across continuous audio (blocks 300, 480, 660, 840, 1020) AND during live post-input tails (blocks 1260, 1340).
			struct SwitchEvent { int block; int16_t gesture; bool duringLiveInput; };
			const SwitchEvent switches[7] = {
				{ 300,  1, true  }, // Fireworks -> Vortex (continuous input)
				{ 480,  2, true  }, // Vortex -> Black Hole (continuous input)
				{ 660,  0, true  }, // Black Hole -> Fireworks (continuous input)
				{ 840,  2, true  }, // Fireworks -> Black Hole (continuous input)
				{ 1020, 1, true  }, // Black Hole -> Vortex (continuous input)
				{ 1260, 0, false }, // Vortex -> Fireworks (during live decaying tails!)
				{ 1340, 2, false }, // Fireworks -> Black Hole (during live decaying tails!)
			};
			int nextSw = 0;

			for (int b = 0; b < totalBlocks; ++b) {
				if (nextSw < 7 && b == switches[nextSw].block) {
					inst.setParam(6, switches[nextSw].gesture, true);
					++nextSw;
				}
				std::fill(buses.begin(), buses.end(), 0.0f);
				float* inL = &buses[0 * kBlock];
				float* inR = &buses[1 * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					int n = b * kBlock + i;
					float t = static_cast<float>(n) / kSr;
					// Live multi-band audio (bass + mid + treble so all gestures stay rich) until 1.60 s (block 1200), then tails!
					float env = (t < 1.60f) ? smoothStep01(t / 0.02f) : (t < 1.62f ? 1.0f - smoothStep01((t - 1.60f) / 0.02f) : 0.0f);
					float bass = 0.32f * std::sin(kTwoPiF * 95.0f * t);
					float midL = 0.35f * std::sin(kTwoPiF * 440.0f * t);
					float midR = 0.35f * std::sin(kTwoPiF * 587.33f * t);
					float high = 0.22f * std::sin(kTwoPiF * 3100.0f * t);
					inL[i] = env * (bass + midL + high);
					inR[i] = env * (bass + midR + high);
				}
				inst.stepBlock(buses, kBlock);
				std::memcpy(&outL[static_cast<size_t>(b * kBlock)], &buses[(13 - 1) * kBlock], kBlock * sizeof(float));
				std::memcpy(&outR[static_cast<size_t>(b * kBlock)], &buses[(14 - 1) * kBlock], kBlock * sizeof(float));
			}

			float maxAbs = 0.0f, maxD1 = 0.0f, maxD2 = 0.0f;
			bool allFin = false;
			analyzeSmoothness(outL, outR, maxAbs, maxD1, maxD2, allFin);

			// Compute steady-state reference RMS before first switch [150ms, 380ms].
			double steadySum = 0.0;
			size_t s0 = static_cast<size_t>(0.15f * kSr);
			size_t s1 = static_cast<size_t>(0.38f * kSr);
			for (size_t i = s0; i < s1; ++i) steadySum += static_cast<double>(outL[i] * outL[i] + outR[i] * outR[i]);
			float steadyRms = static_cast<float>(std::sqrt(steadySum / static_cast<double>(2u * (s1 - s0))));

			// Check for ZERO gaps across every live-input gesture switch window [t_sw - 20ms, t_sw + 60ms].
			float minSwitchWindowRms = 1e9f;
			const size_t winFrames = 480u; // 10 ms sliding RMS window
			for (int k = 0; k < 7; ++k) {
				if (!switches[k].duringLiveInput) continue;
				size_t center = static_cast<size_t>(switches[k].block * kBlock);
				size_t wStart = center > 960u ? (center - 960u) : 0u;
				size_t wEnd = center + 2880u;
				for (size_t pos = wStart; pos + winFrames <= wEnd && pos + winFrames <= outL.size(); pos += 64u) {
					double e = 0.0;
					for (size_t i = pos; i < pos + winFrames; ++i) {
						e += static_cast<double>(outL[i] * outL[i] + outR[i] * outR[i]);
					}
					float rms = static_cast<float>(std::sqrt(e / static_cast<double>(2u * winFrames)));
					if (rms < minSwitchWindowRms) minSwitchWindowRms = rms;
				}
			}

			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Read counters for rapid gesture-switch fixture");
			CHECK(allFin, "Rapid gesture switches with live tails produce zero non-finite samples");
			CHECK(maxAbs < 4.5f && maxAbs > 0.35f, "Rapid gesture switches do not clip (<4.5 V) and stay audible");
			// Input includes 3100 Hz (2*pi*3100/48000 = 0.406 rad/sample), so natural slew is ~0.20-0.30 V; hard clicks are >> 0.50 V.
			CHECK(maxD1 < 0.40f, "Rapid gesture switches with live tails produce no sample discontinuities (max |dy| < 0.40 V)");
			CHECK(maxD2 < 0.25f, "Rapid gesture switches with live tails produce no click spikes (max |d2y| < 0.25 V)");
			CHECK(minSwitchWindowRms >= steadyRms * 0.25f,
				"Gesture cross-fade produces zero dropouts/gaps across every live switch boundary (>=25% steady RMS)");
			CHECK_EQ_INT(c.gestureCrossfades, 7, "All 7 live gesture switches invoked click-free cross-fade");
			CHECK(c.transitionAdmissions >= 5u, "Gesture cross-fades exercised transition-reserve admissions");
			CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u,
				"Voice cap (32) and scaled admission cap (8/64) respected during rapid gesture switches");

			std::printf("  [Gesture Xfade] peak=%.3f V max|dy|=%.4f V max|d2y|=%.4f V minWinRms=%.3f (steady=%.3f) xfades=%u transAdm=%u peakVoices=%u/%u\n",
				maxAbs, maxD1, maxD2, minSwitchWindowRms, steadyRms,
				c.gestureCrossfades, c.transitionAdmissions, c.peakSounding, c.voiceCap);
		}

		// (c) High-occupancy / full-pool gesture switch: drive voice pool high with max Speed/Size/Decay,
		// then switch Gesture and confirm transition reserves keep switches click-free, gap-free, and <= 32 voices.
		{
			PluginInstance inst;
			CHECK(inst.init(f), "Construct instance for high-occupancy gesture switch");
			inst.setParam(3, 1);
			inst.setParam(5, 1);
			inst.setParam(6, 0);    // Fireworks
			inst.setParam(7, 1000); // Max Speed
			inst.setParam(8, 1000); // Max Spread
			inst.setParam(9, 1000); // Max Size (longest 60 ms grains -> highest voice overlap)
			inst.setParam(10, 1000);// Max Decay (longest tails)

			const int totalBlocks = static_cast<int>(1.5f * kSr) / kBlock;
			std::vector<float> outL(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> outR(static_cast<size_t>(totalBlocks * kBlock), 0.0f);
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			uint32_t voicesBeforeSwitch = 0u;

			for (int b = 0; b < totalBlocks; ++b) {
				if (b == 450) {
					GranimatorTestCounters midC{};
					granimator_get_test_counters(inst.alg, &midC);
					voicesBeforeSwitch = midC.sounding;
					inst.setParam(6, 1, true); // Fireworks -> Vortex under heavy pool load
				} else if (b == 600) {
					inst.setParam(6, 2, true); // Vortex -> Black Hole
				} else if (b == 750) {
					inst.setParam(6, 0, true); // Black Hole -> Fireworks
				}
				std::fill(buses.begin(), buses.end(), 0.0f);
				float* inL = &buses[0 * kBlock];
				float* inR = &buses[1 * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					float t = static_cast<float>(b * kBlock + i) / kSr;
					float env = smoothStep01(t / 0.02f);
					inL[i] = env * (0.28f * std::sin(kTwoPiF * 90.0f * t) + 0.30f * std::sin(kTwoPiF * 440.0f * t) + 0.25f * std::sin(kTwoPiF * 3400.0f * t));
					inR[i] = env * (0.28f * std::sin(kTwoPiF * 90.0f * t) + 0.30f * std::sin(kTwoPiF * 660.0f * t) + 0.25f * std::sin(kTwoPiF * 3900.0f * t));
				}
				inst.stepBlock(buses, kBlock);
				std::memcpy(&outL[static_cast<size_t>(b * kBlock)], &buses[(13 - 1) * kBlock], kBlock * sizeof(float));
				std::memcpy(&outR[static_cast<size_t>(b * kBlock)], &buses[(14 - 1) * kBlock], kBlock * sizeof(float));
			}

			float maxAbs = 0.0f, maxD1 = 0.0f, maxD2 = 0.0f;
			bool allFin = false;
			analyzeSmoothness(outL, outR, maxAbs, maxD1, maxD2, allFin);
			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Read counters for heavy-load gesture switch");
			CHECK(allFin && maxAbs < 4.5f && maxD1 < 0.45f,
				"Heavy-load gesture switches stay finite, unclipped, and discontinuity-free");
			CHECK(voicesBeforeSwitch >= 6u && c.peakSounding > voicesBeforeSwitch && c.peakSounding <= c.voiceCap && c.transitionAdmissions >= 3u,
				"Heavy-load gesture switches use transition reserves within the 32-voice cap");
			std::printf("  [Heavy Xfade] preVoices=%u peakVoices=%u/%u transAdm=%u peak=%.3f V max|dy|=%.4f V\n",
				voicesBeforeSwitch, c.peakSounding, c.voiceCap, c.transitionAdmissions, maxAbs, maxD1);
		}
	}
}

// ============================================================================
// Section 9: Overload & Numeric Safety Fixtures
// ============================================================================
struct SafetyFixtureSummary {
	std::string name;
	std::string mode;
	float fixtureGainV;
	float peakAbsV;
	uint64_t nonFiniteCount;
	uint64_t softLimitedCount;
	uint64_t overBusLimitCount;
	uint64_t offered;
	uint64_t accepted;
	uint64_t dropped;
	uint64_t stolen;
	uint32_t endSounding;
	uint32_t peakSounding;
	uint32_t maxBlockAdmissions;
	uint32_t scaledAdmissionLimit;
	uint32_t voiceCap;
	bool exactSilenceSettled;
};

static std::vector<SafetyFixtureSummary> gSafetySummaries;

static void recordSafetySummary(const SafetyFixtureSummary& s) {
	gSafetySummaries.push_back(s);
	std::printf(
		"  [Safety:%s] mode=%s gain=%.1fV peak=%.4fV nonFin=%llu softLim=%llu over5V=%llu | "
		"off=%llu acc=%llu drop=%llu steal=%llu endSnd=%u peakSnd=%u/%u maxAdm=%u/%u%s\n",
		s.name.c_str(), s.mode.c_str(), s.fixtureGainV, s.peakAbsV,
		static_cast<unsigned long long>(s.nonFiniteCount),
		static_cast<unsigned long long>(s.softLimitedCount),
		static_cast<unsigned long long>(s.overBusLimitCount),
		static_cast<unsigned long long>(s.offered),
		static_cast<unsigned long long>(s.accepted),
		static_cast<unsigned long long>(s.dropped),
		static_cast<unsigned long long>(s.stolen),
		s.endSounding, s.peakSounding, s.voiceCap,
		s.maxBlockAdmissions, s.scaledAdmissionLimit,
		s.exactSilenceSettled ? " [exact-0-settled]" : "");
}

static void testOverloadAndNumericSafety(const _NT_factory* f) {
	// Eurorack audio bus voltage limit (+/-5.0 V).
	// Scope: applies to Granimator's own output contribution
	// (equals the final bus in Replace mode; summed onto existing bus content in Add mode).
	constexpr float kCitedBusLimitV = 5.0f;
	constexpr float kLinearHeadroomCeilingV = 4.5f; // Strict no-clipping / no-soft-limiting ceiling
	constexpr float kStatedFixtureGainV = 1.0f;     // Stated fixture gain (0 dBV peak)
	constexpr float kSr = 48000.0f;
	constexpr float kTwoPiF = 6.28318530717958647692f;

	harness_set_nt_globals(48000u, 128u, 1);

	auto scanSamples = [&](const float* bufL, const float* bufR, int n,
		float& peakAbs, uint64_t& nonFin, uint64_t& softLim, uint64_t& overLim) {
		for (int i = 0; i < n; ++i) {
			const float vals[2] = { bufL[i], bufR[i] };
			for (int ch = 0; ch < 2; ++ch) {
				float x = vals[ch];
				if (!std::isfinite(x)) {
					++nonFin;
				} else {
					float ax = std::fabs(x);
					if (ax > peakAbs) peakAbs = ax;
					if (ax > kLinearHeadroomCeilingV) ++softLim;
					if (ax > kCitedBusLimitV) ++overLim;
				}
			}
		}
	};

	// 1. Silence (cold silence + active-to-silence exact 0.0f settling across all gestures).
	{
		constexpr int kBlock = 64;
		constexpr int kWarmBlocks = 300;   // 0.4 s active
		constexpr int kSilentBlocks = 1500; // 2.0 s silence (exceeds max 0.9 s trail + 60 ms grain)
		PluginInstance inst;
		CHECK(inst.init(f), "Safety(silence): construct");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		inst.setParam(6, 0);
		inst.setParam(10, 500);

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float coldMax = 0.0f;
		uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
		for (int b = 0; b < 200; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			inst.stepBlock(buses, kBlock);
			scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, coldMax, nonFin, softLim, overLim);
		}
		GranimatorTestCounters cCold{};
		CHECK(granimator_get_test_counters(inst.alg, &cCold), "Safety(silence): read cold counters");
		CHECK(coldMax == 0.0f && nonFin == 0u && cCold.offered == 0u && cCold.peakSounding == 0u,
			"Cold silence produces exact 0.0f output with zero offered/sounding voices");

		// Now excite and let settle to exact silence.
		float peakAbs = 0.0f;
		float lastBlockMax = 0.0f;
		for (int b = 0; b < kWarmBlocks + kSilentBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			if (b < kWarmBlocks) {
				for (int i = 0; i < kBlock; ++i) {
					float t = static_cast<float>(b * kBlock + i) / kSr;
					buses[0 * kBlock + i] = kStatedFixtureGainV * (0.5f * std::sin(kTwoPiF * 440.0f * t) + 0.5f * std::sin(kTwoPiF * 3200.0f * t));
					buses[1 * kBlock + i] = kStatedFixtureGainV * (0.5f * std::sin(kTwoPiF * 550.0f * t) + 0.5f * std::sin(kTwoPiF * 3600.0f * t));
				}
			}
			inst.stepBlock(buses, kBlock);
			float blkMax = 0.0f;
			scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, blkMax, nonFin, softLim, overLim);
			if (blkMax > peakAbs) peakAbs = blkMax;
			if (b == kWarmBlocks + kSilentBlocks - 1) lastBlockMax = blkMax;
		}
		GranimatorTestCounters c{};
		CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(silence): read settled counters");
		CHECK(nonFin == 0u && overLim == 0u && softLim == 0u, "Silence settling: finite, <=5.0V, no clipping");
		CHECK(lastBlockMax == 0.0f && c.sounding == 0u, "Silence settling: reaches exact 0.0f silence and 0 sounding voices");
		CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
			"Silence settling: cap, scaled admission limit, and offer conservation hold");

		recordSafetySummary({ "silence", "Replace", kStatedFixtureGainV, peakAbs, nonFin, softLim, overLim,
			c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
			lastBlockMax == 0.0f });
	}

	// 2. Impulses (single-sample Dirac impulses and dense impulse trains across all gestures).
	{
		constexpr int kBlock = 64;
		constexpr int kActiveBlocks = 450;  // 0.6 s dense impulses (every 10 ms)
		constexpr int kSettleBlocks = 1200; // 1.6 s silence settle
		PluginInstance inst;
		CHECK(inst.init(f), "Safety(impulses): construct");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		inst.setParam(6, 0);
		inst.setParam(7, 1000);
		inst.setParam(8, 1000);
		inst.setParam(9, 500);
		inst.setParam(10, 500);

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float peakAbs = 0.0f, lastBlockMax = 0.0f;
		uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
		for (int b = 0; b < kActiveBlocks + kSettleBlocks; ++b) {
			if (b == 150) inst.setParam(6, 1, true);
			if (b == 300) inst.setParam(6, 2, true);
			std::fill(buses.begin(), buses.end(), 0.0f);
			if (b < kActiveBlocks) {
				for (int i = 0; i < kBlock; ++i) {
					int n = b * kBlock + i;
					// Single-sample Dirac impulses at +/-1.0 V every 480 frames (10 ms) + alternating bursts
					if (n % 480 == 0) {
						float sgn = ((n / 480) & 1) ? -1.0f : 1.0f;
						buses[0 * kBlock + i] = sgn * kStatedFixtureGainV;
						buses[1 * kBlock + i] = sgn * kStatedFixtureGainV;
					}
				}
			}
			inst.stepBlock(buses, kBlock);
			float blkMax = 0.0f;
			scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, blkMax, nonFin, softLim, overLim);
			if (blkMax > peakAbs) peakAbs = blkMax;
			if (b == kActiveBlocks + kSettleBlocks - 1) lastBlockMax = blkMax;
		}
		GranimatorTestCounters c{};
		CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(impulses): read counters");
		CHECK(nonFin == 0u && overLim == 0u && softLim == 0u, "Impulses: finite, <=5.0V, zero clipping at 1.0V fixture gain");
		CHECK(lastBlockMax == 0.0f && c.sounding == 0u, "Impulses: settles to exact 0.0f silence");
		CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
			"Impulses: cap, admission limit, and offer conservation hold");

		recordSafetySummary({ "impulses", "Replace", kStatedFixtureGainV, peakAbs, nonFin, softLim, overLim,
			c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
			lastBlockMax == 0.0f });
	}

	// 3. Sustained coherent stereo (L == R at 1.0 V peak, driven to full 32-voice occupancy).
	{
		constexpr int kBlock = 64;
		constexpr int kBlocks = 600; // 0.8 s sustained coherent stereo at full 32-voice pool
		PluginInstance inst;
		CHECK(inst.init(f), "Safety(coherent-32v): construct");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		inst.setParam(6, 0);
		inst.setParam(7, 1000);
		inst.setParam(8, 0);    // Collapsed centre => worst-case coherent mono/stereo summation
		inst.setParam(9, 1000); // Max Size => heaviest filter split + 60 ms grains
		inst.setParam(10, 1000);

		GranimatorTestOfferStress st{};
		st.enabled = 1u;
		st.targetOccupancy = 32u;
		st.allowTransitionFill = 1u;
		st.grainLengthFrames = 2880u;
		st.anchorCount = 2u;
		st.amp = 0.50f;
		granimator_set_test_offer_stress(inst.alg, &st);

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float peakAbs = 0.0f;
		uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
		for (int b = 0; b < kBlocks; ++b) {
			std::fill(buses.begin(), buses.end(), 0.0f);
			for (int i = 0; i < kBlock; ++i) {
				float t = static_cast<float>(b * kBlock + i) / kSr;
				// Coherent stereo L == R at exact 1.0 V peak
				float s = kStatedFixtureGainV * std::sin(kTwoPiF * 440.0f * t);
				buses[0 * kBlock + i] = s;
				buses[1 * kBlock + i] = s;
			}
			inst.stepBlock(buses, kBlock);
			scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, peakAbs, nonFin, softLim, overLim);
		}
		GranimatorTestCounters c{};
		CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(coherent-32v): read counters");
		CHECK(nonFin == 0u && overLim == 0u && softLim == 0u,
			"Sustained coherent stereo (32 voices): finite, <=5.0V, zero clipping at 1.0V fixture gain");
		CHECK(c.peakSounding == c.voiceCap && c.peakSounding <= c.voiceCap,
			"Sustained coherent stereo actually reached full 32-voice cap without exceeding it");
		CHECK(c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
			"Sustained coherent stereo: scaled admission cap <=8 and offer conservation hold");

		recordSafetySummary({ "coherent_stereo_32v", "Replace", kStatedFixtureGainV, peakAbs, nonFin, softLim, overLim,
			c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap, false });
	}

	// 4. Aligned bursts: scaled per-block admission cap (32/64/128 frames), anchor/attack protection,
	//    quiet-victim stealing with 3 ms taper, dropping, and zero accumulating backlog.
	{
		// (4a) Scaled per-block admission cap across block sizes 32, 64, 128 frames.
		const int blockSizes[3] = { 32, 64, 128 };
		const uint32_t expectedCaps[3] = { 4u, 8u, 16u };
		for (int bi = 0; bi < 3; ++bi) {
			int blk = blockSizes[bi];
			uint32_t cap = expectedCaps[bi];
			PluginInstance inst;
			CHECK(inst.init(f), "Safety(scaled-cap): construct");
			inst.setParam(3, 1);
			inst.setParam(5, 1);

			GranimatorTestOfferStress st{};
			st.enabled = 1u;
			st.burstOffersPerBlock = 24u; // Simultaneous 24-start burst on block 0 only
			st.burstPeriodBlocks = 1u;
			st.burstRemainingBlocks = 1u;
			st.grainLengthFrames = 1920u;
			st.amp = 0.35f;
			granimator_set_test_offer_stress(inst.alg, &st);

			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * static_cast<size_t>(blk), 0.0f);
			// Block 0: burst of 24 simultaneous offers on silent input
			inst.stepBlock(buses, blk);
			GranimatorTestCounters c0{};
			CHECK(granimator_get_test_counters(inst.alg, &c0), "Safety(scaled-cap): read block-0 counters");
			CHECK_EQ_INT(c0.lastBlockAdmissions, cap, "Aligned burst respects numFramesBy4*4 scaled admission limit");
			CHECK_EQ_INT(c0.maxBlockAdmissions, cap, "Max per-block admissions equals scaled limit");
			CHECK_EQ_INT(c0.accepted, cap, "Accepted equals scaled limit");
			CHECK_EQ_INT(c0.dropped, 24u - cap, "Excess burst starts are immediately dropped");

			// Block 1..4: no new bursts and silent input => ZERO delayed/queued backlog admissions!
			uint32_t postAdmSum = 0u;
			for (int follow = 0; follow < 4; ++follow) {
				inst.stepBlock(buses, blk);
				GranimatorTestCounters cf{};
				granimator_get_test_counters(inst.alg, &cf);
				postAdmSum += cf.lastBlockAdmissions;
			}
			CHECK_EQ_INT(postAdmSum, 0, "Zero accumulating backlog across blocks after dropped burst starts");
		}

		// (4b) Aligned 16-start bursts on top of full 30-voice pool (with 2 protected anchors).
		{
			constexpr int kBlock = 64;
			PluginInstance inst;
			CHECK(inst.init(f), "Safety(aligned-bursts): construct");
			inst.setParam(3, 1);
			inst.setParam(5, 1);
			inst.setParam(6, 0);
			inst.setParam(7, 1000);
			inst.setParam(8, 1000);
			inst.setParam(9, 500);
			inst.setParam(10, 500);

			// Fill 30 voices (2 anchors + 28 non-anchors) and let non-anchors age past their attack phase (>15 ms).
			GranimatorTestOfferStress stFill{};
			stFill.enabled = 1u;
			stFill.targetOccupancy = 30u;
			stFill.allowTransitionFill = 0u;
			stFill.grainLengthFrames = 2880u; // 60 ms (attack = 15 ms = 720 frames)
			stFill.anchorCount = 2u;
			stFill.amp = 0.40f;
			granimator_set_test_offer_stress(inst.alg, &stFill);

			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			float peakAbs = 0.0f;
			uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
			auto fillInput = [&](int blockIdx) {
				std::fill(buses.begin(), buses.end(), 0.0f);
				for (int i = 0; i < kBlock; ++i) {
					float t = static_cast<float>(blockIdx * kBlock + i) / kSr;
					buses[0 * kBlock + i] = kStatedFixtureGainV * (0.5f * std::sin(kTwoPiF * 261.63f * t) + 0.5f * std::sin(kTwoPiF * 1760.0f * t));
					buses[1 * kBlock + i] = kStatedFixtureGainV * (0.5f * std::sin(kTwoPiF * 329.63f * t) + 0.5f * std::sin(kTwoPiF * 2100.0f * t));
				}
			};

			for (int b = 0; b < 25; ++b) {
				fillInput(b);
				inst.stepBlock(buses, kBlock);
				scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, peakAbs, nonFin, softLim, overLim);
			}

			// Now fire 20 aligned 16-start bursts (every 6 blocks = 8 ms) on top of the full pool.
			GranimatorTestOfferStress stBurst = stFill;
			stBurst.burstOffersPerBlock = 16u;
			stBurst.burstPeriodBlocks = 6u;
			stBurst.burstRemainingBlocks = 20u;
			granimator_set_test_offer_stress(inst.alg, &stBurst);

			uint32_t maxObservedFading = 0u;
			uint32_t minObservedAnchors = 999u;
			for (int b = 25; b < 160; ++b) {
				fillInput(b);
				inst.stepBlock(buses, kBlock);
				scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, peakAbs, nonFin, softLim, overLim);
				GranimatorTestCounters mid{};
				granimator_get_test_counters(inst.alg, &mid);
				if (mid.fadingOutCount > maxObservedFading) maxObservedFading = mid.fadingOutCount;
				if (mid.anchorCount < minObservedAnchors) minObservedAnchors = mid.anchorCount;
			}

			// Disable stress & input -> verify zero backlog and exact silence settling.
			granimator_set_test_offer_stress(inst.alg, nullptr);
			float lastBlockMax = 0.0f;
			for (int b = 160; b < 1360; ++b) {
				std::fill(buses.begin(), buses.end(), 0.0f);
				inst.stepBlock(buses, kBlock);
				float blkMax = 0.0f;
				scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, blkMax, nonFin, softLim, overLim);
				if (blkMax > peakAbs) peakAbs = blkMax;
				if (b == 1359) lastBlockMax = blkMax;
			}

			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(aligned-bursts): read counters");
			CHECK(nonFin == 0u && overLim == 0u && softLim == 0u,
				"Aligned bursts: finite, <=5.0V, zero clipping at 1.0V fixture gain");
			CHECK(c.stolen > 0u && c.dropped > 0u,
				"Aligned bursts from full pool exercise both quiet-victim stealing and dropping");
			CHECK(c.anchorsStolen == 0u && c.attacksStolen == 0u && minObservedAnchors >= 2u,
				"Aligned bursts never steal protected anchors or voices in attack phase");
			CHECK(maxObservedFading > 0u,
				"Stealing engages click-safe 3 ms taper (fading-out voices counted in sounding occupancy)");
			CHECK(c.peakSounding == c.voiceCap && c.peakSounding <= c.voiceCap,
				"Aligned bursts reach full 32-voice cap (including taper slots) without exceeding it");
			CHECK(c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
				"Aligned bursts respect 8/64 admission cap and exact offer conservation (zero backlog)");
			CHECK(lastBlockMax == 0.0f && c.sounding == 0u,
				"Aligned bursts settle to exact 0.0f silence after input ends");

			recordSafetySummary({ "aligned_bursts_16", "Replace", kStatedFixtureGainV, peakAbs, nonFin, softLim, overLim,
				c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
				lastBlockMax == 0.0f });
		}

		// (4c) Attack-phase protection: when all 30 voices are fresh (< attackFrames), offers drop rather than steal.
		{
			constexpr int kBlock = 64;
			PluginInstance inst;
			CHECK(inst.init(f), "Safety(attack-protect): construct");
			inst.setParam(3, 1);
			inst.setParam(5, 1);

			GranimatorTestOfferStress st{};
			st.enabled = 1u;
			st.targetOccupancy = 30u;
			st.allowTransitionFill = 0u;
			st.grainLengthFrames = 2880u; // attackFrames = 720 frames (11.25 blocks)
			st.amp = 0.30f;
			granimator_set_test_offer_stress(inst.alg, &st);

			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			// 4 blocks fill 30 fresh voices (all ages <= 256 < 720 = attackFrames).
			for (int b = 0; b < 4; ++b) {
				inst.stepBlock(buses, kBlock);
			}
			// Block 4: inject 16 simultaneous normal offers while all 30 voices are still in attack phase.
			st.burstOffersPerBlock = 16u;
			st.burstPeriodBlocks = 1u;
			st.burstRemainingBlocks = 1u;
			granimator_set_test_offer_stress(inst.alg, &st);
			inst.stepBlock(buses, kBlock);

			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(attack-protect): read counters");
			CHECK_EQ_INT(c.attacksStolen, 0, "Zero attack-phase voices stolen");
			CHECK_EQ_INT(c.stolen, 0, "Zero steals while all 30 voices are in attack phase");
			CHECK(c.dropped >= 16u, "Excess offers are dropped when all pool slots are protected attacks");
		}
	}

	// 5. Tails (Decay = 100% + full-pool cross-fade tails -> abrupt silence -> exact 0.0f settling).
	{
		constexpr int kBlock = 64;
		constexpr int kDriveBlocks = 300;   // 0.4 s full-pool drive
		constexpr int kTailBlocks = 2000;   // 2.67 s tail decay
		PluginInstance inst;
		CHECK(inst.init(f), "Safety(tails): construct");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		inst.setParam(6, 0);
		inst.setParam(7, 1000);
		inst.setParam(8, 1000);
		inst.setParam(9, 1000);
		inst.setParam(10, 1000); // Max Decay

		GranimatorTestOfferStress st{};
		st.enabled = 1u;
		st.targetOccupancy = 30u;
		st.allowTransitionFill = 0u;
		st.grainLengthFrames = 2880u;
		st.amp = 0.40f;
		granimator_set_test_offer_stress(inst.alg, &st);

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		float peakAbs = 0.0f, lastBlockMax = 0.0f;
		uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
		for (int b = 0; b < kDriveBlocks + kTailBlocks; ++b) {
			if (b == kDriveBlocks - 1) {
				// Trigger a full-pool gesture cross-fade right before input drops to silence.
				inst.setParam(6, 1, true);
			}
			if (b == kDriveBlocks) {
				granimator_set_test_offer_stress(inst.alg, nullptr);
			}
			std::fill(buses.begin(), buses.end(), 0.0f);
			if (b < kDriveBlocks) {
				for (int i = 0; i < kBlock; ++i) {
					float t = static_cast<float>(b * kBlock + i) / kSr;
					buses[0 * kBlock + i] = kStatedFixtureGainV * (0.4f * std::sin(kTwoPiF * 110.0f * t) + 0.4f * std::sin(kTwoPiF * 880.0f * t) + 0.2f * std::sin(kTwoPiF * 3500.0f * t));
					buses[1 * kBlock + i] = kStatedFixtureGainV * (0.4f * std::sin(kTwoPiF * 110.0f * t) + 0.4f * std::sin(kTwoPiF * 990.0f * t) + 0.2f * std::sin(kTwoPiF * 4100.0f * t));
				}
			}
			inst.stepBlock(buses, kBlock);
			float blkMax = 0.0f;
			scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, blkMax, nonFin, softLim, overLim);
			if (blkMax > peakAbs) peakAbs = blkMax;
			if (b == kDriveBlocks + kTailBlocks - 1) lastBlockMax = blkMax;
		}
		GranimatorTestCounters c{};
		CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(tails): read counters");
		CHECK(nonFin == 0u && overLim == 0u && softLim == 0u,
			"Tails (Decay=100% + full-pool cross-fade): finite, <=5.0V, zero clipping at 1.0V fixture gain");
		CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
			"Tails: cap, scaled admission limit, and offer conservation hold");
		CHECK(lastBlockMax == 0.0f && c.sounding == 0u,
			"Tails: bounded persistence settles to exact 0.0f silence and 0 sounding voices");

		recordSafetySummary({ "tails_decay100", "Replace", kStatedFixtureGainV, peakAbs, nonFin, softLim, overLim,
			c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
			lastBlockMax == 0.0f });
	}

	// 6. Extreme Eurorack-level inputs (+/-5V, +/-10V, +/-12V rails, +/-20V spikes, NaN, +/-Inf, FLT_MAX)
	//    tested in BOTH Replace mode (final bus <= +/-5.0 V) and Add mode (plug-in contribution <= +/-5.0 V,
	//    existing finite bus preserved).
	{
		constexpr int kBlock = 64;
		constexpr int kExtremeBlocks = 300;
		constexpr int kRecoverBlocks = 1400;
		const float nanVal = std::numeric_limits<float>::quiet_NaN();
		const float infVal = std::numeric_limits<float>::infinity();
		const float maxVal = std::numeric_limits<float>::max();

		auto fillExtremeInput = [&](std::vector<float>& buses, int b) {
			for (int i = 0; i < kBlock; ++i) {
				float t = static_cast<float>(b * kBlock + i) / kSr;
				float vL = 0.0f, vR = 0.0f;
				if (b < 60) {
					vL = 5.0f * std::sin(kTwoPiF * 440.0f * t);
					vR = 5.0f * std::sin(kTwoPiF * 3300.0f * t);
				} else if (b < 120) {
					vL = 10.0f * std::sin(kTwoPiF * 120.0f * t);
					vR = 10.0f * std::sin(kTwoPiF * 2800.0f * t);
				} else if (b < 180) {
					// +/-12 V Eurorack power-rail square/sine extremes
					vL = (std::sin(kTwoPiF * 220.0f * t) >= 0.0f) ? 12.0f : -12.0f;
					vR = 12.0f * std::sin(kTwoPiF * 3500.0f * t);
				} else if (b < 240) {
					// +/-20 V fault spikes
					vL = 20.0f * std::sin(kTwoPiF * 500.0f * t);
					vR = -20.0f * std::sin(kTwoPiF * 3800.0f * t);
				} else {
					// Fault inputs: NaN, +Inf, -Inf, +FLT_MAX, -FLT_MAX mixed with +/-12 V
					int m = i % 8;
					if (m == 0) { vL = nanVal; vR = infVal; }
					else if (m == 1) { vL = -infVal; vR = nanVal; }
					else if (m == 2) { vL = maxVal; vR = -maxVal; }
					else { vL = 12.0f; vR = -12.0f; }
				}
				buses[0 * kBlock + i] = vL;
				buses[1 * kBlock + i] = vR;
			}
		};

		// (6a) Replace mode: final bus output MUST be finite and strictly within +/-5.0 V, even with NaN/Inf pre-existing bus.
		{
			PluginInstance inst;
			CHECK(inst.init(f), "Safety(extreme-Replace): construct");
			inst.setParam(3, 1); // Replace L
			inst.setParam(5, 1); // Replace R
			inst.setParam(6, 0);
			inst.setParam(7, 1000);
			inst.setParam(8, 1000);
			inst.setParam(9, 1000);
			inst.setParam(10, 500);

			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			float peakAbs = 0.0f, lastBlockMax = 0.0f;
			uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;
			for (int b = 0; b < kExtremeBlocks + kRecoverBlocks; ++b) {
				std::fill(buses.begin(), buses.end(), 0.0f);
				// Pre-seed output buses with hostile garbage in Replace mode to verify complete overwrite.
				for (int i = 0; i < kBlock; ++i) {
					buses[12 * kBlock + i] = (i & 1) ? nanVal : 99.0f;
					buses[13 * kBlock + i] = (i & 1) ? -infVal : -99.0f;
				}
				if (b < kExtremeBlocks) {
					fillExtremeInput(buses, b);
				}
				inst.stepBlock(buses, kBlock);
				float blkMax = 0.0f;
				scanSamples(&buses[12 * kBlock], &buses[13 * kBlock], kBlock, blkMax, nonFin, softLim, overLim);
				if (blkMax > peakAbs) peakAbs = blkMax;
				if (b == kExtremeBlocks + kRecoverBlocks - 1) lastBlockMax = blkMax;
			}
			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(extreme-Replace): read counters");
			CHECK(nonFin == 0u, "Extreme Eurorack Replace mode: zero non-finite output samples");
			CHECK(overLim == 0u && peakAbs <= kCitedBusLimitV,
				"Extreme Eurorack Replace mode: every sample strictly within +/-5.0 V bus limit");
			CHECK(peakAbs > kLinearHeadroomCeilingV && softLim > 0u,
				"Extreme Eurorack Replace mode: soft limiter engaged smoothly between 4.5 V and 5.0 V");
			CHECK(lastBlockMax == 0.0f && c.sounding == 0u,
				"Extreme Eurorack Replace mode: recovers to exact 0.0f silence after faults/extremes");
			CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
				"Extreme Eurorack Replace mode: cap, admission limit, and offer conservation hold");

			recordSafetySummary({ "extreme_eurorack", "Replace", 12.0f, peakAbs, nonFin, softLim, overLim,
				c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
				lastBlockMax == 0.0f });
		}

		// (6b) Add mode: plug-in contribution (out - prevBus) MUST be finite and strictly within +/-5.0 V,
		//      while pre-existing finite bus content is preserved unmodified.
		{
			PluginInstance inst;
			CHECK(inst.init(f), "Safety(extreme-Add): construct");
			inst.setParam(3, 0); // Add L
			inst.setParam(5, 0); // Add R
			inst.setParam(6, 0);
			inst.setParam(7, 1000);
			inst.setParam(8, 1000);
			inst.setParam(9, 1000);
			inst.setParam(10, 500);

			constexpr float kPrevBusL = 2.25f;
			constexpr float kPrevBusR = -2.25f;
			std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
			float contribL[kBlock];
			float contribR[kBlock];
			float peakContrib = 0.0f, peakFinalBus = 0.0f, lastContribMax = 0.0f;
			uint64_t nonFin = 0u, softLim = 0u, overLim = 0u;

			for (int b = 0; b < kExtremeBlocks + kRecoverBlocks; ++b) {
				std::fill(buses.begin(), buses.end(), 0.0f);
				for (int i = 0; i < kBlock; ++i) {
					buses[12 * kBlock + i] = kPrevBusL;
					buses[13 * kBlock + i] = kPrevBusR;
				}
				if (b < kExtremeBlocks) {
					fillExtremeInput(buses, b);
				}
				inst.stepBlock(buses, kBlock);

				for (int i = 0; i < kBlock; ++i) {
					float outL = buses[12 * kBlock + i];
					float outR = buses[13 * kBlock + i];
					if (std::isfinite(outL)) peakFinalBus = std::fmax(peakFinalBus, std::fabs(outL));
					if (std::isfinite(outR)) peakFinalBus = std::fmax(peakFinalBus, std::fabs(outR));
					contribL[i] = outL - kPrevBusL;
					contribR[i] = outR - kPrevBusR;
				}
				float blkMax = 0.0f;
				scanSamples(contribL, contribR, kBlock, blkMax, nonFin, softLim, overLim);
				if (blkMax > peakContrib) peakContrib = blkMax;
				if (b == kExtremeBlocks + kRecoverBlocks - 1) lastContribMax = blkMax;
			}
			GranimatorTestCounters c{};
			CHECK(granimator_get_test_counters(inst.alg, &c), "Safety(extreme-Add): read counters");
			CHECK(nonFin == 0u, "Extreme Eurorack Add mode: zero non-finite plug-in contribution samples");
			CHECK(overLim == 0u && peakContrib <= kCitedBusLimitV,
				"Extreme Eurorack Add mode: plug-in contribution strictly within +/-5.0 V bus limit");
			CHECK(peakFinalBus > kCitedBusLimitV,
				"Extreme Eurorack Add mode: preserves pre-existing shared bus content without clobbering/clamping it");
			CHECK(lastContribMax == 0.0f && c.sounding == 0u,
				"Extreme Eurorack Add mode: contribution settles to exact 0.0f (out == prevBus) after silence");
			CHECK(c.peakSounding <= c.voiceCap && c.maxBlockAdmissions <= 8u && c.offered == c.accepted + c.dropped,
				"Extreme Eurorack Add mode: cap, admission limit, and offer conservation hold");

			recordSafetySummary({ "extreme_eurorack", "Add(contrib)", 12.0f, peakContrib, nonFin, softLim, overLim,
				c.offered, c.accepted, c.dropped, c.stolen, c.sounding, c.peakSounding, c.maxBlockAdmissions, 8u, c.voiceCap,
				lastContribMax == 0.0f });
		}
	}
}

// ============================================================================
// Section 10: Desktop Timing Gate
// ============================================================================
struct TimingRunResult {
	std::string scenario;
	int targetVoices;
	int repeats;
	int blocksPerRepeat;
	double worstUs;
	double p99Us;
	double meanUs;
	double worstPctPeriod;
	uint64_t misses;      // > 1333.333 us (100% period)
	uint64_t overBudget;  // > 666.667 us (50% period)
	double sustainedRealVoices;
	uint32_t minRealVoices;
	uint32_t peakRealVoices;
	uint64_t offered;
	uint64_t accepted;
	uint64_t dropped;
	uint64_t stolen;
	uint64_t nonFiniteSamples;
	uint64_t clippedSamples;
	uint64_t overLimitSamples;
	float peakAbsV;
	bool passed;
};

static std::vector<TimingRunResult> gTimingResults;

static void testDesktopTimingGate(const _NT_factory* f) {
	// Stated operating point: stereo 48 kHz / 64 frames (numFramesBy4 = 16).
	constexpr int kBlock = 64;
	constexpr int kNumFramesBy4 = 16;
	constexpr float kSr = 48000.0f;
	constexpr float kTwoPiF = 6.28318530717958647692f;
	constexpr double kPeriodUs = (static_cast<double>(kBlock) / static_cast<double>(kSr)) * 1e6; // 1333.333 us
	constexpr double kBudgetUs = 0.5 * kPeriodUs;                                              //  666.667 us
	constexpr float kFixtureGainV = 1.0f;
	constexpr float kClipKneeV = 4.5f;
	constexpr float kBusLimitV = 5.0f;
	constexpr int kRepeats = 3;
	constexpr int kWarmupBlocks = 80;
	constexpr int kTimedBlocks = 750; // 1.000 s per repeat (3.000 s across 3 repeats)

	harness_set_nt_globals(48000u, 128u, 1);

	// Precompute deterministic stereo input blocks (full-spectrum +/-1.0 V coherent/rich signal)
	// so input synthesis is NOT inside the timed step() window.
	constexpr int kTotalBlocks = kWarmupBlocks + kTimedBlocks;
	std::vector<float> preInL(static_cast<size_t>(kTotalBlocks * kBlock));
	std::vector<float> preInR(static_cast<size_t>(kTotalBlocks * kBlock));
	for (int n = 0; n < kTotalBlocks * kBlock; ++n) {
		float t = static_cast<float>(n) / kSr;
		preInL[static_cast<size_t>(n)] = kFixtureGainV * (
			0.35f * std::sin(kTwoPiF * 110.0f * t) +
			0.35f * std::sin(kTwoPiF * 440.0f * t) +
			0.30f * std::sin(kTwoPiF * 3400.0f * t));
		preInR[static_cast<size_t>(n)] = kFixtureGainV * (
			0.35f * std::sin(kTwoPiF * 110.0f * t) +
			0.35f * std::sin(kTwoPiF * 660.0f * t) +
			0.30f * std::sin(kTwoPiF * 3900.0f * t));
	}

	auto runTimingScenario = [&](
		const std::string& label,
		int targetVoices,
		bool allowTransitionFill,
		uint32_t burstOffers,
		uint32_t burstPeriod,
		bool switchGestures,
		bool enforceExactTarget) -> TimingRunResult
	{
		TimingRunResult res{};
		res.scenario = label;
		res.targetVoices = targetVoices;
		res.repeats = kRepeats;
		res.blocksPerRepeat = kTimedBlocks;
		res.minRealVoices = 999u;

		std::vector<double> allBlockUs;
		allBlockUs.reserve(static_cast<size_t>(kRepeats * kTimedBlocks));
		double totalUs = 0.0;
		uint64_t totalSoundingSum = 0u;
		uint64_t totalBlocksCount = 0u;

		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);

		for (int rep = 0; rep < kRepeats; ++rep) {
			PluginInstance inst;
			CHECK(inst.init(f), "Timing gate: construct instance");
			inst.setParam(3, 1);    // Replace L
			inst.setParam(5, 1);    // Replace R
			inst.setParam(6, 0);    // Fireworks
			// Size=100% exercises the full complementary attack/body split + Size-warped Hann worst-case path.
			inst.setParam(7, switchGestures ? 1000 : 0);
			inst.setParam(8, 1000); // Spread = 100%
			inst.setParam(9, 1000); // Size = 100% (worst-case DSP branch)
			inst.setParam(10, 1000);// Decay = 100%

			GranimatorTestOfferStress st{};
			st.enabled = 1u;
			st.targetOccupancy = static_cast<uint32_t>(targetVoices);
			st.allowTransitionFill = allowTransitionFill ? 1u : 0u;
			st.burstOffersPerBlock = 0u; // Burst starts after warmup fills the pool
			st.burstPeriodBlocks = burstPeriod > 0u ? burstPeriod : 1u;
			st.burstRemainingBlocks = 0u;
			st.grainLengthFrames = 2880u; // 60 ms real Hann grains
			st.anchorCount = 2u;
			st.amp = 0.40f;
			granimator_set_test_offer_stress(inst.alg, &st);

			// Warmup: bring pool to full target occupancy and warm caches.
			for (int b = 0; b < kWarmupBlocks; ++b) {
				std::memcpy(&buses[0 * kBlock], &preInL[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
				std::memcpy(&buses[1 * kBlock], &preInR[static_cast<size_t>(b * kBlock)], kBlock * sizeof(float));
				inst.stepBlock(buses, kBlock);
			}

			// Activate burst stimulus (if configured) and reset counters before timed measurement window.
			if (burstOffers > 0u) {
				st.burstOffersPerBlock = burstOffers;
				st.burstRemainingBlocks = 0xFFFFFFFFu;
				granimator_set_test_offer_stress(inst.alg, &st);
			}
			granimator_reset_test_counters(inst.alg);

			int curGesture = 0;
			for (int b = 0; b < kTimedBlocks; ++b) {
				if (switchGestures && b > 0 && (b % 30) == 0) {
					curGesture = (curGesture + 1) % 3;
					inst.setParam(6, static_cast<int16_t>(curGesture), true);
				}
				int srcBlk = kWarmupBlocks + b;
				std::memcpy(&buses[0 * kBlock], &preInL[static_cast<size_t>(srcBlk * kBlock)], kBlock * sizeof(float));
				std::memcpy(&buses[1 * kBlock], &preInR[static_cast<size_t>(srcBlk * kBlock)], kBlock * sizeof(float));

				auto t0 = std::chrono::steady_clock::now();
				{
					RtStepGuard guard;
					f->step(inst.alg, buses.data(), kNumFramesBy4);
				}
				auto t1 = std::chrono::steady_clock::now();
				gRtTotalGuardedSteps.fetch_add(1u, std::memory_order_relaxed);

				double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
				allBlockUs.push_back(us);
				totalUs += us;
				if (us > res.worstUs) res.worstUs = us;
				if (us > kPeriodUs) ++res.misses;
				if (us > kBudgetUs) ++res.overBudget;

				const float* outL = &buses[12 * kBlock];
				const float* outR = &buses[13 * kBlock];
				for (int i = 0; i < kBlock; ++i) {
					const float vals[2] = { outL[i], outR[i] };
					for (int ch = 0; ch < 2; ++ch) {
						float x = vals[ch];
						if (!std::isfinite(x)) {
							++res.nonFiniteSamples;
						} else {
							float ax = std::fabs(x);
							if (ax > res.peakAbsV) res.peakAbsV = ax;
							if (ax > kClipKneeV) ++res.clippedSamples;
							if (ax > kBusLimitV) ++res.overLimitSamples;
						}
					}
				}

				GranimatorTestCounters cBlk{};
				granimator_get_test_counters(inst.alg, &cBlk);
				totalSoundingSum += cBlk.sounding;
				++totalBlocksCount;
				if (cBlk.sounding < res.minRealVoices) res.minRealVoices = cBlk.sounding;
				if (cBlk.sounding > res.peakRealVoices) res.peakRealVoices = cBlk.sounding;
			}

			GranimatorTestCounters cRep{};
			granimator_get_test_counters(inst.alg, &cRep);
			res.offered += cRep.offered;
			res.accepted += cRep.accepted;
			res.dropped += cRep.dropped;
			res.stolen += cRep.stolen;
			CHECK(cRep.peakSounding <= cRep.voiceCap, "Timing gate: peak sounding <= compile-time cap");
			CHECK(cRep.maxBlockAdmissions <= 8u, "Timing gate: per-block admissions <= 8/64");
		}

		std::sort(allBlockUs.begin(), allBlockUs.end());
		size_t p99Idx = (allBlockUs.size() * 99u) / 100u;
		if (p99Idx >= allBlockUs.size()) p99Idx = allBlockUs.size() - 1u;
		res.p99Us = allBlockUs[p99Idx];
		res.meanUs = totalUs / static_cast<double>(allBlockUs.size());
		res.worstPctPeriod = (res.worstUs / kPeriodUs) * 100.0;
		res.sustainedRealVoices = static_cast<double>(totalSoundingSum) / static_cast<double>(totalBlocksCount);

		bool occupancyReached = enforceExactTarget
			? (res.peakRealVoices >= static_cast<uint32_t>(targetVoices)
				&& res.peakRealVoices <= 32u
				&& res.sustainedRealVoices >= static_cast<double>(targetVoices) - 0.5)
			: (res.peakRealVoices == 32u && res.sustainedRealVoices >= 29.0);
		res.passed = (res.misses == 0u) && (res.overBudget == 0u) && (res.worstUs <= kBudgetUs)
			&& (res.nonFiniteSamples == 0u) && (res.clippedSamples == 0u) && (res.overLimitSamples == 0u)
			&& occupancyReached;

		std::printf(
			"  [Timing:%-22s] worst=%.1f us (%.2f%%) p99=%.1f mean=%.1f | misses=%llu over50%%=%llu | "
			"voices: sust=%.2f min=%u peak=%u | off=%llu acc=%llu drop=%llu steal=%llu | peakV=%.3fV [%s]\n",
			res.scenario.c_str(), res.worstUs, res.worstPctPeriod, res.p99Us, res.meanUs,
			static_cast<unsigned long long>(res.misses),
			static_cast<unsigned long long>(res.overBudget),
			res.sustainedRealVoices, res.minRealVoices, res.peakRealVoices,
			static_cast<unsigned long long>(res.offered),
			static_cast<unsigned long long>(res.accepted),
			static_cast<unsigned long long>(res.dropped),
			static_cast<unsigned long long>(res.stolen),
			res.peakAbsV, res.passed ? "PASS" : "FAIL");

		gTimingResults.push_back(res);
		return res;
	};

	// A. Stepped, bracketed, and repeated actual concurrent occupancy (8 -> 16 -> 24 -> 28 -> 30 -> 31 -> 32).
	const int steppedCounts[7] = { 8, 16, 24, 28, 30, 31, 32 };
	int highestPassingCeiling = 0;
	for (int idx = 0; idx < 7; ++idx) {
		int nVoices = steppedCounts[idx];
		char nameBuf[32];
		std::snprintf(nameBuf, sizeof(nameBuf), "stepped_%02dv", nVoices);
		TimingRunResult r = runTimingScenario(nameBuf, nVoices, nVoices > 30, 0u, 1u, false, true);
		CHECK(r.passed, "Stepped concurrent occupancy run passes timing gate (<=50% period, 0 misses, 0 clips, target reached)");
		if (r.passed && nVoices > highestPassingCeiling) {
			highestPassingCeiling = nVoices;
		}
	}

	// B. Full-pool overload (30 sustained + 16 offers EVERY block -> steals to 32 + drops excess).
	{
		TimingRunResult r = runTimingScenario("full_pool_overload", 30, false, 16u, 1u, false, false);
		CHECK(r.passed, "Full-pool overload passes desktop timing gate");
		CHECK(r.stolen > 0u && r.dropped > 0u, "Full-pool overload exercises both steals and drops");
	}

	// C. Full-pool aligned bursts (30 sustained + 16-start aligned bursts every 20 ms -> steals to 32 + drops excess).
	{
		TimingRunResult r = runTimingScenario("full_pool_bursts_16", 30, false, 16u, 15u, false, false);
		CHECK(r.passed, "Full-pool aligned 16-start bursts pass desktop timing gate");
		CHECK(r.stolen > 0u && r.dropped > 0u, "Full-pool aligned bursts exercise both steals and drops");
	}

	// D. Full-pool gesture switching (30 sustained + Gesture switches every 40 ms -> 25 ms xfade + 2 transition reserves -> 32).
	{
		TimingRunResult r = runTimingScenario("full_pool_gesture_sw", 30, false, 0u, 1u, true, false);
		CHECK(r.passed, "Full-pool gesture switching passes desktop timing gate");
	}

	CHECK_EQ_INT(highestPassingCeiling, 32, "Desktop timing-only ceiling reaches upper trial cap of 32 voices");
	std::printf(
		"  [Timing Summary] operating_point=48kHz/64f(1333.3us) budget<=666.7us | "
		"timing_only_ceiling=%d voices | timing_plus_listening_ceiling=PENDING | "
		"delivered_cap=32 (PROVISIONAL; hardware & listening qualification PENDING)\n",
		highestPassingCeiling);
}

// ============================================================================
// Section 11: Real-Time Discipline Guard & Memory Budget Audit
// ============================================================================
static void* volatile gRtProbeSink = nullptr;

static void testRealtimeDisciplineAndMemoryBudget(const _NT_factory* f) {
	// 1. Verify zero allocations, locks, or I/O across ALL step() calls run so far (tests 1..10).
	const uint64_t stepsBeforeFallback = gRtTotalGuardedSteps.load(std::memory_order_relaxed);
	const uint64_t newBefore = gRtStepNewCalls.load(std::memory_order_relaxed);
	const uint64_t delBefore = gRtStepDeleteCalls.load(std::memory_order_relaxed);
	const uint64_t malBefore = gRtStepMallocEvents.load(std::memory_order_relaxed);
	const uint64_t mtxBefore = gRtStepMutexLocks.load(std::memory_order_relaxed);
	const uint64_t ioBefore = gRtStepIoCalls.load(std::memory_order_relaxed);

	// 2. Also exercise step() with NT_globals.workBuffer == NULL (bounded stack-chunk fallback) under RT guard.
	{
		harness_set_nt_globals(48000u, 128u, 0); // Disable workBuffer to test stack fallback
		PluginInstance inst;
		CHECK(inst.init(f), "RT(fallback): construct with workBuffer=NULL");
		inst.setParam(3, 1);
		inst.setParam(5, 1);
		inst.setParam(6, 0);
		inst.setParam(7, 1000);
		inst.setParam(8, 1000);
		inst.setParam(9, 1000);
		inst.setParam(10, 1000);

		constexpr int kBlock = 128; // > 64-frame fallback chunk to exercise multi-chunk fallback loop
		std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * kBlock, 0.0f);
		for (int b = 0; b < 40; ++b) {
			for (int i = 0; i < kBlock; ++i) {
				float t = static_cast<float>(b * kBlock + i) / 48000.0f;
				buses[0 * kBlock + i] = 0.8f * std::sin(6.28318530717958647692f * 440.0f * t);
				buses[1 * kBlock + i] = 0.8f * std::sin(6.28318530717958647692f * 3200.0f * t);
			}
			inst.stepBlock(buses, kBlock);
		}
		harness_set_nt_globals(48000u, 128u, 1);
	}

	const uint64_t totalGuardedSteps = gRtTotalGuardedSteps.load(std::memory_order_relaxed);
	const uint64_t stepNew = gRtStepNewCalls.load(std::memory_order_relaxed);
	const uint64_t stepDel = gRtStepDeleteCalls.load(std::memory_order_relaxed);
	const uint64_t stepMal = gRtStepMallocEvents.load(std::memory_order_relaxed);
	const uint64_t stepMtx = gRtStepMutexLocks.load(std::memory_order_relaxed);
	const uint64_t stepIo = gRtStepIoCalls.load(std::memory_order_relaxed);

	CHECK(stepsBeforeFallback > 5000u && totalGuardedSteps > stepsBeforeFallback,
		"RT guard observed thousands of real step() calls (including fallback scratch path)");
	CHECK_EQ_INT(newBefore, 0, "Zero operator new calls inside step()");
	CHECK_EQ_INT(delBefore, 0, "Zero operator delete calls inside step()");
	CHECK_EQ_INT(malBefore, 0, "Zero malloc/free events inside step()");
	CHECK_EQ_INT(mtxBefore, 0, "Zero pthread_mutex_lock/trylock calls inside step()");
	CHECK_EQ_INT(ioBefore, 0, "Zero write I/O calls inside step()");
	CHECK_EQ_INT(stepNew, 0, "Zero operator new calls inside step() including stack fallback");
	CHECK_EQ_INT(stepDel, 0, "Zero operator delete calls inside step() including stack fallback");
	CHECK_EQ_INT(stepMal, 0, "Zero malloc/free events inside step() including stack fallback");
	CHECK_EQ_INT(stepMtx, 0, "Zero mutex lock calls inside step() including stack fallback");
	CHECK_EQ_INT(stepIo, 0, "Zero write I/O calls inside step() including stack fallback");

	// 3. Self-test the RT guard hooks with synthetic probes to prove the interposers actively detect violations.
	uint64_t probeNew = 0u, probeDel = 0u, probeMal = 0u, probeMtx = 0u, probeIo = 0u;
	{
		pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
		{
			RtStepGuard guard;
			int* pNew = new int(7);
			gRtProbeSink = pNew;
			void* pMal = std::malloc(64u);
			gRtProbeSink = pMal;
			pthread_mutex_lock(&m);
			pthread_mutex_unlock(&m);
			const char emptyMsg[] = "";
			ssize_t w = write(1, emptyMsg, 0u);
			(void)w;
			delete pNew;
			std::free(pMal);
		}
		probeNew = gRtStepNewCalls.load(std::memory_order_relaxed) - stepNew;
		probeDel = gRtStepDeleteCalls.load(std::memory_order_relaxed) - stepDel;
		probeMal = gRtStepMallocEvents.load(std::memory_order_relaxed) - stepMal;
		probeMtx = gRtStepMutexLocks.load(std::memory_order_relaxed) - stepMtx;
		probeIo = gRtStepIoCalls.load(std::memory_order_relaxed) - stepIo;
	}
	CHECK(probeNew >= 1u && probeDel >= 1u, "RT guard self-test: operator new/delete interposers fire");
#ifdef __APPLE__
	CHECK(probeMal >= 2u, "RT guard self-test: macOS malloc_logger interposer fires");
#else
	(void)probeMal;
#endif
	CHECK(probeMtx >= 1u, "RT guard self-test: pthread_mutex_lock interposer fires");
	CHECK(probeIo >= 1u, "RT guard self-test: write I/O interposer fires");

	// 4. Memory budget check from calculateRequirements().
	_NT_algorithmRequirements req{};
	f->calculateRequirements(req, nullptr);
	CHECK(req.sram > 0u && req.sram <= 2048u, "Dynamic SRAM per-instance shell compact");
	CHECK(req.dtc > 0u && req.dtc <= 8192u, "Dynamic DTC per-instance hot state well within budget");
	CHECK_EQ_INT(req.dram, 131072u * 2u * sizeof(float), "Dynamic DRAM shared stereo history == 1,048,576 B (1 MiB)");
	CHECK_EQ_INT(req.itc, 0u, "Dynamic per-instance ITC == 0 B");

	std::printf(
		"  [RT Guard] guarded_steps=%llu | step_new=%llu step_del=%llu step_malloc=%llu step_mutex=%llu step_io=%llu | "
		"self_test(new=%llu del=%llu mal=%llu mtx=%llu io=%llu)\n",
		static_cast<unsigned long long>(totalGuardedSteps),
		static_cast<unsigned long long>(stepNew),
		static_cast<unsigned long long>(stepDel),
		static_cast<unsigned long long>(stepMal),
		static_cast<unsigned long long>(stepMtx),
		static_cast<unsigned long long>(stepIo),
		static_cast<unsigned long long>(probeNew),
		static_cast<unsigned long long>(probeDel),
		static_cast<unsigned long long>(probeMal),
		static_cast<unsigned long long>(probeMtx),
		static_cast<unsigned long long>(probeIo));
	std::printf(
		"  [Memory Budget] dynamic per-instance (host w/ test counters): sram=%u B, dtc=%u B, dram=%u B, itc=%u B\n",
		req.sram, req.dtc, req.dram, req.itc);

	// 5. Write deterministic Markdown summary to out/safety_timing_report.md (outside RT guard).
	::mkdir("out", 0755);
	FILE* fp = std::fopen("out/safety_timing_report.md", "w");
	if (fp) {
		std::fprintf(fp, "# Granimator Safety, Real-Time Discipline, Memory Budget & Desktop Timing Gate Report\n\n");
		std::fprintf(fp, "## Bus-Voltage Limit & Scope\n");
		std::fprintf(fp, "- **Limit:** `+/-5.0 V` Eurorack audio bus scaling.\n");
		std::fprintf(fp, "- **Scope:** Applies to Granimator's own output contribution (linear for `|x| <= 4.5 V`, smooth soft saturation in `(4.5, 5.0] V`, hard-clamped at `+/-5.0 V`, non-finite guarded to `0.0 V`). In Replace mode this is also the final bus value; in Add mode Granimator sums its bounded contribution onto pre-existing bus content without clipping other algorithms.\n");
		std::fprintf(fp, "- **Stated fixture gain (no-clipping assertion):** `+/-1.0 V` peak (`0 dBV`), asserting `|sample| <= 4.5 V` (zero soft-limiting and zero clipping).\n\n");

		std::fprintf(fp, "## Overload & Numeric Safety Fixtures\n\n");
		std::fprintf(fp, "| Fixture | Mode | Fixture Gain | Peak | Non-Finite | Soft-Limited (>4.5V) | Over Limit (>5.0V) | Offered | Accepted | Dropped | Stolen | End Sounding | Peak Sounding / Cap | Max Block Adm / Cap | Exact 0 Settled |\n");
		std::fprintf(fp, "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |\n");
		for (size_t i = 0; i < gSafetySummaries.size(); ++i) {
			const SafetyFixtureSummary& s = gSafetySummaries[i];
			std::fprintf(fp, "| `%s` | %s | %.1f V | %.4f V | %llu | %llu | %llu | %llu | %llu | %llu | %llu | %u | %u / %u | %u / %u | %s |\n",
				s.name.c_str(), s.mode.c_str(), s.fixtureGainV, s.peakAbsV,
				static_cast<unsigned long long>(s.nonFiniteCount),
				static_cast<unsigned long long>(s.softLimitedCount),
				static_cast<unsigned long long>(s.overBusLimitCount),
				static_cast<unsigned long long>(s.offered),
				static_cast<unsigned long long>(s.accepted),
				static_cast<unsigned long long>(s.dropped),
				static_cast<unsigned long long>(s.stolen),
				s.endSounding, s.peakSounding, s.voiceCap,
				s.maxBlockAdmissions, s.scaledAdmissionLimit,
				s.exactSilenceSettled ? "yes" : "n/a");
		}
		std::fprintf(fp, "\n## Real-Time Discipline Guard\n\n");
		std::fprintf(fp, "- Guarded `step()` calls executed: `%llu` (including `NT_globals.workBuffer == NULL` fallback)\n", static_cast<unsigned long long>(totalGuardedSteps));
		std::fprintf(fp, "- `operator new`: `%llu`, `operator delete`: `%llu`, `malloc/free` events: `%llu`, `pthread_mutex_lock/trylock`: `%llu`, `write` I/O: `%llu`\n",
			static_cast<unsigned long long>(stepNew), static_cast<unsigned long long>(stepDel),
			static_cast<unsigned long long>(stepMal), static_cast<unsigned long long>(stepMtx),
			static_cast<unsigned long long>(stepIo));
		std::fprintf(fp, "- Interposer self-test probes detected: `new=%llu, del=%llu, malloc=%llu, mutex=%llu, io=%llu`\n\n",
			static_cast<unsigned long long>(probeNew), static_cast<unsigned long long>(probeDel),
			static_cast<unsigned long long>(probeMal), static_cast<unsigned long long>(probeMtx),
			static_cast<unsigned long long>(probeIo));

		std::fprintf(fp, "## Desktop Timing Gate\n\n");
		std::fprintf(fp, "- **Operating point:** Stereo `48 kHz / 64 frames` (`numFramesBy4 = 16`, period = `1.333 ms` / `1333.3 us`, 50%% budget = `<= 0.667 ms` / `666.7 us`), worst-case DSP path (`Size = 100%%`, `Spread = 100%%`, `Decay = 100%%`).\n");
		std::fprintf(fp, "- **Repeats:** `%d` repeats x `%d` timed blocks (`1.0 s` per repeat, `3.0 s` total per scenario) after `%d`-block warmup.\n\n",
			3, 750, 80);
		std::fprintf(fp, "| Scenario | Target | Worst (us) | %% Period | p99 (us) | Mean (us) | Misses | >50%% | Sustained Voices | Min / Peak Voices | Offered | Accepted | Dropped | Stolen | Peak V | Non-Fin / Clip | Status |\n");
		std::fprintf(fp, "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |\n");
		for (size_t i = 0; i < gTimingResults.size(); ++i) {
			const TimingRunResult& r = gTimingResults[i];
			std::fprintf(fp, "| `%s` | %d | %.2f | %.2f%% | %.2f | %.2f | %llu | %llu | %.2f | %u / %u | %llu | %llu | %llu | %llu | %.3f V | %llu / %llu | %s |\n",
				r.scenario.c_str(), r.targetVoices, r.worstUs, r.worstPctPeriod, r.p99Us, r.meanUs,
				static_cast<unsigned long long>(r.misses),
				static_cast<unsigned long long>(r.overBudget),
				r.sustainedRealVoices, r.minRealVoices, r.peakRealVoices,
				static_cast<unsigned long long>(r.offered),
				static_cast<unsigned long long>(r.accepted),
				static_cast<unsigned long long>(r.dropped),
				static_cast<unsigned long long>(r.stolen),
				r.peakAbsV,
				static_cast<unsigned long long>(r.nonFiniteSamples),
				static_cast<unsigned long long>(r.clippedSamples),
				r.passed ? "PASS" : "FAIL");
		}
		std::fprintf(fp, "\n### Ceilings & Qualification Status\n");
		std::fprintf(fp, "- **Delivered compile-time physical voice cap (`kMaxVoices`):** `32` (including `kTransitionReserve = 2`) — **PROVISIONAL**.\n");
		std::fprintf(fp, "- **Desktop timing-only ceiling (Apple M1 Max, macOS, stereo 48 kHz / 64 frames):** `32` physical voices.\n");
		std::fprintf(fp, "- **Timing-plus-listening ceiling:** **PENDING** (human blind-listening qualification not yet run).\n");
		std::fprintf(fp, "- **Hardware qualification (physical disting NT <50%% CPU, zero glitches at delivered cap):** **PENDING**.\n");
		std::fprintf(fp, "- **Blind listening qualification (delivered kit, two listeners >=8/10):** **PENDING**.\n");
		std::fclose(fp);
	}
}

} // namespace

int main() {
#ifdef __APPLE__
	malloc_logger = harnessMallocLogger;
#endif
	std::printf("=== Granimator Host-Independent Test Harness ===\n");
	harness_set_nt_globals(48000u, 128u, 1);

	const _NT_factory* f = getPrimaryFactory();
	if (f) {
		std::printf("1. Factory metadata & memory requirements...\n");
		testFactoryAndMemoryRequirements(f);

		std::printf("2. Parameter surface, bounds, labels & pages...\n");
		testParameterSurfaceAndPages(f);

		std::printf("3. Preset/state recall round trip...\n");
		testPresetRecallRoundTrip(f);

		std::printf("4. Stereo bus routing & Add/Replace modes...\n");
		testStereoBusRoutingAndAddReplace(f);

		std::printf("5. Shared-history Hann-windowed untransposed grain renderer...\n");
		testHannUntransposedGrainRenderer(f);

		std::printf("6. Band analysis: hysteresis, quiet-input holdoff & no fabrication...\n");
		testBandAnalysisHysteresisHoldoffAndNoFabrication(f);

		std::printf("7. Gestures: Fireworks, Vortex & Black Hole traces, renders & Spread bounds...\n");
		testGestureSwellReleaseTracesAndRenders(f);

		std::printf("8. Controls (Speed, Spread, Size vs foil, Decay) & click-free transitions...\n");
		testControlsAndClickFreeTransitions(f);

		std::printf("9. Overload & numeric safety fixtures (+/-5.0 V bus limit, Replace & Add)...\n");
		testOverloadAndNumericSafety(f);

		std::printf("10. Desktop timing gate at stereo 48 kHz / 64 frames (1.333 ms)...\n");
		testDesktopTimingGate(f);

		std::printf("11. Real-time step() discipline guard & memory budget audit...\n");
		testRealtimeDisciplineAndMemoryBudget(f);
	}

	if (gFailures > 0) {
		std::fprintf(stderr, "FAILED: %d check(s) failed.\n", gFailures);
		return 1;
	}
	std::printf("PASS: All Granimator foundation, band-analysis, gesture, control, transition, safety, RT-discipline, and desktop timing-gate tests passed.\n");
	return 0;
}
