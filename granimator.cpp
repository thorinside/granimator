/*
 * Granimator — Expert Sleepers disting NT stereo granular motion effect
 * Community GUID: ThG8 ('Th' thorinside namespace + 'G8')
 * API baseline: distingNT API v13
 */

#include <distingnt/api.h>
#include "granimator_counters.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <new>

namespace {

// --- Compile-time constants ---
static constexpr uint32_t kPluginGuid = NT_MULTICHAR('T', 'h', 'G', '8');

// Shared stereo input history in DRAM (power-of-two for mask wrap-around).
// 131072 frames = 2.73 s at 48 kHz (1.365 s at 96 kHz), 1 MiB in DRAM.
static constexpr uint32_t kHistoryFrames = 131072u;
static constexpr uint32_t kHistoryMask = kHistoryFrames - 1u;

// Single compile-time physical voice cap (counts normal, anchor, attack,
// release, cross-fade/steal-taper, and transition-reserve slots).
static constexpr int kMaxVoices = 32;
static constexpr int kTransitionReserve = 2;
static constexpr int kNormalVoiceLimit = kMaxVoices - kTransitionReserve;

// Per-block admission limit scaled from numFramesBy4 * 4 (8 per 64 frames).
static constexpr int kAdmissionsPer64Frames = 8;

// Hann window LUT in per-instance DTC (256 intervals + 1 guard sample).
static constexpr int kHannTableSize = 256;

// Eurorack audio bus voltage ceiling (+/-5.0 V).
// Applies to Granimator's own output contribution (equals final bus in Replace mode;
// summed onto existing bus content in Add mode without clipping other algorithms).
static constexpr float kBusVoltageLimit = 5.0f;
static constexpr float kSoftLimitKnee = 4.5f;
static constexpr float kInputSanitizeCeiling = 100.0f;
static constexpr float kHeadroomThreshold = 2.4f;
static constexpr float kHeadroomAttackSec = 0.0005f;
static constexpr float kHeadroomReleaseSec = 0.040f;

// Fallback stack chunk size when NT_globals.workBuffer is unavailable or too small.
static constexpr int kFallbackScratchFrames = 64;

// Default grain geometry at 48 kHz reference (Size=50% gives 40 ms).
static constexpr float kMinGrainSeconds = 0.020f;      // 20 ms
static constexpr float kMaxGrainSeconds = 0.060f;      // 60 ms
static constexpr float kMaxBoundedGrainSeconds = 0.090f; // Hard upper bound on any single grain
static constexpr float kStealFadeSeconds = 0.003f;     // 3 ms click-safe steal taper
static constexpr float kGestureXfadeSeconds = 0.025f;  // 25 ms gesture cross-fade
static constexpr float kParamSmoothSeconds = 0.008f;   // 8 ms per-parameter smoothing
static constexpr float kSizeSplitCutoffHz = 900.0f;    // Complementary attack/body split
static constexpr float kMaxTrailSeconds = 0.900f;      // Hard bound on post-input trail persistence
static constexpr uint32_t kDefaultGrainDelayFrames = 64u;
static constexpr float kDenormalFlush = 1e-20f;

// --- Band analysis constants (documented in README.md) ---
// 4th-order Linkwitz-Riley-style crossover (cascaded 2nd-order Butterworth TDF-II biquads).
static constexpr float kLowCrossoverHz = 200.0f;
static constexpr float kHighCrossoverHz = 2200.0f;
static constexpr float kSqrt2 = 1.4142135623730951f;

// Smoothed summed-channel power envelope time constants (seconds, symmetric true-power one-pole).
static constexpr float kEnvTotalSmoothSec = 0.015f;
static constexpr float kEnvLowSmoothSec = 0.035f;
static constexpr float kEnvMidSmoothSec = 0.020f;
static constexpr float kEnvHighSmoothSec = 0.012f;
static constexpr float kVortexMidDriveAttackSec = 0.015f;
static constexpr float kVortexMidDriveReleaseSec = 0.120f;

// Quiet-input holdoff thresholds on broadband summed power (L^2 + R^2, in V^2).
static constexpr float kHoldoffOpenPower = 0.0010f;   // ~0.0316 V stereo RMS (-30 dBV)
static constexpr float kHoldoffClosePower = 0.0004f;  // ~0.0200 V stereo RMS (-34 dBV)

// Per-band Schmitt hysteresis thresholds (power in V^2 + minimum spectral share guard).
static constexpr float kLowOpenPower = 0.020f;
static constexpr float kLowClosePower = 0.008f;
static constexpr float kLowOpenShare = 0.12f;
static constexpr float kLowCloseShare = 0.06f;

static constexpr float kMidOpenPower = 0.020f;
static constexpr float kMidClosePower = 0.008f;
static constexpr float kMidOpenShare = 0.12f;
static constexpr float kMidCloseShare = 0.06f;

static constexpr float kHighOpenPower = 0.015f;
static constexpr float kHighClosePower = 0.006f;
static constexpr float kHighOpenShare = 0.10f;
static constexpr float kHighCloseShare = 0.05f;

// Fireworks qualified-release and scatter parameters.
static constexpr float kFireworksRingMinPower = 0.008f;
static constexpr float kFireworksRingQualifySec = 0.150f;
static constexpr float kFireworksReleaseRatio = 0.25f;
static constexpr int kFireworksReleaseWavesMin = 3;
static constexpr int kFireworksReleaseWavesMax = 9;
static constexpr float kFireworksReleaseWaveSpacingSec = 0.030f;
static constexpr float kFireworksReleaseCooldownSec = 0.250f;
static constexpr float kFireworksRadiusAttackSec = 0.020f;
static constexpr float kFireworksRadiusReleaseSec = 0.140f;

// Vortex orbit acceleration and coasting time constants.
static constexpr float kVortexAccelSec = 0.080f;
static constexpr float kVortexCoastFastSec = 0.220f;
static constexpr float kVortexCoastMidSec = 0.450f;
static constexpr float kVortexCoastSlowSec = 0.850f;

// Black Hole bass-driven pull and release-fragment escape parameters.
static constexpr float kBlackHolePullAttackSec = 0.035f;
static constexpr float kBlackHolePullReleaseSec = 0.110f;
static constexpr float kBlackHoleEscapeMinPeak = 0.30f;
static constexpr float kBlackHoleEscapeMinHoldSec = 0.060f;
static constexpr float kBlackHoleEscapeDropRatio = 0.45f;
static constexpr int kBlackHoleEscapeFragmentsMin = 2;
static constexpr int kBlackHoleEscapeFragmentsMax = 8;
static constexpr float kBlackHoleEscapeSpacingSec = 0.035f;
static constexpr float kBlackHoleEscapeCooldownSec = 0.250f;

static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kHalfPi = 1.57079632679489661923f;
static constexpr float kTwoPi = 6.28318530717958647692f;

// --- Parameter definitions ---
enum GestureMode {
	kGestureFireworks = 0,
	kGestureVortex = 1,
	kGestureBlackHole = 2,
	kNumGestures = 3
};

enum ParamIndex {
	kParamInputL = 0,
	kParamInputR,
	kParamOutputL,
	kParamOutputLMode,
	kParamOutputR,
	kParamOutputRMode,
	kParamGesture,
	kParamSpeed,
	kParamSpread,
	kParamSize,
	kParamDecay,
	kNumParams
};

static char const* const kGestureStrings[] = {
	"Fireworks",
	"Vortex",
	"Black Hole",
	NULL
};

static const _NT_parameter kParameters[] = {
	NT_PARAMETER_AUDIO_INPUT("Input L", 1, 1)
	NT_PARAMETER_AUDIO_INPUT("Input R", 1, 2)
	NT_PARAMETER_AUDIO_OUTPUT_WITH_MODE("Output L", 1, 13)
	NT_PARAMETER_AUDIO_OUTPUT_WITH_MODE("Output R", 1, 14)
	{ .name = "Gesture", .min = 0, .max = 2, .def = 0, .unit = kNT_unitEnum, .scaling = kNT_scalingNone, .enumStrings = kGestureStrings },
	{ .name = "Speed", .min = 0, .max = 1000, .def = 500, .unit = kNT_unitPercent, .scaling = kNT_scaling10, .enumStrings = NULL },
	{ .name = "Spread", .min = 0, .max = 1000, .def = 750, .unit = kNT_unitPercent, .scaling = kNT_scaling10, .enumStrings = NULL },
	{ .name = "Size", .min = 0, .max = 1000, .def = 500, .unit = kNT_unitPercent, .scaling = kNT_scaling10, .enumStrings = NULL },
	{ .name = "Decay", .min = 0, .max = 1000, .def = 500, .unit = kNT_unitPercent, .scaling = kNT_scaling10, .enumStrings = NULL },
};

static_assert(ARRAY_SIZE(kParameters) == kNumParams, "Parameter table mismatch");

static const uint8_t kPageMotion[] = {
	kParamGesture,
	kParamSpeed,
	kParamSpread,
	kParamSize,
	kParamDecay,
};

static const uint8_t kPageRouting[] = {
	kParamInputL,
	kParamInputR,
	kParamOutputL,
	kParamOutputLMode,
	kParamOutputR,
	kParamOutputRMode,
};

static const _NT_parameterPage kPages[] = {
	{ .name = "Motion", .numParams = ARRAY_SIZE(kPageMotion), .group = 0, .unused = { 0, 0 }, .params = kPageMotion },
	{ .name = "Routing", .numParams = ARRAY_SIZE(kPageRouting), .group = 0, .unused = { 0, 0 }, .params = kPageRouting },
};

static const _NT_parameterPages kParameterPages = {
	.numPages = ARRAY_SIZE(kPages),
	.pages = kPages,
};

// --- Helper math (no external libm symbol dependency in hot path) ---
static inline float clampf(float x, float lo, float hi) {
	return x < lo ? lo : (x > hi ? hi : x);
}

static inline float absf(float x) {
	return x < 0.0f ? -x : x;
}

static inline bool isFiniteFloat(float x) {
	uint32_t bits = 0;
	memcpy(&bits, &x, sizeof(bits));
	return (bits & 0x7f800000u) != 0x7f800000u;
}

static inline float sanitizeSample(float x) {
	if (!isFiniteFloat(x)) return 0.0f;
	return clampf(x, -kInputSanitizeCeiling, kInputSanitizeCeiling);
}

// High-precision cosine on [0, 2*pi] (max error < 1e-7) with zero libm calls.
static float cosUnitInterval(float radians) {
	float x = radians;
	while (x < 0.0f) x += kTwoPi;
	while (x >= kTwoPi) x -= kTwoPi;

	float sign = 1.0f;
	if (x > kPi) {
		x = kTwoPi - x;
	}
	if (x > kHalfPi) {
		x = kPi - x;
		sign = -1.0f;
	}
	float x2 = x * x;
	float c = 1.0f
		- x2 * (0.5f
		- x2 * (1.0f / 24.0f
		- x2 * (1.0f / 720.0f
		- x2 * (1.0f / 40320.0f
		- x2 * (1.0f / 3628800.0f)))));
	return sign * c;
}

static float sinUnitInterval(float radians) {
	return cosUnitInterval(radians - kHalfPi);
}

static float tanHalfPi(float radians) {
	float r = clampf(radians, 0.0001f, kHalfPi - 0.01f);
	return sinUnitInterval(r) / cosUnitInterval(r);
}

// Accurate 1 - exp(-1 / (tau * sr)) with zero libm dependency.
static float onePoleAlpha(float tauSeconds, float sampleRate) {
	if (tauSeconds <= 0.0f || sampleRate <= 0.0f) return 1.0f;
	float x = 1.0f / (tauSeconds * sampleRate);
	if (x >= 20.0f) return 1.0f;
	if (x <= 0.0625f) {
		return x * (1.0f - x * (0.5f - x * (1.0f / 6.0f - x * (1.0f / 24.0f - x * (1.0f / 120.0f)))));
	}
	int halvings = 0;
	float u = x;
	while (u > 0.0625f && halvings < 12) {
		u *= 0.5f;
		++halvings;
	}
	float e = 1.0f - u * (1.0f - u * (0.5f - u * (1.0f / 6.0f - u * (1.0f / 24.0f - u * (1.0f / 120.0f)))));
	for (int i = 0; i < halvings; ++i) {
		e *= e;
	}
	return clampf(1.0f - e, 0.0f, 1.0f);
}

static inline float fastSqrtPositive(float x) {
	if (x <= 0.0f) return 0.0f;
	uint32_t bits = 0u;
	memcpy(&bits, &x, sizeof(bits));
	bits = (bits >> 1u) + 0x1fc00000u;
	float g = 0.0f;
	memcpy(&g, &bits, sizeof(g));
	// 3 Newton-Raphson iterations converge to full IEEE-754 float precision across all positive floats.
	g = 0.5f * (g + x / g);
	g = 0.5f * (g + x / g);
	g = 0.5f * (g + x / g);
	return g;
}

static inline uint32_t xorshift32(uint32_t& state) {
	uint32_t x = state ? state : 0x52616E64u;
	x ^= x << 13u;
	x ^= x >> 17u;
	x ^= x << 5u;
	state = x;
	return x;
}

static inline float rngUnit(uint32_t& state) {
	return static_cast<float>(xorshift32(state) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

// --- Transposed Direct-Form II Biquad (adapted from distingNT_API/airwindows/src/Biquad.cpp) ---
struct BiquadCoeffs {
	float b0;
	float b1;
	float b2;
	float a1;
	float a2;
};

struct BiquadState {
	float z1;
	float z2;
};

static void computeButterworthLP2(BiquadCoeffs& c, float cutoffHz, float sampleRate) {
	float normFreq = clampf(cutoffHz / sampleRate, 0.0005f, 0.45f);
	float k = tanHalfPi(kPi * normFreq);
	float k2 = k * k;
	float norm = 1.0f / (1.0f + k * kSqrt2 + k2);
	c.b0 = k2 * norm;
	c.b1 = 2.0f * c.b0;
	c.b2 = c.b0;
	c.a1 = 2.0f * (k2 - 1.0f) * norm;
	c.a2 = (1.0f - k * kSqrt2 + k2) * norm;
}

static void computeButterworthHP2(BiquadCoeffs& c, float cutoffHz, float sampleRate) {
	float normFreq = clampf(cutoffHz / sampleRate, 0.0005f, 0.45f);
	float k = tanHalfPi(kPi * normFreq);
	float k2 = k * k;
	float norm = 1.0f / (1.0f + k * kSqrt2 + k2);
	c.b0 = norm;
	c.b1 = -2.0f * c.b0;
	c.b2 = c.b0;
	c.a1 = 2.0f * (k2 - 1.0f) * norm;
	c.a2 = (1.0f - k * kSqrt2 + k2) * norm;
}

static inline float processBiquad(const BiquadCoeffs& c, BiquadState& s, float x) {
	float y = c.b0 * x + s.z1;
	float nz1 = c.b1 * x - c.a1 * y + s.z2;
	float nz2 = c.b2 * x - c.a2 * y;
	s.z1 = (absf(nz1) < kDenormalFlush) ? 0.0f : nz1;
	s.z2 = (absf(nz2) < kDenormalFlush) ? 0.0f : nz2;
	return y;
}

static inline float stepEnvelope(float current, float target, float attackAlpha, float releaseAlpha) {
	float alpha = (target > current) ? attackAlpha : releaseAlpha;
	float next = current + (target - current) * alpha;
	return (next < kDenormalFlush) ? 0.0f : next;
}

static inline float evalHann(const float* lut, float phase) {
	if (phase <= 0.0f || phase >= 1.0f) return 0.0f;
	float scaled = phase * static_cast<float>(kHannTableSize);
	int idx = static_cast<int>(scaled);
	if (idx < 0) idx = 0;
	if (idx >= kHannTableSize) return 0.0f;
	float frac = scaled - static_cast<float>(idx);
	return lut[idx] + frac * (lut[idx + 1] - lut[idx]);
}

// Smoothly limits Granimator's own output contribution within +/- kBusVoltageLimit.
// Linear for |x| <= kSoftLimitKnee (4.5 V); asymptotic soft saturation to +/-5.0 V.
static inline float limitBusVoltage(float x) {
	if (!isFiniteFloat(x)) return 0.0f;
	float ax = absf(x);
	if (ax <= kSoftLimitKnee) return x;
	float head = kBusVoltageLimit - kSoftLimitKnee; // 0.5 V
	float excess = ax - kSoftLimitKnee;
	float limited = kSoftLimitKnee + (head * excess) / (head + excess);
	if (limited > kBusVoltageLimit) limited = kBusVoltageLimit;
	return x < 0.0f ? -limited : limited;
}

static inline int maxAdmissionsForBlock(int numFrames) {
	if (numFrames <= 0) return 0;
	int limit = (numFrames * kAdmissionsPer64Frames) / 64;
	return limit < 1 ? 1 : limit;
}

static inline float normParam1000(int16_t raw) {
	return clampf(static_cast<float>(raw) * 0.001f, 0.0f, 1.0f);
}

// --- Memory structures ---
// Stored in DRAM (interleaved L/R for single cache-line fetch per grain sample).
struct StereoSample {
	float l;
	float r;
};

struct GrainVoice {
	uint32_t readPos;
	uint32_t age;
	uint32_t length;
	uint32_t attackFrames;
	float invLength;
	float amp;
	float pan;
	float panL;
	float panR;
	float stereoWidth;
	float attackWeight;
	float fadeGain;
	float fadeStep;
	uint8_t active;
	uint8_t isAnchor;
	uint8_t isTransition;
	uint8_t fadingOut;
};

struct GrainRequest {
	uint32_t delayFrames;
	uint32_t lengthFrames;
	float amp;
	float pan;
	float stereoWidth;
	float attackWeight;
	uint8_t isAnchor;
	uint8_t isTransition;
};

struct ChannelBandFilters {
	BiquadState lp200[2];
	BiquadState hp200[2];
	BiquadState lp2200[2];
	BiquadState hp2200[2];
};

// Hot DSP and control state placed in per-instance DTC.
struct GranimatorDtc {
	float hannLut[kHannTableSize + 1];
	GrainVoice voices[kMaxVoices];

	// 3-band LR4 crossover coefficients and per-channel filter states.
	BiquadCoeffs coeffLp200;
	BiquadCoeffs coeffHp200;
	BiquadCoeffs coeffLp2200;
	BiquadCoeffs coeffHp2200;
	ChannelBandFilters filtL;
	ChannelBandFilters filtR;

	// Envelope smoothing coefficients.
	float envTotalAlpha;
	float envLowAlpha;
	float envMidAlpha;
	float envHighAlpha;
	float vortexMidDriveAttack;
	float vortexMidDriveRelease;
	float fwRadiusAttack;
	float fwRadiusRelease;
	float vortexAccelAlpha;
	float vortexCoastFastAlpha;
	float vortexCoastMidAlpha;
	float vortexCoastSlowAlpha;
	float bhPullAttack;
	float bhPullRelease;

	// Shared two-bus complementary split for Size attack-vs-body weighting (zero per-voice filtering).
	float sizeSplitAlpha;
	float sizeAttackLpL;
	float sizeAttackLpR;
	float sizeBodyLpL;
	float sizeBodyLpR;

	// Headroom-preserving polyphonic output gain (unity for normal density; smooth trim under dense coherent pileup).
	float headroomGain;
	float headroomAttackAlpha;
	float headroomReleaseAlpha;

	// Smoothed summed-channel power envelopes (V^2).
	float envTotal;
	float envLow;
	float envMid;
	float envHigh;
	float recentPeakPower;

	// Hysteresis gate states.
	uint8_t inputActive;
	uint8_t lowGate;
	uint8_t midGate;
	uint8_t highGate;

	// Shared history & voice pool cursors.
	uint32_t writePos;
	uint32_t historyValidFrames;
	uint32_t lastAudioWritePos;
	uint32_t framesSinceAudio;
	uint32_t lastAttackWritePos;
	uint32_t framesSinceAttack;
	uint32_t schedulerCountdown;
	uint32_t activeVoiceCount;
	uint32_t stealFadeFrames;
	uint32_t gestureXfadeFrames;
	uint32_t gestureXfadeRemaining;
	uint8_t gestureXfadeReserveLeft;
	uint32_t rngState;

	// Bounded post-input trail persistence state (driven by Decay).
	uint32_t trailTotalFrames;
	uint32_t trailRemainingFrames;
	uint32_t trailCountdown;
	uint32_t trailAnchorPos;
	float trailInitAmp;
	float trailPanSign;

	// Fireworks state (central ring qualification, treble scatter, qualified release).
	uint32_t fwRingQualifyFrames;
	uint32_t fwLiveAudioMaxGapFrames;
	uint32_t fwReleaseWaveSpacingFrames;
	uint32_t fwReleaseCooldownFrames;
	uint32_t ringHoldFrames;
	uint32_t fwReleaseAnchorPos;
	uint32_t fwReleaseHoldSpan;
	uint32_t fwSparkCountdown;
	uint32_t fwReleaseWaveCountdown;
	uint32_t fwReleaseCooldown;
	float ringPeakPower;
	int32_t fwReleaseWavesRemaining;
	uint8_t ringQualified;

	// Vortex state (continuous orbit phase and momentum rate).
	float orbitPhase;
	float orbitRateHz;
	float midDriveSmooth;

	// Black Hole state (bass-driven pull and escaping release fragments).
	uint32_t bhEscapeMinHoldFrames;
	uint32_t bhEscapeSpacingFrames;
	uint32_t bhEscapeCooldownFrames;
	uint32_t bhLowHoldFrames;
	uint32_t bhEscapeAnchorPos;
	uint32_t bhEscapeCountdown;
	uint32_t bhEscapeCooldown;
	float bassPull;
	float bhPeakPull;
	int32_t bhEscapeRemaining;
	uint8_t bhEscapeArmed;

	// Observable instantaneous gesture stereo radius in [0, spreadSmooth].
	float gestureRadius;

	// Sample rate & smoothed parameter targets.
	float sampleRate;
	float invSampleRate;
	float smoothCoeff;
	float speedTarget;
	float speedSmooth;
	float spreadTarget;
	float spreadSmooth;
	float sizeTarget;
	float sizeSmooth;
	float decayTarget;
	float decaySmooth;
	int32_t gesture;
};

// Per-instance control shell placed in SRAM.
struct GranimatorAlgorithm : public _NT_algorithm {
	GranimatorAlgorithm()
		: dtc(NULL),
		  history(NULL),
		  paramsSynced(0)
#ifdef GRANIMATOR_TEST_COUNTERS
		  , counters{},
		  stress{},
		  stressBlockCounter(0u)
#endif
	{
		parameters = NULL;
		parameterPages = NULL;
		vIncludingCommon = NULL;
		v = NULL;
	}
	~GranimatorAlgorithm() {}

	GranimatorDtc* dtc;
	StereoSample* history;
	uint8_t paramsSynced;
#ifdef GRANIMATOR_TEST_COUNTERS
	GranimatorTestCounters counters;
	GranimatorTestOfferStress stress;
	uint32_t stressBlockCounter;
#endif
};

// --- Voice pool admission / stealing / dropping ---
static void initVoice(GrainVoice& slot, uint32_t writeCursor, const GrainRequest& req) {
	uint32_t delay = req.delayFrames;
	if (delay < 1u) delay = 1u;
	if (delay >= kHistoryFrames) delay = kHistoryFrames - 1u;

	uint32_t len = req.lengthFrames;
	if (len < 16u) len = 16u;
	if (len >= kHistoryFrames) len = kHistoryFrames - 1u;

	float pan = clampf(req.pan, -1.0f, 1.0f);
	float width = clampf(req.stereoWidth, 0.0f, 1.0f);

	slot.readPos = (writeCursor - delay) & kHistoryMask;
	slot.age = 0u;
	slot.length = len;
	slot.attackFrames = len / 4u;
	slot.invLength = 1.0f / static_cast<float>(len);
	slot.amp = clampf(req.amp, 0.0f, 2.0f);
	slot.pan = pan;
	slot.panL = fastSqrtPositive(1.0f - pan);
	slot.panR = fastSqrtPositive(1.0f + pan);
	slot.stereoWidth = width;
	slot.attackWeight = clampf(req.attackWeight, 0.0f, 1.0f);
	slot.fadeGain = 1.0f;
	slot.fadeStep = 0.0f;
	slot.active = 1u;
	slot.isAnchor = req.isAnchor;
	slot.isTransition = req.isTransition;
	slot.fadingOut = 0u;
}

static bool offerGrain(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t writeCursor,
	const GrainRequest& req,
	int& blockAdmissions,
	int blockAdmissionCap)
{
#ifdef GRANIMATOR_TEST_COUNTERS
	alg->counters.offered += 1u;
#else
	(void)alg;
#endif

	if (blockAdmissions >= blockAdmissionCap) {
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.dropped += 1u;
#endif
		return false;
	}

	int freeIdx = -1;
	uint32_t activeCount = 0u;
	for (int i = 0; i < kMaxVoices; ++i) {
		if (dtc->voices[i].active) {
			++activeCount;
		} else if (freeIdx < 0) {
			freeIdx = i;
		}
	}
	dtc->activeVoiceCount = activeCount;

	// All physical voice slots occupied (including transition/taper slots): drop, no queue.
	if (freeIdx < 0 || activeCount >= static_cast<uint32_t>(kMaxVoices)) {
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.dropped += 1u;
#endif
		return false;
	}

	if (activeCount < static_cast<uint32_t>(kNormalVoiceLimit)) {
		initVoice(dtc->voices[freeIdx], writeCursor, req);
		dtc->activeVoiceCount = activeCount + 1u;
		++blockAdmissions;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.accepted += 1u;
		if (req.isTransition) alg->counters.transitionAdmissions += 1u;
#endif
		return true;
	}

	// Pool is in the transition reserve band [kNormalVoiceLimit, kMaxVoices).
	if (req.isTransition) {
		initVoice(dtc->voices[freeIdx], writeCursor, req);
		dtc->activeVoiceCount = activeCount + 1u;
		++blockAdmissions;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.accepted += 1u;
		alg->counters.transitionAdmissions += 1u;
#endif
		return true;
	}

	// Normal offer while pool is full: steal quietest eligible non-anchor, non-attack voice
	// with a click-safe taper (victim keeps its slot until faded; replacement uses free reserve slot).
	int victimIdx = -1;
	float lowestLevel = 1e30f;
	for (int i = 0; i < kMaxVoices; ++i) {
		const GrainVoice& v = dtc->voices[i];
		if (!v.active || v.isAnchor || v.fadingOut) continue;
		if (v.age < v.attackFrames) continue; // Protect attack phase
		float env = evalHann(dtc->hannLut, static_cast<float>(v.age) * v.invLength);
		float level = v.amp * env * v.fadeGain;
		if (level < lowestLevel) {
			lowestLevel = level;
			victimIdx = i;
		}
	}

	if (victimIdx < 0) {
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.dropped += 1u;
#endif
		return false;
	}

	GrainVoice& victim = dtc->voices[victimIdx];
#ifdef GRANIMATOR_TEST_COUNTERS
	if (victim.isAnchor) alg->counters.anchorsStolen += 1u;
	if (victim.age < victim.attackFrames) alg->counters.attacksStolen += 1u;
#endif
	victim.fadingOut = 1u;
	uint32_t fadeSamples = dtc->stealFadeFrames > 0u ? dtc->stealFadeFrames : 1u;
	victim.fadeStep = victim.fadeGain / static_cast<float>(fadeSamples);

	initVoice(dtc->voices[freeIdx], writeCursor, req);
	dtc->activeVoiceCount = activeCount + 1u;
	++blockAdmissions;
#ifdef GRANIMATOR_TEST_COUNTERS
	alg->counters.stolen += 1u;
	alg->counters.accepted += 1u;
#endif
	return true;
}

static void resetGestureTransientState(GranimatorDtc* dtc, bool preserveRadius) {
	dtc->schedulerCountdown = 0u;
	dtc->ringHoldFrames = 0u;
	dtc->ringPeakPower = 0.0f;
	dtc->ringQualified = 0u;
	dtc->fwSparkCountdown = 0u;
	dtc->fwReleaseWavesRemaining = 0;
	dtc->fwReleaseWaveCountdown = 0u;
	dtc->fwReleaseCooldown = 0u;
	dtc->bhLowHoldFrames = 0u;
	dtc->bhPeakPull = 0.0f;
	dtc->bhEscapeArmed = 0u;
	dtc->bhEscapeRemaining = 0;
	dtc->bhEscapeCountdown = 0u;
	dtc->bhEscapeCooldown = 0u;
	dtc->bassPull = 0.0f;
	if (!preserveRadius) {
		dtc->gestureRadius = 0.0f;
	}
}

static void beginGestureTransition(GranimatorAlgorithm* alg, GranimatorDtc* dtc, int32_t newGesture) {
	if (newGesture == dtc->gesture) return;
	dtc->gesture = newGesture;

	if (!alg->paramsSynced) {
		resetGestureTransientState(dtc, false);
		return;
	}

	// Click-free gesture cross-fade: taper all currently sounding voices over gestureXfadeFrames
	// (never stepping fadeGain upward or slowing an already-faster steal taper) and arm the
	// transition reserve so the incoming gesture can bridge immediately with zero gap.
	uint32_t xfadeFrames = dtc->gestureXfadeFrames > 0u ? dtc->gestureXfadeFrames : 1u;
	bool hadSounding = false;
	for (int i = 0; i < kMaxVoices; ++i) {
		GrainVoice& v = dtc->voices[i];
		if (!v.active) continue;
		hadSounding = true;
		float stepDown = v.fadeGain / static_cast<float>(xfadeFrames);
		if (!v.fadingOut || stepDown > v.fadeStep) {
			v.fadingOut = 1u;
			v.fadeStep = stepDown;
		}
	}

	resetGestureTransientState(dtc, hadSounding);
	dtc->gestureXfadeRemaining = xfadeFrames;
	dtc->gestureXfadeReserveLeft = static_cast<uint8_t>(kTransitionReserve);
#ifdef GRANIMATOR_TEST_COUNTERS
	alg->counters.gestureCrossfades += 1u;
#endif
}

static void syncParamsFromValues(GranimatorAlgorithm* alg, bool snapSmooth) {
	if (!alg || !alg->v || !alg->dtc) return;
	GranimatorDtc* dtc = alg->dtc;

	int32_t g = alg->v[kParamGesture];
	if (g < 0) g = 0;
	if (g >= kNumGestures) g = kNumGestures - 1;
	if (g != dtc->gesture) {
		beginGestureTransition(alg, dtc, g);
	}

	dtc->speedTarget = normParam1000(alg->v[kParamSpeed]);
	dtc->spreadTarget = normParam1000(alg->v[kParamSpread]);
	dtc->sizeTarget = normParam1000(alg->v[kParamSize]);
	dtc->decayTarget = normParam1000(alg->v[kParamDecay]);

	if (snapSmooth) {
		dtc->speedSmooth = dtc->speedTarget;
		dtc->spreadSmooth = dtc->spreadTarget;
		dtc->sizeSmooth = dtc->sizeTarget;
		dtc->decaySmooth = dtc->decayTarget;
		alg->paramsSynced = 1u;
	}
}

static inline void filterChannelBands(
	const GranimatorDtc* dtc,
	ChannelBandFilters& f,
	float x,
	float& outLow,
	float& outMid,
	float& outHigh)
{
	float lo1 = processBiquad(dtc->coeffLp200, f.lp200[0], x);
	outLow = processBiquad(dtc->coeffLp200, f.lp200[1], lo1);

	float ab1 = processBiquad(dtc->coeffHp200, f.hp200[0], x);
	float aboveLow = processBiquad(dtc->coeffHp200, f.hp200[1], ab1);

	float m1 = processBiquad(dtc->coeffLp2200, f.lp2200[0], aboveLow);
	outMid = processBiquad(dtc->coeffLp2200, f.lp2200[1], m1);

	float h1 = processBiquad(dtc->coeffHp2200, f.hp2200[0], aboveLow);
	outHigh = processBiquad(dtc->coeffHp2200, f.hp2200[1], h1);
}

static inline void updateBandAnalysisSample(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	const StereoSample& s,
	uint32_t currentWriteIdx)
{
	float lowL = 0.0f, midL = 0.0f, highL = 0.0f;
	float lowR = 0.0f, midR = 0.0f, highR = 0.0f;
	filterChannelBands(dtc, dtc->filtL, s.l, lowL, midL, highL);
	filterChannelBands(dtc, dtc->filtR, s.r, lowR, midR, highR);

	// Summed channel power (L^2 + R^2) per band and broadband.
	const float pTotal = s.l * s.l + s.r * s.r;
	const float pLow = lowL * lowL + lowR * lowR;
	const float pMid = midL * midL + midR * midR;
	const float pHigh = highL * highL + highR * highR;

	dtc->envTotal = stepEnvelope(dtc->envTotal, pTotal, dtc->envTotalAlpha, dtc->envTotalAlpha);
	dtc->envLow = stepEnvelope(dtc->envLow, pLow, dtc->envLowAlpha, dtc->envLowAlpha);
	dtc->envMid = stepEnvelope(dtc->envMid, pMid, dtc->envMidAlpha, dtc->envMidAlpha);
	dtc->envHigh = stepEnvelope(dtc->envHigh, pHigh, dtc->envHighAlpha, dtc->envHighAlpha);

	// Track the most recent non-silent sample and recent transient/attack peak for grain selection.
	if (pTotal >= kHoldoffOpenPower) {
		dtc->lastAudioWritePos = currentWriteIdx;
		dtc->framesSinceAudio = 0u;
	} else if (dtc->framesSinceAudio < kHistoryFrames - 1u) {
		++dtc->framesSinceAudio;
	}

	if (pHigh > 1.35f * dtc->envHigh + 0.002f || pTotal > 1.45f * dtc->envTotal + 0.004f) {
		dtc->lastAttackWritePos = currentWriteIdx;
		dtc->framesSinceAttack = 0u;
	} else if (dtc->framesSinceAttack < kHistoryFrames - 1u) {
		++dtc->framesSinceAttack;
	}

	// Quiet-input holdoff with Schmitt hysteresis on broadband summed power.
	uint8_t nextInputActive = dtc->inputActive;
	if (!nextInputActive) {
		if (dtc->envTotal >= kHoldoffOpenPower) nextInputActive = 1u;
	} else {
		if (dtc->envTotal <= kHoldoffClosePower) nextInputActive = 0u;
	}
	if (nextInputActive != dtc->inputActive) {
		dtc->inputActive = nextInputActive;
		if (nextInputActive) {
			dtc->recentPeakPower = dtc->envTotal;
			dtc->trailRemainingFrames = 0u;
		} else {
			// Arm bounded post-input trail persistence scaled by Decay (strictly capped <= kMaxTrailSeconds).
			float d = dtc->decaySmooth;
			float trailSec = (d <= 0.02f) ? 0.0f : (kMaxTrailSeconds * d * d);
			uint32_t trailFrames = static_cast<uint32_t>(trailSec * dtc->sampleRate + 0.5f);
			if (trailFrames > 0u && dtc->recentPeakPower >= kHoldoffOpenPower) {
				dtc->trailTotalFrames = trailFrames;
				dtc->trailRemainingFrames = trailFrames;
				dtc->trailAnchorPos = dtc->lastAudioWritePos;
				dtc->trailCountdown = static_cast<uint32_t>(0.024f * dtc->sampleRate + 0.5f);
				dtc->trailInitAmp = clampf(fastSqrtPositive(dtc->recentPeakPower) * 0.42f, 0.12f, 0.50f);
				dtc->trailPanSign = (dtc->trailPanSign >= 0.0f) ? -1.0f : 1.0f;
			} else {
				dtc->trailTotalFrames = 0u;
				dtc->trailRemainingFrames = 0u;
			}
			dtc->recentPeakPower = 0.0f;
		}
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.inputGateTransitions += 1u;
#else
		(void)alg;
#endif
	} else if (dtc->inputActive && dtc->envTotal > dtc->recentPeakPower) {
		dtc->recentPeakPower = dtc->envTotal;
	}

	// Per-band Schmitt hysteresis gates with spectral-share anti-bleed guard.
	uint8_t nextLow = dtc->lowGate;
	uint8_t nextMid = dtc->midGate;
	uint8_t nextHigh = dtc->highGate;

	if (!dtc->inputActive) {
		nextLow = 0u;
		nextMid = 0u;
		nextHigh = 0u;
	} else {
		const float bandSum = dtc->envLow + dtc->envMid + dtc->envHigh + 1e-12f;
		const float invBandSum = 1.0f / bandSum;
		const float lowShare = dtc->envLow * invBandSum;
		const float midShare = dtc->envMid * invBandSum;
		const float highShare = dtc->envHigh * invBandSum;

		if (!nextLow) {
			if (dtc->envLow >= kLowOpenPower && lowShare >= kLowOpenShare) nextLow = 1u;
		} else {
			if (dtc->envLow <= kLowClosePower || lowShare <= kLowCloseShare) nextLow = 0u;
		}

		if (!nextMid) {
			if (dtc->envMid >= kMidOpenPower && midShare >= kMidOpenShare) nextMid = 1u;
		} else {
			if (dtc->envMid <= kMidClosePower || midShare <= kMidCloseShare) nextMid = 0u;
		}

		if (!nextHigh) {
			if (dtc->envHigh >= kHighOpenPower && highShare >= kHighOpenShare) nextHigh = 1u;
		} else {
			if (dtc->envHigh <= kHighClosePower || highShare <= kHighCloseShare) nextHigh = 0u;
		}
	}

	if (nextLow != dtc->lowGate) {
		dtc->lowGate = nextLow;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.lowGateTransitions += 1u;
#endif
	}
	if (nextMid != dtc->midGate) {
		dtc->midGate = nextMid;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.midGateTransitions += 1u;
#endif
	}
	if (nextHigh != dtc->highGate) {
		dtc->highGate = nextHigh;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.highGateTransitions += 1u;
#endif
	}
}

static inline uint32_t clampHistoryDelay(uint32_t desiredDelay, uint32_t validFrames) {
	uint32_t maxValid = validFrames > 1u ? (validFrames - 1u) : 1u;
	if (maxValid >= kHistoryFrames) maxValid = kHistoryFrames - 1u;
	uint32_t d = desiredDelay;
	if (d < 1u) d = 1u;
	if (d > maxValid) d = maxValid;
	return d;
}

static inline uint32_t clampGrainLength(uint32_t desiredLen, float sampleRate) {
	uint32_t maxLen = static_cast<uint32_t>(kMaxBoundedGrainSeconds * sampleRate + 0.5f);
	if (maxLen < 64u) maxLen = 64u;
	if (desiredLen < 32u) return 32u;
	if (desiredLen > maxLen) return maxLen;
	return desiredLen;
}

static inline float polyHeadroomScale(uint32_t activeVoiceCount) {
	if (activeVoiceCount <= 10u) return 1.0f;
	float excess = static_cast<float>(activeVoiceCount - 10u);
	return 1.0f / fastSqrtPositive(1.0f + excess * 0.16f);
}

static inline bool offerGestureGrain(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t currentWriteIdx,
	GrainRequest& req,
	int& blockAdmissions,
	int blockAdmissionCap,
	bool allowTransitionReserve)
{
	if (allowTransitionReserve && dtc->gestureXfadeRemaining > 0u && dtc->gestureXfadeReserveLeft > 0u) {
		req.isTransition = 1u;
	}
	if (!req.isAnchor) {
		req.amp *= polyHeadroomScale(dtc->activeVoiceCount);
	}
	bool accepted = offerGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap);
	if (accepted && req.isTransition && dtc->gestureXfadeReserveLeft > 0u) {
		--dtc->gestureXfadeReserveLeft;
	}
	return accepted;
}

static inline void stepFireworksSample(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t currentWriteIdx,
	uint32_t grainLen,
	int& blockAdmissions,
	int blockAdmissionCap)
{
	const float spread = dtc->spreadSmooth;
	const float speed = dtc->speedSmooth;
	const float size = dtc->sizeSmooth;
	const float decay = dtc->decaySmooth;

	const float sizeSpacingScale = 0.55f + 0.90f * size;    // 0.55x .. 1.45x (1.0x at 50%)
	const float sizeAttackScale = 1.30f - 0.60f * size;     // 1.30x .. 0.70x (1.0x at 50%)
	const float sizeBodyScale = 0.72f + 0.56f * size;       // 0.72x .. 1.28x (1.0x at 50%)
	const float decayDurScale = 0.70f + 0.60f * decay;      // 0.70x .. 1.30x (1.0x at 50%)
	const float speedSpacingDiv = 0.50f + 1.00f * speed;    // 0.50x .. 1.50x (1.0x at 50%)

	// 1. Pitched central ring (protected anchor grains, pan = 0, 50% Hann COLA at Size=50%).
	if (dtc->inputActive) {
		if (dtc->schedulerCountdown > 0u) {
			--dtc->schedulerCountdown;
		}
		if (dtc->schedulerCountdown == 0u) {
			uint32_t hop = grainLen / 2u;
			if (hop < 16u) hop = 16u;

			GrainRequest req;
			req.delayFrames = kDefaultGrainDelayFrames;
			req.lengthFrames = grainLen;
			req.amp = 1.0f * sizeBodyScale;
			req.pan = 0.0f;
			req.stereoWidth = spread;
			req.attackWeight = 0.15f;
			req.isAnchor = 1u;
			req.isTransition = 0u;

			offerGestureGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap, true);
			dtc->schedulerCountdown = hop;
		}
	} else {
		dtc->schedulerCountdown = 0u;
	}

	// 2. Track held central ring qualification and qualified-release trigger.
	// Ring hold accumulates only while real live audio is arriving (not during post-silence envelope decay).
	if (dtc->fwReleaseCooldown > 0u) {
		--dtc->fwReleaseCooldown;
	}
	const bool liveAudioPresent = (dtc->framesSinceAudio <= dtc->fwLiveAudioMaxGapFrames);
	if (dtc->inputActive && liveAudioPresent && dtc->envTotal >= kFireworksRingMinPower) {
		if (dtc->ringHoldFrames < kHistoryFrames - 1u) {
			++dtc->ringHoldFrames;
		}
		if (dtc->envTotal > dtc->ringPeakPower) {
			dtc->ringPeakPower = dtc->envTotal;
		}
		if (dtc->ringHoldFrames >= dtc->fwRingQualifyFrames) {
			dtc->ringQualified = 1u;
		}
	} else if (!dtc->ringQualified && !liveAudioPresent) {
		// Short blip ended before reaching the 150 ms qualification duration: reset without triggering.
		dtc->ringHoldFrames = 0u;
		dtc->ringPeakPower = 0.0f;
	}

	if (dtc->ringQualified && dtc->fwReleaseCooldown == 0u &&
		(!dtc->inputActive || dtc->envTotal <= dtc->ringPeakPower * kFireworksReleaseRatio)) {
		// Bounded release wave count scales with Decay (3 at 0%, 6 at 50%, 9 at 100%).
		int waves = kFireworksReleaseWavesMin
			+ static_cast<int>(decay * static_cast<float>(kFireworksReleaseWavesMax - kFireworksReleaseWavesMin) + 0.5f);
		if (waves < kFireworksReleaseWavesMin) waves = kFireworksReleaseWavesMin;
		if (waves > kFireworksReleaseWavesMax) waves = kFireworksReleaseWavesMax;
		dtc->fwReleaseWavesRemaining = waves;
		dtc->fwReleaseWaveCountdown = 0u;
		dtc->fwReleaseAnchorPos = dtc->lastAudioWritePos;
		dtc->fwReleaseHoldSpan = dtc->ringHoldFrames;
		dtc->ringQualified = 0u;
		dtc->ringHoldFrames = 0u;
		dtc->ringPeakPower = 0.0f;
		dtc->fwReleaseCooldown = dtc->fwReleaseCooldownFrames;
#ifdef GRANIMATOR_TEST_COUNTERS
		alg->counters.fireworksReleaseCount += 1u;
#endif
	} else if (!dtc->inputActive) {
		dtc->ringQualified = 0u;
		dtc->ringHoldFrames = 0u;
		dtc->ringPeakPower = 0.0f;
	}

	// 3. High-band treble swell outward spark scatter.
	if (dtc->fwSparkCountdown > 0u) {
		--dtc->fwSparkCountdown;
	}
	if (dtc->inputActive && dtc->highGate && dtc->fwSparkCountdown == 0u) {
		float hiNorm = clampf(fastSqrtPositive(dtc->envHigh) / 0.55f, 0.30f, 1.0f);
		for (int side = 0; side < 2; ++side) {
			float dir = (side == 0) ? 1.0f : -1.0f;
			float radialFrac = 0.45f + 0.55f * (0.35f + 0.65f * rngUnit(dtc->rngState));
			float sparkPan = clampf(dir * spread * radialFrac, -spread, spread);
			uint32_t sparkLen = clampGrainLength(
				static_cast<uint32_t>(static_cast<float>(grainLen) * (0.55f + 0.30f * rngUnit(dtc->rngState)) * decayDurScale),
				dtc->sampleRate);

			// Size couples grain selection: small biases toward fresh attack onset, large reads deeper body history.
			float minDelaySec = 0.004f + 0.016f * size; // 4 ms .. 20 ms (12 ms at 50%)
			float spanDelaySec = (0.032f + 0.106f * size) * (0.75f + 0.50f * decay); // ~85 ms at 50%/50%
			uint32_t extraDelay = static_cast<uint32_t>((minDelaySec + spanDelaySec * rngUnit(dtc->rngState)) * dtc->sampleRate);
			uint32_t chosenDelay = kDefaultGrainDelayFrames + extraDelay;
			if (size < 0.40f && dtc->framesSinceAttack < static_cast<uint32_t>(0.060f * dtc->sampleRate)) {
				uint32_t attackDelay = ((currentWriteIdx - dtc->lastAttackWritePos) & kHistoryMask) + sparkLen / 4u;
				float attackBias = (0.40f - size) * 2.0f; // 0..0.8
				chosenDelay = static_cast<uint32_t>(
					static_cast<float>(chosenDelay) * (1.0f - attackBias) + static_cast<float>(attackDelay) * attackBias);
			}

			GrainRequest req;
			req.delayFrames = clampHistoryDelay(chosenDelay, dtc->historyValidFrames);
			req.lengthFrames = sparkLen;
			req.amp = (0.28f + 0.22f * hiNorm) * sizeAttackScale;
			req.pan = sparkPan;
			req.stereoWidth = spread * 0.5f;
			req.attackWeight = 0.85f;
			req.isAnchor = 0u;
			req.isTransition = 0u;

			if (offerGestureGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap, false)) {
#ifdef GRANIMATOR_TEST_COUNTERS
				alg->counters.fireworksScatterCount += 1u;
#endif
			}
		}
		float intervalSec = ((0.044f - 0.030f * speed) / (0.65f + 0.55f * hiNorm)) * sizeSpacingScale;
		uint32_t intervalFrames = static_cast<uint32_t>(intervalSec * dtc->sampleRate + 0.5f);
		if (intervalFrames < 64u) intervalFrames = 64u;
		dtc->fwSparkCountdown = intervalFrames;
	}

	// 4. Qualified-release outward spark scatter from the held central ring's real history.
	if (dtc->fwReleaseWaveCountdown > 0u) {
		--dtc->fwReleaseWaveCountdown;
	}
	if (dtc->fwReleaseWavesRemaining > 0 && dtc->fwReleaseWaveCountdown == 0u) {
		int totalWaves = 3 + static_cast<int>(decay * 6.0f + 0.5f);
		if (totalWaves < dtc->fwReleaseWavesRemaining) totalWaves = dtc->fwReleaseWavesRemaining;
		int waveIdx = totalWaves - dtc->fwReleaseWavesRemaining;
		float prog = (totalWaves > 1)
			? (static_cast<float>(waveIdx) / static_cast<float>(totalWaves - 1))
			: 1.0f;
		float rWave = spread * (0.45f + 0.50f * prog);
		float ampWave = 0.52f * (1.0f - 0.45f * prog) * (0.80f + 0.20f * sizeAttackScale);
		uint32_t sparkLen = clampGrainLength(
			static_cast<uint32_t>(static_cast<float>(grainLen) * (0.70f + 0.25f * prog) * decayDurScale),
			dtc->sampleRate);

		uint32_t ageFromAnchor = (currentWriteIdx - dtc->fwReleaseAnchorPos) & kHistoryMask;
		uint32_t usableSpan = (dtc->fwReleaseHoldSpan > sparkLen + 128u)
			? (dtc->fwReleaseHoldSpan - sparkLen - 128u)
			: 0u;
		if (usableSpan > 9600u) usableSpan = 9600u;

		for (int side = 0; side < 2; ++side) {
			float dir = (side == 0) ? 1.0f : -1.0f;
			float jitter = 0.90f + 0.10f * rngUnit(dtc->rngState);
			float sparkPan = clampf(dir * rWave * jitter, -spread, spread);
			uint32_t backFromAnchor = sparkLen + 64u + static_cast<uint32_t>(rngUnit(dtc->rngState) * static_cast<float>(usableSpan));
			uint32_t delayFrames = clampHistoryDelay(ageFromAnchor + backFromAnchor, dtc->historyValidFrames);

			GrainRequest req;
			req.delayFrames = delayFrames;
			req.lengthFrames = sparkLen;
			req.amp = ampWave;
			req.pan = sparkPan;
			req.stereoWidth = spread * 0.4f;
			req.attackWeight = 0.80f;
			req.isAnchor = 0u;
			req.isTransition = 0u;

			if (offerGestureGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap, false)) {
#ifdef GRANIMATOR_TEST_COUNTERS
				alg->counters.fireworksScatterCount += 1u;
#endif
			}
		}
		--dtc->fwReleaseWavesRemaining;
		float waveScale = (sizeSpacingScale * (0.75f + 0.50f * decay)) / speedSpacingDiv;
		uint32_t nextSpacing = static_cast<uint32_t>(static_cast<float>(dtc->fwReleaseWaveSpacingFrames) * waveScale + 0.5f);
		if (nextSpacing < 128u) nextSpacing = 128u;
		dtc->fwReleaseWaveCountdown = nextSpacing;
	}

	// 5. Smooth observable scatter radius (0 on pure central ring, bounded by spread).
	float radiusTarget = 0.0f;
	if (dtc->fwReleaseWavesRemaining > 0) {
		radiusTarget = spread * 0.90f;
	} else if (dtc->inputActive && dtc->highGate) {
		float hiNorm = clampf(fastSqrtPositive(dtc->envHigh) / 0.55f, 0.30f, 1.0f);
		radiusTarget = spread * (0.50f + 0.50f * hiNorm);
	}
	dtc->gestureRadius = stepEnvelope(dtc->gestureRadius, radiusTarget, dtc->fwRadiusAttack, dtc->fwRadiusRelease);
	if (dtc->gestureRadius < 1e-4f && radiusTarget == 0.0f) dtc->gestureRadius = 0.0f;
	dtc->gestureRadius = clampf(dtc->gestureRadius, 0.0f, spread);
}

static inline void stepVortexSample(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t currentWriteIdx,
	uint32_t grainLen,
	int& blockAdmissions,
	int blockAdmissionCap)
{
	const float spread = dtc->spreadSmooth;
	const float speed = dtc->speedSmooth;
	const float size = dtc->sizeSmooth;
	const float decay = dtc->decaySmooth;

	const float sizeSpacingScale = 0.55f + 0.90f * size;
	const float sizeAttackScale = 1.30f - 0.60f * size;
	const float sizeBodyScale = 0.72f + 0.56f * size;
	const float decayDurScale = 0.70f + 0.60f * decay;

	const float baseRateHz = 0.35f + 1.15f * speed;
	float midDriveTarget = 0.0f;
	if (dtc->inputActive && dtc->midGate) {
		midDriveTarget = clampf(fastSqrtPositive(dtc->envMid) / 0.85f, 0.25f, 1.50f);
	}
	dtc->midDriveSmooth = stepEnvelope(dtc->midDriveSmooth, midDriveTarget, dtc->vortexMidDriveAttack, dtc->vortexMidDriveRelease);

	float targetRateHz = dtc->inputActive
		? (baseRateHz + (1.50f + 3.20f * speed) * midDriveTarget)
		: (baseRateHz * 0.20f);

	if (dtc->orbitRateHz <= 0.0f && dtc->inputActive) {
		dtc->orbitRateHz = baseRateHz;
	}
	// Decay scales Vortex coasting time constant smoothly (0.22s at 0%, 0.45s at 50%, 0.85s at 100%).
	float coastAlpha = (decay <= 0.5f)
		? (dtc->vortexCoastFastAlpha + (decay * 2.0f) * (dtc->vortexCoastMidAlpha - dtc->vortexCoastFastAlpha))
		: (dtc->vortexCoastMidAlpha + ((decay - 0.5f) * 2.0f) * (dtc->vortexCoastSlowAlpha - dtc->vortexCoastMidAlpha));
	float rateAlpha = (targetRateHz > dtc->orbitRateHz) ? dtc->vortexAccelAlpha : coastAlpha;
	dtc->orbitRateHz += (targetRateHz - dtc->orbitRateHz) * rateAlpha;
	if (!dtc->inputActive && dtc->activeVoiceCount == 0u && dtc->orbitRateHz < 0.05f) {
		dtc->orbitRateHz = 0.0f;
	}

	if (dtc->inputActive || dtc->activeVoiceCount > 0u) {
		dtc->orbitPhase += dtc->orbitRateHz * kTwoPi * dtc->invSampleRate;
		while (dtc->orbitPhase >= kTwoPi) dtc->orbitPhase -= kTwoPi;
		while (dtc->orbitPhase < 0.0f) dtc->orbitPhase += kTwoPi;
	}

	float rOrbit = dtc->inputActive
		? clampf(spread * (0.85f + 0.15f * clampf(dtc->midDriveSmooth, 0.0f, 1.0f)), 0.0f, spread)
		: 0.0f;
	dtc->gestureRadius = rOrbit;

	if (dtc->inputActive) {
		if (dtc->schedulerCountdown > 0u) {
			--dtc->schedulerCountdown;
		}
		if (dtc->schedulerCountdown == 0u) {
			float c = cosUnitInterval(dtc->orbitPhase);
			float s = sinUnitInterval(dtc->orbitPhase);
			float panMain = clampf(rOrbit * c, -spread, spread);

			GrainRequest mainReq;
			mainReq.delayFrames = clampHistoryDelay(kDefaultGrainDelayFrames, dtc->historyValidFrames);
			mainReq.lengthFrames = clampGrainLength(grainLen, dtc->sampleRate);
			mainReq.amp = 0.74f * (0.85f + 0.15f * s) * (0.5f + 0.5f * sizeAttackScale);
			mainReq.pan = panMain;
			mainReq.stereoWidth = spread * 0.50f;
			mainReq.attackWeight = 0.72f;
			mainReq.isAnchor = 0u;
			mainReq.isTransition = 0u;
			offerGestureGrain(alg, dtc, currentWriteIdx, mainReq, blockAdmissions, blockAdmissionCap, true);

			// Trailing orbital wake grain slightly behind in phase and deeper in history.
			float wakePan = clampf(rOrbit * 0.82f * cosUnitInterval(dtc->orbitPhase - 0.55f), -spread, spread);
			uint32_t wakeDelay = kDefaultGrainDelayFrames + static_cast<uint32_t>(0.025f * sizeSpacingScale * decayDurScale * dtc->sampleRate);
			uint32_t wakeLen = clampGrainLength(
				static_cast<uint32_t>(static_cast<float>((grainLen * 4u) / 5u) * decayDurScale),
				dtc->sampleRate);

			GrainRequest wakeReq;
			wakeReq.delayFrames = clampHistoryDelay(wakeDelay, dtc->historyValidFrames);
			wakeReq.lengthFrames = wakeLen;
			wakeReq.amp = 0.28f * sizeBodyScale * (0.80f + 0.40f * decay);
			wakeReq.pan = wakePan;
			wakeReq.stereoWidth = spread * 0.35f;
			wakeReq.attackWeight = 0.25f;
			wakeReq.isAnchor = 0u;
			wakeReq.isTransition = 0u;
			offerGestureGrain(alg, dtc, currentWriteIdx, wakeReq, blockAdmissions, blockAdmissionCap, true);

			uint32_t hop = static_cast<uint32_t>(static_cast<float>((grainLen * 9u) / 20u) * (0.80f + 0.40f * size));
			if (hop < 32u) hop = 32u;
			dtc->schedulerCountdown = hop;
		}
	} else {
		dtc->schedulerCountdown = 0u;
	}
}

static inline void stepBlackHoleSample(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t currentWriteIdx,
	uint32_t grainLen,
	int& blockAdmissions,
	int blockAdmissionCap)
{
	const float spread = dtc->spreadSmooth;
	const float speed = dtc->speedSmooth;
	const float size = dtc->sizeSmooth;
	const float decay = dtc->decaySmooth;

	const float sizeSpacingScale = 0.55f + 0.90f * size;
	const float sizeAttackScale = 1.30f - 0.60f * size;
	const float sizeBodyScale = 0.72f + 0.56f * size;
	const float decayDurScale = 0.75f + 0.50f * decay;      // 0.75x .. 1.25x (1.0x at 50%)
	const float speedRateScale = 0.50f + 1.00f * speed;     // 0.50x .. 1.50x (1.0x at 50%)

	// 1. Bass-driven gravitational pull (strictly 0 when lowGate == 0).
	float pullTarget = 0.0f;
	if (dtc->inputActive && dtc->lowGate) {
		float lowRms = fastSqrtPositive(dtc->envLow);
		pullTarget = clampf((lowRms / (lowRms + 0.35f)) * 1.22f, 0.0f, 0.92f);
		if (dtc->bhLowHoldFrames < kHistoryFrames - 1u) {
			++dtc->bhLowHoldFrames;
		}
		if (pullTarget > dtc->bhPeakPull) {
			dtc->bhPeakPull = pullTarget;
		}
		if (dtc->bhPeakPull >= kBlackHoleEscapeMinPeak && dtc->bhLowHoldFrames >= dtc->bhEscapeMinHoldFrames) {
			dtc->bhEscapeArmed = 1u;
		}
	}

	float pullAtk = clampf(dtc->bhPullAttack * (0.65f + 0.70f * speed), 0.0f, 1.0f);
	float pullRel = clampf(dtc->bhPullRelease * (0.65f + 0.70f * speed), 0.0f, 1.0f);
	dtc->bassPull = stepEnvelope(dtc->bassPull, pullTarget, pullAtk, pullRel);
	if (!dtc->lowGate && dtc->bassPull < 1e-4f) {
		dtc->bassPull = 0.0f;
	}

	// 2. Trigger escaping release fragments as bass falls away.
	if (dtc->bhEscapeCooldown > 0u) {
		--dtc->bhEscapeCooldown;
	}
	if (dtc->bhEscapeArmed && dtc->bhEscapeCooldown == 0u &&
		(!dtc->lowGate || dtc->bassPull <= dtc->bhPeakPull * kBlackHoleEscapeDropRatio)) {
		// Bounded escape fragment count scales with Decay (2 at 0%, 5 at 50%, 8 at 100%).
		int frags = kBlackHoleEscapeFragmentsMin
			+ static_cast<int>(decay * static_cast<float>(kBlackHoleEscapeFragmentsMax - kBlackHoleEscapeFragmentsMin) + 0.5f);
		if (frags < kBlackHoleEscapeFragmentsMin) frags = kBlackHoleEscapeFragmentsMin;
		if (frags > kBlackHoleEscapeFragmentsMax) frags = kBlackHoleEscapeFragmentsMax;
		dtc->bhEscapeRemaining = frags;
		dtc->bhEscapeCountdown = 0u;
		dtc->bhEscapeAnchorPos = dtc->lastAudioWritePos;
		dtc->bhEscapeArmed = 0u;
		dtc->bhLowHoldFrames = 0u;
		dtc->bhPeakPull = 0.0f;
		dtc->bhEscapeCooldown = dtc->bhEscapeCooldownFrames;
	} else if (!dtc->lowGate && !dtc->bhEscapeArmed) {
		dtc->bhLowHoldFrames = 0u;
		dtc->bhPeakPull = 0.0f;
	}

	// 3. Compute narrowed stereo radius and field width (strictly bounded by spread).
	const float rPulled = clampf(spread * (1.0f - 0.88f * dtc->bassPull), 0.0f, spread);
	const float wPulled = clampf(spread * (1.0f - 0.90f * dtc->bassPull), 0.0f, spread);

	if (!dtc->inputActive && dtc->bhEscapeRemaining == 0 && dtc->activeVoiceCount == 0u) {
		dtc->gestureRadius = 0.0f;
	} else if (dtc->bhEscapeRemaining > 0) {
		int totalFrags = 2 + static_cast<int>(decay * 6.0f + 0.5f);
		if (totalFrags < dtc->bhEscapeRemaining) totalFrags = dtc->bhEscapeRemaining;
		int idx = totalFrags - dtc->bhEscapeRemaining;
		float escProg = (totalFrags > 1)
			? (static_cast<float>(idx) / static_cast<float>(totalFrags - 1))
			: 1.0f;
		float rEsc = spread * (0.45f + 0.50f * escProg);
		dtc->gestureRadius = clampf(rEsc > rPulled ? rEsc : rPulled, 0.0f, spread);
	} else {
		dtc->gestureRadius = rPulled;
	}

	// 4. Steady stereo field grains pulled inward by bass.
	if (dtc->inputActive) {
		if (dtc->schedulerCountdown > 0u) {
			--dtc->schedulerCountdown;
		}
		if (dtc->schedulerCountdown == 0u) {
			float rField = clampf(rPulled * (0.88f + 0.12f * rngUnit(dtc->rngState)), 0.0f, spread);

			GrainRequest leftReq;
			leftReq.delayFrames = clampHistoryDelay(kDefaultGrainDelayFrames, dtc->historyValidFrames);
			leftReq.lengthFrames = clampGrainLength(grainLen, dtc->sampleRate);
			leftReq.amp = 0.52f * (0.70f + 0.30f * sizeAttackScale);
			leftReq.pan = -rField;
			leftReq.stereoWidth = wPulled;
			leftReq.attackWeight = 0.55f;
			leftReq.isAnchor = 0u;
			leftReq.isTransition = 0u;
			offerGestureGrain(alg, dtc, currentWriteIdx, leftReq, blockAdmissions, blockAdmissionCap, true);

			GrainRequest rightReq;
			uint32_t rightOffset = static_cast<uint32_t>(192.0f * sizeSpacingScale + 0.5f);
			rightReq.delayFrames = clampHistoryDelay(kDefaultGrainDelayFrames + rightOffset, dtc->historyValidFrames);
			rightReq.lengthFrames = clampGrainLength(grainLen, dtc->sampleRate);
			rightReq.amp = 0.52f * (0.70f + 0.30f * sizeAttackScale);
			rightReq.pan = rField;
			rightReq.stereoWidth = wPulled;
			rightReq.attackWeight = 0.55f;
			rightReq.isAnchor = 0u;
			rightReq.isTransition = 0u;
			offerGestureGrain(alg, dtc, currentWriteIdx, rightReq, blockAdmissions, blockAdmissionCap, true);

			if (dtc->bassPull > 0.20f) {
				GrainRequest coreReq;
				coreReq.delayFrames = clampHistoryDelay(kDefaultGrainDelayFrames + 96u, dtc->historyValidFrames);
				coreReq.lengthFrames = clampGrainLength(grainLen, dtc->sampleRate);
				coreReq.amp = 0.35f * dtc->bassPull * sizeBodyScale;
				coreReq.pan = 0.0f;
				coreReq.stereoWidth = wPulled * 0.5f;
				coreReq.attackWeight = 0.15f;
				coreReq.isAnchor = 0u;
				coreReq.isTransition = 0u;
				offerGestureGrain(alg, dtc, currentWriteIdx, coreReq, blockAdmissions, blockAdmissionCap, false);
			}

			uint32_t hop = static_cast<uint32_t>(static_cast<float>(grainLen / 2u) / (0.75f + 0.50f * speed));
			if (hop < 32u) hop = 32u;
			dtc->schedulerCountdown = hop;
		}
	} else {
		dtc->schedulerCountdown = 0u;
	}

	// 5. Escaping release fragments reading real input history from before bass fell.
	if (dtc->bhEscapeCountdown > 0u) {
		--dtc->bhEscapeCountdown;
	}
	if (dtc->bhEscapeRemaining > 0 && dtc->bhEscapeCountdown == 0u) {
		int totalFrags = 2 + static_cast<int>(decay * 6.0f + 0.5f);
		if (totalFrags < dtc->bhEscapeRemaining) totalFrags = dtc->bhEscapeRemaining;
		int idx = totalFrags - dtc->bhEscapeRemaining;
		float prog = (totalFrags > 1)
			? (static_cast<float>(idx) / static_cast<float>(totalFrags - 1))
			: 1.0f;
		float dir = (idx & 1) ? -1.0f : 1.0f;
		float panEsc = clampf(dir * spread * (0.45f + 0.50f * prog), -spread, spread);
		uint32_t fragLen = clampGrainLength(
			static_cast<uint32_t>(static_cast<float>(grainLen) * (0.65f + 0.25f * prog) * decayDurScale),
			dtc->sampleRate);

		uint32_t ageFromAnchor = (currentWriteIdx - dtc->bhEscapeAnchorPos) & kHistoryMask;
		uint32_t backFromAnchor = fragLen + 128u + static_cast<uint32_t>(static_cast<float>(idx) * 480.0f * sizeSpacingScale);
		uint32_t delayFrames = clampHistoryDelay(ageFromAnchor + backFromAnchor, dtc->historyValidFrames);

		GrainRequest escReq;
		escReq.delayFrames = delayFrames;
		escReq.lengthFrames = fragLen;
		escReq.amp = 0.62f * (1.0f - 0.45f * prog) * (0.80f + 0.20f * sizeAttackScale);
		escReq.pan = panEsc;
		escReq.stereoWidth = clampf(spread * (0.45f + 0.45f * prog), 0.0f, spread);
		escReq.attackWeight = 0.80f;
		escReq.isAnchor = 0u;
		escReq.isTransition = 0u;

		if (offerGestureGrain(alg, dtc, currentWriteIdx, escReq, blockAdmissions, blockAdmissionCap, false)) {
#ifdef GRANIMATOR_TEST_COUNTERS
			alg->counters.blackHoleEscapeCount += 1u;
#endif
		}
		--dtc->bhEscapeRemaining;
		float escScale = (sizeSpacingScale * decayDurScale) / speedRateScale;
		uint32_t nextEsc = static_cast<uint32_t>(static_cast<float>(dtc->bhEscapeSpacingFrames) * escScale + 0.5f);
		if (nextEsc < 128u) nextEsc = 128u;
		dtc->bhEscapeCountdown = nextEsc;
	}
}

static inline void stepBoundedTrailSample(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	uint32_t currentWriteIdx,
	uint32_t grainLen,
	int& blockAdmissions,
	int blockAdmissionCap)
{
	if (dtc->inputActive || dtc->trailRemainingFrames == 0u || dtc->trailTotalFrames == 0u) {
		return;
	}
	--dtc->trailRemainingFrames;
	if (dtc->trailCountdown > 0u) {
		--dtc->trailCountdown;
		return;
	}

	// Avoid doubling over active Fireworks release waves or Black Hole escape bursts.
	if (dtc->fwReleaseWavesRemaining > 0 || dtc->bhEscapeRemaining > 0) {
		dtc->trailCountdown = static_cast<uint32_t>(0.020f * dtc->sampleRate + 0.5f);
		return;
	}

	const float spread = dtc->spreadSmooth;
	const float speed = dtc->speedSmooth;
	const float size = dtc->sizeSmooth;
	const float decay = dtc->decaySmooth;
	if (decay <= 0.02f) {
		dtc->trailRemainingFrames = 0u;
		return;
	}

	float fracLeft = static_cast<float>(dtc->trailRemainingFrames) / static_cast<float>(dtc->trailTotalFrames);
	float amp = dtc->trailInitAmp * fracLeft * fracLeft * clampf(decay * 1.15f, 0.0f, 1.0f);
	if (amp < 0.025f) {
		dtc->trailRemainingFrames = 0u;
		return;
	}

	uint32_t trailLen = clampGrainLength(
		static_cast<uint32_t>(static_cast<float>(grainLen) * (0.75f + 0.45f * decay)),
		dtc->sampleRate);
	uint32_t ageFromAnchor = (currentWriteIdx - dtc->trailAnchorPos) & kHistoryMask;
	uint32_t jitter = static_cast<uint32_t>(rngUnit(dtc->rngState) * 0.040f * dtc->sampleRate);
	uint32_t delayFrames = clampHistoryDelay(ageFromAnchor + trailLen + 64u + jitter, dtc->historyValidFrames);

	float trailPan = 0.0f;
	if (dtc->gesture == kGestureVortex) {
		trailPan = clampf(spread * 0.78f * cosUnitInterval(dtc->orbitPhase), -spread, spread);
	} else if (dtc->gesture == kGestureBlackHole) {
		dtc->trailPanSign = -dtc->trailPanSign;
		trailPan = clampf(dtc->trailPanSign * spread * (0.35f + 0.50f * (1.0f - fracLeft)), -spread, spread);
	} else {
		dtc->trailPanSign = -dtc->trailPanSign;
		trailPan = clampf(dtc->trailPanSign * spread * (0.40f + 0.50f * (1.0f - fracLeft)), -spread, spread);
	}

	GrainRequest req;
	req.delayFrames = delayFrames;
	req.lengthFrames = trailLen;
	req.amp = amp;
	req.pan = trailPan;
	req.stereoWidth = spread * 0.45f;
	req.attackWeight = 0.35f;
	req.isAnchor = 0u;
	req.isTransition = 0u;

	offerGestureGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap, true);

	float hopSec = (0.030f + 0.028f * size) / (0.60f + 0.80f * speed);
	uint32_t nextHop = static_cast<uint32_t>(hopSec * dtc->sampleRate + 0.5f);
	if (nextHop < 128u) nextHop = 128u;
	dtc->trailCountdown = nextHop;
}

static void renderBlockVoices(
	GranimatorAlgorithm* alg,
	GranimatorDtc* dtc,
	const StereoSample* history,
	uint32_t blockWriteStart,
	int numFrames,
	float* wetL,
	float* wetR,
	int& blockAdmissions,
	int blockAdmissionCap,
	float& blockMaxAbsPan)
{
	memset(wetL, 0, static_cast<size_t>(numFrames) * sizeof(float));
	memset(wetR, 0, static_cast<size_t>(numFrames) * sizeof(float));

	const float smoothC = dtc->smoothCoeff;
	const float splitAlpha = dtc->sizeSplitAlpha;
	for (int i = 0; i < numFrames; ++i) {
		// Per-parameter one-pole smoothing.
		dtc->speedSmooth += (dtc->speedTarget - dtc->speedSmooth) * smoothC;
		dtc->spreadSmooth += (dtc->spreadTarget - dtc->spreadSmooth) * smoothC;
		dtc->sizeSmooth += (dtc->sizeTarget - dtc->sizeSmooth) * smoothC;
		dtc->decaySmooth += (dtc->decayTarget - dtc->decaySmooth) * smoothC;
		if (absf(dtc->speedTarget - dtc->speedSmooth) < 1e-6f) dtc->speedSmooth = dtc->speedTarget;
		if (absf(dtc->spreadTarget - dtc->spreadSmooth) < 1e-6f) dtc->spreadSmooth = dtc->spreadTarget;
		if (absf(dtc->sizeTarget - dtc->sizeSmooth) < 1e-6f) dtc->sizeSmooth = dtc->sizeTarget;
		if (absf(dtc->decayTarget - dtc->decaySmooth) < 1e-6f) dtc->decaySmooth = dtc->decayTarget;

		const uint32_t currentWriteIdx = (blockWriteStart + static_cast<uint32_t>(i)) & kHistoryMask;
		updateBandAnalysisSample(alg, dtc, history[currentWriteIdx], currentWriteIdx);

		float grainSec = kMinGrainSeconds + dtc->sizeSmooth * (kMaxGrainSeconds - kMinGrainSeconds);
		uint32_t grainLen = static_cast<uint32_t>(grainSec * dtc->sampleRate + 0.5f);
		if (grainLen < 32u) grainLen = 32u;

		switch (dtc->gesture) {
		case kGestureFireworks:
			stepFireworksSample(alg, dtc, currentWriteIdx, grainLen, blockAdmissions, blockAdmissionCap);
			break;
		case kGestureVortex:
			stepVortexSample(alg, dtc, currentWriteIdx, grainLen, blockAdmissions, blockAdmissionCap);
			break;
		case kGestureBlackHole:
			stepBlackHoleSample(alg, dtc, currentWriteIdx, grainLen, blockAdmissions, blockAdmissionCap);
			break;
		default:
			stepFireworksSample(alg, dtc, currentWriteIdx, grainLen, blockAdmissions, blockAdmissionCap);
			break;
		}
		stepBoundedTrailSample(alg, dtc, currentWriteIdx, grainLen, blockAdmissions, blockAdmissionCap);

#ifdef GRANIMATOR_TEST_COUNTERS
		if (alg->stress.enabled) {
			const GranimatorTestOfferStress& st = alg->stress;
			const float spreadSt = dtc->spreadSmooth;
			const uint32_t stLen = clampGrainLength(
				st.grainLengthFrames > 0u ? st.grainLengthFrames : grainLen,
				dtc->sampleRate);
			const float stAmp = st.amp > 0.0f ? st.amp : 0.35f;

			// 1. Optional aligned multi-start burst injected on frame 0 of matching blocks.
			if (i == 0 && st.burstOffersPerBlock > 0u && st.burstRemainingBlocks > 0u) {
				uint32_t period = st.burstPeriodBlocks > 0u ? st.burstPeriodBlocks : 1u;
				if ((alg->stressBlockCounter % period) == 0u) {
					for (uint32_t k = 0u; k < st.burstOffersPerBlock; ++k) {
						float uPan = rngUnit(dtc->rngState) * 2.0f - 1.0f;
						uint32_t delay = kDefaultGrainDelayFrames
							+ static_cast<uint32_t>(rngUnit(dtc->rngState) * 0.080f * dtc->sampleRate);
						GrainRequest req;
						req.delayFrames = clampHistoryDelay(delay, dtc->historyValidFrames);
						req.lengthFrames = stLen;
						req.amp = stAmp;
						req.pan = clampf(uPan * spreadSt, -spreadSt, spreadSt);
						req.stereoWidth = spreadSt * 0.5f;
						req.attackWeight = 0.5f;
						req.isAnchor = 0u;
						req.isTransition = 0u;
						offerGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap);
					}
					if (alg->stress.burstRemainingBlocks < 0xFFFFFFFFu) {
						--alg->stress.burstRemainingBlocks;
					}
				}
			}

			// 2. Optional target concurrent occupancy maintenance (strictly through offerGrain).
			if (st.targetOccupancy > 0u && dtc->activeVoiceCount < st.targetOccupancy) {
				uint32_t anchorsActive = 0u;
				if (st.anchorCount > 0u) {
					for (int vi = 0; vi < kMaxVoices; ++vi) {
						if (dtc->voices[vi].active && dtc->voices[vi].isAnchor) ++anchorsActive;
					}
				}
				while (dtc->activeVoiceCount < st.targetOccupancy && blockAdmissions < blockAdmissionCap) {
					float uPan = rngUnit(dtc->rngState) * 2.0f - 1.0f;
					uint32_t delay = kDefaultGrainDelayFrames
						+ static_cast<uint32_t>(rngUnit(dtc->rngState) * 0.080f * dtc->sampleRate);
					uint32_t jitterLen = xorshift32(dtc->rngState) & 511u;
					GrainRequest req;
					req.delayFrames = clampHistoryDelay(delay, dtc->historyValidFrames);
					req.lengthFrames = clampGrainLength(stLen + jitterLen, dtc->sampleRate);
					req.amp = stAmp;
					req.pan = clampf(uPan * spreadSt, -spreadSt, spreadSt);
					req.stereoWidth = spreadSt * 0.5f;
					req.attackWeight = 0.5f;
					req.isAnchor = (anchorsActive < st.anchorCount) ? 1u : 0u;
					req.isTransition = (st.allowTransitionFill && dtc->activeVoiceCount >= static_cast<uint32_t>(kNormalVoiceLimit)) ? 1u : 0u;
					if (!offerGrain(alg, dtc, currentWriteIdx, req, blockAdmissions, blockAdmissionCap)) {
						break;
					}
					if (req.isAnchor) ++anchorsActive;
				}
			}
		}
#endif

		if (dtc->gestureXfadeRemaining > 0u) {
			--dtc->gestureXfadeRemaining;
			if (dtc->gestureXfadeRemaining == 0u) {
				dtc->gestureXfadeReserveLeft = 0u;
			}
		}

		// Render all active grains for frame i at exact unit rate (1 sample/frame, zero pitch transposition).
		const float spreadNow = dtc->spreadSmooth;
		const float sizeDev = dtc->sizeSmooth - 0.5f; // [-0.5, +0.5]; exact 0.0 at Size=50%
		float accAttackL = 0.0f;
		float accAttackR = 0.0f;
		float accBodyL = 0.0f;
		float accBodyR = 0.0f;
		float totalVoiceWeight = 0.0f;
		for (int vIdx = 0; vIdx < kMaxVoices; ++vIdx) {
			GrainVoice& v = dtc->voices[vIdx];
			if (!v.active) continue;

			const StereoSample s = history[v.readPos];
			v.readPos = (v.readPos + 1u) & kHistoryMask;

			float u = static_cast<float>(v.age) * v.invLength;
			// Size-warped Hann window: snappy front-loaded contact when Small, slower blooming rise when Large,
			// exact symmetric Hann when Size=50% (sizeDev == 0).
			float uWarp = clampf(u - 1.50f * sizeDev * u * (1.0f - u), 0.0f, 1.0f);
			float env = evalHann(dtc->hannLut, uWarp);
			float g = env * v.amp * v.fadeGain;

			float pL = v.panL;
			float pR = v.panR;
			float absPan = absf(v.pan);
			if (absPan > spreadNow) {
				float clampedPan = clampf(v.pan, -spreadNow, spreadNow);
				pL = fastSqrtPositive(1.0f - clampedPan);
				pR = fastSqrtPositive(1.0f + clampedPan);
				absPan = absf(clampedPan);
			}
			if (absPan > blockMaxAbsPan) {
				blockMaxAbsPan = absPan;
			}
			float panPeak = pL > pR ? pL : pR;
			totalVoiceWeight += g * panPeak;

			float effWidth = v.stereoWidth < spreadNow ? v.stereoWidth : spreadNow;
			float mid = 0.5f * (s.l + s.r);
			float side = 0.5f * (s.l - s.r) * effWidth;
			float gL = (mid + side) * pL * g;
			float gR = (mid - side) * pR * g;

			// Partition grain sample into time-varying attack-phase vs sustained-body bus.
			float earlyEnv = (1.0f - u) * (1.0f - u);
			float aFrac = clampf(0.15f * v.attackWeight + 0.85f * v.attackWeight * earlyEnv, 0.0f, 1.0f);
			float bFrac = 1.0f - aFrac;
			accAttackL += gL * aFrac;
			accAttackR += gR * aFrac;
			accBodyL += gL * bFrac;
			accBodyR += gR * bFrac;

			++v.age;
			if (v.fadingOut) {
				v.fadeGain -= v.fadeStep;
				if (v.fadeGain <= 0.0f) {
					v.fadeGain = 0.0f;
					v.active = 0u;
					if (dtc->activeVoiceCount > 0u) --dtc->activeVoiceCount;
					continue;
				}
			}
			if (v.age >= v.length) {
				v.active = 0u;
				if (dtc->activeVoiceCount > 0u) --dtc->activeVoiceCount;
			}
		}

		// Shared complementary attack/body band weighting (exact flat unity pass-through at Size=50%;
		// weights only existing source bands, never fabricates bass or noise).
		dtc->sizeAttackLpL += splitAlpha * (accAttackL - dtc->sizeAttackLpL);
		dtc->sizeAttackLpR += splitAlpha * (accAttackR - dtc->sizeAttackLpR);
		dtc->sizeBodyLpL += splitAlpha * (accBodyL - dtc->sizeBodyLpL);
		dtc->sizeBodyLpR += splitAlpha * (accBodyR - dtc->sizeBodyLpR);
		if (absf(dtc->sizeAttackLpL) < kDenormalFlush) dtc->sizeAttackLpL = 0.0f;
		if (absf(dtc->sizeAttackLpR) < kDenormalFlush) dtc->sizeAttackLpR = 0.0f;
		if (absf(dtc->sizeBodyLpL) < kDenormalFlush) dtc->sizeBodyLpL = 0.0f;
		if (absf(dtc->sizeBodyLpR) < kDenormalFlush) dtc->sizeBodyLpR = 0.0f;

		float accL = 0.0f;
		float accR = 0.0f;
		if (absf(sizeDev) < 1e-6f) {
			accL = accAttackL + accBodyL;
			accR = accAttackR + accBodyR;
		} else {
			float gAtkLp = 1.0f;
			float gAtkHp = 1.0f;
			float gBodLp = 1.0f;
			float gBodHp = 1.0f;
			if (sizeDev < 0.0f) {
				float sSmall = -2.0f * sizeDev; // [0, 1]
				gAtkLp = 1.0f - 0.50f * sSmall;
				gAtkHp = 1.0f + 0.65f * sSmall;
				gBodLp = 1.0f - 0.55f * sSmall;
				gBodHp = 1.0f - 0.05f * sSmall;
			} else {
				float sLarge = 2.0f * sizeDev;  // [0, 1]
				gAtkLp = 1.0f + 0.25f * sLarge;
				gAtkHp = 1.0f - 0.55f * sLarge;
				gBodLp = 1.0f + 0.70f * sLarge;
				gBodHp = 1.0f - 0.35f * sLarge;
			}
			float atkHpL = accAttackL - dtc->sizeAttackLpL;
			float atkHpR = accAttackR - dtc->sizeAttackLpR;
			float bodHpL = accBodyL - dtc->sizeBodyLpL;
			float bodHpR = accBodyR - dtc->sizeBodyLpR;
			accL = dtc->sizeAttackLpL * gAtkLp + atkHpL * gAtkHp + dtc->sizeBodyLpL * gBodLp + bodHpL * gBodHp;
			accR = dtc->sizeAttackLpR * gAtkLp + atkHpR * gAtkHp + dtc->sizeBodyLpR * gBodLp + bodHpR * gBodHp;
		}

		float targetHeadroom = (totalVoiceWeight > kHeadroomThreshold)
			? (kHeadroomThreshold / totalVoiceWeight)
			: 1.0f;
		float hrAlpha = (targetHeadroom < dtc->headroomGain)
			? dtc->headroomAttackAlpha
			: dtc->headroomReleaseAlpha;
		dtc->headroomGain += (targetHeadroom - dtc->headroomGain) * hrAlpha;
		if (targetHeadroom == 1.0f && absf(dtc->headroomGain - 1.0f) < 1e-6f) {
			dtc->headroomGain = 1.0f;
		}
		accL *= dtc->headroomGain;
		accR *= dtc->headroomGain;

		wetL[i] = limitBusVoltage(accL);
		wetR[i] = limitBusVoltage(accR);
	}
}

// --- Factory callbacks ---
static void calculateRequirements(_NT_algorithmRequirements& req, const int32_t*) {
	req.numParameters = ARRAY_SIZE(kParameters);
	req.sram = sizeof(GranimatorAlgorithm);
	req.dram = kHistoryFrames * sizeof(StereoSample);
	req.dtc = sizeof(GranimatorDtc);
	req.itc = 0;
}

static _NT_algorithm* construct(
	const _NT_algorithmMemoryPtrs& ptrs,
	const _NT_algorithmRequirements&,
	const int32_t*)
{
	GranimatorAlgorithm* alg = new (ptrs.sram) GranimatorAlgorithm();
	alg->parameters = kParameters;
	alg->parameterPages = &kParameterPages;

	alg->dtc = reinterpret_cast<GranimatorDtc*>(ptrs.dtc);
	alg->history = reinterpret_cast<StereoSample*>(ptrs.dram);

	memset(alg->dtc, 0, sizeof(GranimatorDtc));
	memset(alg->history, 0, kHistoryFrames * sizeof(StereoSample));

	// Populate Hann window LUT in DTC: w(u) = 0.5 * (1 - cos(2*pi*u)), u in [0, 1].
	for (int i = 0; i <= kHannTableSize; ++i) {
		float u = static_cast<float>(i) / static_cast<float>(kHannTableSize);
		alg->dtc->hannLut[i] = 0.5f * (1.0f - cosUnitInterval(kTwoPi * u));
	}
	alg->dtc->hannLut[0] = 0.0f;
	alg->dtc->hannLut[kHannTableSize] = 0.0f;

	float sr = static_cast<float>(NT_globals.sampleRate);
	if (!isFiniteFloat(sr) || sr < 8000.0f || sr > 192000.0f) {
		sr = 48000.0f;
	}
	alg->dtc->sampleRate = sr;
	alg->dtc->invSampleRate = 1.0f / sr;
	alg->dtc->smoothCoeff = 1.0f / (1.0f + kParamSmoothSeconds * sr);

	// Precompute 3-band LR4 crossover biquad coefficients (200 Hz and 2200 Hz).
	computeButterworthLP2(alg->dtc->coeffLp200, kLowCrossoverHz, sr);
	computeButterworthHP2(alg->dtc->coeffHp200, kLowCrossoverHz, sr);
	computeButterworthLP2(alg->dtc->coeffLp2200, kHighCrossoverHz, sr);
	computeButterworthHP2(alg->dtc->coeffHp2200, kHighCrossoverHz, sr);

	// Precompute envelope and motion smoothing alphas.
	alg->dtc->envTotalAlpha = onePoleAlpha(kEnvTotalSmoothSec, sr);
	alg->dtc->envLowAlpha = onePoleAlpha(kEnvLowSmoothSec, sr);
	alg->dtc->envMidAlpha = onePoleAlpha(kEnvMidSmoothSec, sr);
	alg->dtc->envHighAlpha = onePoleAlpha(kEnvHighSmoothSec, sr);
	alg->dtc->vortexMidDriveAttack = onePoleAlpha(kVortexMidDriveAttackSec, sr);
	alg->dtc->vortexMidDriveRelease = onePoleAlpha(kVortexMidDriveReleaseSec, sr);
	alg->dtc->fwRadiusAttack = onePoleAlpha(kFireworksRadiusAttackSec, sr);
	alg->dtc->fwRadiusRelease = onePoleAlpha(kFireworksRadiusReleaseSec, sr);
	alg->dtc->vortexAccelAlpha = onePoleAlpha(kVortexAccelSec, sr);
	alg->dtc->vortexCoastFastAlpha = onePoleAlpha(kVortexCoastFastSec, sr);
	alg->dtc->vortexCoastMidAlpha = onePoleAlpha(kVortexCoastMidSec, sr);
	alg->dtc->vortexCoastSlowAlpha = onePoleAlpha(kVortexCoastSlowSec, sr);
	alg->dtc->bhPullAttack = onePoleAlpha(kBlackHolePullAttackSec, sr);
	alg->dtc->bhPullRelease = onePoleAlpha(kBlackHolePullReleaseSec, sr);
	alg->dtc->sizeSplitAlpha = onePoleAlpha(1.0f / (kTwoPi * kSizeSplitCutoffHz), sr);
	alg->dtc->headroomGain = 1.0f;
	alg->dtc->headroomAttackAlpha = onePoleAlpha(kHeadroomAttackSec, sr);
	alg->dtc->headroomReleaseAlpha = onePoleAlpha(kHeadroomReleaseSec, sr);

	// Precompute frame-count thresholds for Fireworks qualified release and Black Hole escape.
	alg->dtc->fwRingQualifyFrames = static_cast<uint32_t>(kFireworksRingQualifySec * sr + 0.5f);
	alg->dtc->fwLiveAudioMaxGapFrames = static_cast<uint32_t>(0.012f * sr + 0.5f);
	alg->dtc->fwReleaseWaveSpacingFrames = static_cast<uint32_t>(kFireworksReleaseWaveSpacingSec * sr + 0.5f);
	alg->dtc->fwReleaseCooldownFrames = static_cast<uint32_t>(kFireworksReleaseCooldownSec * sr + 0.5f);
	alg->dtc->bhEscapeMinHoldFrames = static_cast<uint32_t>(kBlackHoleEscapeMinHoldSec * sr + 0.5f);
	alg->dtc->bhEscapeSpacingFrames = static_cast<uint32_t>(kBlackHoleEscapeSpacingSec * sr + 0.5f);
	alg->dtc->bhEscapeCooldownFrames = static_cast<uint32_t>(kBlackHoleEscapeCooldownSec * sr + 0.5f);

	uint32_t fadeFrames = static_cast<uint32_t>(kStealFadeSeconds * sr + 0.5f);
	if (fadeFrames < 16u) fadeFrames = 16u;
	alg->dtc->stealFadeFrames = fadeFrames;
	uint32_t xfadeFrames = static_cast<uint32_t>(kGestureXfadeSeconds * sr + 0.5f);
	if (xfadeFrames < 64u) xfadeFrames = 64u;
	alg->dtc->gestureXfadeFrames = xfadeFrames;
	alg->dtc->trailPanSign = 1.0f;
	alg->dtc->rngState = 0x52616E64u; // Deterministic seed ("Rand")

	// Default control targets (synced from host v[] on parameterChanged / first step).
	alg->dtc->gesture = kParameters[kParamGesture].def;
	alg->dtc->speedTarget = normParam1000(kParameters[kParamSpeed].def);
	alg->dtc->speedSmooth = alg->dtc->speedTarget;
	alg->dtc->spreadTarget = normParam1000(kParameters[kParamSpread].def);
	alg->dtc->spreadSmooth = alg->dtc->spreadTarget;
	alg->dtc->sizeTarget = normParam1000(kParameters[kParamSize].def);
	alg->dtc->sizeSmooth = alg->dtc->sizeTarget;
	alg->dtc->decayTarget = normParam1000(kParameters[kParamDecay].def);
	alg->dtc->decaySmooth = alg->dtc->decayTarget;

#ifdef GRANIMATOR_TEST_COUNTERS
	memset(&alg->counters, 0, sizeof(alg->counters));
	alg->counters.voiceCap = static_cast<uint32_t>(kMaxVoices);
	alg->counters.transitionReserve = static_cast<uint32_t>(kTransitionReserve);
#endif

	return alg;
}

static void parameterChanged(_NT_algorithm* self, int p) {
	GranimatorAlgorithm* alg = static_cast<GranimatorAlgorithm*>(self);
	if (!alg || !alg->v || !alg->dtc) return;
	GranimatorDtc* dtc = alg->dtc;

	switch (p) {
	case kParamGesture: {
		int32_t g = alg->v[kParamGesture];
		if (g < 0) g = 0;
		if (g >= kNumGestures) g = kNumGestures - 1;
		if (g != dtc->gesture) {
			beginGestureTransition(alg, dtc, g);
		}
		break;
	}
	case kParamSpeed:
		dtc->speedTarget = normParam1000(alg->v[kParamSpeed]);
		if (!alg->paramsSynced) dtc->speedSmooth = dtc->speedTarget;
		break;
	case kParamSpread:
		dtc->spreadTarget = normParam1000(alg->v[kParamSpread]);
		if (!alg->paramsSynced) dtc->spreadSmooth = dtc->spreadTarget;
		break;
	case kParamSize:
		dtc->sizeTarget = normParam1000(alg->v[kParamSize]);
		if (!alg->paramsSynced) dtc->sizeSmooth = dtc->sizeTarget;
		break;
	case kParamDecay:
		dtc->decayTarget = normParam1000(alg->v[kParamDecay]);
		if (!alg->paramsSynced) dtc->decaySmooth = dtc->decayTarget;
		break;
	default:
		break;
	}
}

static void step(_NT_algorithm* self, float* busFrames, int numFramesBy4) {
	GranimatorAlgorithm* alg = static_cast<GranimatorAlgorithm*>(self);
	if (!alg || !alg->dtc || !alg->history || !alg->v || !busFrames || numFramesBy4 <= 0) {
		return;
	}

	if (!alg->paramsSynced) {
		syncParamsFromValues(alg, true);
	} else {
		syncParamsFromValues(alg, false);
	}

	const int numFrames = numFramesBy4 * 4;
	GranimatorDtc* dtc = alg->dtc;
	StereoSample* history = alg->history;

	const int inBusL = alg->v[kParamInputL];
	const int inBusR = alg->v[kParamInputR];
	const int outBusL = alg->v[kParamOutputL];
	const int outBusR = alg->v[kParamOutputR];
	const bool replaceL = (alg->v[kParamOutputLMode] != 0);
	const bool replaceR = (alg->v[kParamOutputRMode] != 0);

	const float* inL = (inBusL >= 1 && inBusL <= kNT_lastBus)
		? (busFrames + (inBusL - 1) * numFrames)
		: NULL;
	const float* inR = (inBusR >= 1 && inBusR <= kNT_lastBus)
		? (busFrames + (inBusR - 1) * numFrames)
		: NULL;
	float* outL = (outBusL >= 1 && outBusL <= kNT_lastBus)
		? (busFrames + (outBusL - 1) * numFrames)
		: NULL;
	float* outR = (outBusR >= 1 && outBusR <= kNT_lastBus)
		? (busFrames + (outBusR - 1) * numFrames)
		: NULL;

	// 1. Capture stereo input into shared DRAM history before touching outputs (safe for in-place routing).
	const uint32_t blockWriteStart = dtc->writePos;
	uint32_t wPos = blockWriteStart;
	for (int i = 0; i < numFrames; ++i) {
		float sL = inL ? sanitizeSample(inL[i]) : 0.0f;
		float sR = inR ? sanitizeSample(inR[i]) : 0.0f;
		history[wPos].l = sL;
		history[wPos].r = sR;
		wPos = (wPos + 1u) & kHistoryMask;
	}
	dtc->writePos = wPos;
	if (dtc->historyValidFrames < kHistoryFrames) {
		uint32_t remaining = kHistoryFrames - dtc->historyValidFrames;
		uint32_t add = static_cast<uint32_t>(numFrames);
		dtc->historyValidFrames += (add < remaining) ? add : remaining;
	}

	// 2. Analyze bands and render grains into NT_globals.workBuffer scratch (with bounded stack fallback).
	int blockAdmissions = 0;
	float blockMaxAbsPan = 0.0f;
	const int blockAdmissionCap = maxAdmissionsForBlock(numFrames);
	const uint32_t scratchBytesNeeded = static_cast<uint32_t>(numFrames) * 2u * sizeof(float);

	if (NT_globals.workBuffer != NULL && NT_globals.workBufferSizeBytes >= scratchBytesNeeded) {
		float* wetL = NT_globals.workBuffer;
		float* wetR = NT_globals.workBuffer + numFrames;
		renderBlockVoices(
			alg, dtc, history, blockWriteStart, numFrames,
			wetL, wetR, blockAdmissions, blockAdmissionCap, blockMaxAbsPan);

		if (outL) {
			if (replaceL) {
				for (int i = 0; i < numFrames; ++i) outL[i] = wetL[i];
			} else {
				for (int i = 0; i < numFrames; ++i) outL[i] += wetL[i];
			}
		}
		if (outR) {
			if (replaceR) {
				for (int i = 0; i < numFrames; ++i) outR[i] = wetR[i];
			} else {
				for (int i = 0; i < numFrames; ++i) outR[i] += wetR[i];
			}
		}
	} else {
		float wetL[kFallbackScratchFrames];
		float wetR[kFallbackScratchFrames];
		int offset = 0;
		while (offset < numFrames) {
			int chunk = numFrames - offset;
			if (chunk > kFallbackScratchFrames) chunk = kFallbackScratchFrames;
			uint32_t chunkWriteStart = (blockWriteStart + static_cast<uint32_t>(offset)) & kHistoryMask;
			renderBlockVoices(
				alg, dtc, history, chunkWriteStart, chunk,
				wetL, wetR, blockAdmissions, blockAdmissionCap, blockMaxAbsPan);

			if (outL) {
				if (replaceL) {
					for (int i = 0; i < chunk; ++i) outL[offset + i] = wetL[i];
				} else {
					for (int i = 0; i < chunk; ++i) outL[offset + i] += wetL[i];
				}
			}
			if (outR) {
				if (replaceR) {
					for (int i = 0; i < chunk; ++i) outR[offset + i] = wetR[i];
				} else {
					for (int i = 0; i < chunk; ++i) outR[offset + i] += wetR[i];
				}
			}
			offset += chunk;
		}
	}

#ifdef GRANIMATOR_TEST_COUNTERS
	uint32_t soundingNow = 0u;
	uint32_t anchorsNow = 0u;
	uint32_t fadingNow = 0u;
	for (int i = 0; i < kMaxVoices; ++i) {
		if (dtc->voices[i].active) {
			++soundingNow;
			if (dtc->voices[i].isAnchor) ++anchorsNow;
			if (dtc->voices[i].fadingOut) ++fadingNow;
		}
	}
	dtc->activeVoiceCount = soundingNow;
	alg->counters.sounding = soundingNow;
	alg->counters.occupancy = soundingNow;
	alg->counters.anchorCount = anchorsNow;
	alg->counters.fadingOutCount = fadingNow;
	if (alg->stress.enabled) {
		alg->stressBlockCounter += 1u;
	}
	if (soundingNow > alg->counters.peakSounding) {
		alg->counters.peakSounding = soundingNow;
	}
	alg->counters.lastBlockAdmissions = static_cast<uint32_t>(blockAdmissions);
	if (static_cast<uint32_t>(blockAdmissions) > alg->counters.maxBlockAdmissions) {
		alg->counters.maxBlockAdmissions = static_cast<uint32_t>(blockAdmissions);
	}
	alg->counters.envTotal = dtc->envTotal;
	alg->counters.envLow = dtc->envLow;
	alg->counters.envMid = dtc->envMid;
	alg->counters.envHigh = dtc->envHigh;
	alg->counters.inputActive = dtc->inputActive;
	alg->counters.lowGate = dtc->lowGate;
	alg->counters.midGate = dtc->midGate;
	alg->counters.highGate = dtc->highGate;
	alg->counters.gestureRadius = dtc->gestureRadius;
	alg->counters.maxGrainAbsPan = blockMaxAbsPan;
	alg->counters.orbitPhase = dtc->orbitPhase;
	alg->counters.orbitRateHz = dtc->orbitRateHz;
	alg->counters.bassPull = dtc->bassPull;
#endif
}

static const _NT_factory kFactory = {
	.guid = kPluginGuid,
	.name = "Granimator",
	.description = "Stereo granular motion effect",
	.numSpecifications = 0,
	.specifications = NULL,
	.calculateStaticRequirements = NULL,
	.initialise = NULL,
	.calculateRequirements = calculateRequirements,
	.construct = construct,
	.parameterChanged = parameterChanged,
	.step = step,
	.draw = NULL,
	.midiRealtime = NULL,
	.midiMessage = NULL,
	.tags = kNT_tagEffect,
	.hasCustomUi = NULL,
	.customUi = NULL,
	.setupUi = NULL,
	.serialise = NULL,
	.deserialise = NULL,
	.midiSysEx = NULL,
	.parameterUiPrefix = NULL,
	.parameterString = NULL,
};

} // namespace

extern "C" uintptr_t pluginEntry(_NT_selector selector, uint32_t data) {
	switch (selector) {
	case kNT_selector_version:
		return kNT_apiVersionCurrent;
	case kNT_selector_numFactories:
		return 1;
	case kNT_selector_factoryInfo:
		return data == 0 ? reinterpret_cast<uintptr_t>(&kFactory) : 0;
	}
	return 0;
}

#ifdef GRANIMATOR_TEST_COUNTERS
extern "C" bool granimator_get_test_counters(const _NT_algorithm* self, GranimatorTestCounters* out) {
	if (!self || !out) return false;
	const GranimatorAlgorithm* alg = static_cast<const GranimatorAlgorithm*>(self);
	*out = alg->counters;
	return true;
}

extern "C" void granimator_reset_test_counters(_NT_algorithm* self) {
	if (!self) return;
	GranimatorAlgorithm* alg = static_cast<GranimatorAlgorithm*>(self);
	uint32_t voiceCap = alg->counters.voiceCap;
	uint32_t reserve = alg->counters.transitionReserve;
	memset(&alg->counters, 0, sizeof(alg->counters));
	alg->counters.voiceCap = voiceCap;
	alg->counters.transitionReserve = reserve;
}

extern "C" void granimator_set_test_offer_stress(_NT_algorithm* self, const GranimatorTestOfferStress* cfg) {
	if (!self) return;
	GranimatorAlgorithm* alg = static_cast<GranimatorAlgorithm*>(self);
	if (!cfg) {
		memset(&alg->stress, 0, sizeof(alg->stress));
	} else {
		alg->stress = *cfg;
	}
	alg->stressBlockCounter = 0u;
}
#endif
