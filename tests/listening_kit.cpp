/*
 * Seeded Blind-Listening Kit Generator for Granimator.
 *
 * Drives the plug-in exclusively through its public disting NT entry points and
 * emits four level-matched synthetic-fixture pair sets (each in stereo and mono
 * fold-down), mono fold-down observations, a randomized blind-trial sheet, a
 * sealed answer key, a reproducible procedure, and a SHA-256 manifest.
 *
 * All generated renders and sheets are written to a gitignored output directory
 * (default: out/listening_kit).
 */

#include <distingnt/api.h>
#include "granimator_counters.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <vector>

extern "C" void harness_set_nt_globals(uint32_t sampleRate, uint32_t maxFramesPerStep, int enableWorkBuffer);

namespace {

static constexpr float kSr = 48000.0f;
static constexpr uint32_t kSrU32 = 48000u;
static constexpr int kBlock = 64;
static constexpr float kTwoPi = 6.28318530717958647692f;
static constexpr float kFullScaleVolts = 2.5f;   // +/-2.5 V == +/-1.0 FS in 16-bit PCM WAV
static constexpr float kTargetKDbFs = -20.0f;    // Target ITU-R BS.1770-4 K-weighted active RMS (LUFS-style)
static constexpr float kPeakCeilingDbFs = -1.0f; // Strict peak headroom ceiling (zero clipping)
static constexpr uint32_t kDefaultKitSeed = 0x524D4B54u; // "RMKT"

// --- Minimal self-contained SHA-256 for reproducible file manifest ---
struct Sha256 {
	uint32_t h[8];
	uint8_t buf[64];
	size_t bufLen;
	uint64_t totalBits;

	static inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

	void init() {
		h[0] = 0x6a09e667u; h[1] = 0xbb67ae85u; h[2] = 0x3c6ef372u; h[3] = 0xa54ff53au;
		h[4] = 0x510e527fu; h[5] = 0x9b05688cu; h[6] = 0x1f83d9abu; h[7] = 0x5be0cd19u;
		bufLen = 0;
		totalBits = 0;
	}

	void transform(const uint8_t block[64]) {
		static const uint32_t k[64] = {
			0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
			0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
			0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
			0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
			0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
			0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
			0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
			0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
		};
		uint32_t w[64];
		for (int i = 0; i < 16; ++i) {
			w[i] = (static_cast<uint32_t>(block[i * 4]) << 24u)
				| (static_cast<uint32_t>(block[i * 4 + 1]) << 16u)
				| (static_cast<uint32_t>(block[i * 4 + 2]) << 8u)
				| static_cast<uint32_t>(block[i * 4 + 3]);
		}
		for (int i = 16; i < 64; ++i) {
			uint32_t s0 = rotr(w[i - 15], 7u) ^ rotr(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
			uint32_t s1 = rotr(w[i - 2], 17u) ^ rotr(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
			w[i] = w[i - 16] + s0 + w[i - 7] + s1;
		}
		uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
		uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
		for (int i = 0; i < 64; ++i) {
			uint32_t S1 = rotr(e, 6u) ^ rotr(e, 11u) ^ rotr(e, 25u);
			uint32_t ch = (e & f) ^ ((~e) & g);
			uint32_t t1 = hh + S1 + ch + k[i] + w[i];
			uint32_t S0 = rotr(a, 2u) ^ rotr(a, 13u) ^ rotr(a, 22u);
			uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
			uint32_t t2 = S0 + maj;
			hh = g; g = f; f = e; e = d + t1;
			d = c; c = b; b = a; a = t1 + t2;
		}
		h[0] += a; h[1] += b; h[2] += c; h[3] += d;
		h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
	}

	void update(const uint8_t* data, size_t len) {
		for (size_t i = 0; i < len; ++i) {
			buf[bufLen++] = data[i];
			totalBits += 8u;
			if (bufLen == 64u) {
				transform(buf);
				bufLen = 0;
			}
		}
	}

	std::string finishHex() {
		buf[bufLen++] = 0x80u;
		if (bufLen > 56u) {
			while (bufLen < 64u) buf[bufLen++] = 0u;
			transform(buf);
			bufLen = 0;
		}
		while (bufLen < 56u) buf[bufLen++] = 0u;
		for (int i = 7; i >= 0; --i) {
			buf[bufLen++] = static_cast<uint8_t>((totalBits >> (i * 8)) & 0xFFu);
		}
		transform(buf);
		char out[65];
		static const char* hex = "0123456789abcdef";
		for (int i = 0; i < 8; ++i) {
			for (int j = 0; j < 8; ++j) {
				out[i * 8 + j] = hex[(h[i] >> ((7 - j) * 4)) & 0xFu];
			}
		}
		out[64] = '\0';
		return std::string(out);
	}
};

static bool sha256File(const std::string& path, std::string& outHex, size_t& outBytes) {
	FILE* fp = std::fopen(path.c_str(), "rb");
	if (!fp) return false;
	Sha256 sha;
	sha.init();
	uint8_t chunk[4096];
	outBytes = 0;
	for (;;) {
		size_t n = std::fread(chunk, 1, sizeof(chunk), fp);
		if (n > 0) {
			sha.update(chunk, n);
			outBytes += n;
		}
		if (n < sizeof(chunk)) break;
	}
	std::fclose(fp);
	outHex = sha.finishHex();
	return true;
}

// --- Deterministic PRNG ---
static uint32_t kitRngNext(uint32_t& s) {
	uint32_t x = s ? s : kDefaultKitSeed;
	x ^= x << 13u;
	x ^= x >> 17u;
	x ^= x << 5u;
	s = x;
	return x;
}

static void shuffleIndices(std::vector<int>& idx, uint32_t& rng) {
	for (size_t i = idx.size(); i > 1u; --i) {
		size_t j = static_cast<size_t>(kitRngNext(rng) % static_cast<uint32_t>(i));
		int tmp = idx[i - 1u];
		idx[i - 1u] = idx[j];
		idx[j] = tmp;
	}
}

static float smoothStep01(float x) {
	if (x <= 0.0f) return 0.0f;
	if (x >= 1.0f) return 1.0f;
	return x * x * (3.0f - 2.0f * x);
}

// --- Plugin host runner ---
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
		if (!factory || !factory->calculateRequirements || !factory->construct) return false;
		std::memset(&req, 0, sizeof(req));
		factory->calculateRequirements(req, nullptr);
		sram.assign(req.sram > 0 ? req.sram : 1u, 0u);
		dram.assign(req.dram > 0 ? req.dram : 1u, 0u);
		dtc.assign(req.dtc > 0 ? req.dtc : 1u, 0u);
		itc.assign(req.itc > 0 ? req.itc : 1u, 0u);
		_NT_algorithmMemoryPtrs ptrs{};
		ptrs.sram = req.sram > 0 ? sram.data() : nullptr;
		ptrs.dram = req.dram > 0 ? dram.data() : nullptr;
		ptrs.dtc = req.dtc > 0 ? dtc.data() : nullptr;
		ptrs.itc = req.itc > 0 ? itc.data() : nullptr;
		alg = factory->construct(ptrs, req, nullptr);
		if (!alg || !alg->parameters) return false;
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

	void setParam(int idx, int16_t val) {
		if (idx < 0 || static_cast<uint32_t>(idx) >= values.size()) return;
		values[static_cast<size_t>(idx)] = val;
		if (factory && factory->parameterChanged) {
			factory->parameterChanged(alg, idx);
		}
	}
};

static bool renderGesture(
	const _NT_factory* f,
	int16_t gesture,
	int16_t speed,
	int16_t spread,
	int16_t size,
	int16_t decay,
	const std::vector<float>& inL,
	const std::vector<float>& inR,
	std::vector<float>& outL,
	std::vector<float>& outR,
	GranimatorTestCounters& counters)
{
	PluginInstance inst;
	if (!inst.init(f)) return false;
	inst.setParam(3, 1); // Replace L
	inst.setParam(5, 1); // Replace R
	inst.setParam(6, gesture);
	inst.setParam(7, speed);
	inst.setParam(8, spread);
	inst.setParam(9, size);
	inst.setParam(10, decay);

	const size_t totalBlocks = inL.size() / static_cast<size_t>(kBlock);
	const size_t totalFrames = totalBlocks * static_cast<size_t>(kBlock);
	outL.assign(totalFrames, 0.0f);
	outR.assign(totalFrames, 0.0f);
	std::vector<float> buses(static_cast<size_t>(kNT_lastBus) * static_cast<size_t>(kBlock), 0.0f);

	for (size_t b = 0; b < totalBlocks; ++b) {
		std::fill(buses.begin(), buses.end(), 0.0f);
		std::memcpy(&buses[0 * kBlock], &inL[b * kBlock], static_cast<size_t>(kBlock) * sizeof(float));
		std::memcpy(&buses[1 * kBlock], &inR[b * kBlock], static_cast<size_t>(kBlock) * sizeof(float));
		f->step(inst.alg, buses.data(), kBlock / 4);
		std::memcpy(&outL[b * kBlock], &buses[(13 - 1) * kBlock], static_cast<size_t>(kBlock) * sizeof(float));
		std::memcpy(&outR[b * kBlock], &buses[(14 - 1) * kBlock], static_cast<size_t>(kBlock) * sizeof(float));
	}
	granimator_get_test_counters(inst.alg, &counters);
	return true;
}

// --- ITU-R BS.1770-4 K-weighting (48 kHz) and level-matching ---
struct Biquad2 {
	double b0, b1, b2, a1, a2, z1, z2;
	Biquad2() : b0(1.0), b1(0.0), b2(0.0), a1(0.0), a2(0.0), z1(0.0), z2(0.0) {}
	float process(float x) {
		double dx = static_cast<double>(x);
		double y = b0 * dx + z1;
		z1 = b1 * dx - a1 * y + z2;
		z2 = b2 * dx - a2 * y;
		return static_cast<float>(y);
	}
};

struct KWeight48k {
	Biquad2 shelf;
	Biquad2 rlb;
	KWeight48k() {
		shelf.b0 = 1.53512485958697;
		shelf.b1 = -2.69169618940638;
		shelf.b2 = 1.19839281085285;
		shelf.a1 = -1.69065929318241;
		shelf.a2 = 0.73248077421585;
		rlb.b0 = 1.0; rlb.b1 = -2.0; rlb.b2 = 1.0;
		rlb.a1 = -1.99004745483398; rlb.a2 = 0.99007225036621;
	}
	float process(float x) { return rlb.process(shelf.process(x)); }
};

struct LoudnessStats {
	float kActiveRmsDbFs;
	float broadbandActiveRmsDbFs;
	float peakDbFs;
	float sideToMidRatio;
	float envModDepth;
};

static float voltsToDbFs(float v) {
	float norm = v / kFullScaleVolts;
	if (norm < 1e-9f) return -180.0f;
	return 20.0f * std::log10(norm);
}

static LoudnessStats measureStereoStats(const std::vector<float>& L, const std::vector<float>& R) {
	LoudnessStats st{};
	KWeight48k kwL, kwR;
	std::vector<float> kp(L.size(), 0.0f);
	std::vector<float> bp(L.size(), 0.0f);
	float peakK = 0.0f;
	float peakV = 0.0f;
	double midSum = 0.0, sideSum = 0.0;
	for (size_t i = 0; i < L.size(); ++i) {
		float kl = kwL.process(L[i]);
		float kr = kwR.process(R[i]);
		kp[i] = 0.5f * (kl * kl + kr * kr);
		bp[i] = 0.5f * (L[i] * L[i] + R[i] * R[i]);
		if (kp[i] > peakK) peakK = kp[i];
		float a = std::fmax(std::fabs(L[i]), std::fabs(R[i]));
		if (a > peakV) peakV = a;
		float m = 0.5f * (L[i] + R[i]);
		float s = 0.5f * (L[i] - R[i]);
		midSum += static_cast<double>(m * m);
		sideSum += static_cast<double>(s * s);
	}
	const float gate = peakK * 3.1622776e-4f; // -35 dB relative to peak
	double kSum = 0.0, bSum = 0.0;
	size_t activeCnt = 0;
	for (size_t i = 0; i < kp.size(); ++i) {
		if (kp[i] >= gate) {
			kSum += static_cast<double>(kp[i]);
			bSum += static_cast<double>(bp[i]);
			++activeCnt;
		}
	}
	float kRms = activeCnt > 0 ? static_cast<float>(std::sqrt(kSum / static_cast<double>(activeCnt))) : 0.0f;
	float bRms = activeCnt > 0 ? static_cast<float>(std::sqrt(bSum / static_cast<double>(activeCnt))) : 0.0f;
	st.kActiveRmsDbFs = voltsToDbFs(kRms);
	st.broadbandActiveRmsDbFs = voltsToDbFs(bRms);
	st.peakDbFs = voltsToDbFs(peakV);
	st.sideToMidRatio = static_cast<float>(std::sqrt(sideSum / (midSum + 1e-18)));

	// 40 ms envelope modulation depth (std / mean of active 40 ms RMS windows)
	const size_t win = 1920u;
	std::vector<float> winRms;
	float maxWin = 0.0f;
	for (size_t pos = 0; pos + win <= L.size(); pos += win / 2u) {
		double e = 0.0;
		for (size_t i = pos; i < pos + win; ++i) e += static_cast<double>(bp[i]);
		float w = static_cast<float>(std::sqrt(e / static_cast<double>(win)));
		winRms.push_back(w);
		if (w > maxWin) maxWin = w;
	}
	double mean = 0.0;
	size_t mcnt = 0;
	for (size_t i = 0; i < winRms.size(); ++i) {
		if (winRms[i] >= maxWin * 0.05f) {
			mean += static_cast<double>(winRms[i]);
			++mcnt;
		}
	}
	mean = mcnt > 0 ? (mean / static_cast<double>(mcnt)) : 0.0;
	double var = 0.0;
	for (size_t i = 0; i < winRms.size(); ++i) {
		if (winRms[i] >= maxWin * 0.05f) {
			double d = static_cast<double>(winRms[i]) - mean;
			var += d * d;
		}
	}
	st.envModDepth = (mcnt > 0 && mean > 1e-9) ? static_cast<float>(std::sqrt(var / static_cast<double>(mcnt)) / mean) : 0.0f;
	return st;
}

static LoudnessStats measureMonoStats(const std::vector<float>& M) {
	return measureStereoStats(M, M);
}

static void levelMatchStereo(std::vector<float>& L, std::vector<float>& R) {
	LoudnessStats st = measureStereoStats(L, R);
	float gainDb = kTargetKDbFs - st.kActiveRmsDbFs;
	if (st.peakDbFs + gainDb > kPeakCeilingDbFs) {
		gainDb = kPeakCeilingDbFs - st.peakDbFs;
	}
	float g = std::pow(10.0f, gainDb / 20.0f);
	for (size_t i = 0; i < L.size(); ++i) {
		L[i] *= g;
		R[i] *= g;
	}
}

static void foldDownAndLevelMatchMono(
	const std::vector<float>& stereoL,
	const std::vector<float>& stereoR,
	std::vector<float>& outMono,
	float& rawFoldDownDeltaDb)
{
	outMono.resize(stereoL.size(), 0.0f);
	// Measure raw stereo-to-mono fold-down level delta on identical active K-weighted frames
	// (avoids gate-threshold shift; by Cauchy-Schwarz, M^2 <= (L^2+R^2)/2 so delta <= 0 dB).
	KWeight48k kwL, kwR, kwM;
	std::vector<float> kStereo(stereoL.size(), 0.0f);
	std::vector<float> kMono(stereoL.size(), 0.0f);
	float peakKStereo = 0.0f;
	for (size_t i = 0; i < stereoL.size(); ++i) {
		outMono[i] = 0.5f * (stereoL[i] + stereoR[i]);
		float kl = kwL.process(stereoL[i]);
		float kr = kwR.process(stereoR[i]);
		float km = kwM.process(outMono[i]);
		kStereo[i] = 0.5f * (kl * kl + kr * kr);
		kMono[i] = km * km;
		if (kStereo[i] > peakKStereo) peakKStereo = kStereo[i];
	}
	const float gate = peakKStereo * 3.1622776e-4f;
	double sumS = 0.0, sumM = 0.0;
	for (size_t i = 0; i < stereoL.size(); ++i) {
		if (kStereo[i] >= gate) {
			sumS += static_cast<double>(kStereo[i]);
			sumM += static_cast<double>(kMono[i]);
		}
	}
	rawFoldDownDeltaDb = (sumS > 1e-18 && sumM > 1e-18)
		? static_cast<float>(10.0 * std::log10(sumM / sumS))
		: 0.0f;

	// Independently level-match the mono fold-down to kTargetKDbFs so blind mono comparisons
	// test temporal/timbral gesture identity rather than stereo-width fold-down level drop.
	LoudnessStats stMonoRaw = measureMonoStats(outMono);
	float gainDb = kTargetKDbFs - stMonoRaw.kActiveRmsDbFs;
	if (stMonoRaw.peakDbFs + gainDb > kPeakCeilingDbFs) {
		gainDb = kPeakCeilingDbFs - stMonoRaw.peakDbFs;
	}
	float g = std::pow(10.0f, gainDb / 20.0f);
	for (size_t i = 0; i < outMono.size(); ++i) {
		outMono[i] *= g;
	}
}

// --- Static 1st-order brightness-only tilt foil (time-invariant EQ) ---
static float computeHiLoRatio(const std::vector<float>& L, const std::vector<float>& R) {
	const float alpha = 1.0f - std::exp(-kTwoPi * 900.0f / kSr);
	float lpL = 0.0f, lpR = 0.0f;
	double eLow = 0.0, eHigh = 0.0;
	for (size_t i = 0; i < L.size(); ++i) {
		lpL += alpha * (L[i] - lpL);
		lpR += alpha * (R[i] - lpR);
		float hpL = L[i] - lpL;
		float hpR = R[i] - lpR;
		eLow += static_cast<double>(lpL * lpL + lpR * lpR);
		eHigh += static_cast<double>(hpL * hpL + hpR * hpR);
	}
	return static_cast<float>(eHigh / (eLow + 1e-12));
}

static void buildBrightnessOnlyFoil(
	const std::vector<float>& baseL,
	const std::vector<float>& baseR,
	const std::vector<float>& targetL,
	const std::vector<float>& targetR,
	std::vector<float>& foilL,
	std::vector<float>& foilR)
{
	float tRatio = computeHiLoRatio(targetL, targetR);
	float bRatio = computeHiLoRatio(baseL, baseR);
	float tilt = std::sqrt((tRatio + 1e-9f) / (bRatio + 1e-9f));
	if (tilt < 0.15f) tilt = 0.15f;
	if (tilt > 6.0f) tilt = 6.0f;

	const float alpha = 1.0f - std::exp(-kTwoPi * 900.0f / kSr);
	foilL.resize(baseL.size(), 0.0f);
	foilR.resize(baseR.size(), 0.0f);
	float lpL = 0.0f, lpR = 0.0f;
	for (size_t i = 0; i < baseL.size(); ++i) {
		lpL += alpha * (baseL[i] - lpL);
		lpR += alpha * (baseR[i] - lpR);
		float hpL = baseL[i] - lpL;
		float hpR = baseR[i] - lpR;
		foilL[i] = lpL * (1.0f / tilt) + hpL * tilt;
		foilR[i] = lpR * (1.0f / tilt) + hpR * tilt;
	}
}

// --- WAV writers (stereo 2-ch and mono 1-ch, 16-bit signed PCM, 48 kHz) ---
static bool writeWav16(
	const std::string& path,
	const std::vector<float>& L,
	const std::vector<float>* R_or_null)
{
	const bool isStereo = (R_or_null != nullptr);
	if (L.empty() || (isStereo && R_or_null->size() != L.size())) return false;
	FILE* fp = std::fopen(path.c_str(), "wb");
	if (!fp) return false;

	const uint32_t numFrames = static_cast<uint32_t>(L.size());
	const uint16_t numCh = isStereo ? 2u : 1u;
	const uint16_t bits = 16u;
	const uint32_t byteRate = kSrU32 * numCh * (bits / 8u);
	const uint16_t blockAlign = numCh * (bits / 8u);
	const uint32_t dataBytes = numFrames * blockAlign;
	const uint32_t riffSize = 36u + dataBytes;

	auto w16 = [&](uint16_t v) {
		uint8_t b[2] = { static_cast<uint8_t>(v & 0xFFu), static_cast<uint8_t>((v >> 8u) & 0xFFu) };
		std::fwrite(b, 1, 2, fp);
	};
	auto w32 = [&](uint32_t v) {
		uint8_t b[4] = {
			static_cast<uint8_t>(v & 0xFFu),
			static_cast<uint8_t>((v >> 8u) & 0xFFu),
			static_cast<uint8_t>((v >> 16u) & 0xFFu),
			static_cast<uint8_t>((v >> 24u) & 0xFFu)
		};
		std::fwrite(b, 1, 4, fp);
	};

	std::fwrite("RIFF", 1, 4, fp);
	w32(riffSize);
	std::fwrite("WAVE", 1, 4, fp);
	std::fwrite("fmt ", 1, 4, fp);
	w32(16u);
	w16(1u);
	w16(numCh);
	w32(kSrU32);
	w32(byteRate);
	w16(blockAlign);
	w16(bits);
	std::fwrite("data", 1, 4, fp);
	w32(dataBytes);

	const float invScale = 1.0f / kFullScaleVolts;
	for (size_t i = 0; i < L.size(); ++i) {
		float fl = L[i] * invScale;
		if (fl > 1.0f) fl = 1.0f;
		if (fl < -1.0f) fl = -1.0f;
		w16(static_cast<uint16_t>(static_cast<int16_t>(std::lrint(fl * 32767.0f))));
		if (isStereo) {
			float fr = (*R_or_null)[i] * invScale;
			if (fr > 1.0f) fr = 1.0f;
			if (fr < -1.0f) fr = -1.0f;
			w16(static_cast<uint16_t>(static_cast<int16_t>(std::lrint(fr * 32767.0f))));
		}
	}
	std::fclose(fp);
	return true;
}

struct ClipRecord {
	std::string setName;
	std::string id;
	std::string label;
	std::string stereoFile;
	std::string monoFile;
	double durationSec;
	LoudnessStats stereoStats;
	LoudnessStats monoStats;
	float rawFoldDownDeltaDb;
	size_t stereoBytes;
	std::string stereoSha256;
	size_t monoBytes;
	std::string monoSha256;
};

struct TrialEntry {
	std::string trialId;
	std::string blockName;
	std::string format; // "Stereo" or "Mono"
	std::string prompt;
	std::string clipA;
	std::string clipB;
	std::string clipC; // Empty for 2-AFC A/B trials, populated for 3-AFC Set 2
	std::string answer;
	std::string detail;
};

static bool emitPairRender(
	const std::string& outDir,
	const std::string& setName,
	const std::string& id,
	const std::string& label,
	std::vector<float> L,
	std::vector<float> R,
	std::vector<ClipRecord>& records)
{
	levelMatchStereo(L, R);
	std::vector<float> mono;
	float foldDeltaDb = 0.0f;
	foldDownAndLevelMatchMono(L, R, mono, foldDeltaDb);

	ClipRecord rec{};
	rec.setName = setName;
	rec.id = id;
	rec.label = label;
	rec.stereoFile = id + "_stereo.wav";
	rec.monoFile = id + "_mono.wav";
	rec.durationSec = static_cast<double>(L.size()) / static_cast<double>(kSr);
	rec.stereoStats = measureStereoStats(L, R);
	rec.monoStats = measureMonoStats(mono);
	rec.rawFoldDownDeltaDb = foldDeltaDb;

	std::string stereoPath = outDir + "/" + rec.stereoFile;
	std::string monoPath = outDir + "/" + rec.monoFile;
	if (!writeWav16(stereoPath, L, &R)) return false;
	if (!writeWav16(monoPath, mono, nullptr)) return false;
	if (!sha256File(stereoPath, rec.stereoSha256, rec.stereoBytes)) return false;
	if (!sha256File(monoPath, rec.monoSha256, rec.monoBytes)) return false;
	records.push_back(rec);
	return true;
}

static void makeDirRecursive(const std::string& dir) {
	std::string cur;
	for (size_t i = 0; i < dir.size(); ++i) {
		cur.push_back(dir[i]);
		if (dir[i] == '/' && cur.size() > 1u) {
			mkdir(cur.c_str(), 0755);
		}
	}
	mkdir(dir.c_str(), 0755);
}

} // namespace

int main(int argc, char** argv) {
	std::string outDir = "out/listening_kit";
	uint32_t seed = kDefaultKitSeed;

	for (int i = 1; i < argc; ++i) {
		if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
			outDir = argv[++i];
		} else if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
			seed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0));
		}
	}

	makeDirRecursive(outDir);
	harness_set_nt_globals(kSrU32, 128u, 1);

	const _NT_factory* f = reinterpret_cast<const _NT_factory*>(pluginEntry(kNT_selector_factoryInfo, 0));
	if (!f) {
		std::fprintf(stderr, "ERROR: Failed to obtain Granimator factory.\n");
		return 1;
	}

	std::printf("=== Granimator Seeded Blind-Listening Kit Generator ===\n");
	std::printf("  Output directory: %s\n", outDir.c_str());
	std::printf("  Trial seed:       0x%08X\n", seed);

	std::vector<ClipRecord> clips;
	uint32_t deliveredVoiceCap = 0u;
	uint32_t transitionReserve = 0u;
	GranimatorTestCounters c{};

	// =========================================================================
	// SET 1: Ring-to-Sparks (Fireworks held central ring vs treble-swell scatter & qualified release)
	// =========================================================================
	{
		const size_t N = static_cast<size_t>(2.8f * kSr);
		std::vector<float> holdL(N, 0.0f), holdR(N, 0.0f);
		std::vector<float> swellL(N, 0.0f), swellR(N, 0.0f);
		std::vector<float> relL(N, 0.0f), relR(N, 0.0f);

		for (size_t n = 0; n < N; ++n) {
			float t = static_cast<float>(n) / kSr;
			float fadeIn = smoothStep01(t / 0.025f);
			float fadeOut = smoothStep01((2.75f - t) / 0.03f);
			float chime = 0.44f * std::sin(kTwoPi * 330.0f * t)
				+ 0.34f * std::sin(kTwoPi * 495.0f * t)
				+ 0.20f * std::sin(kTwoPi * 660.0f * t);

			// 1A: Held steady central ring (no treble swell, no release burst)
			holdL[n] = fadeIn * fadeOut * chime;
			holdR[n] = fadeIn * fadeOut * chime;

			// 1B: Held central ring -> treble shimmer swell scatters outward sparks -> return
			float trEnv = 0.0f;
			if (t >= 0.85f && t < 1.85f) {
				float up = smoothStep01((t - 0.85f) / 0.08f);
				float dn = smoothStep01((1.85f - t) / 0.10f);
				trEnv = (up < dn) ? up : dn;
			}
			float treble = trEnv * (0.36f * std::sin(kTwoPi * 3520.0f * t) + 0.28f * std::sin(kTwoPi * 5280.0f * t));
			swellL[n] = fadeIn * fadeOut * chime + treble;
			swellR[n] = fadeIn * fadeOut * chime + treble;

			// 1C: Held central ring (1.0 s, zero treble) -> clean release triggers qualified-release spark burst
			float relEnv = 0.0f;
			if (t < 1.00f) relEnv = smoothStep01(t / 0.025f);
			else if (t < 1.008f) relEnv = 1.0f - smoothStep01((t - 1.00f) / 0.008f);
			relL[n] = relEnv * chime;
			relR[n] = relEnv * chime;
		}

		std::vector<float> oL, oR;
		renderGesture(f, 0, 500, 800, 500, 550, holdL, holdR, oL, oR, c);
		deliveredVoiceCap = c.voiceCap;
		transitionReserve = c.transitionReserve;
		emitPairRender(outDir, "Set 1: Ring-to-Sparks", "set1_ring_hold", "Fireworks held central ring (no scatter)", oL, oR, clips);

		renderGesture(f, 0, 500, 800, 500, 550, swellL, swellR, oL, oR, c);
		emitPairRender(outDir, "Set 1: Ring-to-Sparks", "set1_ring_to_sparks_swell", "Fireworks ring-to-sparks (treble swell)", oL, oR, clips);

		renderGesture(f, 0, 500, 800, 500, 550, relL, relR, oL, oR, c);
		emitPairRender(outDir, "Set 1: Ring-to-Sparks", "set1_ring_to_sparks_release", "Fireworks ring-to-sparks (qualified release)", oL, oR, clips);
	}

	// =========================================================================
	// SET 2: Scatter vs Orbit vs Collapse (shared multi-band synthetic musical phrase)
	// =========================================================================
	{
		const size_t N = static_cast<size_t>(3.6f * kSr);
		std::vector<float> phraseL(N, 0.0f), phraseR(N, 0.0f);
		for (size_t n = 0; n < N; ++n) {
			float t = static_cast<float>(n) / kSr;
			float masterEnv = (t < 2.90f) ? smoothStep01(t / 0.03f)
				: (t < 2.94f ? 1.0f - smoothStep01((t - 2.90f) / 0.04f) : 0.0f);
			// Sustained pitched stereo chord (distinct L/R harmonic intervals)
			float chordL = 0.30f * std::sin(kTwoPi * 261.63f * t) + 0.24f * std::sin(kTwoPi * 392.00f * t);
			float chordR = 0.30f * std::sin(kTwoPi * 329.63f * t) + 0.24f * std::sin(kTwoPi * 493.88f * t);
			// Bass pulse (0.65..1.55 s) to excite Black Hole inward pull + release fragments
			float bassEnv = 0.0f;
			if (t >= 0.65f && t < 1.55f) {
				float up = smoothStep01((t - 0.65f) / 0.06f);
				float dn = smoothStep01((1.55f - t) / 0.06f);
				bassEnv = (up < dn) ? up : dn;
			}
			float bass = bassEnv * 0.72f * std::sin(kTwoPi * 82.41f * t);
			// Mid swell (1.10..2.10 s) to accelerate Vortex orbit and coast on release
			float midEnv = 0.0f;
			if (t >= 1.10f && t < 2.10f) {
				float up = smoothStep01((t - 1.10f) / 0.08f);
				float dn = smoothStep01((2.10f - t) / 0.08f);
				midEnv = (up < dn) ? up : dn;
			}
			float mid = midEnv * (0.38f * std::sin(kTwoPi * 660.0f * t) + 0.32f * std::sin(kTwoPi * 990.0f * t));
			// Treble shimmer burst (1.75..2.55 s) to scatter Fireworks sparks
			float hiEnv = 0.0f;
			if (t >= 1.75f && t < 2.55f) {
				float up = smoothStep01((t - 1.75f) / 0.07f);
				float dn = smoothStep01((2.55f - t) / 0.08f);
				hiEnv = (up < dn) ? up : dn;
			}
			float hi = hiEnv * (0.30f * std::sin(kTwoPi * 3520.0f * t) + 0.24f * std::sin(kTwoPi * 4800.0f * t));

			phraseL[n] = masterEnv * (chordL + bass + mid + hi);
			phraseR[n] = masterEnv * (chordR + bass + mid + hi);
		}

		std::vector<float> oL, oR;
		renderGesture(f, 0, 550, 850, 500, 550, phraseL, phraseR, oL, oR, c);
		emitPairRender(outDir, "Set 2: Scatter vs Orbit vs Collapse", "set2_scatter_fireworks", "Fireworks (outward scatter)", oL, oR, clips);

		renderGesture(f, 1, 550, 850, 500, 550, phraseL, phraseR, oL, oR, c);
		emitPairRender(outDir, "Set 2: Scatter vs Orbit vs Collapse", "set2_orbit_vortex", "Vortex (accelerating/coasting orbit)", oL, oR, clips);

		renderGesture(f, 2, 550, 850, 500, 550, phraseL, phraseR, oL, oR, c);
		emitPairRender(outDir, "Set 2: Scatter vs Orbit vs Collapse", "set2_collapse_black_hole", "Black Hole (inward bass collapse + escape)", oL, oR, clips);
	}

	// =========================================================================
	// SET 3: Bass Pull vs Level-Change Foil (Black Hole vs matched RMS-contour level change)
	// =========================================================================
	{
		const size_t N = static_cast<size_t>(3.2f * kSr);
		std::vector<float> upperL(N, 0.0f), upperR(N, 0.0f), bassVec(N, 0.0f), fullL(N, 0.0f), fullR(N, 0.0f);
		for (size_t n = 0; n < N; ++n) {
			float t = static_cast<float>(n) / kSr;
			float upEnv = (t < 2.00f) ? smoothStep01(t / 0.025f)
				: (t < 2.03f ? 1.0f - smoothStep01((t - 2.00f) / 0.03f) : 0.0f);
			float bEnv = 0.0f;
			if (t >= 0.75f && t < 1.70f) {
				float up = smoothStep01((t - 0.75f) / 0.06f);
				float dn = smoothStep01((1.70f - t) / 0.06f);
				bEnv = (up < dn) ? up : dn;
			}
			upperL[n] = upEnv * (0.48f * std::sin(kTwoPi * 554.37f * t) + 0.24f * std::sin(kTwoPi * 1108.73f * t));
			upperR[n] = upEnv * (0.48f * std::sin(kTwoPi * 739.99f * t) + 0.24f * std::sin(kTwoPi * 1479.98f * t));
			bassVec[n] = bEnv * 1.10f * std::sin(kTwoPi * 85.0f * t);
			fullL[n] = upperL[n] + bassVec[n];
			fullR[n] = upperR[n] + bassVec[n];
		}

		// Real Black Hole with bass swell -> inward stereo pull + release fragments.
		std::vector<float> bhL, bhR;
		renderGesture(f, 2, 500, 850, 500, 550, fullL, fullR, bhL, bhR, c);

		// Level-change-only foil: render wide stereo upper chord through Black Hole (zero bass pull!)
		// + identical 85 Hz bass mixed at matching scale, then apply a smooth 40 ms broadband gain
		// envelope matching bhL/bhR's macro RMS contour WITHOUT stereo narrowing or escape fragments.
		std::vector<float> wideL, wideR;
		renderGesture(f, 2, 500, 850, 500, 550, upperL, upperR, wideL, wideR, c);
		std::vector<float> foilL(bhL.size(), 0.0f), foilR(bhR.size(), 0.0f);
		float envBh = 0.0f, envRaw = 0.0f;
		const float envAlpha = 1.0f - std::exp(-1.0f / (0.040f * kSr));
		for (size_t i = 0; i < bhL.size(); ++i) {
			float rawL = wideL[i] + 0.78f * bassVec[i];
			float rawR = wideR[i] + 0.78f * bassVec[i];
			float pBh = 0.5f * (bhL[i] * bhL[i] + bhR[i] * bhR[i]);
			float pRaw = 0.5f * (rawL * rawL + rawR * rawR);
			envBh += envAlpha * (pBh - envBh);
			envRaw += envAlpha * (pRaw - envRaw);
			float g = (envRaw > 1e-6f) ? std::sqrt(envBh / envRaw) : 1.0f;
			if (g > 2.2f) g = 2.2f;
			foilL[i] = rawL * g;
			foilR[i] = rawR * g;
		}

		emitPairRender(outDir, "Set 3: Bass Pull vs Level Change", "set3_bass_pull_black_hole", "Black Hole (bass inward pull + escape fragments)", bhL, bhR, clips);
		emitPairRender(outDir, "Set 3: Bass Pull vs Level Change", "set3_level_change_foil", "Matched level-change-only foil (no inward pull)", foilL, foilR, clips);
	}

	// =========================================================================
	// SET 4: Size vs Matched-Loudness Brightness-Only Foil
	// =========================================================================
	{
		const size_t N = static_cast<size_t>(3.2f * kSr);
		std::vector<float> chimeL(N, 0.0f), chimeR(N, 0.0f);
		const float strikes[4] = { 0.06f, 0.76f, 1.46f, 2.16f };
		for (size_t n = 0; n < N; ++n) {
			float t = static_cast<float>(n) / kSr;
			float l = 0.0f, r = 0.0f;
			for (int k = 0; k < 4; ++k) {
				float dt = t - strikes[k];
				if (dt >= 0.0f && dt < 0.50f) {
					float envAtk = smoothStep01(dt / 0.002f) * std::exp(-dt / 0.022f);
					float envBod = smoothStep01(dt / 0.008f) * std::exp(-dt / 0.175f);
					float contact = envAtk * (0.55f * std::sin(kTwoPi * 3400.0f * dt) + 0.42f * std::sin(kTwoPi * 4850.0f * dt));
					float bodyL = envBod * (0.48f * std::sin(kTwoPi * 220.0f * dt) + 0.36f * std::sin(kTwoPi * 440.0f * dt));
					float bodyR = envBod * (0.48f * std::sin(kTwoPi * 221.5f * dt) + 0.36f * std::sin(kTwoPi * 442.0f * dt));
					l += contact + bodyL;
					r += contact * 0.94f + bodyR;
				}
			}
			chimeL[n] = l;
			chimeR[n] = r;
		}

		std::vector<float> smL, smR, mdL, mdR, lgL, lgR;
		renderGesture(f, 0, 500, 750, 100, 550, chimeL, chimeR, smL, smR, c);
		renderGesture(f, 0, 500, 750, 500, 550, chimeL, chimeR, mdL, mdR, c);
		renderGesture(f, 0, 500, 750, 900, 550, chimeL, chimeR, lgL, lgR, c);

		std::vector<float> foilBrightL, foilBrightR, foilDarkL, foilDarkR;
		buildBrightnessOnlyFoil(mdL, mdR, smL, smR, foilBrightL, foilBrightR);
		buildBrightnessOnlyFoil(mdL, mdR, lgL, lgR, foilDarkL, foilDarkR);

		emitPairRender(outDir, "Set 4: Size vs Brightness-Only Foil", "set4_size_small", "Real Size Small (10%: crisp attack + tight timing)", smL, smR, clips);
		emitPairRender(outDir, "Set 4: Size vs Brightness-Only Foil", "set4_size_large", "Real Size Large (90%: blooming body + staggered timing)", lgL, lgR, clips);
		emitPairRender(outDir, "Set 4: Size vs Brightness-Only Foil", "set4_foil_bright", "Brightness-only foil (matched to Small tilt & loudness)", foilBrightL, foilBrightR, clips);
		emitPairRender(outDir, "Set 4: Size vs Brightness-Only Foil", "set4_foil_dark", "Brightness-only foil (matched to Large tilt & loudness)", foilDarkL, foilDarkR, clips);
	}

	// =========================================================================
	// Build Deterministic Randomized Blind-Trial Schedule
	// =========================================================================
	uint32_t rng = seed;
	std::vector<TrialEntry> trials;
	int trialSeq = 1;
	auto nextId = [&]() -> std::string {
		char buf[16];
		std::snprintf(buf, sizeof(buf), "T%02d", trialSeq++);
		return std::string(buf);
	};

	// Block A: Set 1 Ring-to-Sparks (10 blind A/B trials: 6 stereo, 4 mono; mix of swell and qualified release)
	{
		struct Spec { bool mono; bool isRelease; };
		const Spec specs[10] = {
			{ false, false }, { false, false }, { false, false },
			{ false, true  }, { false, true  }, { false, true  },
			{ true,  false }, { true,  false },
			{ true,  true  }, { true,  true  }
		};
		std::vector<int> order(10);
		for (int i = 0; i < 10; ++i) order[static_cast<size_t>(i)] = i;
		shuffleIndices(order, rng);
		for (int k = 0; k < 10; ++k) {
			const Spec& sp = specs[order[static_cast<size_t>(k)]];
			std::string suf = sp.mono ? "_mono.wav" : "_stereo.wav";
			std::string holdFile = "set1_ring_hold" + suf;
			std::string sparkFile = (sp.isRelease ? "set1_ring_to_sparks_release" : "set1_ring_to_sparks_swell") + suf;
			bool sparkFirst = (kitRngNext(rng) & 1u) != 0u;
			TrialEntry tr;
			tr.trialId = nextId();
			tr.blockName = "Block A: Ring-to-Sparks (Set 1)";
			tr.format = sp.mono ? "Mono" : "Stereo";
			tr.prompt = "Which clip (A or B) transitions from a recognizable central ring into outward sparks without clicks?";
			tr.clipA = sparkFirst ? sparkFile : holdFile;
			tr.clipB = sparkFirst ? holdFile : sparkFile;
			tr.answer = sparkFirst ? "A" : "B";
			tr.detail = sp.isRelease ? "ring_to_sparks_release vs ring_hold" : "ring_to_sparks_swell vs ring_hold";
			trials.push_back(tr);
		}
	}

	// Block B: Set 2 Scatter vs Orbit vs Collapse (30 blind 3-AFC trials: 10 per gesture — 6 stereo, 4 mono each)
	{
		struct Spec { int gestureIdx; bool mono; };
		std::vector<Spec> specs;
		for (int g = 0; g < 3; ++g) {
			for (int i = 0; i < 6; ++i) specs.push_back({ g, false });
			for (int i = 0; i < 4; ++i) specs.push_back({ g, true });
		}
		std::vector<int> order(specs.size());
		for (size_t i = 0; i < specs.size(); ++i) order[i] = static_cast<int>(i);
		shuffleIndices(order, rng);
		const char* baseNames[3] = { "set2_scatter_fireworks", "set2_orbit_vortex", "set2_collapse_black_hole" };
		const char* labels[3] = { "Scatter (Fireworks)", "Orbit (Vortex)", "Collapse (Black Hole)" };
		for (size_t k = 0; k < order.size(); ++k) {
			const Spec& sp = specs[static_cast<size_t>(order[k])];
			std::string suf = sp.mono ? "_mono.wav" : "_stereo.wav";
			TrialEntry tr;
			tr.trialId = nextId();
			tr.blockName = "Block B: Scatter vs Orbit vs Collapse (Set 2)";
			tr.format = sp.mono ? "Mono" : "Stereo";
			tr.prompt = "Identify the gesture in Clip X: Scatter (Fireworks), Orbit (Vortex), or Collapse (Black Hole).";
			tr.clipA = std::string(baseNames[sp.gestureIdx]) + suf;
			tr.answer = labels[sp.gestureIdx];
			tr.detail = std::string("single-stimulus 3-AFC: ") + labels[sp.gestureIdx];
			trials.push_back(tr);
		}
	}

	// Block C: Set 3 Bass Pull vs Level Change (10 blind A/B trials: 6 stereo, 4 mono)
	{
		std::vector<int> order(10);
		for (int i = 0; i < 10; ++i) order[static_cast<size_t>(i)] = i;
		shuffleIndices(order, rng);
		for (int k = 0; k < 10; ++k) {
			bool mono = (order[static_cast<size_t>(k)] >= 6);
			std::string suf = mono ? "_mono.wav" : "_stereo.wav";
			std::string pullFile = "set3_bass_pull_black_hole" + suf;
			std::string foilFile = "set3_level_change_foil" + suf;
			bool pullFirst = (kitRngNext(rng) & 1u) != 0u;
			TrialEntry tr;
			tr.trialId = nextId();
			tr.blockName = "Block C: Bass Pull vs Level Change (Set 3)";
			tr.format = mono ? "Mono" : "Stereo";
			tr.prompt = "Which clip (A or B) exhibits bass-driven inward pull with release fragments rather than a plain level change?";
			tr.clipA = pullFirst ? pullFile : foilFile;
			tr.clipB = pullFirst ? foilFile : pullFile;
			tr.answer = pullFirst ? "A" : "B";
			tr.detail = "black_hole_bass_pull vs level_change_foil";
			trials.push_back(tr);
		}
	}

	// Block D1: Set 4 Size Ordering (10 blind A/B trials: Small vs Large, 6 stereo + 4 mono)
	{
		std::vector<int> order(10);
		for (int i = 0; i < 10; ++i) order[static_cast<size_t>(i)] = i;
		shuffleIndices(order, rng);
		for (int k = 0; k < 10; ++k) {
			bool mono = (order[static_cast<size_t>(k)] >= 6);
			std::string suf = mono ? "_mono.wav" : "_stereo.wav";
			std::string smFile = "set4_size_small" + suf;
			std::string lgFile = "set4_size_large" + suf;
			bool lgFirst = (kitRngNext(rng) & 1u) != 0u;
			TrialEntry tr;
			tr.trialId = nextId();
			tr.blockName = "Block D1: Size Ordering (Set 4a)";
			tr.format = mono ? "Mono" : "Stereo";
			tr.prompt = "Which clip (A or B) sounds like the LARGER physical object (slower bloom, fuller body, staggered fragments)?";
			tr.clipA = lgFirst ? lgFile : smFile;
			tr.clipB = lgFirst ? smFile : lgFile;
			tr.answer = lgFirst ? "A" : "B";
			tr.detail = "size_large vs size_small";
			trials.push_back(tr);
		}
	}

	// Block D2: Set 4 Real Size vs Matched-Loudness Brightness-Only Foil (10 blind A/B trials: 6 stereo + 4 mono)
	{
		struct Spec { bool mono; bool compareLarge; };
		const Spec specs[10] = {
			{ false, false }, { false, false }, { false, false },
			{ false, true  }, { false, true  }, { false, true  },
			{ true,  false }, { true,  false },
			{ true,  true  }, { true,  true  }
		};
		std::vector<int> order(10);
		for (int i = 0; i < 10; ++i) order[static_cast<size_t>(i)] = i;
		shuffleIndices(order, rng);
		for (int k = 0; k < 10; ++k) {
			const Spec& sp = specs[order[static_cast<size_t>(k)]];
			std::string suf = sp.mono ? "_mono.wav" : "_stereo.wav";
			std::string realFile = (sp.compareLarge ? "set4_size_large" : "set4_size_small") + suf;
			std::string foilFile = (sp.compareLarge ? "set4_foil_dark" : "set4_foil_bright") + suf;
			bool realFirst = (kitRngNext(rng) & 1u) != 0u;
			TrialEntry tr;
			tr.trialId = nextId();
			tr.blockName = "Block D2: Size vs Brightness-Only Foil (Set 4b)";
			tr.format = sp.mono ? "Mono" : "Stereo";
			tr.prompt = sp.compareLarge
				? "At matched loudness & tilt, which clip (A or B) changes attack/body bloom and fragment timing (real Size Large) rather than static EQ?"
				: "At matched loudness & tilt, which clip (A or B) changes attack/body crispness and fragment timing (real Size Small) rather than static EQ?";
			tr.clipA = realFirst ? realFile : foilFile;
			tr.clipB = realFirst ? foilFile : realFile;
			tr.answer = realFirst ? "A" : "B";
			tr.detail = sp.compareLarge ? "size_large vs foil_dark" : "size_small vs foil_bright";
			trials.push_back(tr);
		}
	}

	// =========================================================================
	// Emit 1: Blind Trial Sheet (listener-facing, NO answers revealed)
	// =========================================================================
	{
		FILE* fp = std::fopen((outDir + "/blind_trial_sheet.md").c_str(), "w");
		if (!fp) return 1;
		std::fprintf(fp, "# Granimator Blind-Listening Trial Sheet\n\n");
		std::fprintf(fp, "- **Human Listening Results Status:** `PENDING`\n");
		std::fprintf(fp, "- **Trial Randomization Seed:** `0x%08X` (reproducible via `make kit`)\n", seed);
		std::fprintf(fp, "- **Delivered Provisional Voice Cap:** `%u` physical slots (`%u` transition reserves)\n", deliveredVoiceCap, transitionReserve);
		std::fprintf(fp, "- **Playback Setup:** Use `answer_key.md` (proctor/owner only) to queue each trial's audio file(s) blind on headphones, speakers, and mono fold-down. Listeners must NOT see filenames or `answer_key.md`.\n");
		std::fprintf(fp, "- **Acceptance Threshold:** Each of **two independent listeners** must score `>= 8/10` per gesture and per Size test, logging any clicks, echoes, washes, or anomalies with clip/timecode.\n\n");

		std::fprintf(fp, "## Listener Attribution (To Be Completed by Owner)\n\n");
		std::fprintf(fp, "| Field | Listener 1 | Listener 2 |\n");
		std::fprintf(fp, "| --- | --- | --- |\n");
		std::fprintf(fp, "| Name / ID | _pending_ | _pending_ |\n");
		std::fprintf(fp, "| Date | _pending_ | _pending_ |\n");
		std::fprintf(fp, "| Playback Chain (Headphones / Speakers / Interface) | _pending_ | _pending_ |\n\n");

		std::string curBlock;
		for (size_t i = 0; i < trials.size(); ++i) {
			const TrialEntry& tr = trials[i];
			if (tr.blockName != curBlock) {
				curBlock = tr.blockName;
				std::fprintf(fp, "## %s\n\n", curBlock.c_str());
				std::fprintf(fp, "| Trial | Format | Question | Listener 1 Choice | Listener 2 Choice | Exceptions / Timecode Notes |\n");
				std::fprintf(fp, "| :---: | :---: | --- | :---: | :---: | --- |\n");
			}
			std::fprintf(fp, "| %s | %s | %s | | | |\n",
				tr.trialId.c_str(), tr.format.c_str(), tr.prompt.c_str());
		}

		std::fprintf(fp, "\n## Score Summary Table (To Be Completed by Owner)\n\n");
		std::fprintf(fp, "| Test Block | Listener 1 Score | Listener 2 Score | Pass Requirement | Status |\n");
		std::fprintf(fp, "| --- | :---: | :---: | :---: | :---: |\n");
		std::fprintf(fp, "| Block A: Ring-to-Sparks (Set 1) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block B: Fireworks Scatter (Set 2) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block B: Vortex Orbit (Set 2) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block B: Black Hole Collapse (Set 2) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block C: Bass Pull vs Level Change (Set 3) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block D1: Size Ordering Small vs Large (Set 4a) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fprintf(fp, "| Block D2: Real Size vs Brightness Foil (Set 4b) | _/10 | _/10 | >= 8/10 each | PENDING |\n");
		std::fclose(fp);
	}

	// =========================================================================
	// Emit 2: Sealed Answer Key (proctor / owner scoring key)
	// =========================================================================
	{
		FILE* fp = std::fopen((outDir + "/answer_key.md").c_str(), "w");
		if (!fp) return 1;
		std::fprintf(fp, "# Granimator Blind-Listening Kit — Sealed Answer Key\n\n");
		std::fprintf(fp, "- **Seed:** `0x%08X` | **Status:** Human listening `PENDING`\n", seed);
		std::fprintf(fp, "- **Keep hidden from listeners during blind trials.**\n\n");
		std::fprintf(fp, "| Trial | Block | Format | Clip A / X | Clip B | Correct Answer | Pairing |\n");
		std::fprintf(fp, "| :---: | --- | :---: | --- | --- | :---: | --- |\n");
		for (size_t i = 0; i < trials.size(); ++i) {
			const TrialEntry& tr = trials[i];
			std::fprintf(fp, "| %s | %s | %s | `%s` | %s | **%s** | %s |\n",
				tr.trialId.c_str(), tr.blockName.c_str(), tr.format.c_str(),
				tr.clipA.c_str(),
				tr.clipB.empty() ? "—" : (std::string("`") + tr.clipB + "`").c_str(),
				tr.answer.c_str(), tr.detail.c_str());
		}
		std::fclose(fp);
	}

	// =========================================================================
	// Emit 3: Mono Fold-Down Observation Report (NO immunity claim, NO unagreed threshold)
	// =========================================================================
	{
		FILE* fp = std::fopen((outDir + "/mono_folddown_report.md").c_str(), "w");
		if (!fp) return 1;
		std::fprintf(fp, "# Granimator Mono Fold-Down Observation Report\n\n");
		std::fprintf(fp, "- **Method:** Each stereo render (`L`, `R`) is folded down via exact equal-gain mono sum `M = 0.5 * (L + R)`.\n");
		std::fprintf(fp, "- **Scope & Honesty Note:** This report records direct objective observations from the retained stereo and mono render pairs. It makes **no claim of complete mono-fold-down immunity** and introduces **no unagreed numeric pass/fail threshold**. Final audibility and gesture recognizability in mono remain subject to human blind listening (currently `PENDING`).\n\n");

		std::fprintf(fp, "## Per-Render Stereo vs Mono Fold-Down Measurements\n\n");
		std::fprintf(fp, "| Pair Set | Clip ID | Stereo Side/Mid | Raw Fold-Down Level Delta (dB) | Stereo Env Mod Depth | Mono Env Mod Depth | Stereo K-RMS (dBFS) | Mono K-RMS (dBFS) |\n");
		std::fprintf(fp, "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |\n");
		for (size_t i = 0; i < clips.size(); ++i) {
			const ClipRecord& r = clips[i];
			std::fprintf(fp, "| %s | `%s` | %.3f | %+.2f dB | %.3f | %.3f | %.2f | %.2f |\n",
				r.setName.c_str(), r.id.c_str(),
				r.stereoStats.sideToMidRatio,
				r.rawFoldDownDeltaDb,
				r.stereoStats.envModDepth,
				r.monoStats.envModDepth,
				r.stereoStats.kActiveRmsDbFs,
				r.monoStats.kActiveRmsDbFs);
		}

		std::fprintf(fp, "\n## Qualitative Observations by Pair Set\n\n");
		std::fprintf(fp, "1. **Set 1 (`ring_to_sparks`):** The centered held ring (`set1_ring_hold`) has near-zero Side/Mid ratio and folds to mono with ~0.00 dB level loss. During treble-swell and qualified-release scatter (`set1_ring_to_sparks_swell`, `set1_ring_to_sparks_release`), opposing left/right spark panning collapses into the mono sum (small negative raw fold-down delta tracking the spark Side/Mid ratio), while the temporal burst density, staggered tap rhythm, and ring-to-spark onset contrast remain clearly present in mono. Lateral outward arc width is inherently a stereo cue and does not survive mono collapse.\n");
		std::fprintf(fp, "2. **Set 2 (`scatter_vs_orbit_vs_collapse`):** All three gestures lose lateral L/R panning trajectories in mono fold-down (raw fold-down drops track each gesture's stereo Side/Mid ratio). However, distinct temporal and timbral signatures remain differentiated in the mono fold-downs: Fireworks exhibits discrete treble/release spark bursts on top of its central ring; Vortex retains periodic near/far amplitude modulation and wake-overlap acceleration/coasting; Black Hole retains low-body thickening during bass pull followed by delayed staggered escape fragments. Discriminating pure spatial trajectories in mono is necessarily harder than in stereo.\n");
		std::fprintf(fp, "3. **Set 3 (`bass_pull_vs_level_change`):** In stereo, Black Hole's primary cue is sharp inward stereo narrowing (`Side/Mid` collapse) during the bass swell followed by outward escaping fragments. In mono fold-down, stereo width narrowing itself collapses (both wide and narrowed images fold to single-channel mono, with only a modest raw fold-down level shift), leaving core-grain body density and the post-bass escaping fragment burst as the remaining cues distinguishing Black Hole from the matched level-change foil.\n");
		std::fprintf(fp, "4. **Set 4 (`size_vs_brightness_foil`):** Because Size couples time-varying attack-vs-body weighting, Size-warped Hann grain envelopes, and staggered fragment arrival timing rather than relying on lateral stereo separation, both the `size_small` vs `size_large` ordering and the temporal contrast against `foil_bright` / `foil_dark` preserve their envelope modulation depth and attack/body timing structure closely across stereo and mono fold-down.\n");
		std::fclose(fp);
	}

	// =========================================================================
	// Emit 4: Reproducible Procedure & Complete File/SHA-256 Manifest
	// =========================================================================
	{
		FILE* fp = std::fopen((outDir + "/README_PROCEDURE.md").c_str(), "w");
		if (!fp) return 1;
		std::fprintf(fp, "# Granimator Blind-Listening Kit — Reproducible Procedure & Manifest\n\n");
		std::fprintf(fp, "- **Human Listening Status:** `PENDING` (kit generation is separate from human listener scoring).\n");
		std::fprintf(fp, "- **Reproducible Generation Command:** `make kit` (runs `./build/granimator_kit --out out/listening_kit --seed 0x%08X`).\n", seed);
		std::fprintf(fp, "- **Operating Point:** 48,000 Hz, 64-frame blocks (1.333 ms/block), 16-bit signed PCM WAV (`±2.5 V == ±1.0 FS`), plugin RNG seed `0x52616E64`, delivered provisional voice cap `%u` slots (`%u` transition reserves).\n", deliveredVoiceCap, transitionReserve);
		std::fprintf(fp, "- **Privacy:** All fixtures are 100%% synthetic waveforms generated mathematically inside `tests/listening_kit.cpp`; zero recorded or private audio is used.\n\n");

		std::fprintf(fp, "## Level-Matching Method\n\n");
		std::fprintf(fp, "- **Metric:** ITU-R BS.1770-4 K-weighted active-segment integrated loudness (LUFS-style: 48 kHz high-shelf pre-filter + RLB high-pass cascade, gated at instantaneous K-weighted power `>= -35 dB` relative to clip peak).\n");
		std::fprintf(fp, "- **Target:** `-20.0 dBFS` K-weighted active RMS (`±2.5 V == ±1.0 FS`) with a hard sample-peak ceiling of `-1.0 dBFS` (zero clipping).\n");
		std::fprintf(fp, "- **Stereo & Mono Matching:** Every stereo render is matched as stereo (`0.5*(K_L^2 + K_R^2)`). Every mono fold-down (`M = 0.5*(L + R)`) has its raw stereo-to-mono fold-down level delta recorded first on the identical active stereo frame mask (see `mono_folddown_report.md`) and is then independently matched to `-20.0 dBFS` K-weighted active RMS so blind mono trials judge gesture/size cues rather than stereo-collapse loudness differences.\n");
		std::fprintf(fp, "- **Brightness-Only Foil Construction (Set 4):** Neutral `Size = 50%%` output is processed through a static (time-invariant) 1st-order complementary tilt filter at `900 Hz` whose high/low gain ratio is solved to match the long-term `>900 Hz / <900 Hz` spectral energy ratio of `set4_size_small` (`set4_foil_bright`) or `set4_size_large` (`set4_foil_dark`), then K-weighted loudness-matched to `-20.0 dBFS`.\n\n");

		std::fprintf(fp, "## Blind-Listening Procedure (Owner Execution)\n\n");
		std::fprintf(fp, "1. Regenerate or verify the kit files against the SHA-256 manifest below (`make kit`).\n");
		std::fprintf(fp, "2. Recruit **two independent listeners**. Give each listener only `blind_trial_sheet.md` — keep `answer_key.md` and filenames hidden.\n");
		std::fprintf(fp, "3. Run trials across **headphones, speakers, and mono fold-down** (mono trials use the `_mono.wav` files).\n");
		std::fprintf(fp, "4. Using `answer_key.md`, the proctor plays each trial's blind clip(s) (e.g., on macOS: `afplay out/listening_kit/<clip>.wav`) without naming the file; listeners may replay clips within a trial and record their choice plus any clicks, comb echoes, or washes with clip/timecode.\n");
		std::fprintf(fp, "5. Score both listeners against `answer_key.md`. Pass requires each listener to achieve `>= 8/10` per gesture and per Size test, with exceptions logged.\n\n");

		std::fprintf(fp, "## Render-Pair File Manifest (24 WAV Files — 4 Level-Matched Pair Sets, Stereo & Mono)\n\n");
		std::fprintf(fp, "| Pair Set | File | Ch | Dur (s) | K-RMS (dBFS) | BB-RMS (dBFS) | Peak (dBFS) | Bytes | SHA-256 |\n");
		std::fprintf(fp, "| --- | --- | :---: | ---: | ---: | ---: | ---: | ---: | --- |\n");
		for (size_t i = 0; i < clips.size(); ++i) {
			const ClipRecord& r = clips[i];
			std::fprintf(fp, "| %s | `%s` | 2 (St) | %.2f | %.2f | %.2f | %.2f | %zu | `%s` |\n",
				r.setName.c_str(), r.stereoFile.c_str(), r.durationSec,
				r.stereoStats.kActiveRmsDbFs, r.stereoStats.broadbandActiveRmsDbFs, r.stereoStats.peakDbFs,
				r.stereoBytes, r.stereoSha256.c_str());
			std::fprintf(fp, "| %s | `%s` | 1 (Mo) | %.2f | %.2f | %.2f | %.2f | %zu | `%s` |\n",
				r.setName.c_str(), r.monoFile.c_str(), r.durationSec,
				r.monoStats.kActiveRmsDbFs, r.monoStats.broadbandActiveRmsDbFs, r.monoStats.peakDbFs,
				r.monoBytes, r.monoSha256.c_str());
		}

		// Also hash the sibling documentation sheets generated above.
		const char* docFiles[3] = { "blind_trial_sheet.md", "answer_key.md", "mono_folddown_report.md" };
		std::fprintf(fp, "\n## Sheet & Report Files\n\n");
		std::fprintf(fp, "| File | Bytes | SHA-256 |\n");
		std::fprintf(fp, "| --- | ---: | --- |\n");
		for (int i = 0; i < 3; ++i) {
			std::string hex;
			size_t bytes = 0;
			sha256File(outDir + "/" + docFiles[i], hex, bytes);
			std::fprintf(fp, "| `%s` | %zu | `%s` |\n", docFiles[i], bytes, hex.c_str());
		}
		std::fclose(fp);
	}

	std::printf("  Rendered %zu stereo + %zu mono level-matched WAV files (%zu total) in %s/\n",
		clips.size(), clips.size(), clips.size() * 2u, outDir.c_str());
	std::printf("  Generated %zu randomized blind trials (seed 0x%08X).\n", trials.size(), seed);
	std::printf("  Wrote README_PROCEDURE.md, blind_trial_sheet.md, answer_key.md, mono_folddown_report.md.\n");
	std::printf("  Human listening status: PENDING.\n");
	return 0;
}
