#pragma once

#include <cmath>
#include <cstdint>

namespace kty
{
// Ordinary MAX angular ESO. Sliding real-input DFT indexed by circular slot, not signal age.
class RateSpectrum
{
public:
	static constexpr unsigned length = 80;
	static constexpr unsigned bins = length / 2;
	struct Complex { double re{}, im{}; };
	struct Band { double center{}, width{}; uint16_t misses{}; };

	struct Basis {
		Complex table[length]{};
		Basis()
		{
			for (unsigned i = 0; i < length; ++i) {
				const float phase = static_cast<float>(-2. * M_PI * i / length);
				table[i] = {static_cast<double>(cosf(phase)) * .0125, static_cast<double>(sinf(phase)) * .0125};
			}
		}
	};

	void reset()
	{
		_index = 0;

		for (auto &v : _input) { v = 0.; }

		for (auto &v : _sum) { v = {}; }

		for (auto &b : _band) { b = {}; }
	}

	const Band &band(unsigned i) const { return _band[i]; }
	const Complex &bin(unsigned i) const { return _sum[i]; }

	bool update(const Basis &basis, double value, double hz, double effectiveness, double manual = 0.)
	{
		if (!std::isfinite(value) || !(hz >= 400. && hz <= 800.) || !std::isfinite(manual)
		    || !std::isfinite(effectiveness) || !(effectiveness > 0.)) {
			return false;
		}

		const double delta = value - _input[_index];
		_input[_index] = value;
		unsigned phase = 0;
		double power[bins];

		for (unsigned i = 0; i < bins; ++i) {
			const auto &c = basis.table[phase];
			auto &v = _sum[i];
			v.re += delta * c.re;
			v.im += delta * c.im;
			power[i] = 4. * (v.re * v.re + v.im * v.im);

			if (!std::isfinite(power[i])) {
				return false;
			}

			phase += _index;

			if (phase >= length) { phase -= length; }
		}

		if (++_index == length) { _index = 0; }

		// Gain b is updated by allocation, not the LP bandwidth or a noise estimate.
		const double threshold = .1 * effectiveness;
		select(0, power, hz, threshold);

		if (manual > 5. && manual < hz / 3. - 5.) {
			_band[1].center = manual;
			_band[1].width = fmin(60., 1.2 * manual);

		} else {
			select(1, power, hz, threshold);
		}

		return true;
	}

private:
	void select(unsigned slot, const double (&power)[bins], double hz, double threshold)
	{
		auto &band = _band[slot];
		const auto &other = _band[1 - slot];
		const double step = hz / length;
		const bool tracking = band.width > 0.;
		// The first search shrinks the exclusion interval by half a bin at each edge.
		const double margin = slot == 0 ? .5 * step : 0.;
		const double low = (other.center - .5 * other.width) + margin;
		const double high = (other.center + .5 * other.width) - margin;
		const auto blocked = [&](int i) {
			return other.width > 0. && i * step >= low && i * step <= high;
		};

		const int start = tracking ? static_cast<int>(band.center / step) : 1;
		int peak = 0;
		double best = 0.;

		// Once locked, the opposite band terminates each directional search.
		for (int direction = 1; direction >= -1; direction -= 2) {
			if (direction < 0 && !tracking) { break; }

			for (int i = start; i > 0 && i < static_cast<int>(bins); i += direction) {
				if (i * step <= 5.) { continue; }

				if (blocked(i)) {
					if (tracking) { break; }

				} else if (power[i] > best) {
					best = power[i];
					peak = i;
				}
			}
		}

		const double gate = threshold * (tracking ? .7 : 1.3);
		const double limit = gate * gate;

		if (best <= limit) {
			if (!tracking) {
				band.misses = 0;

			} else if (++band.misses > .7 * hz) {
				band.center = band.width = 0.;
			}

			return;
		}

		int left = peak, right = peak;

		while (left > 1 && (left - 1) * step > 5. && !blocked(left - 1) && power[left - 1] > limit) {
			--left;
		}

		while (right + 1 < static_cast<int>(bins) && !blocked(right + 1) && power[right + 1] > limit) {
			++right;
		}

		const double center = peak * step;
		const int radius = peak - left > right - peak ? peak - left : right - peak;
		const double width = fmin(60., fmin(2. * (center - 5.), 2. * step * (1 + radius)));
		band.misses = 0;

		if (tracking) {
			const double scale = .3 * (1. / hz);
			band.center += scale * fmax(-60., fmin(60., center - band.center));
			band.width += scale * fmax(-60., fmin(60., width - band.width));
			band.width = fmin(band.width, 2. * (band.center - 5.));

		} else {
			band.center = center;
			band.width = width;
		}
	}

	double _input[length]{};
	Complex _sum[bins]{};
	Band _band[2]{};
	unsigned _index{};
};
}
