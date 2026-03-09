#pragma once
#include <random>

/*
	This is a wrapper class to make std::mt19937 easier to use. An instance of this class will start with
	a predetermined seed, so it is recommended to call SetSeed() or SetSeedUsingRandomDevice() before using it.

	Example usage:
	UniformRandom random;
	random.SetSeedUsingRandomDevice();
	float someRandomFloat = random.NextFloat(0, 1);
	uint32_t someRandomInt = random.NextUInt32();
*/
class UniformRandom
{
public:
	UniformRandom() = default;

	// min and max are inclusive bounds. The random number can be max, and it can be min.
	int32_t NextInt32(int32_t min, int32_t max);
	uint32_t NextUInt32();

	// 50% chance of returning true.
	bool NextBool();

	// 'probability' must be in the range 0.0f to 1.0f. Higher probability means higher chance of returning true.
	// Example: 0.2f = returns true 20% of the time.
	bool NextProbability(float probability);

	// Produces a random float in the range [min, max).
	// Due to rounding issues, this may in fact produce a value in an inclusive max range instead.
	float NextFloat(float min, float max);

	// Produces a random double in the range [min, max)
	// Due to rounding issues, this may in fact produce a value in an inclusive max range instead.
	double NextDouble(double min, double max);

	void SetSeed(unsigned int seed);
	// Seeds the random generator using std::random_device and std::seed_seq.
	// This is generally considered the 'default' way to seed this thing.
	void SetSeedUsingRandomDevice();

	std::mt19937* GetRandomGenerator() { return &this->randomGenerator; }

private:
	std::mt19937 randomGenerator;

};
