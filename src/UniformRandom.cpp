#include "UniformRandom.h"

float UniformRandom::NextFloat(float min, float max)
{
	std::uniform_real_distribution<float> d(min, max);
	return d(randomGenerator);
}

double UniformRandom::NextDouble(double min, double max)
{
	std::uniform_real_distribution<double> d(min, max);
	return d(randomGenerator);
}

int32_t UniformRandom::NextInt32(int32_t min, int32_t max)
{
	std::uniform_int_distribution<int32_t> d(min, max);
	return d(randomGenerator);
}

uint32_t UniformRandom::NextUInt32()
{
	std::uniform_int_distribution<uint32_t> d(0, 0xFFFFFFFF);
	return d(randomGenerator);
}

bool UniformRandom::NextBool()
{
	return (NextInt32(0, 1) == 0);
}

bool UniformRandom::NextProbability(float probability)
{
	if (probability >= 1.0f) return true;
	if (probability <= 0.0f) return false;
	float d = NextFloat(0, 1);
	return d < probability;
}

void UniformRandom::SetSeed(unsigned int seed)
{
	randomGenerator.seed(seed);
}

void UniformRandom::SetSeedUsingRandomDevice()
{
	std::random_device r;
	std::seed_seq seed{ r(), r(), r(), r(), r(), r(), r(), r() };
	randomGenerator.seed(seed);
}
