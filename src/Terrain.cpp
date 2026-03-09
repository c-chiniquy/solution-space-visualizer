#include "iglo.h"
#include "iglo_batch_renderer.h"
#include "box2d.h"
#include "Constants.h"
#include "Terrain.h"

void SetRandSeed(unsigned int seed)
{
	srand(seed);
}

float NextRandFloat(float min, float max)
{
	float d = (float)rand() / RAND_MAX;
	return min + d * (max - min);
}

Terrain::~Terrain()
{
	if (body)
	{
		parentWorld.DestroyBody(body);
		body = nullptr;
	}
}

std::unique_ptr<Terrain> Terrain::Create(b2World& parentWorld, const TerrainDesc& desc)
{
	std::unique_ptr<Terrain> out = std::unique_ptr<Terrain>(new Terrain(parentWorld, desc));

	// Set seed
	SetRandSeed(desc.seed);

	// Generate terrain
	if (desc.numChunks >= 2)
	{
		out->chunks.resize(desc.numChunks);
		out->chunks[0].x = 0;
		out->chunks[0].y = 0;
		out->chunks[1].x = desc.firstChunkWidth;
		out->chunks[1].y = desc.firstChunkHeight;
		float currentX = out->chunks[1].x;
		float currentY = out->chunks[1].y;
		for (uint32_t i = 2; i < desc.numChunks; i++)
		{
			float nextX = NextRandFloat(desc.minChunkWidth, desc.maxChunkWidth);
			float nextY = NextRandFloat(desc.minChunkHeight, desc.maxChunkHeight);
			nextY = -nextY + desc.maxChunkHeight + desc.minChunkHeight; // Invert Y
			if (desc.type == TerrainType::Normal)
			{
				out->chunks[i].x = currentX + nextX;
				out->chunks[i].y = currentY + nextY;
			}
			else if (desc.type == TerrainType::Big)
			{
				out->chunks[i].x = currentX + nextX;
				out->chunks[i].y = currentY + out->chunks[i - 1].y + nextY;
			}
			else if (desc.type == TerrainType::Flat)
			{
				out->chunks[i].x = currentX + nextX;
				out->chunks[i].y = currentY;
			}
			else if (desc.type == TerrainType::Waves)
			{
				out->chunks[i].x = currentX + desc.minChunkWidth;
				out->chunks[i].y = sinf(currentX / desc.maxChunkWidth) * (desc.maxChunkHeight - desc.minChunkHeight);
			}
			currentX = out->chunks[i].x;
			currentY = out->chunks[i].y;
		}
		// Apply scaling
		out->totalWidth = currentX / desc.scale;
		for (size_t i = 0; i < out->chunks.size(); i++)
		{
			out->chunks[i].x /= desc.scale;
			out->chunks[i].y /= desc.scale;
		}
	}
	else
	{
		out->chunks.clear();
		out->totalWidth = 0;
	}

	// Create box2d body
	b2BodyDef bd;
	out->body = parentWorld.CreateBody(&bd);
	b2EdgeShape shape;
	b2FixtureDef fd;
	fd.shape = &shape;
	fd.density = 0.0f;
	fd.friction = desc.friction;

	if (desc.numChunks > 0)
	{
		for (uint64_t i = 0; i < desc.numChunks - 1; i++)
		{
			shape.SetTwoSided(
				b2Vec2(out->chunks[i].x, out->chunks[i].y),
				b2Vec2(out->chunks[i + 1].x, out->chunks[i + 1].y));
			out->body->CreateFixture(&fd);
		}
	}

	return out;
}

void Terrain::Draw(ig::BatchRenderer& r, ig::FloatRect cameraRect)
{
	if (desc.numChunks == 0) return;
	if (chunks.size() == 0) return;

	// Draw beginning and end of track
	float rectWidth = 0.2f;
	r.DrawRectangle(-rectWidth, cameraRect.top, rectWidth, cameraRect.GetHeight(), ig::Color32(255, 0, 0, 128));
	r.DrawRectangle(totalWidth, cameraRect.top, rectWidth, cameraRect.GetHeight(), ig::Color32(0, 255, 0, 128));

	if (Constants::fillTerrain)
	{
		for (size_t i = 0; i < chunks.size() - 1; i++)
		{
			float x = chunks[i].x;
			float y = chunks[i].y;
			float nextX = chunks[i + 1].x;
			float nextY = chunks[i + 1].y;

			// Only draw the chunks that are in view
			if (nextX >= cameraRect.left && x <= cameraRect.right)
			{
				r.DrawTriangle(
					ig::Vector2(x, y - Constants::terrainDrawingDepth),
					ig::Vector2(x, y),
					ig::Vector2(nextX, (nextY - Constants::terrainDrawingDepth)),
					Constants::terrainColor1,
					Constants::terrainColor0,
					Constants::terrainColor1);
				r.DrawTriangle(
					ig::Vector2(x, y),
					ig::Vector2(nextX, (nextY)),
					ig::Vector2(nextX, (nextY - Constants::terrainDrawingDepth)),
					Constants::terrainColor0,
					Constants::terrainColor0,
					Constants::terrainColor1);
			}
		}
	}

	if (Constants::drawTerrainBorders)
	{
		for (size_t i = 0; i < chunks.size() - 1; i++)
		{
			float x = chunks[i].x;
			float y = chunks[i].y;
			float nextX = chunks[i + 1].x;
			float nextY = chunks[i + 1].y;

			// Only draw the chunks that are in view
			if (nextX >= cameraRect.left && x <= cameraRect.right)
			{
				r.DrawRectangularLine(x, y, nextX, nextY, 2 / 11.0f, ig::Colors::Black);
			}
		}
	}
}

