#include "iglo.h"
#include "iglo_batch_renderer.h"
#include "box2d.h"
#include "GeneticAlgorithm.h"
#include "Car.h"
#include "GeneInterpreter.h"
#include "FitnessTexture.h"

constexpr uint32_t DepthSliderHeight = 8;

FitnessTexture::~FitnessTexture()
{
	for (size_t i = 0; i < textures.size(); i++)
	{
		context.DelayedDestroyTexture(std::move(textures[i]));
	}
}

std::unique_ptr<FitnessTexture> FitnessTexture::Create(const ig::IGLOContext& context, ig::IntPoint location,
	const GeneInterpreter& geneInterpreter,
	CallbackOnFitnessTextureMouseDown callbackOnMouseDown,
	CallbackOnFitnessTextureMouseUp callbackOnMouseUp)
{
	std::unique_ptr<FitnessTexture> out = std::unique_ptr<FitnessTexture>(new FitnessTexture(context));

	out->numDimensions = geneInterpreter.GetNumGenesEnabled();
	out->currentGenome.Reset(geneInterpreter.GetNumGenesEnabled());
	out->textureSize = geneInterpreter.fitnessTextureSize;
	out->totalNumPixels = CalculateTotalPixelCount(out->numDimensions, out->textureSize);
	out->textureLocation = location;
	out->callbackOnMouseDown = callbackOnMouseDown;
	out->callbackOnMouseUp = callbackOnMouseUp;
	out->zoom = 1;
	if (out->textureSize <= 128) out->zoom = 2;
	if (out->textureSize <= 64) out->zoom = 4;

	// Display a texture only if the number of dimensions are appropriate
	if (out->textureSize > 0 && out->numDimensions >= 1 && out->numDimensions <= 3)
	{
		out->width = out->textureSize;
		out->height = 1;
		out->depth = 1;
		if (out->numDimensions >= 2) out->height = out->textureSize;
		if (out->numDimensions >= 3) out->depth = out->textureSize;
		out->pixels.clear();
		out->pixels.resize(out->totalNumPixels, 0);

		out->textures.clear();
		out->textures.shrink_to_fit();
		for (uint32_t i = 0; i < out->depth; i++)
		{
			const ig::Format format = ig::Format::BYTE; // Monochrome
			std::unique_ptr<ig::Texture> t = ig::Texture::Create(context, out->width, out->height, format, ig::TextureUsage::Default);
			if (!t) return nullptr;
			out->textures.push_back(std::move(t));
		}
	}

	return out;
}

bool FitnessTexture::OnMouseMove(int32_t x, int32_t y)
{
	if (width == 0) return false;
	if (height == 0) return false;

	// Zoom
	int32_t x_translated = ((x - textureLocation.x) / (int)zoom) + (textureLocation.x);
	int32_t y_translated = ((y - textureLocation.y) / (int)zoom) + (textureLocation.y);

	ig::IntRect textureRect = ig::IntRect(0, 0, width, height) + textureLocation;
	ig::IntRect depthSliderRect(textureRect.left, textureRect.bottom, textureRect.right, textureRect.bottom + (DepthSliderHeight / zoom));

	int selectedX = x_translated - textureRect.left;
	int selectedY = y_translated - textureRect.top;
	if (selectedX > int(width) - 1) selectedX = width - 1;
	if (selectedY > int(height) - 1) selectedY = height - 1;
	if (selectedX < 0) selectedX = 0;
	if (selectedY < 0) selectedY = 0;

	mouseOverTexture = false;
	mouseOverDepthSlider = false;

	// When continuously pressed, will lock onto mouse
	if (!depthSliderIsPressed && (textureRect.ContainsPoint(ig::IntPoint(x_translated, y_translated)) || textureIsPressed))
	{
		highlightedGenome.Reset(numDimensions);
		if (numDimensions >= 1)
		{
			highlightedGenome.values[0] = (uint16_t)selectedX;
		}
		if (numDimensions >= 2)
		{
			highlightedGenome.values[1] = (uint16_t)selectedY;
		}
		if (numDimensions >= 3)
		{
			highlightedGenome.values[2] = (uint16_t)currentGenome.values.at(2);
		}
		highlightedGenome.fitness = pixels.at(GetPixelIndex(highlightedGenome));
		mouseOverTexture = true;
		return true;
	}
	else if (!textureIsPressed && (depthSliderRect.ContainsPoint(ig::IntPoint(x_translated, y_translated)) || depthSliderIsPressed))
	{
		if (numDimensions == 3)
		{
			highlightedGenome.Reset(numDimensions);
			if (numDimensions >= 1)
			{
				highlightedGenome.values[0] = (uint16_t)currentGenome.values.at(0);
			}
			if (numDimensions >= 2)
			{
				highlightedGenome.values[1] = (uint16_t)currentGenome.values.at(1);
			}
			if (numDimensions >= 3)
			{
				highlightedGenome.values[2] = (uint16_t)selectedX;
			}
			highlightedGenome.fitness = pixels.at(GetPixelIndex(highlightedGenome));
			mouseOverDepthSlider = true;
			return true;
		}
	}

	return false;
}

void FitnessTexture::SetZoom(int zoom)
{
	this->zoom = zoom;
	if (this->zoom > 4) this->zoom = 4;
	if (this->zoom < 1) this->zoom = 1;
}

bool FitnessTexture::OnEvent(ig::Event e)
{
	if (textureSize == 0) return false;
	if (numDimensions == 0) return false;

	bool handled = false;

	switch (e.type)
	{
	case ig::EventType::MouseButtonUp:
	case ig::EventType::MouseMove:
	case ig::EventType::MouseButtonDown:
	case ig::EventType::MouseWheel:

		// Mouse up
		if (e.type == ig::EventType::MouseButtonUp && e.mouse.button == ig::MouseButton::Left)
		{
			if (textureIsPressed || depthSliderIsPressed)
			{
				if (callbackOnMouseUp) callbackOnMouseUp();
				textureIsPressed = false;
				depthSliderIsPressed = false;
			}
		}

		handled = OnMouseMove(e.mouse.x, e.mouse.y);

		// Mouse wheel
		if (e.type == ig::EventType::MouseWheel)
		{
			if (e.mouse.scrollWheel > 0) SetZoom(GetZoom() * 2); // Zoom in
			if (e.mouse.scrollWheel < 0) SetZoom(GetZoom() / 2); // Zoom out
			handled = true;
		}

		// Middle mouse down
		if (e.type == ig::EventType::MouseButtonDown && e.mouse.button == ig::MouseButton::Middle)
		{
			if (mouseOverTexture || mouseOverDepthSlider)
			{
				zoom = 1; // Restore zoom
				handled = true;
			}
		}

		// Mouse down
		if (e.type == ig::EventType::MouseButtonDown && e.mouse.button == ig::MouseButton::Left)
		{
			if (mouseOverTexture) textureIsPressed = true;
			else if (mouseOverDepthSlider) depthSliderIsPressed = true;
		}

		// Continuously send mouse down event
		if (textureIsPressed || depthSliderIsPressed)
		{
			if (callbackOnMouseDown) callbackOnMouseDown(highlightedGenome);
			handled = true;
		}
	}
	return handled;
}

void FitnessTexture::SetCurrentGenome(const Genome& currentGenome)
{
	this->currentGenome = currentGenome;
}

void FitnessTexture::Draw(ig::CommandList& cmd, ig::BatchRenderer& r, ig::Font& font)
{
	if (numDimensions == 0) return;
	if (textureSize == 0) return;
	if (currentGenome.values.size() != numDimensions)
	{
		ig::Fatal("The genome does not match the number of dimensions in the fitness texture.");
	}

	uint32_t depthSlice = 0;
	if (numDimensions >= 3) depthSlice = currentGenome.values.at(2);

	if (textures.size() == 0)
	{
		ig::FloatRect box = ig::FloatRect(0, 0, 100, 100) + ig::Vector2((float)textureLocation.x, (float)textureLocation.y);
		ig::Color32 lineColor = ig::Color32(210, 210, 210);
		r.DrawRectangle(box, ig::Color32(225, 225, 225));
		r.DrawRectangularLine(box.left + 0.5f, box.top + 0.5f, box.right, box.bottom, 2, lineColor);
		r.DrawRectangularLine(box.left + 0.5f, box.bottom - 0.5f, box.right, box.top, 2, lineColor);
		std::string str = ig::ToString("Too many\ndimensions to\nvisualize");
		ig::Vector2 strBounds = r.MeasureString(str, font);
		ig::Vector2 strLoc = ig::Vector2(box.left + (box.GetWidth() / 2), box.top + (box.GetHeight() / 2)) - (strBounds / 2);
		// Snap the text position to integer coordinates to prevent text from being blurry
		strLoc.x = float(int(strLoc.x));
		strLoc.y = float(int(strLoc.y));
		r.DrawString(strLoc, str, font, ig::Color32(128, 128, 128));
		return;
	}

	cmd.AddTextureBarrier(*textures[depthSlice], ig::SimpleBarrier::Discard, ig::SimpleBarrier::CopyDest);
	cmd.FlushBarriers();

	textures[depthSlice]->SetPixels(cmd, &pixels.at((size_t)width * height * depthSlice));

	cmd.AddTextureBarrier(*textures[depthSlice], ig::SimpleBarrier::CopyDest, ig::SimpleBarrier::PixelShaderResource);
	cmd.FlushBarriers();

	r.SetWorldMatrix(
		ig::Vector3((float)textureLocation.x, (float)textureLocation.y, 0),
		ig::Quaternion::Identity,
		ig::Vector3(1, 1, 1));

	// Draw the fitness texture
	r.SetSamplerToPixelatedTextures();
	r.DrawTexture(*textures[depthSlice], 0, 0, (float)width * zoom, (float)height * zoom);
	r.SetSamplerToSmoothTextures();

	// Draw a slider showing the Z coordinate of the current genome
	if (numDimensions == 3)
	{
		r.SetWorldMatrix(
			ig::Vector3((float)textureLocation.x, (float)textureLocation.y + (float)height * zoom, 0),
			ig::Quaternion::Identity,
			ig::Vector3(1, 1, 1));

		const float sliderTop = 1.0f;
		const float sliderWidth = (float)width * (float)zoom;
		const float sliderHeight = (float)DepthSliderHeight - sliderTop;
		for (uint32_t i = 0; i < depth; i++)
		{
			Genome temp = currentGenome;
			temp.values.at(2) = i;
			byte fitness = pixels.at(GetPixelIndex(temp));
			r.DrawRectangle((float)i * zoom, sliderTop, (float)zoom, sliderHeight, ig::Color32(fitness, fitness, fitness));
		}

		float arrowX = ((float)currentGenome.values.at(2) * (float)zoom);
		r.DrawRectangle(arrowX, sliderTop, (float)zoom, sliderHeight, ig::Color32(255, 0, 0));
	}

	r.SetWorldMatrix(
		ig::Vector3((float)textureLocation.x, (float)textureLocation.y, 0),
		ig::Quaternion::Identity,
		ig::Vector3(1, 1, 1));

	float halfPixelSize = (float)zoom * 0.5f;

	// Draw a circle showing the XY coordinates of the current genome
	ig::IntPoint circle = ig::IntPoint(0, 0);
	if (numDimensions >= 1) circle.x = currentGenome.values.at(0) * zoom;
	if (numDimensions >= 2) circle.y = currentGenome.values.at(1) * zoom;
	r.DrawCircle(ig::CircleParams
		{
			.position = ig::Vector2((float)circle.x + halfPixelSize, (float)circle.y + halfPixelSize),
			.radius = 5.0f,
			.smoothing = 1.0f,
			.borderThickness = 1.0f,
			.borderColor = ig::Colors::Red,
		});

	r.RestoreWorldMatrix();
}

size_t FitnessTexture::GetPixelIndex(const Genome& genome) const
{
	size_t pixelIndex = 0;
	for (size_t i = 0; i < genome.values.size(); i++)
	{
		size_t addedPower = genome.values[i];
		for (size_t power = 0; power < i; power++)
		{
			addedPower *= textureSize;
		}
		pixelIndex += addedPower;
	}
	return pixelIndex;
}

size_t FitnessTexture::CalculateTotalPixelCount(uint32_t numDimensions, size_t textureSize)
{
	if (numDimensions == 0) return 0;
	size_t totalNumPixels = 1;
	for (size_t i = 0; i < numDimensions; i++)
	{
		totalNumPixels *= textureSize;
	}
	return totalNumPixels;
}

bool FitnessTexture::IsLastPixel(const Genome& genome) const
{
	if (textureSize <= 1) return true;
	for (size_t i = 0; i < genome.values.size(); i++)
	{
		if (genome.values[i] != textureSize - 1) return false;
	}
	return true;
}

void FitnessTexture::StepGenomeToNextPixel(Genome& in_out_genome)
{
	size_t dimension = 0;
	while (true)
	{
		if (dimension < in_out_genome.values.size())
		{
			in_out_genome.values[dimension] += 1;
			if (in_out_genome.values[dimension] >= textureSize)
			{
				in_out_genome.values[dimension] = 0;
				dimension += 1;
			}
			else
			{
				// Successfully stepped to next pixel
				return;
			}
		}
		else
		{
			// Looped back to first pixel
			return;
		}
	}
}

void FitnessTexture::SetPixel(const Genome& coord, byte pixelValue)
{
	if (pixels.size() == 0) return;

	size_t index = GetPixelIndex(coord);
	if (index >= pixels.size()) ig::Fatal("Attempted to set an out-of-bounds pixel.");
	pixels[index] = pixelValue;
}

void FitnessTexture::ClearPixelValues()
{
	for (size_t i = 0; i < pixels.size(); i++)
	{
		pixels[i] = 0;
	}
}

void FitnessTexture::SaveToFile(const std::string& destFolderPath, const std::string& name)
{
	if (pixels.size() == 0) ig::Fatal("No pixel data to save");

	if (!ig::DirectoryExists(destFolderPath))
	{
		if (!ig::CreateDirectory(destFolderPath)) ig::Fatal("Failed to create directory: " + destFolderPath);
	}

	for (uint32_t depthSlice = 0; depthSlice < depth; depthSlice++)
	{
		ig::ImageDesc imageDesc;
		imageDesc.extent = ig::Extent2D(width, height);
		imageDesc.format = ig::Format::BYTE;
		std::unique_ptr<ig::Image> image = ig::Image::CreateWrapped(&pixels.at((size_t)width * (size_t)height * (size_t)depthSlice), imageDesc);
		if (!image) ig::Fatal("Failed to create wrapped image");

		std::string sliceStr = ig::ToString(depthSlice);
		if (depth == 1) sliceStr = "";
		std::string filepathStr = destFolderPath + "/" + name + sliceStr + ".png";
		if (!image->SaveToFile(filepathStr)) ig::Fatal("Failed to save image to: " + filepathStr);
	}
}