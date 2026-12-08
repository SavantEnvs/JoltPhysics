// Fuzz target: DebugRendererPlayback::Parse — the debug-render recording format (.jor) that
// DebugRendererRecorder writes and JoltViewer opens from its command line — then replays every
// frame through a DebugRendererSimple that discards the primitives.
#include "fuzz_common.h"

#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Renderer/DebugRendererPlayback.h>
#include <Jolt/Renderer/DebugRendererSimple.h>

#include <sstream>
#include <string>

using namespace JPH;

namespace {

class NullRenderer final : public DebugRendererSimple
{
public:
	void DrawLine(RVec3Arg, RVec3Arg, ColorArg) override { ++mCount; }
	void DrawTriangle(RVec3Arg, RVec3Arg, RVec3Arg, ColorArg, ECastShadow) override { ++mCount; }
	void DrawText3D(RVec3Arg, const string_view &inString, ColorArg, float) override { mCount += inString.size(); }
	size_t mCount = 0;
};

} // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***) { fuzz::InitJolt(); return 0; }

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	std::istringstream stream(std::string(reinterpret_cast<const char *>(data), size), std::ios::in | std::ios::binary);
	StreamInWrapper in(stream);

	NullRenderer renderer;
	{
		DebugRendererPlayback playback(renderer);
		playback.Parse(in);
		for (uint f = 0; f < playback.GetNumFrames(); ++f)
			playback.DrawFrame(f);
	}
	return 0;
}
