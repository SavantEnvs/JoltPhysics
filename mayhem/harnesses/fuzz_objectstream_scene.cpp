// Fuzz target: ObjectStreamIn::sReadObject<PhysicsScene> — Jolt's text ("TOS") and binary ("BOS")
// object-stream file formats (.tof/.bof), with every serializable shape / body / constraint /
// soft-body settings class, followed by what a loader does with the scene: FixInvalidScales and
// turning each body's ShapeSettings into a Shape.
#include "fuzz_common.h"

#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>

#include <sstream>
#include <string>

using namespace JPH;

extern "C" int LLVMFuzzerInitialize(int *, char ***) { fuzz::InitJolt(); return 0; }

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	std::istringstream stream(std::string(reinterpret_cast<const char *>(data), size), std::ios::in | std::ios::binary);
	Ref<PhysicsScene> scene;
	if (!ObjectStreamIn::sReadObject(stream, scene) || scene == nullptr)
		return 0;

	scene->FixInvalidScales();
	for (BodyCreationSettings &b : scene->GetBodies())
	{
		Shape::ShapeResult res = b.ConvertShapeSettings();
		if (res.IsValid())
		{
			RefConst<Shape> s = res.Get();
			(void)s->GetLocalBounds();
			(void)s->GetVolume();
		}
	}
	return 0;
}
