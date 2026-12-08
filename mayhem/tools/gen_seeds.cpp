// Seed generator (not part of the fuzz build): writes small PhysicsScene object streams (text + binary)
// for fuzz_objectstream_scene and binary re-encodings of Assets/Human*.tof for fuzz_objectstream_ragdoll.
// and DebugRendererRecorder recordings (plus compact hand-written ones) for fuzz_debug_playback.
// Usage: gen_seeds <scene out dir> <ragdoll out dir> <playback out dir>   (run from the repo root)
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/ObjectStream/ObjectStreamOut.h>
#include <Jolt/Physics/PhysicsScene.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletalAnimation.h>
#include <Jolt/Core/StreamWrapper.h>
#include <Jolt/Renderer/DebugRendererRecorder.h>
#include <fstream>
#include <string>

using namespace JPH;

template <class T> static void Write(const std::string &path, const T *obj, ObjectStream::EStreamType type, int prefix = -1)
{
	std::ofstream f(path, std::ios::out | std::ios::binary | std::ios::trunc);
	if (prefix >= 0) f.put(char(prefix));
	ObjectStreamOut::sWriteObject(f, type, *obj);
}

template <class T> static void Reencode(const char *in, const std::string &out, int prefix)
{
	Ref<T> obj;
	if (!ObjectStreamIn::sReadObject(in, obj)) { printf("failed %s\n", in); return; }
	Write(out + ".tof", obj.GetPtr(), ObjectStream::EStreamType::Text, prefix);
	Write(out + ".bof", obj.GetPtr(), ObjectStream::EStreamType::Binary, prefix);
}

int main(int argc, char **argv)
{
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();
	std::string scene_dir = argv[1], rag_dir = argv[2];

	for (int variant = 0; variant < 3; ++variant)
	{
		Ref<PhysicsScene> scene = new PhysicsScene;
		scene->AddBody(BodyCreationSettings(new BoxShapeSettings(Vec3(10, 1, 10)), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, 0));
		scene->AddBody(BodyCreationSettings(new SphereShapeSettings(0.5f), RVec3(0, 2, 0), Quat::sIdentity(), EMotionType::Dynamic, 1));
		if (variant >= 1)
		{
			Array<Vec3> pts = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1), Vec3(1, 1, 1) };
			scene->AddBody(BodyCreationSettings(new ConvexHullShapeSettings(pts), RVec3(2, 2, 0), Quat::sIdentity(), EMotionType::Dynamic, 1));
			TriangleList tris = { Triangle(Float3(0, 0, 0), Float3(1, 0, 0), Float3(0, 0, 1)), Triangle(Float3(1, 0, 0), Float3(1, 0, 1), Float3(0, 0, 1)) };
			scene->AddBody(BodyCreationSettings(new MeshShapeSettings(tris), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, 0));
			Ref<HingeConstraintSettings> hinge = new HingeConstraintSettings;
			hinge->mPoint1 = hinge->mPoint2 = RVec3(1, 2, 0);
			scene->AddConstraint(hinge, 1, 2);
		}
		if (variant >= 2)
		{
			Ref<StaticCompoundShapeSettings> compound = new StaticCompoundShapeSettings;
			compound->AddShape(Vec3(0, 0, 0), Quat::sIdentity(), new BoxShapeSettings(Vec3(0.5f, 0.5f, 0.5f)));
			compound->AddShape(Vec3(1, 0, 0), Quat::sIdentity(), new ScaledShapeSettings(new SphereShapeSettings(0.5f), Vec3(1, 2, 1)));
			scene->AddBody(BodyCreationSettings(compound, RVec3(-2, 3, 0), Quat::sIdentity(), EMotionType::Dynamic, 1));
		}
		std::string base = scene_dir + "/scene" + std::to_string(variant);
		Write(base + ".tof", scene.GetPtr(), ObjectStream::EStreamType::Text);
		Write(base + ".bof", scene.GetPtr(), ObjectStream::EStreamType::Binary);
	}

	Reencode<RagdollSettings>("Assets/Human.tof", rag_dir + "/ragdoll_human", 0);
	Reencode<Skeleton>("Assets/Human/skeleton_hd.tof", rag_dir + "/skeleton_hd", 1);
	Reencode<SkeletalAnimation>("Assets/Human/neutral.tof", rag_dir + "/anim_neutral", 2);
	Reencode<SkeletalAnimation>("Assets/Human/dead_pose1.tof", rag_dir + "/anim_dead_pose1", 2);
	Reencode<SkeletalAnimation>("Assets/Human/neutral_hd.tof", rag_dir + "/anim_neutral_hd", 2);

	// Debug renderer recordings: shapes (batched geometry), lines, triangles, text over a few frames
	for (int variant = 0; variant < 2; ++variant)
	{
		std::ofstream f(std::string(argv[3]) + "/recording" + std::to_string(variant) + ".jor", std::ios::out | std::ios::binary | std::ios::trunc);
		StreamOutWrapper out(f);
		DebugRendererRecorder recorder(out);
		// Keep seeds small: only variant 1 records a (box) shape; sphere/capsule geometry is ~100 KB each
		RefConst<Shape> box = new BoxShape(Vec3(1, 2, 3));
		for (int frame = 0; frame < 2 + variant; ++frame)
		{
			if (variant == 1)
				box->Draw(&recorder, RMat44::sTranslation(RVec3(0, float(frame), 0)), Vec3::sOne(), Color::sGreen, false, frame == 1);
			recorder.DrawLine(RVec3::sZero(), RVec3(1, 2, 3), Color::sRed);
			recorder.DrawTriangle(RVec3::sZero(), RVec3(1, 0, 0), RVec3(0, 1, 0), Color::sBlue, DebugRenderer::ECastShadow::On);
			recorder.DrawText3D(RVec3(0, 1, 0), "frame", Color::sWhite, 0.5f);
			recorder.EndFrame();
		}
	}

	// Compact recordings (a few hundred bytes): DebugRendererRecorder's constructor always records the
	// ~320 KB default geometry first, which makes every input above slow to mutate. These write the same
	// command stream by hand (same field types/order as DebugRendererRecorder) with only tiny batches.
	using ECommand = DebugRendererRecorder::ECommand;
	auto end_frame = [](StreamOut &out, bool with_geometry, uint32 geometry_id)
	{
		out.Write(ECommand::EndFrame);
		out.Write(uint32(1)); out.Write(RVec3::sZero()); out.Write(RVec3(1, 2, 3)); out.Write(Color::sRed);
		out.Write(uint32(1)); out.Write(RVec3::sZero()); out.Write(RVec3(1, 0, 0)); out.Write(RVec3(0, 1, 0)); out.Write(Color::sBlue); out.Write(DebugRenderer::ECastShadow::On);
		out.Write(uint32(1)); out.Write(RVec3(0, 1, 0)); out.Write(String("frame")); out.Write(Color::sWhite); out.Write(0.5f);
		out.Write(uint32(with_geometry ? 1 : 0));
		if (with_geometry)
		{
			out.Write(RMat44::sTranslation(RVec3(0, 1, 0))); out.Write(Color::sGreen); out.Write(geometry_id);
			out.Write(DebugRenderer::ECullMode::CullBackFace); out.Write(DebugRenderer::ECastShadow::Off); out.Write(DebugRenderer::EDrawMode::Solid);
		}
	};
	for (int variant = 0; variant < 3; ++variant)
	{
		std::ofstream f(std::string(argv[3]) + "/compact" + std::to_string(variant) + ".jor", std::ios::out | std::ios::binary | std::ios::trunc);
		StreamOutWrapper out(f);
		if (variant >= 1)
		{
			// Batch 1: two triangles
			DebugRenderer::Triangle tris[2] = {
				DebugRenderer::Triangle(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 0, 1), Color::sWhite),
				DebugRenderer::Triangle(Vec3(1, 0, 0), Vec3(1, 0, 1), Vec3(0, 0, 1), Color::sWhite) };
			out.Write(ECommand::CreateBatch); out.Write(uint32(1)); out.Write(uint32(2)); out.WriteBytes(tris, sizeof(tris));
			// Batch 2: indexed quad
			DebugRenderer::Vertex verts[4] = {
				{ Float3(0, 0, 0), Float3(0, 1, 0), Float2(0, 0), Color::sWhite },
				{ Float3(1, 0, 0), Float3(0, 1, 0), Float2(1, 0), Color::sWhite },
				{ Float3(1, 0, 1), Float3(0, 1, 0), Float2(1, 1), Color::sWhite },
				{ Float3(0, 0, 1), Float3(0, 1, 0), Float2(0, 1), Color::sWhite } };
			uint32 indices[6] = { 0, 1, 2, 0, 2, 3 };
			out.Write(ECommand::CreateBatchIndexed); out.Write(uint32(2)); out.Write(uint32(4)); out.WriteBytes(verts, sizeof(verts));
			out.Write(uint32(6)); out.WriteBytes(indices, sizeof(indices));
			// Geometry 1 with two LODs pointing at both batches
			out.Write(ECommand::CreateGeometry); out.Write(uint32(1)); out.Write(Vec3::sZero()); out.Write(Vec3(1, 0, 1));
			out.Write(uint32(2)); out.Write(10.0f); out.Write(uint32(1)); out.Write(FLT_MAX); out.Write(uint32(2));
		}
		for (int frame = 0; frame < 1 + variant; ++frame)
			end_frame(out, variant >= 1, 1);
	}
	return 0;
}
