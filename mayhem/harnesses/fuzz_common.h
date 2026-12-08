// Shared helpers for the JoltPhysics fuzz harnesses (mayhem integration).
#pragma once

#include <Jolt/Jolt.h>

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstddef>

namespace fuzz {

using namespace JPH;

#ifdef JPH_ENABLE_ASSERTS
// A failed JPH_ASSERT is a finding: print it and abort, so the sanitizer/libFuzzer reports a crash with a
// backtrace. (Jolt's default handler returns true, which runs JPH_BREAKPOINT = int3, a bare SIGTRAP.)
inline bool AbortOnAssert(const char *inExpression, const char *inMessage, const char *inFile, uint inLine)
{
	fprintf(stderr, "%s:%u: JPH_ASSERT(%s) failed: %s\n", inFile, inLine, inExpression, inMessage != nullptr ? inMessage : "");
	abort();
	return false;
}
#endif

// One-time library setup, exactly as HelloWorld/UnitTests do it.
inline void InitJolt()
{
	static bool done = false;
	if (done)
		return;
	done = true;
	JPH_IF_ENABLE_ASSERTS(AssertFailed = AbortOnAssert;)
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();
}

// Sequential reader over the fuzz input. Out of data -> zeros.
class Reader
{
public:
	Reader(const uint8_t *data, size_t size) : mData(data), mSize(size) { }

	bool		Empty() const		{ return mPos >= mSize; }
	size_t		Remaining() const	{ return mPos < mSize ? mSize - mPos : 0; }

	uint8_t		U8()				{ return mPos < mSize ? mData[mPos++] : 0; }
	uint16_t	U16()				{ uint16_t v = U8(); return uint16_t(v | (uint16_t(U8()) << 8)); }

	// A finite float in [lo, hi] (16 bits of resolution). Jolt's API requires finite values.
	float		Float(float lo, float hi) { return lo + (hi - lo) * float(U16()) / 65535.0f; }

	Vec3		V3(float lo, float hi) { float x = Float(lo, hi); float y = Float(lo, hi); float z = Float(lo, hi); return Vec3(x, y, z); }

	// Normalized rotation (Jolt requires unit quaternions).
	Quat		Rot()
	{
		Vec4 v(Float(-1, 1), Float(-1, 1), Float(-1, 1), Float(-1, 1));
		if (v.LengthSq() < 1.0e-6f)
			return Quat::sIdentity();
		return Quat(v.Normalized());
	}

	// Scale with components away from zero (sign may flip -> mirrored shapes).
	Vec3		Scale()
	{
		Vec3 s;
		for (int i = 0; i < 3; ++i)
		{
			float m = Float(0.1f, 4.0f);
			s.SetComponent(i, (U8() & 1) ? -m : m);
		}
		if (U8() & 1)
			s = Vec3::sReplicate(s.GetX()); // uniform scale is required for some shapes
		return s;
	}

private:
	const uint8_t *mData;
	size_t		mSize;
	size_t		mPos = 0;
};

// Build a shape from the fuzz stream. Returns nullptr if the library's own Create() rejects it.
inline RefConst<Shape> BuildShape(Reader &r, int depth = 0)
{
	uint8_t kind = r.U8() % (depth < 2 ? 16 : 11);
	Ref<ShapeSettings> settings;
	switch (kind)
	{
	case 0: settings = new SphereShapeSettings(r.Float(0.01f, 5.0f)); break;
	case 1: settings = new BoxShapeSettings(r.V3(0.05f, 5.0f), r.Float(0.0f, 0.05f)); break;
	case 2: settings = new CapsuleShapeSettings(r.Float(0.01f, 5.0f), r.Float(0.01f, 5.0f)); break;
	case 3: settings = new CylinderShapeSettings(r.Float(0.05f, 5.0f), r.Float(0.05f, 5.0f), r.Float(0.0f, 0.05f)); break;
	case 4: settings = new TaperedCapsuleShapeSettings(r.Float(0.01f, 5.0f), r.Float(0.01f, 5.0f), r.Float(0.01f, 5.0f)); break;
	case 5: settings = new TaperedCylinderShapeSettings(r.Float(0.05f, 5.0f), r.Float(0.0f, 5.0f), r.Float(0.0f, 5.0f), r.Float(0.0f, 0.05f)); break;
	case 6:
	case 7:
		{
			// TriangleShape (twice as likely: TriangleShape vs TriangleShape is a known bug site)
			Vec3 a = r.V3(-5, 5), b = r.V3(-5, 5), c = r.V3(-5, 5);
			settings = new TriangleShapeSettings(a, b, c, r.Float(0.0f, 0.5f));
			break;
		}
	case 8:
		{
			int n = 4 + r.U8() % 60;
			Array<Vec3> pts;
			for (int i = 0; i < n; ++i)
				pts.push_back(r.V3(-5, 5));
			settings = new ConvexHullShapeSettings(pts, r.Float(0.0f, 0.1f));
			break;
		}
	case 9:
		{
			int nv = 3 + r.U8() % 40;
			VertexList verts;
			for (int i = 0; i < nv; ++i)
			{
				Vec3 v = r.V3(-10, 10);
				verts.push_back(Float3(v.GetX(), v.GetY(), v.GetZ()));
			}
			int nt = 1 + r.U8() % 40;
			IndexedTriangleList tris;
			for (int i = 0; i < nt; ++i)
				tris.push_back(IndexedTriangle(r.U8() % nv, r.U8() % nv, r.U8() % nv, 0));
			Ref<MeshShapeSettings> ms = new MeshShapeSettings(std::move(verts), std::move(tris));
			ms->mActiveEdgeCosThresholdAngle = r.Float(-1.0f, 1.0f);
			settings = ms;
			break;
		}
	case 10:
		{
			static const uint32 sizes[] = { 4, 8, 16 };
			uint32 n = sizes[r.U8() % 3];
			Array<float> samples(n * n);
			for (float &s : samples)
				s = (r.U8() == 0xff) ? HeightFieldShapeConstants::cNoCollisionValue : r.Float(-3.0f, 3.0f);
			Ref<HeightFieldShapeSettings> hs = new HeightFieldShapeSettings(samples.data(), r.V3(-5, 0), r.V3(0.1f, 2.0f), n);
			hs->mBlockSize = 2 << (r.U8() % 2);
			hs->mBitsPerSample = 1 + r.U8() % 8;
			settings = hs;
			break;
		}
	case 11:
	case 12:
		{
			Ref<CompoundShapeSettings> cs;
			if (kind == 11)
				cs = new StaticCompoundShapeSettings();
			else
				cs = new MutableCompoundShapeSettings();
			int n = 1 + r.U8() % 4;
			for (int i = 0; i < n; ++i)
			{
				RefConst<Shape> child = BuildShape(r, depth + 1);
				if (child == nullptr)
					return nullptr;
				cs->AddShape(r.V3(-5, 5), r.Rot(), child);
			}
			settings = cs;
			break;
		}
	case 13:
		{
			RefConst<Shape> child = BuildShape(r, depth + 1);
			if (child == nullptr)
				return nullptr;
			// Shape.h (MakeScaleValid): not every shape supports every scale; MakeScaleValid returns a scale
			// that is valid when "you wrap this shape in a ScaledShape" (e.g. spheres need uniform scale).
			settings = new ScaledShapeSettings(child, child->MakeScaleValid(r.Scale()));
			break;
		}
	case 14:
		{
			RefConst<Shape> child = BuildShape(r, depth + 1);
			if (child == nullptr)
				return nullptr;
			settings = new RotatedTranslatedShapeSettings(r.V3(-5, 5), r.Rot(), child);
			break;
		}
	default:
		{
			RefConst<Shape> child = BuildShape(r, depth + 1);
			if (child == nullptr)
				return nullptr;
			settings = new OffsetCenterOfMassShapeSettings(r.V3(-2, 2), child);
			break;
		}
	}

	ShapeSettings::ShapeResult res = settings->Create();
	if (res.HasError())
		return nullptr;
	return res.Get();
}

// True if every leaf of the shape (after expanding compounds and decorators) is a convex shape, i.e. it
// has no MeshShape / HeightFieldShape leaf. Jolt does not support some calls on such shapes:
//  - CollisionDispatch only registers Mesh / HeightField against convex shapes (MeshShape.cpp and
//    HeightFieldShape.cpp sRegister); any other pair is JPH_ASSERT(false, "Unsupported shape pair")
//    (CollisionDispatch::sInit).
//  - MeshShape / HeightFieldShape::GetSubmergedVolume is JPH_ASSERT(false, "Not supported").
inline bool AllLeavesConvex(const Shape *shape)
{
	AllHitCollisionCollector<TransformedShapeCollector> leaves;
	shape->CollectTransformedShapes(AABox(Vec3::sReplicate(-1.0e4f), Vec3::sReplicate(1.0e4f)), Vec3::sZero(), Quat::sIdentity(), Vec3::sOne(), SubShapeIDCreator(), leaves, { });
	for (const TransformedShape &ts : leaves.mHits)
		if (ts.mShape->GetType() != EShapeType::Convex)
			return false;
	return true;
}

// Scale accepted by a shape (non-uniform scale is not allowed on every shape; ask the shape).
inline Vec3 ValidScale(const Shape *shape, Vec3 s)
{
	return shape->MakeScaleValid(s);
}

} // namespace fuzz
