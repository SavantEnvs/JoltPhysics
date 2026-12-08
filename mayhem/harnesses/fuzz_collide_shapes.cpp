// Fuzz target: CollisionDispatch::sCollideShapeVsShape and sCastShapeVsShapeLocalSpace between two
// fuzz-built shapes (every primitive incl. TriangleShape, convex hull, mesh, height field, compounds,
// scaled / rotated-translated / offset-COM decorators): GJK/EPA, manifold generation, active edges.
#include "fuzz_common.h"

#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ManifoldBetweenTwoFaces.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Physics/PhysicsSettings.h>

using namespace JPH;

extern "C" int LLVMFuzzerInitialize(int *, char ***) { fuzz::InitJolt(); return 0; }

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	fuzz::Reader r(data, size);
	RefConst<Shape> s1 = fuzz::BuildShape(r);
	if (s1 == nullptr)
		return 0;
	RefConst<Shape> s2 = fuzz::BuildShape(r);
	if (s2 == nullptr)
		return 0;

	// Jolt has no collide / cast routine for a pair of two non-convex leaves (mesh vs mesh, mesh vs height
	// field, ...): CollisionDispatch::sInit fills those slots with JPH_ASSERT(false, "Unsupported shape pair").
	if (!fuzz::AllLeavesConvex(s1) && !fuzz::AllLeavesConvex(s2))
		return 0;

	Vec3 scale1 = fuzz::ValidScale(s1, r.Scale());
	Vec3 scale2 = fuzz::ValidScale(s2, r.Scale());
	Mat44 t1 = Mat44::sRotationTranslation(r.Rot(), r.V3(-3, 3));
	Mat44 t2 = Mat44::sRotationTranslation(r.Rot(), r.V3(-3, 3));

	CollideShapeSettings cs;
	cs.mMaxSeparationDistance = r.Float(0.0f, 1.0f);
	cs.mActiveEdgeMode = (r.U8() & 1) ? EActiveEdgeMode::CollideOnlyWithActive : EActiveEdgeMode::CollideWithAll;
	cs.mCollectFacesMode = (r.U8() & 1) ? ECollectFacesMode::CollectFaces : ECollectFacesMode::NoFaces;
	cs.mBackFaceMode = (r.U8() & 1) ? EBackFaceMode::CollideWithBackFaces : EBackFaceMode::IgnoreBackFaces;

	AllHitCollisionCollector<CollideShapeCollector> hits;
	CollisionDispatch::sCollideShapeVsShape(s1, s2, scale1, scale2, t1, t2, SubShapeIDCreator(), SubShapeIDCreator(), cs, hits);

	// Build contact manifolds like the narrow phase does
	for (const CollideShapeResult &h : hits.mHits)
	{
		if (h.mShape1Face.empty() || h.mShape2Face.empty())
			continue;
		Vec3 axis = h.mPenetrationAxis;
		if (axis.IsNearZero())
			continue;
		ContactPoints c1, c2;
		// The narrow phase passes a strictly positive distance (PhysicsSystem.cpp: mSpeculativeContactDistance +
		// mManifoldTolerance; ManifoldBetweenTwoFaces asserts inMaxContactDistance > 0), so add the tolerance too.
		ManifoldBetweenTwoFaces(h.mContactPointOn1, h.mContactPointOn2, axis.Normalized(), cs.mMaxSeparationDistance + PhysicsSettings().mManifoldTolerance, h.mShape1Face, h.mShape2Face, c1, c2 JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
	}

	// Shape cast of shape 1 against shape 2
	if (s1->GetType() == EShapeType::Convex || (r.U8() & 1))
	{
		ShapeCast cast(s1, scale1, t1, r.V3(-10, 10));
		ShapeCastSettings ss;
		ss.mBackFaceModeTriangles = (r.U8() & 1) ? EBackFaceMode::CollideWithBackFaces : EBackFaceMode::IgnoreBackFaces;
		ss.mBackFaceModeConvex = (r.U8() & 1) ? EBackFaceMode::CollideWithBackFaces : EBackFaceMode::IgnoreBackFaces;
		ss.mUseShrunkenShapeAndConvexRadius = (r.U8() & 1) != 0;
		ss.mReturnDeepestPoint = (r.U8() & 1) != 0;
		AllHitCollisionCollector<CastShapeCollector> casts;
		CollisionDispatch::sCastShapeVsShapeLocalSpace(cast, ss, s2, scale2, { }, t2, SubShapeIDCreator(), SubShapeIDCreator(), casts);
	}
	return 0;
}
